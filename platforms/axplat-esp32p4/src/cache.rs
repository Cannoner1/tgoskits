//! HP SRAM aliases and cache maintenance for ESP32-P4 v3.x.

use core::arch::asm;

use ax_plat::mem::DCacheOp;

use crate::{read_reg, sync::IrqSpinLock, write_reg};

const SRAM_START: usize = 0x4ff0_0000;
const SRAM_END: usize = 0x4ffc_0000;
const UNCACHED_OFFSET: usize = 0x4000_0000;
const UNCACHED_START: usize = SRAM_START + UNCACHED_OFFSET;
const UNCACHED_END: usize = SRAM_END + UNCACHED_OFFSET;
pub(super) const CACHE_LINE_SIZE: usize = 64;
// Whole lines for either ROM L2 cache geometry (64 or 128 bytes).
pub(super) const PSRAM_CACHE_ALIGNMENT: usize = 128;

// ESP32-P4 hw_ver3 CACHE_SYNC registers.
const SYNC_CTRL: usize = 0x3ff1_0098;
const SYNC_MAP: usize = 0x3ff1_009c;
const SYNC_ADDR: usize = 0x3ff1_00a0;
const SYNC_SIZE: usize = 0x3ff1_00a4;
const L1_DCACHE: u32 = 1 << 4;
const L2_CACHE: u32 = 1 << 5;
const INVALIDATE: u32 = 1 << 0;
const WRITEBACK: u32 = 1 << 2;
const WRITEBACK_INVALIDATE: u32 = 1 << 3;
const SYNC_ACTIVE: u32 = INVALIDATE | (1 << 1) | WRITEBACK | WRITEBACK_INVALIDATE;
const SYNC_DONE: u32 = 1 << 4;
static CACHE_SYNC_LOCK: IrqSpinLock = IrqSpinLock::new();

#[cfg(feature = "smp")]
pub(super) fn enable_cpu1_buses() {
    const CACHE_BASE: usize = 0x3ff1_0000;
    const CPU1_BUS_SHUT: u32 = 1 << 1;
    const L1_DCACHE_ATOMIC: u32 = 1;
    // Both HP cores use the shared L1 data cache. Open CPU1's buses without
    // changing the ROM's cache geometry or flash MMU map.
    for addr in [CACHE_BASE, CACHE_BASE + 0x04] {
        write_reg(addr, read_reg(addr) & !CPU1_BUS_SHUT);
    }
    let atomic = CACHE_BASE + 0x0c;
    write_reg(atomic, read_reg(atomic) | L1_DCACHE_ATOMIC);
    fence();
}

fn sram_range_end(start: usize, size: usize) -> Option<usize> {
    let end = start.checked_add(size)?;
    (size != 0 && start >= SRAM_START && end <= SRAM_END).then_some(end)
}

pub(super) fn uncached_alias(start: usize, size: usize) -> Option<usize> {
    sram_range_end(start, size)?;
    Some(start + UNCACHED_OFFSET)
}

pub(super) fn physical_address(addr: usize) -> usize {
    if (UNCACHED_START..UNCACHED_END).contains(&addr) {
        addr - UNCACHED_OFFSET
    } else {
        addr
    }
}

pub(super) fn fence() {
    // SAFETY: Orders ordinary memory and device accesses on the calling HP core.
    unsafe { asm!("fence iorw, iorw", options(nostack)) };
}

/// Serialize runtime DMA cache commands with both cores' SRAM operations.
pub(super) fn sync_dma_psram(start: usize, size: usize, writeback: bool) -> bool {
    CACHE_SYNC_LOCK.with(|| sync_psram(start, size, writeback))
}

/// Caller holds CACHE_SYNC_LOCK or is in single-core PSRAM bring-up.
pub(super) fn sync_psram(start: usize, size: usize, writeback: bool) -> bool {
    sync_psram_inner(start, size, writeback, |_| {})
}

/// Keep probe tracing out of the DMA path and use the same cache sequence.
pub(super) fn probe_writeback(start: usize) -> bool {
    sync_psram_inner(start, PSRAM_CACHE_ALIGNMENT, true, crate::uart::boot_trace)
}

fn sync_psram_inner(start: usize, size: usize, writeback: bool, trace: impl Fn(&[u8])) -> bool {
    debug_assert!(start.is_multiple_of(PSRAM_CACHE_ALIGNMENT));
    debug_assert!(size.is_multiple_of(PSRAM_CACHE_ALIGNMENT));

    // ESP-IDF ESP32-P4 cache_ll_writeback_addr drains L1 before L2.
    // Keeping writeback separate from invalidation lets L2 receive all
    // dirty lines from L1 before the writeback to external memory.
    if writeback {
        trace(b" L1-WB");
        if !sync_psram_cache_level(L1_DCACHE, start, size, WRITEBACK) {
            return false;
        }
        trace(b" L2-WB");
        if !sync_psram_cache_level(L2_CACHE, start, size, WRITEBACK) {
            return false;
        }
    }
    trace(b" L1-INV");
    if !sync_psram_cache_level(L1_DCACHE, start, size, INVALIDATE) {
        return false;
    }
    trace(b" L2-INV");
    sync_psram_cache_level(L2_CACHE, start, size, INVALIDATE)
}

fn sync_psram_cache_level(map: u32, start: usize, size: usize, command: u32) -> bool {
    fn wait_until(mask: u32, expected: u32) -> bool {
        for _ in 0..1_000_000 {
            if read_reg(SYNC_CTRL) & mask == expected {
                return true;
            }
            core::hint::spin_loop();
        }
        false
    }

    fence();
    if !wait_until(SYNC_ACTIVE, 0) {
        return false;
    }
    write_reg(SYNC_MAP, map);
    write_reg(SYNC_ADDR, start as u32);
    write_reg(SYNC_SIZE, size as u32);
    fence();
    write_reg(SYNC_CTRL, command);
    fence();
    let done = wait_until(SYNC_ACTIVE | SYNC_DONE, SYNC_DONE);
    fence();
    done
}

pub(super) fn sync(op: DCacheOp, addr: usize, size: usize) {
    fence();
    let start = physical_address(addr);
    let Some(end) = sram_range_end(start, size) else {
        return;
    };

    let mask = CACHE_LINE_SIZE - 1;
    let line_start = start & !mask;
    let line_end = (end + mask) & !mask;
    let command = match op {
        DCacheOp::Clean => WRITEBACK,
        DCacheOp::Invalidate if start == line_start && end == line_end => INVALIDATE,
        // Preserve neighboring dirty bytes when a boundary shares a cache line.
        DCacheOp::Invalidate | DCacheOp::CleanInvalidate => WRITEBACK_INVALIDATE,
    };

    CACHE_SYNC_LOCK.with(|| {
        while read_reg(SYNC_CTRL) & SYNC_ACTIVE != 0 {
            core::hint::spin_loop();
        }
        write_reg(SYNC_MAP, L1_DCACHE);
        write_reg(SYNC_ADDR, line_start as u32);
        write_reg(SYNC_SIZE, (line_end - line_start) as u32);
        fence();
        write_reg(SYNC_CTRL, command);
        fence();
        while read_reg(SYNC_CTRL) & (SYNC_ACTIVE | SYNC_DONE) != SYNC_DONE {
            core::hint::spin_loop();
        }
        fence();
    });
}
