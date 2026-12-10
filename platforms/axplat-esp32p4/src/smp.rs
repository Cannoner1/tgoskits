//! ESP32-P4 v3.x HP Core 1 startup and FROM_CPU_INTR doorbells.
//! Register sequence adapted from SlieNce810's ESP32-P4 port (Apache-2.0).

use core::arch::asm;
#[cfg(feature = "smp")]
use core::sync::atomic::{AtomicBool, Ordering};

#[cfg(feature = "smp")]
use crate::{cache, clic, read_reg, write_reg};

#[cfg(feature = "smp")]
pub(super) const IPI_IRQ: usize = 19;
#[cfg(feature = "smp")]
const FROM_CPU_INT: [usize; 2] = [0x500e_5010, 0x500e_5014];
#[cfg(feature = "smp")]
const BOOT_ADDR_HP_CORE1: usize = 0x5011_0164;
#[cfg(feature = "smp")]
static ENTERED: AtomicBool = AtomicBool::new(false);

pub(super) fn current_cpu() -> usize {
    let cpu;
    // SAFETY: Reading the current HP hart's machine ID has no side effects.
    unsafe { asm!("csrr {}, mhartid", out(reg) cpu, options(nomem, nostack)) };
    cpu
}

#[cfg(feature = "smp")]
pub(super) fn boot_cpu1() {
    const WAITI_CTRL: usize = 0x500e_60f4;
    const CORE1_WAITI_ICG: u32 = 1 << 1;
    const SOC_CLK_CTRL0: usize = 0x500e_6014;
    const CORE1_CLK_EN: u32 = 1 << 4;
    const HP_RST_EN0: usize = 0x500e_60c0;
    const CORE1_RESET: u32 = 1 << 8;
    const CPU_SW_STALL: usize = 0x5011_5200;
    const UNSTALL_CODE: u32 = 0xff << 16;
    const CORESTALLED: usize = 0x500e_5064;
    const CORE1_STALLED: u32 = 1 << 1;
    unsafe extern "C" {
        fn __axplat_secondary_entry();
    }

    assert_eq!(current_cpu(), 0);
    assert!(!ENTERED.load(Ordering::Relaxed), "CPU1 already started");
    cache::enable_cpu1_buses();
    write_reg(BOOT_ADDR_HP_CORE1, 0);
    write_reg(WAITI_CTRL, read_reg(WAITI_CTRL) | CORE1_WAITI_ICG);
    write_reg(CPU_SW_STALL, read_reg(CPU_SW_STALL) | UNSTALL_CODE);
    wait_until(|| read_reg(CORESTALLED) & CORE1_STALLED == 0, "unstall");
    write_reg(SOC_CLK_CTRL0, read_reg(SOC_CLK_CTRL0) | CORE1_CLK_EN);
    write_reg(HP_RST_EN0, read_reg(HP_RST_EN0) & !CORE1_RESET);
    // Publish the CPU1 stack and CPU-local layout before the ROM observes its entry.
    cache::fence();
    write_reg(
        BOOT_ADDR_HP_CORE1,
        __axplat_secondary_entry as *const () as u32,
    );
    wait_until(|| ENTERED.load(Ordering::Acquire), "enter the kernel");
}

#[cfg(feature = "smp")]
fn wait_until(mut condition: impl FnMut() -> bool, operation: &str) {
    const TICKS_PER_SECOND: u64 = 16_000_000;
    let start = clic::counter();
    while !condition() {
        assert!(
            (clic::counter().wrapping_sub(start) & ((1 << 52) - 1)) < TICKS_PER_SECOND,
            "ESP32-P4 CPU1 failed to {operation}"
        );
        core::hint::spin_loop();
    }
}

#[cfg(feature = "smp")]
pub(super) fn clear_boot_entry() {
    write_reg(BOOT_ADDR_HP_CORE1, 0);
    cache::fence();
}

#[cfg(feature = "smp")]
pub(super) fn mark_entered() {
    ENTERED.store(true, Ordering::Release);
}

#[cfg(feature = "smp")]
pub(super) fn signal_ipi(cpu_id: usize) {
    cache::fence();
    write_reg(FROM_CPU_INT[cpu_id], 1);
}

#[cfg(feature = "smp")]
pub(super) fn clear_ipi(cpu_id: usize) {
    write_reg(FROM_CPU_INT[cpu_id], 0);
    cache::fence();
}
