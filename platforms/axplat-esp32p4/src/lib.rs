//! ESP32-P4 HP core boot and early UART0 console.
#![no_std]
#![cfg(target_arch = "riscv32")]

mod cache;
pub mod camera;
mod clic;
mod clock;

use core::ptr::without_provenance_mut;

#[path = "../../rv32-m-atomic.rs"]
mod atomic;
mod kernel_boot;
mod psram;
mod runtime;
mod smp;
mod sync;
mod uart;
pub use clock::{boost_cpu_clock, camera_clock_info};
pub use kernel_boot::*;
pub use psram::{PsramError, PsramInfo, init_ramfs_psram};
pub use uart::write_bytes;

/// This platform has no persistent epoch clock.
pub fn try_init_epoch_offset(_epoch_time_nanos: u64) -> bool {
    false
}

fn supported_revision() -> bool {
    // ESP-IDF efuse_ll_get_chip_wafer_version_major: identical read-only layout before v3.
    let revision = read_reg(0x5012_d04c);
    ((revision >> 21) & 4) | ((revision >> 4) & 3) == 3
}

// ESP32-P4 TRM: Timer Group and Low-Power Watchdog registers.
const TIMG0: usize = 0x500c_2000;
const LP_WDT: usize = 0x5011_6000;
const WDT_KEY: u32 = 0x50d8_3aa1;

fn read_reg(addr: usize) -> u32 {
    // SAFETY: All callers use aligned, readable 32-bit device registers outside Rust memory.
    unsafe { without_provenance_mut::<u32>(addr).read_volatile() }
}

fn write_reg(addr: usize, value: u32) {
    // SAFETY: All callers use aligned, writable 32-bit device registers outside Rust memory.
    unsafe { without_provenance_mut::<u32>(addr).write_volatile(value) }
}

/// Stop the watchdogs inherited from boot and verify the new state.
///
/// # Safety
/// Call only from HP CPU0 before enabling interrupts or taking ownership of
/// the watchdog peripherals elsewhere. They must still be in their boot configuration.
pub unsafe fn release_boot_watchdogs() -> bool {
    const MWDT_CFG: usize = TIMG0 + 0x48;
    const MWDT_PROTECT: usize = TIMG0 + 0x64;
    const RWDT_CFG: usize = LP_WDT;
    const RWDT_PROTECT: usize = LP_WDT + 0x18;
    const SWD_CFG: usize = LP_WDT + 0x1c;
    const SWD_PROTECT: usize = LP_WDT + 0x20;
    const ENABLE: u32 = 1 << 31;
    const MWDT_BOOT: u32 = 1 << 14;
    const RWDT_BOOT: u32 = 1 << 12;
    const SWD_AUTO_FEED: u32 = 1 << 18;

    for (cfg, protect, boot) in [
        (MWDT_CFG, MWDT_PROTECT, MWDT_BOOT),
        (RWDT_CFG, RWDT_PROTECT, RWDT_BOOT),
    ] {
        write_reg(protect, WDT_KEY);
        write_reg(cfg, read_reg(cfg) & !(ENABLE | boot));
        write_reg(protect, 0);
        if read_reg(cfg) & (ENABLE | boot) != 0 {
            return false;
        }
    }
    write_reg(SWD_PROTECT, WDT_KEY);
    write_reg(SWD_CFG, read_reg(SWD_CFG) | SWD_AUTO_FEED);
    write_reg(SWD_PROTECT, 0);
    read_reg(SWD_CFG) & SWD_AUTO_FEED != 0
}
