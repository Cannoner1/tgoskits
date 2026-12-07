//! CPU counters for a machine-mode hart.
//!
//! The platform owns the scheduling clock and its frequency. These helpers only
//! expose the architectural counters granted to M-mode code.

/// Machine timer interrupt-enable bit in `mie` / `mip`.
const MIE_MTIE: usize = 1 << 7;

/// Reads the architectural `time` counter. Its frequency is supplied by the platform.
#[inline]
pub fn read_counter() -> u64 {
    riscv::register::time::read64()
}

/// Reads the architectural `mcycle` counter.
#[inline]
pub fn read_cycle_counter() -> u64 {
    riscv::register::mcycle::read64()
}

/// Reads the architectural `minstret` counter.
#[inline]
pub fn read_instruction_counter() -> u64 {
    riscv::register::minstret::read64()
}

/// Returns whether machine timer interrupt delivery is locally enabled.
pub fn irq_enabled() -> bool {
    let mie: usize;
    // SAFETY: M-mode code may read its machine interrupt-enable bank.
    unsafe {
        core::arch::asm!("csrr {}, mie", out(reg) mie, options(nostack));
    }
    mie & MIE_MTIE != 0
}

/// Changes machine timer interrupt delivery without changing global `mstatus.MIE`.
///
/// # Safety
/// Before enabling, the platform must install a matching trap vector and retain
/// the timer source owner until delivery is disabled and acknowledged.
pub unsafe fn set_irq_enabled(enabled: bool) {
    // SAFETY: only the caller-owned machine timer source is modified.
    unsafe {
        if enabled {
            core::arch::asm!("csrs mie, {}", in(reg) MIE_MTIE, options(nostack));
        } else {
            core::arch::asm!("csrc mie, {}", in(reg) MIE_MTIE, options(nostack));
        }
    }
}
