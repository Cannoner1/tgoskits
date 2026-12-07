//! Architecture register images and RV32 machine-mode CSR access.

#[cfg(kernel_tls)]
pub use super::asm::{read_thread_pointer, write_thread_pointer};
pub use super::{
    context::FpState,
    local_state::{CpuEntryState, TaskEntryState},
};

/// General registers of RISC-V.
///
/// The trap entry copies this image; the RV32 context switch keeps only the
/// callee-saved subset in [`crate::context::TaskContext`].
#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct GeneralRegisters {
    /// Architectural x0 (zero) register slot.
    pub zero: usize,
    /// Architectural x1 (ra) register slot.
    pub ra: usize,
    /// Architectural x2 (sp) register slot.
    pub sp: usize,
    /// Architectural x3 (gp) register slot.
    pub gp: usize,
    /// Architectural x4 (tp) register slot.
    pub tp: usize,
    /// Architectural x5 (t0) register slot.
    pub t0: usize,
    /// Architectural x6 (t1) register slot.
    pub t1: usize,
    /// Architectural x7 (t2) register slot.
    pub t2: usize,
    /// Architectural x8 (s0) register slot.
    pub s0: usize,
    /// Architectural x9 (s1) register slot.
    pub s1: usize,
    /// Architectural x10 (a0) register slot.
    pub a0: usize,
    /// Architectural x11 (a1) register slot.
    pub a1: usize,
    /// Architectural x12 (a2) register slot.
    pub a2: usize,
    /// Architectural x13 (a3) register slot.
    pub a3: usize,
    /// Architectural x14 (a4) register slot.
    pub a4: usize,
    /// Architectural x15 (a5) register slot.
    pub a5: usize,
    /// Architectural x16 (a6) register slot.
    pub a6: usize,
    /// Architectural x17 (a7) register slot.
    pub a7: usize,
    /// Architectural x18 (s2) register slot.
    pub s2: usize,
    /// Architectural x19 (s3) register slot.
    pub s3: usize,
    /// Architectural x20 (s4) register slot.
    pub s4: usize,
    /// Architectural x21 (s5) register slot.
    pub s5: usize,
    /// Architectural x22 (s6) register slot.
    pub s6: usize,
    /// Architectural x23 (s7) register slot.
    pub s7: usize,
    /// Architectural x24 (s8) register slot.
    pub s8: usize,
    /// Architectural x25 (s9) register slot.
    pub s9: usize,
    /// Architectural x26 (s10) register slot.
    pub s10: usize,
    /// Architectural x27 (s11) register slot.
    pub s11: usize,
    /// Architectural x28 (t3) register slot.
    pub t3: usize,
    /// Architectural x29 (t4) register slot.
    pub t4: usize,
    /// Architectural x30 (t5) register slot.
    pub t5: usize,
    /// Architectural x31 (t6) register slot.
    pub t6: usize,
}

/// Reads the raw `tp` register; its software meaning belongs to the caller.
#[inline]
pub fn read_tp() -> usize {
    let value;
    // SAFETY: this only copies the current register; no pointer is followed.
    unsafe { core::arch::asm!("mv {}, tp", out(reg) value, options(nostack)) };
    value
}

/// Installs the raw `tp` register.
///
/// # Safety
/// The caller must own the final TLS or task-anchor transition. The selected
/// object must remain alive and compatible with every following instruction
/// and exception entry; no Rust code may observe an intermediate binding.
#[inline]
pub unsafe fn write_tp(value: usize) {
    // SAFETY: the caller owns the register transition and its referenced state.
    unsafe { core::arch::asm!("mv tp, {}", in(reg) value, options(nostack)) };
}

/// Reads the CPU-local anchor scratch.
///
/// The shared cpu-local boundary names this register `sscratch`; on a
/// machine-mode hart it is `mscratch`. No pointer is followed here.
#[inline]
pub fn read_sscratch() -> usize {
    let value;
    // SAFETY: M-mode code may read `mscratch`; no pointer is followed.
    unsafe { core::arch::asm!("csrr {}, mscratch", out(reg) value, options(nostack)) };
    value
}

/// Installs the CPU-local anchor scratch (`mscratch` on a machine-mode hart).
///
/// # Safety
/// The caller must exclude trap entry until the new scratch value agrees with
/// the installed entry convention. Any referenced memory must remain alive for
/// the complete interval in which the register is installed.
#[inline]
pub unsafe fn write_sscratch(value: usize) {
    // SAFETY: the caller excludes entry and owns the new scratch binding.
    unsafe { core::arch::asm!("csrw mscratch, {}", in(reg) value, options(nostack)) };
}

/// Reads the machine exception program counter.
#[inline]
pub fn read_mepc() -> usize {
    let value;
    // SAFETY: M-mode code may read `mepc`; no state is changed.
    unsafe { core::arch::asm!("csrr {}, mepc", out(reg) value, options(nostack)) };
    value
}

/// Reads the machine status register.
#[inline]
pub fn read_mstatus() -> usize {
    let value;
    // SAFETY: M-mode code may read `mstatus`; no state is changed.
    unsafe { core::arch::asm!("csrr {}, mstatus", out(reg) value, options(nomem, nostack)) };
    value
}
