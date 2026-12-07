//! Early machine-mode helpers.
//!
//! The platform owns the reset entry and trap vector installation.

/// Transfers to a boot entry on a fresh stack with one argument in `a0`.
///
/// # Safety
/// Entry and the aligned exclusive stack must be valid in the active address
/// space; the argument must satisfy the entry contract. Abandoned stack values
/// must not require destruction, and CPU state must satisfy the destination.
#[unsafe(naked)]
pub unsafe extern "C" fn jump_to(
    _argument: usize,
    _stack: crate::VirtAddr,
    _entry: crate::VirtAddr,
) -> ! {
    core::arch::naked_asm!("mv sp, a1", "jr a2");
}
