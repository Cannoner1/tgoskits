//! 64-bit atomic fallbacks for single-core RV32 M-mode.
//!
//! RV32IMAC has no native 64-bit atomics. The workspace target description
//! advertises max-atomic-width=64 so that shared kernel code can keep using
//! AtomicU64; LLVM lowers the wide operations to the libcalls implemented
//! here.
//!
//! The project scope is single-core M-mode with interrupts as the only
//! concurrent execution. Saving mstatus.MIE around each operation makes the
//! 32-bit load/store pair indivisible with respect to local interrupts. This
//! is not an SMP atomic implementation.

use core::{
    ops::{BitAnd, BitOr, BitXor},
    sync::atomic::{Ordering, fence},
};

#[inline]
fn irq_save() -> usize {
    let state: usize;
    // SAFETY: csrrci reads mstatus and clears its MIE bit atomically.
    unsafe {
        core::arch::asm!("csrrci {}, mstatus, 8", out(reg) state, options(nomem, nostack));
    }
    state & 0x8
}

#[inline]
fn irq_restore(state: usize) {
    if state != 0 {
        // SAFETY: restores exactly the MIE bit that irq_save observed.
        unsafe {
            core::arch::asm!("csrsi mstatus, 8", options(nomem, nostack));
        }
    }
}

/// Loads 8 bytes as two 32-bit words.
///
/// # Safety
/// ptr must point to a valid, initialized u64, be aligned to at least four
/// bytes, and remain live for the call. The caller must have disabled local
/// interrupts so the two-word read is indivisible.
#[inline]
unsafe fn load_u64(ptr: *const u64) -> u64 {
    // SAFETY: forwarded from the caller contract.
    let low = unsafe { (ptr as *const u32).read_volatile() } as u64;
    // SAFETY: the second word is the upper half of the same object.
    let high = unsafe { (ptr as *const u32).add(1).read_volatile() } as u64;
    (high << 32) | low
}

/// Stores 8 bytes as two 32-bit words.
///
/// # Safety
/// ptr must point to a valid, writable u64, be aligned to at least four
/// bytes, and remain live for the call. The caller must have disabled local
/// interrupts so the two-word write is indivisible.
#[inline]
unsafe fn store_u64(ptr: *mut u64, value: u64) {
    // SAFETY: forwarded from the caller contract.
    unsafe {
        (ptr as *mut u32).write_volatile(value as u32);
        (ptr as *mut u32)
            .add(1)
            .write_volatile((value >> 32) as u32);
    }
}

/// Atomic 64-bit load, lowered from AtomicU64::load on RV32.
///
/// # Safety
/// ptr must point to a valid u64 that remains live for the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __atomic_load_8(ptr: *const u64, _order: i32) -> u64 {
    let state = irq_save();
    // SAFETY: forwarded from the caller contract.
    let value = unsafe { load_u64(ptr) };
    irq_restore(state);
    value
}

/// Atomic 64-bit store, lowered from AtomicU64::store on RV32.
///
/// # Safety
/// ptr must point to a valid writable u64 that remains live for the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __atomic_store_8(ptr: *mut u64, value: u64, _order: i32) {
    let state = irq_save();
    // SAFETY: forwarded from the caller contract.
    unsafe { store_u64(ptr, value) };
    fence(Ordering::SeqCst);
    irq_restore(state);
}

/// Atomic 64-bit exchange, lowered from AtomicU64::swap on RV32.
///
/// # Safety
/// ptr must point to a valid writable u64 that remains live for the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __atomic_exchange_8(ptr: *mut u64, value: u64, _order: i32) -> u64 {
    let state = irq_save();
    // SAFETY: forwarded from the caller contract.
    let old = unsafe { load_u64(ptr) };
    // SAFETY: forwarded from the caller contract.
    unsafe { store_u64(ptr, value) };
    fence(Ordering::SeqCst);
    irq_restore(state);
    old
}

/// Atomic 64-bit compare-exchange, lowered from AtomicU64::compare_exchange on
/// RV32. Weak compare-exchange may fail spuriously; this implementation never
/// does, which is a valid strengthening.
///
/// # Safety
/// ptr and expected must point to valid u64 objects live for the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __atomic_compare_exchange_8(
    ptr: *mut u64,
    expected: *mut u64,
    desired: u64,
    _weak: bool,
    _success_order: i32,
    _failure_order: i32,
) -> bool {
    let state = irq_save();
    // SAFETY: forwarded from the caller contract.
    let current = unsafe { load_u64(ptr) };
    // SAFETY: forwarded from the caller contract.
    let observed = unsafe { load_u64(expected) };
    let success = current == observed;
    if success {
        // SAFETY: forwarded from the caller contract.
        unsafe { store_u64(ptr, desired) };
    } else {
        // SAFETY: forwarded from the caller contract.
        unsafe { store_u64(expected, current) };
    }
    fence(Ordering::SeqCst);
    irq_restore(state);
    success
}

macro_rules! fetch_op {
    ($name:ident, $method:ident) => {
        /// Atomic 64-bit read-modify-write, lowered from AtomicU64 on RV32.
        ///
        /// # Safety
        /// ptr must point to a valid writable u64 that remains live for the call.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn $name(ptr: *mut u64, value: u64, _order: i32) -> u64 {
            let state = irq_save();
            // SAFETY: forwarded from the caller contract.
            let old = unsafe { load_u64(ptr) };
            let new = old.$method(value);
            // SAFETY: forwarded from the caller contract.
            unsafe { store_u64(ptr, new) };
            fence(Ordering::SeqCst);
            irq_restore(state);
            old
        }
    };
}

fetch_op!(__atomic_fetch_add_8, wrapping_add);
fetch_op!(__atomic_fetch_sub_8, wrapping_sub);
fetch_op!(__atomic_fetch_and_8, bitand);
fetch_op!(__atomic_fetch_or_8, bitor);
fetch_op!(__atomic_fetch_xor_8, bitxor);
