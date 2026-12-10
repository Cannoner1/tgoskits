//! 64-bit atomic fallbacks for RV32 M-mode.
//!
//! RV32IMAC has no native 64-bit atomics. The workspace target description
//! advertises max-atomic-width=64 so that shared kernel code can keep using
//! AtomicU64; LLVM lowers the wide operations to the libcalls implemented
//! here.
//!
//! One IRQ-safe lock serializes the word pairs on both harts. All calls use
//! sequentially consistent ordering, including those requesting weaker order.

use core::{
    ops::{BitAnd, BitOr, BitXor},
    sync::atomic::{Ordering, fence},
};

use crate::sync::IrqSpinLock;

static WIDE_ATOMIC_LOCK: IrqSpinLock = IrqSpinLock::new();

fn with_atomic_lock<T>(operation: impl FnOnce() -> T) -> T {
    WIDE_ATOMIC_LOCK.with(|| {
        fence(Ordering::SeqCst);
        let result = operation();
        fence(Ordering::SeqCst);
        result
    })
}

/// Loads 8 bytes as two 32-bit words.
///
/// # Safety
/// ptr must point to a valid, initialized u64, be aligned to at least four
/// bytes, and remain live for the call. The caller must hold the wide-atomic lock.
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
/// bytes, and remain live for the call. The caller must hold the wide-atomic lock.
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
    // SAFETY: The pointer meets the caller contract and the lock is held.
    with_atomic_lock(|| unsafe { load_u64(ptr) })
}

/// Atomic 64-bit store, lowered from AtomicU64::store on RV32.
///
/// # Safety
/// ptr must point to a valid writable u64 that remains live for the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __atomic_store_8(ptr: *mut u64, value: u64, _order: i32) {
    // SAFETY: The pointer meets the caller contract and the lock is held.
    with_atomic_lock(|| unsafe { store_u64(ptr, value) });
}

/// Atomic 64-bit exchange, lowered from AtomicU64::swap on RV32.
///
/// # Safety
/// ptr must point to a valid writable u64 that remains live for the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __atomic_exchange_8(ptr: *mut u64, value: u64, _order: i32) -> u64 {
    // SAFETY: The pointer meets the caller contract and the lock is held.
    with_atomic_lock(|| unsafe {
        let old = load_u64(ptr);
        store_u64(ptr, value);
        old
    })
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
    // SAFETY: Both pointers meet the caller contract and the lock is held.
    with_atomic_lock(|| unsafe {
        let current = load_u64(ptr);
        if current == load_u64(expected) {
            store_u64(ptr, desired);
            true
        } else {
            store_u64(expected, current);
            false
        }
    })
}

macro_rules! fetch_op {
    ($name:ident, $method:ident) => {
        /// Atomic 64-bit read-modify-write, lowered from AtomicU64 on RV32.
        ///
        /// # Safety
        /// ptr must point to a valid writable u64 that remains live for the call.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn $name(ptr: *mut u64, value: u64, _order: i32) -> u64 {
            // SAFETY: The pointer meets the caller contract and the lock is held.
            with_atomic_lock(|| unsafe {
                let old = load_u64(ptr);
                store_u64(ptr, old.$method(value));
                old
            })
        }
    };
}

fetch_op!(__atomic_fetch_add_8, wrapping_add);
fetch_op!(__atomic_fetch_sub_8, wrapping_sub);
fetch_op!(__atomic_fetch_and_8, bitand);
fetch_op!(__atomic_fetch_or_8, bitor);
fetch_op!(__atomic_fetch_xor_8, bitxor);
