//! IRQ-safe locks usable before CPU-local and scheduler initialization.

use core::arch::asm;
#[cfg(feature = "smp")]
use core::{
    hint::spin_loop,
    sync::atomic::{AtomicBool, Ordering},
};

struct LocalIrqGuard(usize);

impl Drop for LocalIrqGuard {
    fn drop(&mut self) {
        if self.0 & 8 != 0 {
            // SAFETY: This guard restores MIE on the hart that saved it.
            unsafe { asm!("fence iorw, iorw", "csrsi mstatus, 8", options(nostack)) };
        }
    }
}

pub(super) fn with_irqs_masked<T>(operation: impl FnOnce() -> T) -> T {
    let status: usize;
    // SAFETY: Save and clear only this hart's MIE; the asm also orders memory
    // accesses across the compiler boundary.
    unsafe { asm!("csrrci {}, mstatus, 8", out(reg) status, options(nostack)) };
    let _irq = LocalIrqGuard(status);
    operation()
}

pub(super) struct IrqSpinLock {
    #[cfg(feature = "smp")]
    locked: AtomicBool,
}

impl IrqSpinLock {
    pub(super) const fn new() -> Self {
        Self {
            #[cfg(feature = "smp")]
            locked: AtomicBool::new(false),
        }
    }

    pub(super) fn with<T>(&self, operation: impl FnOnce() -> T) -> T {
        with_irqs_masked(|| {
            #[cfg(feature = "smp")]
            let _guard = {
                struct Unlock<'a>(&'a AtomicBool);
                impl Drop for Unlock<'_> {
                    fn drop(&mut self) {
                        // SAFETY: Order MMIO before releasing the shared register lock.
                        unsafe { asm!("fence iorw, iorw", options(nostack)) };
                        self.0.store(false, Ordering::Release);
                    }
                }

                while self.locked.swap(true, Ordering::Acquire) {
                    while self.locked.load(Ordering::Relaxed) {
                        spin_loop();
                    }
                }
                // SAFETY: Order following MMIO after observing the other hart's unlock.
                unsafe { asm!("fence iorw, iorw", options(nostack)) };
                Unlock(&self.locked)
            };
            operation()
        })
    }
}
