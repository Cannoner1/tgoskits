//! Machine-mode instruction and register wrappers.

use ax_memory_addr::{PhysAddr, VirtAddr};

const MSTATUS_MIE: usize = 1 << 3;

/// Allows the current CPU to respond to machine interrupts.
#[inline]
pub fn enable_irqs() {
    // SAFETY: this only sets `mstatus.MIE` on the current hart.
    unsafe {
        core::arch::asm!("csrs mstatus, {}", in(reg) MSTATUS_MIE, options(nostack));
    }
}

/// Makes the current CPU ignore machine interrupts.
#[inline]
pub fn disable_irqs() {
    // SAFETY: this only clears `mstatus.MIE` on the current hart.
    unsafe {
        core::arch::asm!("csrc mstatus, {}", in(reg) MSTATUS_MIE, options(nostack));
    }
}

/// Returns whether the current CPU is allowed to respond to machine interrupts.
#[inline]
pub fn irqs_enabled() -> bool {
    let mstatus: usize;
    // SAFETY: M-mode code may read `mstatus`.
    unsafe {
        core::arch::asm!("csrr {}, mstatus", out(reg) mstatus, options(nomem, nostack));
    }
    mstatus & MSTATUS_MIE != 0
}

/// Relaxes the current CPU and waits for an interrupt.
///
/// It must be called with interrupts enabled, otherwise it will never return.
#[inline]
pub fn wait_for_irqs() {
    // SAFETY: `wfi` only suspends the current hart until an interrupt is pending.
    unsafe {
        core::arch::asm!("wfi", options(nomem, nostack));
    }
}

/// Waits for an interrupt after the caller masks local IRQ delivery.
///
/// The function returns with local IRQs enabled.
#[inline]
pub fn wait_for_irqs_disabled() {
    debug_assert!(!irqs_enabled());
    wait_for_irqs();
    enable_irqs();
}

/// Halts the current CPU.
#[inline]
pub fn halt() -> ! {
    disable_irqs();
    loop {
        // SAFETY: `wfi` only suspends this hart; the loop never returns.
        unsafe {
            core::arch::asm!("wfi", options(nomem, nostack));
        }
    }
}

/// Flushes the entire instruction cache.
#[inline]
pub fn flush_icache_all() {
    // SAFETY: `fence.i` only synchronizes this hart's instruction stream.
    unsafe {
        core::arch::asm!("fence.i", options(nostack));
    }
}

/// Flushes the TLB.
///
/// There is no Sv32 translation regime in this slice, so local invalidation is
/// a no-op. The runtime still calls through this boundary so the platform can
/// add an implementation when it starts owning a page table.
#[inline]
pub fn flush_tlb(_vaddr: Option<VirtAddr>) {}

/// Makes a page-table entry installed by the local page-fault handler visible.
///
/// The machine-mode runtime operates without page tables.
#[inline]
pub fn update_mmu_cache(_vaddr: VirtAddr) {}

/// Reads the current kernel page-table root.
#[inline]
pub fn read_kernel_page_table() -> PhysAddr {
    PhysAddr::from_usize(0)
}

/// Reads the current user page-table root.
#[inline]
pub fn read_user_page_table() -> PhysAddr {
    PhysAddr::from_usize(0)
}

/// Writes the current kernel page-table root.
///
/// # Safety
/// This slice has no translation regime; installing a root is rejected by the
/// missing Sv32 support. The function keeps the HAL signature stable.
#[inline]
pub unsafe fn write_kernel_page_table(_root_paddr: PhysAddr) {}

/// Writes the current user page-table root.
///
/// # Safety
/// This slice has no translation regime; installing a root is rejected by the
/// missing Sv32 support. The function keeps the HAL signature stable.
#[inline]
pub unsafe fn write_user_page_table(_root_paddr: PhysAddr) {}

/// Probes the implemented SATP ASID width.
///
/// RV32 M-mode has no SATP; report the single full-flush identity.
#[inline]
pub fn address_space_tag_capacity() -> u32 {
    1
}

/// Reads the current task's kernel thread pointer (`tp`).
#[inline]
#[cfg(kernel_tls)]
pub fn read_thread_pointer() -> crate::KernelTlsBase {
    crate::KernelTlsBase::new(super::registers::read_tp())
}

/// Writes the current task's kernel thread pointer (`tp`).
///
/// # Safety
/// The caller must ensure that `tls_base` belongs to the execution context
/// currently being installed and remains valid while that context can run.
#[inline]
#[cfg(kernel_tls)]
pub unsafe fn write_thread_pointer(tls_base: crate::KernelTlsBase) {
    // SAFETY: this TLS boundary owns the raw register transition.
    unsafe { super::registers::write_tp(tls_base.as_usize()) }
}
