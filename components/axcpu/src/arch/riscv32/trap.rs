//! RV32 M-mode trap-frame view.
//!
//! The platform trap vector saves an integer register image before invoking
//! the common runtime trap handlers.

use core::mem::size_of;

use super::context::TrapFrame;
use crate::TrapOrigin;

/// Untrusted register image produced and consumed by trap assembly.
#[repr(transparent)]
struct RawTrapFrame(TrapFrame);

const _: () = {
    assert!(size_of::<RawTrapFrame>() == size_of::<TrapFrame>());
    assert!(core::mem::align_of::<RawTrapFrame>() == core::mem::align_of::<TrapFrame>());
};

/// Lifetime-bound view of a machine-origin RISC-V trap frame.
///
/// The saved `mstatus` and `mepc` stay owned by the return path; register
/// updates preserve them so a probe cannot change privilege or the return PC.
pub struct KernelTrapFrame<'a> {
    raw: &'a mut RawTrapFrame,
    _not_send: core::marker::PhantomData<*mut ()>,
}

impl<'a> KernelTrapFrame<'a> {
    /// Returns the privilege domain represented by this view.
    pub const fn origin(&self) -> TrapOrigin {
        TrapOrigin::Kernel
    }

    /// Copies the saved register image for inspection or probe emulation.
    pub const fn snapshot(&self) -> TrapFrame {
        self.raw.0
    }

    /// Applies task-register changes while preserving trap-return state.
    pub fn apply_registers(&mut self, updated: &TrapFrame) {
        let mstatus = self.raw.0.mstatus;
        let mepc = self.raw.0.mepc;
        let mcause = self.raw.0.mcause;
        let mtval = self.raw.0.mtval;
        self.raw.0 = *updated;
        self.raw.0.mstatus = mstatus;
        self.raw.0.mepc = mepc;
        self.raw.0.mcause = mcause;
        self.raw.0.mtval = mtval;
    }

    /// Returns the saved instruction pointer.
    pub const fn ip(&self) -> usize {
        self.raw.0.ip()
    }

    /// Sets the saved instruction pointer.
    pub const fn set_ip(&mut self, ip: usize) {
        self.raw.0.set_ip(ip);
    }
}

impl core::fmt::Debug for KernelTrapFrame<'_> {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.snapshot().fmt(formatter)
    }
}
