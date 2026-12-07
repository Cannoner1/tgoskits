//! RISC-V M-mode trap state embedded in the architecture-neutral CPU-local reserves.

/// CPU-owned state used by user/kernel trap stack handoff.
#[repr(C)]
#[derive(Default)]
pub struct CpuEntryState {
    kernel_stack_pointer: usize,
    user_trap_frame: usize,
    entry_scratch0: usize,
    entry_scratch1: usize,
}

/// Task-owned scratch needed while recovering the CPU area from `tp`.
#[repr(C)]
#[derive(Default)]
pub struct TaskEntryState {
    scratch0: usize,
    scratch1: usize,
}
