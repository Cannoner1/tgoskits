//! Saved machine context for an RV32 M-mode task.

#[cfg(feature = "context")]
use core::arch::naked_asm;
#[cfg(feature = "context")]
use core::mem::{align_of, offset_of, size_of};

#[cfg(feature = "context")]
use ax_memory_addr::VirtAddr;

#[cfg(feature = "context")]
use crate::{KernelTlsBase, TaskLocalState, context::TaskAnchor};

/// Floating-point state placeholder for a machine-mode hart.
///
/// RV32 M-mode FP context switching is not implemented in this slice; enabling
/// the `fp-simd` feature fails in the backend module instead of silently
/// dropping FP registers.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct FpState {
    /// Floating-point register slots.
    pub fp: [u32; 32],
    /// Floating-point control and status register.
    pub fcsr: u32,
}

/// Saved registers when a machine trap occurs.
///
/// The platform trap vector saves all 32 integer registers followed by the
/// four machine CSRs the return path needs.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct TrapFrame {
    /// Architectural x0..x31 slots. Slot 2 holds the interrupted stack pointer;
    /// slot 0 is written as zero.
    pub regs: [usize; 32],
    /// Machine status register.
    pub mstatus: usize,
    /// Machine exception program counter.
    pub mepc: usize,
    /// Machine trap cause.
    pub mcause: usize,
    /// Machine trap value.
    pub mtval: usize,
}

impl TrapFrame {
    /// Copies IRQ sampling values from this saved machine image.
    pub fn interrupted_context(&self) -> crate::trap::InterruptedContext {
        use crate::trap::{InterruptedContext, InterruptedPrivilege};

        InterruptedContext {
            pc: self.ip(),
            sp: self.regs[2],
            fp: self.regs[8],
            privilege: InterruptedPrivilege::Kernel,
        }
    }

    /// Returns the privilege domain represented by this register image.
    pub const fn origin(&self) -> crate::TrapOrigin {
        crate::TrapOrigin::Kernel
    }

    /// Gets the 0th syscall argument.
    pub const fn arg0(&self) -> usize {
        self.regs[10]
    }

    /// Sets the 0th syscall argument.
    pub const fn set_arg0(&mut self, a0: usize) {
        self.regs[10] = a0;
    }

    /// Gets the 1st syscall argument.
    pub const fn arg1(&self) -> usize {
        self.regs[11]
    }

    /// Sets the 1st syscall argument.
    pub const fn set_arg1(&mut self, a1: usize) {
        self.regs[11] = a1;
    }

    /// Gets the 2nd syscall argument.
    pub const fn arg2(&self) -> usize {
        self.regs[12]
    }

    /// Sets the 2nd syscall argument.
    pub const fn set_arg2(&mut self, a2: usize) {
        self.regs[12] = a2;
    }

    /// Gets the 3rd syscall argument.
    pub const fn arg3(&self) -> usize {
        self.regs[13]
    }

    /// Sets the 3rd syscall argument.
    pub const fn set_arg3(&mut self, a3: usize) {
        self.regs[13] = a3;
    }

    /// Gets the 4th syscall argument.
    pub const fn arg4(&self) -> usize {
        self.regs[14]
    }

    /// Sets the 4th syscall argument.
    pub const fn set_arg4(&mut self, a4: usize) {
        self.regs[14] = a4;
    }

    /// Gets the 5th syscall argument.
    pub const fn arg5(&self) -> usize {
        self.regs[15]
    }

    /// Sets the 5th syscall argument.
    pub const fn set_arg5(&mut self, a5: usize) {
        self.regs[15] = a5;
    }

    /// Gets the syscall number.
    pub const fn sysno(&self) -> usize {
        self.regs[17]
    }

    /// Sets the syscall number.
    pub const fn set_sysno(&mut self, a7: usize) {
        self.regs[17] = a7;
    }

    /// Gets the instruction pointer.
    pub const fn ip(&self) -> usize {
        self.mepc
    }

    /// Sets the instruction pointer.
    pub const fn set_ip(&mut self, pc: usize) {
        self.mepc = pc;
    }

    /// Gets the stack pointer.
    pub const fn sp(&self) -> usize {
        self.regs[2]
    }

    /// Sets the stack pointer.
    pub const fn set_sp(&mut self, sp: usize) {
        self.regs[2] = sp;
    }

    /// Gets the return value register.
    pub const fn retval(&self) -> usize {
        self.regs[10]
    }

    /// Sets the return value register.
    pub const fn set_retval(&mut self, a0: usize) {
        self.regs[10] = a0;
    }

    /// Sets the return address.
    pub const fn set_ra(&mut self, ra: usize) {
        self.regs[1] = ra;
    }

    /// Gets the TLS area.
    pub const fn tls(&self) -> usize {
        self.regs[4]
    }

    /// Sets the TLS area.
    pub const fn set_tls(&mut self, tls_area: usize) {
        self.regs[4] = tls_area;
    }

    /// Copies the machine registers needed by a runtime stack unwinder.
    pub fn backtrace_registers(&self) -> crate::trap::BacktraceRegisters {
        crate::trap::BacktraceRegisters::new(self.regs[8], self.mepc, self.regs[1])
    }
}

/// Saved hardware states of a task.
///
/// The context includes the callee-saved integer registers, the stack pointer
/// and return address, the task-owned current/TLS words, and the machine
/// `mepc` / `mstatus` image. `switch_to` is a cooperative machine-mode handoff:
/// callers keep interrupts masked and enter it without a live trap frame.
#[repr(C)]
#[derive(Debug, Default)]
#[cfg(feature = "context")]
pub struct TaskContext {
    /// Return address (x1); the entry point for a new task.
    pub ra: usize,
    /// Stack pointer (x2).
    pub sp: usize,
    /// Saved frame pointer (x8).
    pub s0: usize,
    /// Saved callee-saved register (x9).
    pub s1: usize,
    /// Saved callee-saved register (x18).
    pub s2: usize,
    /// Saved callee-saved register (x19).
    pub s3: usize,
    /// Saved callee-saved register (x20).
    pub s4: usize,
    /// Saved callee-saved register (x21).
    pub s5: usize,
    /// Saved callee-saved register (x22).
    pub s6: usize,
    /// Saved callee-saved register (x23).
    pub s7: usize,
    /// Saved callee-saved register (x24).
    pub s8: usize,
    /// Saved callee-saved register (x25).
    pub s9: usize,
    /// Saved callee-saved register (x26).
    pub s10: usize,
    /// Saved callee-saved register (x27).
    pub s11: usize,
    /// Architecture-neutral current-header and kernel-TLS switch state.
    task_local: TaskLocalState,
    /// Machine exception program counter saved by the handoff.
    pub mepc: usize,
    /// Machine status register saved by the handoff.
    pub mstatus: usize,
}

#[cfg(feature = "context")]
const _: () = {
    assert!(size_of::<KernelTlsBase>() == size_of::<usize>());
    assert!(align_of::<KernelTlsBase>() == align_of::<usize>());
    assert!(offset_of!(TaskContext, ra) == 0);
    assert!(offset_of!(TaskContext, sp) == offset_of!(TaskContext, ra) + size_of::<usize>());
    assert!(offset_of!(TaskContext, task_local) % size_of::<usize>() == 0);
    assert!(
        offset_of!(TaskContext, mepc)
            == offset_of!(TaskContext, task_local) + 2 * size_of::<usize>()
    );
    // ra, sp, s0..s11, the two current/TLS words, mepc and mstatus.
    assert!(size_of::<TaskContext>() == 18 * size_of::<usize>());
    assert!(offset_of!(TaskContext, mepc) == 16 * size_of::<usize>());
    assert!(offset_of!(TaskContext, mstatus) == 17 * size_of::<usize>());
};

#[cfg(feature = "context")]
impl TaskContext {
    /// Creates a dummy context for a new task.
    ///
    /// The context is filled by [`switch_to`](Self::switch_to) for the running
    /// task and by [`init`](TaskContext::init) for a new task.
    pub fn new() -> Self {
        Self::default()
    }

    /// Initializes the context for a new task, with the given entry point,
    /// machine stack, and kernel TLS area.
    pub fn init(&mut self, entry: usize, kstack_top: VirtAddr, tls_area: KernelTlsBase) {
        self.sp = kstack_top.as_usize();
        self.ra = entry;
        self.mepc = entry;
        self.mstatus = MSTATUS_MPP_MACHINE;
        self.task_local.set_kernel_tls(tls_area);
    }

    /// Sets the pinned task-owned runtime task anchor.
    pub fn set_task_anchor(&mut self, header: TaskAnchor) {
        self.task_local.set_task_anchor(header);
    }

    /// Returns the configured task-owned runtime task anchor.
    pub const fn task_anchor(&self) -> Option<TaskAnchor> {
        self.task_local.task_anchor()
    }

    /// Completes any architecture-specific work before current-context publication.
    pub fn prepare_switch_to(&mut self, _next_ctx: &Self) {}

    /// Performs only the final GPR/current/TLS transfer.
    ///
    /// # Safety
    ///
    /// Scheduling must be serialized, the next current anchor published, and
    /// interrupts masked. Both contexts and their anchors must remain pinned
    /// and alive. IRQs must remain disabled from publication through this call,
    /// with no intervening fallible or ownership-sensitive work.
    #[inline(always)]
    pub unsafe fn switch_to(&mut self, next_ctx: &Self) {
        unsafe { context_switch_raw(self, next_ctx) }
    }
}

/// Machine previous-privilege field set to Machine in a restored context.
#[cfg(feature = "context")]
const MSTATUS_MPP_MACHINE: usize = 3 << 11;

/// Word index of the task-owned register the switch publishes into `tp`.
#[cfg(feature = "context")]
const TP_INDEX: usize = {
    let task_local = core::mem::offset_of!(TaskContext, task_local);
    let register = if cfg!(kernel_tls) {
        core::mem::offset_of!(TaskLocalState, kernel_tls)
    } else {
        core::mem::offset_of!(TaskLocalState, context_header)
    };
    (task_local + register) / core::mem::size_of::<usize>()
};

#[unsafe(naked)]
#[cfg(feature = "context")]
unsafe extern "C" fn context_switch_raw(_current_task: &mut TaskContext, _next_task: &TaskContext) {
    naked_asm!(
        include_asm_macros!(),
        "
        // Save the caller-owned general state and the machine trap image.
        STR     ra, a0, {ra_index}
        STR     sp, a0, {sp_index}
        STR     s0, a0, {s0_index}
        STR     s1, a0, {s1_index}
        STR     s2, a0, {s2_index}
        STR     s3, a0, {s3_index}
        STR     s4, a0, {s4_index}
        STR     s5, a0, {s5_index}
        STR     s6, a0, {s6_index}
        STR     s7, a0, {s7_index}
        STR     s8, a0, {s8_index}
        STR     s9, a0, {s9_index}
        STR     s10, a0, {s10_index}
        STR     s11, a0, {s11_index}
        STR     tp, a0, {tp_index}
        csrr    t0, mepc
        STR     t0, a0, {mepc_index}
        csrr    t0, mstatus
        STR     t0, a0, {mstatus_index}

        // Restore the next task, publishing tp as the last memory-derived word.
        LDR     s11, a1, {s11_index}
        LDR     s10, a1, {s10_index}
        LDR     s9, a1, {s9_index}
        LDR     s8, a1, {s8_index}
        LDR     s7, a1, {s7_index}
        LDR     s6, a1, {s6_index}
        LDR     s5, a1, {s5_index}
        LDR     s4, a1, {s4_index}
        LDR     s3, a1, {s3_index}
        LDR     s2, a1, {s2_index}
        LDR     s1, a1, {s1_index}
        LDR     s0, a1, {s0_index}
        LDR     sp, a1, {sp_index}
        LDR     tp, a1, {tp_index}
        LDR     ra, a1, {ra_index}
        LDR     t0, a1, {mepc_index}
        csrw    mepc, t0
        LDR     t0, a1, {mstatus_index}
        // Single write: the saved value is masked to keep MIE clear across the
        // write itself and forced to MPP=Machine, so a pending interrupt cannot
        // be taken against a half-restored context.
        li      t1, 8
        not     t1, t1
        and     t0, t0, t1
        li      t1, {mpp_machine}
        or      t0, t0, t1
        csrw    mstatus, t0
        ret",
        ra_index = const offset_of!(TaskContext, ra) / size_of::<usize>(),
        sp_index = const offset_of!(TaskContext, sp) / size_of::<usize>(),
        s0_index = const offset_of!(TaskContext, s0) / size_of::<usize>(),
        s1_index = const offset_of!(TaskContext, s1) / size_of::<usize>(),
        s2_index = const offset_of!(TaskContext, s2) / size_of::<usize>(),
        s3_index = const offset_of!(TaskContext, s3) / size_of::<usize>(),
        s4_index = const offset_of!(TaskContext, s4) / size_of::<usize>(),
        s5_index = const offset_of!(TaskContext, s5) / size_of::<usize>(),
        s6_index = const offset_of!(TaskContext, s6) / size_of::<usize>(),
        s7_index = const offset_of!(TaskContext, s7) / size_of::<usize>(),
        s8_index = const offset_of!(TaskContext, s8) / size_of::<usize>(),
        s9_index = const offset_of!(TaskContext, s9) / size_of::<usize>(),
        s10_index = const offset_of!(TaskContext, s10) / size_of::<usize>(),
        s11_index = const offset_of!(TaskContext, s11) / size_of::<usize>(),
        tp_index = const TP_INDEX,
        mpp_machine = const MSTATUS_MPP_MACHINE,
        mepc_index = const offset_of!(TaskContext, mepc) / size_of::<usize>(),
        mstatus_index = const offset_of!(TaskContext, mstatus) / size_of::<usize>(),
    )
}
