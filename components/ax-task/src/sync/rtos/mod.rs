//! FreeRTOS-style real-time IPC and synchronization primitives built on `ax-task`.
//!
//! All blocking primitives in this module wake blocked waiters in effective
//! scheduling-priority order (`Deadline` > `FIFO`/`RR` 99..=1 > `Fair`), with
//! FIFO tie-breaking among equal-urgency tasks. Every `*_from_isr` entry point
//! uses raw IRQ-saving locks and pre-allocated waiter state so it never sleeps,
//! never allocates, and never drops the final owning `Arc` inside hard IRQ context.

pub(crate) struct ProdSync;

impl ax_rtos_core::SyncBackend for ProdSync {
    type Lock<T> = crate::sync::RawSpinLock<T>;
    type LockGuard<'a, T: 'a> = crate::sync::RawSpinLockIrqSaveGuard<'a, T>;
    type Arc<T> = alloc::sync::Arc<T>;
    type AtomicBool = core::sync::atomic::AtomicBool;
    type AtomicU32 = core::sync::atomic::AtomicU32;
    type PreemptGuard = crate::runtime::lock::PreemptScope;

    #[inline]
    fn new_lock<T>(value: T) -> Self::Lock<T> {
        crate::sync::RawSpinLock::new(value)
    }

    #[inline]
    fn lock_irqsave<T>(lock: &Self::Lock<T>) -> Self::LockGuard<'_, T> {
        lock.lock_irqsave()
    }

    #[inline]
    fn new_arc<T>(value: T) -> Self::Arc<T> {
        alloc::sync::Arc::new(value)
    }

    #[inline]
    fn arc_ptr_eq<T>(a: &Self::Arc<T>, b: &Self::Arc<T>) -> bool {
        alloc::sync::Arc::ptr_eq(a, b)
    }

    #[inline]
    fn new_atomic_bool(value: bool) -> Self::AtomicBool {
        core::sync::atomic::AtomicBool::new(value)
    }

    #[inline]
    fn load_bool(atom: &Self::AtomicBool, order: core::sync::atomic::Ordering) -> bool {
        atom.load(order)
    }

    #[inline]
    fn store_bool(atom: &Self::AtomicBool, value: bool, order: core::sync::atomic::Ordering) {
        atom.store(value, order);
    }

    #[inline]
    fn new_atomic_u32(value: u32) -> Self::AtomicU32 {
        core::sync::atomic::AtomicU32::new(value)
    }

    #[inline]
    fn load_u32(atom: &Self::AtomicU32, order: core::sync::atomic::Ordering) -> u32 {
        atom.load(order)
    }

    #[inline]
    fn store_u32(atom: &Self::AtomicU32, value: u32, order: core::sync::atomic::Ordering) {
        atom.store(value, order);
    }

    #[inline]
    fn enter_preempt_scope() -> Self::PreemptGuard {
        crate::runtime::lock::PreemptScope::enter()
    }

    #[inline]
    fn spin_yield() {
        core::hint::spin_loop();
    }
}

mod event_group;
mod notification;
mod queue;
mod timer;

pub use ax_rtos_core::{EventWaitMode, FromIsrOutcome, NotifyAction};
pub use event_group::EventGroup;
pub use notification::TaskNotification;
pub use queue::{RtQueue, RtQueueError};
pub use timer::{SoftwareTimer, TimerMode};

use crate::thread::{SchedulingUrgency, TaskError, ThreadWakeHandle};

/// Errors returned by FreeRTOS-style RTOS primitives.
#[derive(Debug, thiserror::Error)]
pub enum RtosError {
    /// The blocking wait expired before the condition or item became available.
    #[error("RTOS wait timed out")]
    TimedOut,
    /// A non-blocking operation could not proceed immediately.
    #[error("RTOS operation would block")]
    WouldBlock,
    /// The caller passed an invalid argument (for example zero capacity or mask).
    #[error("invalid RTOS argument")]
    InvalidArgument,
    /// `NotifyAction::SetValueWithoutOverwrite` found an unread notification pending.
    #[error("task notification already pending")]
    ValueNotOverwritten,
    /// Another task is already waiting on this single-consumer [`TaskNotification`].
    #[error("task notification already has an active waiter")]
    WaiterAlreadyRegistered,
    /// The underlying scheduler rejected the caller context or park transaction.
    #[error(transparent)]
    Task(#[from] TaskError),
}

impl From<ax_rtos_core::CoreNotifyError> for RtosError {
    fn from(error: ax_rtos_core::CoreNotifyError) -> Self {
        match error {
            ax_rtos_core::CoreNotifyError::ValueNotOverwritten => Self::ValueNotOverwritten,
            ax_rtos_core::CoreNotifyError::WaiterAlreadyRegistered => Self::WaiterAlreadyRegistered,
            ax_rtos_core::CoreNotifyError::TimedOut => Self::TimedOut,
        }
    }
}

pub(crate) fn compute_higher_priority_woken(woken: &ThreadWakeHandle) -> bool {
    let woken_urgency = woken.waiter_urgency();
    match crate::thread::current::current_thread_core_arc() {
        Ok(current) => woken_urgency < current.waiter_urgency(),
        Err(_) => true,
    }
}

pub(crate) struct TaskWakeTarget(pub(crate) ThreadWakeHandle);

impl ax_rtos_core::WakeTarget for TaskWakeTarget {
    type Urgency = SchedulingUrgency;

    #[inline]
    fn urgency(&self) -> Self::Urgency {
        self.0.waiter_urgency()
    }

    #[inline]
    fn wake(&self) {
        self.0.wake();
    }

    #[inline]
    fn is_higher_priority_than_current(&self) -> bool {
        compute_higher_priority_woken(&self.0)
    }
}
