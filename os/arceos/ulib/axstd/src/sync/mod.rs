//! Useful synchronization primitives.

#[cfg(feature = "alloc")]
#[doc(no_inline)]
pub use alloc::sync::{Arc, Weak};
#[doc(no_inline)]
pub use core::sync::atomic;

pub use ax_runtime::task::{
    sync::{
        EventGroup, EventMatch, Queue, Semaphore, SemaphoreError, TaskNotification,
        dump_lockdep_trace, irq::IrqWaitCell, set_lockdep_trace_enabled,
    },
    time::MonotonicDeadline,
};

mod mutex;

pub use self::mutex::{Mutex, MutexGuard}; // never used in IRQ context
