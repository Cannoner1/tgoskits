//! Bounded priority-ordered message queue with hard-IRQ-safe `FromISR` paths.

use alloc::sync::Arc;
use core::{sync::atomic::Ordering, time::Duration};

use ax_rtos_core::{QueueCore, QueueWaiter, QueueWaiterKind};

use super::{FromIsrOutcome, ProdSync, RtosError, TaskWakeTarget};
use crate::{
    runtime::{lock::PreemptScope, task_runtime},
    thread::current::{self, CurrentParkStart},
    time::MonotonicDeadline,
};

/// Error returned by [`RtQueue`] operations, preserving unsent values on failure.
#[derive(Debug, thiserror::Error)]
pub enum RtQueueError<T> {
    /// The queue had no free space (for `try_send*`) or timed out while full.
    #[error("RTOS queue is full")]
    Full(T),
    /// The queue had no item (for `try_recv*`) or timed out while empty.
    #[error("RTOS queue is empty")]
    Empty,
    /// The blocking send timed out before a slot became available.
    #[error("RTOS queue send timed out")]
    SendTimedOut(T),
    /// The blocking receive timed out before an item became available.
    #[error("RTOS queue receive timed out")]
    RecvTimedOut,
    /// The underlying scheduler rejected the caller context or park transaction.
    #[error(transparent)]
    Task(#[from] crate::thread::TaskError),
}

impl<T> From<RtQueueError<T>> for RtosError {
    fn from(error: RtQueueError<T>) -> Self {
        match error {
            RtQueueError::Full(_) | RtQueueError::Empty => Self::WouldBlock,
            RtQueueError::SendTimedOut(_) | RtQueueError::RecvTimedOut => Self::TimedOut,
            RtQueueError::Task(err) => Self::Task(err),
        }
    }
}

/// Fixed-capacity RTOS message queue with priority-ordered blocking waiters and
/// allocation-free `FromISR` non-blocking operations.
pub struct RtQueue<T> {
    core: QueueCore<T, TaskWakeTarget, ProdSync>,
}

impl<T> RtQueue<T> {
    /// Creates a bounded queue with pre-allocated storage for `capacity` items.
    ///
    /// # Panics
    ///
    /// Panics if `capacity == 0`.
    pub fn new(capacity: usize) -> Self {
        Self {
            core: QueueCore::new(capacity),
        }
    }

    /// Returns the fixed capacity of this queue.
    pub fn capacity(&self) -> usize {
        self.core.state.lock_irqsave().capacity
    }

    /// Returns the current number of buffered items.
    pub fn len(&self) -> usize {
        self.core.state.lock_irqsave().buffer.len()
    }

    /// Reports whether the queue currently holds no items.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Reports whether the queue is currently full.
    pub fn is_full(&self) -> bool {
        let state = self.core.state.lock_irqsave();
        state.buffer.len() >= state.capacity
    }

    /// Clones the oldest item without removing it, if the queue is non-empty.
    pub fn peek(&self) -> Option<T>
    where
        T: Clone,
    {
        self.core.state.lock_irqsave().buffer.front().cloned()
    }

    /// Attempts to enqueue `item` without blocking. Safe in both task and hard IRQ contexts.
    pub fn try_send(&self, item: T) -> Result<(), RtQueueError<T>> {
        self.try_send_from_isr(item).map(|_| ())
    }

    /// Attempts to enqueue `item` from hard IRQ or task context without allocating or sleeping.
    ///
    /// If a receiver is blocked, wakes the highest-priority waiting receiver and
    /// reports whether that receiver outranks the interrupted context.
    pub fn try_send_from_isr(&self, item: T) -> Result<FromIsrOutcome, RtQueueError<T>> {
        let _preempt = PreemptScope::enter();
        self.core
            .try_send_and_wake(item, |_| {})
            .map_err(RtQueueError::Full)
    }

    /// Attempts to dequeue an item without blocking. Safe in both task and hard IRQ contexts.
    pub fn try_recv(&self) -> Result<T, RtQueueError<()>> {
        self.try_recv_from_isr().map(|(item, _)| item)
    }

    /// Attempts to dequeue an item from hard IRQ or task context without allocating or sleeping.
    ///
    /// If a sender is blocked, wakes the highest-priority waiting sender and
    /// reports whether that sender outranks the interrupted context.
    pub fn try_recv_from_isr(&self) -> Result<(T, FromIsrOutcome), RtQueueError<()>> {
        let _preempt = PreemptScope::enter();
        self.core
            .try_recv_and_wake(|_| {})
            .ok_or(RtQueueError::Empty)
    }

    /// Blocks in task context until `item` is enqueued.
    pub fn send(&self, item: T) -> Result<(), RtQueueError<T>> {
        self.send_inner(item, None)
    }

    /// Blocks in task context until `item` is enqueued or `timeout` elapses.
    pub fn send_timeout(&self, item: T, timeout: Duration) -> Result<(), RtQueueError<T>> {
        if timeout.is_zero() {
            return self.try_send(item).map_err(|err| match err {
                RtQueueError::Full(v) => RtQueueError::SendTimedOut(v),
                other => other,
            });
        }
        let deadline = task_runtime::monotonic_now().deadline_after(timeout);
        self.send_inner(item, Some(deadline))
    }

    /// Blocks in task context until `item` is enqueued or `deadline` is reached.
    pub fn send_until(&self, item: T, deadline: MonotonicDeadline) -> Result<(), RtQueueError<T>> {
        self.send_inner(item, Some(deadline))
    }

    /// Blocks in task context until an item is dequeued.
    pub fn recv(&self) -> Result<T, RtQueueError<()>> {
        self.recv_inner(None)
    }

    /// Blocks in task context until an item is dequeued or `timeout` elapses.
    pub fn recv_timeout(&self, timeout: Duration) -> Result<T, RtQueueError<()>> {
        if timeout.is_zero() {
            return self.try_recv().map_err(|err| match err {
                RtQueueError::Empty => RtQueueError::RecvTimedOut,
                other => other,
            });
        }
        let deadline = task_runtime::monotonic_now().deadline_after(timeout);
        self.recv_inner(Some(deadline))
    }

    /// Blocks in task context until an item is dequeued or `deadline` is reached.
    pub fn recv_until(&self, deadline: MonotonicDeadline) -> Result<T, RtQueueError<()>> {
        self.recv_inner(Some(deadline))
    }

    fn send_inner(
        &self,
        mut item: T,
        deadline: Option<MonotonicDeadline>,
    ) -> Result<(), RtQueueError<T>> {
        current::validate_blocking_context()?;
        match self.try_send(item) {
            Ok(()) => return Ok(()),
            Err(RtQueueError::Full(returned)) => item = returned,
            Err(other) => return Err(other),
        }

        let wake = current::current_thread_handle()?.wake_handle();
        loop {
            if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                return Err(RtQueueError::SendTimedOut(item));
            }
            let registration = QueueWaiterRegistration {
                queue: self,
                kind: QueueWaiterKind::Send,
                waiter: Arc::new(QueueWaiter::new(TaskWakeTarget(wake.clone()))),
            };
            match self
                .core
                .try_send_or_enqueue(item, &registration.waiter, |_| {})
            {
                Ok(()) => return Ok(()),
                Err(returned) => item = returned,
            }

            loop {
                if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                    return Err(RtQueueError::SendTimedOut(item));
                }
                if registration.waiter.notified.load(Ordering::Acquire) {
                    // Registration Drop awaits handoff_complete before releasing Arc.
                    break;
                }
                let CurrentParkStart::Prepared(mut park) = current::begin_current_park()? else {
                    continue;
                };
                let should_cancel = {
                    let state = self.core.state.lock_irqsave();
                    state.buffer.len() < state.capacity
                        || registration.waiter.notified.load(Ordering::Acquire)
                };
                if should_cancel {
                    park.cancel()?;
                    break;
                }
                if let Some(dl) = deadline
                    && let Err(error) = park.arm_deadline(dl)
                {
                    park.cancel()?;
                    return Err(RtQueueError::Task(error));
                }
                park.commit()?;
            }
            drop(registration);
            match self.try_send(item) {
                Ok(()) => return Ok(()),
                Err(RtQueueError::Full(returned)) => item = returned,
                Err(other) => return Err(other),
            }
        }
    }

    fn recv_inner(&self, deadline: Option<MonotonicDeadline>) -> Result<T, RtQueueError<()>> {
        current::validate_blocking_context()?;
        match self.try_recv() {
            Ok(item) => return Ok(item),
            Err(RtQueueError::Empty) => {}
            Err(other) => return Err(other),
        }

        let wake = current::current_thread_handle()?.wake_handle();
        loop {
            if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                return Err(RtQueueError::RecvTimedOut);
            }
            let registration = QueueWaiterRegistration {
                queue: self,
                kind: QueueWaiterKind::Recv,
                waiter: Arc::new(QueueWaiter::new(TaskWakeTarget(wake.clone()))),
            };
            if let Some(item) = self.core.try_recv_or_enqueue(&registration.waiter, |_| {}) {
                return Ok(item);
            }

            loop {
                if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                    return Err(RtQueueError::RecvTimedOut);
                }
                if registration.waiter.notified.load(Ordering::Acquire) {
                    break;
                }
                let CurrentParkStart::Prepared(mut park) = current::begin_current_park()? else {
                    continue;
                };
                let should_cancel = {
                    let state = self.core.state.lock_irqsave();
                    !state.buffer.is_empty() || registration.waiter.notified.load(Ordering::Acquire)
                };
                if should_cancel {
                    park.cancel()?;
                    break;
                }
                if let Some(dl) = deadline
                    && let Err(error) = park.arm_deadline(dl)
                {
                    park.cancel()?;
                    return Err(RtQueueError::Task(error));
                }
                park.commit()?;
            }
            drop(registration);
            match self.try_recv() {
                Ok(item) => return Ok(item),
                Err(RtQueueError::Empty) => {}
                Err(other) => return Err(other),
            }
        }
    }
}

struct QueueWaiterRegistration<'a, T> {
    queue: &'a RtQueue<T>,
    kind: QueueWaiterKind,
    waiter: Arc<QueueWaiter<TaskWakeTarget, ProdSync>>,
}

impl<T> Drop for QueueWaiterRegistration<'_, T> {
    fn drop(&mut self) {
        self.queue
            .core
            .cancel_waiter_registration(self.kind, &self.waiter);
    }
}
