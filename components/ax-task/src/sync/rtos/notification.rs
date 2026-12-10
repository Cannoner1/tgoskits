//! FreeRTOS-style direct-to-task 32-bit notification mailbox with `FromISR` support.

use alloc::sync::Arc;
use core::{sync::atomic::Ordering, time::Duration};

use ax_rtos_core::{NotificationCore, NotificationState, NotifyWaiter, WaitSlotEntry};

use super::{FromIsrOutcome, NotifyAction, ProdSync, RtosError, TaskWakeTarget};
use crate::{
    runtime::task_runtime,
    sync::RawSpinLock,
    thread::current::{self, CurrentParkStart},
    time::MonotonicDeadline,
};

/// Lightweight direct-to-task 32-bit notification primitive modeled after
/// FreeRTOS task notifications (`xTaskNotify` / `xTaskNotifyWait` / `ulTaskNotifyTake`).
///
/// Matches the FreeRTOS single-consumer contract: at most one task may wait or
/// take on a given `TaskNotification` at a time. A concurrent second waiter
/// fails fast with [`RtosError::WaiterAlreadyRegistered`] without clobbering
/// the active waiter or its pending notification value.
pub struct TaskNotification {
    core: NotificationCore<TaskWakeTarget, ProdSync>,
}

impl TaskNotification {
    /// Creates a new notification mailbox initialized to `0` and not pending.
    pub const fn new() -> Self {
        Self {
            core: NotificationCore::from_lock(RawSpinLock::new(NotificationState::new())),
        }
    }

    /// Returns the current raw 32-bit notification value without consuming pending state.
    pub fn peek_value(&self) -> u32 {
        self.core.state.lock_irqsave().value
    }

    /// Reports whether a notification is currently pending.
    pub fn is_pending(&self) -> bool {
        self.core.state.lock_irqsave().pending
    }

    /// Delivers a notification using `action` from task context.
    pub fn notify(&self, action: NotifyAction) -> Result<(), RtosError> {
        self.notify_from_isr(action).map(|_| ())
    }

    /// Delivers a notification from hard IRQ or task context without allocating or sleeping.
    pub fn notify_from_isr(&self, action: NotifyAction) -> Result<FromIsrOutcome, RtosError> {
        self.core
            .notify_and_wake(action, |_| {})
            .map_err(Into::into)
    }

    /// Waits for a notification (FreeRTOS `xTaskNotifyWait` semantics).
    ///
    /// If no notification is already pending on entry, clears `clear_on_entry`
    /// bits before sleeping. Once a notification is observed, returns the value
    /// prior to applying `clear_on_exit` and clears the pending flag.
    ///
    /// Returns [`RtosError::WaiterAlreadyRegistered`] if another task is already
    /// actively waiting on this notification.
    pub fn wait(
        &self,
        clear_on_entry: u32,
        clear_on_exit: u32,
        timeout: Option<Duration>,
    ) -> Result<u32, RtosError> {
        let deadline = match timeout {
            Some(dur) if dur.is_zero() => {
                return self
                    .core
                    .try_wait_zero_timeout(clear_on_entry, clear_on_exit)
                    .map_err(Into::into);
            }
            Some(dur) => Some(task_runtime::monotonic_now().deadline_after(dur)),
            None => None,
        };
        self.wait_inner(clear_on_entry, clear_on_exit, deadline)
    }

    /// Waits until a notification arrives or `deadline` expires.
    pub fn wait_until(
        &self,
        clear_on_entry: u32,
        clear_on_exit: u32,
        deadline: MonotonicDeadline,
    ) -> Result<u32, RtosError> {
        self.wait_inner(clear_on_entry, clear_on_exit, Some(deadline))
    }

    /// Waits for a non-zero notification count (FreeRTOS `ulTaskNotifyTake` semantics).
    ///
    /// Returns the count before decrementing (or zeroing when `clear_count_on_exit` is true).
    /// Returns [`RtosError::WaiterAlreadyRegistered`] if another task is already
    /// actively waiting on this notification.
    pub fn take(
        &self,
        clear_count_on_exit: bool,
        timeout: Option<Duration>,
    ) -> Result<u32, RtosError> {
        let deadline = match timeout {
            Some(dur) if dur.is_zero() => {
                return self
                    .core
                    .try_take_zero_timeout(clear_count_on_exit)
                    .map_err(Into::into);
            }
            Some(dur) => Some(task_runtime::monotonic_now().deadline_after(dur)),
            None => None,
        };
        self.take_inner(clear_count_on_exit, deadline)
    }

    fn wait_inner(
        &self,
        clear_on_entry: u32,
        clear_on_exit: u32,
        deadline: Option<MonotonicDeadline>,
    ) -> Result<u32, RtosError> {
        current::validate_blocking_context()?;
        match self.core.enter_wait_slot(clear_on_entry, clear_on_exit)? {
            WaitSlotEntry::Consumed(observed) => return Ok(observed),
            WaitSlotEntry::AcquiredSlot => {}
        }
        let _active_waiter = ActiveWaiterGuard { notification: self };

        let wake = current::current_thread_handle()?.wake_handle();
        loop {
            if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                return Err(RtosError::TimedOut);
            }
            let registration = NotifyWaiterRegistration {
                notification: self,
                waiter: Arc::new(NotifyWaiter::new(TaskWakeTarget(wake.clone()))),
            };
            if let Some(observed) = self
                .core
                .try_consume_wait_or_register(clear_on_exit, &registration.waiter)
            {
                return Ok(observed);
            }
            loop {
                if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                    return Err(RtosError::TimedOut);
                }
                if registration.waiter.notified.load(Ordering::Acquire) {
                    break;
                }
                let CurrentParkStart::Prepared(mut park) = current::begin_current_park()? else {
                    continue;
                };
                let ready = {
                    let state = self.core.state.lock_irqsave();
                    state.pending || registration.waiter.notified.load(Ordering::Acquire)
                };
                if ready {
                    park.cancel()?;
                    break;
                }
                if let Some(dl) = deadline
                    && let Err(error) = park.arm_deadline(dl)
                {
                    park.cancel()?;
                    return Err(RtosError::Task(error));
                }
                park.commit()?;
            }
            drop(registration);
            if let Some(observed) = self.core.try_consume_wait(clear_on_exit) {
                return Ok(observed);
            }
        }
    }

    fn take_inner(
        &self,
        clear_count_on_exit: bool,
        deadline: Option<MonotonicDeadline>,
    ) -> Result<u32, RtosError> {
        current::validate_blocking_context()?;
        match self.core.enter_take_slot(clear_count_on_exit)? {
            WaitSlotEntry::Consumed(count) => return Ok(count),
            WaitSlotEntry::AcquiredSlot => {}
        }
        let _active_waiter = ActiveWaiterGuard { notification: self };

        let wake = current::current_thread_handle()?.wake_handle();
        loop {
            if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                return Err(RtosError::TimedOut);
            }
            let registration = NotifyWaiterRegistration {
                notification: self,
                waiter: Arc::new(NotifyWaiter::new(TaskWakeTarget(wake.clone()))),
            };
            if let Some(count) = self
                .core
                .try_consume_take_or_register(clear_count_on_exit, &registration.waiter)
            {
                return Ok(count);
            }
            loop {
                if deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl)) {
                    return Err(RtosError::TimedOut);
                }
                if registration.waiter.notified.load(Ordering::Acquire) {
                    break;
                }
                let CurrentParkStart::Prepared(mut park) = current::begin_current_park()? else {
                    continue;
                };
                let ready = {
                    let state = self.core.state.lock_irqsave();
                    state.value > 0 || registration.waiter.notified.load(Ordering::Acquire)
                };
                if ready {
                    park.cancel()?;
                    break;
                }
                if let Some(dl) = deadline
                    && let Err(error) = park.arm_deadline(dl)
                {
                    park.cancel()?;
                    return Err(RtosError::Task(error));
                }
                park.commit()?;
            }
            drop(registration);
            if let Some(count) = self.core.try_consume_take(clear_count_on_exit) {
                return Ok(count);
            }
        }
    }
}

impl Default for TaskNotification {
    fn default() -> Self {
        Self::new()
    }
}

struct ActiveWaiterGuard<'a> {
    notification: &'a TaskNotification,
}

impl Drop for ActiveWaiterGuard<'_> {
    fn drop(&mut self) {
        self.notification.core.release_wait_slot();
    }
}

struct NotifyWaiterRegistration<'a> {
    notification: &'a TaskNotification,
    waiter: Arc<NotifyWaiter<TaskWakeTarget, ProdSync>>,
}

impl Drop for NotifyWaiterRegistration<'_> {
    fn drop(&mut self) {
        self.notification
            .core
            .cancel_waiter_registration(&self.waiter);
    }
}
