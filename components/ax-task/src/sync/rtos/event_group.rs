//! FreeRTOS-style 32-bit event group with priority-ordered wake and `FromISR` support.

use alloc::sync::Arc;
use core::{sync::atomic::Ordering, time::Duration};

use ax_rtos_core::{EventGroupCore, EventGroupState, EventWaiter};

use super::{EventWaitMode, FromIsrOutcome, ProdSync, RtosError, TaskWakeTarget};
use crate::{
    runtime::task_runtime,
    sync::RawSpinLock,
    thread::current::{self, CurrentParkStart},
    time::MonotonicDeadline,
};

/// 32-bit RTOS event flag group supporting `WaitAny` / `WaitAll`, atomic
/// `clear_on_exit`, priority-ordered wakeup, and allocation-free `set_bits_from_isr`.
pub struct EventGroup {
    core: EventGroupCore<TaskWakeTarget, ProdSync>,
}

impl EventGroup {
    /// Creates a new event group with all bits initially cleared.
    pub const fn new() -> Self {
        Self::with_bits(0)
    }

    /// Creates a new event group initialized with `initial_bits`.
    pub const fn with_bits(initial_bits: u32) -> Self {
        Self {
            core: EventGroupCore::from_lock(RawSpinLock::new(EventGroupState::new(initial_bits))),
        }
    }

    /// Returns the current event bitmask. Safe in both task and IRQ contexts.
    pub fn get_bits(&self) -> u32 {
        self.core.state.lock_irqsave().bits
    }

    /// Clears the bits specified by `mask` and returns the value prior to clearing.
    pub fn clear_bits(&self, mask: u32) -> u32 {
        let mut state = self.core.state.lock_irqsave();
        let previous = state.bits;
        state.bits &= !mask;
        previous
    }

    /// Sets the bits in `bits`, waking all satisfied waiters in descending
    /// scheduling-priority order, and returns the resulting event bitmask.
    pub fn set_bits(&self, bits: u32) -> u32 {
        self.set_bits_from_isr(bits).0
    }

    /// Sets `bits` synchronously without allocating or sleeping, waking matched
    /// waiters in priority-ordered batches.
    ///
    /// Note: this direct Rust helper scans and wakes satisfied waiters inline,
    /// so its execution time scales with the number of matched waiters. For
    /// standard FreeRTOS O(1) hard-IRQ latency semantics, use the FreeRTOS C
    /// ABI `xEventGroupSetBitsFromISR`, which defers bit updates through a
    /// bounded pre-allocated command queue to a service task.
    pub fn set_bits_from_isr(&self, bits: u32) -> (u32, FromIsrOutcome) {
        self.core.set_bits_and_wake(bits, |_| {})
    }

    /// Blocks until the requested `mask` matches according to `mode` or `timeout` elapses.
    ///
    /// On success, returns the event group bitmask observed at the moment the
    /// wait condition became satisfied (before `clear_on_exit` is applied).
    pub fn wait_bits(
        &self,
        mask: u32,
        mode: EventWaitMode,
        clear_on_exit: bool,
        timeout: Option<Duration>,
    ) -> Result<u32, RtosError> {
        if mask == 0 {
            return Err(RtosError::InvalidArgument);
        }
        let deadline = match timeout {
            Some(dur) if dur.is_zero() => {
                let mut state = self.core.state.lock_irqsave();
                if mode.matches(state.bits, mask) {
                    let observed = state.bits;
                    if clear_on_exit {
                        state.bits &= !mask;
                    }
                    return Ok(observed);
                }
                return Err(RtosError::TimedOut);
            }
            Some(dur) => Some(task_runtime::monotonic_now().deadline_after(dur)),
            None => None,
        };
        self.wait_bits_inner(mask, mode, clear_on_exit, deadline)
    }

    /// Blocks until `mask` matches according to `mode` or `deadline` is reached.
    pub fn wait_bits_until(
        &self,
        mask: u32,
        mode: EventWaitMode,
        clear_on_exit: bool,
        deadline: MonotonicDeadline,
    ) -> Result<u32, RtosError> {
        if mask == 0 {
            return Err(RtosError::InvalidArgument);
        }
        self.wait_bits_inner(mask, mode, clear_on_exit, Some(deadline))
    }

    fn wait_bits_inner(
        &self,
        mask: u32,
        mode: EventWaitMode,
        clear_on_exit: bool,
        deadline: Option<MonotonicDeadline>,
    ) -> Result<u32, RtosError> {
        current::validate_blocking_context()?;
        {
            let mut state = self.core.state.lock_irqsave();
            if mode.matches(state.bits, mask) {
                let observed = state.bits;
                if clear_on_exit {
                    state.bits &= !mask;
                }
                return Ok(observed);
            }
        }

        let registration = EventWaiterRegistration {
            group: self,
            waiter: Arc::new(EventWaiter::new(
                TaskWakeTarget(current::current_thread_handle()?.wake_handle()),
                mask,
                mode,
                clear_on_exit,
            )),
        };

        if let Some(observed) = self.core.check_or_enqueue(&registration.waiter) {
            return Ok(observed);
        }

        loop {
            let expired = deadline.is_some_and(|dl| task_runtime::monotonic_now().reached(dl));
            {
                let mut state = self.core.state.lock_irqsave();
                if registration.waiter.satisfied.load(Ordering::Acquire) {
                    if registration.waiter.handoff_complete.load(Ordering::Acquire) {
                        return Ok(registration.waiter.matched_bits.load(Ordering::Acquire));
                    }
                    drop(state);
                    core::hint::spin_loop();
                    continue;
                }
                if expired {
                    EventGroupCore::remove_waiter_locked(&mut state, &registration.waiter);
                    return Err(RtosError::TimedOut);
                }
            }
            let CurrentParkStart::Prepared(mut park) = current::begin_current_park()? else {
                continue;
            };
            let satisfied = {
                let _state = self.core.state.lock_irqsave();
                registration.waiter.satisfied.load(Ordering::Acquire)
            };
            if satisfied {
                park.cancel()?;
                continue;
            }
            if let Some(dl) = deadline
                && let Err(error) = park.arm_deadline(dl)
            {
                park.cancel()?;
                return Err(RtosError::Task(error));
            }
            park.commit()?;
        }
    }
}

impl Default for EventGroup {
    fn default() -> Self {
        Self::new()
    }
}

struct EventWaiterRegistration<'a> {
    group: &'a EventGroup,
    waiter: Arc<EventWaiter<TaskWakeTarget, ProdSync>>,
}

impl Drop for EventWaiterRegistration<'_> {
    fn drop(&mut self) {
        self.group.core.cancel_waiter_registration(&self.waiter);
    }
}
