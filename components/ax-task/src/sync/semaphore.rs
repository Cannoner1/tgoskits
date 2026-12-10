//! Counting semaphores with raw IRQ-safe metadata, bounded permit capacity, and
//! ordinary task waits.

use alloc::sync::Arc;

use ax_rtos_core::{
    CoreSemaphoreError, FromIsrOutcome, SemaphoreCore, SemaphorePollResult, SemaphoreState,
    SemaphoreWaitOrder, SemaphoreWaiter,
};

use super::{
    RawSpinLock, WaitOrder,
    rtos::{ProdSync, TaskWakeTarget},
};
use crate::{
    runtime::task_runtime,
    thread::{
        TaskError,
        current::{self, CurrentParkStart},
    },
    time::MonotonicDeadline,
};
const fn to_core_order(order: WaitOrder) -> SemaphoreWaitOrder {
    match order {
        WaitOrder::Fifo => SemaphoreWaitOrder::Fifo,
        WaitOrder::Priority => SemaphoreWaitOrder::Priority,
    }
}

/// A counting semaphore without priority inheritance or task ownership.
///
/// `up`, `up_from_isr`, and `try_down` are IRQ-safe. Blocking acquisition is
/// task-only and grants queued waiters according to the configured [`WaitOrder`]
/// without allowing a new caller to steal a published grant. Both unallocated
/// permits and unconsumed direct waiter handoffs count against `max_permits`.
pub struct Semaphore {
    core: SemaphoreCore<TaskWakeTarget, ProdSync>,
    order: WaitOrder,
}

/// Failure to acquire or release a counting semaphore.
#[derive(Debug, thiserror::Error)]
pub enum SemaphoreError {
    /// The task's interruption predicate became true before a grant.
    #[error("semaphore wait interrupted")]
    Interrupted,
    /// The absolute deadline expired before a grant.
    #[error("semaphore wait timed out")]
    TimedOut,
    /// The available permit count cannot be incremented.
    #[error("semaphore permit count overflow")]
    CountOverflow,
    /// The scheduler rejected the caller's context or park transaction.
    #[error(transparent)]
    Task(#[from] TaskError),
}

struct SemaphoreRegistration<'a> {
    semaphore: &'a Semaphore,
    waiter: Arc<SemaphoreWaiter<TaskWakeTarget, ProdSync>>,
    consumed: bool,
}

impl Semaphore {
    /// Creates a FIFO counting semaphore with `permits` initially available grants.
    pub const fn new(permits: usize) -> Self {
        Self::with_order(permits, WaitOrder::Fifo)
    }

    /// Creates a priority-ordered counting semaphore with `permits` initially
    /// available grants.
    ///
    /// Waiters with higher effective scheduling urgency are granted permits
    /// first; equal-urgency waiters are served in FIFO order.
    pub const fn new_priority(permits: usize) -> Self {
        Self::with_order(permits, WaitOrder::Priority)
    }

    /// Creates a priority-ordered counting semaphore bounded by `max_permits`.
    ///
    /// # Panics
    ///
    /// Panics if `max_permits == 0` or `permits > max_permits`.
    pub const fn new_priority_bounded(permits: usize, max_permits: usize) -> Self {
        Self::with_order_bounded(permits, max_permits, WaitOrder::Priority)
    }

    /// Creates a counting semaphore with the specified waiter wakeup order.
    pub const fn with_order(permits: usize, order: WaitOrder) -> Self {
        Self::with_order_bounded(permits, usize::MAX, order)
    }

    /// Creates a counting semaphore with the specified waiter wakeup order and
    /// maximum permit capacity.
    ///
    /// # Panics
    ///
    /// Panics if `max_permits == 0` or `permits > max_permits`.
    pub const fn with_order_bounded(permits: usize, max_permits: usize, order: WaitOrder) -> Self {
        assert!(max_permits > 0, "semaphore max_permits must be non-zero");
        assert!(
            permits <= max_permits,
            "semaphore initial permits must not exceed max_permits"
        );
        Self {
            core: SemaphoreCore::from_lock(
                RawSpinLock::new(SemaphoreState::new(permits)),
                to_core_order(order),
                max_permits,
            ),
            order,
        }
    }

    /// Returns the waiter wakeup ordering policy of this semaphore.
    pub const fn order(&self) -> WaitOrder {
        self.order
    }

    /// Returns the maximum permit count enforced by [`Self::up`] and [`Self::up_from_isr`].
    pub const fn max_permits(&self) -> usize {
        self.core.max_permits
    }

    /// Consumes one available permit without blocking, including in IRQ context.
    pub fn try_down(&self) -> bool {
        self.core.try_down()
    }

    /// Releases a permit or directly grants the next queued waiter from hard IRQ
    /// or task context without allocating or sleeping.
    ///
    /// Enforces `permits + pending_grants <= max_permits` so bounded binary and
    /// counting semaphores never issue more outstanding permits than configured,
    /// even when multiple waiters are blocked. Returns [`FromIsrOutcome`]
    /// indicating whether a waiter was woken and whether it outranks the
    /// interrupted context.
    pub fn up_from_isr(&self) -> Result<FromIsrOutcome, SemaphoreError> {
        self.core
            .up_from_isr(|_| {})
            .map_err(|CoreSemaphoreError::CountOverflow| SemaphoreError::CountOverflow)
    }

    /// Releases a permit or directly grants the next queued waiter.
    pub fn up(&self) -> Result<(), SemaphoreError> {
        self.up_from_isr().map(|_| ())
    }

    /// Releases a permit from hard IRQ, without returning waiter details.
    pub fn give_from_isr(&self) -> Result<(), SemaphoreError> {
        self.up_from_isr().map(|_| ())
    }

    /// Waits without interruption until one permit is granted.
    pub fn down(&self) -> Result<(), SemaphoreError> {
        self.acquire(None, || false)
    }

    /// Waits until a permit is granted or an ordinary wake observes interruption.
    /// The interruption publisher must also wake this task.
    pub fn down_interruptible(
        &self,
        interrupted: impl FnMut() -> bool,
    ) -> Result<(), SemaphoreError> {
        self.acquire(None, interrupted)
    }

    /// Waits for a permit until an absolute monotonic deadline.
    pub fn down_until(&self, deadline: MonotonicDeadline) -> Result<(), SemaphoreError> {
        self.acquire(Some(deadline), || false)
    }

    fn acquire(
        &self,
        deadline: Option<MonotonicDeadline>,
        mut interrupted: impl FnMut() -> bool,
    ) -> Result<(), SemaphoreError> {
        current::validate_blocking_context()?;
        if self.try_down() {
            return Ok(());
        }
        let mut registration = SemaphoreRegistration {
            semaphore: self,
            consumed: false,
            waiter: Arc::new(SemaphoreWaiter::new(TaskWakeTarget(
                current::current_thread_handle()?.wake_handle(),
            ))),
        };
        if self.core.enqueue(&registration.waiter) {
            return Ok(());
        }
        loop {
            let interruption = interrupted();
            let expired =
                deadline.is_some_and(|deadline| task_runtime::monotonic_now().reached(deadline));
            match self
                .core
                .poll_waiter(&registration.waiter, interruption || expired)
            {
                SemaphorePollResult::Granted => {
                    registration.consumed = true;
                    return Ok(());
                }
                SemaphorePollResult::HandoffInProgress => {
                    core::hint::spin_loop();
                    continue;
                }
                SemaphorePollResult::Cancelled => {
                    return Err(if interruption {
                        SemaphoreError::Interrupted
                    } else {
                        SemaphoreError::TimedOut
                    });
                }
                SemaphorePollResult::Pending => {}
            }
            let CurrentParkStart::Prepared(mut park) = current::begin_current_park()? else {
                continue;
            };
            if self.core.is_granted_locked(&registration.waiter) {
                park.cancel()?;
                continue;
            }
            if let Some(deadline) = deadline
                && let Err(error) = arm_wait_deadline(&mut park, deadline)
            {
                park.cancel()?;
                return Err(error.into());
            }
            park.commit()?;
        }
    }
}

#[cfg(feature = "fault-injection")]
static FAIL_NEXT_TIMER: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

#[cfg(feature = "fault-injection")]
/// Injects the next semaphore timer-registration failure for a real-runtime test.
pub fn fail_next_semaphore_timer_registration() {
    FAIL_NEXT_TIMER.store(
        current::current_thread_id()
            .expect("timer fault probe requires a task")
            .as_u64(),
        core::sync::atomic::Ordering::Release,
    );
}

fn arm_wait_deadline(
    park: &mut current::PreparedCurrentPark,
    deadline: MonotonicDeadline,
) -> Result<(), TaskError> {
    #[cfg(feature = "fault-injection")]
    if FAIL_NEXT_TIMER
        .compare_exchange(
            current::current_thread_id()?.as_u64(),
            0,
            core::sync::atomic::Ordering::AcqRel,
            core::sync::atomic::Ordering::Acquire,
        )
        .is_ok()
    {
        return Err(TaskError::TimerCapacity);
    }
    park.arm_deadline(deadline)
}

impl Drop for SemaphoreRegistration<'_> {
    fn drop(&mut self) {
        self.semaphore
            .core
            .cancel_or_transfer_registration(&self.waiter, self.consumed, |_| {});
    }
}
