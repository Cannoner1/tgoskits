use alloc::boxed::Box;
use core::time::Duration;

use ax_runtime::task::time::{MonotonicDeadline, timer};
pub use timer::KernelTimerCancelOutcome as TimerCancelOutcome;

use crate::{StdResult, thread};

fn nanos(duration: Duration) -> StdResult<u64> {
    u64::try_from(duration.as_nanos()).map_err(|_| ax_api::ApiError::InvalidInput.into())
}

fn deadline(ns: u64) -> StdResult<MonotonicDeadline> {
    MonotonicDeadline::from_nanos(ns).ok_or(ax_api::ApiError::InvalidInput.into())
}

fn after(delay: Duration) -> StdResult<MonotonicDeadline> {
    let now = nanos(ax_api::time::ax_monotonic_time())?;
    deadline(
        now.checked_add(nanos(delay)?)
            .ok_or(ax_api::ApiError::InvalidInput)?,
    )
}

/// A fixed-rate task clock. Late callers skip missed releases while retaining phase.
pub struct Periodic {
    next: MonotonicDeadline,
    period_ns: u64,
}

impl Periodic {
    /// Starts the first period at the current monotonic time.
    pub fn new(period: Duration) -> StdResult<Self> {
        if period.is_zero() {
            return Err(ax_api::ApiError::InvalidInput.into());
        }
        Ok(Self {
            next: after(period)?,
            period_ns: nanos(period)?,
        })
    }

    /// Sleeps until the next release and returns the number of additional missed releases.
    pub fn wait_next(&mut self) -> StdResult<u64> {
        thread::sleep_until(Duration::from_nanos(self.next.as_nanos()));
        self.advance(nanos(ax_api::time::ax_monotonic_time())?)
    }

    fn advance(&mut self, now: u64) -> StdResult<u64> {
        let release = self.next.as_nanos();
        let missed = now.saturating_sub(release) / self.period_ns;
        let next = (u128::from(missed) + 1) * u128::from(self.period_ns) + u128::from(release);
        self.next = deadline(u64::try_from(next).map_err(|_| ax_api::ApiError::InvalidInput)?)?;
        Ok(missed)
    }
}

/// Cancellation handle for a callback in the per-CPU timer service task.
/// Dropping the handle detaches the timer. Use `cancel` for explicit cancellation.
#[must_use = "retain this handle to cancel the timer"]
pub struct SoftwareTimer(timer::KernelTimerHandle);

impl SoftwareTimer {
    /// Runs the callback once after a relative delay. Keep callbacks short so other
    /// timers served by the same task can run.
    pub fn once(delay: Duration, callback: impl FnOnce() + Send + 'static) -> StdResult<Self> {
        let handle = timer::register_kernel_timer(after(delay)?, Box::new(move |_| callback()))
            .map_err(ax_api::ApiError::from)?;
        Ok(Self(handle))
    }

    /// Runs at a fixed rate, skipping releases missed while the callback executes.
    pub fn periodic(
        period: Duration,
        mut callback: impl FnMut() + Send + 'static,
    ) -> StdResult<Self> {
        let mut clock = Periodic::new(period)?;
        let handle = timer::register_restartable_kernel_timer(
            clock.next,
            Box::new(move |_| {
                callback();
                let now = nanos(ax_api::time::ax_monotonic_time());
                if now.and_then(|now| clock.advance(now)).is_ok() {
                    timer::KernelTimerAction::Rearm(clock.next)
                } else {
                    timer::KernelTimerAction::Complete
                }
            }),
        )
        .map_err(ax_api::ApiError::from)?;
        Ok(Self(handle))
    }

    /// Cancels future releases. An already executing callback may finish.
    pub fn cancel(&self) -> StdResult<TimerCancelOutcome> {
        Ok(timer::cancel_kernel_timer(self.0).map_err(ax_api::ApiError::from)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn late_release_preserves_phase_and_skips_missed_periods() {
        let mut clock = Periodic {
            next: deadline(100).unwrap(),
            period_ns: 10,
        };
        assert_eq!(clock.advance(125).unwrap(), 2);
        assert_eq!(clock.next.as_nanos(), 130);
        assert_eq!(clock.advance(130).unwrap(), 0);
        assert_eq!(clock.next.as_nanos(), 140);
    }

    #[test]
    fn unrepresentable_next_release_is_an_error() {
        let last = ax_runtime::task::time::KTIME_MAX_NANOS;
        let mut clock = Periodic {
            next: deadline(last).unwrap(),
            period_ns: 1,
        };
        assert!(clock.advance(last).is_err());
        assert_eq!(clock.next.as_nanos(), last);
    }
}
