//! Native threads.

mod multi;
use core::num::NonZero;

use ax_api::task as api;
pub use ax_api::task::{DeadlineFlags, DeadlinePolicy, FairMode, Nice, RtPriority, SchedulePolicy};
pub use multi::*;

/// Sets Fair nice (-20..=19, smaller gets more weight) or FIFO/RR priority
/// (1..=99, larger runs first). New threads use Fair by default.
pub fn set_current_priority(priority: isize) -> crate::StdResult {
    Ok(api::ax_set_current_priority(priority)?)
}

/// Changes a FIFO/RR task's zero-based priority (0..=98, larger runs first).
///
/// Returns an error for Fair and Deadline tasks. Use [Builder::rt_priority]
/// to start a FIFO task or [set_current_policy] to select another policy.
pub fn set_current_rt_priority(priority: u8) -> crate::StdResult {
    Ok(api::ax_set_current_rt_priority(zero_based_rt_priority(
        priority,
    )?)?)
}

fn zero_based_rt_priority(priority: u8) -> crate::StdResult<RtPriority> {
    priority
        .checked_add(1)
        .and_then(|posix_priority| RtPriority::new(posix_priority).ok())
        .ok_or_else(|| ax_api::ApiError::InvalidInput.into())
}

/// Applies a complete policy, including Deadline budget, deadline and period.
pub fn set_current_policy(policy: SchedulePolicy) -> crate::StdResult {
    Ok(api::ax_set_current_policy(policy)?)
}

/// Current thread gives up the CPU time voluntarily, and switches to another
/// ready thread.
#[track_caller]
pub fn yield_now() {
    api::ax_yield_now();
}

/// Exits the current thread.
#[track_caller]
pub fn exit(exit_code: i32) -> ! {
    api::ax_exit(exit_code);
}

/// Current thread is going to sleep for the given duration.
#[track_caller]
pub fn sleep(dur: core::time::Duration) {
    sleep_until(ax_api::time::ax_monotonic_time() + dur);
}

/// Current thread is going to sleep, it will be woken up at the given deadline.
/// The deadline is measured against the monotonic clock.
#[track_caller]
pub fn sleep_until(deadline: ax_api::time::AxTimeValue) {
    api::ax_sleep_until(deadline);
}

/// Returns an estimate of the default amount of parallelism a program should use.
///
/// Here we directly return the number of available logical CPUs, representing
/// the theoretical maximum parallelism.
pub fn available_parallelism() -> crate::StdResult<NonZero<usize>> {
    NonZero::new(ax_api::sys::ax_get_cpu_num()).ok_or(crate::StdError::NoAvailableCpu)
}
