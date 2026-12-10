//! FreeRTOS-style real-time synchronization, IPC, software timers, and thin C ABI compatibility.

pub mod freertos;

pub use ax_runtime::task::{
    sched::{DeadlineFlags, DeadlinePolicy, FairMode, Nice, RtPriority, SchedulePolicy},
    sync::{
        Mutex as PiMutex, PiMutexLockTimedOut, Semaphore, SemaphoreError, TimedMutexExt, WaitOrder,
        WaitQueue,
        rtos::{
            EventGroup, EventWaitMode, FromIsrOutcome, NotifyAction, RtQueue, RtQueueError,
            RtosError, SoftwareTimer, TaskNotification, TimerMode,
        },
    },
};
