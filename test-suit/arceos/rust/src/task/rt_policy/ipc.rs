use core::num::{NonZeroU32, NonZeroUsize};

use ax_std::{
    os::arceos::{
        api::time::ax_monotonic_time,
        task::{
            sync::WaitQueue,
            thread::{ThreadHandle, ThreadId, ThreadState},
        },
    },
    sync::{
        Arc, EventGroup, EventMatch, MonotonicDeadline, Queue, Semaphore, SemaphoreError,
        TaskNotification,
    },
    thread::{
        self, Builder, DeadlineFlags, DeadlinePolicy, JoinHandle, RtPriority, SchedulePolicy,
    },
    time::{Duration, Periodic, SoftwareTimer},
};

fn limit() -> MonotonicDeadline {
    MonotonicDeadline::from_duration(ax_monotonic_time() + Duration::from_secs(2))
}

fn wait_until_blocked<T>(handle: &JoinHandle<T>) {
    let raw = handle.thread().id().as_u64().get();
    let worker =
        ThreadHandle::lookup(ThreadId::from_parts(raw as u32, (raw >> 32) as u32)).unwrap();
    let end = limit();
    while worker.state() != ThreadState::Blocked {
        assert!(ax_monotonic_time().as_nanos() < u128::from(end.as_nanos()));
        thread::yield_now();
    }
}

fn priority_wakes(use_semaphore: bool) {
    let gate = Arc::new(Semaphore::new_priority(0));
    let waiters = Arc::new(WaitQueue::new_priority());
    let completed = Arc::new(Queue::new(NonZeroUsize::new(3).unwrap()));
    let spawn = |id, priority| {
        let gate = gate.clone();
        let waiters = waiters.clone();
        let completed = completed.clone();
        let handle = Builder::new()
            .rt_priority(priority)
            .unwrap()
            .spawn(move || {
                let me =
                    ax_std::os::arceos::task::thread::current::current_thread_handle().unwrap();
                assert_eq!(
                    me.base_policy(),
                    SchedulePolicy::fifo(RtPriority::new(priority + 1).unwrap())
                );
                thread::set_current_rt_priority(priority).unwrap();
                if use_semaphore {
                    gate.down().unwrap();
                } else {
                    waiters.wait();
                }
                completed.send(id).unwrap();
            })
            .unwrap();
        wait_until_blocked(&handle);
        handle
    };
    let first = spawn(1, 0);
    let second = spawn(2, 80);
    let third = spawn(3, 80);
    for expected in [2, 3, 1] {
        if use_semaphore {
            gate.up().unwrap();
        } else {
            assert!(waiters.notify_one());
        }
        assert_eq!(completed.receive_until(limit()).unwrap(), expected);
    }
    for worker in [first, second, third] {
        worker.join().unwrap();
    }
}

fn application_policies() {
    assert!(Builder::new().rt_priority(99).is_err());
    assert!(
        thread::set_current_rt_priority(0).is_err(),
        "Fair tasks use nice"
    );
    let reservation =
        DeadlinePolicy::new(2_000_000, 10_000_000, 20_000_000, DeadlineFlags::NONE).unwrap();
    let deadline = SchedulePolicy::deadline(reservation);
    Builder::new()
        .policy(deadline)
        .spawn(move || {
            let me = ax_std::os::arceos::task::thread::current::current_thread_handle().unwrap();
            assert_eq!(me.base_policy(), deadline);
            let rr =
                SchedulePolicy::round_robin_with_quantum(RtPriority::new(42).unwrap(), 1_000_000)
                    .unwrap();
            thread::set_current_policy(rr).unwrap();
            thread::set_current_rt_priority(49).unwrap();
            assert_eq!(
                me.base_policy(),
                SchedulePolicy::round_robin_with_quantum(RtPriority::new(50).unwrap(), 1_000_000)
                    .unwrap()
            );
            thread::set_current_policy(deadline).unwrap();
            assert_eq!(me.base_policy(), deadline);
        })
        .unwrap()
        .join()
        .unwrap();
    let period = Duration::from_millis(2);
    let start = ax_monotonic_time();
    Periodic::new(period).unwrap().wait_next().unwrap();
    assert!(ax_monotonic_time() >= start + period);
}

fn expired_event_waiter_cannot_clear_bits() {
    use ax_std::os::arceos::{
        api::task::{AxCpuMask, ax_set_current_affinity},
        task::thread::current::current_thread_handle,
    };

    let current = current_thread_handle().unwrap();
    let original_affinity = current.affinity().unwrap();
    let original_policy = current.base_policy();
    ax_set_current_affinity(AxCpuMask::one_shot(0)).unwrap();

    let events = Arc::new(EventGroup::new(0));
    let target = events.clone();
    let mask = NonZeroU32::new(1).unwrap();
    let expiration = ax_monotonic_time() + Duration::from_millis(150);
    let deadline = MonotonicDeadline::from_duration(expiration);
    let worker = thread::spawn(move || {
        ax_set_current_affinity(AxCpuMask::one_shot(0)).unwrap();
        target.wait_bits(mask, EventMatch::Any, true, Some(deadline))
    });
    wait_until_blocked(&worker);

    // Let the deadline pass while this higher-priority task owns the only CPU
    // on which the waiter can run. Its timeout cleanup must still be pending.
    thread::set_current_policy(SchedulePolicy::fifo(RtPriority::new(99).unwrap())).unwrap();
    assert!(ax_monotonic_time() < expiration);
    while ax_monotonic_time() < expiration {
        core::hint::spin_loop();
    }
    events.set_bits(mask.get());

    assert!(matches!(
        worker.join().unwrap(),
        Err(SemaphoreError::TimedOut)
    ));
    assert_eq!(
        events.clear_bits(mask.get()),
        mask.get(),
        "an expired waiter cannot clear the event"
    );
    thread::set_current_policy(original_policy).unwrap();
    current.set_affinity_and_wait(original_affinity).unwrap();
}

pub(super) fn run() {
    expired_event_waiter_cannot_clear_bits();
    application_policies();
    priority_wakes(true);
    priority_wakes(false);

    let queue = Arc::new(Queue::new(NonZeroUsize::new(1).unwrap()));
    queue.try_send_from_isr(1).unwrap();
    assert_eq!(queue.try_send_from_isr(2), Err(2));
    assert!(matches!(
        queue.send_until(3, MonotonicDeadline::ORIGIN),
        Err((SemaphoreError::TimedOut, 3))
    ));
    let writer = queue.clone();
    let producer = thread::spawn(move || writer.send(4).unwrap());
    wait_until_blocked(&producer);
    assert_eq!(queue.try_receive_from_isr(), Some(1));
    assert_eq!(queue.receive_until(limit()).unwrap(), 4);
    producer.join().unwrap();
    assert_eq!(queue.try_receive_from_isr(), None);

    let group = Arc::new(EventGroup::new(0));
    let mask = NonZeroU32::new(3).unwrap();
    let start = |mode| {
        let group = group.clone();
        let worker =
            thread::spawn(move || group.wait_bits(mask, mode, true, Some(limit())).unwrap());
        wait_until_blocked(&worker);
        worker
    };
    let all = start(EventMatch::All);
    let any = start(EventMatch::Any);
    group.set_bits(7);
    assert_eq!(all.join().unwrap(), 7);
    assert_eq!(any.join().unwrap(), 7);
    assert_eq!(group.clear_bits(u32::MAX), 4);
    assert!(matches!(
        group.wait_bits(
            mask,
            EventMatch::Any,
            false,
            Some(MonotonicDeadline::ORIGIN)
        ),
        Err(SemaphoreError::TimedOut)
    ));

    let (mut receiver, sender) = TaskNotification::for_current().unwrap();
    sender.notify();
    receiver.wait().unwrap();

    // Exercise the producer methods from a real timer IRQ, using only prebound
    // objects. The timer service reclaims the captured ownership in task context.
    use ax_std::os::arceos::task::time::hard_timer::{
        HardKernelTimerAction, HardKernelTimerCallback, register_hard_restartable_kernel_timer,
    };
    let irq_sender = sender.clone();
    let irq_queue = queue.clone();
    let irq_gate = Arc::new(Semaphore::new(0));
    let gate = irq_gate.clone();
    let callback = unsafe {
        // SAFETY: the producer paths are nonblocking, allocate no memory and the payload is an integer.
        HardKernelTimerCallback::new(ax_std::boxed::Box::new(move |_| {
            let _ = irq_queue.try_send_from_isr(9);
            let _ = gate.give_from_isr();
            irq_sender.notify();
            HardKernelTimerAction::Complete
        }))
    };
    register_hard_restartable_kernel_timer(
        MonotonicDeadline::from_duration(ax_monotonic_time() + Duration::from_millis(5)),
        callback,
    )
    .unwrap();
    receiver.wait().unwrap();
    assert_eq!(queue.try_receive_from_isr(), Some(9));
    assert!(irq_gate.try_down());

    let once_sender = sender.clone();
    let _once = SoftwareTimer::once(Duration::from_millis(5), move || {
        once_sender.notify();
    })
    .unwrap();
    receiver.wait().unwrap();
    let timer = SoftwareTimer::periodic(Duration::from_millis(5), move || {
        sender.notify();
    })
    .unwrap();
    receiver.wait().unwrap();
    receiver.wait().unwrap();
    timer.cancel().unwrap();
}
