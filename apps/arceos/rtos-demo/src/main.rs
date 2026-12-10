//! Comprehensive real-time scheduling, FreeRTOS primitives, C ABI compatibility,
//! and latency benchmark suite for ArceOS (`arceos-rtos-demo`).

use std::{
    ffi::c_void,
    ptr,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};

use ax_std::{
    rtos::{
        DeadlineFlags, DeadlinePolicy, EventGroup, EventWaitMode, NotifyAction, PiMutex,
        RtPriority, RtQueue, RtQueueError, RtosError, SchedulePolicy, Semaphore, SoftwareTimer,
        TaskNotification, TimerMode, WaitQueue, freertos,
    },
    thread::{self as ax_thread, CpuMask},
};

fn cpu0_mask() -> CpuMask {
    CpuMask::one_shot(0)
}

fn fifo(prio: u8) -> SchedulePolicy {
    SchedulePolicy::fifo(RtPriority::new(prio).expect("valid RT priority"))
}

fn rr(prio: u8, quantum_ms: u64) -> SchedulePolicy {
    SchedulePolicy::round_robin_with_quantum(
        RtPriority::new(prio).expect("valid RT priority"),
        quantum_ms * 1_000_000,
    )
    .expect("valid RR quantum")
}

fn busy_spin(ms: u64) {
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(ms) {
        core::hint::spin_loop();
    }
}

/// 1. Verify strict `SCHED_FIFO` preemption order & dynamic `set_current_policy`.
fn test_fifo_preemption_and_policy_api() {
    println!("[1/10] Testing SCHED_FIFO strict preemption & policy API...");
    let order = Arc::new(Mutex::new(Vec::<&'static str>::new()));
    let low_started = Arc::new(AtomicBool::new(false));
    let gate = Arc::new(WaitQueue::new_priority());

    let o_low = Arc::clone(&order);
    let ls = Arc::clone(&low_started);
    let g_low = Arc::clone(&gate);
    let low = ax_thread::Builder::new()
        .name("rt-fifo-low".into())
        .policy(fifo(30))
        .affinity(cpu0_mask())
        .spawn(move || {
            assert_eq!(ax_thread::current_policy().unwrap(), fifo(30));
            ls.store(true, Ordering::Release);
            g_low.wait();
            busy_spin(8);
            o_low.lock().unwrap().push("low");
        })
        .unwrap();

    while !low_started.load(Ordering::Acquire) {
        ax_thread::yield_now();
    }
    ax_thread::sleep(Duration::from_millis(5));

    let o_high = Arc::clone(&order);
    let g_high = Arc::clone(&gate);
    let high = ax_thread::Builder::new()
        .name("rt-fifo-high".into())
        .policy(fifo(80))
        .affinity(cpu0_mask())
        .spawn(move || {
            assert_eq!(ax_thread::current_effective_policy().unwrap(), fifo(80));
            g_high.wait();
            o_high.lock().unwrap().push("high");
        })
        .unwrap();

    ax_thread::sleep(Duration::from_millis(5));
    // Wake both waiters: priority wait queue wakes `high` first, and FIFO(80)
    // runs to completion before FIFO(30) resumes.
    gate.notify_all();

    high.join().unwrap();
    low.join().unwrap();

    let seq = order.lock().unwrap();
    assert_eq!(seq.as_slice(), &["high", "low"]);
    println!("  PASS: FIFO order = {:?}", *seq);
}

/// 2. Verify `SCHED_RR` timeslice preemption rotates equal-priority CPU-bound tasks.
fn test_round_robin_timeslice_rotation() {
    println!("[2/10] Testing SCHED_RR timeslice rotation...");
    let ticks_a = Arc::new(AtomicUsize::new(0));
    let ticks_b = Arc::new(AtomicUsize::new(0));
    let stop = Arc::new(AtomicBool::new(false));

    // Elevate coordinator above RR(60) BEFORE spawning CPU-bound RR tasks on
    // single-core CPU 0 so `task_a` cannot starve coordinator before `task_b` spawns.
    let saved = ax_thread::current_policy().unwrap();
    ax_thread::set_current_policy(fifo(90)).unwrap();

    let a_cnt = Arc::clone(&ticks_a);
    let a_stop = Arc::clone(&stop);
    let task_a = ax_thread::Builder::new()
        .name("rt-rr-a".into())
        .policy(rr(60, 2))
        .affinity(cpu0_mask())
        .spawn(move || {
            while !a_stop.load(Ordering::Acquire) {
                a_cnt.fetch_add(1, Ordering::Relaxed);
                core::hint::spin_loop();
            }
        })
        .unwrap();

    let b_cnt = Arc::clone(&ticks_b);
    let b_stop = Arc::clone(&stop);
    let task_b = ax_thread::Builder::new()
        .name("rt-rr-b".into())
        .policy(rr(60, 2))
        .affinity(cpu0_mask())
        .spawn(move || {
            while !b_stop.load(Ordering::Acquire) {
                b_cnt.fetch_add(1, Ordering::Relaxed);
                core::hint::spin_loop();
            }
        })
        .unwrap();

    ax_thread::sleep(Duration::from_millis(30));
    stop.store(true, Ordering::Release);
    ax_thread::set_current_policy(saved).unwrap();

    task_a.join().unwrap();
    task_b.join().unwrap();

    let a = ticks_a.load(Ordering::Acquire);
    let b = ticks_b.load(Ordering::Acquire);
    assert!(
        a > 0 && b > 0,
        "both RR tasks must make progress: a={a}, b={b}"
    );
    println!("  PASS: RR rotation counts a={a}, b={b}");
}

/// 3. Verify `SCHED_DEADLINE` (EDF + CBS) task admission and execution.
fn test_deadline_edf_cbs() {
    println!("[3/10] Testing SCHED_DEADLINE (EDF+CBS)...");
    let dl = DeadlinePolicy::new(2_000_000, 10_000_000, 20_000_000, DeadlineFlags::NONE).unwrap();
    let policy = SchedulePolicy::deadline(dl);
    let runs = Arc::new(AtomicUsize::new(0));
    let runs_c = Arc::clone(&runs);

    let worker = ax_thread::Builder::new()
        .name("rt-deadline".into())
        .policy(policy)
        .affinity(cpu0_mask())
        .spawn(move || {
            assert_eq!(ax_thread::current_policy().unwrap(), policy);
            for _ in 0..3 {
                runs_c.fetch_add(1, Ordering::Release);
                ax_thread::sleep(Duration::from_millis(5));
            }
        })
        .unwrap();

    worker.join().unwrap();
    assert_eq!(runs.load(Ordering::Acquire), 3);
    println!("  PASS: Deadline task completed 3 periodic activations");
}

/// 4. Verify Priority Inheritance (`PiMutex`) prevents priority inversion and boosts L -> H.
fn test_priority_inheritance_mutex() {
    println!("[4/10] Testing Priority Inheritance Mutex (L/M/H inversion prevention)...");
    let lock = Arc::new(PiMutex::new(0u32));
    let low_locked = Arc::new(AtomicBool::new(false));
    let release_low = Arc::new(AtomicBool::new(false));
    let observed_boost = Arc::new(AtomicBool::new(false));
    let finish_order = Arc::new(Mutex::new(Vec::<&'static str>::new()));

    // Elevate coordinator above H while spawning to stage the scenario cleanly.
    let saved = ax_thread::current_policy().unwrap();
    ax_thread::set_current_policy(fifo(95)).unwrap();

    let l_lock = Arc::clone(&lock);
    let l_locked = Arc::clone(&low_locked);
    let l_rel = Arc::clone(&release_low);
    let l_boost = Arc::clone(&observed_boost);
    let l_ord = Arc::clone(&finish_order);
    let low = ax_thread::Builder::new()
        .name("pi-low".into())
        .policy(fifo(20))
        .affinity(cpu0_mask())
        .spawn(move || {
            let mut guard = l_lock.lock();
            l_locked.store(true, Ordering::Release);
            while !l_rel.load(Ordering::Acquire) {
                ax_thread::sleep(Duration::from_millis(2));
            }
            // While holding the mutex with H waiting, L's effective policy must be FIFO(80).
            if ax_thread::current_effective_policy().ok() == Some(fifo(80)) {
                l_boost.store(true, Ordering::Release);
            }
            *guard += 1;
            l_ord.lock().unwrap().push("L-release");
            drop(guard);
        })
        .unwrap();

    // Let L acquire the mutex.
    while !low_locked.load(Ordering::Acquire) {
        ax_thread::sleep(Duration::from_millis(2));
    }

    let h_lock = Arc::clone(&lock);
    let h_ord = Arc::clone(&finish_order);
    let high = ax_thread::Builder::new()
        .name("pi-high".into())
        .policy(fifo(80))
        .affinity(cpu0_mask())
        .spawn(move || {
            let mut guard = h_lock.lock();
            *guard += 10;
            h_ord.lock().unwrap().push("H-done");
            drop(guard);
        })
        .unwrap();

    // Let H block on `lock` so PI boosts L to FIFO(80).
    ax_thread::sleep(Duration::from_millis(8));
    assert_eq!(
        low.effective_policy().unwrap(),
        fifo(80),
        "L must inherit FIFO(80) from blocked H"
    );

    // Now spawn medium-priority CPU burner M=FIFO(50) and let L finish.
    // Because L is boosted to FIFO(80), L preempts M and hands lock to H before M finishes!
    let m_ord = Arc::clone(&finish_order);
    let med = ax_thread::Builder::new()
        .name("pi-med".into())
        .policy(fifo(50))
        .affinity(cpu0_mask())
        .spawn(move || {
            busy_spin(20);
            m_ord.lock().unwrap().push("M-done");
        })
        .unwrap();

    release_low.store(true, Ordering::Release);
    ax_thread::set_current_policy(saved).unwrap();

    high.join().unwrap();
    med.join().unwrap();
    low.join().unwrap();

    assert!(observed_boost.load(Ordering::Acquire));
    assert_eq!(*lock.lock(), 11);
    let seq = finish_order.lock().unwrap();
    assert_eq!(seq.as_slice(), &["L-release", "H-done", "M-done"]);
    println!("  PASS: PI boost verified, execution order = {:?}", *seq);
}

/// 5. Verify priority-ordered `WaitQueue` and `Semaphore` wake H -> M -> L.
fn test_priority_ordered_wait_queue_and_semaphore() {
    println!("[5/10] Testing priority-ordered WaitQueue & Semaphore wakeup...");
    let sem = Arc::new(Semaphore::new_priority(0));
    let wake_order = Arc::new(Mutex::new(Vec::<u8>::new()));
    let saved = ax_thread::current_policy().unwrap();
    ax_thread::set_current_policy(fifo(95)).unwrap();

    // Enqueue waiters in ascending priority order (20, 50, 80) so FIFO would wake [20, 50, 80],
    // while priority ordering MUST wake [80, 50, 20].
    let mut handles = Vec::new();
    for prio in [20u8, 50u8, 80u8] {
        let s = Arc::clone(&sem);
        let ord = Arc::clone(&wake_order);
        handles.push(
            ax_thread::Builder::new()
                .name(format!("sem-wait-{prio}"))
                .policy(fifo(prio))
                .affinity(cpu0_mask())
                .spawn(move || {
                    s.down().unwrap();
                    ord.lock().unwrap().push(prio);
                })
                .unwrap(),
        );
        ax_thread::sleep(Duration::from_millis(5));
    }

    for _ in 0..3 {
        sem.up().unwrap();
        ax_thread::sleep(Duration::from_millis(5));
    }
    ax_thread::set_current_policy(saved).unwrap();

    for h in handles {
        h.join().unwrap();
    }
    let seq = wake_order.lock().unwrap();
    assert_eq!(seq.as_slice(), &[80, 50, 20]);
    println!("  PASS: Priority Semaphore wakeup order = {:?}", *seq);
}

/// 6. Verify `RtQueue`: bounded blocking, timeouts, priority wake, and `FromISR`.
fn test_rt_queue() {
    println!("[6/10] Testing RtQueue (bounded, priority wake, timeout, FromISR)...");
    let q = Arc::new(RtQueue::<u32>::new(4));
    assert!(matches!(
        q.recv_timeout(Duration::from_millis(2)),
        Err(RtQueueError::RecvTimedOut)
    ));

    // Verify priority-ordered receiver wake (80 wakes before 30).
    let winner = Arc::new(AtomicU32::new(0));
    let saved = ax_thread::current_policy().unwrap();
    ax_thread::set_current_policy(fifo(95)).unwrap();

    let q_low = Arc::clone(&q);
    let w_low = Arc::clone(&winner);
    let rx_low = ax_thread::Builder::new()
        .name("q-rx-low".into())
        .policy(fifo(30))
        .affinity(cpu0_mask())
        .spawn(move || {
            let v = q_low.recv().unwrap();
            let _ = w_low.compare_exchange(0, 30 * 1000 + v, Ordering::AcqRel, Ordering::Acquire);
        })
        .unwrap();
    ax_thread::sleep(Duration::from_millis(4));

    let q_high = Arc::clone(&q);
    let w_high = Arc::clone(&winner);
    let rx_high = ax_thread::Builder::new()
        .name("q-rx-high".into())
        .policy(fifo(80))
        .affinity(cpu0_mask())
        .spawn(move || {
            let v = q_high.recv().unwrap();
            let _ = w_high.compare_exchange(0, 80 * 1000 + v, Ordering::AcqRel, Ordering::Acquire);
        })
        .unwrap();
    ax_thread::sleep(Duration::from_millis(4));

    // Send first item via FromISR path while coordinator drops to Fair so higher_priority_woken == true.
    ax_thread::set_current_policy(SchedulePolicy::default()).unwrap();
    let outcome = q.try_send_from_isr(42).unwrap();
    assert!(outcome.woke_waiter);
    assert!(outcome.higher_priority_woken);
    q.send(99).unwrap();

    rx_high.join().unwrap();
    rx_low.join().unwrap();
    ax_thread::set_current_policy(saved).unwrap();

    assert_eq!(winner.load(Ordering::Acquire), 80_042);

    // Fill queue and verify SendTimedOut preserves item.
    for i in 0..4 {
        q.try_send(i).unwrap();
    }
    assert!(matches!(
        q.send_timeout(777, Duration::from_millis(2)),
        Err(RtQueueError::SendTimedOut(777))
    ));
    for i in 0..4 {
        assert_eq!(q.try_recv().unwrap(), i);
    }
    println!("  PASS: RtQueue priority wake, FromISR, and timeout verified");
}

/// 7. Verify `EventGroup` (`WaitAll`, `WaitAny`, priority `clear_on_exit`, `FromISR`).
fn test_event_group() {
    println!("[7/10] Testing EventGroup (WaitAll/WaitAny/clear_on_exit/FromISR)...");
    let eg = Arc::new(EventGroup::new());
    let high_got = Arc::new(AtomicU32::new(0));
    let low_got = Arc::new(AtomicU32::new(0));

    let saved = ax_thread::current_policy().unwrap();
    ax_thread::set_current_policy(fifo(95)).unwrap();

    // Low waiter registers first with clear_on_exit=true; High waiter registers second.
    // When both bits arrive, High must claim and clear the bits first, causing Low to time out.
    let eg_l = Arc::clone(&eg);
    let lg = Arc::clone(&low_got);
    let low = ax_thread::Builder::new()
        .name("eg-low".into())
        .policy(fifo(25))
        .affinity(cpu0_mask())
        .spawn(move || {
            if let Ok(bits) = eg_l.wait_bits(
                0b11,
                EventWaitMode::All,
                true,
                Some(Duration::from_millis(25)),
            ) {
                lg.store(bits, Ordering::Release);
            }
        })
        .unwrap();
    ax_thread::sleep(Duration::from_millis(4));

    let eg_h = Arc::clone(&eg);
    let hg = Arc::clone(&high_got);
    let high = ax_thread::Builder::new()
        .name("eg-high".into())
        .policy(fifo(75))
        .affinity(cpu0_mask())
        .spawn(move || {
            let bits = eg_h
                .wait_bits(
                    0b11,
                    EventWaitMode::All,
                    true,
                    Some(Duration::from_millis(50)),
                )
                .unwrap();
            hg.store(bits, Ordering::Release);
        })
        .unwrap();
    ax_thread::sleep(Duration::from_millis(4));

    eg.set_bits(0b01);
    let (after, outcome) = eg.set_bits_from_isr(0b10);
    assert!(outcome.woke_waiter);
    assert_eq!(after, 0, "clear_on_exit must clear bits atomically");
    ax_thread::set_current_policy(saved).unwrap();

    high.join().unwrap();
    low.join().unwrap();
    assert_eq!(high_got.load(Ordering::Acquire), 0b11);
    assert_eq!(low_got.load(Ordering::Acquire), 0);
    println!("  PASS: EventGroup WaitAll + priority clear_on_exit verified");
}

/// 8. Verify `TaskNotification` (`SetBits`, `Increment`, `wait`, `take`).
fn test_task_notification() {
    println!("[8/10] Testing TaskNotification (wait & counting take)...");
    let notif = Arc::new(TaskNotification::new());
    let received = Arc::new(AtomicU32::new(0));

    let n_rx = Arc::clone(&notif);
    let rx_val = Arc::clone(&received);
    let worker = ax_thread::Builder::new()
        .name("notif-rx".into())
        .policy(fifo(70))
        .affinity(cpu0_mask())
        .spawn(move || {
            let v = n_rx
                .wait(0, 0xFF, Some(Duration::from_millis(100)))
                .unwrap();
            rx_val.store(v, Ordering::Release);
            let c1 = n_rx.take(false, Some(Duration::from_millis(100))).unwrap();
            let c2 = n_rx.take(true, Some(Duration::from_millis(100))).unwrap();
            assert_eq!(c1, 2);
            assert_eq!(c2, 1);
        })
        .unwrap();

    ax_thread::sleep(Duration::from_millis(5));
    // Verify single-consumer exclusivity: a concurrent second waiter must fail
    // fast without clearing or clobbering the active waiter's state.
    assert!(matches!(
        notif.wait(0xFFFF_FFFF, 0, Some(Duration::ZERO)),
        Err(RtosError::WaiterAlreadyRegistered)
    ));
    assert!(matches!(
        notif.wait(0xFFFF_FFFF, 0, Some(Duration::from_millis(5))),
        Err(RtosError::WaiterAlreadyRegistered)
    ));
    assert!(matches!(
        notif.take(true, Some(Duration::ZERO)),
        Err(RtosError::WaiterAlreadyRegistered)
    ));
    notif.notify(NotifyAction::SetBits(0xA5)).unwrap();
    ax_thread::sleep(Duration::from_millis(5));
    // Elevate above worker FIFO(70) while delivering two batched increments so
    // the worker observes count == 2 on its first `take(false, ...)`.
    let saved = ax_thread::current_policy().unwrap();
    ax_thread::set_current_policy(fifo(90)).unwrap();
    notif.notify_from_isr(NotifyAction::Increment).unwrap();
    notif.notify_from_isr(NotifyAction::Increment).unwrap();
    ax_thread::set_current_policy(saved).unwrap();

    worker.join().unwrap();
    assert_eq!(received.load(Ordering::Acquire), 0xA5);
    println!("  PASS: TaskNotification wait & take verified");
}

/// 9. Verify `SoftwareTimer` (`OneShot` & `AutoReload`) and measure periodic jitter.
fn test_software_timer_and_jitter() {
    println!("[9/10] Testing SoftwareTimer (OneShot & AutoReload jitter)...");
    let oneshot_hits = Arc::new(AtomicUsize::new(0));
    let os_c = Arc::clone(&oneshot_hits);
    let oneshot = SoftwareTimer::new(Duration::from_millis(5), TimerMode::OneShot, move || {
        os_c.fetch_add(1, Ordering::Release);
    })
    .unwrap();
    oneshot.start().unwrap();
    ax_thread::sleep(Duration::from_millis(20));
    assert_eq!(oneshot_hits.load(Ordering::Acquire), 1);
    assert!(!oneshot.is_active());

    let period_ms = 5u64;
    let last_ts = Arc::new(AtomicU64::new(0));
    let max_jitter_us = Arc::new(AtomicU64::new(0));
    let total_jitter_us = Arc::new(AtomicU64::new(0));
    let sample_count = Arc::new(AtomicU64::new(0));
    let epoch = Instant::now();

    let lts = Arc::clone(&last_ts);
    let mj = Arc::clone(&max_jitter_us);
    let tj = Arc::clone(&total_jitter_us);
    let sc = Arc::clone(&sample_count);
    let periodic = SoftwareTimer::new(
        Duration::from_millis(period_ms),
        TimerMode::AutoReload,
        move || {
            let now_us = epoch.elapsed().as_micros() as u64;
            let prev = lts.swap(now_us, Ordering::AcqRel);
            if prev != 0 {
                let delta = now_us.saturating_sub(prev);
                let jitter = delta.abs_diff(period_ms * 1000);
                tj.fetch_add(jitter, Ordering::Relaxed);
                sc.fetch_add(1, Ordering::Release);
                mj.fetch_max(jitter, Ordering::Relaxed);
            }
        },
    )
    .unwrap();

    periodic.start().unwrap();
    ax_thread::sleep(Duration::from_millis(65));
    periodic.stop().unwrap();
    let count_after_stop = periodic.expiry_count();
    ax_thread::sleep(Duration::from_millis(15));
    assert_eq!(
        periodic.expiry_count(),
        count_after_stop,
        "stopped timer must not fire again"
    );

    let samples = sample_count.load(Ordering::Acquire);
    assert!(
        samples >= 5,
        "expected at least 5 periodic ticks, got {samples}"
    );
    let avg_jitter = total_jitter_us.load(Ordering::Relaxed) / samples;
    let max_jitter = max_jitter_us.load(Ordering::Relaxed);
    println!(
        "  PASS: OneShot=1, AutoReload samples={samples} avg_jitter_us={avg_jitter} \
         max_jitter_us={max_jitter}"
    );
}

struct FreeRtosCtx {
    queue: freertos::QueueHandle,
    mutex: freertos::SemaphoreHandle,
    events: freertos::EventGroupHandle,
    shared_counter: AtomicU32,
}

unsafe extern "C" fn freertos_producer_task(arg: *mut c_void) {
    // SAFETY: pointer points to `FreeRtosCtx` alive until `v_task_join_and_delete`.
    let ctx = unsafe { &*arg.cast::<FreeRtosCtx>() };
    assert_eq!(
        unsafe { freertos::ux_task_priority_get(ptr::null_mut()) },
        55
    );
    for val in 1u32..=5 {
        assert_eq!(
            unsafe { freertos::x_semaphore_take(ctx.mutex, freertos::PORT_MAX_DELAY) },
            freertos::PD_TRUE
        );
        ctx.shared_counter.fetch_add(val, Ordering::AcqRel);
        assert_eq!(
            unsafe { freertos::x_semaphore_give(ctx.mutex) },
            freertos::PD_TRUE
        );
        assert_eq!(
            unsafe {
                freertos::x_queue_send(
                    ctx.queue,
                    (&raw const val).cast::<c_void>(),
                    freertos::PORT_MAX_DELAY,
                )
            },
            freertos::PD_PASS
        );
        freertos::v_task_delay(1);
    }
    unsafe { freertos::x_event_group_set_bits(ctx.events, 0x01) };
}

struct MutexTimeoutCtx {
    mutex: freertos::SemaphoreHandle,
    timed_out_done: AtomicBool,
    acquired_after_release: AtomicBool,
}

unsafe extern "C" fn freertos_mutex_timeout_task(arg: *mut c_void) {
    // SAFETY: pointer points to `MutexTimeoutCtx` alive until `v_task_join_and_delete`.
    let ctx = unsafe { &*arg.cast::<MutexTimeoutCtx>() };
    let rc_timeout = unsafe { freertos::x_semaphore_take(ctx.mutex, freertos::pd_ms_to_ticks(15)) };
    assert_eq!(
        rc_timeout,
        freertos::PD_FALSE,
        "contended PI mutex take with finite timeout must return pdFALSE"
    );
    ctx.timed_out_done.store(true, Ordering::Release);
    let rc_ok = unsafe { freertos::x_semaphore_take(ctx.mutex, freertos::pd_ms_to_ticks(200)) };
    assert_eq!(rc_ok, freertos::PD_TRUE);
    ctx.acquired_after_release.store(true, Ordering::Release);
    assert_eq!(
        unsafe { freertos::x_semaphore_give(ctx.mutex) },
        freertos::PD_TRUE
    );
}

/// 10. Verify thin FreeRTOS C ABI compatibility layer end-to-end.
fn test_freertos_c_abi_compat() {
    println!("[10/10] Testing thin FreeRTOS C ABI compatibility layer...");
    let queue = freertos::x_queue_create(8, core::mem::size_of::<u32>());
    let mutex = freertos::x_semaphore_create_mutex();
    let events = freertos::x_event_group_create();
    assert!(!queue.is_null() && !mutex.is_null() && !events.is_null());

    let ctx = Box::new(FreeRtosCtx {
        queue,
        mutex,
        events,
        shared_counter: AtomicU32::new(0),
    });
    let ctx_ptr = (&raw const *ctx) as *mut c_void;

    let mut task_handle: freertos::TaskHandle = ptr::null_mut();
    let name = b"frtos-prod\0";
    let tick_before = freertos::x_task_get_tick_count();
    let rc = unsafe {
        freertos::x_task_create(
            freertos_producer_task,
            name.as_ptr().cast(),
            1024,
            ctx_ptr,
            55,
            &raw mut task_handle,
        )
    };
    assert_eq!(rc, freertos::PD_PASS);

    let mut sum = 0u32;
    for _ in 0..5 {
        let mut item = 0u32;
        let rx_ok = unsafe {
            freertos::x_queue_receive(
                queue,
                (&raw mut item).cast::<c_void>(),
                freertos::pd_ms_to_ticks(200),
            )
        };
        assert_eq!(rx_ok, freertos::PD_PASS);
        sum += item;
    }
    let bits = unsafe {
        freertos::x_event_group_wait_bits(
            events,
            0x01,
            freertos::PD_TRUE,
            freertos::PD_TRUE,
            freertos::pd_ms_to_ticks(200),
        )
    };
    assert_eq!(bits & 0x01, 0x01);

    unsafe { freertos::v_task_join_and_delete(task_handle) };
    let tick_after = freertos::x_task_get_tick_count();
    assert!(tick_after >= tick_before);
    assert_eq!(sum, 15);
    assert_eq!(ctx.shared_counter.load(Ordering::Acquire), 15);

    // Verify pre-allocated ISR queue path, full rejection, and non-destructive null-buffer check.
    let isr_q = freertos::x_queue_create(2, core::mem::size_of::<u32>());
    assert!(!isr_q.is_null());
    let mut higher_woken: freertos::BaseType = freertos::PD_FALSE;
    let first = 0x1122_3344u32;
    let second = 0x5566_7788u32;
    let overflow = 0x99AA_BBCCu32;
    assert_eq!(
        unsafe {
            freertos::x_queue_send_from_isr(
                isr_q,
                (&raw const first).cast::<c_void>(),
                &raw mut higher_woken,
            )
        },
        freertos::PD_PASS
    );
    assert_eq!(
        unsafe {
            freertos::x_queue_send_from_isr(
                isr_q,
                (&raw const second).cast::<c_void>(),
                &raw mut higher_woken,
            )
        },
        freertos::PD_PASS
    );
    assert_eq!(
        unsafe {
            freertos::x_queue_send_from_isr(
                isr_q,
                (&raw const overflow).cast::<c_void>(),
                &raw mut higher_woken,
            )
        },
        freertos::PD_FAIL
    );
    assert_eq!(
        unsafe { freertos::x_queue_receive(isr_q, ptr::null_mut(), 0) },
        freertos::PD_FAIL
    );
    assert_eq!(unsafe { freertos::ux_queue_messages_waiting(isr_q) }, 2);
    let mut out = 0u32;
    assert_eq!(
        unsafe { freertos::x_queue_receive(isr_q, (&raw mut out).cast::<c_void>(), 0) },
        freertos::PD_PASS
    );
    assert_eq!(out, first);
    assert_eq!(
        unsafe { freertos::x_queue_receive(isr_q, (&raw mut out).cast::<c_void>(), 0) },
        freertos::PD_PASS
    );
    assert_eq!(out, second);
    unsafe { freertos::v_queue_delete(isr_q) };

    // Verify binary and counting semaphore upper bounds.
    let bin_sem = freertos::x_semaphore_create_binary();
    assert!(!bin_sem.is_null());
    assert_eq!(
        unsafe { freertos::x_semaphore_take(bin_sem, 0) },
        freertos::PD_FALSE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give(bin_sem) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give(bin_sem) },
        freertos::PD_FALSE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give_from_isr(bin_sem, ptr::null_mut()) },
        freertos::PD_FALSE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(bin_sem, 0) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(bin_sem, 0) },
        freertos::PD_FALSE
    );
    let mut no_waiter_woken = freertos::PD_FALSE;
    assert_eq!(
        unsafe { freertos::x_semaphore_give_from_isr(bin_sem, &raw mut no_waiter_woken) },
        freertos::PD_TRUE
    );
    assert_eq!(
        no_waiter_woken,
        freertos::PD_FALSE,
        "give_from_isr with no blocked waiter must leave higher_priority_task_woken false"
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(bin_sem, 0) },
        freertos::PD_TRUE
    );

    // Verify bounded binary semaphore capacity across 2 concurrent blocked waiters
    // AND accurate `higher_priority_task_woken` for lower- vs higher-priority waiters.
    let bin_addr = bin_sem as usize;
    let bin_wake_order = Arc::new(Mutex::new(Vec::<u8>::new()));
    let bin_ready = Arc::new(AtomicUsize::new(0));
    let bin_coord_done = Arc::new(AtomicBool::new(false));
    let wo_c = Arc::clone(&bin_wake_order);
    let br_c = Arc::clone(&bin_ready);
    let bd_c = Arc::clone(&bin_coord_done);
    let bin_coord = ax_thread::Builder::new()
        .name("frtos-bin-coord".into())
        .policy(fifo(95))
        .affinity(cpu0_mask())
        .spawn(move || {
            let sem = bin_addr as freertos::SemaphoreHandle;
            let wo_low = Arc::clone(&wo_c);
            let br_low = Arc::clone(&br_c);
            let low_w = ax_thread::Builder::new()
                .name("frtos-bin-low".into())
                .policy(fifo(40))
                .affinity(cpu0_mask())
                .spawn(move || {
                    let s = bin_addr as freertos::SemaphoreHandle;
                    br_low.fetch_add(1, Ordering::Release);
                    assert_eq!(
                        unsafe { freertos::x_semaphore_take(s, freertos::PORT_MAX_DELAY) },
                        freertos::PD_TRUE
                    );
                    wo_low.lock().unwrap().push(40);
                })
                .unwrap();

            let wo_high = Arc::clone(&wo_c);
            let br_high = Arc::clone(&br_c);
            let high_w = ax_thread::Builder::new()
                .name("frtos-bin-high".into())
                .policy(fifo(60))
                .affinity(cpu0_mask())
                .spawn(move || {
                    let s = bin_addr as freertos::SemaphoreHandle;
                    br_high.fetch_add(1, Ordering::Release);
                    assert_eq!(
                        unsafe { freertos::x_semaphore_take(s, freertos::PORT_MAX_DELAY) },
                        freertos::PD_TRUE
                    );
                    wo_high.lock().unwrap().push(60);
                })
                .unwrap();

            while br_c.load(Ordering::Acquire) < 2 {
                ax_thread::sleep(Duration::from_millis(2));
            }
            ax_thread::sleep(Duration::from_millis(5));

            // Both waiters (FIFO 40 and FIFO 60) are now blocked on CPU 0 while
            // coordinator runs at FIFO(95) on CPU 0, so neither can consume yet.
            // 1st give grants FIFO(60) (lower than coordinator 95 -> higher_woken stays false).
            let mut hw_lower = freertos::PD_FALSE;
            assert_eq!(
                unsafe { freertos::x_semaphore_give_from_isr(sem, &raw mut hw_lower) },
                freertos::PD_TRUE
            );
            assert_eq!(
                hw_lower,
                freertos::PD_FALSE,
                "waking FIFO(60) from FIFO(95) must not set higher_priority_task_woken"
            );
            // 2nd give before FIFO(60) consumes MUST fail (`pending_grants == 1 == max_permits`).
            let mut hw_overflow = freertos::PD_FALSE;
            assert_eq!(
                unsafe { freertos::x_semaphore_give_from_isr(sem, &raw mut hw_overflow) },
                freertos::PD_FALSE,
                "binary semaphore must reject 2nd give while 1st direct handoff is unconsumed"
            );
            assert_eq!(hw_overflow, freertos::PD_FALSE);

            // Let FIFO(60) run and consume its grant; FIFO(40) must remain blocked.
            ax_thread::sleep(Duration::from_millis(8));
            assert_eq!(wo_c.lock().unwrap().as_slice(), &[60]);

            // Drop coordinator to Fair (< FIFO 40): waking FIFO(40) must now set `PD_TRUE`.
            ax_thread::set_current_policy(SchedulePolicy::default()).unwrap();
            let mut hw_higher = freertos::PD_FALSE;
            assert_eq!(
                unsafe { freertos::x_semaphore_give_from_isr(sem, &raw mut hw_higher) },
                freertos::PD_TRUE
            );
            assert_eq!(
                hw_higher,
                freertos::PD_TRUE,
                "waking FIFO(40) from Fair must set higher_priority_task_woken = PD_TRUE"
            );

            high_w.join().unwrap();
            low_w.join().unwrap();
            assert_eq!(wo_c.lock().unwrap().as_slice(), &[60, 40]);
            bd_c.store(true, Ordering::Release);
        })
        .unwrap();
    bin_coord.join().unwrap();
    assert!(bin_coord_done.load(Ordering::Acquire));
    unsafe { freertos::v_semaphore_delete(bin_sem) };

    let cnt_sem = freertos::x_semaphore_create_counting(2, 0);
    assert!(!cnt_sem.is_null());
    assert_eq!(
        unsafe { freertos::x_semaphore_give(cnt_sem) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give(cnt_sem) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give(cnt_sem) },
        freertos::PD_FALSE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(cnt_sem, 0) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(cnt_sem, 0) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(cnt_sem, 0) },
        freertos::PD_FALSE
    );
    unsafe { freertos::v_semaphore_delete(cnt_sem) };

    // Verify finite timeout on contended PI mutex (`xSemaphoreTake` with finite ticks).
    assert_eq!(
        unsafe { freertos::x_semaphore_take(mutex, freertos::PORT_MAX_DELAY) },
        freertos::PD_TRUE
    );
    let timeout_ctx = Box::new(MutexTimeoutCtx {
        mutex,
        timed_out_done: AtomicBool::new(false),
        acquired_after_release: AtomicBool::new(false),
    });
    let timeout_ctx_ptr = (&raw const *timeout_ctx) as *mut c_void;
    let mut timeout_task: freertos::TaskHandle = ptr::null_mut();
    let timeout_name = b"frtos-mtx-to\0";
    assert_eq!(
        unsafe {
            freertos::x_task_create(
                freertos_mutex_timeout_task,
                timeout_name.as_ptr().cast(),
                1024,
                timeout_ctx_ptr,
                60,
                &raw mut timeout_task,
            )
        },
        freertos::PD_PASS
    );
    while !timeout_ctx.timed_out_done.load(Ordering::Acquire) {
        ax_thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(
        unsafe { freertos::x_semaphore_give(mutex) },
        freertos::PD_TRUE
    );
    unsafe { freertos::v_task_join_and_delete(timeout_task) };
    assert!(timeout_ctx.acquired_after_release.load(Ordering::Acquire));

    // Verify deferred `xEventGroupSetBitsFromISR` wakes a blocked waiter via
    // the `freertos-eg-daemon` task.
    let eg_isr = freertos::x_event_group_create();
    assert!(!eg_isr.is_null());
    let eg_isr_addr = eg_isr as usize;
    let eg_isr_obs = Arc::new(AtomicU32::new(0));
    let eg_isr_obs_w = Arc::clone(&eg_isr_obs);
    let eg_waiter = ax_thread::Builder::new()
        .name("frtos-eg-isr-rx".into())
        .policy(fifo(55))
        .affinity(cpu0_mask())
        .spawn(move || {
            let h = eg_isr_addr as freertos::EventGroupHandle;
            let got = unsafe {
                freertos::x_event_group_wait_bits(
                    h,
                    0x05,
                    freertos::PD_TRUE,
                    freertos::PD_TRUE,
                    freertos::pd_ms_to_ticks(200),
                )
            };
            eg_isr_obs_w.store(got, Ordering::Release);
        })
        .unwrap();
    ax_thread::sleep(Duration::from_millis(8));
    let mut eg_hw = freertos::PD_FALSE;
    assert_eq!(
        unsafe { freertos::x_event_group_set_bits_from_isr(eg_isr, 0x01, &raw mut eg_hw) },
        freertos::PD_PASS
    );
    assert_eq!(
        unsafe { freertos::x_event_group_set_bits_from_isr(eg_isr, 0x04, &raw mut eg_hw) },
        freertos::PD_PASS
    );
    eg_waiter.join().unwrap();
    assert_eq!(eg_isr_obs.load(Ordering::Acquire) & 0x05, 0x05);
    assert_eq!(unsafe { freertos::x_event_group_get_bits(eg_isr) }, 0);
    unsafe { freertos::v_event_group_delete(eg_isr) };

    unsafe {
        freertos::v_queue_delete(queue);
        freertos::v_semaphore_delete(mutex);
        freertos::v_event_group_delete(events);
    }
    println!("  PASS: FreeRTOS C ABI task/queue/PI-mutex/event-group verified (sum={sum})");
}

/// Real-time latency benchmarks: context switch, priority wake preemption, and RtQueue RTT.
fn run_rt_benchmarks() {
    println!("\n=== Real-Time Performance Benchmarks ===");
    const ITERS: usize = 500;

    // (a) Priority WaitQueue wake preemption latency (Fair coordinator -> FIFO(80) waiter).
    let wq = Arc::new(WaitQueue::new_priority());
    let epoch = Instant::now();
    let gen_num = Arc::new(AtomicUsize::new(0));
    let done_num = Arc::new(AtomicUsize::new(0));
    let start_ns = Arc::new(AtomicU64::new(0));
    let samples = Arc::new(Mutex::new(Vec::<u64>::with_capacity(ITERS)));

    let w_wq = Arc::clone(&wq);
    let w_gen = Arc::clone(&gen_num);
    let w_done = Arc::clone(&done_num);
    let w_st = Arc::clone(&start_ns);
    let w_smp = Arc::clone(&samples);
    let waiter = ax_thread::Builder::new()
        .name("bench-wake".into())
        .policy(fifo(80))
        .affinity(cpu0_mask())
        .spawn(move || {
            for g in 1..=ITERS {
                w_wq.wait_until(|| w_gen.load(Ordering::Acquire) >= g);
                let dt = (epoch.elapsed().as_nanos() as u64)
                    .saturating_sub(w_st.load(Ordering::Acquire));
                w_smp.lock().unwrap().push(dt);
                w_done.store(g, Ordering::Release);
            }
        })
        .unwrap();

    for g in 1..=ITERS {
        start_ns.store(epoch.elapsed().as_nanos() as u64, Ordering::Relaxed);
        gen_num.store(g, Ordering::Release);
        wq.notify_one();
        while done_num.load(Ordering::Acquire) != g {
            ax_thread::yield_now();
        }
    }
    waiter.join().unwrap();

    let mut wake_lat = samples.lock().unwrap().clone();
    wake_lat.sort_unstable();
    let wake_avg = wake_lat.iter().sum::<u64>() / wake_lat.len() as u64;
    let wake_p50 = wake_lat[wake_lat.len() / 2];
    let wake_p99 = wake_lat[(wake_lat.len() * 99) / 100];
    println!(
        "BENCH priority_wake_preempt_ns samples={ITERS} min={} p50={} avg={} p99={} max={}",
        wake_lat[0],
        wake_p50,
        wake_avg,
        wake_p99,
        wake_lat[wake_lat.len() - 1]
    );

    // (b) RtQueue ping-pong RTT between two FIFO(75) tasks.
    let q_req = Arc::new(RtQueue::<u32>::new(4));
    let q_rep = Arc::new(RtQueue::<u32>::new(4));
    let rq = Arc::clone(&q_req);
    let rp = Arc::clone(&q_rep);
    let responder = ax_thread::Builder::new()
        .name("bench-q-echo".into())
        .policy(fifo(75))
        .affinity(cpu0_mask())
        .spawn(move || {
            for _ in 0..ITERS {
                let v = rq.recv().unwrap();
                rp.send(v + 1).unwrap();
            }
        })
        .unwrap();

    let mut q_lat = Vec::with_capacity(ITERS);
    for i in 0..ITERS as u32 {
        let t0 = Instant::now();
        q_req.send(i).unwrap();
        let reply = q_rep.recv().unwrap();
        assert_eq!(reply, i + 1);
        q_lat.push(t0.elapsed().as_nanos() as u64);
    }
    responder.join().unwrap();

    q_lat.sort_unstable();
    let q_avg = q_lat.iter().sum::<u64>() / q_lat.len() as u64;
    let q_p50 = q_lat[q_lat.len() / 2];
    let q_p99 = q_lat[(q_lat.len() * 99) / 100];
    println!(
        "BENCH rt_queue_rtt_ns samples={ITERS} min={} p50={} avg={} p99={} max={}",
        q_lat[0],
        q_p50,
        q_avg,
        q_p99,
        q_lat[q_lat.len() - 1]
    );
}

fn main() {
    println!("=== ArceOS Stage 10 RT Scheduling & FreeRTOS Demo ===");
    test_fifo_preemption_and_policy_api();
    test_round_robin_timeslice_rotation();
    test_deadline_edf_cbs();
    test_priority_inheritance_mutex();
    test_priority_ordered_wait_queue_and_semaphore();
    test_rt_queue();
    test_event_group();
    test_task_notification();
    test_software_timer_and_jitter();
    test_freertos_c_abi_compat();
    run_rt_benchmarks();
    println!("ARCEOS_RTOS_DEMO_PASSED");
}
