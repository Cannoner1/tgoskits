//! Exhaustive `loom` concurrency model checks for the production `ax-rtos-core`
//! state machines (`QueueCore`, `EventGroupCore`, `NotificationCore`, and
//! `SemaphoreCore`) under `loom::sync::*`.

use loom::{
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering},
    },
    thread,
};

use crate::{
    CoreNotifyError, CoreSemaphoreError, EventGroupCore, EventWaitMode, EventWaiter,
    FromIsrOutcome, NotificationCore, NotifyAction, NotifyWaiter, QueueCore, QueueWaiter,
    QueueWaiterKind, SemaphoreCore, SemaphorePollResult, SemaphoreWaitOrder, SemaphoreWaiter,
    SyncBackend, WaitSlotEntry, WakeTarget,
};

struct LoomSync;

impl SyncBackend for LoomSync {
    type Lock<T> = Mutex<T>;
    type LockGuard<'a, T: 'a> = MutexGuard<'a, T>;
    type Arc<T> = Arc<T>;
    type AtomicBool = AtomicBool;
    type AtomicU32 = AtomicU32;
    type PreemptGuard = ();

    #[inline]
    fn new_lock<T>(value: T) -> Self::Lock<T> {
        Mutex::new(value)
    }

    #[inline]
    fn lock_irqsave<T>(lock: &Self::Lock<T>) -> Self::LockGuard<'_, T> {
        lock.lock().expect("loom mutex poisoned")
    }

    #[inline]
    fn new_arc<T>(value: T) -> Self::Arc<T> {
        Arc::new(value)
    }

    #[inline]
    fn arc_ptr_eq<T>(a: &Self::Arc<T>, b: &Self::Arc<T>) -> bool {
        Arc::ptr_eq(a, b)
    }

    #[inline]
    fn new_atomic_bool(value: bool) -> Self::AtomicBool {
        AtomicBool::new(value)
    }

    #[inline]
    fn load_bool(atom: &Self::AtomicBool, order: Ordering) -> bool {
        atom.load(order)
    }

    #[inline]
    fn store_bool(atom: &Self::AtomicBool, value: bool, order: Ordering) {
        atom.store(value, order);
    }

    #[inline]
    fn new_atomic_u32(value: u32) -> Self::AtomicU32 {
        AtomicU32::new(value)
    }

    #[inline]
    fn load_u32(atom: &Self::AtomicU32, order: Ordering) -> u32 {
        atom.load(order)
    }

    #[inline]
    fn store_u32(atom: &Self::AtomicU32, value: u32, order: Ordering) {
        atom.store(value, order);
    }

    #[inline]
    fn enter_preempt_scope() -> Self::PreemptGuard {}

    #[inline]
    fn spin_yield() {
        loom::thread::yield_now();
    }
}

struct LoomWake {
    urgency: u8,
    higher_than_current: bool,
    wakes: Arc<AtomicUsize>,
}

impl LoomWake {
    fn new(urgency: u8, higher_than_current: bool) -> (Self, Arc<AtomicUsize>) {
        let wakes = Arc::new(AtomicUsize::new(0));
        (
            Self {
                urgency,
                higher_than_current,
                wakes: Arc::clone(&wakes),
            },
            wakes,
        )
    }
}

impl WakeTarget for LoomWake {
    type Urgency = u8;

    fn urgency(&self) -> Self::Urgency {
        self.urgency
    }

    fn wake(&self) {
        self.wakes.fetch_add(1, Ordering::Release);
    }

    fn is_higher_priority_than_current(&self) -> bool {
        self.higher_than_current
    }
}

#[test]
fn loom_rt_queue_isr_handoff_never_drops_in_irq_or_loses_wake() {
    loom::model(|| {
        let queue = Arc::new(QueueCore::<u32, LoomWake, LoomSync>::new(1));
        let (wake, wakes) = LoomWake::new(10, true);
        let irq_dropped_last = Arc::new(AtomicBool::new(false));
        let received = Arc::new(AtomicU32::new(0));

        let task = {
            let queue = Arc::clone(&queue);
            let received = Arc::clone(&received);
            thread::spawn(move || {
                let waiter = Arc::new(QueueWaiter::new(wake));
                if let Some(item) = queue.try_recv_or_enqueue(&waiter, |_| {}) {
                    received.store(item, Ordering::Release);
                    drop(waiter);
                    return;
                }
                queue.cancel_waiter_registration(QueueWaiterKind::Recv, &waiter);
                drop(waiter);
                if let Some((item, _)) = queue.try_recv_and_wake(|_| {}) {
                    received.store(item, Ordering::Release);
                }
            })
        };

        let isr = {
            let queue = Arc::clone(&queue);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                let outcome = queue
                    .try_send_and_wake(42, |w| {
                        if Arc::strong_count(w) == 1 {
                            irq_dropped_last.store(true, Ordering::Release);
                        }
                    })
                    .expect("queue capacity 1 must accept single item");
                if outcome.woke_waiter {
                    assert!(outcome.higher_priority_woken);
                }
            })
        };

        task.join().unwrap();
        isr.join().unwrap();

        assert!(
            !irq_dropped_last.load(Ordering::Acquire),
            "QueueCore::complete_wake must never drop the final waiter Arc in IRQ context"
        );
        let got = received.load(Ordering::Acquire);
        let buffered = queue.state.lock().unwrap().buffer.len();
        assert_eq!(
            usize::from(got == 42) + buffered,
            1,
            "item must be either consumed by task or remain buffered"
        );
        if wakes.load(Ordering::Acquire) > 0 {
            assert_eq!(wakes.load(Ordering::Acquire), 1);
        }
    });
}

#[test]
fn loom_event_group_clear_on_exit_honors_higher_priority_waiter() {
    loom::model(|| {
        let group = Arc::new(EventGroupCore::<LoomWake, LoomSync>::new(0));
        let (low_wake, low_wakes) = LoomWake::new(80, false);
        let (high_wake, high_wakes) = LoomWake::new(10, true);
        let low_waiter = Arc::new(EventWaiter::new(low_wake, 0b11, EventWaitMode::All, true));
        let high_waiter = Arc::new(EventWaiter::new(high_wake, 0b11, EventWaitMode::All, true));

        assert!(group.check_or_enqueue(&low_waiter).is_none());
        assert!(group.check_or_enqueue(&high_waiter).is_none());

        let irq_dropped_last = Arc::new(AtomicBool::new(false));

        let setter1 = {
            let group = Arc::clone(&group);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                let _ = group.set_bits_and_wake(0b01, |w| {
                    if Arc::strong_count(w) == 1 {
                        irq_dropped_last.store(true, Ordering::Release);
                    }
                });
            })
        };

        let setter2 = {
            let group = Arc::clone(&group);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                let _ = group.set_bits_and_wake(0b10, |w| {
                    if Arc::strong_count(w) == 1 {
                        irq_dropped_last.store(true, Ordering::Release);
                    }
                });
            })
        };

        setter1.join().unwrap();
        setter2.join().unwrap();

        assert!(
            !irq_dropped_last.load(Ordering::Acquire),
            "EventGroupCore::set_bits_and_wake must never drop the final waiter Arc"
        );
        assert!(
            high_waiter.satisfied.load(Ordering::Acquire),
            "higher-priority clear_on_exit waiter must always be satisfied"
        );
        assert_eq!(high_waiter.matched_bits.load(Ordering::Acquire), 0b11);
        assert_eq!(high_wakes.load(Ordering::Acquire), 1);
        assert!(
            !low_waiter.satisfied.load(Ordering::Acquire),
            "lower-priority waiter must not steal bits cleared by higher-priority waiter"
        );
        assert_eq!(low_wakes.load(Ordering::Acquire), 0);
        assert_eq!(group.state.lock().unwrap().bits, 0);

        group.cancel_waiter_registration(&high_waiter);
        group.cancel_waiter_registration(&low_waiter);
    });
}

#[test]
fn loom_event_group_cancel_handoff_never_drops_in_irq() {
    loom::model(|| {
        let group = Arc::new(EventGroupCore::<LoomWake, LoomSync>::new(0));
        let (wake, wakes) = LoomWake::new(10, true);
        let irq_dropped_last = Arc::new(AtomicBool::new(false));
        let task_satisfied = Arc::new(AtomicBool::new(false));

        let task = {
            let group = Arc::clone(&group);
            let task_satisfied = Arc::clone(&task_satisfied);
            thread::spawn(move || {
                let waiter = Arc::new(EventWaiter::new(wake, 0b01, EventWaitMode::Any, true));
                if let Some(observed) = group.check_or_enqueue(&waiter) {
                    assert_eq!(observed, 0b01);
                    task_satisfied.store(true, Ordering::Release);
                    drop(waiter);
                    return;
                }
                group.cancel_waiter_registration(&waiter);
                if waiter.satisfied.load(Ordering::Acquire) {
                    assert_eq!(waiter.matched_bits.load(Ordering::Acquire), 0b01);
                    assert!(waiter.handoff_complete.load(Ordering::Acquire));
                    task_satisfied.store(true, Ordering::Release);
                }
                drop(waiter);
            })
        };

        let isr = {
            let group = Arc::clone(&group);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                let _ = group.set_bits_and_wake(0b01, |w| {
                    if Arc::strong_count(w) == 1 {
                        irq_dropped_last.store(true, Ordering::Release);
                    }
                });
            })
        };

        task.join().unwrap();
        isr.join().unwrap();

        assert!(
            !irq_dropped_last.load(Ordering::Acquire),
            "EventGroupCore::set_bits_and_wake must never drop final waiter Arc during cancel race"
        );
        let remaining_bits = group.state.lock().unwrap().bits;
        if task_satisfied.load(Ordering::Acquire) {
            assert_eq!(remaining_bits, 0);
        } else {
            assert_eq!(remaining_bits, 0b01);
            assert_eq!(wakes.load(Ordering::Acquire), 0);
        }
    });
}

#[test]
fn loom_task_notification_isr_handoff_and_no_lost_signal() {
    loom::model(|| {
        let notif = Arc::new(NotificationCore::<LoomWake, LoomSync>::new());
        let (wake, wakes) = LoomWake::new(10, true);
        let irq_dropped_last = Arc::new(AtomicBool::new(false));
        let observed = Arc::new(AtomicU32::new(0));

        let task = {
            let notif = Arc::clone(&notif);
            let observed = Arc::clone(&observed);
            thread::spawn(move || {
                let waiter = Arc::new(NotifyWaiter::new(wake));
                match notif
                    .enter_wait_slot(0, u32::MAX)
                    .expect("single waiter must acquire slot")
                {
                    WaitSlotEntry::Consumed(val) => {
                        observed.store(val, Ordering::Release);
                        drop(waiter);
                        return;
                    }
                    WaitSlotEntry::AcquiredSlot => {}
                }
                if let Some(val) = notif.try_consume_wait_or_register(u32::MAX, &waiter) {
                    observed.store(val, Ordering::Release);
                    notif.release_wait_slot();
                    drop(waiter);
                    return;
                }
                notif.cancel_waiter_registration(&waiter);
                drop(waiter);
                if let Some(val) = notif.try_consume_wait(u32::MAX) {
                    observed.store(val, Ordering::Release);
                }
                notif.release_wait_slot();
            })
        };

        let notifier = {
            let notif = Arc::clone(&notif);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                let _ = notif
                    .notify_and_wake(NotifyAction::SetBits(0x5A), |w| {
                        if Arc::strong_count(w) == 1 {
                            irq_dropped_last.store(true, Ordering::Release);
                        }
                    })
                    .expect("SetBits must succeed");
            })
        };

        task.join().unwrap();
        notifier.join().unwrap();

        assert!(
            !irq_dropped_last.load(Ordering::Acquire),
            "NotificationCore::notify_and_wake must never drop the final waiter Arc"
        );
        let state = notif.state.lock().unwrap();
        assert!(!state.waiter_busy);
        assert!(state.waiter.is_none());
        let consumed = observed.load(Ordering::Acquire) == 0x5A;
        let still_pending = state.pending && state.value == 0x5A;
        assert!(
            consumed ^ still_pending,
            "notification must be either consumed once or left pending, never lost"
        );
        if wakes.load(Ordering::Acquire) > 0 {
            assert_eq!(wakes.load(Ordering::Acquire), 1);
        }
    });
}

#[test]
fn loom_task_notification_rejects_second_waiter_without_clobbering_active_waiter() {
    loom::model(|| {
        let notif = Arc::new(NotificationCore::<LoomWake, LoomSync>::new());
        let (wake_a, wakes_a) = LoomWake::new(10, true);
        let waiter_a = Arc::new(NotifyWaiter::new(wake_a));

        assert_eq!(
            notif.enter_wait_slot(0, u32::MAX),
            Ok(WaitSlotEntry::AcquiredSlot)
        );
        assert!(
            notif
                .try_consume_wait_or_register(u32::MAX, &waiter_a)
                .is_none()
        );

        let irq_dropped_last = Arc::new(AtomicBool::new(false));
        let second_waiter_rejected = Arc::new(AtomicBool::new(false));

        let second_waiter = {
            let notif = Arc::clone(&notif);
            let second_waiter_rejected = Arc::clone(&second_waiter_rejected);
            thread::spawn(move || {
                assert_eq!(
                    notif.enter_wait_slot(u32::MAX, u32::MAX),
                    Err(CoreNotifyError::WaiterAlreadyRegistered)
                );
                assert_eq!(
                    notif.try_wait_zero_timeout(u32::MAX, u32::MAX),
                    Err(CoreNotifyError::WaiterAlreadyRegistered)
                );
                assert_eq!(
                    notif.enter_take_slot(true),
                    Err(CoreNotifyError::WaiterAlreadyRegistered)
                );
                second_waiter_rejected.store(true, Ordering::Release);
            })
        };

        let notifier = {
            let notif = Arc::clone(&notif);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                let outcome = notif
                    .notify_and_wake(NotifyAction::SetValueWithOverwrite(0xBEEF), |w| {
                        if Arc::strong_count(w) == 1 {
                            irq_dropped_last.store(true, Ordering::Release);
                        }
                    })
                    .expect("SetValueWithOverwrite must succeed");
                assert!(outcome.woke_waiter);
                assert!(outcome.higher_priority_woken);
            })
        };

        second_waiter.join().unwrap();
        notifier.join().unwrap();

        assert!(second_waiter_rejected.load(Ordering::Acquire));
        assert!(!irq_dropped_last.load(Ordering::Acquire));
        assert_eq!(
            wakes_a.load(Ordering::Acquire),
            1,
            "active waiter must always receive its wakeup even under concurrent second waiter"
        );

        notif.cancel_waiter_registration(&waiter_a);
        drop(waiter_a);
        assert_eq!(notif.try_consume_wait(u32::MAX), Some(0xBEEF));
        notif.release_wait_slot();

        assert_eq!(
            notif.try_wait_zero_timeout(0, 0),
            Err(CoreNotifyError::TimedOut)
        );
    });
}

#[test]
fn loom_bounded_semaphore_two_waiters_never_exceeds_max_permits() {
    loom::model(|| {
        // Binary semaphore (`max_permits = 1`) with two blocked waiters.
        let sem = Arc::new(SemaphoreCore::<LoomWake, LoomSync>::new(
            0,
            1,
            SemaphoreWaitOrder::Priority,
        ));
        let (low_wake, low_wakes) = LoomWake::new(80, false);
        let (high_wake, high_wakes) = LoomWake::new(10, true);
        let low_waiter = Arc::new(SemaphoreWaiter::new(low_wake));
        let high_waiter = Arc::new(SemaphoreWaiter::new(high_wake));

        assert!(!sem.enqueue(&low_waiter));
        assert!(!sem.enqueue(&high_waiter));

        let irq_dropped_last = Arc::new(AtomicBool::new(false));
        let successes = Arc::new(AtomicUsize::new(0));
        let overflows = Arc::new(AtomicUsize::new(0));

        // Two concurrent producers call `up_from_isr()` before either waiter consumes.
        // Because `pending_grants` counts toward `max_permits = 1`, exactly one
        // call must succeed (waking `high_waiter`) and the second must return
        // `CountOverflow` without waking `low_waiter`.
        let producer1 = {
            let sem = Arc::clone(&sem);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            let successes = Arc::clone(&successes);
            let overflows = Arc::clone(&overflows);
            thread::spawn(move || {
                match sem.up_from_isr(|w| {
                    if Arc::strong_count(w) == 1 {
                        irq_dropped_last.store(true, Ordering::Release);
                    }
                }) {
                    Ok(outcome) => {
                        assert_eq!(
                            outcome,
                            FromIsrOutcome {
                                woke_waiter: true,
                                higher_priority_woken: true,
                            }
                        );
                        successes.fetch_add(1, Ordering::AcqRel);
                    }
                    Err(CoreSemaphoreError::CountOverflow) => {
                        overflows.fetch_add(1, Ordering::AcqRel);
                    }
                }
            })
        };

        let producer2 = {
            let sem = Arc::clone(&sem);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            let successes = Arc::clone(&successes);
            let overflows = Arc::clone(&overflows);
            thread::spawn(move || {
                match sem.up_from_isr(|w| {
                    if Arc::strong_count(w) == 1 {
                        irq_dropped_last.store(true, Ordering::Release);
                    }
                }) {
                    Ok(outcome) => {
                        assert_eq!(
                            outcome,
                            FromIsrOutcome {
                                woke_waiter: true,
                                higher_priority_woken: true,
                            }
                        );
                        successes.fetch_add(1, Ordering::AcqRel);
                    }
                    Err(CoreSemaphoreError::CountOverflow) => {
                        overflows.fetch_add(1, Ordering::AcqRel);
                    }
                }
            })
        };

        producer1.join().unwrap();
        producer2.join().unwrap();

        assert!(!irq_dropped_last.load(Ordering::Acquire));
        assert_eq!(successes.load(Ordering::Acquire), 1);
        assert_eq!(overflows.load(Ordering::Acquire), 1);
        assert_eq!(high_wakes.load(Ordering::Acquire), 1);
        assert_eq!(low_wakes.load(Ordering::Acquire), 0);
        {
            let state = sem.state.lock().unwrap();
            assert_eq!(state.permits, 0);
            assert_eq!(state.pending_grants, 1);
            assert_eq!(state.waiters.len(), 1);
        }

        // Once the high-priority waiter consumes its grant, `pending_grants`
        // drops to 0 and a subsequent `up_from_isr` may grant `low_waiter`.
        assert_eq!(
            sem.poll_waiter(&high_waiter, false),
            SemaphorePollResult::Granted
        );
        sem.cancel_or_transfer_registration(&high_waiter, true, |_| {});
        drop(high_waiter);

        let second_outcome = sem
            .up_from_isr(|_| {})
            .expect("binary semaphore must allow next give after prior grant is consumed");
        assert_eq!(
            second_outcome,
            FromIsrOutcome {
                woke_waiter: true,
                higher_priority_woken: false,
            }
        );
        assert_eq!(low_wakes.load(Ordering::Acquire), 1);
        assert_eq!(
            sem.poll_waiter(&low_waiter, false),
            SemaphorePollResult::Granted
        );
        sem.cancel_or_transfer_registration(&low_waiter, true, |_| {});
        drop(low_waiter);

        // With no waiters left, `up_from_isr` stores a permit without falsely
        // setting `woke_waiter` or `higher_priority_woken`.
        let idle_outcome = sem
            .up_from_isr(|_| {})
            .expect("empty binary semaphore must accept one unallocated permit");
        assert_eq!(idle_outcome, FromIsrOutcome::default());
        assert_eq!(
            sem.up_from_isr(|_| {}),
            Err(CoreSemaphoreError::CountOverflow)
        );
    });
}

#[test]
fn loom_bounded_semaphore_cancelled_grant_transfers_reservation_without_overflow() {
    loom::model(|| {
        // Binary semaphore (`max_permits = 1`) with two blocked waiters:
        // Waiter 1 races cancellation against producer `up_from_isr()`.
        // If Waiter 1 receives the grant and drops without consuming it,
        // `cancel_or_transfer_registration` must hand that existing reservation
        // directly to Waiter 2 without failing `CountOverflow` or losing it.
        let sem = Arc::new(SemaphoreCore::<LoomWake, LoomSync>::new(
            0,
            1,
            SemaphoreWaitOrder::Priority,
        ));
        let (w1_wake, _w1_wakes) = LoomWake::new(10, true);
        let (w2_wake, w2_wakes) = LoomWake::new(50, false);
        let waiter2 = Arc::new(SemaphoreWaiter::new(w2_wake));
        assert!(!sem.enqueue(&waiter2));

        let irq_dropped_last = Arc::new(AtomicBool::new(false));
        let w1_enqueued = Arc::new(AtomicBool::new(false));

        let cancelling_waiter = {
            let sem = Arc::clone(&sem);
            let w1_enqueued = Arc::clone(&w1_enqueued);
            thread::spawn(move || {
                let waiter1 = Arc::new(SemaphoreWaiter::new(w1_wake));
                if sem.enqueue(&waiter1) {
                    // Acquired unallocated permit directly; release it back so waiter2 gets it.
                    let _ = sem.up_from_isr(|_| {});
                    return;
                }
                w1_enqueued.store(true, Ordering::Release);
                // Drop registration without consuming the grant (simulating park/timer error).
                sem.cancel_or_transfer_registration(&waiter1, false, |_| {});
                drop(waiter1);
            })
        };

        let producer = {
            let sem = Arc::clone(&sem);
            let irq_dropped_last = Arc::clone(&irq_dropped_last);
            thread::spawn(move || {
                sem.up_from_isr(|w| {
                    if Arc::strong_count(w) == 1 {
                        irq_dropped_last.store(true, Ordering::Release);
                    }
                })
                .expect("single binary semaphore give must succeed");
            })
        };

        cancelling_waiter.join().unwrap();
        producer.join().unwrap();

        assert!(
            !irq_dropped_last.load(Ordering::Acquire),
            "SemaphoreCore must never drop final waiter Arc in IRQ during cancel race"
        );
        // Regardless of interleaving, the single permit must reach Waiter 2
        // (either directly or via reservation transfer), never lost and never > 1.
        assert_eq!(w2_wakes.load(Ordering::Acquire), 1);
        assert_eq!(
            sem.poll_waiter(&waiter2, false),
            SemaphorePollResult::Granted
        );
        sem.cancel_or_transfer_registration(&waiter2, true, |_| {});
        drop(waiter2);

        let state = sem.state.lock().unwrap();
        assert_eq!(state.permits, 0);
        assert_eq!(state.pending_grants, 0);
        assert!(state.waiters.is_empty());
    });
}
