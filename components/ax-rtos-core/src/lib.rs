//! OS-independent RTOS synchronization state machines shared between `ax-task`
//! production primitives and exhaustive `loom` concurrency verification.
//!
//! All state machines in this crate are parameterized over [`SyncBackend`] so
//! production code monomorphizes zero-cost against `ax-task`'s `RawSpinLock`,
//! `PreemptScope`, `alloc::sync::Arc`, and `core::sync::atomic::*`, while unit
//! tests inside this crate drive the exact same production state transitions
//! under `loom::sync::*` without requiring a linked `TaskRuntime` provider.

#![no_std]

extern crate alloc;

#[cfg(test)]
extern crate std;

use alloc::collections::VecDeque;
use core::{
    ops::{Deref, DerefMut},
    sync::atomic::Ordering,
};

pub const ISR_WAKE_BATCH: usize = 16;

/// Synchronization primitive backend abstracting production kernel primitives
/// from `loom` model-checking primitives.
pub trait SyncBackend: Sized {
    type Lock<T>;
    type LockGuard<'a, T: 'a>: DerefMut<Target = T>
    where
        Self: 'a;
    type Arc<T>: Deref<Target = T> + Clone;
    type AtomicBool;
    type AtomicU32;
    type PreemptGuard;

    fn new_lock<T>(value: T) -> Self::Lock<T>;
    fn lock_irqsave<T>(lock: &Self::Lock<T>) -> Self::LockGuard<'_, T>;
    fn new_arc<T>(value: T) -> Self::Arc<T>;
    fn arc_ptr_eq<T>(a: &Self::Arc<T>, b: &Self::Arc<T>) -> bool;
    fn new_atomic_bool(value: bool) -> Self::AtomicBool;
    fn load_bool(atom: &Self::AtomicBool, order: Ordering) -> bool;
    fn store_bool(atom: &Self::AtomicBool, value: bool, order: Ordering);
    fn new_atomic_u32(value: u32) -> Self::AtomicU32;
    fn load_u32(atom: &Self::AtomicU32, order: Ordering) -> u32;
    fn store_u32(atom: &Self::AtomicU32, value: u32, order: Ordering);
    fn enter_preempt_scope() -> Self::PreemptGuard;
    fn spin_yield();
}

/// Abstract wake handle for a blocked task.
pub trait WakeTarget {
    type Urgency: Ord + Copy;

    fn urgency(&self) -> Self::Urgency;
    fn wake(&self);
    fn is_higher_priority_than_current(&self) -> bool;
}

/// Outcome returned by `*_from_isr` operations indicating whether a woken task
/// outranks the interrupted context.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct FromIsrOutcome {
    /// Whether at least one blocked task was woken by the ISR operation.
    pub woke_waiter: bool,
    /// Whether any woken waiter has strictly higher effective scheduling urgency
    /// than the interrupted task (analogous to FreeRTOS `pxHigherPriorityTaskWoken`).
    pub higher_priority_woken: bool,
}

/// Condition matching mode for [`EventGroupCore`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EventWaitMode {
    /// Wake when any bit in the requested mask is set.
    Any,
    /// Wake only when every bit in the requested mask is set simultaneously.
    All,
}

impl EventWaitMode {
    #[inline]
    pub const fn matches(self, current_bits: u32, mask: u32) -> bool {
        match self {
            Self::Any => (current_bits & mask) != 0,
            Self::All => (current_bits & mask) == mask,
        }
    }
}

/// Update rule applied to a [`NotificationCore`] value when notified.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NotifyAction {
    /// Mark notification pending without altering the stored value.
    NoAction,
    /// Bitwise OR the given bits into the stored notification value.
    SetBits(u32),
    /// Increment the stored notification value (wrapping on `u32::MAX`).
    Increment,
    /// Unconditionally replace the stored notification value.
    SetValueWithOverwrite(u32),
    /// Replace the stored value only if no previous notification is pending.
    SetValueWithoutOverwrite(u32),
}

// ============================================================================
// RtQueue shared state machine
// ============================================================================

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QueueWaiterKind {
    Send,
    Recv,
}

pub struct QueueWaiter<W, B: SyncBackend> {
    pub wake: W,
    pub notified: B::AtomicBool,
    pub handoff_complete: B::AtomicBool,
}

impl<W, B: SyncBackend> QueueWaiter<W, B> {
    pub fn new(wake: W) -> Self {
        Self {
            wake,
            notified: B::new_atomic_bool(false),
            handoff_complete: B::new_atomic_bool(false),
        }
    }
}

pub struct QueueState<T, W, B: SyncBackend> {
    pub buffer: VecDeque<T>,
    pub capacity: usize,
    pub send_waiters: VecDeque<B::Arc<QueueWaiter<W, B>>>,
    pub recv_waiters: VecDeque<B::Arc<QueueWaiter<W, B>>>,
}

pub struct QueueCore<T, W, B: SyncBackend> {
    pub state: B::Lock<QueueState<T, W, B>>,
}

impl<T, W: WakeTarget, B: SyncBackend> QueueCore<T, W, B> {
    pub fn new(capacity: usize) -> Self {
        assert!(capacity > 0, "RtQueue capacity must be non-zero");
        Self {
            state: B::new_lock(QueueState {
                buffer: VecDeque::with_capacity(capacity),
                capacity,
                send_waiters: VecDeque::new(),
                recv_waiters: VecDeque::new(),
            }),
        }
    }

    pub fn try_send_and_wake<F>(&self, item: T, on_before_drop: F) -> Result<FromIsrOutcome, T>
    where
        F: FnMut(&B::Arc<QueueWaiter<W, B>>),
    {
        let _preempt = B::enter_preempt_scope();
        let waiter = {
            let mut state = B::lock_irqsave(&self.state);
            if state.buffer.len() >= state.capacity {
                return Err(item);
            }
            state.buffer.push_back(item);
            pop_highest_priority_queue_waiter::<W, B>(&mut state.recv_waiters)
        };
        Ok(self.complete_wake(waiter, on_before_drop))
    }

    pub fn try_recv_and_wake<F>(&self, on_before_drop: F) -> Option<(T, FromIsrOutcome)>
    where
        F: FnMut(&B::Arc<QueueWaiter<W, B>>),
    {
        let _preempt = B::enter_preempt_scope();
        let (item, waiter) = {
            let mut state = B::lock_irqsave(&self.state);
            let item = state.buffer.pop_front()?;
            let waiter = pop_highest_priority_queue_waiter::<W, B>(&mut state.send_waiters);
            (item, waiter)
        };
        let outcome = self.complete_wake(waiter, on_before_drop);
        Some((item, outcome))
    }

    pub fn try_send_or_enqueue<F>(
        &self,
        item: T,
        waiter: &B::Arc<QueueWaiter<W, B>>,
        on_before_drop: F,
    ) -> Result<(), T>
    where
        F: FnMut(&B::Arc<QueueWaiter<W, B>>),
    {
        let mut replacement = VecDeque::new();
        let recv_waiter = loop {
            let mut state = B::lock_irqsave(&self.state);
            if state.buffer.len() < state.capacity {
                state.buffer.push_back(item);
                break pop_highest_priority_queue_waiter::<W, B>(&mut state.recv_waiters);
            }
            if state.send_waiters.len() < state.send_waiters.capacity() {
                state.send_waiters.push_back(waiter.clone());
                return Err(item);
            }
            if replacement.capacity() > state.send_waiters.len() {
                replacement.append(&mut state.send_waiters);
                core::mem::swap(&mut state.send_waiters, &mut replacement);
                state.send_waiters.push_back(waiter.clone());
                return Err(item);
            }
            let cap = state
                .send_waiters
                .len()
                .checked_add(1)
                .expect("queue waiter count exhausted");
            drop(state);
            replacement = VecDeque::with_capacity(cap);
        };
        let _ = self.complete_wake(recv_waiter, on_before_drop);
        Ok(())
    }

    pub fn try_recv_or_enqueue<F>(
        &self,
        waiter: &B::Arc<QueueWaiter<W, B>>,
        on_before_drop: F,
    ) -> Option<T>
    where
        F: FnMut(&B::Arc<QueueWaiter<W, B>>),
    {
        let mut replacement = VecDeque::new();
        let (item, send_waiter) = loop {
            let mut state = B::lock_irqsave(&self.state);
            if let Some(item) = state.buffer.pop_front() {
                let send_waiter =
                    pop_highest_priority_queue_waiter::<W, B>(&mut state.send_waiters);
                break (item, send_waiter);
            }
            if state.recv_waiters.len() < state.recv_waiters.capacity() {
                state.recv_waiters.push_back(waiter.clone());
                return None;
            }
            if replacement.capacity() > state.recv_waiters.len() {
                replacement.append(&mut state.recv_waiters);
                core::mem::swap(&mut state.recv_waiters, &mut replacement);
                state.recv_waiters.push_back(waiter.clone());
                return None;
            }
            let cap = state
                .recv_waiters
                .len()
                .checked_add(1)
                .expect("queue waiter count exhausted");
            drop(state);
            replacement = VecDeque::with_capacity(cap);
        };
        let _ = self.complete_wake(send_waiter, on_before_drop);
        Some(item)
    }

    pub fn complete_wake<F>(
        &self,
        waiter: Option<B::Arc<QueueWaiter<W, B>>>,
        mut on_before_drop: F,
    ) -> FromIsrOutcome
    where
        F: FnMut(&B::Arc<QueueWaiter<W, B>>),
    {
        let Some(waiter) = waiter else {
            return FromIsrOutcome::default();
        };
        let _preempt = B::enter_preempt_scope();
        let higher_priority_woken = waiter.wake.is_higher_priority_than_current();
        waiter.wake.wake();
        let _state = B::lock_irqsave(&self.state);
        B::store_bool(&waiter.handoff_complete, true, Ordering::Release);
        // Registration spins until `handoff_complete` is observed under this
        // same lock, so dropping `waiter` here never runs the final `Arc` drop
        // inside an IRQ handler.
        on_before_drop(&waiter);
        drop(waiter);
        FromIsrOutcome {
            woke_waiter: true,
            higher_priority_woken,
        }
    }

    pub fn cancel_waiter_registration(
        &self,
        kind: QueueWaiterKind,
        waiter: &B::Arc<QueueWaiter<W, B>>,
    ) {
        loop {
            let mut state = B::lock_irqsave(&self.state);
            let waiters = match kind {
                QueueWaiterKind::Send => &mut state.send_waiters,
                QueueWaiterKind::Recv => &mut state.recv_waiters,
            };
            if let Some(index) = waiters.iter().position(|w| B::arc_ptr_eq(w, waiter)) {
                waiters.remove(index);
            }
            let notified = B::load_bool(&waiter.notified, Ordering::Acquire);
            if notified && !B::load_bool(&waiter.handoff_complete, Ordering::Acquire) {
                drop(state);
                B::spin_yield();
                continue;
            }
            break;
        }
    }
}

fn pop_highest_priority_queue_waiter<W: WakeTarget, B: SyncBackend>(
    waiters: &mut VecDeque<B::Arc<QueueWaiter<W, B>>>,
) -> Option<B::Arc<QueueWaiter<W, B>>> {
    let mut best: Option<(usize, W::Urgency)> = None;
    for (index, waiter) in waiters.iter().enumerate() {
        let urgency = waiter.wake.urgency();
        if best.is_none_or(|(_, best_urgency)| urgency < best_urgency) {
            best = Some((index, urgency));
        }
    }
    let (best_index, _) = best?;
    let waiter = waiters.remove(best_index)?;
    B::store_bool(&waiter.notified, true, Ordering::Release);
    Some(waiter)
}

// ============================================================================
// EventGroup shared state machine
// ============================================================================

pub struct EventWaiter<W, B: SyncBackend> {
    pub wake: W,
    pub mask: u32,
    pub mode: EventWaitMode,
    pub clear_on_exit: bool,
    pub matched_bits: B::AtomicU32,
    pub satisfied: B::AtomicBool,
    pub handoff_complete: B::AtomicBool,
}

impl<W, B: SyncBackend> EventWaiter<W, B> {
    pub fn new(wake: W, mask: u32, mode: EventWaitMode, clear_on_exit: bool) -> Self {
        Self {
            wake,
            mask,
            mode,
            clear_on_exit,
            matched_bits: B::new_atomic_u32(0),
            satisfied: B::new_atomic_bool(false),
            handoff_complete: B::new_atomic_bool(false),
        }
    }
}

pub struct EventGroupState<W, B: SyncBackend> {
    pub bits: u32,
    pub waiters: VecDeque<B::Arc<EventWaiter<W, B>>>,
}

impl<W, B: SyncBackend> EventGroupState<W, B> {
    pub const fn new(initial_bits: u32) -> Self {
        Self {
            bits: initial_bits,
            waiters: VecDeque::new(),
        }
    }
}

pub struct EventGroupCore<W, B: SyncBackend> {
    pub state: B::Lock<EventGroupState<W, B>>,
}

impl<W, B: SyncBackend> EventGroupCore<W, B> {
    pub const fn from_lock(state: B::Lock<EventGroupState<W, B>>) -> Self {
        Self { state }
    }

    pub fn new(initial_bits: u32) -> Self {
        Self {
            state: B::new_lock(EventGroupState::new(initial_bits)),
        }
    }
}

impl<W: WakeTarget, B: SyncBackend> EventGroupCore<W, B> {
    pub fn set_bits_and_wake<F>(&self, bits: u32, mut on_before_drop: F) -> (u32, FromIsrOutcome)
    where
        F: FnMut(&B::Arc<EventWaiter<W, B>>),
    {
        let _preempt = B::enter_preempt_scope();
        let mut outcome = FromIsrOutcome::default();
        {
            let mut state = B::lock_irqsave(&self.state);
            state.bits |= bits;
        }

        let mut published_bits;
        loop {
            let mut batch: [Option<B::Arc<EventWaiter<W, B>>>; ISR_WAKE_BATCH] =
                [const { None }; ISR_WAKE_BATCH];
            let mut count = 0;
            {
                let mut state = B::lock_irqsave(&self.state);
                while count < ISR_WAKE_BATCH {
                    let Some(waiter) = pop_highest_priority_event_waiter::<W, B>(&mut state) else {
                        break;
                    };
                    batch[count] = Some(waiter);
                    count += 1;
                }
                published_bits = state.bits;
            }
            if count == 0 {
                break;
            }
            for waiter in batch.iter().take(count).flatten() {
                outcome.woke_waiter = true;
                if waiter.wake.is_higher_priority_than_current() {
                    outcome.higher_priority_woken = true;
                }
                waiter.wake.wake();
            }
            let _state = B::lock_irqsave(&self.state);
            for slot in batch.iter_mut().take(count) {
                if let Some(waiter) = slot.take() {
                    B::store_bool(&waiter.handoff_complete, true, Ordering::Release);
                    // Waiter registration spins until `handoff_complete` under
                    // this same lock, so dropping here never frees in IRQ.
                    on_before_drop(&waiter);
                    drop(waiter);
                }
            }
        }
        (published_bits, outcome)
    }

    pub fn check_or_enqueue(&self, waiter: &B::Arc<EventWaiter<W, B>>) -> Option<u32> {
        let mut replacement = VecDeque::new();
        loop {
            let mut state = B::lock_irqsave(&self.state);
            if waiter.mode.matches(state.bits, waiter.mask) {
                let observed = state.bits;
                if waiter.clear_on_exit {
                    state.bits &= !waiter.mask;
                }
                return Some(observed);
            }
            if state.waiters.len() < state.waiters.capacity() {
                state.waiters.push_back(waiter.clone());
                return None;
            }
            if replacement.capacity() > state.waiters.len() {
                replacement.append(&mut state.waiters);
                core::mem::swap(&mut state.waiters, &mut replacement);
                state.waiters.push_back(waiter.clone());
                return None;
            }
            let cap = state
                .waiters
                .len()
                .checked_add(1)
                .expect("event group waiter count exhausted");
            drop(state);
            replacement = VecDeque::with_capacity(cap);
        }
    }

    pub fn remove_waiter_locked(
        state: &mut EventGroupState<W, B>,
        waiter: &B::Arc<EventWaiter<W, B>>,
    ) {
        if let Some(index) = state.waiters.iter().position(|w| B::arc_ptr_eq(w, waiter)) {
            state.waiters.remove(index);
        }
    }

    pub fn cancel_waiter_registration(&self, waiter: &B::Arc<EventWaiter<W, B>>) {
        loop {
            let mut state = B::lock_irqsave(&self.state);
            Self::remove_waiter_locked(&mut state, waiter);
            let satisfied = B::load_bool(&waiter.satisfied, Ordering::Acquire);
            if satisfied && !B::load_bool(&waiter.handoff_complete, Ordering::Acquire) {
                drop(state);
                B::spin_yield();
                continue;
            }
            break;
        }
    }
}

fn pop_highest_priority_event_waiter<W: WakeTarget, B: SyncBackend>(
    state: &mut EventGroupState<W, B>,
) -> Option<B::Arc<EventWaiter<W, B>>> {
    let mut best: Option<(usize, W::Urgency)> = None;
    for (index, waiter) in state.waiters.iter().enumerate() {
        if !waiter.mode.matches(state.bits, waiter.mask) {
            continue;
        }
        let urgency = waiter.wake.urgency();
        if best.is_none_or(|(_, best_urgency)| urgency < best_urgency) {
            best = Some((index, urgency));
        }
    }
    let (best_index, _) = best?;
    let waiter = state.waiters.remove(best_index)?;
    let observed = state.bits;
    if waiter.clear_on_exit {
        state.bits &= !waiter.mask;
    }
    B::store_u32(&waiter.matched_bits, observed, Ordering::Release);
    B::store_bool(&waiter.satisfied, true, Ordering::Release);
    Some(waiter)
}

// ============================================================================
// TaskNotification shared state machine (single exclusive waiter contract)
// ============================================================================

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoreNotifyError {
    ValueNotOverwritten,
    WaiterAlreadyRegistered,
    TimedOut,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WaitSlotEntry {
    Consumed(u32),
    AcquiredSlot,
}

pub struct NotifyWaiter<W, B: SyncBackend> {
    pub wake: W,
    pub notified: B::AtomicBool,
    pub handoff_complete: B::AtomicBool,
}

impl<W, B: SyncBackend> NotifyWaiter<W, B> {
    pub fn new(wake: W) -> Self {
        Self {
            wake,
            notified: B::new_atomic_bool(false),
            handoff_complete: B::new_atomic_bool(false),
        }
    }
}

pub struct NotificationState<W, B: SyncBackend> {
    pub value: u32,
    pub pending: bool,
    pub waiter_busy: bool,
    pub waiter: Option<B::Arc<NotifyWaiter<W, B>>>,
}

impl<W, B: SyncBackend> NotificationState<W, B> {
    pub const fn new() -> Self {
        Self {
            value: 0,
            pending: false,
            waiter_busy: false,
            waiter: None,
        }
    }
}

impl<W, B: SyncBackend> Default for NotificationState<W, B> {
    fn default() -> Self {
        Self::new()
    }
}

pub struct NotificationCore<W, B: SyncBackend> {
    pub state: B::Lock<NotificationState<W, B>>,
}

impl<W, B: SyncBackend> NotificationCore<W, B> {
    pub const fn from_lock(state: B::Lock<NotificationState<W, B>>) -> Self {
        Self { state }
    }

    pub fn new() -> Self {
        Self {
            state: B::new_lock(NotificationState::new()),
        }
    }
}

impl<W, B: SyncBackend> Default for NotificationCore<W, B> {
    fn default() -> Self {
        Self::new()
    }
}

impl<W: WakeTarget, B: SyncBackend> NotificationCore<W, B> {
    pub fn notify_and_wake<F>(
        &self,
        action: NotifyAction,
        mut on_before_drop: F,
    ) -> Result<FromIsrOutcome, CoreNotifyError>
    where
        F: FnMut(&B::Arc<NotifyWaiter<W, B>>),
    {
        let _preempt = B::enter_preempt_scope();
        let waiter = {
            let mut state = B::lock_irqsave(&self.state);
            match action {
                NotifyAction::NoAction => {}
                NotifyAction::SetBits(bits) => state.value |= bits,
                NotifyAction::Increment => state.value = state.value.wrapping_add(1),
                NotifyAction::SetValueWithOverwrite(val) => state.value = val,
                NotifyAction::SetValueWithoutOverwrite(val) => {
                    if state.pending {
                        return Err(CoreNotifyError::ValueNotOverwritten);
                    }
                    state.value = val;
                }
            }
            state.pending = true;
            if let Some(waiter) = state.waiter.take() {
                B::store_bool(&waiter.notified, true, Ordering::Release);
                Some(waiter)
            } else {
                None
            }
        };

        let Some(waiter) = waiter else {
            return Ok(FromIsrOutcome::default());
        };
        let higher_priority_woken = waiter.wake.is_higher_priority_than_current();
        waiter.wake.wake();
        let _state = B::lock_irqsave(&self.state);
        B::store_bool(&waiter.handoff_complete, true, Ordering::Release);
        on_before_drop(&waiter);
        drop(waiter);
        Ok(FromIsrOutcome {
            woke_waiter: true,
            higher_priority_woken,
        })
    }

    pub fn try_wait_zero_timeout(
        &self,
        clear_on_entry: u32,
        clear_on_exit: u32,
    ) -> Result<u32, CoreNotifyError> {
        let mut state = B::lock_irqsave(&self.state);
        if state.waiter_busy {
            return Err(CoreNotifyError::WaiterAlreadyRegistered);
        }
        if state.pending {
            let observed = state.value;
            state.value &= !clear_on_exit;
            state.pending = false;
            return Ok(observed);
        }
        state.value &= !clear_on_entry;
        Err(CoreNotifyError::TimedOut)
    }

    pub fn try_take_zero_timeout(&self, clear_count_on_exit: bool) -> Result<u32, CoreNotifyError> {
        let mut state = B::lock_irqsave(&self.state);
        if state.waiter_busy {
            return Err(CoreNotifyError::WaiterAlreadyRegistered);
        }
        if state.value > 0 {
            let count = state.value;
            state.value = if clear_count_on_exit { 0 } else { count - 1 };
            state.pending = state.value > 0;
            return Ok(count);
        }
        Err(CoreNotifyError::TimedOut)
    }

    pub fn enter_wait_slot(
        &self,
        clear_on_entry: u32,
        clear_on_exit: u32,
    ) -> Result<WaitSlotEntry, CoreNotifyError> {
        let mut state = B::lock_irqsave(&self.state);
        if state.waiter_busy {
            return Err(CoreNotifyError::WaiterAlreadyRegistered);
        }
        if state.pending {
            let observed = state.value;
            state.value &= !clear_on_exit;
            state.pending = false;
            return Ok(WaitSlotEntry::Consumed(observed));
        }
        state.value &= !clear_on_entry;
        state.waiter_busy = true;
        Ok(WaitSlotEntry::AcquiredSlot)
    }

    pub fn enter_take_slot(
        &self,
        clear_count_on_exit: bool,
    ) -> Result<WaitSlotEntry, CoreNotifyError> {
        let mut state = B::lock_irqsave(&self.state);
        if state.waiter_busy {
            return Err(CoreNotifyError::WaiterAlreadyRegistered);
        }
        if state.value > 0 {
            let count = state.value;
            state.value = if clear_count_on_exit { 0 } else { count - 1 };
            state.pending = state.value > 0;
            return Ok(WaitSlotEntry::Consumed(count));
        }
        state.waiter_busy = true;
        Ok(WaitSlotEntry::AcquiredSlot)
    }

    pub fn release_wait_slot(&self) {
        let mut state = B::lock_irqsave(&self.state);
        state.waiter_busy = false;
    }

    pub fn try_consume_wait_or_register(
        &self,
        clear_on_exit: u32,
        waiter: &B::Arc<NotifyWaiter<W, B>>,
    ) -> Option<u32> {
        let mut state = B::lock_irqsave(&self.state);
        if state.pending {
            let observed = state.value;
            state.value &= !clear_on_exit;
            state.pending = false;
            return Some(observed);
        }
        debug_assert!(
            state.waiter.is_none(),
            "exclusive waiter slot invariant prevents overwriting an active waiter"
        );
        state.waiter = Some(waiter.clone());
        None
    }

    pub fn try_consume_take_or_register(
        &self,
        clear_count_on_exit: bool,
        waiter: &B::Arc<NotifyWaiter<W, B>>,
    ) -> Option<u32> {
        let mut state = B::lock_irqsave(&self.state);
        if state.value > 0 {
            let count = state.value;
            state.value = if clear_count_on_exit { 0 } else { count - 1 };
            state.pending = state.value > 0;
            return Some(count);
        }
        debug_assert!(
            state.waiter.is_none(),
            "exclusive waiter slot invariant prevents overwriting an active waiter"
        );
        state.waiter = Some(waiter.clone());
        None
    }

    pub fn try_consume_wait(&self, clear_on_exit: u32) -> Option<u32> {
        let mut state = B::lock_irqsave(&self.state);
        if state.pending {
            let observed = state.value;
            state.value &= !clear_on_exit;
            state.pending = false;
            return Some(observed);
        }
        None
    }

    pub fn try_consume_take(&self, clear_count_on_exit: bool) -> Option<u32> {
        let mut state = B::lock_irqsave(&self.state);
        if state.value > 0 {
            let count = state.value;
            state.value = if clear_count_on_exit { 0 } else { count - 1 };
            state.pending = state.value > 0;
            return Some(count);
        }
        None
    }

    pub fn cancel_waiter_registration(&self, waiter: &B::Arc<NotifyWaiter<W, B>>) {
        loop {
            let mut state = B::lock_irqsave(&self.state);
            if let Some(current) = &state.waiter
                && B::arc_ptr_eq(current, waiter)
            {
                state.waiter = None;
            }
            let notified = B::load_bool(&waiter.notified, Ordering::Acquire);
            if notified && !B::load_bool(&waiter.handoff_complete, Ordering::Acquire) {
                drop(state);
                B::spin_yield();
                continue;
            }
            break;
        }
    }
}

// ============================================================================
// Bounded Semaphore shared state machine (with outstanding-grant accounting)
// ============================================================================

/// Waiter wakeup ordering policy for [`SemaphoreCore`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum SemaphoreWaitOrder {
    /// Wake waiters in arrival (FIFO) order.
    #[default]
    Fifo,
    /// Wake highest-urgency waiter first, breaking ties in FIFO order.
    Priority,
}

/// Core semaphore error returned when permit capacity would be exceeded.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoreSemaphoreError {
    CountOverflow,
}

/// Result of polling a registered semaphore waiter under lock.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SemaphorePollResult {
    /// Grant confirmed and `pending_grants` decremented; caller owns the permit.
    Granted,
    /// Grant was published by producer, but `handoff_complete` is not yet set.
    HandoffInProgress,
    /// Not granted and removed from the queue as requested.
    Cancelled,
    /// Still queued without a grant; caller may proceed to park.
    Pending,
}

pub struct SemaphoreWaiter<W, B: SyncBackend> {
    pub wake: W,
    pub granted: B::AtomicBool,
    pub handoff_complete: B::AtomicBool,
}

impl<W, B: SyncBackend> SemaphoreWaiter<W, B> {
    pub fn new(wake: W) -> Self {
        Self {
            wake,
            granted: B::new_atomic_bool(false),
            handoff_complete: B::new_atomic_bool(false),
        }
    }
}

pub struct SemaphoreState<W, B: SyncBackend> {
    pub permits: usize,
    /// Number of permits handed directly to popped waiters that have not yet
    /// been consumed by the woken task or transferred upon cancellation.
    ///
    /// Invariant: `permits + pending_grants <= max_permits`.
    pub pending_grants: usize,
    pub waiters: VecDeque<B::Arc<SemaphoreWaiter<W, B>>>,
}

impl<W, B: SyncBackend> SemaphoreState<W, B> {
    pub const fn new(permits: usize) -> Self {
        Self {
            permits,
            pending_grants: 0,
            waiters: VecDeque::new(),
        }
    }
}

pub struct SemaphoreCore<W, B: SyncBackend> {
    pub state: B::Lock<SemaphoreState<W, B>>,
    pub order: SemaphoreWaitOrder,
    pub max_permits: usize,
}

impl<W, B: SyncBackend> SemaphoreCore<W, B> {
    pub const fn from_lock(
        state: B::Lock<SemaphoreState<W, B>>,
        order: SemaphoreWaitOrder,
        max_permits: usize,
    ) -> Self {
        Self {
            state,
            order,
            max_permits,
        }
    }

    pub fn new(permits: usize, max_permits: usize, order: SemaphoreWaitOrder) -> Self {
        assert!(max_permits > 0, "semaphore max_permits must be non-zero");
        assert!(
            permits <= max_permits,
            "semaphore initial permits must not exceed max_permits"
        );
        Self {
            state: B::new_lock(SemaphoreState::new(permits)),
            order,
            max_permits,
        }
    }

    pub fn try_down(&self) -> bool {
        let mut state = B::lock_irqsave(&self.state);
        if state.permits == 0 {
            return false;
        }
        state.permits -= 1;
        true
    }

    /// Returns `true` if an unallocated permit was consumed immediately instead
    /// of queuing `waiter`.
    pub fn enqueue(&self, waiter: &B::Arc<SemaphoreWaiter<W, B>>) -> bool {
        let mut replacement = VecDeque::new();
        loop {
            let mut state = B::lock_irqsave(&self.state);
            if state.permits != 0 {
                state.permits -= 1;
                return true;
            }
            if state.waiters.len() < state.waiters.capacity() {
                state.waiters.push_back(waiter.clone());
                return false;
            }
            if replacement.capacity() > state.waiters.len() {
                replacement.append(&mut state.waiters);
                core::mem::swap(&mut state.waiters, &mut replacement);
                state.waiters.push_back(waiter.clone());
                return false;
            }
            let capacity = state
                .waiters
                .len()
                .checked_add(1)
                .expect("waiter count exhausted");
            drop(state);
            replacement = VecDeque::with_capacity(capacity);
        }
    }

    pub fn remove_locked(state: &mut SemaphoreState<W, B>, waiter: &B::Arc<SemaphoreWaiter<W, B>>) {
        if let Some(index) = state.waiters.iter().position(|w| B::arc_ptr_eq(w, waiter)) {
            state.waiters.remove(index);
        }
    }

    pub fn poll_waiter(
        &self,
        waiter: &B::Arc<SemaphoreWaiter<W, B>>,
        cancel_if_ungranted: bool,
    ) -> SemaphorePollResult {
        let mut state = B::lock_irqsave(&self.state);
        if B::load_bool(&waiter.granted, Ordering::Acquire) {
            if B::load_bool(&waiter.handoff_complete, Ordering::Acquire) {
                debug_assert!(
                    state.pending_grants > 0,
                    "consumed semaphore grant must correspond to a pending_grants entry"
                );
                state.pending_grants -= 1;
                return SemaphorePollResult::Granted;
            }
            return SemaphorePollResult::HandoffInProgress;
        }
        if cancel_if_ungranted {
            Self::remove_locked(&mut state, waiter);
            return SemaphorePollResult::Cancelled;
        }
        SemaphorePollResult::Pending
    }

    pub fn is_granted_locked(&self, waiter: &B::Arc<SemaphoreWaiter<W, B>>) -> bool {
        let _state = B::lock_irqsave(&self.state);
        B::load_bool(&waiter.granted, Ordering::Acquire)
    }
}

impl<W: WakeTarget, B: SyncBackend> SemaphoreCore<W, B> {
    /// Releases one permit or hands it directly to the next queued waiter while
    /// enforcing `permits + pending_grants <= max_permits`.
    pub fn up_from_isr<F>(
        &self,
        mut on_before_drop: F,
    ) -> Result<FromIsrOutcome, CoreSemaphoreError>
    where
        F: FnMut(&B::Arc<SemaphoreWaiter<W, B>>),
    {
        let _preempt = B::enter_preempt_scope();
        let waiter = {
            let mut state = B::lock_irqsave(&self.state);
            let total_outstanding = state
                .permits
                .checked_add(state.pending_grants)
                .ok_or(CoreSemaphoreError::CountOverflow)?;
            if total_outstanding >= self.max_permits {
                return Err(CoreSemaphoreError::CountOverflow);
            }
            if let Some(waiter) = pop_next_semaphore_waiter::<W, B>(&mut state.waiters, self.order)
            {
                state.pending_grants += 1;
                B::store_bool(&waiter.granted, true, Ordering::Release);
                Some(waiter)
            } else {
                state.permits += 1;
                None
            }
        };
        let Some(waiter) = waiter else {
            return Ok(FromIsrOutcome::default());
        };
        let higher_priority_woken = waiter.wake.is_higher_priority_than_current();
        waiter.wake.wake();
        let _state = B::lock_irqsave(&self.state);
        B::store_bool(&waiter.handoff_complete, true, Ordering::Release);
        on_before_drop(&waiter);
        drop(waiter);
        Ok(FromIsrOutcome {
            woke_waiter: true,
            higher_priority_woken,
        })
    }

    /// Cleans up a waiter registration on drop.
    ///
    /// If the waiter was granted a permit but did not consume it, transfers the
    /// existing `pending_grants` reservation directly to the next queued waiter
    /// (or converts it back to an unallocated permit) without creating a new
    /// permit or tripping `CountOverflow`.
    pub fn cancel_or_transfer_registration<F>(
        &self,
        waiter: &B::Arc<SemaphoreWaiter<W, B>>,
        consumed: bool,
        mut on_before_drop: F,
    ) where
        F: FnMut(&B::Arc<SemaphoreWaiter<W, B>>),
    {
        if consumed {
            return;
        }
        let _preempt = B::enter_preempt_scope();
        let transfer_target = loop {
            let mut state = B::lock_irqsave(&self.state);
            Self::remove_locked(&mut state, waiter);
            let granted = B::load_bool(&waiter.granted, Ordering::Acquire);
            if granted && !B::load_bool(&waiter.handoff_complete, Ordering::Acquire) {
                drop(state);
                B::spin_yield();
                continue;
            }
            if granted {
                debug_assert!(
                    state.pending_grants > 0,
                    "cancelled semaphore grant must have an active pending_grants entry"
                );
                if let Some(next_waiter) =
                    pop_next_semaphore_waiter::<W, B>(&mut state.waiters, self.order)
                {
                    // Transfer existing reservation directly (`pending_grants` unchanged).
                    B::store_bool(&next_waiter.granted, true, Ordering::Release);
                    break Some(next_waiter);
                } else {
                    state.pending_grants -= 1;
                    state.permits += 1;
                    break None;
                }
            }
            break None;
        };
        if let Some(next_waiter) = transfer_target {
            next_waiter.wake.wake();
            let _state = B::lock_irqsave(&self.state);
            B::store_bool(&next_waiter.handoff_complete, true, Ordering::Release);
            on_before_drop(&next_waiter);
            drop(next_waiter);
        }
    }
}

fn pop_next_semaphore_waiter<W: WakeTarget, B: SyncBackend>(
    waiters: &mut VecDeque<B::Arc<SemaphoreWaiter<W, B>>>,
    order: SemaphoreWaitOrder,
) -> Option<B::Arc<SemaphoreWaiter<W, B>>> {
    match order {
        SemaphoreWaitOrder::Fifo => waiters.pop_front(),
        SemaphoreWaitOrder::Priority => {
            let mut best: Option<(usize, W::Urgency)> = None;
            for (index, waiter) in waiters.iter().enumerate() {
                let urgency = waiter.wake.urgency();
                if best.is_none_or(|(_, best_urgency)| urgency < best_urgency) {
                    best = Some((index, urgency));
                }
            }
            let (best_index, _) = best?;
            waiters.remove(best_index)
        }
    }
}

#[cfg(all(test, not(miri)))]
mod loom_tests;
