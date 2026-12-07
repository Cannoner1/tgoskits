//! Bounded FIFO messages with priority-ordered senders and receivers.

use alloc::collections::VecDeque;
use core::num::NonZeroUsize;

use super::{RawSpinLock, Semaphore, SemaphoreError};
use crate::time::MonotonicDeadline;

/// Fixed storage for messages. Construct in task context before sharing with an IRQ.
pub struct Queue<T> {
    messages: RawSpinLock<VecDeque<T>>,
    spaces: Semaphore,
    items: Semaphore,
}

impl<T> Queue<T> {
    /// Allocates all message slots up front.
    pub fn new(capacity: NonZeroUsize) -> Self {
        Self {
            messages: RawSpinLock::new(VecDeque::with_capacity(capacity.get())),
            spaces: Semaphore::new(capacity.get()),
            items: Semaphore::new(0),
        }
    }

    /// Waits for a slot. A failed wait returns the unsent value.
    pub fn send(&self, value: T) -> Result<(), (SemaphoreError, T)> {
        if let Err(error) = self.spaces.down() {
            return Err((error, value));
        }
        self.push_reserved(value);
        Ok(())
    }

    /// Waits for a slot until an absolute monotonic deadline.
    pub fn send_until(
        &self,
        value: T,
        deadline: MonotonicDeadline,
    ) -> Result<(), (SemaphoreError, T)> {
        if let Err(error) = self.spaces.down_until(deadline) {
            return Err((error, value));
        }
        self.push_reserved(value);
        Ok(())
    }

    /// Tries once in task or hard IRQ context. Returns the value if full.
    pub fn try_send_from_isr(&self, value: T) -> Result<(), T> {
        if !self.spaces.try_down() {
            return Err(value);
        }
        self.push_reserved(value);
        Ok(())
    }

    /// Waits for and removes the oldest message.
    pub fn receive(&self) -> Result<T, SemaphoreError> {
        self.items.down()?;
        Ok(self.pop_reserved())
    }

    /// Waits for a message until an absolute monotonic deadline.
    pub fn receive_until(&self, deadline: MonotonicDeadline) -> Result<T, SemaphoreError> {
        self.items.down_until(deadline)?;
        Ok(self.pop_reserved())
    }

    /// Tries once in task or hard IRQ context.
    pub fn try_receive_from_isr(&self) -> Option<T> {
        self.items.try_down().then(|| self.pop_reserved())
    }

    fn push_reserved(&self, value: T) {
        self.messages.lock_irqsave().push_back(value);
        self.items.up().expect("item count is bounded by capacity");
    }

    fn pop_reserved(&self) -> T {
        let item = self
            .messages
            .lock_irqsave()
            .pop_front()
            .expect("reserved item exists");
        self.spaces
            .up()
            .expect("space count is bounded by capacity");
        item
    }
}
