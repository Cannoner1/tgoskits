//! Direct, coalescing notification for one task.

use alloc::sync::Arc;

use super::irq::{IrqWaitCell, IrqWorkerWaiter};
use crate::thread::{TaskError, ThreadId, current};

/// Single consuming task. Registration storage is reused across waits.
pub struct TaskNotification {
    owner: ThreadId,
    cell: Arc<IrqWaitCell>,
    waiter: IrqWorkerWaiter,
}

impl TaskNotification {
    /// Binds the receiver to the calling task.
    ///
    /// Use the shared cell's [`notify`](IrqWaitCell::notify) method from task or
    /// hard IRQ context. Wait on this cell only through the returned receiver.
    pub fn for_current() -> Result<(Self, Arc<IrqWaitCell>), TaskError> {
        current::validate_blocking_context()?;
        let owner = current::current_thread_handle()?;
        let cell = Arc::new(IrqWaitCell::new());
        Ok((
            Self {
                owner: owner.id(),
                cell: Arc::clone(&cell),
                waiter: IrqWorkerWaiter::new(owner.wake_handle()),
            },
            cell,
        ))
    }

    /// Consumes one pending notification or sleeps until one arrives.
    pub fn wait(&mut self) -> Result<(), TaskError> {
        current::validate_blocking_context()?;
        if current::current_thread_id()? != self.owner {
            return Err(TaskError::InvalidConfiguration);
        }
        self.waiter.wait(&self.cell)
    }
}
