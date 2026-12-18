//! ROM-configured UART0 and its receive interrupt on HP CPU0.

use core::hint::spin_loop;

use ax_plat::console::ConsoleIrqEvent;

use crate::{read_reg, sync::IrqSpinLock, write_reg};

static TX_LOCK: IrqSpinLock = IrqSpinLock::new();

const UART0: usize = 0x500c_a000;
const STATUS: usize = UART0 + 0x1c;
const INT_STATUS: usize = UART0 + 0x08;
const INT_ENABLE: usize = UART0 + 0x0c;
const INT_CLEAR: usize = UART0 + 0x10;
const CONF1: usize = UART0 + 0x24;
const TIMEOUT_CONF: usize = UART0 + 0x64;
const REG_UPDATE: usize = UART0 + 0x98;

const RX_FULL: u32 = 1 << 0;
const RX_ERROR: u32 = (1 << 2) | (1 << 3);
const RX_OVERRUN: u32 = 1 << 4;
const RX_TIMEOUT: u32 = 1 << 8;
const RX_IRQS: u32 = RX_FULL | RX_ERROR | RX_OVERRUN | RX_TIMEOUT;
const RX_FIFO_CAPACITY: usize = 128;
const TX_FIFO_CAPACITY: u32 = 128;
const RX_THRESHOLD_MASK: u32 = 0xff;
const RX_TIMEOUT_CONFIG_MASK: u32 = (0x3ff << 2) | 1;

fn tx_fifo_full() -> bool {
    (read_reg(STATUS) >> 16) & 0xff >= TX_FIFO_CAPACITY
}

/// Best-effort ROM handoff notice from HP CPU0, before binding per-CPU state.
pub(super) fn announce_boot() {
    boot_trace(b"ArceOS ESP32-P4: entered kernel\r\n");
}

/// Short progress messages before CPU1 starts, with local IRQs masked.
#[inline(never)]
pub(super) fn boot_trace(message: &[u8]) {
    crate::camera::terminal::record(message);
    // No other writer is active. A busy UART must never block kernel entry.
    for &byte in message {
        if !(0..10_000).any(|_| !tx_fifo_full()) {
            return;
        }
        write_reg(UART0, byte.into());
    }
}

/// Writes bytes to the polling UART0 TX console configured by the ROM.
pub fn write_bytes(bytes: &[u8]) {
    // Bound how many polling writes can delay local RX and timer IRQs.
    for chunk in bytes.chunks(16) {
        TX_LOCK.with(|| {
            crate::camera::terminal::record(chunk);
            for &byte in chunk {
                while tx_fifo_full() {
                    spin_loop();
                }
                write_reg(UART0, byte.into());
            }
        });
    }
}

/// Drains the bytes already present in the FIFO. The caller masks local IRQs.
pub(crate) fn read_bytes(bytes: &mut [u8]) -> usize {
    let count = bytes.len().min(rx_fifo_len());
    for byte in &mut bytes[..count] {
        *byte = read_reg(UART0) as u8;
    }
    // RX_FULL is sticky and can reassert after the entry acknowledgement
    // while the FIFO is still above its threshold.
    if count != 0 && rx_fifo_len() == 0 {
        write_reg(INT_CLEAR, RX_FULL);
    }
    count
}

fn rx_fifo_len() -> usize {
    (read_reg(STATUS) & 0xff) as usize
}

/// Configures the device sources while the local CLIC line is still masked.
pub(crate) fn set_rx_irq_enabled(enabled: bool) {
    let mask = read_reg(INT_ENABLE) & !RX_IRQS;
    write_reg(INT_ENABLE, mask);
    if !enabled {
        return;
    }

    // The v3 UART raises RX_FULL above the threshold. The separate RX timeout
    // makes one character (including Enter) readable without a second byte.
    write_reg(CONF1, (read_reg(CONF1) & !RX_THRESHOLD_MASK) | 1);
    let timeout = (read_reg(TIMEOUT_CONF) & !RX_TIMEOUT_CONFIG_MASK) | (16 << 2) | 1;
    write_reg(TIMEOUT_CONF, timeout);
    write_reg(REG_UPDATE, 1);
    while read_reg(REG_UPDATE) & 1 != 0 {
        spin_loop();
    }
    // Drop the bytes already present when taking ownership from the ROM.
    // A sender that keeps writing must not hold up console initialization.
    for _ in 0..rx_fifo_len().min(RX_FIFO_CAPACITY) {
        let _ = read_reg(UART0);
    }
    write_reg(INT_CLEAR, RX_IRQS);
    write_reg(INT_ENABLE, mask | RX_IRQS);
}

/// Acknowledges the sampled causes. The runtime drains the FIFO immediately
/// afterwards. A byte arriving during acknowledgement can still raise RX_TIMEOUT.
pub(crate) fn handle_rx_irq() -> ConsoleIrqEvent {
    let pending = read_reg(INT_STATUS) & RX_IRQS;
    if pending == 0 {
        return ConsoleIrqEvent::empty();
    }
    write_reg(INT_CLEAR, pending);
    let mut events = ConsoleIrqEvent::empty();
    events.set(
        ConsoleIrqEvent::RX_READY,
        pending & (RX_FULL | RX_TIMEOUT) != 0,
    );
    events.set(ConsoleIrqEvent::RX_ERROR, pending & RX_ERROR != 0);
    events.set(ConsoleIrqEvent::OVERRUN, pending & RX_OVERRUN != 0);
    events
}
