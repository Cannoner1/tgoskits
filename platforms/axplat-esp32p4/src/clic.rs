//! CLIC and SYSTIMER for ESP32-P4 v3.x (TRM sections 2.9.2, 14.4.2 and 17).

use core::hint::spin_loop;

use crate::{read_reg, smp::current_cpu, sync::IrqSpinLock, write_reg};

const CLIC: usize = 0x2080_0000;
pub(crate) const TIMER_IRQ: usize = 16;
pub(crate) const UART0_IRQ: usize = 20;
const CORE0_TIMER_ROUTE: usize = 0x500d_60d4; // CORE0_SYSTIMER_TARGET0_INT_MAP_REG
const UART0_ROUTE: usize = 0x500d_607c; // CORE0_UART0_INT_MAP_REG
const LEVEL: u32 = 0x3f;
const UNMASKED_THRESHOLD: u32 = 0x1f;
const LEVEL_ATTR: u32 = 0xc0; // M-mode, active-high level, SHV=0 (non-vectored).
const CLIC_ENABLE: u32 = 1 << 8;

const HP_CLKRST: usize = 0x500e_6000;
const TIMER: usize = 0x500e_2000;
const TIMER_CONF: usize = TIMER;
const UNIT0_OP: usize = TIMER + 0x04;
const VALUE_HI: usize = TIMER + 0x40;
const VALUE_LO: usize = TIMER + 0x44;
const INT_ENA: usize = TIMER + 0x64;
const INT_CLR: usize = TIMER + 0x6c;
const RUN_UNIT0: u32 = (1 << 31) | (1 << 30); // Clock and UNIT0 enabled, no stall on CPU halt.
static SYSTIMER_LOCK: IrqSpinLock = IrqSpinLock::new();

fn setup_local_clic() {
    write_reg(CLIC, 3); // v3 MNLBITS=3; leave the other mode fields at zero.
    // TRM §2.9.2.6: aligned word accesses atomically cover IP/IE/ATTR/CTL.
    // IE=0 disables delivery; IP=0 clears edge pending (level pending follows the source).
    for irq in [3, 7].into_iter().chain(16..48) {
        configure_line(irq, UNMASKED_THRESHOLD, false);
    }
}

// CPU0 boot only. The shared timer and matrix reset precede CPU1 release.
pub(crate) fn setup_primary_irq_routes() {
    setup_local_clic();
    // ESP-IDF hw_ver3 hp_sys_clkrst_reg.h: change only INTRMTX/SYSTIMER clock gates
    // and SYSTIMER clock select; preserve unrelated clocks and reserved fields.
    let apb_clk = HP_CLKRST + 0x1c;
    write_reg(apb_clk, read_reg(apb_clk) | (1 << 23) | (1 << 4));
    let timer_clk = HP_CLKRST + 0x98;
    write_reg(timer_clk, (read_reg(timer_clk) & !(1 << 29)) | (1 << 30)); // XTAL.
    pulse_reset(HP_CLKRST + 0xc8, 1); // Drop any matrix routes left by the boot chain.
    pulse_reset(HP_CLKRST + 0xc4, 1 << 5);

    write_reg(TIMER_CONF, RUN_UNIT0);
    write_reg(INT_ENA, 0);
    write_reg(INT_CLR, 0b111);
    write_reg(CORE0_TIMER_ROUTE, TIMER_IRQ as u32);
    write_reg(UART0_ROUTE, UART0_IRQ as u32);

    #[cfg(feature = "smp")]
    {
        crate::smp::clear_ipi(0);
        write_reg(0x500d_613c, crate::smp::IPI_IRQ as u32); // CPU0 FROM_CPU_INTR0.
    }
}

#[cfg(feature = "smp")]
pub(crate) fn setup_secondary_irq_routes() {
    setup_local_clic();
    crate::smp::clear_ipi(1);
    write_reg(0x500d_68dc, TIMER_IRQ as u32); // CPU1 SYSTIMER_TARGET2.
    write_reg(0x500d_6940, crate::smp::IPI_IRQ as u32); // CPU1 FROM_CPU_INTR1.
}

pub(crate) fn set_line(irq: usize, enabled: bool) {
    configure_line(irq, LEVEL, enabled);
}

pub(crate) fn program_oneshot(deadline: u64) {
    SYSTIMER_LOCK.with(|| {
        let target = current_target();
        let irq = 1 << target;
        let work = 1 << (24 - target);
        let conf = read_reg(TIMER_CONF) & !work;
        write_reg(TIMER_CONF, conf);
        write_reg(INT_CLR, irq);
        write_reg(TIMER + 0x34 + target * 4, 0);
        // Keep the shared snapshot latch stable until both words are read.
        let deadline = deadline.max(snapshot() + 1);
        write_reg(
            TIMER + 0x1c + target * 8,
            (deadline >> 32) as u32 & 0xf_ffff,
        );
        write_reg(TIMER + 0x20 + target * 8, deadline as u32);
        write_reg(TIMER + 0x50 + target * 4, 1);
        write_reg(INT_ENA, read_reg(INT_ENA) | irq);
        write_reg(TIMER_CONF, conf | work);
    });
}

pub(crate) fn cancel_oneshot() {
    SYSTIMER_LOCK.with(|| {
        let target = current_target();
        let irq = 1 << target;
        let work = 1 << (24 - target);
        write_reg(TIMER_CONF, read_reg(TIMER_CONF) & !work);
        write_reg(INT_ENA, read_reg(INT_ENA) & !irq);
        write_reg(INT_CLR, irq);
    });
}

fn current_target() -> usize {
    // The interrupt matrix maps target 0 to CPU0 and target 2 to CPU1.
    current_cpu() * 2
}

fn configure_line(irq: usize, level: u32, enabled: bool) {
    write_reg(
        CLIC + 0x1000 + 4 * irq,
        (level << 24) | (LEVEL_ATTR << 16) | if enabled { CLIC_ENABLE } else { 0 },
    );
}

fn pulse_reset(addr: usize, bit: u32) {
    // These are R/W reset control bits, not W1C registers; preserve other reset controls.
    let prev = read_reg(addr) & !bit;
    write_reg(addr, prev | bit);
    write_reg(addr, prev);
}

pub(crate) fn counter() -> u64 {
    SYSTIMER_LOCK.with(snapshot)
}

fn snapshot() -> u64 {
    write_reg(UNIT0_OP, 1 << 30);
    while read_reg(UNIT0_OP) & (1 << 29) == 0 {
        spin_loop();
    }
    (u64::from(read_reg(VALUE_HI)) << 32) | u64::from(read_reg(VALUE_LO))
}
