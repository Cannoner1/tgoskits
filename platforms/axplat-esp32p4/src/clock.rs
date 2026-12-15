//! MSPI PLL calibration, XTAL bus configuration and HP clock diagnostics.

use crate::{read_reg, write_reg};

const HP_CLK_CTRL: usize = 0x5011_1040;
const ROOT0: usize = 0x500e_6004;
const UPDATE: u32 = 1 << 4;
const ROOT1: usize = 0x500e_6008;
const ROOT2: usize = 0x500e_600c;
const MEM_DIV: u32 = 0xff;
const SYS_DIV: u32 = 0xff << 24;
const APB_DIV: u32 = 0xff << 16;

const LPPERI_BASE: usize = 0x5012_0000;
const LPPERI_CLK_EN_OFFSET: usize = 0x00;
const LPPERI_CK_EN_LP_I2CMST: u32 = 1 << 27;
const I2C_ANA_MST_BASE: usize = 0x5012_4000;
const I2C_ANA_MST_I2C0_CTRL_OFFSET: usize = 0x00;
const I2C_ANA_MST_ANA_CONF1_OFFSET: usize = 0x1c;
const I2C_ANA_MST_ANA_CONF2_OFFSET: usize = 0x20;
const I2C_ANA_MST_CLK160M_OFFSET: usize = 0x34;
const I2C_ANA_MST_CLK_SEL_160M: u32 = 1 << 0;
const I2C_ANA_MST_ANA_CONF_MASK: u32 = 0x00ff_ffff;
const I2C_ANA_MST_MSPI_XTAL_SEL: u32 = 1 << 9;
const I2C_ANA_MST_BUSY: u32 = 1 << 25;
const I2C_ANA_MST_WR_CNTL: u32 = 1 << 24;
const I2C_ANA_MST_DATA_SHIFT: u32 = 16;
const I2C_ANA_MST_ADDR_SHIFT: u32 = 8;

// ESP-IDF v5.5, esp_rom_regi2c_esp32p4.c and ESP32-P4 clk_tree_ll.h.
// Only HP0 touches the analog bus, before any other HP core can start.
pub(super) struct Mpll;

impl Mpll {
    pub(super) fn access<T>(&self, operation: impl FnOnce() -> T) -> T {
        let gate = LPPERI_BASE + LPPERI_CLK_EN_OFFSET;
        let clock = I2C_ANA_MST_BASE + I2C_ANA_MST_CLK160M_OFFSET;
        let conf1 = I2C_ANA_MST_BASE + I2C_ANA_MST_ANA_CONF1_OFFSET;
        let conf2 = I2C_ANA_MST_BASE + I2C_ANA_MST_ANA_CONF2_OFFSET;
        let old_gate = read_reg(gate);
        write_reg(gate, old_gate | LPPERI_CK_EN_LP_I2CMST);
        let old_clock = read_reg(clock);
        write_reg(clock, old_clock | I2C_ANA_MST_CLK_SEL_160M);
        let old1 = read_reg(conf1);
        let old2 = read_reg(conf2);
        write_reg(conf2, old2 & !I2C_ANA_MST_ANA_CONF_MASK);
        write_reg(conf1, old1 & !I2C_ANA_MST_ANA_CONF_MASK);
        write_reg(
            conf2,
            (old2 & !I2C_ANA_MST_ANA_CONF_MASK) | I2C_ANA_MST_MSPI_XTAL_SEL,
        );
        let result = operation();
        write_reg(conf2, old2);
        write_reg(conf1, old1);
        write_reg(clock, old_clock);
        write_reg(gate, old_gate);
        result
    }

    fn transaction(&self, addr: u8, value: Option<u8>) -> Option<u8> {
        const CTRL: usize = I2C_ANA_MST_BASE + I2C_ANA_MST_I2C0_CTRL_OFFSET;
        let ready = || (0..100_000).any(|_| read_reg(CTRL) & I2C_ANA_MST_BUSY == 0);
        const MPLL_BLOCK: u32 = 0x63;
        let write = value.map_or(0, |v| {
            I2C_ANA_MST_WR_CNTL | (u32::from(v) << I2C_ANA_MST_DATA_SHIFT)
        });
        if !ready() {
            return None;
        }
        write_reg(
            CTRL,
            MPLL_BLOCK | (u32::from(addr) << I2C_ANA_MST_ADDR_SHIFT) | write,
        );
        ready().then(|| (read_reg(CTRL) >> I2C_ANA_MST_DATA_SHIFT) as u8)
    }

    pub(super) fn read(&self, addr: u8) -> Option<u8> {
        self.transaction(addr, None)
    }

    pub(super) fn write(&self, addr: u8, value: u8) -> Option<()> {
        self.transaction(addr, Some(value)).map(|_| ())
    }
}

/// Use the normal XTAL dividers from ESP-IDF rtc_clk_cpu_freq_to_xtal
/// instead of the slower ROM reset dividers. Only accept this specific
/// integer-divider handoff. Never switch CPU or flash clock sources here.
pub(super) fn prepare_psram_bus() -> bool {
    let cpu = read_reg(ROOT0);
    let mem = read_reg(ROOT1);
    let apb = read_reg(ROOT2);
    if read_reg(HP_CLK_CTRL) & 3 != 0
        || cpu & (UPDATE | (0x00ff_ffff << 5)) != 0
        || mem != 1
        || apb & APB_DIV != 1 << 16
        || apb & !APB_DIV != 0
    {
        return true;
    }
    crate::uart::boot_trace(b"PSRAM: XTAL bus update\r\n");
    write_reg(ROOT1, mem & !MEM_DIV);
    write_reg(ROOT2, apb & !APB_DIV);
    write_reg(ROOT0, cpu | UPDATE);
    if !(0..100_000).any(|_| read_reg(ROOT0) & UPDATE == 0)
        || read_reg(ROOT1) & (SYS_DIV | MEM_DIV) != 0
        || read_reg(ROOT2) & APB_DIV != 0
    {
        return false;
    }
    crate::uart::boot_trace(b"PSRAM: XTAL MEM/SYS/APB div 1\r\n");
    true
}

/// Sample mcycle over 2 ms of the independent 16 MHz system timer.
pub fn camera_clock_info() -> (u32, u32, u32, u32, u32) {
    fn cycles() -> u32 {
        let value: u32;
        // SAFETY: HP0 runs in M-mode with access to mcycle.
        unsafe { core::arch::asm!("csrr {}, mcycle", out(reg) value, options(nostack)) };
        value
    }
    let t0 = crate::clic::counter();
    let c0 = cycles();
    let mut ticks = 0;
    for _ in 0..100_000 {
        ticks = crate::clic::counter().wrapping_sub(t0) & ((1 << 52) - 1);
        if ticks >= 32_000 {
            break;
        }
    }
    let elapsed = cycles().wrapping_sub(c0);
    let mhz = if ticks >= 32_000 {
        ((u64::from(elapsed) * 16 + ticks / 2) / ticks) as u32
    } else {
        0
    };
    (
        mhz,
        read_reg(HP_CLK_CTRL) & 3,
        (read_reg(ROOT1) & MEM_DIV) + 1,
        ((read_reg(ROOT1) & SYS_DIV) >> 24) + 1,
        ((read_reg(ROOT2) & APB_DIV) >> 16) + 1,
    )
}
