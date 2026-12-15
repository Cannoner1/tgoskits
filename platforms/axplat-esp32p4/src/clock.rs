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
const MPLL_BLOCK: u8 = 0x63;
const DIG_REG_BLOCK: u8 = 0x6d;
const BIAS_BLOCK: u8 = 0x6a;
const DIG_REG_SELECT: u32 = 1 << 10;
const BIAS_SELECT: u32 = 1 << 12;
const CPU_PLL_SELECT: u32 = 1 << 11;
const MPLL_SELECT: u32 = 1 << 9;

const PMU_BASE: usize = 0x5011_5000;
const PMU_DIG_POWER: usize = PMU_BASE + 0x00;
const PMU_ICG_HP_FUNC: usize = PMU_BASE + 0x04;
const PMU_ICG_HP_APB: usize = PMU_BASE + 0x08;
const PMU_HP_SYS_CNTL: usize = PMU_BASE + 0x10;
const PMU_HP_CK_POWER: usize = PMU_BASE + 0x14;
const PMU_HP_BIAS: usize = PMU_BASE + 0x18;
const PMU_HP_BACKUP: usize = PMU_BASE + 0x1c;
const PMU_HP_BACKUP_CLK: usize = PMU_BASE + 0x20;
const PMU_HP_SYSCLK: usize = PMU_BASE + 0x24;
const PMU_HP_REG0: usize = PMU_BASE + 0x28;
const PMU_HP_REG1: usize = PMU_BASE + 0x2c;
const PMU_HP_XTAL: usize = PMU_BASE + 0x30;
const PMU_IMM_HP_CK_POWER: usize = PMU_BASE + 0xcc;
const PMU_POWER_DCDC_SWITCH: usize = PMU_BASE + 0x10c;
const PMU_RF_PWC: usize = PMU_BASE + 0x15c;
const PMU_DCM_CTRL: usize = PMU_BASE + 0x204;
const LP_SYS_SYS_CTRL: usize = 0x5011_0008;
const EFUSE_MAC_SYS2: usize = 0x5012_d04c;

fn delay_us(us: u32) {
    let start = crate::clic::counter();
    let ticks = u64::from(us) * 16;
    while crate::clic::counter().wrapping_sub(start) < ticks {
        core::hint::spin_loop();
    }
}

fn chip_revision() -> u32 {
    let raw = read_reg(EFUSE_MAC_SYS2);
    let minor = raw & 0xf;
    let major = (((raw >> 23) & 1) << 2) | ((raw >> 4) & 3);
    major * 100 + minor
}

fn analog_access<T>(select: u32, operation: impl FnOnce() -> T) -> T {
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
        (old2 & !I2C_ANA_MST_ANA_CONF_MASK) | select,
    );
    let result = operation();
    write_reg(conf2, old2);
    write_reg(conf1, old1);
    write_reg(clock, old_clock);
    write_reg(gate, old_gate);
    result
}

fn regi2c_transaction(block: u8, addr: u8, value: Option<u8>) -> Option<u8> {
    const CTRL: usize = I2C_ANA_MST_BASE + I2C_ANA_MST_I2C0_CTRL_OFFSET;
    let ready = || (0..100_000).any(|_| read_reg(CTRL) & I2C_ANA_MST_BUSY == 0);
    let write = value.map_or(0, |v| {
        I2C_ANA_MST_WR_CNTL | (u32::from(v) << I2C_ANA_MST_DATA_SHIFT)
    });
    if !ready() {
        return None;
    }
    write_reg(
        CTRL,
        u32::from(block) | (u32::from(addr) << I2C_ANA_MST_ADDR_SHIFT) | write,
    );
    ready().then(|| (read_reg(CTRL) >> I2C_ANA_MST_DATA_SHIFT) as u8)
}

fn regi2c_write_mask(
    select: u32,
    block: u8,
    addr: u8,
    msb: u8,
    lsb: u8,
    value: u8,
) -> bool {
    analog_access(select, || {
        let Some(old) = regi2c_transaction(block, addr, None) else {
            return false;
        };
        let width = msb - lsb + 1;
        let mask = if width >= 8 {
            0xffu8
        } else {
            ((1u16 << width) - 1) as u8
        };
        let merged = (old & !(mask << lsb)) | ((value & mask) << lsb);
        regi2c_transaction(block, addr, Some(merged)).is_some()
    })
}

/// Reproduce ESP-IDF's pmu_init() and rtc_clk_init() power path that the ROM
/// handoff never ran: active PMU defaults, LDO trims, regulator bias and the
/// switch of the HP core supply to the internal DCDC buck. Without the buck
/// at its 1.25 V setting the CPU locks up as soon as HP_ROOT switches to CPLL.
fn prepare_power() -> bool {
    write_reg(PMU_DIG_POWER, 0);
    write_reg(PMU_ICG_HP_FUNC, 0xffff_ffff);
    write_reg(PMU_ICG_HP_APB, 0xffff_ffff);
    write_reg(PMU_HP_SYS_CNTL, 0);
    write_reg(PMU_HP_CK_POWER, 0x7f80_0000);
    write_reg(PMU_HP_SYSCLK, 1 << 27);
    write_reg(PMU_HP_BIAS, (27 << 18) | (1 << 23) | (1 << 25));
    let reg0 = read_reg(PMU_HP_REG0);
    write_reg(
        PMU_HP_REG0,
        (reg0 & !((1 << 16) | (1 << 17) | (0xf << 23))) | (1 << 14),
    );
    write_reg(PMU_HP_REG1, read_reg(PMU_HP_REG1) & !(0x3f << 26));
    write_reg(PMU_HP_XTAL, read_reg(PMU_HP_XTAL) | (1 << 31));
    write_reg(PMU_HP_BACKUP, 0x0100_00a0);
    write_reg(PMU_HP_BACKUP_CLK, 0xffff_ffff);

    // rtc_clk_init: DIG/BIAS analog trims, HP regulator powered with default dbias.
    if !regi2c_write_mask(DIG_REG_SELECT, DIG_REG_BLOCK, 10, 1, 0, 3)
        || !regi2c_write_mask(DIG_REG_SELECT, DIG_REG_BLOCK, 13, 3, 2, 0)
        || !regi2c_write_mask(BIAS_SELECT, BIAS_BLOCK, 4, 3, 0, 0)
    {
        return false;
    }
    let reg0 = read_reg(PMU_HP_REG0);
    write_reg(
        PMU_HP_REG0,
        (reg0 & !(0x1f << 27)) | (24 << 27) | (1 << 18),
    );
    let pvt = (read_reg(PMU_HP_REG0) >> 9) & 0x1f;
    let dcm_vset = if pvt > 27 { pvt } else { 27 };
    let bias = read_reg(PMU_HP_BIAS);
    write_reg(PMU_HP_BIAS, (bias & !(0x1f << 18)) | (dcm_vset << 18));

    let rev = chip_revision();
    if rev > 301 {
        write_reg(PMU_DCM_CTRL, read_reg(PMU_DCM_CTRL) | (1 << 11));
    }
    write_reg(PMU_DCM_CTRL, (read_reg(PMU_DCM_CTRL) & !(1 << 7)) | 1);
    write_reg(PMU_POWER_DCDC_SWITCH, read_reg(PMU_POWER_DCDC_SWITCH) & !3);
    write_reg(PMU_HP_REG0, read_reg(PMU_HP_REG0) | (1 << 14));
    delay_us(1000);
    if rev > 301 {
        let sys = read_reg(LP_SYS_SYS_CTRL);
        write_reg(LP_SYS_SYS_CTRL, (sys & !(0xff << 21)) | (0xef << 21));
        write_reg(PMU_DCM_CTRL, read_reg(PMU_DCM_CTRL) & !(1 << 11));
        delay_us(10);
    }
    write_reg(PMU_HP_REG0, read_reg(PMU_HP_REG0) & !(1 << 18));

    if rev >= 300 {
        write_reg(PMU_RF_PWC, read_reg(PMU_RF_PWC) | (1 << 24));
        if !regi2c_write_mask(BIAS_SELECT, BIAS_BLOCK, 0, 7, 4, 12)
            || !regi2c_write_mask(BIAS_SELECT, BIAS_BLOCK, 1, 3, 0, 12)
            || !regi2c_write_mask(MPLL_SELECT, MPLL_BLOCK, 1, 1, 0, 3)
        {
            return false;
        }
    }
    true
}

// ESP-IDF v5.5, esp_rom_regi2c_esp32p4.c and ESP32-P4 clk_tree_ll.h.
// Only HP0 touches the analog bus, before any other HP core can start.
pub(super) struct Mpll;

impl Mpll {
    pub(super) fn access<T>(&self, operation: impl FnOnce() -> T) -> T {
        analog_access(I2C_ANA_MST_MSPI_XTAL_SEL, operation)
    }

    pub(super) fn read(&self, addr: u8) -> Option<u8> {
        regi2c_transaction(MPLL_BLOCK, addr, None)
    }

    pub(super) fn write(&self, addr: u8, value: u8) -> Option<()> {
        regi2c_transaction(MPLL_BLOCK, addr, Some(value)).map(|_| ())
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

pub(super) fn trace_hex(label: &[u8], a: u32, b: u32, c: u32) {
    let mut line = [0u8; 48];
    let mut n = 0;
    for &byte in label {
        line[n] = byte;
        n += 1;
    }
    for value in [a, b, c] {
        line[n] = b' ';
        n += 1;
        for shift in (0..8).rev() {
            let digit = ((value >> (shift * 4)) & 0xf) as u8;
            line[n] = if digit < 10 {
                b'0' + digit
            } else {
                b'a' + digit - 10
            };
            n += 1;
        }
    }
    line[n] = b'\r';
    line[n + 1] = b'\n';
    crate::uart::boot_trace(&line[..n + 2]);
}

/// Runs from internal SRAM (placed in `.data`): the flash cache cannot be
/// trusted while the HP root clock is being switched. Interrupts are masked
/// until the new clock is stable. Markers are written straight to UART0.
#[inline(never)]
#[unsafe(link_section = ".data")]
unsafe fn switch_to_cpll_400() -> bool {
    const UART0: usize = 0x500c_a000;
    const UART_STATUS: usize = UART0 + 0x1c;
    macro_rules! rr {
        ($addr:expr) => {
            unsafe { core::ptr::without_provenance_mut::<u32>($addr).read_volatile() }
        };
    }
    macro_rules! ww {
        ($addr:expr, $value:expr) => {
            unsafe { core::ptr::without_provenance_mut::<u32>($addr).write_volatile($value) }
        };
    }
    macro_rules! mark {
        ($byte:expr) => {{
            while (rr!(UART_STATUS) >> 16) & 0xff >= 120 {
                core::hint::spin_loop();
            }
            ww!(UART0, $byte as u32);
        }};
    }
    macro_rules! bus_update {
        () => {{
            let ctrl = rr!(ROOT0);
            ww!(ROOT0, ctrl | UPDATE);
            for _ in 0..100_000 {
                if rr!(ROOT0) & UPDATE == 0 {
                    break;
                }
                core::hint::spin_loop();
            }
        }};
    }
    const CACHE_MAP_L1_DCACHE: u32 = 1 << 4;
    const CACHE_WRITEBACK_ALL: usize = 0x4fc0_0414;
    const CACHE_SUSPEND_L2: usize = 0x4fc0_0508;
    const CACHE_RESUME_L2: usize = 0x4fc0_050c;

    let old_status: usize;
    unsafe {
        core::arch::asm!("csrrci {}, mstatus, 8", out(reg) old_status, options(nostack));
    }
    mark!(b'A');
    // ESP-IDF esp_clk_cpu_freq_set_config_isolated: flush L1 and suspend the
    // external-memory L2 cache while HP_ROOT is switched. Everything below runs
    // from internal SRAM with no flash/PSRAM data accesses until L2 is resumed.
    // SAFETY: ROM cache functions preserve their arguments and return values;
    // no Rust ownership is involved. L2 resumes before this function returns.
    let writeback_all: extern "C" fn(u32) -> i32 =
        unsafe { core::mem::transmute(CACHE_WRITEBACK_ALL) };
    let suspend_l2: extern "C" fn() -> u32 = unsafe { core::mem::transmute(CACHE_SUSPEND_L2) };
    let resume_l2: extern "C" fn(u32) = unsafe { core::mem::transmute(CACHE_RESUME_L2) };
    let _ = writeback_all(CACHE_MAP_L1_DCACHE);
    let l2_autoload = suspend_l2();
    mark!(b'S');
    let apb = rr!(ROOT2);
    ww!(ROOT2, (apb & !APB_DIV) | (1 << 16));
    bus_update!();
    mark!(b'B');
    let root1 = rr!(ROOT1);
    ww!(ROOT1, root1 & !SYS_DIV);
    bus_update!();
    mark!(b'C');
    let root1 = rr!(ROOT1);
    ww!(ROOT1, (root1 & !MEM_DIV) | 1);
    bus_update!();
    mark!(b'D');
    let root0 = rr!(ROOT0);
    ww!(ROOT0, root0 & !(0x00ff_ffff << 5));
    bus_update!();
    mark!(b'E');
    let ctrl = rr!(HP_CLK_CTRL);
    ww!(HP_CLK_CTRL, (ctrl & !3) | 4 | (1 << 26) | 1);
    mark!(b'F');
    // SAFETY: ets_update_cpu_frequency is an ESP32-P4 ROM function that only
    // updates the ROM delay tick rate; no Rust ownership is involved.
    let set_ticks: extern "C" fn(u32) = unsafe { core::mem::transmute(0x4fc0_0044usize) };
    set_ticks(400);
    mark!(b'G');
    resume_l2(l2_autoload);
    mark!(b'R');
    if old_status & 8 != 0 {
        unsafe {
            core::arch::asm!("csrsi mstatus, 8", options(nostack));
        }
    }
    true
}

/// Raise the HP CPU root from XTAL (ROM 40 MHz) to the rev-v3 CPLL 400 MHz
/// profile used by ESP-IDF: CPU 400, MEM/AXI 200, SYS 200, APB 100.
/// Returns false and keeps the XTAL clock if calibration fails.
pub fn boost_cpu_clock() -> bool {
    const CPLL_XPD_BITS: u32 = (1 << 27) | (1 << 23);
    const CPLL_ICG_BIT: u32 = 1 << 17;
    const ANA_CONF_CPU_PLL_SEL: u32 = 1 << 11;
    const I2C_CPU_PLL: u8 = 0x67;
    // ESP-IDF regi2c_ctrl_ll CPLL calibration registers in HP_SYS_CLKRST.
    const ANA_PLL_CTRL0: usize = 0x500e_60bc;
    const CPU_PLL_CAL_END: u32 = 1 << 2;
    const CPU_PLL_CAL_STOP: u32 = 1 << 3;
    // ESP-IDF clk_ll_cpll_set_config values for rev > 1 at 400 MHz, 40 MHz XTAL.
    const CPLL_REF_DIV: u8 = 0x50;
    const CPLL_DIV_7_0: u8 = 10;
    const CPLL_DCUR: u8 = 0x73;

    if read_reg(HP_CLK_CTRL) & 3 != 0 {
        crate::uart::boot_trace(b"CPU clock: not on XTAL\r\n");
        return false;
    }
    let rev = chip_revision();
    trace_hex(
        b"CPU clock: rev/reg",
        rev,
        read_reg(PMU_HP_REG0),
        read_reg(PMU_DCM_CTRL),
    );
    // ESP-IDF pmu_init() + rtc_clk_init(): the ROM handoff never configures
    // Vcore/DCDC or the analog trims, and 400 MHz collapses without them.
    if !prepare_power() {
        crate::uart::boot_trace(b"CPU clock: power setup failed\r\n");
        return false;
    }
    trace_hex(
        b"CPU clock: powered",
        read_reg(PMU_HP_REG0),
        read_reg(PMU_DCM_CTRL),
        read_reg(PMU_POWER_DCDC_SWITCH),
    );
    crate::uart::boot_trace(b"CPU clock: power CPLL\r\n");
    write_reg(
        PMU_IMM_HP_CK_POWER,
        read_reg(PMU_IMM_HP_CK_POWER) | CPLL_XPD_BITS,
    );
    write_reg(
        PMU_IMM_HP_CK_POWER,
        read_reg(PMU_IMM_HP_CK_POWER) | CPLL_ICG_BIT,
    );
    for _ in 0..10_000 {
        core::hint::spin_loop();
    }
    trace_hex(
        b"CPU clock: pwr",
        read_reg(PMU_HP_CK_POWER),
        read_reg(PMU_IMM_HP_CK_POWER),
        read_reg(HP_CLK_CTRL),
    );

    let (calibrated, pll_ctrl, ref_read, div_read, dcur_read, cal_before, cal_after, cal_spins) =
        analog_access(ANA_CONF_CPU_PLL_SEL, || {
            let ctrl = read_reg(ANA_PLL_CTRL0);
            write_reg(ANA_PLL_CTRL0, ctrl & !CPU_PLL_CAL_STOP);
            let after_clear = read_reg(ANA_PLL_CTRL0);
            let wrote = regi2c_transaction(I2C_CPU_PLL, 2, Some(CPLL_REF_DIV)).is_some()
                && regi2c_transaction(I2C_CPU_PLL, 3, Some(CPLL_DIV_7_0)).is_some()
                && regi2c_transaction(I2C_CPU_PLL, 6, Some(CPLL_DCUR)).is_some();
            let mut done = false;
            let mut spins = 0u32;
            for i in 0..1_000_000u32 {
                spins = i;
                if read_reg(ANA_PLL_CTRL0) & CPU_PLL_CAL_END != 0 {
                    done = true;
                    break;
                }
                core::hint::spin_loop();
            }
            // IDF waits 10 us for the calibration result to settle.
            for _ in 0..400 {
                core::hint::spin_loop();
            }
            write_reg(ANA_PLL_CTRL0, read_reg(ANA_PLL_CTRL0) | CPU_PLL_CAL_STOP);
            let pll_ctrl = read_reg(ANA_PLL_CTRL0);
            let ref_read = regi2c_transaction(I2C_CPU_PLL, 2, None).unwrap_or(0xff);
            let div_read = regi2c_transaction(I2C_CPU_PLL, 3, None).unwrap_or(0xff);
            let dcur_read = regi2c_transaction(I2C_CPU_PLL, 6, None).unwrap_or(0xff);
            (
                wrote && done,
                pll_ctrl,
                u32::from(ref_read),
                u32::from(div_read),
                u32::from(dcur_read),
                ctrl,
                after_clear,
                spins,
            )
        });
    crate::uart::boot_trace(b"CPU clock: cpll ctrl/ref/div\r\n");
    trace_hex(b"CPU clock:  ", pll_ctrl, ref_read, div_read);
    trace_hex(b"CPU clock: dcur", dcur_read, 0, 0);
    trace_hex(b"CPU clock: cal", cal_before, cal_after, cal_spins);
    if !calibrated {
        crate::uart::boot_trace(b"CPU clock: CPLL calibration failed\r\n");
        return false;
    }

    crate::uart::boot_trace(b"CPU clock: switch to CPLL 400\r\n");
    // SAFETY: fence.i makes the boot-time RAM copy visible to instruction fetch;
    // switch_to_cpll_400 masks interrupts and runs entirely from SRAM.
    unsafe {
        core::arch::asm!("fence.i", options(nostack));
    }
    let ok = unsafe { switch_to_cpll_400() };
    crate::uart::boot_trace(b"CPU clock: CPLL selected\r\n");
    trace_hex(
        b"CPU clock: after",
        read_reg(HP_CLK_CTRL),
        read_reg(ROOT0),
        read_reg(ROOT1),
    );
    ok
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
