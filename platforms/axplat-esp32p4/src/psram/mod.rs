//! ESP32-P4 AP-Memory Hex PSRAM clock, timing calibration, and address mapping.
// Adapted from SlieNce810/tgoskits, commit 5dffefc4d046d1e50ee34415e1c5b9c8dde8efd1,
// drivers/soc/esp32p4/src/psram.rs (Apache-2.0), for the ROM-direct platform.
use core::{
    ptr::{NonNull, without_provenance_mut},
    sync::atomic::{Ordering, fence},
};

use ax_lazyinit::OnceLock;
use mmio_api::MmioRaw;

use crate::{cache, sync::with_irqs_masked};

mod regs;

struct Peripherals;

impl Peripherals {
    fn window(&self, base: usize, size: usize) -> MmioRaw {
        // SAFETY: The platform uses identity-mapped, live ESP32-P4 register
        // windows. Only the PSRAM initializer accesses these bus controls.
        unsafe {
            MmioRaw::new(
                base.into(),
                NonNull::new(without_provenance_mut(base)).expect("PSRAM registers are non-null"),
                size,
            )
        }
    }
}

static PSRAM: OnceLock<Result<PsramInfo, PsramError>> = OnceLock::new();

/// Initializes and reserves the external bank for the RAMFS data-page provider.
pub fn init_ramfs_psram() -> Result<PsramInfo, PsramError> {
    *PSRAM.call_once(|| with_irqs_masked(|| Peripherals.init_psram()))
}

// Start at the conservative operating point from the upstream driver.
const TIMING: PsramTimingParams = PsramTimingParams {
    mpll_mhz: 320,
    target_mhz: 80,
    rd_dummy_bits: 2 * (10 - 1),
    rd_reg_dummy_bits: 2 * (5 - 1),
    wr_dummy_bits: 2 * (5 - 1),
    rd_latency: 2,
    wr_latency: 2,
};

/// Frequency and dummy-cycle parameters for AP-Memory Hex PSRAM.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct PsramTimingParams {
    pub mpll_mhz: u32,
    pub target_mhz: u32,
    pub rd_dummy_bits: u32,
    pub rd_reg_dummy_bits: u32,
    pub wr_dummy_bits: u32,
    pub rd_latency: u8,
    pub wr_latency: u8,
}

impl PsramTimingParams {
    /// Returns the `SPIMEM2`/`SPIMEM3` bus clock divider for target speed.
    const fn bus_div(self) -> u32 {
        self.mpll_mhz / self.target_mhz
    }

    /// Returns the `SPIMEM2`/`SPIMEM3` bus clock divider for 20 MHz low-speed mode.
    const fn low_speed_div(self) -> u32 {
        self.mpll_mhz / 20
    }

    /// Encodes the analog MPLL divider register (`I2C_MPLL_DIV_REG_ADDR`, `ref_div = 1`).
    const fn mpll_div_reg(self) -> u8 {
        let ref_div = 1u8;
        let div = (self.mpll_mhz / 20 - 1) as u8;
        (div << 3) | ref_div
    }
}

/// Discovered PSRAM geometry and tuning metadata.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PsramInfo {
    /// Cached XIP base address (`0x4800_0000`).
    pub base: usize,
    /// Mapped physical capacity in bytes (16 MiB or 32 MiB on ESPP4-A).
    pub size_bytes: usize,
    /// Operating clock frequency in MHz.
    pub freq_mhz: u32,
    /// Decoded `MR1[4:0]` vendor identifier (`0x0D` for AP-Memory).
    pub vendor_id: u8,
    /// Selected DQS phase index (`0..=3`).
    pub dqs_phase: u8,
    /// Selected `(data_delayline, dqs_delayline)` pair (`0..=15`).
    pub delayline: (u8, u8),
}

/// Errors reported during ESP32-P4 PSRAM bring-up.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PsramError {
    /// This first port requires wafer revision v3.1 or newer.
    UnsupportedRevision,
    /// The analog I2C master did not become idle within the poll budget.
    AnalogBusTimeout,
    /// MPLL analog calibration did not complete within the bounded poll budget.
    MpllCalibrationTimeout,
    /// PSRAM probe write/read verification failed.
    NotDetected,
    /// `MR2.density` returned an unrecognized or zero capacity code.
    UnsupportedDensity(u8),
    /// The detected chip does not implement the supported AP-Memory protocol.
    UnsupportedVendor(u8),
    /// No usable DQS timing window was found or the tuned bus failed verification.
    TimingVerification,
    /// The CPU data-cache controller did not complete a PSRAM range operation.
    CacheTimeout,
    /// Reads through the mapped CPU window did not match the probe pattern.
    MappingVerification,
}

/// Decodes AP-Memory Hex PSRAM capacity in bytes from `MR2[2:0]`.
const fn decode_density_bytes(density_bits: u8) -> Option<usize> {
    match density_bits & 0x7 {
        0x1 => Some(4 * 1024 * 1024),
        0x3 => Some(8 * 1024 * 1024),
        0x5 => Some(16 * 1024 * 1024),
        0x7 => Some(32 * 1024 * 1024),
        0x6 => Some(64 * 1024 * 1024),
        _ => None,
    }
}

/// Encodes a 64 KiB PSRAM MMU table content entry mapping to physical page `phys_page`.
const fn encode_psram_mmu_entry(phys_page: u32) -> u32 {
    (phys_page & regs::PSRAM_MMU_PADDR_MASK) | regs::PSRAM_MMU_ACCESS_PSRAM | regs::PSRAM_MMU_VALID
}

/// Finds the longest consecutive run of `passes == required` in `results`.
/// Returns `(max_len, end_index)` matching ESP-IDF `s_find_max_consecutive_success_points`.
fn find_longest_pass_run(results: &[u32], required: u32) -> (usize, usize) {
    let mut best_len = 0usize;
    let mut best_end = 0usize;
    let mut cur_len = 0usize;

    for (idx, &count) in results.iter().enumerate() {
        if count == required {
            cur_len += 1;
        } else {
            if cur_len > best_len {
                best_len = cur_len;
                best_end = idx - 1;
            }
            cur_len = 0;
        }
    }
    if cur_len > best_len {
        best_len = cur_len;
        best_end = results.len() - 1;
    }
    (best_len, best_end)
}

const AP_HEX_SYNC_READ: u16 = 0x0000;
const AP_HEX_SYNC_WRITE: u16 = 0x8080;
const AP_HEX_REG_READ: u16 = 0x4040;
const AP_HEX_REG_WRITE: u16 = 0xC0C0;
const AP_HEX_REF_DATA: u32 = 0x5a6b_7c8d;

const MSPI_ID_3: i32 = 3;
const ESP_ROM_SPIFLASH_OPI_DTR_MODE: u32 = 7;
const PSRAM_CS_MASK: u8 = 1 << 1;

// Verified identical in both `esp32p4.rom.ld` and `esp32p4.rom.eco5.ld`.
const ROM_SPI_CMD_CONFIG_ADDR: usize = 0x4fc0_0108;
const ROM_SPI_CMD_START_ADDR: usize = 0x4fc0_010c;
const ROM_SPI_SET_OP_MODE_ADDR: usize = 0x4fc0_0110;

const I2C_MPLL_BLOCK: u8 = 0x63;
const I2C_MPLL_IR_CAL_RSTB_REG: u8 = 1;
const I2C_MPLL_DIV_REG: u8 = 2;
const I2C_MPLL_DHREF_REG: u8 = 3;

const TUNING_TEST_ADDR: u32 = 0x80;
const TUNING_TEST_WORDS: usize = 32;
const TUNING_TEST_BYTES: usize = TUNING_TEST_WORDS * 4;
const TUNING_DELAYLINE_ITERS: u32 = 32;

const TUNING_REF_WORDS: [u32; TUNING_TEST_WORDS] = [
    0x7f78_6655,
    0xa5ff_005a,
    0x3f3c_33aa,
    0xa5ff_5a00,
    0x1f1e_9955,
    0xa500_5aff,
    0x0f0f_ccaa,
    0xa55a_00ff,
    0x0787_6655,
    0xffa5_5a00,
    0x03c3_33aa,
    0xff00_a55a,
    0x01e1_9955,
    0xff00_5aa5,
    0x00f0_ccaa,
    0xff5a_00a5,
    0x8078_6655,
    0x00a5_ff5a,
    0xc03c_33aa,
    0x00a5_5aff,
    0xe01e_9355,
    0x00ff_5aa5,
    0xf00f_ccaa,
    0x005a_ffa5,
    0xf887_6655,
    0x5aa5_ff00,
    0xfcc3_33aa,
    0x5aff_a500,
    0xfee1_9955,
    0x5a00_a5ff,
    0x11f0_ccaa,
    0x5a00_ffa5,
];

const DELAYLINE_TABLE: [(u8, u8); 31] = [
    (0, 15),
    (0, 14),
    (0, 13),
    (0, 12),
    (0, 11),
    (0, 10),
    (0, 9),
    (0, 8),
    (0, 7),
    (0, 6),
    (0, 5),
    (0, 4),
    (0, 3),
    (0, 2),
    (0, 1),
    (0, 0),
    (1, 0),
    (2, 0),
    (3, 0),
    (4, 0),
    (5, 0),
    (6, 0),
    (7, 0),
    (8, 0),
    (9, 0),
    (10, 0),
    (11, 0),
    (12, 0),
    (13, 0),
    (14, 0),
    (15, 0),
];

#[repr(C)]
struct RomSpiCmd {
    cmd: u16,
    cmd_bit_len: u16,
    addr: *mut u32,
    addr_bit_len: u32,
    tx_data: *mut u32,
    tx_data_bit_len: u32,
    rx_data: *mut u32,
    rx_data_bit_len: u32,
    dummy_bit_len: u32,
}

impl Peripherals {
    /// Initializes ESP32-P4 AP-Memory Hex PSRAM, runs DQS timing tuning, and maps
    /// the entire detected capacity at `0x4800_0000` (and uncached `0x8800_0000`).
    ///
    /// Must be called once on HP Core 0 during early boot before Core 1 or the
    /// heap allocator accesses external RAM.
    fn init_psram(&self) -> Result<PsramInfo, PsramError> {
        // v3.0 requires additional AXI workarounds for MSPI-749/751. The ROM
        // launcher supports it for SRAM, but we cannot publish its PSRAM bank.
        let efuse = self.window(regs::EFUSE_BASE, regs::EFUSE_SIZE);
        let revision = efuse.read::<u32>(regs::EFUSE_RD_MAC_SYS_2_OFFSET);
        if !crate::supported_revision() || revision & regs::EFUSE_WAFER_VERSION_MINOR_MASK == 0 {
            return Err(PsramError::UnsupportedRevision);
        }
        let params = TIMING;

        self.enable_psram_ldo_vo2();
        self.enable_and_calibrate_mpll(params)?;
        self.enable_psram_mspi_clocks();
        self.configure_psram_pads(2);
        self.configure_psram_cs_and_dll(params.bus_div());

        self.program_psram_mode_regs(params);
        if !self.probe_psram_connected(params) {
            return Err(PsramError::NotDetected);
        }

        let (vendor_id, density_bits) = self.read_psram_id_and_density(params);
        if vendor_id != 0x0d {
            return Err(PsramError::UnsupportedVendor(vendor_id));
        }
        let size_bytes = decode_density_bytes(density_bits)
            .ok_or(PsramError::UnsupportedDensity(density_bits))?;

        self.configure_spimem2_xip(params);
        let (dqs_phase, delayline) = self.tune_psram_dqs(params)?;
        self.set_variable_dummy(true, true);

        if !self.probe_psram_connected(params) {
            return Err(PsramError::TimingVerification);
        }

        self.map_psram_mmu(size_bytes);
        fence(Ordering::SeqCst);
        verify_mapping(regs::PSRAM_CACHED_START, size_bytes)?;

        Ok(PsramInfo {
            base: regs::PSRAM_CACHED_START,
            size_bytes,
            freq_mhz: params.target_mhz,
            vendor_id,
            dqs_phase,
            delayline,
        })
    }

    /// Enables internal `LDO_VO2` at 1.8 V, which supplies both the in-package
    /// PSRAM and the MPLL analog domain on ESP32-P4.
    fn enable_psram_ldo_vo2(&self) {
        let efuse = self.window(regs::EFUSE_BASE, regs::EFUSE_SIZE);
        let cal_dref = (efuse.read::<u32>(regs::EFUSE_RD_MAC_SYS_2_OFFSET)
            >> regs::EFUSE_LDO_VO2_DREF_SHIFT)
            & regs::EFUSE_LDO_VO2_DREF_MASK;
        let cal_mul = (efuse.read::<u32>(regs::EFUSE_RD_MAC_SYS_3_OFFSET)
            >> regs::EFUSE_LDO_VO2_MUL_SHIFT)
            & regs::EFUSE_LDO_VO2_MUL_MASK;
        // Nominal 1.80 V fallback when factory eFuse calibration is unprogrammed:
        // Vref = 0.50 + 6 * 0.05 = 0.80 V; Vout = 0.80 * (1 + 0.25 * 5) = 1.80 V.
        let (dref, mul) = if cal_dref != 0 && cal_mul != 0 {
            (cal_dref, cal_mul)
        } else {
            (6u32, 5u32)
        };

        let pmu = self.window(regs::PMU_BASE, regs::PMU_SIZE);
        let mut ldo = pmu.read::<u32>(regs::PMU_EXT_LDO_VO2_OFFSET) & !regs::PMU_EXT_LDO_TIEH;
        pmu.write(regs::PMU_EXT_LDO_VO2_OFFSET, ldo);

        let mut ana = pmu.read::<u32>(regs::PMU_EXT_LDO_VO2_ANA_OFFSET)
            & !(regs::PMU_EXT_LDO_ANA_DREF_MASK | regs::PMU_EXT_LDO_ANA_MUL_MASK);
        ana |= (dref << regs::PMU_EXT_LDO_ANA_DREF_SHIFT)
            | (mul << regs::PMU_EXT_LDO_ANA_MUL_SHIFT)
            | regs::PMU_EXT_LDO_ANA_EN_VDET;
        pmu.write(regs::PMU_EXT_LDO_VO2_ANA_OFFSET, ana);

        ldo = (ldo & !regs::PMU_EXT_LDO_TIEH_SEL_MASK)
            | regs::PMU_EXT_LDO_FORCE_TIEH_SEL
            | regs::PMU_EXT_LDO_XPD;
        pmu.write(regs::PMU_EXT_LDO_VO2_OFFSET, ldo);

        // Allow the 1.8 V rail to settle before MPLL calibration and MSPI traffic.
        for _ in 0..40_000u32 {
            core::hint::spin_loop();
        }
    }

    fn enable_and_calibrate_mpll(&self, params: PsramTimingParams) -> Result<(), PsramError> {
        let pmu = self.window(regs::PMU_BASE, regs::PMU_SIZE);
        let rf_pwc = pmu.read::<u32>(regs::PMU_RF_PWC_OFFSET);
        pmu.write(regs::PMU_RF_PWC_OFFSET, rf_pwc | regs::PMU_MSPI_PHY_XPD);

        let lp_clkrst = self.window(regs::LP_CLKRST_BASE, regs::LP_CLKRST_SIZE);
        let hp_clk = lp_clkrst.read::<u32>(regs::LP_CLKRST_HP_CLK_CTRL_OFFSET);
        lp_clkrst.write(
            regs::LP_CLKRST_HP_CLK_CTRL_OFFSET,
            hp_clk | regs::LP_CLKRST_HP_MPLL_500M_CLK_EN,
        );

        let lpperi = self.window(regs::LPPERI_BASE, regs::LPPERI_SIZE);
        let prev_clk_en = lpperi.read::<u32>(regs::LPPERI_CLK_EN_OFFSET);
        lpperi.write(
            regs::LPPERI_CLK_EN_OFFSET,
            prev_clk_en | regs::LPPERI_CK_EN_LP_I2CMST,
        );

        let i2c = self.window(regs::I2C_ANA_MST_BASE, regs::I2C_ANA_MST_SIZE);
        let clk160m = i2c.read::<u32>(regs::I2C_ANA_MST_CLK160M_OFFSET);
        i2c.write(
            regs::I2C_ANA_MST_CLK160M_OFFSET,
            clk160m | regs::I2C_ANA_MST_CLK_SEL_160M,
        );

        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let ana_pll = clkrst.read::<u32>(regs::HP_SYS_CLKRST_ANA_PLL_CTRL0_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_ANA_PLL_CTRL0_OFFSET,
            ana_pll & !regs::HP_SYS_CLKRST_MSPI_CAL_STOP,
        );

        let calibrated = (|| {
            let dhref = self.regi2c_read_mpll(I2C_MPLL_DHREF_REG)?;
            self.regi2c_write_mpll(I2C_MPLL_DHREF_REG, dhref | (3 << 4))?;
            let rstb = self.regi2c_read_mpll(I2C_MPLL_IR_CAL_RSTB_REG)?;
            self.regi2c_write_mpll(I2C_MPLL_IR_CAL_RSTB_REG, rstb & 0xdf)?;
            self.regi2c_write_mpll(I2C_MPLL_IR_CAL_RSTB_REG, rstb | (1 << 5))?;
            self.regi2c_write_mpll(I2C_MPLL_DIV_REG, params.mpll_div_reg())?;
            for _ in 0..1_000_000 {
                if clkrst.read::<u32>(regs::HP_SYS_CLKRST_ANA_PLL_CTRL0_OFFSET)
                    & regs::HP_SYS_CLKRST_MSPI_CAL_END
                    != 0
                {
                    return Ok(());
                }
                core::hint::spin_loop();
            }
            Err(PsramError::MpllCalibrationTimeout)
        })();

        let ana_pll = clkrst.read::<u32>(regs::HP_SYS_CLKRST_ANA_PLL_CTRL0_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_ANA_PLL_CTRL0_OFFSET,
            ana_pll | regs::HP_SYS_CLKRST_MSPI_CAL_STOP,
        );
        lpperi.write(regs::LPPERI_CLK_EN_OFFSET, prev_clk_en);

        calibrated
    }

    fn regi2c_select_mpll(&self) {
        let i2c = self.window(regs::I2C_ANA_MST_BASE, regs::I2C_ANA_MST_SIZE);
        let conf2 =
            i2c.read::<u32>(regs::I2C_ANA_MST_ANA_CONF2_OFFSET) & !regs::I2C_ANA_MST_ANA_CONF_MASK;
        i2c.write(
            regs::I2C_ANA_MST_ANA_CONF2_OFFSET,
            conf2 | regs::I2C_ANA_MST_MSPI_XTAL_SEL,
        );
        let conf1 =
            i2c.read::<u32>(regs::I2C_ANA_MST_ANA_CONF1_OFFSET) & !regs::I2C_ANA_MST_ANA_CONF_MASK;
        i2c.write(regs::I2C_ANA_MST_ANA_CONF1_OFFSET, conf1);
    }

    fn regi2c_read_mpll(&self, reg_addr: u8) -> Result<u8, PsramError> {
        self.regi2c_select_mpll();
        let i2c = self.window(regs::I2C_ANA_MST_BASE, regs::I2C_ANA_MST_SIZE);
        Self::wait_for_analog_bus(&i2c)?;
        let cmd = u32::from(I2C_MPLL_BLOCK) | (u32::from(reg_addr) << regs::I2C_ANA_MST_ADDR_SHIFT);
        i2c.write(regs::I2C_ANA_MST_I2C0_CTRL_OFFSET, cmd);
        Self::wait_for_analog_bus(&i2c)?;
        Ok(
            ((i2c.read::<u32>(regs::I2C_ANA_MST_I2C0_CTRL_OFFSET) >> regs::I2C_ANA_MST_DATA_SHIFT)
                & 0xff) as u8,
        )
    }

    fn regi2c_write_mpll(&self, reg_addr: u8, data: u8) -> Result<(), PsramError> {
        self.regi2c_select_mpll();
        let i2c = self.window(regs::I2C_ANA_MST_BASE, regs::I2C_ANA_MST_SIZE);
        Self::wait_for_analog_bus(&i2c)?;
        let cmd = u32::from(I2C_MPLL_BLOCK)
            | (u32::from(reg_addr) << regs::I2C_ANA_MST_ADDR_SHIFT)
            | regs::I2C_ANA_MST_WR_CNTL
            | (u32::from(data) << regs::I2C_ANA_MST_DATA_SHIFT);
        i2c.write(regs::I2C_ANA_MST_I2C0_CTRL_OFFSET, cmd);
        Self::wait_for_analog_bus(&i2c)
    }

    fn wait_for_analog_bus(i2c: &MmioRaw) -> Result<(), PsramError> {
        for _ in 0..1_000_000 {
            if i2c.read::<u32>(regs::I2C_ANA_MST_I2C0_CTRL_OFFSET) & regs::I2C_ANA_MST_BUSY == 0 {
                return Ok(());
            }
            core::hint::spin_loop();
        }
        Err(PsramError::AnalogBusTimeout)
    }

    fn enable_psram_mspi_clocks(&self) {
        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);

        let soc0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET,
            soc0 | regs::HP_SYS_CLKRST_PSRAM_SYS_CLK_EN,
        );

        let peri00 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET,
            peri00 | regs::HP_SYS_CLKRST_PSRAM_PLL_CLK_EN,
        );

        self.reset_psram_mspi();

        // Select MPLL (1), enable PSRAM core clock, and set core divider to 1 (`0`).
        let peri00 = (clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET)
            & !(regs::HP_SYS_CLKRST_PSRAM_CLK_SRC_SEL_MASK
                | regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_DIV_NUM_MASK))
            | (1u32 << regs::HP_SYS_CLKRST_PSRAM_CLK_SRC_SEL_SHIFT)
            | regs::HP_SYS_CLKRST_PSRAM_PLL_CLK_EN
            | regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_EN;
        clkrst.write(regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET, peri00);
    }

    fn reset_psram_mspi(&self) {
        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let rst = clkrst.read::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst | regs::HP_SYS_CLKRST_RST_EN_DUAL_MSPI_AXI,
        );
        clkrst.write(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst | regs::HP_SYS_CLKRST_RST_EN_DUAL_MSPI_AXI
                | regs::HP_SYS_CLKRST_RST_EN_DUAL_MSPI_APB,
        );
        clkrst.write(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst | regs::HP_SYS_CLKRST_RST_EN_DUAL_MSPI_AXI,
        );
        clkrst.write(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst & !(regs::HP_SYS_CLKRST_RST_EN_DUAL_MSPI_AXI
                | regs::HP_SYS_CLKRST_RST_EN_DUAL_MSPI_APB),
        );
    }

    fn configure_psram_pads(&self, drv: u32) {
        let iomux = self.window(regs::IOMUX_MSPI_PIN_BASE, regs::IOMUX_MSPI_PIN_SIZE);
        let drv_bits = (drv & 0x3) << regs::IOMUX_MSPI_PIN_DRV_SHIFT;
        let dqs_drv_bits = (drv & 0x3) << regs::IOMUX_MSPI_DQS_DRV_SHIFT;

        for i in 0..regs::IOMUX_MSPI_PSRAM_GROUP0_COUNT {
            let off = regs::IOMUX_MSPI_PSRAM_GROUP0_OFFSET + i * 4;
            let val = (iomux.read::<u32>(off) & !regs::IOMUX_MSPI_PIN_DRV_MASK) | drv_bits;
            iomux.write(off, val);
        }
        for i in 0..regs::IOMUX_MSPI_PSRAM_GROUP1_COUNT {
            let off = regs::IOMUX_MSPI_PSRAM_GROUP1_OFFSET + i * 4;
            let val = (iomux.read::<u32>(off) & !regs::IOMUX_MSPI_PIN_DRV_MASK) | drv_bits;
            iomux.write(off, val);
        }
        for off in [
            regs::IOMUX_MSPI_PSRAM_DQS0_OFFSET,
            regs::IOMUX_MSPI_PSRAM_DQS1_OFFSET,
        ] {
            let val = (iomux.read::<u32>(off) & !regs::IOMUX_MSPI_DQS_DRV_MASK)
                | dqs_drv_bits
                | regs::IOMUX_MSPI_DQS_XPD;
            iomux.write(off, val);
        }
    }

    fn set_dqs_phase(&self, phase: u8) {
        let iomux = self.window(regs::IOMUX_MSPI_PIN_BASE, regs::IOMUX_MSPI_PIN_SIZE);
        let bits = (u32::from(phase) & 0x3) << regs::IOMUX_MSPI_DQS_PHASE_SHIFT;
        for off in [
            regs::IOMUX_MSPI_PSRAM_DQS0_OFFSET,
            regs::IOMUX_MSPI_PSRAM_DQS1_OFFSET,
        ] {
            let val = (iomux.read::<u32>(off) & !regs::IOMUX_MSPI_DQS_PHASE_MASK) | bits;
            iomux.write(off, val);
        }
    }

    fn set_delaylines(&self, data_dl: u8, dqs_dl: u8) {
        let iomux = self.window(regs::IOMUX_MSPI_PIN_BASE, regs::IOMUX_MSPI_PIN_SIZE);
        let pin_bits = (u32::from(data_dl) & 0xf) << regs::IOMUX_MSPI_PIN_DLC_SHIFT;
        for i in 0..regs::IOMUX_MSPI_PSRAM_GROUP0_COUNT {
            let off = regs::IOMUX_MSPI_PSRAM_GROUP0_OFFSET + i * 4;
            let val = (iomux.read::<u32>(off) & !regs::IOMUX_MSPI_PIN_DLC_MASK) | pin_bits;
            iomux.write(off, val);
        }
        for i in 0..regs::IOMUX_MSPI_PSRAM_GROUP1_COUNT {
            let off = regs::IOMUX_MSPI_PSRAM_GROUP1_OFFSET + i * 4;
            let val = (iomux.read::<u32>(off) & !regs::IOMUX_MSPI_PIN_DLC_MASK) | pin_bits;
            iomux.write(off, val);
        }

        let dqs_bits = ((u32::from(dqs_dl) & 0xf) << regs::IOMUX_MSPI_DQS_DELAY_90_SHIFT)
            | ((u32::from(dqs_dl) & 0xf) << regs::IOMUX_MSPI_DQS_DELAY_270_SHIFT);
        let dqs_mask = regs::IOMUX_MSPI_DQS_DELAY_90_MASK | regs::IOMUX_MSPI_DQS_DELAY_270_MASK;
        for off in [
            regs::IOMUX_MSPI_PSRAM_DQS0_OFFSET,
            regs::IOMUX_MSPI_PSRAM_DQS1_OFFSET,
        ] {
            let val = (iomux.read::<u32>(off) & !dqs_mask) | dqs_bits;
            iomux.write(off, val);
        }
    }

    fn set_bus_clock_div(&self, freqdiv: u32) {
        let mspi0 = self.window(regs::PSRAM_MSPI0_BASE, regs::PSRAM_MSPI0_SIZE);
        let mspi1 = self.window(regs::PSRAM_MSPI1_BASE, regs::PSRAM_MSPI1_SIZE);
        if freqdiv <= 1 {
            mspi0.write(regs::SPIMEM2_SRAM_CLK_OFFSET, regs::SPIMEM2_SCLK_EQU_SYSCLK);
            mspi1.write(regs::SPIMEM3_CLOCK_OFFSET, regs::SPIMEM3_CLK_EQU_SYSCLK);
        } else {
            let s2_bits = ((freqdiv - 1) << regs::SPIMEM2_SCLKCNT_N_SHIFT)
                | ((freqdiv / 2 - 1) << regs::SPIMEM2_SCLKCNT_H_SHIFT)
                | ((freqdiv - 1) << regs::SPIMEM2_SCLKCNT_L_SHIFT);
            let s3_bits = ((freqdiv - 1) << regs::SPIMEM3_CLKCNT_N_SHIFT)
                | ((freqdiv / 2 - 1) << regs::SPIMEM3_CLKCNT_H_SHIFT)
                | ((freqdiv - 1) << regs::SPIMEM3_CLKCNT_L_SHIFT);
            mspi0.write(regs::SPIMEM2_SRAM_CLK_OFFSET, s2_bits);
            mspi1.write(regs::SPIMEM3_CLOCK_OFFSET, s3_bits);
        }
    }

    fn set_variable_dummy(&self, mspi2_en: bool, mspi3_en: bool) {
        let mspi0 = self.window(regs::PSRAM_MSPI0_BASE, regs::PSRAM_MSPI0_SIZE);
        let ddr2 = mspi0.read::<u32>(regs::SPIMEM2_SMEM_DDR_OFFSET);
        mspi0.write(
            regs::SPIMEM2_SMEM_DDR_OFFSET,
            if mspi2_en {
                ddr2 | regs::SPIMEM2_SMEM_VAR_DUMMY
            } else {
                ddr2 & !regs::SPIMEM2_SMEM_VAR_DUMMY
            },
        );

        let mspi1 = self.window(regs::PSRAM_MSPI1_BASE, regs::PSRAM_MSPI1_SIZE);
        let ddr3 = mspi1.read::<u32>(regs::SPIMEM3_DDR_OFFSET);
        mspi1.write(
            regs::SPIMEM3_DDR_OFFSET,
            if mspi3_en {
                ddr3 | regs::SPIMEM3_FMEM_VAR_DUMMY
            } else {
                ddr3 & !regs::SPIMEM3_FMEM_VAR_DUMMY
            },
        );
    }

    fn configure_psram_cs_and_dll(&self, bus_div: u32) {
        let mspi0 = self.window(regs::PSRAM_MSPI0_BASE, regs::PSRAM_MSPI0_SIZE);

        // CS setup=4, hold=4, hold_delay=3, split_trans=1.
        let ac = (mspi0.read::<u32>(regs::SPIMEM2_SMEM_AC_OFFSET)
            & !(regs::SPIMEM2_SMEM_CS_SETUP_TIME_MASK
                | regs::SPIMEM2_SMEM_CS_HOLD_TIME_MASK
                | regs::SPIMEM2_SMEM_CS_HOLD_DELAY_MASK))
            | regs::SPIMEM2_SMEM_CS_SETUP
            | regs::SPIMEM2_SMEM_CS_HOLD
            | (3u32 << regs::SPIMEM2_SMEM_CS_SETUP_TIME_SHIFT)
            | (3u32 << regs::SPIMEM2_SMEM_CS_HOLD_TIME_SHIFT)
            | (2u32 << regs::SPIMEM2_SMEM_CS_HOLD_DELAY_SHIFT)
            | regs::SPIMEM2_SMEM_SPLIT_TRANS_EN;
        mspi0.write(regs::SPIMEM2_SMEM_AC_OFFSET, ac);

        // 2048-byte PSRAM page size (`3`).
        let ecc = (mspi0.read::<u32>(regs::SPIMEM2_SMEM_ECC_CTRL_OFFSET)
            & !regs::SPIMEM2_SMEM_PAGE_SIZE_MASK)
            | (3u32 << regs::SPIMEM2_SMEM_PAGE_SIZE_SHIFT);
        mspi0.write(regs::SPIMEM2_SMEM_ECC_CTRL_OFFSET, ecc);

        self.set_bus_clock_div(bus_div);

        let cali_s = mspi0.read::<u32>(regs::SPIMEM2_SMEM_TIMING_CALI_OFFSET);
        mspi0.write(
            regs::SPIMEM2_SMEM_TIMING_CALI_OFFSET,
            cali_s | regs::SPIMEM2_SMEM_DLL_TIMING_CALI,
        );
        let cali_m = mspi0.read::<u32>(regs::SPIMEM2_TIMING_CALI_OFFSET);
        mspi0.write(
            regs::SPIMEM2_TIMING_CALI_OFFSET,
            cali_m | regs::SPIMEM2_DLL_TIMING_CALI,
        );
    }

    fn spimem3_cmd(
        &self,
        cmd: u16,
        addr: u32,
        dummy_bits: u32,
        tx: Option<&[u8]>,
        rx: Option<&mut [u8]>,
    ) {
        type SetOpMode = unsafe extern "C" fn(i32, u32);
        type CmdConfig = unsafe extern "C" fn(i32, *const RomSpiCmd);
        type CmdStart = unsafe extern "C" fn(i32, *mut u8, u16, u8, bool);

        let mut addr_val = addr;
        let mut tx_words = [0u32; 16];
        let mut rx_words = [0u32; 16];

        let (tx_ptr, tx_bits) = if let Some(bytes) = tx {
            assert!(bytes.len() <= 64);
            for (i, chunk) in bytes.chunks(4).enumerate() {
                let mut tmp = [0u8; 4];
                tmp[..chunk.len()].copy_from_slice(chunk);
                tx_words[i] = u32::from_le_bytes(tmp);
            }
            (tx_words.as_mut_ptr(), (bytes.len() * 8) as u32)
        } else {
            (core::ptr::null_mut(), 0)
        };

        let rx_bytes_len = rx.as_ref().map_or(0, |b| b.len());
        assert!(rx_bytes_len <= 64);
        let (rx_ptr, rx_bits) = if rx_bytes_len > 0 {
            (rx_words.as_mut_ptr(), (rx_bytes_len * 8) as u32)
        } else {
            (core::ptr::null_mut(), 0)
        };

        let conf = RomSpiCmd {
            cmd,
            cmd_bit_len: 16,
            addr: &raw mut addr_val,
            addr_bit_len: 32,
            tx_data: tx_ptr,
            tx_data_bit_len: tx_bits,
            rx_data: rx_ptr,
            rx_data_bit_len: rx_bits,
            dummy_bit_len: dummy_bits,
        };

        // SAFETY: ROM SPI command entry points at `0x4fc0_0108..0x4fc0_0110` are
        // fixed across ESP32-P4 ROM revisions and operate on SPIMEM3 (`MSPI_ID_3`).
        unsafe {
            let set_op_mode: SetOpMode = core::mem::transmute(ROM_SPI_SET_OP_MODE_ADDR);
            let cmd_config: CmdConfig = core::mem::transmute(ROM_SPI_CMD_CONFIG_ADDR);
            let cmd_start: CmdStart = core::mem::transmute(ROM_SPI_CMD_START_ADDR);

            set_op_mode(MSPI_ID_3, ESP_ROM_SPIFLASH_OPI_DTR_MODE);
            cmd_config(MSPI_ID_3, &raw const conf);
            cmd_start(
                MSPI_ID_3,
                if rx_bytes_len > 0 {
                    rx_words.as_mut_ptr().cast::<u8>()
                } else {
                    core::ptr::null_mut()
                },
                rx_bytes_len as u16,
                PSRAM_CS_MASK,
                false,
            );
        }

        if let Some(dst) = rx {
            for (i, chunk) in dst.chunks_mut(4).enumerate() {
                let bytes = rx_words[i].to_le_bytes();
                chunk.copy_from_slice(&bytes[..chunk.len()]);
            }
        }
    }

    fn program_psram_mode_regs(&self, params: PsramTimingParams) {
        let mut mr01 = [0u8; 2];
        self.spimem3_cmd(
            AP_HEX_REG_READ,
            0x0,
            params.rd_reg_dummy_bits,
            None,
            Some(&mut mr01),
        );

        let mut mr48 = [0u8; 2];
        self.spimem3_cmd(
            AP_HEX_REG_READ,
            0x4,
            params.rd_reg_dummy_bits,
            None,
            Some(&mut mr48),
        );

        // MR0: drive_str[1:0]=0, read_latency[4:2], lt[5]=1 (Fixed).
        mr01[0] = (mr01[0] & !0x3f) | (1 << 5) | ((params.rd_latency & 0x7) << 2);
        // MR4: wr_latency[7:5].
        mr48[0] = (mr48[0] & !0xe0) | ((params.wr_latency & 0x7) << 5);

        self.spimem3_cmd(AP_HEX_REG_WRITE, 0x0, 0, Some(&mr01), None);
        self.spimem3_cmd(AP_HEX_REG_WRITE, 0x4, 0, Some(&mr48), None);

        let mut mr8 = [0u8; 2];
        self.spimem3_cmd(
            AP_HEX_REG_READ,
            0x8,
            params.rd_reg_dummy_bits,
            None,
            Some(&mut mr8[..1]),
        );
        // MR8: bl[1:0]=3 (2048B), bt[2]=0, rbx[3]=1, x16[6]=1 (Hex mode).
        mr8[0] = (mr8[0] & !0x4f) | 0x03 | (1 << 3) | (1 << 6);
        self.spimem3_cmd(AP_HEX_REG_WRITE, 0x8, 0, Some(&mr8), None);
    }

    fn probe_psram_connected(&self, params: PsramTimingParams) -> bool {
        let tx = AP_HEX_REF_DATA.to_le_bytes();
        let mut rx = [0u8; 4];
        self.spimem3_cmd(
            AP_HEX_SYNC_WRITE,
            0x0,
            params.wr_dummy_bits,
            Some(&tx),
            None,
        );
        self.spimem3_cmd(
            AP_HEX_SYNC_READ,
            0x0,
            params.rd_dummy_bits,
            None,
            Some(&mut rx),
        );
        u32::from_le_bytes(rx) == AP_HEX_REF_DATA
    }

    fn read_psram_id_and_density(&self, params: PsramTimingParams) -> (u8, u8) {
        let mut mr01 = [0u8; 2];
        let mut mr23 = [0u8; 2];
        self.spimem3_cmd(
            AP_HEX_REG_READ,
            0x0,
            params.rd_reg_dummy_bits,
            None,
            Some(&mut mr01),
        );
        self.spimem3_cmd(
            AP_HEX_REG_READ,
            0x2,
            params.rd_reg_dummy_bits,
            None,
            Some(&mut mr23),
        );
        let vendor_id = mr01[1] & 0x1f;
        let density_bits = mr23[0] & 0x07;
        (vendor_id, density_bits)
    }

    fn configure_spimem2_xip(&self, params: PsramTimingParams) {
        let mspi0 = self.window(regs::PSRAM_MSPI0_BASE, regs::PSRAM_MSPI0_SIZE);

        // Write & Read 16-bit commands (`0x8080`, `0x0000`).
        let dwr = (15u32 << regs::SPIMEM2_SRAM_CMD_BITLEN_SHIFT) | u32::from(AP_HEX_SYNC_WRITE);
        mspi0.write(regs::SPIMEM2_SRAM_DWR_CMD_OFFSET, dwr);
        let drd = (15u32 << regs::SPIMEM2_SRAM_CMD_BITLEN_SHIFT) | u32::from(AP_HEX_SYNC_READ);
        mspi0.write(regs::SPIMEM2_SRAM_DRD_CMD_OFFSET, drd);

        // 32-bit address, 4-byte mode, RD/WR commands & dummy lengths, octal base mode.
        let sctrl = (mspi0.read::<u32>(regs::SPIMEM2_CACHE_SCTRL_OFFSET)
            & !(regs::SPIMEM2_SRAM_ADDR_BITLEN_MASK
                | regs::SPIMEM2_SRAM_RDUMMY_MASK
                | regs::SPIMEM2_SRAM_WDUMMY_MASK))
            | regs::SPIMEM2_USR_SADDR_4BYTE
            | regs::SPIMEM2_USR_WR_SRAM_DUMMY
            | regs::SPIMEM2_USR_RD_SRAM_DUMMY
            | regs::SPIMEM2_USR_RCMD
            | regs::SPIMEM2_USR_WCMD
            | regs::SPIMEM2_SRAM_OCT
            | (31u32 << regs::SPIMEM2_SRAM_ADDR_BITLEN_SHIFT)
            | ((params.rd_dummy_bits - 1) << regs::SPIMEM2_SRAM_RDUMMY_SHIFT)
            | ((params.wr_dummy_bits - 1) << regs::SPIMEM2_SRAM_WDUMMY_SHIFT);
        mspi0.write(regs::SPIMEM2_CACHE_SCTRL_OFFSET, sctrl);

        // Octal command/addr/data + Hex 16-line data + write dummy level control.
        let scmd = mspi0.read::<u32>(regs::SPIMEM2_SRAM_CMD_OFFSET)
            | regs::SPIMEM2_SCMD_OCT
            | regs::SPIMEM2_SADDR_OCT
            | regs::SPIMEM2_SDOUT_OCT
            | regs::SPIMEM2_SDIN_OCT
            | regs::SPIMEM2_SDIN_HEX
            | regs::SPIMEM2_SDOUT_HEX
            | regs::SPIMEM2_SDUMMY_WOUT;
        mspi0.write(regs::SPIMEM2_SRAM_CMD_OFFSET, scmd);

        // DDR enabled, variable dummy enabled, no byte swap.
        let ddr = (mspi0.read::<u32>(regs::SPIMEM2_SMEM_DDR_OFFSET)
            & !(regs::SPIMEM2_SMEM_DDR_RDAT_SWP | regs::SPIMEM2_SMEM_DDR_WDAT_SWP))
            | regs::SPIMEM2_SMEM_DDR_EN
            | regs::SPIMEM2_SMEM_VAR_DUMMY;
        mspi0.write(regs::SPIMEM2_SMEM_DDR_OFFSET, ddr);

        // Enable AXI master access and read/write splice transfers.
        let fctrl = (mspi0.read::<u32>(regs::SPIMEM2_CACHE_FCTRL_OFFSET)
            & !regs::SPIMEM2_CLOSE_AXI_INF_EN)
            | regs::SPIMEM2_AXI_REQ_EN;
        mspi0.write(regs::SPIMEM2_CACHE_FCTRL_OFFSET, fctrl);

        let ctrl1 = mspi0.read::<u32>(regs::SPIMEM2_CTRL1_OFFSET)
            | regs::SPIMEM2_AR_SPLICE_EN
            | regs::SPIMEM2_AW_SPLICE_EN;
        mspi0.write(regs::SPIMEM2_CTRL1_OFFSET, ctrl1);
    }

    fn tune_psram_dqs(&self, params: PsramTimingParams) -> Result<(u8, (u8, u8)), PsramError> {
        // Prepare 128-byte reference pattern at 20 MHz with cleared tuning regs.
        self.set_bus_clock_div(params.low_speed_div());
        self.set_dqs_phase(0);
        self.set_delaylines(0, 0);

        let mut ref_bytes = [0u8; TUNING_TEST_BYTES];
        for (i, &w) in TUNING_REF_WORDS.iter().enumerate() {
            ref_bytes[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        self.psram_write_chunked(TUNING_TEST_ADDR, &ref_bytes, params.wr_dummy_bits);

        // Switch to target speed and disable SPIMEM3 variable dummy during sweep.
        self.set_variable_dummy(true, false);
        self.set_bus_clock_div(params.bus_div());

        // 1. DQS phase sweep (0..4).
        let mut phase_pass = [0u32; 4];
        let mut read_buf = [0u8; TUNING_TEST_BYTES];
        for (phase, slot) in phase_pass.iter_mut().enumerate() {
            self.set_dqs_phase(phase as u8);
            read_buf.fill(0);
            self.psram_read_chunked(TUNING_TEST_ADDR, &mut read_buf, params.rd_dummy_bits);
            if read_buf == ref_bytes {
                *slot = 1;
            }
        }
        let (phase_len, phase_end) = find_longest_pass_run(&phase_pass, 1);
        if phase_len == 0 {
            return Err(PsramError::TimingVerification);
        }
        let best_phase = (phase_end + 1 - phase_len) as u8;

        // 2. Delayline sweep (31 pairs).
        self.set_dqs_phase(best_phase);
        let mut dl_pass = [0u32; 31];
        for (idx, &(data_dl, dqs_dl)) in DELAYLINE_TABLE.iter().enumerate() {
            self.set_delaylines(data_dl, dqs_dl);
            let mut ok_count = 0u32;
            for _ in 0..TUNING_DELAYLINE_ITERS {
                read_buf.fill(0);
                self.psram_read_chunked(TUNING_TEST_ADDR, &mut read_buf, params.rd_dummy_bits);
                if read_buf == ref_bytes {
                    ok_count += 1;
                } else {
                    break;
                }
            }
            dl_pass[idx] = ok_count;
        }
        let (dl_len, dl_end) = find_longest_pass_run(&dl_pass, TUNING_DELAYLINE_ITERS);
        let best_dl_idx = if dl_len <= 1 {
            15 // (0, 0) neutral fallback
        } else {
            dl_end - dl_len / 2
        };
        let best_dl = DELAYLINE_TABLE[best_dl_idx];

        // Apply best phase + delaylines.
        self.set_dqs_phase(best_phase);
        self.set_delaylines(best_dl.0, best_dl.1);
        Ok((best_phase, best_dl))
    }

    fn psram_write_chunked(&self, mut addr: u32, mut data: &[u8], wr_dummy_bits: u32) {
        while !data.is_empty() {
            let chunk_len = data.len().min(64);
            self.spimem3_cmd(
                AP_HEX_SYNC_WRITE,
                addr,
                wr_dummy_bits,
                Some(&data[..chunk_len]),
                None,
            );
            addr += chunk_len as u32;
            data = &data[chunk_len..];
        }
    }

    fn psram_read_chunked(&self, mut addr: u32, mut data: &mut [u8], rd_dummy_bits: u32) {
        while !data.is_empty() {
            let chunk_len = data.len().min(64);
            self.spimem3_cmd(
                AP_HEX_SYNC_READ,
                addr,
                rd_dummy_bits,
                None,
                Some(&mut data[..chunk_len]),
            );
            addr += chunk_len as u32;
            data = &mut data[chunk_len..];
        }
    }

    fn map_psram_mmu(&self, size_bytes: usize) {
        let mspi0 = self.window(regs::PSRAM_MSPI0_BASE, regs::PSRAM_MSPI0_SIZE);
        let page_count = (size_bytes / regs::PSRAM_MMU_PAGE_SIZE) as u32;
        for page in 0..page_count {
            mspi0.write(regs::SPIMEM2_MMU_ITEM_INDEX_OFFSET, page);
            mspi0.write(
                regs::SPIMEM2_MMU_ITEM_CONTENT_OFFSET,
                encode_psram_mmu_entry(page),
            );
        }
    }
}

fn verify_mapping(base: usize, size: usize) -> Result<(), PsramError> {
    // No PSRAM client exists yet. Use distinct words in the first and last
    // MMU pages to detect a missing or aliased portion of the mapping.
    let first = without_provenance_mut::<u32>(base);
    let last = without_provenance_mut::<u32>(base + size - cache::CACHE_LINE_SIZE);
    const FIRST: u32 = 0x1357_a5a5;
    const LAST: u32 = 0x2468_5a5a;
    if !cache::sync_psram(base, size, false) {
        return Err(PsramError::CacheTimeout);
    }
    // SAFETY: The controller mapped the entire detected bank, including both
    // aligned and exclusively owned probe locations.
    unsafe {
        first.write_volatile(FIRST);
        last.write_volatile(LAST);
    }
    // Force the read to reach PSRAM instead of reading our own cache lines.
    if !cache::sync_psram(first.addr(), cache::CACHE_LINE_SIZE, true)
        || !cache::sync_psram(last.addr(), cache::CACHE_LINE_SIZE, true)
    {
        return Err(PsramError::CacheTimeout);
    }
    // SAFETY: Both locations remain mapped and inaccessible to other owners.
    if unsafe { first.read_volatile() != FIRST || last.read_volatile() != LAST } {
        return Err(PsramError::MappingVerification);
    }
    Ok(())
}
