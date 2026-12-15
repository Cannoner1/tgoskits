//! ESP32-P4 AP-Memory Hex PSRAM clock, timing calibration, and address mapping.
// Adapted from SlieNce810/tgoskits, commit 5dffefc4d046d1e50ee34415e1c5b9c8dde8efd1,
// drivers/soc/esp32p4/src/psram.rs (Apache-2.0), for the ROM-direct platform.
use core::ptr::{NonNull, without_provenance_mut};

use ax_lazyinit::OnceLock;
use mmio_api::MmioRaw;

use crate::{cache, sync::with_irqs_masked, uart::boot_trace};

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

fn bank() -> Result<PsramInfo, PsramError> {
    *PSRAM.call_once(|| with_irqs_masked(|| Peripherals.init_psram(FAST)))
}

// Small banks remain fully available to RAMFS and cannot start a preview.
fn ramfs_size(bytes: usize) -> usize {
    if bytes > crate::camera::RESERVED {
        bytes - crate::camera::RESERVED
    } else {
        bytes
    }
}

#[cfg(test)]
#[test]
fn camera_partition_never_overlaps_ramfs() {
    const MIB: usize = 1024 * 1024;
    for (capacity, fs) in [(4, 4), (8, 8), (16, 7), (32, 23), (64, 55)] {
        assert_eq!(ramfs_size(capacity * MIB), fs * MIB);
    }
}

/// Return only the page-aligned portion assigned to the RAMFS provider.
pub fn init_ramfs_psram() -> Result<PsramInfo, PsramError> {
    let mut info = bank()?;
    info.size_bytes = ramfs_size(info.size_bytes);
    Ok(info)
}

pub(super) fn camera_base() -> Result<Option<usize>, PsramError> {
    let info = bank()?;
    let offset = ramfs_size(info.size_bytes);
    Ok((offset < info.size_bytes).then_some(info.base + offset))
}

// SlieNce810/tgoskits 5574bb2ff and the ESP-IDF AP-Memory 200 MHz profile.
// ESP-IDF SPIRAM_USE_8LINE_MODE, for a separate diagnostic image only.
const X8: bool = option_env!("P4_PSRAM_X8").is_some();

const FAST: PsramTimingParams = PsramTimingParams {
    mpll_mhz: 400,
    target_mhz: 200,
    core_div: 1,
    rd_dummy_bits: 2 * (14 - 1),
    rd_reg_dummy_bits: 2 * (7 - 1),
    wr_dummy_bits: 2 * (7 - 1),
    rd_latency: 4,
    wr_latency: 1,
};

/// Frequency and dummy-cycle parameters for AP-Memory Hex PSRAM.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct PsramTimingParams {
    pub mpll_mhz: u32,
    pub target_mhz: u32,
    pub core_div: u32,
    pub rd_dummy_bits: u32,
    pub rd_reg_dummy_bits: u32,
    pub wr_dummy_bits: u32,
    pub rd_latency: u8,
    pub wr_latency: u8,
}

impl PsramTimingParams {
    /// Returns the `SPIMEM2`/`SPIMEM3` bus clock divider for target speed.
    const fn bus_div(self) -> u32 {
        self.mpll_mhz / self.core_div / self.target_mhz
    }

    /// Returns the `SPIMEM2`/`SPIMEM3` bus clock divider for 20 MHz low-speed mode.
    const fn low_speed_div(self) -> u32 {
        self.mpll_mhz / self.core_div / 20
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
    /// Size of the returned region in bytes, excluding any reserved preview area.
    pub size_bytes: usize,
    /// Operating clock frequency in MHz.
    pub freq_mhz: u32,
    /// Divider from the MPLL to the PSRAM controller core.
    pub core_divider: u32,
    /// Decoded `MR1[4:0]` vendor identifier (`0x0D` for AP-Memory).
    pub vendor_id: u8,
    /// Selected DQS phase index (`0..=3`).
    pub dqs_phase: u8,
    /// Selected `(data_delayline, dqs_delayline)` pair (`0..=15`).
    pub delayline: (u8, u8),
    /// Mapped MSPI2 read dummy mode selected by the 200 MHz probe.
    pub variable_dummy: bool,
    /// Whether the mapped AXI write-splice mode passed verification.
    pub write_splice: bool,
}

/// Errors reported during ESP32-P4 PSRAM bring-up.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PsramError {
    /// This first port requires wafer revision v3.1 or newer.
    UnsupportedRevision,
    /// Updating the ROM's slow XTAL bus dividers failed.
    BusClockUpdate,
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
    /// The 20 MHz training pattern could not be read back.
    TrainingReference,
    /// No DQS phase and delay pair passed the 200 MHz read test.
    DqsNoPassingWindow,
    /// A trained phase passed reads but failed the 200 MHz write/read test.
    HighSpeedWriteRead { phase: u8, delayline: (u8, u8) },
    /// The CPU data-cache controller did not complete a PSRAM range operation.
    CacheTimeout,
    /// The mapped MSPI2 read disagreed with the MSPI3 training data or a
    /// cache writeback probe. Report the first mismatch without retuning a live bus.
    MappingVerification {
        /// Cached PSRAM address of the mismatching word.
        addr: usize,
        /// Expected probe pattern.
        expected: u32,
        /// Value reloaded after cache invalidation.
        actual: u32,
        /// MSPI2 raw transfer error bits (bit 27 indicates TX underflow).
        errors: u32,
        /// AXI FIFO state when the mismatch was detected.
        axi_status: u32,
    },
    /// The controller flagged a fault even though the probe words matched.
    MappedTransfer {
        /// Latched MSPI2 transfer error bits.
        errors: u32,
        /// MSPI2 AXI FIFO status, sampled without waiting for idle.
        axi_status: u32,
    },
    /// The analog or digital clock registers did not latch the target dividers.
    ClockReadback {
        /// Analog MPLL divider, expected 0x99.
        mpll: u8,
        /// Clock source, gate and divider field from PERI_CLK_CTRL00.
        core: u32,
        /// SPIMEM2 SRAM clock register.
        mapped: u32,
        /// SPIMEM3 command clock register.
        command: u32,
    },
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

const I2C_MPLL_CAP_REG: u8 = 1;
const I2C_MPLL_DIV_REG: u8 = 2;
const I2C_MPLL_DHREF_REG: u8 = 3;

const TUNING_TEST_ADDR: u32 = 0x80;
const TUNING_TEST_WORDS: usize = 32;
const TUNING_TEST_BYTES: usize = TUNING_TEST_WORDS * 4;
const TUNING_DELAYLINE_ITERS: u32 = 100;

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
    /// Call on HP Core 0 before publishing PSRAM or starting Core 1.
    /// Never issue command-port transactions or reset MSPI after mapping.
    fn init_psram(&self, params: PsramTimingParams) -> Result<PsramInfo, PsramError> {
        // v3.0 requires additional AXI workarounds for MSPI-749/751. The ROM
        // launcher supports it for SRAM, but we cannot publish its PSRAM bank.
        let efuse = self.window(regs::EFUSE_BASE, regs::EFUSE_SIZE);
        let revision = efuse.read::<u32>(regs::EFUSE_RD_MAC_SYS_2_OFFSET);
        if !crate::supported_revision() || revision & regs::EFUSE_WAFER_VERSION_MINOR_MASK == 0 {
            return Err(PsramError::UnsupportedRevision);
        }

        boot_trace(if X8 {
            b"PSRAM: 200 MHz x8\r\n"
        } else {
            b"PSRAM: 200 MHz x16\r\n"
        });
        if !crate::clock::prepare_psram_bus() {
            return Err(PsramError::BusClockUpdate);
        }
        boot_trace(b"PSRAM: power and MPLL\r\n");
        self.enable_psram_ldo_vo2();
        let mpll = self.enable_and_calibrate_mpll(params)?;
        self.enable_psram_mspi_clocks(params.core_div);
        self.configure_psram_pads(2);
        self.set_dqs_phase(0);
        self.set_delaylines(0, 0);
        self.set_variable_dummy(false, false);
        self.configure_psram_cs_and_dll(params.low_speed_div());

        // Identify the chip at the training clock. Keep the 200 MHz mode
        // register latencies in use throughout reference writes and tuning.
        boot_trace(b"PSRAM: identify at 20 MHz\r\n");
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
        boot_trace(b"PSRAM: DQS training at 200 MHz\r\n");
        let (phase, delayline) = self.tune_psram_dqs(params)?;
        self.verify_psram_clock(params, mpll)?;
        // ESP-IDF esp_psram_impl_enable finishes DQS tuning by enabling
        // variable dummy on both ports. No ROM SPI commands past this point.
        self.set_variable_dummy(true, true);
        boot_trace(b"PSRAM: map and invalidate\r\n");
        self.map_psram_mmu(size_bytes);
        cache::fence();
        self.verify_mapped_psram(size_bytes)?;
        boot_trace(b"PSRAM: mapped read/write OK\r\n");

        Ok(PsramInfo {
            base: regs::PSRAM_CACHED_START,
            size_bytes,
            freq_mhz: params.target_mhz,
            core_divider: params.core_div,
            vendor_id,
            dqs_phase: phase,
            delayline,
            variable_dummy: true,
            write_splice: true,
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

    fn enable_and_calibrate_mpll(&self, params: PsramTimingParams) -> Result<u8, PsramError> {
        let pmu = self.window(regs::PMU_BASE, regs::PMU_SIZE);
        let rf_pwc = pmu.read::<u32>(regs::PMU_RF_PWC_OFFSET);
        pmu.write(regs::PMU_RF_PWC_OFFSET, rf_pwc | regs::PMU_MSPI_PHY_XPD);

        let lp_clkrst = self.window(regs::LP_CLKRST_BASE, regs::LP_CLKRST_SIZE);
        let hp_clk = lp_clkrst.read::<u32>(regs::LP_CLKRST_HP_CLK_CTRL_OFFSET);
        lp_clkrst.write(
            regs::LP_CLKRST_HP_CLK_CTRL_OFFSET,
            hp_clk | regs::LP_CLKRST_HP_MPLL_500M_CLK_EN,
        );

        // ESP-IDF clk_ll_mpll_set_config_v3: precharge at DIV=9 with
        // external capacitance, then release it and calibrate at DIV=19.
        // The RSTB pulse used by P4 rev1 does not perform this sequence.
        let pll = crate::clock::Mpll;
        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let ctrl = regs::HP_SYS_CLKRST_ANA_PLL_CTRL0_OFFSET;
        let stop = regs::HP_SYS_CLKRST_MSPI_CAL_STOP;
        pll.access(|| {
            let read = |reg| pll.read(reg).ok_or(PsramError::AnalogBusTimeout);
            let write = |reg, value| pll.write(reg, value).ok_or(PsramError::AnalogBusTimeout);
            let cap = read(I2C_MPLL_CAP_REG)? | 3;
            write(I2C_MPLL_CAP_REG, cap)?;
            write(I2C_MPLL_CAP_REG, cap | 4)?;
            write(I2C_MPLL_DIV_REG, (9 << 3) | 1)?;
            write(I2C_MPLL_DHREF_REG, read(I2C_MPLL_DHREF_REG)? | (3 << 4))?;
            write(I2C_MPLL_CAP_REG, cap & !4)?;
            clkrst.write(ctrl, clkrst.read::<u32>(ctrl) & !stop);
            let result = write(I2C_MPLL_DIV_REG, params.mpll_div_reg()).and_then(|()| {
                if !(0..1_000_000)
                    .any(|_| clkrst.read::<u32>(ctrl) & regs::HP_SYS_CLKRST_MSPI_CAL_END != 0)
                {
                    return Err(PsramError::MpllCalibrationTimeout);
                }
                Ok(())
            });
            clkrst.write(ctrl, clkrst.read::<u32>(ctrl) | stop);
            result?;
            read(I2C_MPLL_DIV_REG)
        })
    }

    fn verify_psram_clock(&self, params: PsramTimingParams, mpll: u8) -> Result<(), PsramError> {
        let core =
            crate::read_reg(regs::HP_SYS_CLKRST_BASE + regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET)
                & (regs::HP_SYS_CLKRST_PSRAM_CLK_SRC_SEL_MASK
                    | regs::HP_SYS_CLKRST_PSRAM_PLL_CLK_EN
                    | regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_EN
                    | regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_DIV_NUM_MASK);
        let mapped = crate::read_reg(regs::PSRAM_MSPI0_BASE + regs::SPIMEM2_SRAM_CLK_OFFSET);
        let command = crate::read_reg(regs::PSRAM_MSPI1_BASE + regs::SPIMEM3_CLOCK_OFFSET);
        let expected_core =
            0xd000 | ((params.core_div - 1) << regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_DIV_NUM_SHIFT);
        let expected_bus = bus_clock_bits(params.bus_div());
        if mpll != params.mpll_div_reg()
            || core != expected_core
            || mapped & 0x80ff_ffff != expected_bus
            || command & 0x80ff_ffff != expected_bus
        {
            return Err(PsramError::ClockReadback {
                mpll,
                core,
                mapped,
                command,
            });
        }
        Ok(())
    }

    fn enable_psram_mspi_clocks(&self, core_div: u32) {
        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);

        let soc0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET,
            soc0 | regs::HP_SYS_CLKRST_PSRAM_SYS_CLK_EN,
        );

        let peri00 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET);
        clkrst.write(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET,
            peri00 | regs::HP_SYS_CLKRST_PSRAM_PLL_CLK_EN | regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_EN,
        );

        self.reset_psram_mspi();

        // Select MPLL (1), enable PSRAM core clock, and apply the core divider.
        let peri00 = (clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL00_OFFSET)
            & !(regs::HP_SYS_CLKRST_PSRAM_CLK_SRC_SEL_MASK
                | regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_DIV_NUM_MASK))
            | (1u32 << regs::HP_SYS_CLKRST_PSRAM_CLK_SRC_SEL_SHIFT)
            | ((core_div - 1) << regs::HP_SYS_CLKRST_PSRAM_CORE_CLK_DIV_NUM_SHIFT)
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
        let bits = bus_clock_bits(freqdiv);
        mspi0.write(regs::SPIMEM2_SRAM_CLK_OFFSET, bits);
        mspi1.write(regs::SPIMEM3_CLOCK_OFFSET, bits);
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
                | regs::SPIMEM2_SMEM_CS_HOLD_DELAY_MASK
                | regs::SPIMEM2_SMEM_ECC_16TO18_BYTE_EN))
            | regs::SPIMEM2_SMEM_CS_SETUP
            | regs::SPIMEM2_SMEM_CS_HOLD
            | (3u32 << regs::SPIMEM2_SMEM_CS_SETUP_TIME_SHIFT)
            | (3u32 << regs::SPIMEM2_SMEM_CS_HOLD_TIME_SHIFT)
            | (2u32 << regs::SPIMEM2_SMEM_CS_HOLD_DELAY_SHIFT)
            | regs::SPIMEM2_SMEM_SPLIT_TRANS_EN;
        mspi0.write(regs::SPIMEM2_SMEM_AC_OFFSET, ac);

        // 2048-byte PSRAM page size (`3`).
        let ecc = (mspi0.read::<u32>(regs::SPIMEM2_SMEM_ECC_CTRL_OFFSET)
            & !(regs::SPIMEM2_SMEM_PAGE_SIZE_MASK | regs::SPIMEM2_SMEM_ECC_ADDR_EN))
            | (3u32 << regs::SPIMEM2_SMEM_PAGE_SIZE_SHIFT);
        mspi0.write(regs::SPIMEM2_SMEM_ECC_CTRL_OFFSET, ecc);

        // Match ESP-IDF s_configure_psram_ecc for a non-ECC bank.
        let attr = regs::SPIMEM2_SMEM_PMS0_ATTR_OFFSET;
        mspi0.write(attr, mspi0.read::<u32>(attr) & !regs::SPIMEM2_SMEM_PMS0_ECC);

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
        // The device and the controller must agree on the data width.
        mr8[0] = psram_mr8(mr8[0], X8);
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

        // Commands and addresses stay octal for either data width.
        let scmd = mspi0.read::<u32>(regs::SPIMEM2_SRAM_CMD_OFFSET)
            | regs::SPIMEM2_SCMD_OCT
            | regs::SPIMEM2_SADDR_OCT
            | regs::SPIMEM2_SDOUT_OCT
            | regs::SPIMEM2_SDIN_OCT
            | regs::SPIMEM2_SDUMMY_WOUT;
        mspi0.write(regs::SPIMEM2_SRAM_CMD_OFFSET, mapped_width(scmd, X8));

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

        // Use the reset FAST_WRITE mode with both splice bits as in ESP-IDF.
        let ctrl1 = mapped_ctrl1(mspi0.read::<u32>(regs::SPIMEM2_CTRL1_OFFSET));
        mspi0.write(regs::SPIMEM2_CTRL1_OFFSET, ctrl1);
    }

    fn tune_psram_dqs(&self, params: PsramTimingParams) -> Result<(u8, (u8, u8)), PsramError> {
        // The bus is still at 20 MHz with neutral delays and fixed dummy cycles.
        let mut ref_bytes = [0u8; TUNING_TEST_BYTES];
        for (i, &w) in TUNING_REF_WORDS.iter().enumerate() {
            ref_bytes[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        self.psram_write_chunked(TUNING_TEST_ADDR, &ref_bytes, params.wr_dummy_bits);

        let mut read_buf = [0u8; TUNING_TEST_BYTES];
        self.psram_read_chunked(TUNING_TEST_ADDR, &mut read_buf, params.rd_dummy_bits);
        if read_buf != ref_bytes {
            return Err(PsramError::TrainingReference);
        }

        self.set_bus_clock_div(params.bus_div());

        // Use the Slien/ESP-IDF delayline table. Search every DQS phase,
        // including those that only work with a nonzero delay.
        let mut best = None;
        let mut best_len = 0;
        for phase in 0..4 {
            self.set_dqs_phase(phase);
            let mut counts = [0; DELAYLINE_TABLE.len()];
            for (count, &(data, dqs)) in counts.iter_mut().zip(&DELAYLINE_TABLE) {
                self.set_delaylines(data, dqs);
                for _ in 0..TUNING_DELAYLINE_ITERS {
                    read_buf.fill(0);
                    self.psram_read_chunked(TUNING_TEST_ADDR, &mut read_buf, params.rd_dummy_bits);
                    if read_buf != ref_bytes {
                        break;
                    }
                    *count += 1;
                }
            }
            let (len, end) = find_longest_pass_run(&counts, TUNING_DELAYLINE_ITERS);
            if len > best_len {
                best = Some((phase, DELAYLINE_TABLE[end - (len - 1) / 2]));
                best_len = len;
            }
            if best_len == DELAYLINE_TABLE.len() {
                break;
            }
        }
        let (phase, delayline) = best.ok_or(PsramError::DqsNoPassingWindow)?;
        self.set_dqs_phase(phase);
        self.set_delaylines(delayline.0, delayline.1);

        // Use the same fixed-dummy command mode that passed DQS training.
        // The mapped SPIMEM2 port enables variable dummy independently.
        // A different pattern verifies writes at 200 MHz as well as reads.
        for byte in &mut ref_bytes {
            *byte = !*byte;
        }
        self.psram_write_chunked(TUNING_TEST_ADDR, &ref_bytes, params.wr_dummy_bits);
        read_buf.fill(0);
        self.psram_read_chunked(TUNING_TEST_ADDR, &mut read_buf, params.rd_dummy_bits);
        if read_buf != ref_bytes {
            return Err(PsramError::HighSpeedWriteRead { phase, delayline });
        }
        Ok((phase, delayline))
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

    fn verify_mapped_psram(&self, size: usize) -> Result<(), PsramError> {
        let base = regs::PSRAM_CACHED_START;
        if !cache::sync_psram(base, size, false) {
            return Err(PsramError::CacheTimeout);
        }
        // DQS scanning intentionally includes failing sample points. Only
        // count faults from the final, trained mapped interface.
        let mspi = self.window(regs::PSRAM_MSPI0_BASE, regs::PSRAM_MSPI0_SIZE);
        mspi.write(regs::SPIMEM2_INT_CLR_OFFSET, regs::SPIMEM2_TRANSFER_ERRORS);
        cache::fence();
        boot_trace(b"PSRAM: check mapped training data\r\n");
        let training = base + TUNING_TEST_ADDR as usize;
        check_mapped_words(training, |index| !TUNING_REF_WORDS[index])?;
        boot_trace(b"PSRAM: check AXI writeback\r\n");
        for invert in [false, true, false, true] {
            let result = verify_mapped_writeback(base, size, invert);
            boot_trace(b"\r\n");
            result?;
        }
        Ok(())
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

const fn bus_clock_bits(divider: u32) -> u32 {
    // These fields have the same layout for both PSRAM bus clocks.
    if divider == 1 {
        1 << 31
    } else {
        ((divider - 1) << 16) | ((divider / 2 - 1) << 8) | (divider - 1)
    }
}

fn psram_mr8(value: u8, x8: bool) -> u8 {
    // BL=2048, BT=0, RBX=1, MR8[6] selects x16.
    (value & !0x4f) | 0x0b | if x8 { 0 } else { 1 << 6 }
}

fn mapped_width(value: u32, x8: bool) -> u32 {
    let hex = regs::SPIMEM2_SDIN_HEX | regs::SPIMEM2_SDOUT_HEX;
    if x8 { value & !hex } else { value | hex }
}

fn mapped_ctrl1(value: u32) -> u32 {
    value | regs::SPIMEM2_FAST_WRITE_EN | regs::SPIMEM2_AR_SPLICE_EN | regs::SPIMEM2_AW_SPLICE_EN
}

fn mapped_errors() -> u32 {
    crate::read_reg(regs::PSRAM_MSPI0_BASE + regs::SPIMEM2_INT_RAW_OFFSET)
        & regs::SPIMEM2_TRANSFER_ERRORS
}

fn mapped_axi_status() -> u32 {
    crate::read_reg(regs::PSRAM_MSPI0_BASE + regs::SPIMEM2_SMEM_AXI_ADDR_CTRL_OFFSET)
}

fn check_transfer() -> Result<(), PsramError> {
    let errors = mapped_errors();
    if errors == 0 {
        Ok(())
    } else {
        Err(PsramError::MappedTransfer {
            errors,
            axi_status: mapped_axi_status(),
        })
    }
}

fn verify_mapped_writeback(base: usize, size: usize, invert: bool) -> Result<(), PsramError> {
    // Write through the mapped cache at opposite ends of the bank. Use
    // different full-line patterns so aliased lines cannot pass the probe.
    let last = base + size - cache::PSRAM_CACHE_ALIGNMENT;
    // Alternating patterns require fresh writes on every pass.
    let probes = [(base, 0x1357_a5a5u32), (last, 0x2468_5a5a)]
        .map(|(addr, seed)| (addr, if invert { !seed } else { seed }));
    check_transfer()?;
    for (addr, seed) in probes {
        boot_trace(if addr == base {
            b"PSRAM: first store"
        } else {
            b" | last store"
        });
        for index in 0..cache::PSRAM_CACHE_ALIGNMENT / size_of::<u32>() {
            let dst = without_provenance_mut::<u32>(addr + index * size_of::<u32>());
            // SAFETY: These aligned lines are mapped and exclusively owned
            // by boot until the memory bank is published.
            unsafe { dst.write_volatile(seed.rotate_left(index as u32)) };
        }
        if !cache::probe_writeback(addr) {
            return Err(PsramError::CacheTimeout);
        }
        // Stop before a dependent reload if the FIFO has already faulted.
        boot_trace(b" status");
        check_transfer()?;
    }
    for (addr, seed) in probes {
        boot_trace(if addr == base {
            b" | first read"
        } else {
            b" | last read"
        });
        check_mapped_words(addr, |index| seed.rotate_left(index as u32))?;
        check_transfer()?;
    }
    Ok(())
}

fn check_mapped_words(addr: usize, expected: impl Fn(usize) -> u32) -> Result<(), PsramError> {
    if !cache::sync_psram(addr, cache::PSRAM_CACHE_ALIGNMENT, false) {
        return Err(PsramError::CacheTimeout);
    }
    for index in 0..cache::PSRAM_CACHE_ALIGNMENT / size_of::<u32>() {
        let addr = addr + index * size_of::<u32>();
        let expected = expected(index);
        // SAFETY: The caller supplies a live mapped probe line which no
        // other client can access before the bank is published.
        let actual = unsafe { without_provenance_mut::<u32>(addr).read_volatile() };
        if actual != expected {
            return Err(PsramError::MappingVerification {
                addr,
                expected,
                actual,
                errors: mapped_errors(),
                axi_status: mapped_axi_status(),
            });
        }
    }
    Ok(())
}
