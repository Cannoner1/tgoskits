// Adapted from SlieNce810/tgoskits at 5574bb2ff (Apache-2.0),
// drivers/soc/esp32p4/src/mipi_dsi.rs.
//! ESP32-P4 MIPI-DSI Host, D-PHY, DSI Bridge, DW-GDMA continuous scanout,
//! and ST7102 480x854 panel bring-up (`hw_ver3`).

use core::sync::atomic::{Ordering, fence};

use super::{Peripherals, regs};

/// Panel vendor initialization command transmitted in MIPI-DSI DCS LP mode.
#[derive(Clone, Copy, Debug)]
pub struct DcsInitCmd {
    pub cmd: u8,
    pub params: &'static [u8],
    pub delay_ms: u16,
}

/// MIPI-DSI video timing and board wiring configuration for a DPI panel.
#[derive(Clone, Copy, Debug)]
pub struct DsiPanelConfig {
    pub width: u32,
    pub height: u32,
    pub data_lanes: u8,
    pub lane_bit_rate_mbps: u32,
    pub dpi_clock_freq_mhz: u32,
    pub hsync_pulse_width: u32,
    pub hsync_back_porch: u32,
    pub hsync_front_porch: u32,
    pub vsync_pulse_width: u32,
    pub vsync_back_porch: u32,
    pub vsync_front_porch: u32,
    pub ldo_vo3_mv: u32,
    pub lcd_rst_gpio: u8,
    pub tp_rst_gpio: Option<u8>,
    pub backlight_gpio: u8,
    pub init_cmds: &'static [DcsInitCmd],
}

/// Errors reported during ESP32-P4 MIPI-DSI bring-up.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DsiError {
    /// Unsupported lane count, bit rate, or DPI clock configuration.
    InvalidConfig,
    /// D-PHY PLL failed to lock within the bounded poll budget.
    PhyPllLockTimeout,
    /// D-PHY lanes did not enter stop state within the bounded poll budget.
    PhyLanesStopTimeout,
    /// DSI Host command/payload FIFO did not drain within the bounded poll budget.
    CommandFifoTimeout {
        cmd: u8,
        stage: DsiWait,
        status: u32,
        phy: u32,
        int0: u32,
        int1: u32,
    },
    /// DW-GDMA software reset did not clear within the bounded poll budget.
    DmaResetTimeout,
}

/// Host queue condition needed before a DCS write can proceed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DsiWait {
    Header,
    Payload,
    Drain,
    /// The panel answered and the read payload FIFO holds data.
    Read,
}

impl DsiWait {
    const fn ready(self, status: u32) -> bool {
        match self {
            Self::Header => status & (1 << 1) == 0,
            Self::Payload => status & (1 << 3) == 0,
            // GEN_CMD_EMPTY and GEN_PLD_W_EMPTY. Ignore the read FIFO.
            Self::Drain => status & 0x0f == 0x05,
            Self::Read => status & (1 << 4) == 0,
        }
    }
}

/// Single-byte DCS registers read back from the panel after its init table.
/// `None` means the panel never answered that read.
#[derive(Clone, Copy, Debug, Default)]
pub struct PanelProbe {
    /// DCS `0x0A` power mode. Bit 4 is "display on", bit 3 is "sleep out".
    pub power_mode: Option<u8>,
    /// DCS `0x0C` pixel format. `0x55` is RGB565, `0x66` is RGB666, `0x77` RGB888.
    pub pixel_format: Option<u8>,
    /// DCS `0x0D` display mode. Bit 7 is "display on", bit 3 is "sleep out".
    pub display_mode: Option<u8>,
    /// DCS `0x0E` signal mode.
    pub signal_mode: Option<u8>,
}

/// ST7102 480x854 vendor init sequence (from DOIT ESPP4-A `setup_device.c`).
pub const ST7102_INIT_CMDS: &[DcsInitCmd] = &[
    DcsInitCmd {
        cmd: 0x10,
        params: &[],
        delay_ms: 5,
    },
    DcsInitCmd {
        cmd: 0x28,
        params: &[],
        delay_ms: 5,
    },
    DcsInitCmd {
        cmd: 0x99,
        params: &[0x71, 0x02, 0xa2],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0x99,
        params: &[0x71, 0x02, 0xa3],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0x99,
        params: &[0x71, 0x02, 0xa4],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xa4,
        params: &[0x31],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xb0,
        params: &[0x22, 0x6b, 0x1e, 0x75, 0x2f, 0x39, 0x43],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xb7,
        params: &[0x7d, 0x7d],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xbf,
        params: &[0x90, 0x90],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xba,
        params: &[0x72, 0x76, 0x52, 0xd6, 0xc0, 0x20, 0x00, 0x00],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xd7,
        params: &[0x00, 0x0b, 0xc6, 0x19, 0xab, 0xab],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xa3,
        params: &[
            0x51, 0x03, 0x88, 0x00, 0x44, 0x00, 0x00, 0x00, 0x00, 0x04, 0x5c, 0xcf, 0x00, 0x1a,
            0x00, 0x45, 0x05, 0x00, 0x00, 0x00, 0x00, 0x46, 0x00, 0x00, 0x02, 0x20, 0x52, 0x00,
            0x00, 0x00, 0x00, 0xff,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xa7,
        params: &[
            0x19, 0x19, 0x00, 0x64, 0x40, 0x05, 0x14, 0x40, 0x00, 0x04, 0x03, 0xcf, 0xcf, 0x00,
            0x64, 0x40, 0x23, 0x67, 0x01, 0x00, 0x02, 0x00, 0xcf, 0xcf, 0x00, 0x64, 0x40, 0x4b,
            0x5a, 0x00, 0x00, 0x02, 0x01, 0xcf, 0xcf, 0x00, 0x24, 0x40, 0x69, 0x78, 0x00, 0x00,
            0x00, 0x00, 0xcf, 0xcf, 0x00, 0x44,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xa6,
        params: &[
            0x30, 0x00, 0x24, 0x77, 0x36, 0x00, 0x37, 0x00, 0x5c, 0xcf, 0x02, 0xe4, 0x99, 0x00,
            0x0b, 0x00, 0x0b, 0xcf, 0x5c, 0x02, 0xa4, 0x11, 0x00, 0x00, 0x00, 0x00, 0x5c, 0xcf,
            0x00, 0xac, 0x11, 0x00, 0x00, 0x00, 0x00, 0x5c, 0xcf, 0x00, 0x00, 0x06, 0x00, 0x00,
            0x00, 0x00,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xa7,
        params: &[
            0x19, 0x19, 0x00, 0x64, 0x40, 0x05, 0x14, 0x40, 0x00, 0x04, 0x03, 0x5c, 0xcf, 0x00,
            0x64, 0x40, 0x23, 0x67, 0x01, 0x00, 0x02, 0x00, 0x5c, 0xcf, 0x00, 0x64, 0x40, 0x4b,
            0x5a, 0x00, 0x00, 0x02, 0x01, 0x5c, 0xcf, 0x00, 0x24, 0x40, 0x69, 0x78, 0x00, 0x00,
            0x00, 0x00, 0x5c, 0xcf, 0x00, 0x44,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xac,
        params: &[
            0x13, 0x10, 0x01, 0x00, 0x1c, 0x12, 0x02, 0x1b, 0x18, 0x09, 0x19, 0x1a, 0x1b, 0x1b,
            0x18, 0x1b, 0x0b, 0x11, 0x00, 0x02, 0x1c, 0x0a, 0x02, 0x18, 0x18, 0x08, 0x19, 0x1a,
            0x1b, 0x1b, 0x18, 0x1b, 0xff, 0xff, 0xff, 0xff, 0x00,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xad,
        params: &[0xcc, 0x40, 0x46, 0x11, 0x04, 0x5c, 0xcf],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xe8,
        params: &[
            0x30, 0x07, 0x00, 0xeb, 0xeb, 0x9c, 0x00, 0xe2, 0x04, 0x00, 0x00, 0x00, 0x00, 0xef,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xe9,
        params: &[0x3c, 0x7f, 0x08, 0x0c, 0x1a, 0x7a, 0x22, 0x1a, 0x33],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0x75,
        params: &[0x03, 0x04],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xe7,
        params: &[
            0x8b, 0x3c, 0x00, 0x0c, 0xf0, 0x5d, 0x00, 0x5d, 0x05, 0x5d, 0x00, 0x5d, 0x00, 0xff,
            0x00, 0x08, 0x7b, 0x00, 0x00, 0xc8, 0x6a, 0x5a, 0x08, 0x1a, 0x3c, 0x00, 0x91, 0x01,
            0xcc, 0x01, 0x7f, 0xf0, 0x22,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xc8,
        params: &[
            0x00, 0x00, 0x15, 0x26, 0x44, 0x00, 0x78, 0x03, 0xbe, 0x06, 0x11, 0x1c, 0x09, 0x8a,
            0x03, 0x21, 0xd4, 0x01, 0x11, 0x0f, 0x22, 0x4a, 0x0f, 0x8f, 0x0a, 0x32, 0xf0, 0x0a,
            0x41, 0x0d, 0xf3, 0x80, 0x0d, 0xae, 0xc5, 0x03, 0xc4,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0xc9,
        params: &[
            0x00, 0x00, 0x15, 0x26, 0x44, 0x00, 0x78, 0x03, 0xbe, 0x06, 0x11, 0x1c, 0x09, 0x8a,
            0x03, 0x21, 0xd4, 0x01, 0x11, 0x0f, 0x22, 0x4a, 0x0f, 0x8f, 0x0a, 0x32, 0xf0, 0x0a,
            0x41, 0x0d, 0xf3, 0x80, 0x0d, 0xae, 0xc5, 0x03, 0xc4,
        ],
        delay_ms: 0,
    },
    DcsInitCmd {
        cmd: 0x11,
        params: &[],
        delay_ms: 150,
    },
    DcsInitCmd {
        cmd: 0x29,
        params: &[],
        delay_ms: 50,
    },
];

/// DOIT ESPP4-A onboard ST7102 480x854 2-lane MIPI-DSI RGB565 panel configuration.
pub const ST7102_480X854_CONFIG: DsiPanelConfig = DsiPanelConfig {
    width: 480,
    height: 854,
    data_lanes: 2,
    lane_bit_rate_mbps: 440,
    dpi_clock_freq_mhz: 36,
    hsync_pulse_width: 5,
    hsync_back_porch: 20,
    hsync_front_porch: 60,
    vsync_pulse_width: 5,
    vsync_back_porch: 6,
    vsync_front_porch: 195,
    ldo_vo3_mv: 2500,
    lcd_rst_gpio: 46,
    tp_rst_gpio: Some(47),
    backlight_gpio: 24,
    init_cmds: ST7102_INIT_CMDS,
};

/// Computed D-PHY PLL parameters for a given XTAL reference and target lane bit rate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PhyPllParams {
    pub pll_n: u8,
    pub pll_m: u16,
    pub hs_freq_sel: u8,
    pub actual_lane_mbps_x100: u32,
}

/// Computed horizontal timing parameters for DSI Host (byte clock cycles) and Bridge (DPI pixels).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DpiTimingParams {
    pub dpi_div: u32,
    pub host_hsw: u32,
    pub host_hbp: u32,
    pub host_hline: u32,
    pub brg_hfp: u32,
}

const PHY_PLL_RANGES: &[(u32, u32, u8)] = &[
    (80, 89, 0x00),
    (90, 99, 0x10),
    (100, 109, 0x20),
    (110, 129, 0x01),
    (130, 139, 0x11),
    (140, 149, 0x21),
    (150, 169, 0x02),
    (170, 179, 0x12),
    (180, 199, 0x22),
    (200, 219, 0x03),
    (220, 239, 0x13),
    (240, 249, 0x23),
    (250, 269, 0x04),
    (270, 299, 0x14),
    (300, 329, 0x05),
    (330, 359, 0x15),
    (360, 399, 0x25),
    (400, 449, 0x06),
    (450, 499, 0x16),
    (500, 549, 0x07),
    (550, 599, 0x17),
    (600, 649, 0x08),
    (650, 699, 0x18),
    (700, 749, 0x09),
    (750, 799, 0x19),
    (800, 849, 0x29),
    (850, 899, 0x39),
    (900, 949, 0x0a),
    (950, 999, 0x1a),
    (1000, 1049, 0x2a),
    (1050, 1099, 0x3a),
    (1100, 1149, 0x0b),
    (1150, 1199, 0x1b),
    (1200, 1249, 0x2b),
    (1250, 1299, 0x3b),
    (1300, 1349, 0x0c),
    (1350, 1399, 0x1c),
    (1400, 1449, 0x2c),
    (1450, 1500, 0x3c),
];

/// Computes D-PHY PLL `(N, M, hs_freq_sel)` from `ref_mhz` (40 MHz XTAL) and `lane_mbps`.
/// 第一步，计算 PLL 和时序参数
pub fn compute_phy_pll(ref_mhz: u32, lane_mbps: u32) -> Result<PhyPllParams, DsiError> {
    if !(80..=1500).contains(&lane_mbps) || ref_mhz < 5 {
        return Err(DsiError::InvalidConfig);
    }
    let hs_freq_sel = PHY_PLL_RANGES
        .iter()
        .find(|&&(lo, hi, _)| lane_mbps >= lo && lane_mbps <= hi)
        .map(|&(_, _, sel)| sel)
        .ok_or(DsiError::InvalidConfig)?;

    let min_n = (ref_mhz / 40).max(1);
    let max_n = ref_mhz / 5;
    let target_x100 = lane_mbps * 100;
    let mut best_delta = u32::MAX;
    let mut best_n = 0u8;
    let mut best_m = 0u16;
    let mut best_actual = 0u32;
    //暴力搜索合适的PLL 的反馈分频比 
    for n in min_n..=max_n {
        let m = (lane_mbps * n) / ref_mhz;
        if (m & 1) == 0 && m > 0 {
            let actual = (ref_mhz * m * 100) / n;
            let delta = target_x100.abs_diff(actual);
            if delta < best_delta {
                best_delta = delta;
                best_n = n as u8;
                best_m = m as u16;
                best_actual = actual;
                if delta == 0 {
                    break;
                }
            }
        }
    }
    if best_n == 0 || best_m == 0 {
        return Err(DsiError::InvalidConfig);
    }
    Ok(PhyPllParams {
        pll_n: best_n,
        pll_m: best_m,
        hs_freq_sel,
        actual_lane_mbps_x100: best_actual,
    })
}
//四舍五入
const fn round_div_u64(num: u64, den: u64) -> u32 {
    ((num + den / 2) / den) as u32
}

/// Computes DPI clock divider (`PLL_F240M`) and compensated DSI Host / Bridge horizontal timings.
/// 计算 DPI 时钟分频器（PLL_F240M）以及经过补偿的 DSI Host / Bridge 水平时序。这些时序并不一样，所以要计算出来
pub fn compute_dpi_timing(
    cfg: &DsiPanelConfig,
    pll: PhyPllParams,
    dpi_src_mhz: u32,
) -> Result<DpiTimingParams, DsiError> {
    if cfg.dpi_clock_freq_mhz == 0 || dpi_src_mhz == 0 {
        return Err(DsiError::InvalidConfig);
    }
    let dpi_div = round_div_u64(dpi_src_mhz as u64, cfg.dpi_clock_freq_mhz as u64).max(1);
    let htotal = cfg.hsync_pulse_width + cfg.hsync_back_porch + cfg.width + cfg.hsync_front_porch;

    // ratio = actual_lane_mbps / (expect_dpi_mhz * 8) = actual_lane_mbps_x100 / (expect_dpi_mhz * 800)
    let num = pll.actual_lane_mbps_x100 as u64;
    let den = (cfg.dpi_clock_freq_mhz as u64) * 800;

    let host_hsw = round_div_u64((cfg.hsync_pulse_width as u64) * num, den);
    let host_hbp = round_div_u64((cfg.hsync_back_porch as u64) * num, den);
    let host_hline = round_div_u64((htotal as u64) * num, den);

    // Bridge HFP compensation: round((dpi_src_mhz / dpi_div) / expect_dpi_mhz * htotal) - htotal
    let comp_htotal = round_div_u64(
        (htotal as u64) * (dpi_src_mhz as u64),
        (dpi_div as u64) * (cfg.dpi_clock_freq_mhz as u64),
    );
    let brg_hfp =
        (cfg.hsync_front_porch as i32 + (comp_htotal as i32 - htotal as i32)).max(1) as u32;

    Ok(DpiTimingParams {
        dpi_div,
        host_hsw,
        host_hbp,
        host_hline,
        brg_hfp,
    })
}

/// Computes calibrated `(dref, mul)` for internal `LDO_VO3` from `EFUSE_RD_MAC_SYS_3`.
pub fn compute_ldo_vo3_dref_mul(voltage_mv: u32, efuse_mac_sys_3: u32) -> (u8, u8) {
    let efuse_k =
        ((efuse_mac_sys_3 >> regs::EFUSE_LDO_VO3_K_SHIFT) & regs::EFUSE_LDO_VO3_K_MASK) as i32;
    let efuse_vos =
        ((efuse_mac_sys_3 >> regs::EFUSE_LDO_VO3_VOS_SHIFT) & regs::EFUSE_LDO_VO3_VOS_MASK) as i32;
    let efuse_c =
        ((efuse_mac_sys_3 >> regs::EFUSE_LDO_VO3_C_SHIFT) & regs::EFUSE_LDO_VO3_C_MASK) as i32;

    let k_1000 = if efuse_k == 0 {
        1000
    } else if (efuse_k & 0x80) != 0 {
        -(efuse_k & 0x7f) + 975
    } else {
        efuse_k + 975
    };
    let vos_1000 = if efuse_vos == 0 {
        0
    } else if (efuse_vos & 0x20) != 0 {
        -(efuse_vos & 0x1f) - 3
    } else {
        efuse_vos - 3
    };
    let c_1000 = if efuse_c == 0 {
        1000
    } else if (efuse_c & 0x20) != 0 {
        -(efuse_c & 0x1f) + 990
    } else {
        efuse_c + 990
    };

    let target = (voltage_mv as i64) * 80_000;
    let mut best_diff = i64::MAX;
    let mut matched_dref = 0u8;
    let mut matched_mul = 0u8;

    for dref in 0u8..16 {
        let vref_20 = if dref < 9 {
            10 + dref as i64
        } else {
            20 + (dref as i64 - 9) * 2
        };
        for mul in 0u8..8 {
            let vout_80m = (vref_20 * (k_1000 as i64) + 20 * (vos_1000 as i64))
                * (4000 + (mul as i64) * (c_1000 as i64));
            let diff = (target - vout_80m).abs();
            if diff < best_diff {
                best_diff = diff;
                matched_dref = dref;
                matched_mul = mul;
            }
        }
    }
    (matched_dref, matched_mul)
}

impl Peripherals {
    /// Busy-waits for `ms` milliseconds using the 16 MHz SYSTIMER unit 0 counter.
    pub fn systimer_delay_ms(&self, ms: u32) {
        let start = crate::clic::counter();
        while crate::clic::counter().wrapping_sub(start) & ((1u64 << 52) - 1)
            < u64::from(ms) * 16_000
        {
            core::hint::spin_loop();
        }
    }
    /// Enables internal `LDO_VO3` (`ext_ldo[1]`) at `voltage_mv` (2500 mV for MIPI D-PHY).
    pub fn enable_ldo_vo3(&self, voltage_mv: u32) {
        let efuse = self.window(regs::EFUSE_BASE, regs::EFUSE_SIZE);
        let mac_sys_3 = efuse.read::<u32>(regs::EFUSE_RD_MAC_SYS_3_OFFSET);
        //算出写进寄存器的 DREF（基准码） 和 MUL（倍率码）
        let (dref, mul) = compute_ldo_vo3_dref_mul(voltage_mv, mac_sys_3);

        let pmu = self.window(regs::PMU_BASE, regs::PMU_SIZE);
        let ana = (pmu.read::<u32>(regs::PMU_EXT_LDO_VO3_ANA_OFFSET)
            & !(regs::PMU_EXT_LDO_ANA_DREF_MASK | regs::PMU_EXT_LDO_ANA_MUL_MASK))
            | ((dref as u32) << regs::PMU_EXT_LDO_ANA_DREF_SHIFT)
            | ((mul as u32) << regs::PMU_EXT_LDO_ANA_MUL_SHIFT)
            | regs::PMU_EXT_LDO_ANA_EN_VDET;
        pmu.write::<u32>(regs::PMU_EXT_LDO_VO3_ANA_OFFSET, ana);

        let ctrl = (pmu.read::<u32>(regs::PMU_EXT_LDO_VO3_OFFSET)
            & !(regs::PMU_EXT_LDO_TIEH_SEL_MASK | regs::PMU_EXT_LDO_TIEH))
            | regs::PMU_EXT_LDO_FORCE_TIEH_SEL
            | regs::PMU_EXT_LDO_XPD;
        pmu.write::<u32>(regs::PMU_EXT_LDO_VO3_OFFSET, ctrl);
    }

    fn dsi_phy_write_reg(&self, reg_addr: u8, reg_val: u8) {
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        // Clear = 0, clock = 0
        host.write::<u32>(regs::DSI_HOST_PHY_TST_CTRL0_OFFSET, 0);
        // Latch address on falling edge of testclk
        host.write::<u32>(
            regs::DSI_HOST_PHY_TST_CTRL1_OFFSET,
            (1u32 << 16) | (reg_addr as u32),
        );
        host.write::<u32>(regs::DSI_HOST_PHY_TST_CTRL0_OFFSET, 1 << 1);
        host.write::<u32>(regs::DSI_HOST_PHY_TST_CTRL0_OFFSET, 0);
        // Latch data on rising edge of testclk
        host.write::<u32>(regs::DSI_HOST_PHY_TST_CTRL1_OFFSET, reg_val as u32);
        host.write::<u32>(regs::DSI_HOST_PHY_TST_CTRL0_OFFSET, 1 << 1);
        host.write::<u32>(regs::DSI_HOST_PHY_TST_CTRL0_OFFSET, 0);
    }

    fn wait_dsi_queue(&self, cmd: u8, stage: DsiWait) -> Result<(), DsiError> {
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        let start = crate::clic::counter();
        let mut status = 0;
        // 16 MHz SYSTIMER, 20 ms per wait. Bound polling even if the timer stops.
        for _ in 0..100_000 {
            status = host.read::<u32>(regs::DSI_HOST_CMD_PKT_STATUS_OFFSET);
            if stage.ready(status) {
                return Ok(());
            }
            if crate::clic::counter().wrapping_sub(start) & ((1u64 << 52) - 1) >= 20 * 16_000 {
                break;
            }
            core::hint::spin_loop();
        }
        Err(DsiError::CommandFifoTimeout {
            cmd,
            stage,
            status,
            phy: host.read::<u32>(regs::DSI_HOST_PHY_STATUS_OFFSET),
            int0: host.read::<u32>(regs::DSI_HOST_INT_ST0_OFFSET),
            int1: host.read::<u32>(regs::DSI_HOST_INT_ST1_OFFSET),
        })
    }

    /// Transmits a MIPI-DSI DCS command (0-param short, 1-param short, or long write) in LP mode.
    pub fn dsi_write_dcs(&self, vc: u8, cmd: u8, params: &[u8]) -> Result<(), DsiError> {
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        let payload_len = 1 + params.len();

        let mut first_word = cmd as u32;
        let merged = params.len().min(3);
        for (i, &b) in params[..merged].iter().enumerate() {
            first_word |= (b as u32) << (8 * (i + 1));
        }

        let (dt, msb, lsb) = if payload_len > 2 {
            self.wait_dsi_queue(cmd, DsiWait::Payload)?;
            host.write::<u32>(regs::DSI_HOST_GEN_PLD_DATA_OFFSET, first_word);

            let mut rest = &params[merged..];
            while rest.len() >= 4 {
                let word = u32::from_le_bytes([rest[0], rest[1], rest[2], rest[3]]);
                self.wait_dsi_queue(cmd, DsiWait::Payload)?;
                host.write::<u32>(regs::DSI_HOST_GEN_PLD_DATA_OFFSET, word);
                rest = &rest[4..];
            }
            if !rest.is_empty() {
                let mut bytes = [0u8; 4];
                bytes[..rest.len()].copy_from_slice(rest);
                self.wait_dsi_queue(cmd, DsiWait::Payload)?;
                host.write::<u32>(
                    regs::DSI_HOST_GEN_PLD_DATA_OFFSET,
                    u32::from_le_bytes(bytes),
                );
            }
            // DCS Long Write (`0x39`)
            (
                0x39u32,
                ((payload_len >> 8) & 0xff) as u32,
                (payload_len & 0xff) as u32,
            )
        } else if payload_len == 2 {
            // DCS Short Write, 1 parameter (`0x15`)
            (0x15u32, (first_word >> 8) & 0xff, first_word & 0xff)
        } else {
            // DCS Short Write, 0 parameters (`0x05`)
            (0x05u32, (first_word >> 8) & 0xff, first_word & 0xff)
        };

        self.wait_dsi_queue(cmd, DsiWait::Header)?;
        let hdr = (msb << 16) | (lsb << 8) | (((vc as u32) & 0x3) << 6) | dt;
        host.write::<u32>(regs::DSI_HOST_GEN_HDR_OFFSET, hdr);
        // Do not queue the next command or enter video mode with pending data.
        self.wait_dsi_queue(cmd, DsiWait::Drain)
    }

    /// Reads one DCS register in LP mode. The host only performs the bus
    /// turnaround while `ack_rqst_en` is set, so it is enabled just for the
    /// read and a finite BTA timeout lets a silent panel release the host.
    pub fn dsi_read_dcs(&self, vc: u8, cmd: u8) -> Result<u8, DsiError> {
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        let timeout = self.timeout_error(cmd, DsiWait::Read, &host);
        host.write::<u32>(regs::DSI_HOST_BTA_TO_CNT_OFFSET, 0x7fff);
        host.write::<u32>(regs::DSI_HOST_LP_RD_TO_CNT_OFFSET, 0x7fff);
        // `max_rd_pkt_size = 1` byte, every transfer still in LP mode.
        host.write::<u32>(regs::DSI_HOST_CMD_MODE_CFG_OFFSET, 0x010f_7f02 | (1 << 24));

        let result = self.dsi_read_dcs_inner(&host, vc, cmd, timeout);

        host.write::<u32>(regs::DSI_HOST_CMD_MODE_CFG_OFFSET, 0x010f_7f00);
        host.write::<u32>(regs::DSI_HOST_BTA_TO_CNT_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_LP_RD_TO_CNT_OFFSET, 0);
        result
    }

    fn dsi_read_dcs_inner(
        &self,
        host: &mmio_api::MmioRaw,
        vc: u8,
        cmd: u8,
        timeout: DsiError,
    ) -> Result<u8, DsiError> {
        self.wait_dsi_queue(cmd, DsiWait::Drain)?;
        // DCS Read, no parameters (`0x06`).
        let hdr = ((cmd as u32) << 8) | (((vc as u32) & 0x3) << 6) | 0x06;
        host.write::<u32>(regs::DSI_HOST_GEN_HDR_OFFSET, hdr);

        let start = crate::clic::counter();
        loop {
            if DsiWait::Read.ready(host.read::<u32>(regs::DSI_HOST_CMD_PKT_STATUS_OFFSET)) {
                break;
            }
            if crate::clic::counter().wrapping_sub(start) & ((1u64 << 52) - 1) >= 20 * 16_000 {
                return Err(timeout);
            }
            core::hint::spin_loop();
        }
        Ok(host.read::<u32>(regs::DSI_HOST_GEN_PLD_DATA_OFFSET) as u8)
    }

    fn timeout_error(&self, cmd: u8, stage: DsiWait, host: &mmio_api::MmioRaw) -> DsiError {
        DsiError::CommandFifoTimeout {
            cmd,
            stage,
            status: host.read::<u32>(regs::DSI_HOST_CMD_PKT_STATUS_OFFSET),
            phy: host.read::<u32>(regs::DSI_HOST_PHY_STATUS_OFFSET),
            int0: host.read::<u32>(regs::DSI_HOST_INT_ST0_OFFSET),
            int1: host.read::<u32>(regs::DSI_HOST_INT_ST1_OFFSET),
        }
    }

    /// Powers up `LDO_VO3`, initializes MIPI-DSI Host + D-PHY, resets the panel,
    /// transmits its DCS init table, reads the panel back, and configures
    /// continuous RGB565 DPI scanout. The channel stays disabled until the
    /// first frame is ready.
    ///
    /// # Safety
    /// `fb_phys_addr` must point to a live, contiguous `width * height * 2` byte
    /// buffer in PSRAM or L2MEM whose cache lines have been cleaned.
    /// 初始化屏幕
    pub unsafe fn init_mipi_dsi_panel(
        &self,
        cfg: &DsiPanelConfig,
        fb_phys_addr: u32,
        delay_ms: &dyn Fn(u32),
    ) -> Result<PanelProbe, DsiError> {
        if cfg.data_lanes == 0 || cfg.data_lanes > 2 {
            return Err(DsiError::InvalidConfig);
        }
        let pll = compute_phy_pll(40, cfg.lane_bit_rate_mbps)?;
        let timing = compute_dpi_timing(cfg, pll, 240)?;

        // 1. Power MIPI D-PHY via internal LDO_VO3 (2.5V).
        self.enable_ldo_vo3(cfg.ldo_vo3_mv);
        delay_ms(5);
        // Keep backlight off during panel init to avoid visual glitches.
        self.gpio_configure_output(cfg.backlight_gpio, false);

        // 2. Enable REF_240M & REF_20M clocks and DSI bus/PHY clocks.
        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let ref1 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_REF_CLK_CTRL1_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_REF_CLK_CTRL1_OFFSET,
            ref1 | regs::HP_SYS_CLKRST_REF_240M_CLK_EN,
        );
        let ref2 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_REF_CLK_CTRL2_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_REF_CLK_CTRL2_OFFSET,
            ref2 | regs::HP_SYS_CLKRST_REF_20M_CLK_EN,
        );

        let clk1 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET,
            clk1 | regs::HP_SYS_CLKRST_DSI_SYS_CLK_EN,
        );
        let rst0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst0 | regs::HP_SYS_CLKRST_RST_EN_DSI_BRG,
        );
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst0 & !regs::HP_SYS_CLKRST_RST_EN_DSI_BRG,
        );

        // PHY config clock = PLL_F20M (sel=0); PHY PLL refclk = XTAL 40 MHz (sel=0, div=1).
        let p02 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL02_OFFSET)
            & !regs::HP_SYS_CLKRST_MIPI_DSI_DPHY_CLK_SRC_SEL_MASK;
        clkrst.write::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL02_OFFSET, p02);

        let p03 = (clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET)
            & !(regs::HP_SYS_CLKRST_MIPI_DSI_DPHY_PLL_REFCLK_SRC_SEL_MASK
                | regs::HP_SYS_CLKRST_MIPI_DSI_DPHY_PLL_REFCLK_DIV_NUM_MASK))
            | regs::HP_SYS_CLKRST_MIPI_DSI_DPHY_CFG_CLK_EN
            | regs::HP_SYS_CLKRST_MIPI_DSI_DPHY_PLL_REFCLK_EN;
        clkrst.write::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET, p03);
        crate::uart::boot_trace(b"DSI: clocks\r\n");

        // 3. Initialize DSI Host + D-PHY and lock D-PHY PLL.
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        let brg = self.window(regs::DSI_BRG_BASE, regs::DSI_BRG_SIZE);

        // The bridge reset alone does not flush the host after a failed
        // command or an earlier video session. Start from a stopped PHY.
        host.write::<u32>(regs::DSI_HOST_PHY_RSTZ_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_PWR_UP_OFFSET, 0);
        delay_ms(1);
        host.write::<u32>(
            regs::DSI_HOST_PHY_IF_CFG_OFFSET,
            (cfg.data_lanes as u32) - 1,
        );
        host.write::<u32>(regs::DSI_HOST_PWR_UP_OFFSET, 1);
        // shutdownz=1, rstz=0 -> rstz=1, enableclk=1, forcepll=1
        host.write::<u32>(regs::DSI_HOST_PHY_RSTZ_OFFSET, 1);
        host.write::<u32>(
            regs::DSI_HOST_PHY_RSTZ_OFFSET,
            1 | (1 << 1) | (1 << 2) | (1 << 3),
        );
        // Reset DSI Bridge
        brg.write::<u32>(regs::DSI_BRG_EN_OFFSET, 1 << 1);
        brg.write::<u32>(regs::DSI_BRG_EN_OFFSET, 0);

        // Program D-PHY PLL via test interface.
        self.dsi_phy_write_reg(0x44, pll.hs_freq_sel << 1);
        // Enable the 1~1.5 Gbps analog circuitry. Without it the lanes only
        // carry LP traffic and video mode stays dark.
        self.dsi_phy_write_reg(0x22, 0x80);
        self.dsi_phy_write_reg(0x19, 0x30);
        self.dsi_phy_write_reg(0x17, pll.pll_n - 1);
        self.dsi_phy_write_reg(0x18, ((pll.pll_m - 1) & 0x1f) as u8);
        self.dsi_phy_write_reg(0x18, 0x80 | ((((pll.pll_m - 1) >> 5) & 0x0f) as u8));

        let mut locked = false;
        for _ in 0..200 {
            if (host.read::<u32>(regs::DSI_HOST_PHY_STATUS_OFFSET) & 1) != 0 {
                locked = true;
                break;
            }
            delay_ms(1);
        }
        if !locked {
            return Err(DsiError::PhyPllLockTimeout);
        }

        let stop_mask = (1u32 << 2)
            | if cfg.data_lanes >= 1 { 1 << 4 } else { 0 }
            | if cfg.data_lanes >= 2 { 1 << 7 } else { 0 };
        let mut stopped = false;
        for _ in 0..200 {
            if (host.read::<u32>(regs::DSI_HOST_PHY_STATUS_OFFSET) & stop_mask) == stop_mask {
                stopped = true;
                break;
            }
            delay_ms(1);
        }
        if !stopped {
            return Err(DsiError::PhyLanesStopTimeout);
        }
        crate::uart::boot_trace(b"DSI: phy ready\r\n");

        // 4. Configure DSI Host for LP command mode.
        host.write::<u32>(regs::DSI_HOST_MODE_CFG_OFFSET, 1); // Command mode
        host.write::<u32>(regs::DSI_HOST_LPCLK_CTRL_OFFSET, 0); // Clock lane LP
        host.write::<u32>(regs::DSI_HOST_PHY_TMR_CFG_OFFSET, (50u32 << 16) | 104u32);
        host.write::<u32>(
            regs::DSI_HOST_PHY_TMR_LPCLK_CFG_OFFSET,
            (46u32 << 16) | 128u32,
        );
        // RX CRC + RX ECC + TX EoTp
        host.write::<u32>(regs::DSI_HOST_PCKHDL_CFG_OFFSET, (1 << 4) | (1 << 3) | 1);
        let to_div = round_div_u64(cfg.lane_bit_rate_mbps as u64, 8 * 10).max(1);
        let esc_div = round_div_u64(cfg.lane_bit_rate_mbps as u64, 8 * 18).max(1);
        host.write::<u32>(regs::DSI_HOST_CLKMGR_CFG_OFFSET, (to_div << 8) | esc_div);
        // ESP-IDF v6.1.1 configures a finite LP receive timeout on ESP32-P4.
        host.write::<u32>(regs::DSI_HOST_TO_CNT_CFG_OFFSET, 0x7fff);
        host.write::<u32>(regs::DSI_HOST_HS_RD_TO_CNT_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_LP_RD_TO_CNT_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_HS_WR_TO_CNT_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_LP_WR_TO_CNT_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_BTA_TO_CNT_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_PHY_TMR_RD_CFG_OFFSET, 6000);
        host.write::<u32>(
            regs::DSI_HOST_PHY_IF_CFG_OFFSET,
            (0x3fu32 << 8) | ((cfg.data_lanes as u32) - 1),
        );
        // ST7102 initialization only writes. Keep all transfers in LP mode
        // and avoid requesting a return packet with bus turnaround disabled.
        host.write::<u32>(regs::DSI_HOST_CMD_MODE_CFG_OFFSET, 0x010f_7f00);

        // 5. Hardware-reset the TDDI panel and transmit vendor init commands.
        if let Some(tp_rst) = cfg.tp_rst_gpio {
            self.gpio_configure_output(tp_rst, true);
        }
        self.gpio_configure_output(cfg.lcd_rst_gpio, true);
        delay_ms(100);
        self.gpio_set_level(cfg.lcd_rst_gpio, false);
        delay_ms(100);
        self.gpio_set_level(cfg.lcd_rst_gpio, true);
        delay_ms(120);
        crate::uart::boot_trace(b"DSI: panel reset\r\n");

        for cmd in cfg.init_cmds {
            if let Err(error) = self.dsi_write_dcs(0, cmd.cmd, cmd.params) {
                // Save the error before clearing the host. No DMA is active yet.
                host.write::<u32>(regs::DSI_HOST_PHY_RSTZ_OFFSET, 0);
                host.write::<u32>(regs::DSI_HOST_PWR_UP_OFFSET, 0);
                return Err(error);
            }
            delay_ms(u32::from(cmd.delay_ms).max(1));
        }

        // Read the panel back while the host is still in command mode. A panel
        // that never accepted the table above stays asleep and shows nothing,
        // and the host alone cannot tell that apart from a healthy one.
        let mut probe = PanelProbe::default();
        for (cmd, slot) in [
            (0x0a, &mut probe.power_mode),
            (0x0c, &mut probe.pixel_format),
            (0x0d, &mut probe.display_mode),
            (0x0e, &mut probe.signal_mode),
        ] {
            if let Ok(value) = self.dsi_read_dcs(0, cmd) {
                *slot = Some(value);
            }
        }
        crate::uart::boot_trace(b"DSI: panel cmds\r\n");

        // 6. Enable DPI clock (`PLL_F240M`, sel=1) and configure DSI Host + Bridge video timing.
        let p03 = (clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET)
            & !(regs::HP_SYS_CLKRST_MIPI_DSI_DPICLK_SRC_SEL_MASK
                | regs::HP_SYS_CLKRST_MIPI_DSI_DPICLK_DIV_NUM_MASK))
            | (1u32 << regs::HP_SYS_CLKRST_MIPI_DSI_DPICLK_SRC_SEL_SHIFT)
            | ((timing.dpi_div - 1) << regs::HP_SYS_CLKRST_MIPI_DSI_DPICLK_DIV_NUM_SHIFT)
            | regs::HP_SYS_CLKRST_MIPI_DSI_DPICLK_EN;
        clkrst.write::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET, p03);

        host.write::<u32>(regs::DSI_HOST_DPI_VCID_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_DPI_COLOR_CODING_OFFSET, 0); // RGB565 (16-bit config 1)
        host.write::<u32>(regs::DSI_HOST_DPI_CFG_POL_OFFSET, 0);
        // Burst mode with sync pulses (2), LP transitions enabled on V/H blanking, no frame BTA, LP cmd.
        host.write::<u32>(
            regs::DSI_HOST_VID_MODE_CFG_OFFSET,
            2 | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 12) | (1 << 13) | (1 << 15),
        );
        host.write::<u32>(regs::DSI_HOST_VID_PKT_SIZE_OFFSET, cfg.width);
        host.write::<u32>(regs::DSI_HOST_VID_NUM_CHUNKS_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_VID_NULL_SIZE_OFFSET, 0);
        host.write::<u32>(regs::DSI_HOST_VID_HSA_TIME_OFFSET, timing.host_hsw);
        host.write::<u32>(regs::DSI_HOST_VID_HBP_TIME_OFFSET, timing.host_hbp);
        host.write::<u32>(regs::DSI_HOST_VID_HLINE_TIME_OFFSET, timing.host_hline);
        host.write::<u32>(regs::DSI_HOST_VID_VSA_LINES_OFFSET, cfg.vsync_pulse_width);
        host.write::<u32>(regs::DSI_HOST_VID_VBP_LINES_OFFSET, cfg.vsync_back_porch);
        host.write::<u32>(regs::DSI_HOST_VID_VFP_LINES_OFFSET, cfg.vsync_front_porch);
        host.write::<u32>(regs::DSI_HOST_VID_VACTIVE_LINES_OFFSET, cfg.height);

        let fb_size_bytes = (cfg.width as usize) * (cfg.height as usize) * 2;
        let total_64b_words = (fb_size_bytes / 8) as u32;
        brg.write::<u32>(
            regs::DSI_BRG_RAW_NUM_CFG_OFFSET,
            (1u32 << 31) | total_64b_words,
        );
        brg.write::<u32>(regs::DSI_BRG_DPI_MISC_CONFIG_OFFSET, cfg.width << 4);
        // Input RGB565 (`raw_type=2`, `data_in_type=0`), Output RGB565 (`dpi_type=2`, `dpi_config=0`).
        brg.write::<u32>(regs::DSI_BRG_PIXEL_TYPE_OFFSET, 2 | (2 << 7));
        // `raw_num_total_auto_reload` lives in DMA_BLOCK_INTERVAL, not PIXEL_TYPE.
        // It must stay set so the bridge counts a fresh frame after each VSYNC.
        let block_interval = brg.read::<u32>(regs::DSI_BRG_DMA_BLOCK_INTERVAL_OFFSET);
        brg.write::<u32>(
            regs::DSI_BRG_DMA_BLOCK_INTERVAL_OFFSET,
            block_interval | regs::DSI_BRG_RAW_NUM_TOTAL_AUTO_RELOAD,
        );
        let vtotal =
            cfg.vsync_pulse_width + cfg.vsync_back_porch + cfg.height + cfg.vsync_front_porch;
        let brg_htotal = cfg.hsync_pulse_width + cfg.hsync_back_porch + cfg.width + timing.brg_hfp;
        brg.write::<u32>(regs::DSI_BRG_DPI_V_CFG0_OFFSET, (cfg.height << 16) | vtotal);
        brg.write::<u32>(
            regs::DSI_BRG_DPI_V_CFG1_OFFSET,
            (cfg.vsync_pulse_width << 16) | cfg.vsync_back_porch,
        );
        brg.write::<u32>(
            regs::DSI_BRG_DPI_H_CFG0_OFFSET,
            (cfg.width << 16) | brg_htotal,
        );
        brg.write::<u32>(
            regs::DSI_BRG_DPI_H_CFG1_OFFSET,
            (cfg.hsync_pulse_width << 16) | cfg.hsync_back_porch,
        );
        // Flow controller = DMA (0), multiblk_num = 1, burst_len = 256, empty_threshold = 768.
        brg.write::<u32>(regs::DSI_BRG_DMA_FLOW_CTRL_OFFSET, 1 << 4);
        // Only clear `dma_multiblk_en`. Writing the whole register would also drop
        // `dma_frame_interval_en` and the slot/interval counters that pace frames.
        let frame_interval = brg.read::<u32>(regs::DSI_BRG_DMA_FRAME_INTERVAL_OFFSET);
        brg.write::<u32>(
            regs::DSI_BRG_DMA_FRAME_INTERVAL_OFFSET,
            frame_interval & !regs::DSI_BRG_DMA_MULTIBLK_EN,
        );
        brg.write::<u32>(regs::DSI_BRG_DMA_REQ_CFG_OFFSET, 256);
        brg.write::<u32>(regs::DSI_BRG_RAW_BUF_ALMOST_EMPTY_THRD_OFFSET, 1024 - 256);
        brg.write::<u32>(regs::DSI_BRG_EN_OFFSET, 1);
        brg.write::<u32>(regs::DSI_BRG_DPI_CONFIG_UPDATE_OFFSET, 1);
        crate::uart::boot_trace(b"DSI: video cfg\r\n");

        // 7. Configure DW-GDMA scanout while leaving the channel disabled.
        let clk0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET,
            clk0 | regs::HP_SYS_CLKRST_GDMA_CPU_CLK_EN,
        );
        let clk1 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET,
            clk1 | regs::HP_SYS_CLKRST_GDMA_SYS_CLK_EN,
        );
        let rst0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst0 | regs::HP_SYS_CLKRST_RST_EN_GDMA,
        );
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
            rst0 & !regs::HP_SYS_CLKRST_RST_EN_GDMA,
        );

        let gdma = self.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        gdma.write::<u32>(regs::DW_GDMA_RESET0_OFFSET, regs::DW_GDMA_RESET0_DMAC_RST);
        let mut reset_done = false;
        for _ in 0..100_000 {
            if (gdma.read::<u32>(regs::DW_GDMA_RESET0_OFFSET) & regs::DW_GDMA_RESET0_DMAC_RST) == 0
            {
                reset_done = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !reset_done {
            return Err(DsiError::DmaResetTimeout);
        }

        gdma.write::<u32>(
            regs::DW_GDMA_CFG0_OFFSET,
            regs::DW_GDMA_CFG0_DMAC_EN | regs::DW_GDMA_CFG0_INT_EN,
        );

        // Channel 1: hardware auto-reload M2P transfer to DSI Bridge (periph 0).
        // `SRC_MULTBLK_TYPE = RELOAD (1)`, `DST_MULTBLK_TYPE = RELOAD (1)` reloads
        // SAR/DAR/BLOCK_TS automatically every frame with zero LLI invalidation or CPU IRQs.
        gdma.write::<u32>(regs::DW_GDMA_CH1_CFG0_OFFSET, 1 | (1 << 2));
        gdma.write::<u32>(
            regs::DW_GDMA_CH1_CFG1_OFFSET,
            1            // TT_FC = M2P_DMAC
                | (1 << 17) // CH_PRIOR = 1, equal to CSI (Slien ST7102 setup)
                | (4 << 23) // SRC_OSR_LMT = 5 - 1
                | (1 << 27), // DST_OSR_LMT = 2 - 1
        );

        gdma.write::<u32>(regs::DW_GDMA_CH1_SAR0_OFFSET, fb_phys_addr);
        gdma.write::<u32>(regs::DW_GDMA_CH1_SAR1_OFFSET, 0);
        gdma.write::<u32>(regs::DW_GDMA_CH1_DAR0_OFFSET, regs::MIPI_DSI_BRG_MEM_BASE);
        gdma.write::<u32>(regs::DW_GDMA_CH1_DAR1_OFFSET, 0);
        gdma.write::<u32>(regs::DW_GDMA_CH1_BLOCK_TS0_OFFSET, total_64b_words - 1);
        // sms=1 (mem), dms=0 (dsi), sinc=0 (inc), dinc=1 (fixed),
        // src/dst width=3 (64-bit), src_msize=8 (512 items), dst_msize=7 (256 items)
        gdma.write::<u32>(
            regs::DW_GDMA_CH1_CTL0_OFFSET,
            1 | (1 << 6) | (3 << 8) | (3 << 11) | (8 << 14) | (7 << 18),
        );
        // arlen_en=1, arlen=16, awlen_en=1, awlen=16
        gdma.write::<u32>(
            regs::DW_GDMA_CH1_CTL1_OFFSET,
            (1 << 6) | (16 << 7) | (1 << 15) | (16 << 16),
        );
        fence(Ordering::SeqCst);

        gdma.write::<u32>(regs::DW_GDMA_CH1_INTSTATUS_ENABLE0_OFFSET, u32::MAX);
        crate::uart::boot_trace(b"DSI: gdma cfg\r\n");
        Ok(probe)
    }

    pub(super) fn start_dsi_scanout(&self, cfg: &DsiPanelConfig) {
        let gdma = self.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let brg = self.window(regs::DSI_BRG_BASE, regs::DSI_BRG_SIZE);
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        fence(Ordering::SeqCst);
        gdma.write::<u32>(
            regs::DW_GDMA_CHEN0_OFFSET,
            regs::DW_GDMA_CHEN0_CH1_EN_WE | regs::DW_GDMA_CHEN0_CH1_EN,
        );

        // 8. Switch DSI Host to video mode + HS auto clock lane, enable DPI output, turn on BL.
        host.write::<u32>(regs::DSI_HOST_MODE_CFG_OFFSET, 0); // Video mode
        host.write::<u32>(regs::DSI_HOST_LPCLK_CTRL_OFFSET, (1 << 1) | 1); // Auto HS clk
        let misc = brg.read::<u32>(regs::DSI_BRG_DPI_MISC_CONFIG_OFFSET);
        brg.write::<u32>(regs::DSI_BRG_DPI_MISC_CONFIG_OFFSET, misc | 1);
        brg.write::<u32>(regs::DSI_BRG_DPI_CONFIG_UPDATE_OFFSET, 1);

        // Clear any initial bridge status flags and enable backlight.
        brg.write::<u32>(regs::DSI_BRG_INT_CLR_OFFSET, 0x3);
        self.gpio_set_level(cfg.backlight_gpio, true);
    }

    /// Drive the panel from the DSI Host video pattern generator instead of the
    /// bridge and GDMA. Horizontal color bars prove whether Host, D-PHY and the
    /// panel video timing work at all, independently of PSRAM and DMA.
    pub(super) fn start_dsi_vpg(&self, cfg: &DsiPanelConfig) {
        let host = self.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        let vid = host.read::<u32>(regs::DSI_HOST_VID_MODE_CFG_OFFSET)
            & !(regs::DSI_HOST_VID_MODE_CFG_VPG_EN
                | regs::DSI_HOST_VID_MODE_CFG_VPG_MODE
                | regs::DSI_HOST_VID_MODE_CFG_VPG_ORIENTATION);
        // `vpg_mode = 0` selects color bars, `vpg_orientation = 1` makes them horizontal.
        host.write::<u32>(
            regs::DSI_HOST_VID_MODE_CFG_OFFSET,
            vid | regs::DSI_HOST_VID_MODE_CFG_VPG_EN | regs::DSI_HOST_VID_MODE_CFG_VPG_ORIENTATION,
        );
        host.write::<u32>(regs::DSI_HOST_MODE_CFG_OFFSET, 0); // Video mode
        host.write::<u32>(regs::DSI_HOST_LPCLK_CTRL_OFFSET, (1 << 1) | 1); // Auto HS clk
        self.gpio_set_level(cfg.backlight_gpio, true);
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dcs_write_needs_both_queues_empty() {
        for status in [0, 1, 4, 6, 9] {
            assert!(!DsiWait::Drain.ready(status));
        }
        assert!(DsiWait::Drain.ready(0x15));
        assert!(!DsiWait::Header.ready(0x02));
        assert!(!DsiWait::Payload.ready(0x08));
    }

    #[test]
    fn st7102_pll_and_dpi_timing_match_espidf() {
        let pll = compute_phy_pll(40, ST7102_480X854_CONFIG.lane_bit_rate_mbps).unwrap();
        assert_eq!(pll.pll_n, 2);
        assert_eq!(pll.pll_m, 22);
        assert_eq!(pll.hs_freq_sel, 0x06);
        assert_eq!(pll.actual_lane_mbps_x100, 44_000);

        let timing = compute_dpi_timing(&ST7102_480X854_CONFIG, pll, 240).unwrap();
        assert_eq!(timing.dpi_div, 7);
        assert_eq!(timing.host_hsw, 8);
        assert_eq!(timing.host_hbp, 31);
        assert_eq!(timing.host_hline, 863);
        assert_eq!(timing.brg_hfp, 33);
    }

    #[test]
    fn ldo_vo3_2500mv_uncalibrated_selects_valid_dref_mul() {
        let (dref, mul) = compute_ldo_vo3_dref_mul(2500, 0);
        assert!(dref < 16);
        assert!(mul < 8);
        let vref_20 = if dref < 9 {
            10 + dref as u32
        } else {
            20 + (dref as u32 - 9) * 2
        };
        // Vout_mv = (vref_20 / 20) * (1 + 0.25 * mul) * 1000 = vref_20 * (4 + mul) * 12.5
        let vout_mv = (vref_20 * (4 + mul as u32) * 25) / 2;
        assert!(vout_mv.abs_diff(2500) <= 50, "got {vout_mv} mV");
    }
}
