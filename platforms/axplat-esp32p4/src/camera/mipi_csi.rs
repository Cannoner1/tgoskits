// Adapted from SlieNce810/tgoskits at 5574bb2ff (Apache-2.0),
// drivers/soc/esp32p4/src/mipi_csi.rs.
//! ESP32-P4 MIPI CSI-2 Host + Bridge + ISP (RAW10 RGGB -> RGB565) + DW-GDMA CH2 capture driver.
//!
//! Uses DW-GDMA channel 2 (`0x200`) so it never disturbs MIPI-DSI scanout on channel 1 (`0x100`).

use core::sync::atomic::{Ordering, fence};

use mmio_api::MmioRaw;

use super::{Peripherals, gc4023::Window, regs};

/// Capture profiles in order of decreasing DMA traffic.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CaptureMode {
    /// Slien's original GC4023 window, with hardware demosaic.
    Full,
    /// Native LCD stride, with whole bursts and no software rotation.
    Portrait,
    /// Smaller sensor window. Keeps the original RAW10 lane timing.
    Preview,
    /// Reduce traffic again by doing Bayer conversion on CPU0.
    Bayer,
    /// ISP switched off: CSI host -> CSI bridge -> DW-GDMA, packed RAW10.
    /// This is ESP-IDF's `esp_cam_ctlr_csi` path and isolates the bridge/DMA
    /// pair from the ISP hand-off.
    Raw,
}

impl CaptureMode {
    pub(super) const fn window(self) -> Window {
        match self {
            Self::Full | Self::Raw => Window::FULL,
            Self::Portrait => Window::PORTRAIT,
            Self::Preview | Self::Bayer => Window::PREVIEW,
        }
    }

    /// Sensor output size, in pixels.
    pub const fn dimensions(self) -> (u16, u16) {
        let w = self.window();
        (w.width, w.height)
    }

    pub(super) const fn frame_bytes(self) -> usize {
        let (width, height) = self.dimensions();
        let bits_per_pixel = match self {
            Self::Bayer => 8,
            Self::Raw => 10,
            Self::Full | Self::Preview | Self::Portrait => 16,
        };
        width as usize * height as usize * bits_per_pixel / 8
    }
}

/// GC4023 input clock and matching CSI D-PHY operating range.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SensorClock {
    /// Standard 24 MHz sensor table.
    Native,
    /// Experimental half-rate retry with the same sensor PLL multipliers.
    Half,
}

impl SensorClock {
    /// Clock supplied on GPIO21 in MHz.
    pub const fn mhz(self) -> u32 {
        match self {
            Self::Native => 24,
            Self::Half => 12,
        }
    }

    /// Nominal lane rate for this sensor table, not a PHY measurement.
    pub const fn lane_mbps(self) -> u32 {
        720 * self.mhz() / 24
    }
}

/// CSI/ISP hardware pipeline configuration for MIPI camera capture.
#[derive(Clone, Copy, Debug)]
pub struct CsiCameraConfig {
    pub burst: CaptureBurst,
    pub tuning: Tuning,
    pub mode: CaptureMode,
    pub width: u32,
    pub height: u32,
    pub data_lanes: u8,
    pub lane_bit_rate_mbps: u32,
    /// `0=BGGR`, `1=GBRG`, `2=GRBG`, `3=RGGB`.
    pub bayer_order: u32,
    pub byte_swap_en: bool,
}

/// CSI bridge and DW-GDMA handshake knobs. [`Tuning::DEFAULT`] reproduces the
/// ESP-IDF `isp_dma` output channel, which is the reference for this path.
#[derive(Clone, Copy, Debug)]
pub struct Tuning {
    /// `CSI_BRG_DMA_BURST_LEN`, 64-bit words per bridge request.
    pub bridge_burst_len: u32,
    /// `CSI_BRG_CSI_BUF_AFULL_THRD`, words that trigger a request.
    pub afull_thrd: u32,
    /// `CSI_BRG_DMABLK_SIZE`, requests per bridge block.
    pub dmablk_size: u32,
    /// Re-latch the bridge request size per block instead of per frame.
    pub upd_by_blk: bool,
    /// Lower bound of the bridge pixel filter.
    pub data_type_min: u32,
    /// `CSI_BRG_HAS_HSYNC_E`, strip the line sync words the source sends.
    pub has_hsync: bool,
    /// `CSI_BRG_VADR_NUM_CHECK`, report a real row count mismatch.
    pub vadr_check: bool,
    /// Raw `SRC_MSIZE`/`DST_MSIZE` field, `n` meaning `2^(n-1)` items.
    pub gdma_msize: u32,
    /// `CTL1.IOC_BLKTFR`. ESP-IDF leaves it clear for contiguous transfers.
    pub ct1_ioc: bool,
    /// Program `SSTATAR0` with the bridge data port like ESP-IDF. Tests whether
    /// the peripheral status fetch interferes with the transfer.
    pub status_fetch: bool,
    /// Use the DMA engine as flow controller (`tt_fc = P2M_DMAC`, bridge bit 17
    /// clear) instead of the CSI bridge (`tt_fc = P2M_SRC`, bridge bit 17 set).
    pub dma_flow_ctrl: bool,
    /// Set `CSI_BRIG_CLK_EN` so the bridge register clock never gates.
    pub bridge_clk_on: bool,
}

impl Tuning {
    pub const DEFAULT: Self = Self {
        bridge_burst_len: 512,
        afull_thrd: 960,
        dmablk_size: 8191,
        upd_by_blk: false,
        data_type_min: 0x12,
        has_hsync: true,
        vadr_check: false,
        gdma_msize: 8,
        ct1_ioc: false,
        status_fetch: true,
        dma_flow_ctrl: false,
        bridge_clk_on: false,
    };
}

/// Number of 64-bit words per CSI bridge request. The bridge and DW-GDMA
/// must use matching burst sizes even when retrying after an overflow.
#[derive(Clone, Copy, Debug)]
pub enum CaptureBurst {
    /// ESP-IDF default for MIPI CSI.
    Normal,
    /// Smaller requests to drain the FIFO earlier.
    Short,
    /// 64 words for the small preview window.
    Preview,
}

impl CaptureBurst {
    /// Slien uses 512 words for native 1080p. Use shorter requests on retries.
    pub const fn for_capture(mode: CaptureMode, clock: SensorClock) -> Self {
        match (mode, clock) {
            (CaptureMode::Full | CaptureMode::Raw | CaptureMode::Portrait, SensorClock::Native) => {
                Self::Normal
            }
            (CaptureMode::Full | CaptureMode::Raw, SensorClock::Half) => Self::Short,
            _ => Self::Preview,
        }
    }

    /// Number of 64-bit words in one bridge request.
    pub const fn words(self) -> u32 {
        match self {
            Self::Normal => 512,
            Self::Short => 128,
            Self::Preview => 64,
        }
    }
}

impl CsiCameraConfig {
    pub const fn gc4023(mode: CaptureMode, burst: CaptureBurst, clock: SensorClock) -> Self {
        let (width, height) = mode.dimensions();
        Self {
            burst,
            tuning: Tuning::DEFAULT,
            mode,
            width: width as u32,
            height: height as u32,
            data_lanes: 2,
            lane_bit_rate_mbps: clock.lane_mbps(),
            bayer_order: 3, // COLOR_RAW_ELEMENT_ORDER_RGGB
            byte_swap_en: false,
        }
    }

    pub const fn with_tuning(mut self, tuning: Tuning) -> Self {
        self.tuning = tuning;
        self
    }

    // The CSI host always prefixes every line with hsync words, so the bridge
    // must strip them (`has_hsync_e`) and the ISP then sees plain lines.
    // The bridge uses actual dimensions and ISP uses dimensions minus one.
    fn bridge_frame(&self) -> u32 {
        let mut value = self.height | (self.width << 12);
        if self.tuning.has_hsync {
            value |= regs::CSI_BRG_FRAME_CFG_HAS_HSYNC_E;
        }
        if self.tuning.vadr_check {
            value |= regs::CSI_BRG_FRAME_CFG_VADR_NUM_CHECK;
        }
        value
    }

    fn isp_frame(&self) -> u32 {
        (self.height - 1) | ((self.width - 1) << 12) | ((self.bayer_order & 3) << 27)
    }
}

/// Errors reported by [`CsiCamera`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CsiCameraError {
    /// Unsupported resolution or lane rate parameter.
    InvalidConfig,
    /// Destination buffer address or length is unaligned or outside PSRAM/SRAM.
    InvalidBuffer,
    /// ISP source, gate or divider did not latch.
    ClockReadback { ctrl25: u32, ctrl26: u32 },
    /// DW-GDMA channel 2 reported a bus or descriptor error (`INTSTATUS0`).
    DmaError(u32),
    /// Channel 2 still owns the previous transfer.
    ChannelBusy,
    /// The new destination or cleared completion flags did not latch.
    ArmFailed {
        expected: u32,
        actual: u32,
        status: u32,
    },
}

/// CH2 registers sampled before clearing flags or programming the next buffer.
#[derive(Clone, Copy, Debug, Default)]
pub struct CaptureTransfer {
    /// Destination programmed at arm time.
    pub start: u32,
    /// Hardware destination address at the poll.
    pub dst: u32,
    /// Size of one frame in bytes.
    pub expected: u32,
    /// Raw CH2 interrupt flags.
    pub irq: u32,
    /// Channel ownership at the poll.
    pub enabled: bool,
    /// Completed block transfer count (64-bit words).
    pub beats: u32,
    /// Remaining FIFO data.
    pub fifo: u32,
}

impl CaptureTransfer {
    /// Destination register displacement, not a cumulative frame counter.
    pub fn moved(self) -> u32 {
        self.dst.wrapping_sub(self.start)
    }

    pub(super) fn complete(self) -> Result<bool, CsiCameraError> {
        const ERRORS: u32 = (0x3ff << 5) | (0x3f << 16) | (1 << 25) | (1 << 31);
        if self.irq & ERRORS != 0 {
            return Err(CsiCameraError::DmaError(self.irq));
        }
        // BLOCK_TFR_DONE can precede the final write. Never reprogram a live
        // channel. A disabled channel alone is not proof of a new transfer.
        Ok(!self.enabled && self.irq & 3 != 0 && self.fifo == 0)
    }

    pub(super) fn full_length(self) -> bool {
        // Some controllers expose a reloaded DAR after retirement. Accept
        // that only with a fresh DMA_TFR_DONE and an exact completed count.
        self.moved() == self.expected
            || (self.moved() == 0 && self.irq & 2 != 0 && self.beats == self.expected / 8)
    }
}

/// Live capture registers, sampled without disturbing the running transfer.
#[derive(Debug, Default)]
pub struct CaptureStatus {
    /// CSI bridge raw interrupts raised since the previous sample.
    pub bridge: u32,
    /// Words currently held in the CSI bridge buffer.
    pub fifo_depth: u32,
    /// Almost-full threshold the bridge uses to raise a DMA request.
    pub bridge_afull: u32,
    /// Bytes the capture DMA has written into the armed buffer.
    pub dst_delta: u32,
    /// ISP raw interrupts.
    pub isp: u32,
    /// Capture DMA interrupt status.
    pub dma: u32,
    /// Data left in the capture DMA channel FIFO.
    pub dma_fifo: u32,
    /// CSI-2 host interrupt summary.
    pub host: u32,
    /// Frame CRC error bitmap.
    pub frame_crc: u32,
    /// Payload CRC error bitmap.
    pub payload_crc: u32,
    /// DW-GDMA channel enable bitmap.
    pub channels: u32,
    /// Completed beats of the current DMA block.
    pub beats: u32,
}

/// Every register the capture path depends on, read back while it runs.
#[derive(Debug, Default)]
pub struct CaptureDump {
    /// Global DMA controller configuration and channel-enable bitmap.
    pub gdma_cfg0: u32,
    pub gdma_chen0: u32,
    /// Controller reset bit, expected to read back zero.
    pub gdma_reset0: u32,
    /// Combined per-channel interrupt status, bit `n` for channel `n + 1`.
    pub gdma_intstatus0: u32,
    /// Controller-wide slave interface and ECC errors.
    pub gdma_common_int: u32,
    /// Channel 2 address, size and descriptor registers.
    pub ch2_sar0: u32,
    pub ch2_dar0: u32,
    pub ch2_block_ts: u32,
    pub ch2_llp0: u32,
    pub ch2_ctl0: u32,
    pub ch2_ctl1: u32,
    pub ch2_cfg0: u32,
    pub ch2_cfg1: u32,
    /// Completed beats of the current block, and data left in the FIFO.
    pub ch2_status0: u32,
    pub ch2_status1: u32,
    /// Peripheral status the controller fetched from `SSTATAR0`/`DSTATAR0`.
    pub ch2_sstat: u32,
    pub ch2_dstat: u32,
    pub ch2_sstatar0: u32,
    pub ch2_dstatar0: u32,
    pub ch2_intstatus_enable0: u32,
    pub ch2_intsignal_enable0: u32,
    pub ch2_intstatus0: u32,
    pub ch2_intstatus1: u32,
    /// CSI bridge configuration as the hardware latched it.
    pub brg_clk_en: u32,
    pub brg_csi_en: u32,
    pub brg_dma_req_cfg: u32,
    pub brg_dma_req_interval: u32,
    pub brg_buf_flow_ctl: u32,
    pub brg_data_type_cfg: u32,
    pub brg_frame_cfg: u32,
    pub brg_dmablk_size: u32,
    pub brg_host_ctrl: u32,
    pub brg_host_cm_ctrl: u32,
    pub brg_int_ena: u32,
    /// CSI bridge interrupt flags, read and cleared by the dump.
    pub brg_int_raw: u32,
    /// ISP control, frame geometry, clock gate and interrupt state.
    pub isp_cntl: u32,
    pub isp_frame_cfg: u32,
    pub isp_clk_en: u32,
    pub isp_int_raw: u32,
    pub isp_int_ena: u32,
    /// ISP clock source selector, gate and divider registers.
    pub clk_ctrl25: u32,
    pub clk_ctrl26: u32,
}

/// Active MIPI CSI + ISP + DW-GDMA CH2 capture pipeline controller.
pub struct CsiCamera<'a> {
    periph: &'a Peripherals,
    transfer_qwords: u32,
    destination: core::cell::Cell<u32>,
    tuning: Tuning,
    isp_enable: bool,
}

impl<'a> CsiCamera<'a> {
    /// Initializes D-PHY, CSI Host, CSI Bridge, ISP (`RAW10 -> RGB565`), and DW-GDMA CH2.
    ///
    /// Caller should keep the sensor in standby (`LP-11`) until `start_stream` is called.
    pub fn init(periph: &'a Peripherals, cfg: &CsiCameraConfig) -> Result<Self, CsiCameraError> {
        let hs_freq_sel =
            hs_freq_sel_for_mbps(cfg.lane_bit_rate_mbps).ok_or(CsiCameraError::InvalidConfig)?;
        if cfg.data_lanes == 0
            || cfg.data_lanes > 2
            || !(1..=0xfff).contains(&cfg.width)
            || !(1..=0xfff).contains(&cfg.height)
        {
            return Err(CsiCameraError::InvalidConfig);
        }

        // Power MIPI D-PHY LDO_VO3 at 2500 mV (idempotent when DSI is already running).
        //打开电源
        periph.enable_ldo_vo3(2500);
        crate::uart::boot_trace(b"CSI: ldo\r\n");

        // Enable CSI Host, CSI Bridge, GDMA, and ISP clocks; pulse module resets.
        let clkrst = periph.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let clk0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL0_OFFSET,
            clk0 | regs::HP_SYS_CLKRST_GDMA_CPU_CLK_EN,
        );
        let clk1 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET,
            clk1 | regs::HP_SYS_CLKRST_GDMA_SYS_CLK_EN
                | regs::HP_SYS_CLKRST_CSI_BRG_SYS_CLK_EN
                | regs::HP_SYS_CLKRST_CSI_HOST_SYS_CLK_EN,
        );

        // CSI D-PHY clock source = PLL_F20M (0), toggle config clock reset.
        let ctrl03 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET)
            & !regs::HP_SYS_CLKRST_MIPI_CSI_DPHY_CLK_SRC_SEL_MASK;
        clkrst.write::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET, ctrl03);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET,
            ctrl03 | regs::HP_SYS_CLKRST_MIPI_CSI_DPHY_CFG_CLK_EN,
        );

        // Keep the shared DMA controller and the DSI channel configuration intact.
        let rst = clkrst.read::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET);
        let csi_isp_rst = regs::HP_SYS_CLKRST_RST_EN_CSI_HOST
            | regs::HP_SYS_CLKRST_RST_EN_CSI_BRG
            | regs::HP_SYS_CLKRST_RST_EN_ISP;
        clkrst.write::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET, rst | csi_isp_rst);
        clkrst.write::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET, rst & !csi_isp_rst);
        crate::uart::boot_trace(b"CSI: clocks\r\n");

        // Configure CSI D-PHY + Host.
        Self::init_csi_host_and_phy(periph, cfg.data_lanes, hs_freq_sel);
        crate::uart::boot_trace(b"CSI: phy\r\n");

        // Configure CSI Bridge (before enabling it).
        Self::init_csi_bridge(periph, cfg);
        crate::uart::boot_trace(b"CSI: bridge\r\n");

        // RAW10 in, either RGB565, one Bayer byte per pixel, or packed RAW10 out.
        let camera = Self {
            periph,
            transfer_qwords: (cfg.mode.frame_bytes() / 8) as u32,
            destination: core::cell::Cell::new(0),
            tuning: cfg.tuning,
            isp_enable: !matches!(cfg.mode, CaptureMode::Raw),
        };
        if let Err(error) = Self::init_isp(periph, cfg) {
            camera.stop();
            return Err(error);
        }
        crate::uart::boot_trace(b"CSI: isp\r\n");
        // Ensure DW-GDMA is enabled without resetting CH1, and configure CH2.
        Self::init_dw_gdma_ch2(periph, cfg.tuning);
        crate::uart::boot_trace(b"CSI: gdma\r\n");
        Ok(camera)
    }

    fn init_csi_host_and_phy(periph: &Peripherals, data_lanes: u8, hs_freq_sel: u8) {
        let host = periph.window(regs::CSI_HOST_BASE, regs::CSI_HOST_SIZE);

        // Hold PHY & host in reset/shutdown during D-PHY test register programming.
        host.write::<u32>(regs::CSI_HOST_PHY_SHUTDOWNZ_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_DPHY_RSTZ_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_CSI2_RESETN_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL1_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 1);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 0);

        // Program D-PHY HS frequency band in register 0x44 (`hs_freq_sel << 1`).
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL1_OFFSET, (1u32 << 16) | 0x44u32);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 1 << 1);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 0);
        host.write::<u32>(
            regs::CSI_HOST_PHY_TEST_CTRL1_OFFSET,
            ((hs_freq_sel as u32) << 1) & 0xff,
        );
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 1 << 1);
        host.write::<u32>(regs::CSI_HOST_PHY_TEST_CTRL0_OFFSET, 0);

        // Release D-PHY & CSI Host resets.
        host.write::<u32>(regs::CSI_HOST_PHY_SHUTDOWNZ_OFFSET, 1);
        host.write::<u32>(regs::CSI_HOST_DPHY_RSTZ_OFFSET, 1);
        host.write::<u32>(regs::CSI_HOST_CSI2_RESETN_OFFSET, 1);

        host.write::<u32>(regs::CSI_HOST_N_LANES_OFFSET, (data_lanes - 1) as u32);
        // Disable VCX (`vcx = 1` means disabled per `mipi_csi_host_ll_enable_virtual_channel_extension`).
        host.write::<u32>(regs::CSI_HOST_VC_EXTENSION_OFFSET, 1);
        host.write::<u32>(regs::CSI_HOST_SCRAMBLING_OFFSET, 0);
    }

    fn init_csi_bridge(periph: &Peripherals, cfg: &CsiCameraConfig) {
        let brg = periph.window(regs::CSI_BRG_BASE, regs::CSI_BRG_SIZE);
        let tuning = cfg.tuning;
        if tuning.bridge_clk_on {
            brg.write::<u32>(regs::CSI_BRG_CLK_EN_OFFSET, 1);
        }
        brg.write::<u32>(regs::CSI_BRG_CSI_EN_OFFSET, 0);
        brg.write::<u32>(regs::CSI_BRG_FRAME_CFG_OFFSET, cfg.bridge_frame());
        brg.write::<u32>(regs::CSI_BRG_BUF_FLOW_CTL_OFFSET, tuning.afull_thrd);
        brg.write::<u32>(
            regs::CSI_BRG_DATA_TYPE_CFG_OFFSET,
            tuning.data_type_min | (0x2fu32 << 8),
        );
        brg.write::<u32>(
            regs::CSI_BRG_ENDIAN_MODE_OFFSET,
            u32::from(cfg.byte_swap_en),
        );
        brg.write::<u32>(regs::CSI_BRG_DMABLK_SIZE_OFFSET, tuning.dmablk_size);
        // ESP-IDF keeps the bridge as flow controller (bit 17). Clearing it
        // hands flow control to the DMA engine instead.
        let mut req = tuning.bridge_burst_len;
        if !tuning.dma_flow_ctrl {
            req |= 1u32 << 17;
        }
        if tuning.upd_by_blk {
            req |= regs::CSI_BRG_DMA_CFG_UPD_BY_BLK;
        }
        brg.write::<u32>(regs::CSI_BRG_DMA_REQ_CFG_OFFSET, req);
        brg.write::<u32>(regs::CSI_BRG_INT_CLR_OFFSET, 0xffff_ffff);
        brg.write::<u32>(regs::CSI_BRG_HOST_CTRL_OFFSET, 0x3);
    }

    fn init_isp(periph: &Peripherals, cfg: &CsiCameraConfig) -> Result<(), CsiCameraError> {
        if matches!(cfg.mode, CaptureMode::Raw) {
            // ESP-IDF's CSI-only driver never touches the ISP. Its register bus
            // clock stays gated, so any access here would fault.
            return Ok(());
        }

        let clkrst = periph.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        // ESP-IDF `isp_ll_select_clk_source`: selector 0 = XTAL, 1 = PLL160,
        // 2 = PLL240. This is the value programmed by the Slien GC4023 driver.
        const PLL240: u32 = 2 << regs::HP_SYS_CLKRST_ISP_CLK_SRC_SEL_SHIFT;
        // Keep the 240 MHz reference ungated so the mux has a live source.
        let gate1 = regs::HP_SYS_CLKRST_REF_CLK_CTRL1_OFFSET;
        clkrst.write(
            gate1,
            clkrst.read::<u32>(gate1) | regs::HP_SYS_CLKRST_REF_240M_CLK_EN,
        );
        let ctrl26 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL26_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL26_OFFSET,
            ctrl26 & !regs::HP_SYS_CLKRST_ISP_CLK_DIV_NUM_MASK,
        );
        let ctrl25 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL25_OFFSET)
            & !regs::HP_SYS_CLKRST_ISP_CLK_SRC_SEL_MASK;
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL25_OFFSET,
            ctrl25 | PLL240 | regs::HP_SYS_CLKRST_ISP_CLK_EN,
        );

        let ctrl25 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL25_OFFSET);
        let ctrl26 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL26_OFFSET);
        let mask = regs::HP_SYS_CLKRST_ISP_CLK_SRC_SEL_MASK | regs::HP_SYS_CLKRST_ISP_CLK_EN;
        if ctrl25 & mask != PLL240 | regs::HP_SYS_CLKRST_ISP_CLK_EN
            || ctrl26 & regs::HP_SYS_CLKRST_ISP_CLK_DIV_NUM_MASK != 0
        {
            return Err(CsiCameraError::ClockReadback { ctrl25, ctrl26 });
        }

        // Clear control and mask interrupts (`isp_ll_init`).
        let isp = periph.window(regs::ISP_BASE, regs::ISP_SIZE);
        isp.write::<u32>(regs::ISP_CNTL_OFFSET, 0);
        isp.write::<u32>(regs::ISP_INT_CLR_OFFSET, 0xffff_ffff);
        isp.write::<u32>(regs::ISP_INT_ENA_OFFSET, 0);
        isp.write::<u32>(regs::ISP_CLK_EN_OFFSET, 1);

        // Configure frame size `(h - 1, v - 1)`, Bayer order RGGB (`3`), line sync flags.
        isp.write::<u32>(regs::ISP_FRAME_CFG_OFFSET, cfg.isp_frame());

        // 0x1ec84080 included GAMMA_XCOORD_ERR. Leave the optional
        // gamma and color blocks bypassed and clear setup-only events.
        isp.write::<u32>(regs::ISP_DEMOSAIC_GRAD_RATIO_OFFSET, 0);
        isp.write::<u32>(regs::ISP_SHADOW_REG_CTRL_OFFSET, 1u32 << 30);
        isp.write::<u32>(regs::ISP_INT_CLR_OFFSET, u32::MAX);
        let cntl = isp_control(cfg.mode);
        isp.write::<u32>(regs::ISP_CNTL_OFFSET, cntl);
        Ok(())
    }

    fn init_dw_gdma_ch2(periph: &Peripherals, _tuning: Tuning) {
        let dma = periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let cfg0 = dma.read::<u32>(regs::DW_GDMA_CFG0_OFFSET);
        if (cfg0 & regs::DW_GDMA_CFG0_DMAC_EN) == 0 {
            dma.write::<u32>(
                regs::DW_GDMA_CFG0_OFFSET,
                regs::DW_GDMA_CFG0_DMAC_EN | regs::DW_GDMA_CFG0_INT_EN,
            );
        }
        // Disable CH2; arm_buffer programs the full transfer on every arm,
        // matching `dw_gdma_channel_config_transfer` in ESP-IDF.
        dma.write::<u32>(regs::DW_GDMA_CHEN0_OFFSET, regs::DW_GDMA_CHEN0_CH2_EN_WE);
        dma.write::<u32>(regs::DW_GDMA_CH2_INTSTATUS_ENABLE0_OFFSET, 0xffff_ffff);
        dma.write::<u32>(regs::DW_GDMA_CH2_INTCLEAR0_OFFSET, 0xffff_ffff);
    }

    fn configure(&self, dma: &MmioRaw, dst_phys: u32) {
        let tuning = self.tuning;
        // Contiguous src & dst (`src_multblk_type = 0`, `dst_multblk_type = 0`).
        dma.write::<u32>(regs::DW_GDMA_CH2_CFG0_OFFSET, 0);
        // `tt_fc = 4` (P2M_SRC, bridge flow controller) or `2` (P2M_DMAC, DMA
        // flow controller), hardware handshakes on both ends, `src_per = 1`
        // (CSI), `ch_prior = 1`, OSR limit 5 on both sides.
        let tt_fc = if tuning.dma_flow_ctrl { 2u32 } else { 4u32 };
        let cfg1 = tt_fc | (1u32 << 7) | (1u32 << 17) | (4u32 << 23) | (4u32 << 27);
        dma.write::<u32>(regs::DW_GDMA_CH2_CFG1_OFFSET, cfg1);

        // `sms = 0` (CSI bridge), `dms = 1` (memory), `sinc = 1` (fixed), `dinc = 0` (incr),
        // `src_tr_width = 3` (64-bit), `dst_tr_width = 3` (64-bit).
        let msize = tuning.gdma_msize;
        let ctl0 =
            (1u32 << 2) | (1u32 << 4) | (3u32 << 8) | (3u32 << 11) | (msize << 14) | (msize << 18);
        dma.write::<u32>(regs::DW_GDMA_CH2_CTL0_OFFSET, ctl0);

        // `arlen_en = 1`, `arlen = 16`, `awlen_en = 1`, `awlen = 16`.
        // ESP-IDF never sets `ioc_blktfr` (bit 26) for contiguous transfers.
        let mut ctl1 = (1u32 << 6) | (16u32 << 7) | (1u32 << 15) | (16u32 << 16);
        if tuning.ct1_ioc {
            ctl1 |= 1u32 << 26;
        }
        dma.write::<u32>(regs::DW_GDMA_CH2_CTL1_OFFSET, ctl1);

        dma.write::<u32>(regs::DW_GDMA_CH2_SAR0_OFFSET, regs::MIPI_CSI_BRG_MEM_BASE);
        dma.write::<u32>(regs::DW_GDMA_CH2_SAR1_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET, dst_phys);
        dma.write::<u32>(regs::DW_GDMA_CH2_DAR1_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_BLOCK_TS0_OFFSET, self.transfer_qwords - 1);
        let sstatar = if tuning.status_fetch {
            regs::MIPI_CSI_BRG_MEM_BASE
        } else {
            0
        };
        dma.write::<u32>(regs::DW_GDMA_CH2_SSTATAR0_OFFSET, sstatar);
        dma.write::<u32>(regs::DW_GDMA_CH2_DSTATAR0_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_LLP0_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_LLP1_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_INTCLEAR0_OFFSET, 0xffff_ffff);
    }

    /// Enables ISP and MIPI CSI Bridge after arming the first destination buffer.
    pub fn start(&self, initial_dst_phys: usize) -> Result<(), CsiCameraError> {
        self.arm_buffer(initial_dst_phys)?;

        if self.isp_enable {
            let isp = self.periph.window(regs::ISP_BASE, regs::ISP_SIZE);
            let cntl = isp.read::<u32>(regs::ISP_CNTL_OFFSET);
            isp.write::<u32>(regs::ISP_CNTL_OFFSET, cntl | (1u32 << 1)); // ISP_EN
        }

        let brg = self.periph.window(regs::CSI_BRG_BASE, regs::CSI_BRG_SIZE);
        brg.write::<u32>(regs::CSI_BRG_CSI_EN_OFFSET, 1); // CSI_BRG_EN
        crate::uart::boot_trace(b"CSI: started\r\n");
        Ok(())
    }

    /// Arms DW-GDMA CH2 to write the next full frame into `dst_phys` (64-byte aligned PSRAM/SRAM).
    pub fn arm_buffer(&self, dst_phys: usize) -> Result<(), CsiCameraError> {
        if (dst_phys & (regs::CACHE_LINE_SIZE - 1)) != 0 {
            return Err(CsiCameraError::InvalidBuffer);
        }
        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        if dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & regs::DW_GDMA_CHEN0_CH2_EN != 0 {
            return Err(CsiCameraError::ChannelBusy);
        }
        self.configure(&dma, dst_phys as u32);
        fence(Ordering::SeqCst);
        let actual = dma.read::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET);
        let status = dma.read::<u32>(regs::DW_GDMA_CH2_INTSTATUS0_OFFSET);
        if actual != dst_phys as u32 || status & 3 != 0 {
            return Err(CsiCameraError::ArmFailed {
                expected: dst_phys as u32,
                actual,
                status,
            });
        }
        self.destination.set(dst_phys as u32);
        dma.write::<u32>(
            regs::DW_GDMA_CHEN0_OFFSET,
            regs::DW_GDMA_CHEN0_CH2_EN | regs::DW_GDMA_CHEN0_CH2_EN_WE,
        );
        Ok(())
    }

    /// Bytes the capture DMA has written into the armed buffer so far.
    pub fn progress(&self) -> u32 {
        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        dma.read::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET)
            .wrapping_sub(self.destination.get())
    }

    /// Samples the pipeline and clears the CSI bridge interrupts, so a repeated
    /// sample shows whether the bridge keeps discarding or stalls for good.
    pub fn status(&self) -> CaptureStatus {
        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let brg = self.periph.window(regs::CSI_BRG_BASE, regs::CSI_BRG_SIZE);
        let host = self.periph.window(regs::CSI_HOST_BASE, regs::CSI_HOST_SIZE);
        let flow = brg.read::<u32>(regs::CSI_BRG_BUF_FLOW_CTL_OFFSET);
        let bridge = brg.read::<u32>(regs::CSI_BRG_INT_RAW_OFFSET);
        brg.write::<u32>(regs::CSI_BRG_INT_CLR_OFFSET, 0xffff_ffff);
        let isp = if self.isp_enable {
            let isp = self.periph.window(regs::ISP_BASE, regs::ISP_SIZE);
            let raw = isp.read::<u32>(regs::ISP_INT_RAW_OFFSET);
            if raw != 0 {
                isp.write::<u32>(regs::ISP_INT_CLR_OFFSET, raw);
            }
            raw
        } else {
            0
        };
        CaptureStatus {
            bridge,
            fifo_depth: (flow >> 16) & 0x3fff,
            bridge_afull: flow & 0x3fff,
            dst_delta: self.progress(),
            isp,
            dma: dma.read::<u32>(regs::DW_GDMA_CH2_INTSTATUS0_OFFSET),
            dma_fifo: dma.read::<u32>(regs::DW_GDMA_CH2_STATUS1_OFFSET) & 0x7fff,
            host: host.read::<u32>(regs::CSI_HOST_INT_MAIN),
            frame_crc: host.read::<u32>(regs::CSI_HOST_FRAME_CRC),
            payload_crc: host.read::<u32>(regs::CSI_HOST_PAYLOAD_CRC),
            channels: dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET),
            beats: dma.read::<u32>(regs::DW_GDMA_CH2_STATUS0_OFFSET) & 0x003f_ffff,
        }
    }

    /// Address of the buffer the capture DMA is currently filling.
    pub fn destination_address(&self) -> usize {
        self.destination.get() as usize
    }

    /// Read back every register the capture path depends on, so a stall can be
    /// attributed to one stage. Bridge and ISP flags are cleared after reading.
    pub fn dump(&self) -> CaptureDump {
        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let brg = self.periph.window(regs::CSI_BRG_BASE, regs::CSI_BRG_SIZE);
        let clkrst = self
            .periph
            .window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let rd = |offset: usize| dma.read::<u32>(offset);
        let rb = |offset: usize| brg.read::<u32>(offset);
        let brg_int_raw = rb(regs::CSI_BRG_INT_RAW_OFFSET);
        brg.write::<u32>(regs::CSI_BRG_INT_CLR_OFFSET, 0xffff_ffff);
        let isp = self
            .isp_enable
            .then(|| self.periph.window(regs::ISP_BASE, regs::ISP_SIZE));
        let isp_int_raw = match isp {
            Some(ref isp) => isp.read::<u32>(regs::ISP_INT_RAW_OFFSET),
            None => 0,
        };
        if let Some(ref isp) = isp {
            if isp_int_raw != 0 {
                isp.write::<u32>(regs::ISP_INT_CLR_OFFSET, isp_int_raw);
            }
        }
        let ri = |offset: usize| match isp {
            Some(ref isp) => isp.read::<u32>(offset),
            None => 0,
        };
        CaptureDump {
            gdma_reset0: rd(regs::DW_GDMA_RESET0_OFFSET),
            gdma_cfg0: rd(regs::DW_GDMA_CFG0_OFFSET),
            gdma_chen0: rd(regs::DW_GDMA_CHEN0_OFFSET),
            gdma_intstatus0: rd(regs::DW_GDMA_INTSTATUS0_OFFSET),
            gdma_common_int: rd(regs::DW_GDMA_COMMONREG_INTSTATUS0_OFFSET),
            ch2_sar0: rd(regs::DW_GDMA_CH2_SAR0_OFFSET),
            ch2_dar0: rd(regs::DW_GDMA_CH2_DAR0_OFFSET),
            ch2_block_ts: rd(regs::DW_GDMA_CH2_BLOCK_TS0_OFFSET),
            ch2_llp0: rd(regs::DW_GDMA_CH2_LLP0_OFFSET),
            ch2_ctl0: rd(regs::DW_GDMA_CH2_CTL0_OFFSET),
            ch2_ctl1: rd(regs::DW_GDMA_CH2_CTL1_OFFSET),
            ch2_cfg0: rd(regs::DW_GDMA_CH2_CFG0_OFFSET),
            ch2_cfg1: rd(regs::DW_GDMA_CH2_CFG1_OFFSET),
            ch2_status0: rd(regs::DW_GDMA_CH2_STATUS0_OFFSET),
            ch2_status1: rd(regs::DW_GDMA_CH2_STATUS1_OFFSET),
            ch2_sstat: rd(regs::DW_GDMA_CH2_SSTAT0_OFFSET),
            ch2_dstat: rd(regs::DW_GDMA_CH2_DSTAT0_OFFSET),
            ch2_sstatar0: rd(regs::DW_GDMA_CH2_SSTATAR0_OFFSET),
            ch2_dstatar0: rd(regs::DW_GDMA_CH2_DSTATAR0_OFFSET),
            ch2_intstatus_enable0: rd(regs::DW_GDMA_CH2_INTSTATUS_ENABLE0_OFFSET),
            ch2_intsignal_enable0: rd(regs::DW_GDMA_CH2_INTSIGNAL_ENABLE0_OFFSET),
            ch2_intstatus0: rd(regs::DW_GDMA_CH2_INTSTATUS0_OFFSET),
            ch2_intstatus1: rd(regs::DW_GDMA_CH2_INTSTATUS1_OFFSET),
            brg_clk_en: rb(regs::CSI_BRG_CLK_EN_OFFSET),
            brg_csi_en: rb(regs::CSI_BRG_CSI_EN_OFFSET),
            brg_dma_req_cfg: rb(regs::CSI_BRG_DMA_REQ_CFG_OFFSET),
            brg_dma_req_interval: rb(regs::CSI_BRG_DMA_REQ_INTERVAL_OFFSET),
            brg_buf_flow_ctl: rb(regs::CSI_BRG_BUF_FLOW_CTL_OFFSET),
            brg_data_type_cfg: rb(regs::CSI_BRG_DATA_TYPE_CFG_OFFSET),
            brg_frame_cfg: rb(regs::CSI_BRG_FRAME_CFG_OFFSET),
            brg_dmablk_size: rb(regs::CSI_BRG_DMABLK_SIZE_OFFSET),
            brg_host_ctrl: rb(regs::CSI_BRG_HOST_CTRL_OFFSET),
            brg_host_cm_ctrl: rb(regs::CSI_BRG_HOST_CM_CTRL_OFFSET),
            brg_int_ena: rb(regs::CSI_BRG_INT_ENA_OFFSET),
            brg_int_raw,
            isp_cntl: ri(regs::ISP_CNTL_OFFSET),
            isp_frame_cfg: ri(regs::ISP_FRAME_CFG_OFFSET),
            isp_clk_en: ri(regs::ISP_CLK_EN_OFFSET),
            isp_int_raw,
            isp_int_ena: ri(regs::ISP_INT_ENA_OFFSET),
            clk_ctrl25: clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL25_OFFSET),
            clk_ctrl26: clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL26_OFFSET),
        }
    }

    /// Read the enable bit first. If retirement races with this read, the
    /// next poll observes it. Only configure() acknowledges the old flags.
    pub(super) fn transfer(&self) -> CaptureTransfer {
        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let enabled = dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & regs::DW_GDMA_CHEN0_CH2_EN != 0;
        CaptureTransfer {
            start: self.destination.get(),
            dst: dma.read::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET),
            expected: self.transfer_qwords * 8,
            irq: dma.read::<u32>(regs::DW_GDMA_CH2_INTSTATUS0_OFFSET),
            enabled,
            beats: dma.read::<u32>(regs::DW_GDMA_CH2_STATUS0_OFFSET) & 0x003f_ffff,
            fifo: dma.read::<u32>(regs::DW_GDMA_CH2_STATUS1_OFFSET) & 0x7fff,
        }
    }

    /// Snapshot before stopping capture, since stop clears hardware evidence.
    pub(super) fn timeout(&self) -> super::Error {
        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let brg = self.periph.window(regs::CSI_BRG_BASE, regs::CSI_BRG_SIZE);
        let host = self.periph.window(regs::CSI_HOST_BASE, regs::CSI_HOST_SIZE);
        // The raw path leaves the ISP register bus gated, so reading it faults.
        let isp = self
            .isp_enable
            .then(|| self.periph.window(regs::ISP_BASE, regs::ISP_SIZE));
        let isp_read = |offset: usize| match isp {
            Some(ref isp) => isp.read::<u32>(offset),
            None => 0,
        };
        let dst = dma.read::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET);
        let flow = brg.read::<u32>(regs::CSI_BRG_BUF_FLOW_CTL_OFFSET);
        super::Error::FrameTimeout {
            host: host.read::<u32>(regs::CSI_HOST_INT_MAIN),
            phy_fatal: host.read::<u32>(regs::CSI_HOST_PHY_FATAL),
            packet_fatal: host.read::<u32>(regs::CSI_HOST_PKT_FATAL),
            frame_crc: host.read::<u32>(regs::CSI_HOST_FRAME_CRC),
            payload_crc: host.read::<u32>(regs::CSI_HOST_PAYLOAD_CRC),
            bridge_frame: brg.read::<u32>(regs::CSI_BRG_FRAME_CFG_OFFSET),
            isp_frame: isp_read(regs::ISP_FRAME_CFG_OFFSET),
            fifo_depth: (flow >> 16) & 0x3fff,
            bridge_afull: flow & 0x3fff,
            bridge_req: brg.read::<u32>(regs::CSI_BRG_DMA_REQ_CFG_OFFSET),
            isp_cntl: isp_read(regs::ISP_CNTL_OFFSET),
            isp_clk: isp_read(regs::ISP_CLK_EN_OFFSET),
            dst_delta: dst.wrapping_sub(self.destination.get()),
            bridge: brg.read::<u32>(regs::CSI_BRG_INT_RAW_OFFSET),
            isp: isp_read(regs::ISP_INT_RAW_OFFSET),
            channels: dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET),
            dma: dma.read::<u32>(regs::DW_GDMA_CH2_INTSTATUS0_OFFSET),
            dma_fifo: dma.read::<u32>(regs::DW_GDMA_CH2_STATUS1_OFFSET) & 0x7fff,
            beats: dma.read::<u32>(regs::DW_GDMA_CH2_STATUS0_OFFSET) & 0x003f_ffff,
            dma_src: dma.read::<u32>(regs::DW_GDMA_CH2_SAR0_OFFSET),
            dma_block: dma.read::<u32>(regs::DW_GDMA_CH2_BLOCK_TS0_OFFSET),
            dma_cfg1: dma.read::<u32>(regs::DW_GDMA_CH2_CFG1_OFFSET),
            dma_ctl0: dma.read::<u32>(regs::DW_GDMA_CH2_CTL0_OFFSET),
            dst,
        }
    }

    /// Stops CSI Bridge, DW-GDMA CH2, ISP, and CSI peripheral clocks cleanly without affecting DSI.
    pub fn stop(&self) {
        let brg = self.periph.window(regs::CSI_BRG_BASE, regs::CSI_BRG_SIZE);
        brg.write::<u32>(regs::CSI_BRG_CSI_EN_OFFSET, 0);
        brg.write::<u32>(regs::CSI_BRG_HOST_CTRL_OFFSET, 0);

        let dma = self.periph.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        if (dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & regs::DW_GDMA_CHEN0_CH2_EN) != 0 {
            dma.write::<u32>(
                regs::DW_GDMA_CHEN1_OFFSET,
                regs::DW_GDMA_CHEN1_CH2_ABORT | regs::DW_GDMA_CHEN1_CH2_ABORT_WE,
            );
            for _ in 0..50_000 {
                if (dma.read::<u32>(regs::DW_GDMA_CHEN1_OFFSET) & regs::DW_GDMA_CHEN1_CH2_ABORT)
                    == 0
                    && (dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & regs::DW_GDMA_CHEN0_CH2_EN)
                        == 0
                {
                    break;
                }
                core::hint::spin_loop();
            }
            dma.write::<u32>(regs::DW_GDMA_CHEN0_OFFSET, regs::DW_GDMA_CHEN0_CH2_EN_WE);
        }
        dma.write::<u32>(regs::DW_GDMA_CH2_INTCLEAR0_OFFSET, 0xffff_ffff);

        if self.isp_enable {
            let isp = self.periph.window(regs::ISP_BASE, regs::ISP_SIZE);
            isp.write::<u32>(regs::ISP_CNTL_OFFSET, 0);
            isp.write::<u32>(regs::ISP_CLK_EN_OFFSET, 0);
        }

        let host = self.periph.window(regs::CSI_HOST_BASE, regs::CSI_HOST_SIZE);
        host.write::<u32>(regs::CSI_HOST_CSI2_RESETN_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_DPHY_RSTZ_OFFSET, 0);
        host.write::<u32>(regs::CSI_HOST_PHY_SHUTDOWNZ_OFFSET, 0);

        let clkrst = self
            .periph
            .window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let clk1 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_SOC_CLK_CTRL1_OFFSET,
            clk1 & !(regs::HP_SYS_CLKRST_CSI_BRG_SYS_CLK_EN
                | regs::HP_SYS_CLKRST_CSI_HOST_SYS_CLK_EN),
        );
        let ctrl25 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL25_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL25_OFFSET,
            ctrl25 & !regs::HP_SYS_CLKRST_ISP_CLK_EN,
        );
        let ctrl03 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET);
        clkrst.write::<u32>(
            regs::HP_SYS_CLKRST_PERI_CLK_CTRL03_OFFSET,
            ctrl03 & !regs::HP_SYS_CLKRST_MIPI_CSI_DPHY_CFG_CLK_EN,
        );
    }
}
const fn isp_control(mode: CaptureMode) -> u32 {
    // CSI input, RAW10. RAW8 output type is zero and needs no demosaic.
    let input = 1 | (1 << 25);
    match mode {
        // The ISP stays in reset so the CSI host reaches the bridge directly.
        CaptureMode::Raw => 0,
        CaptureMode::Bayer => input,
        // Demosaic, RGB to YUV and back, RGB565 output.
        CaptureMode::Full | CaptureMode::Preview | CaptureMode::Portrait => {
            input | (1 << 6) | (1 << 10) | (1 << 13) | (4 << 29)
        }
    }
}

const fn hs_freq_sel_for_mbps(mbps: u32) -> Option<u8> {
    match mbps {
        80..=89 => Some(0x00),
        90..=99 => Some(0x10),
        100..=109 => Some(0x20),
        110..=119 => Some(0x30),
        120..=129 => Some(0x01),
        130..=139 => Some(0x11),
        140..=149 => Some(0x21),
        150..=159 => Some(0x31),
        160..=169 => Some(0x02),
        170..=179 => Some(0x12),
        180..=199 => Some(0x22),
        200..=219 => Some(0x32),
        220..=239 => Some(0x03),
        240..=249 => Some(0x13),
        250..=269 => Some(0x23),
        270..=299 => Some(0x33),
        300..=329 => Some(0x04),
        330..=359 => Some(0x14),
        360..=399 => Some(0x24),
        400..=449 => Some(0x34),
        450..=499 => Some(0x05),
        500..=549 => Some(0x15),
        550..=599 => Some(0x07),
        600..=649 => Some(0x17),
        650..=699 => Some(0x08),
        700..=749 => Some(0x18),
        750..=799 => Some(0x09),
        800..=849 => Some(0x19),
        850..=899 => Some(0x29),
        900..=949 => Some(0x39),
        950..=999 => Some(0x0a),
        1000..=1049 => Some(0x1a),
        1050..=1099 => Some(0x2a),
        1100..=1149 => Some(0x3a),
        1150..=1199 => Some(0x0b),
        1200..=1249 => Some(0x1b),
        1250..=1299 => Some(0x2b),
        1300..=1349 => Some(0x3b),
        1350..=1399 => Some(0x0c),
        1400..=1449 => Some(0x1c),
        1450..=1499 => Some(0x2c),
        1500..=1549 => Some(0x3c),
        _ => None,
    }
}

// CSI_BRIG_INT_RAW: an incomplete frame can be discarded without an
// asynchronous FIFO overflow. DMA_CFG_HAS_UPDATED (bit 5) alone is normal.
pub(super) const fn frame_dropped(bridge: u32) -> bool {
    const DISCARD: u32 = 1 << 2;
    const BUF_OVERRUN: u32 = 1 << 3;
    const ASYNC_FIFO_OVF: u32 = 1 << 4;
    bridge & (DISCARD | BUF_OVERRUN | ASYNC_FIFO_OVF) != 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capture_burst_matches_bridge() {
        assert_eq!(CaptureBurst::Normal.words(), 512);
        assert_eq!(CaptureBurst::Short.words(), 128);
        assert_eq!(CaptureBurst::Preview.words(), 64);
        assert_eq!(
            CaptureMode::Full.frame_bytes() % (CaptureBurst::Short.words() as usize * 8),
            0
        );
    }

    #[test]
    fn matched_sensor_isp_dma_sizes() {
        for (mode, bytes) in [
            (CaptureMode::Full, 4147200),
            (CaptureMode::Portrait, 860160),
            (CaptureMode::Preview, 460800),
            (CaptureMode::Bayer, 230400),
        ] {
            assert_eq!(mode.frame_bytes(), bytes);
            assert_eq!(bytes % (8 * CaptureBurst::Preview.words() as usize), 0);
            let cfg = CsiCameraConfig::gc4023(mode, CaptureBurst::Short, SensorClock::Native);
            let (w, h) = mode.dimensions();
            assert_eq!(
                cfg.bridge_frame(),
                u32::from(w) << 12 | u32::from(h) | (1 << 24)
            );
            assert_eq!(cfg.isp_frame() >> 29, 0);
            let ctrl = isp_control(mode);
            assert_eq!(ctrl & (1 << 9), 0);
            assert_eq!((ctrl >> 25) & 3, 1);
            assert_eq!(ctrl >> 29, if mode == CaptureMode::Bayer { 0 } else { 4 });
        }
    }

    #[test]
    fn bridge_frame_loss_is_independent_of_config_update() {
        assert!(!frame_dropped(0));
        assert!(!frame_dropped(0x20));
        for flags in [0x24, 0x08, 0x10] {
            assert!(frame_dropped(flags));
        }
    }

    #[test]
    fn single_block_completion() {
        let mut t = CaptureTransfer {
            start: 0x49700000,
            dst: 0x49700400,
            expected: 1024,
            enabled: true,
            irq: 1,
            ..Default::default()
        };
        assert_eq!(t.complete(), Ok(false));
        t.irq = 2;
        assert_eq!(t.complete(), Ok(false));
        t.enabled = false;
        t.fifo = 1;
        assert_eq!(t.complete(), Ok(false));
        t.fifo = 0;
        assert_eq!(t.complete(), Ok(true));
        assert!(t.full_length());
        t.dst -= 8;
        t.beats = 128;
        assert!(!t.full_length());
        t.dst = t.start;
        assert!(t.full_length());
        t.irq = 0;
        assert_eq!(t.complete(), Ok(false));
        t.irq = 0x21;
        assert_eq!(t.complete(), Err(CsiCameraError::DmaError(0x21)));
    }
}
