//! Foreground GC4023 camera preview on the ESPP4-A ST7102 panel.

use core::{
    ptr::{NonNull, without_provenance_mut},
    sync::atomic::{AtomicBool, Ordering},
};

use mmio_api::MmioRaw;

use self::{
    gc4023::{Gc4023, Gc4023Error},
    lp_i2c::LpI2cMaster,
    mipi_csi::{CsiCamera, CsiCameraConfig},
    mipi_dsi::ST7102_480X854_CONFIG as PANEL,
};
use crate::{cache, clic, psram};

mod clk;
mod gc4023;
mod gpio;
mod lp_i2c;
mod mipi_csi;
mod mipi_dsi;
mod regs;
mod scale;
pub mod terminal;

pub use gc4023::Gc4023Info;
pub use lp_i2c::LpI2cError;
pub use mipi_csi::{
    CaptureBurst, CaptureDump, CaptureMode, CaptureStatus, CaptureTransfer, SensorClock, Tuning,
};
pub use mipi_dsi::PanelProbe;

// Keep the RAMFS partition and LCD address stable across retries.
const FRAME: usize = CaptureMode::Full.frame_bytes();

const DISPLAY: usize = PANEL.width as usize * PANEL.height as usize * 2;
const PORTRAIT_BYTES: usize = CaptureMode::Portrait.frame_bytes();
const PORTRAIT_OFFSET: usize = (PORTRAIT_BYTES - DISPLAY) / 2;
const _: () = {
    assert!(CaptureMode::Portrait.dimensions().0 as u32 == PANEL.width);
    assert!(PORTRAIT_BYTES <= FRAME && PORTRAIT_BYTES.is_multiple_of(4096));
    assert!(PORTRAIT_OFFSET.is_multiple_of(PANEL.width as usize * 2));
    assert!(PORTRAIT_OFFSET.is_multiple_of(64));
    assert!(PORTRAIT_OFFSET + DISPLAY <= PORTRAIT_BYTES);
};
pub(super) const RESERVED: usize = 9 * 1024 * 1024;
const _: () = {
    assert!(FRAME * 2 + DISPLAY <= RESERVED);
    assert!(FRAME.is_multiple_of(cache::PSRAM_CACHE_ALIGNMENT));
    assert!(DISPLAY.is_multiple_of(cache::PSRAM_CACHE_ALIGNMENT));
    assert!(
        CaptureMode::Preview
            .frame_bytes()
            .is_multiple_of(cache::PSRAM_CACHE_ALIGNMENT)
    );
    assert!(
        CaptureMode::Bayer
            .frame_bytes()
            .is_multiple_of(cache::PSRAM_CACHE_ALIGNMENT)
    );
    assert!(
        CaptureMode::Raw
            .frame_bytes()
            .is_multiple_of(cache::PSRAM_CACHE_ALIGNMENT)
    );
    assert!(CaptureMode::Raw.frame_bytes() <= FRAME);
};
const XCLK: u8 = 21;
const RESET: u8 = 11;
static BUSY: AtomicBool = AtomicBool::new(false);
static HW: Peripherals = Peripherals;

struct Peripherals;

impl Peripherals {
    fn window(&self, base: usize, size: usize) -> MmioRaw {
        // SAFETY: Only private board drivers supply these fixed identity-mapped
        // ESP32-P4 MMIO windows. The session owns the camera and display.
        unsafe {
            MmioRaw::new(
                base.into(),
                NonNull::new(without_provenance_mut(base)).unwrap(),
                size,
            )
        }
    }
}

/// Stage and hardware status of a failed preview.
#[derive(Debug)]
pub enum Error {
    /// Another session owns the MIPI hardware.
    Busy,
    /// External memory failed calibration or mapping.
    Psram(crate::PsramError),
    /// The bank is too small to partition safely.
    Capacity,
    /// Cache maintenance did not finish.
    CacheTimeout,
    /// Display initialization failed.
    Panel(mipi_dsi::DsiError),
    /// Sensor communication or identification failed.
    Sensor(Gc4023Error),
    /// CSI, ISP or capture DMA failed.
    Capture(mipi_csi::CsiCameraError),
    /// Display copy failed or did not retire within its deadline.
    DisplayCopy { irq: u32, channels: u32, dst: u32 },
    /// No completed frame in three seconds. Register values precede teardown.
    FrameTimeout {
        /// CSI-2 host summary before reading the detailed status.
        host: u32,
        /// PHY synchronization errors.
        phy_fatal: u32,
        /// Packet header errors.
        packet_fatal: u32,
        /// Frame CRC error bitmap.
        frame_crc: u32,
        /// Payload CRC error bitmap.
        payload_crc: u32,
        /// CSI bridge dimensions and line synchronization at timeout.
        bridge_frame: u32,
        /// ISP dimensions, Bayer order and line synchronization at timeout.
        isp_frame: u32,
        /// Remaining data in the CSI bridge buffer.
        fifo_depth: u32,
        /// Almost-full threshold the bridge uses to raise a DMA request.
        bridge_afull: u32,
        /// Bridge DMA burst length and flow controller selection.
        bridge_req: u32,
        /// ISP control word, including the enabled pipeline stages.
        isp_cntl: u32,
        /// ISP clock gate register, including the per-stage force-on bits.
        isp_clk: u32,
        /// Movement of the destination register in bytes since the last arm.
        dst_delta: u32,
        /// CSI bridge interrupt flags.
        bridge: u32,
        /// ISP interrupt flags.
        isp: u32,
        /// DW-GDMA channel enable bitmap.
        channels: u32,
        /// Capture DMA interrupt status.
        dma: u32,
        /// Data remaining in the DMA channel FIFO, separate from the CSI buffer.
        dma_fifo: u32,
        /// Size of the last completed CH2 block in 64-bit transfers.
        beats: u32,
        /// CH2 source address, expected to be the CSI bridge data port.
        dma_src: u32,
        /// CH2 block size minus one, in 64-bit transfers.
        dma_block: u32,
        /// CH2 transfer type, handshake peripheral and outstanding limits.
        dma_cfg1: u32,
        /// CH2 master ports, address modes, widths and burst sizes.
        dma_ctl0: u32,
        /// Current DMA destination.
        dst: u32,
    },
}

impl Error {
    /// Whether trying another sensor timing or output format can help.
    pub fn can_retry_capture(&self, clock: SensorClock) -> bool {
        match self {
            Self::FrameTimeout { bridge, .. } => {
                clock == SensorClock::Half || mipi_csi::frame_dropped(*bridge)
            }
            // A sensor that cannot lock at 12 MHz may still run at 24 MHz.
            Self::Sensor(_) => clock == SensorClock::Half,
            _ => false,
        }
    }
}

/// Snapshot of display scanout, independent of the CSI capture channel.
#[derive(Debug)]
pub struct PanelStatus {
    /// First byte of the reserved RGB565 display surface.
    pub framebuffer: usize,
    /// DCS registers the panel answered during bring-up.
    pub probe: PanelProbe,
    /// DSI bridge raw interrupts, including underrun and vertical sync.
    pub bridge: u32,
    /// DSI bridge interrupt status after masking.
    pub bridge_status: u32,
    /// Words currently held in the DSI bridge raw buffer.
    pub depth: u32,
    /// Bridge pixel type register, `raw_type` in bits 0-3 and `dpi_type` in 7-10.
    pub pixel_type: u32,
    /// Bridge per-frame 64-bit word count and its reload bits.
    pub raw_num: u32,
    /// Bridge DPI misc config, `dpi_en` in bit 0.
    pub misc: u32,
    /// Pixel value the bridge substitutes whenever its FIFO underruns.
    pub underrun_data: u32,
    /// Whether channel 1 is still scanning out the framebuffer.
    pub enabled: bool,
    /// Live channel 1 source address.
    pub source: u32,
    /// Size of the last completed CH1 block in 64-bit transfers.
    pub beats: u32,
    /// Data left in the CH1 FIFO.
    pub fifo: u32,
    /// Channel 1 interrupt status, sampled without clearing it.
    pub dma: u32,
    /// DSI Host D-PHY status, PLL lock in bit 0 and lane stop states above.
    pub host_phy: u32,
    /// DSI Host interrupt status 0.
    pub host_int0: u32,
    /// DSI Host interrupt status 1.
    pub host_int1: u32,
    /// First four framebuffer pixels read back through the PSRAM cache.
    pub pixels: [u16; 4],
}

/// One poll's capture evidence. Hashes are valid only on successful delivery.
#[derive(Debug, Default)]
pub struct FrameReport {
    /// CH2 state before any re-arm.
    pub transfer: CaptureTransfer,
    /// Zero for A and one for B.
    pub slot: usize,
    /// Number of incomplete transfers discarded during this session.
    pub dropped: u32,
    /// Completion flags observed while CH2 was still enabled.
    pub early: u32,
    /// Milliseconds from the previous delivery to this poll.
    pub elapsed_ms: u32,
    /// Top, middle and bottom samples from the completed capture.
    pub input: [u32; 3],
    /// LCD surface samples after conversion but before writeback.
    pub rendered: [u32; 3],
    /// Same LCD samples after writeback and invalidation.
    pub output: [u32; 3],
    /// Time spent processing a frame, including waiting for a display DMA copy.
    pub process_ms: u32,
}

// DW-GDMA channel 3 is dedicated to memory-to-memory copies while this
// session owns the controller. CH1 and CH2 have priority over the copy.
mod display_copy {
    use super::{DISPLAY, Error, HW, cache, regs};
    const EN: u32 = 1 << 2;
    const WE: u32 = 1 << 10;
    const SAR: usize = 0x300;
    const DAR: usize = 0x308;
    const BLOCK_TS: usize = 0x310;
    const CTL0: usize = 0x318;
    const CTL1: usize = 0x31c;
    const CFG0: usize = 0x320;
    const CFG1: usize = 0x324;
    const IRQ_ENABLE: usize = 0x380;
    const IRQ: usize = 0x388;
    const CLEAR: usize = 0x398;
    const DONE: u32 = 1 << 1;
    const ERRORS: u32 = (0x3ff << 5) | (0x3f << 16) | (1 << 25) | (1 << 31);

    pub(super) fn start(src: usize, dst: usize) -> Result<(), Error> {
        let dma = HW.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let channels = dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET);
        if channels & EN != 0 {
            return Err(Error::DisplayCopy {
                irq: dma.read::<u32>(IRQ),
                channels,
                dst: dma.read::<u32>(DAR),
            });
        }
        // Both endpoints are on the memory port. Increment 64-bit addresses
        // with modest bursts so scanout and the CSI FIFO can make progress.
        dma.write::<u32>(CFG0, 0);
        dma.write::<u32>(CFG1, (1 << 3) | (1 << 4) | (1 << 23) | (1 << 27));
        dma.write::<u32>(
            CTL0,
            1 | (1 << 2) | (3 << 8) | (3 << 11) | (2 << 14) | (2 << 18),
        );
        dma.write::<u32>(CTL1, 0);
        dma.write::<u32>(SAR, src as u32);
        dma.write::<u32>(SAR + 4, 0);
        dma.write::<u32>(DAR, dst as u32);
        dma.write::<u32>(DAR + 4, 0);
        dma.write::<u32>(BLOCK_TS, (DISPLAY / 8 - 1) as u32);
        dma.write::<u32>(IRQ_ENABLE, u32::MAX);
        dma.write::<u32>(CLEAR, u32::MAX);
        cache::fence();
        dma.write::<u32>(regs::DW_GDMA_CHEN0_OFFSET, WE | EN);
        Ok(())
    }

    pub(super) fn finished(dst: usize, expired: bool) -> Result<bool, Error> {
        let dma = HW.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let channels = dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET);
        let irq = dma.read::<u32>(IRQ);
        let end = dma.read::<u32>(DAR);
        if irq & ERRORS == 0 {
            if channels & EN == 0 && irq & DONE != 0 {
                if end == (dst + DISPLAY) as u32 {
                    cache::fence();
                    return Ok(true);
                }
            } else if !expired {
                return Ok(false);
            }
        }
        Err(Error::DisplayCopy {
            irq,
            channels,
            dst: end,
        })
    }

    pub(super) fn stop() {
        let dma = HW.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        if dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & EN == 0 {
            return;
        }
        // CHEN1 uses the same channel and write-enable bit positions for abort.
        dma.write::<u32>(regs::DW_GDMA_CHEN1_OFFSET, WE | EN);
        for _ in 0..50_000 {
            if dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & EN == 0 {
                return;
            }
            core::hint::spin_loop();
        }
        // Do not release a live source to a later session. The whole DMA
        // controller belongs to this preview and is reset again at panel init.
        dma.write::<u32>(regs::DW_GDMA_RESET0_OFFSET, regs::DW_GDMA_RESET0_DMAC_RST);
        cache::fence();
    }
}

/// Exclusive preview session. Dropping it also unwinds partial startup.
pub struct Preview {
    panel: bool,
    scanout: bool,
    xclk: bool,
    bus: Option<LpI2cMaster<'static>>,
    capture: Option<CsiCamera<'static>>,
    base: usize,
    active: usize,
    mode: CaptureMode,
    last_frame: u64,
    copy_started: Option<u64>,
    report: FrameReport,
    probe: PanelProbe,
}

impl Preview {
    /// Configure the panel before arming capture on the shared DMA controller.
    pub fn start() -> Result<Self, Error> {
        Self::start_mode(CaptureMode::Full)
    }

    /// Start a fresh session with matched CSI bridge and DMA burst sizes.
    pub fn start_with_burst(burst: CaptureBurst) -> Result<Self, Error> {
        Self::open(
            CaptureMode::Full,
            burst,
            SensorClock::Native,
            Tuning::DEFAULT,
        )
    }

    /// Select a sensor window, ISP path and matching CSI/DMA burst.
    pub fn start_mode(mode: CaptureMode) -> Result<Self, Error> {
        Self::start_with_clock(mode, SensorClock::Native)
    }

    /// Start a new session with a matching XCLK and CSI lane-rate selection.
    pub fn start_with_clock(mode: CaptureMode, clock: SensorClock) -> Result<Self, Error> {
        Self::start_tuned(mode, clock, Tuning::DEFAULT)
    }

    /// Start a new session with explicit CSI bridge and DW-GDMA handshake knobs.
    pub fn start_tuned(
        mode: CaptureMode,
        clock: SensorClock,
        tuning: Tuning,
    ) -> Result<Self, Error> {
        let burst = CaptureBurst::for_capture(mode, clock);
        Self::open(mode, burst, clock, tuning)
    }
    // 初始化部分，会初始化摄像头和屏幕
    fn open(
        mode: CaptureMode,
        burst: CaptureBurst,
        clock: SensorClock,
        tuning: Tuning,
    ) -> Result<Self, Error> {
        let mut session = Self::prepare_panel()?; //获取PSRAM地址，初始化ST7102,配置DMA CH1.
        session.mode = mode;
        let base = session.base;
        crate::uart::boot_trace(b"camera: sync buffers\r\n");
        // 清理缓存
        for addr in [base, base + FRAME] {
            sync(addr, mode.frame_bytes(), true)?; //清理采集缓冲区CACHE
        }
        crate::uart::boot_trace(b"camera: xclk\r\n");
        if mode == CaptureMode::Portrait {
            // Flush any CPU writes left by color bars or an earlier session.
            // Until teardown only CH3 writes this surface and CH1 reads it.
            sync(base + 2 * FRAME, DISPLAY, true)?;
        }
        // 配置 GPIO21 输出 24 MHz 的 XCLK 给传感器
        HW.configure_camera_xclk(XCLK, Some(clock));
        session.xclk = true;
        HW.systimer_delay_ms(5);
        crate::uart::boot_trace(b"camera: sensor\r\n");
        let bus = LpI2cMaster::init(&HW, 9, 10).map_err(|e| Error::Sensor(e.into()))?;
        // 复位摄像头，读取芯片ID 写入初始化寄存器表
        Gc4023::init(&HW, &bus, RESET, mode.window()).map_err(Error::Sensor)?;
        crate::uart::boot_trace(b"camera: sensor ready\r\n");

        let bus = session.bus.insert(bus);
        // 初始化CSI ,ISP,DMA ch2
        crate::uart::boot_trace(b"camera: csi init\r\n");
        let csi = CsiCamera::init(
            &HW,
            &CsiCameraConfig::gc4023(mode, burst, clock).with_tuning(tuning),
        )
        .map_err(Error::Capture)?;
        crate::uart::boot_trace(b"camera: csi ready\r\n");
        session
            .capture
            .insert(csi)
            .start(base)
            .map_err(Error::Capture)?;
        crate::uart::boot_trace(b"camera: capture started\r\n");
        // 发送数据
        Gc4023::set_stream(bus, true).map_err(Error::Sensor)?;
        crate::uart::boot_trace(b"camera: stream on\r\n");
        session.last_frame = clic::counter();
        Ok(session)
    }

    fn prepare_panel() -> Result<Self, Error> {
        let base = psram::camera_base()
            .map_err(Error::Psram)?
            .ok_or(Error::Capacity)?;
        if BUSY.swap(true, Ordering::Acquire) {
            return Err(Error::Busy);
        }
        let mut session = Self {
            panel: false,
            scanout: false,
            xclk: false,
            bus: None,
            capture: None,
            base,
            active: 0,
            mode: CaptureMode::Full,
            last_frame: 0,
            copy_started: None,
            report: FrameReport::default(),
            probe: PanelProbe::default(),
        };
        let fb = base + FRAME * 2;
        crate::uart::boot_trace(b"DSI: init\r\n");
        // SAFETY: The aligned RGB565 surface is contiguous and reserved for
        // scanout for the bank's lifetime, including shutdown and error paths.
        session.probe =
            unsafe { HW.init_mipi_dsi_panel(&PANEL, fb as u32, &|ms| HW.systimer_delay_ms(ms)) }
                .map_err(Error::Panel)?;
        crate::uart::boot_trace(b"DSI: ready\r\n");
        session.panel = true;
        Ok(session)
    }

    /// Show RGB565 color bars using only PSRAM, DMA channel 1 and the LCD.
    /// The returned session keeps the framebuffer reserved until dropped.
    pub fn show_color_bars() -> Result<Self, Error> {
        let mut session = Self::prepare_panel()?;
        let display = session.base + 2 * FRAME;
        // SAFETY: CH1 is disabled and this session owns the entire surface.
        let fb = unsafe {
            core::slice::from_raw_parts_mut(
                core::ptr::with_exposed_provenance_mut::<u16>(display),
                DISPLAY / 2,
            )
        };
        scale::color_bars(fb);
        sync(display, DISPLAY, true)?;
        HW.start_dsi_scanout(&PANEL);
        session.scanout = true;
        Ok(session)
    }

    /// Drive the panel from the DSI Host pattern generator. This bypasses the
    /// bridge, GDMA and PSRAM, so color bars here isolate the video path.
    pub fn show_vpg() -> Result<Self, Error> {
        let session = Self::prepare_panel()?;
        HW.start_dsi_vpg(&PANEL);
        Ok(session)
    }

    /// Sample the display before teardown disables CH1 and video output.
    pub fn panel_status(&self) -> PanelStatus {
        let dma = HW.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
        let bridge = HW.window(regs::DSI_BRG_BASE, regs::DSI_BRG_SIZE);
        let host = HW.window(regs::DSI_HOST_BASE, regs::DSI_HOST_SIZE);
        let framebuffer = self.base + 2 * FRAME;
        // SAFETY: The surface stays reserved for the whole session, and the
        // read only covers the first cache line the CPU wrote earlier.
        let pixels = if self.mode == CaptureMode::Portrait
            && (self.copy_started.is_some()
                || !self.scanout
                || sync(framebuffer, cache::PSRAM_CACHE_ALIGNMENT, false).is_err())
        {
            [0; 4]
        } else {
            unsafe {
                let fb = core::ptr::with_exposed_provenance::<u16>(framebuffer);
                [
                    fb.read_volatile(),
                    fb.add(1).read_volatile(),
                    fb.add(2).read_volatile(),
                    fb.add(3).read_volatile(),
                ]
            }
        };
        PanelStatus {
            framebuffer,
            probe: self.probe,
            bridge: bridge.read::<u32>(regs::DSI_BRG_INT_RAW_OFFSET),
            bridge_status: bridge.read::<u32>(regs::DSI_BRG_INT_ST_OFFSET),
            depth: bridge.read::<u32>(regs::DSI_BRG_FIFO_FLOW_STATUS_OFFSET) & 0x3fff,
            pixel_type: bridge.read::<u32>(regs::DSI_BRG_PIXEL_TYPE_OFFSET),
            raw_num: bridge.read::<u32>(regs::DSI_BRG_RAW_NUM_CFG_OFFSET),
            misc: bridge.read::<u32>(regs::DSI_BRG_DPI_MISC_CONFIG_OFFSET),
            underrun_data: bridge.read::<u32>(regs::DSI_BRG_DPI_RSV_DPI_DATA_OFFSET),
            enabled: dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET) & regs::DW_GDMA_CHEN0_CH1_EN != 0,
            source: dma.read::<u32>(regs::DW_GDMA_CH1_SAR0_OFFSET),
            beats: dma.read::<u32>(regs::DW_GDMA_CH1_STATUS0_OFFSET) & 0x3f_ffff,
            fifo: dma.read::<u32>(regs::DW_GDMA_CH1_STATUS1_OFFSET) & 0x7fff,
            dma: dma.read::<u32>(regs::DW_GDMA_CH1_INTSTATUS0_OFFSET),
            host_phy: host.read::<u32>(regs::DSI_HOST_PHY_STATUS_OFFSET),
            host_int0: host.read::<u32>(regs::DSI_HOST_INT_ST0_OFFSET),
            host_int1: host.read::<u32>(regs::DSI_HOST_INT_ST1_OFFSET),
            pixels,
        }
    }

    /// Bytes the capture DMA has written into the buffer it currently owns.
    pub fn capture_progress(&self) -> u32 {
        self.capture.as_ref().map_or(0, CsiCamera::progress)
    }

    /// Live capture registers, sampled and then cleared of bridge events.
    pub fn capture_status(&self) -> CaptureStatus {
        self.capture
            .as_ref()
            .map_or_else(CaptureStatus::default, CsiCamera::status)
    }

    /// Every capture register read back, for attributing a stall to one stage.
    pub fn capture_dump(&self) -> CaptureDump {
        self.capture
            .as_ref()
            .map_or_else(CaptureDump::default, CsiCamera::dump)
    }

    /// First 64 bytes the capture DMA wrote into the buffer it currently owns.
    pub fn capture_head(&self) -> Result<[u8; 64], Error> {
        let Some(csi) = self.capture.as_ref() else {
            return Ok([0; 64]);
        };
        let dst = csi.destination_address();
        sync(dst, 64, false)?;
        // SAFETY: The armed buffer is a reserved, aligned PSRAM region that the
        // capture DMA writes, and the invalidate above makes the CPU read the
        // bytes the DMA actually stored.
        Ok(unsafe { core::ptr::with_exposed_provenance::<[u8; 64]>(dst).read_volatile() })
    }

    /// Opt-in diagnostic after a completed portrait delivery. Both buffers
    /// are read-only until the next poll. Skip all CPU pixel reads otherwise.
    pub fn sample_portrait(&self) -> Result<Option<([u32; 3], [u32; 3])>, Error> {
        if self.mode != CaptureMode::Portrait || self.copy_started.is_some() || !self.scanout {
            return Ok(None);
        }
        let sample = |addr: usize| -> Result<[u32; 3], Error> {
            let line = cache::PSRAM_CACHE_ALIGNMENT;
            let start = addr & !(line - 1);
            sync(
                start,
                (addr - start + DISPLAY).next_multiple_of(line),
                false,
            )?;
            // SAFETY: This session owns both PSRAM slots. CH2 writes only
            // the active slot, CH3 is idle, and CH1 only reads the surface.
            let bytes = unsafe {
                core::slice::from_raw_parts(core::ptr::with_exposed_provenance::<u8>(addr), DISPLAY)
            };
            Ok(scale::band_hashes(bytes, PANEL.height as usize))
        };
        let src = self.base + (self.active ^ 1) * FRAME + PORTRAIT_OFFSET;
        Ok(Some((sample(src)?, sample(self.base + 2 * FRAME)?)))
    }

    /// Returns the snapshot saved before the last poll could change CH2.
    pub fn frame_report(&self) -> &FrameReport {
        &self.report
    }

    /// Read and acknowledge the observed DSI events for an interval report.
    pub fn take_scanout_status(&self) -> PanelStatus {
        let status = self.panel_status();
        let bridge = HW.window(regs::DSI_BRG_BASE, regs::DSI_BRG_SIZE);
        bridge.write::<u32>(regs::DSI_BRG_INT_CLR_OFFSET, status.bridge & 3);
        status
    }

    /// Publish a full capture only after CH2 releases its destination.
    pub fn poll(&mut self) -> Result<bool, Error> {
        let csi = self.capture.as_ref().expect("capture initialized by start");
        let now = clic::counter();
        let elapsed_ms =
            |then, end: u64| ((end.wrapping_sub(then) & ((1u64 << 52) - 1)) / 16_000) as u32;
        if let Some(start) = self.copy_started {
            // CH2 can fill the other buffer in parallel. Until CH3 retires
            // we cannot give its source back to CH2, even if CH2 finishes.
            let ms = elapsed_ms(start, now);
            if !display_copy::finished(self.base + 2 * FRAME, ms >= 100)? {
                return Ok(false);
            }
            self.copy_started = None;
            self.report.process_ms = ms;
            if !self.scanout {
                HW.start_dsi_scanout(&PANEL);
                self.scanout = true;
            }
            self.last_frame = now;
            return Ok(true);
        }
        let transfer = csi.transfer();
        let report = &mut self.report;
        if report.transfer.start != transfer.start || report.transfer.complete() == Ok(true) {
            report.early = 0;
        }
        report.transfer = transfer;
        report.slot = self.active;
        report.elapsed_ms = elapsed_ms(self.last_frame, now);
        if transfer.enabled {
            report.early |= transfer.irq & 3;
        }
        let retired = transfer.complete().map_err(Error::Capture)?;
        if !retired || !transfer.full_length() {
            if report.elapsed_ms >= 3000 {
                return Err(csi.timeout());
            }
            if retired {
                // Preserve the other slot and the last good display surface.
                report.dropped = report.dropped.saturating_add(1);
                csi.arm_buffer(transfer.start as usize)
                    .map_err(Error::Capture)?;
            }
            return Ok(false);
        }

        let completed = transfer.start as usize;
        let next = self.active ^ 1;
        csi.arm_buffer(self.base + next * FRAME)
            .map_err(Error::Capture)?;
        self.active = next;
        if self.mode == CaptureMode::Portrait {
            display_copy::start(completed + PORTRAIT_OFFSET, self.base + 2 * FRAME)?;
            self.copy_started = Some(now);
            return Ok(false);
        }
        sync(completed, self.mode.frame_bytes(), false)?;
        // SAFETY: CH2 is writing only the other reserved slot. This view
        // ends before a future poll can give this slot back to the DMA.
        let input = unsafe {
            core::slice::from_raw_parts(
                core::ptr::with_exposed_provenance::<u8>(completed),
                self.mode.frame_bytes(),
            )
        };
        report.input = scale::band_hashes(input, self.mode.dimensions().1 as usize);
        if self.mode != CaptureMode::Raw {
            let display = self.base + 2 * FRAME;
            let display_hash = || {
                // SAFETY: The LCD DMA only reads. No reference spans draw().
                let surface = unsafe {
                    core::slice::from_raw_parts(
                        core::ptr::with_exposed_provenance::<u8>(display),
                        DISPLAY,
                    )
                };
                scale::band_hashes(surface, PANEL.height as usize)
            };
            // SAFETY: The entire completed input is valid and aligned.
            // Only this CPU writes the separate reserved display surface.
            unsafe {
                scale::draw(
                    self.mode,
                    input.as_ptr().cast(),
                    core::ptr::with_exposed_provenance_mut(display),
                )
            };
            report.rendered = display_hash();
            sync(display, DISPLAY, true)?;
            report.output = display_hash();
            if !self.scanout {
                HW.start_dsi_scanout(&PANEL);
                self.scanout = true;
            }
        }
        self.last_frame = clic::counter();
        report.process_ms = elapsed_ms(now, self.last_frame);
        Ok(true)
    }
}

impl Drop for Preview {
    fn drop(&mut self) {
        if let Some(bus) = &self.bus {
            let _ = Gc4023::set_stream(bus, false);
        }
        if let Some(csi) = &self.capture {
            csi.stop();
        }
        if self.copy_started.is_some() {
            display_copy::stop();
        }
        if self.xclk {
            HW.gpio_configure_output(RESET, false);
            HW.configure_camera_xclk(XCLK, None);
        }
        if self.panel {
            HW.gpio_set_level(PANEL.backlight_gpio, false);
            let dma = HW.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
            dma.write::<u32>(regs::DW_GDMA_CHEN0_OFFSET, regs::DW_GDMA_CHEN0_CH1_EN_WE);
            let bridge = HW.window(regs::DSI_BRG_BASE, regs::DSI_BRG_SIZE);
            let misc = bridge.read::<u32>(regs::DSI_BRG_DPI_MISC_CONFIG_OFFSET);
            bridge.write::<u32>(regs::DSI_BRG_DPI_MISC_CONFIG_OFFSET, misc & !1);
            bridge.write::<u32>(regs::DSI_BRG_DPI_CONFIG_UPDATE_OFFSET, 1);
        }
        cache::fence();
        BUSY.store(false, Ordering::Release);
    }
}

/// Result of [`probe_sensor`].
#[derive(Debug)]
pub struct SensorProbe {
    /// 7-bit addresses that acknowledged on the LP I2C bus, up to eight.
    pub addresses: [u8; 8],
    /// How many entries of `addresses` are valid.
    pub address_count: usize,
    /// GC4023 identity and window, or why the sensor could not be read.
    pub sensor: Result<Gc4023Info, Gc4023Error>,
}

/// Powers the sensor, scans the LP I2C bus and reads the GC4023 identity
/// without starting capture or touching the panel.
pub fn probe_sensor() -> Result<SensorProbe, Error> {
    if BUSY.swap(true, Ordering::Acquire) {
        return Err(Error::Busy);
    }
    let result = probe_sensor_inner();
    HW.gpio_configure_output(RESET, false);
    HW.configure_camera_xclk(XCLK, None);
    BUSY.store(false, Ordering::Release);
    result
}

fn probe_sensor_inner() -> Result<SensorProbe, Error> {
    HW.configure_camera_xclk(XCLK, Some(SensorClock::Native));
    HW.systimer_delay_ms(5);
    let bus = LpI2cMaster::init(&HW, 9, 10).map_err(|e| Error::Sensor(e.into()))?;

    let mut addresses = [0u8; 8];
    let mut address_count = 0;
    for addr in 0x08u8..=0x77 {
        if bus.probe_addr(addr).unwrap_or(false) && address_count < addresses.len() {
            addresses[address_count] = addr;
            address_count += 1;
        }
    }

    Ok(SensorProbe {
        addresses,
        address_count,
        sensor: Gc4023::probe(&HW, &bus, RESET),
    })
}

/// Outcome of one standalone GDMA memory-to-memory copy case.
#[derive(Debug, Default)]
pub struct DmaTestReport {
    /// Bytes the case asked the DMA to copy.
    pub copy_bytes: u32,
    /// Whether a completion flag or the full beat count was observed.
    pub completed: bool,
    /// Poll iterations spent waiting for completion.
    pub polls: u32,
    /// First byte that differed from the source pattern, if any.
    pub mismatch: Option<usize>,
    /// CH2 interrupt status at the end of the wait.
    pub intstatus: u32,
    /// Channel enable bitmap at the end of the wait.
    pub chen0: u32,
    /// Bytes `DAR0` advanced during the copy.
    pub dar_delta: u32,
    /// Completed beats and data left in the DMA FIFO.
    pub status0: u32,
    pub status1: u32,
    /// Channel registers as they were armed.
    pub cfg1: u32,
    pub ctl0: u32,
    pub ctl1: u32,
    /// First 16 byte values found at the destination after the copy.
    pub first: [u8; 16],
}

struct DmaLog;

impl core::fmt::Write for DmaLog {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        crate::write_bytes(s.as_bytes());
        Ok(())
    }
}

fn dlog(args: core::fmt::Arguments) {
    let _ = core::fmt::write(&mut DmaLog, args);
    crate::write_bytes(b"\r\n");
}

/// Copy a pattern inside PSRAM with DW-GDMA CH2 alone (no CSI, ISP or panel
/// involved). Verifies whether the DMA destination write path works at all.
/// Resets the shared DMA controller, so the DSI scanout stops until the next session.
pub fn dmatest() -> Result<[DmaTestReport; 4], Error> {
    if BUSY.swap(true, Ordering::Acquire) {
        return Err(Error::Busy);
    }
    let result = dmatest_inner();
    BUSY.store(false, Ordering::Release);
    result
}

fn dmatest_inner() -> Result<[DmaTestReport; 4], Error> {
    const BYTES: usize = 4096;
    let base = psram::camera_base()
        .map_err(Error::Psram)?
        .ok_or(Error::Capacity)?;
    let src = base + 4096;
    let dst = base;
    dlog(format_args!("base={base:#x} src={src:#x} dst={dst:#x}"));

    dlog(format_args!("clocks"));
    let clkrst = HW.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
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
    dlog(format_args!("pulse rst_en_gdma"));
    let rst = clkrst.read::<u32>(regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET);
    clkrst.write::<u32>(
        regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
        rst | regs::HP_SYS_CLKRST_RST_EN_GDMA,
    );
    clkrst.write::<u32>(
        regs::HP_SYS_CLKRST_HP_RST_EN0_OFFSET,
        rst & !regs::HP_SYS_CLKRST_RST_EN_GDMA,
    );

    dlog(format_args!("dmac reset write"));
    let dma = HW.window(regs::DW_GDMA_BASE, regs::DW_GDMA_SIZE);
    dma.write::<u32>(regs::DW_GDMA_RESET0_OFFSET, regs::DW_GDMA_RESET0_DMAC_RST);
    let mut reset_seen = false;
    for _ in 0..100_000 {
        if dma.read::<u32>(regs::DW_GDMA_RESET0_OFFSET) & regs::DW_GDMA_RESET0_DMAC_RST == 0 {
            reset_seen = true;
            break;
        }
        core::hint::spin_loop();
    }
    let reset = dma.read::<u32>(regs::DW_GDMA_RESET0_OFFSET);
    dlog(format_args!("dmac reset read={reset:#x}"));
    if !reset_seen {
        return Err(Error::Capture(mipi_csi::CsiCameraError::DmaError(reset)));
    }
    dma.write::<u32>(
        regs::DW_GDMA_CFG0_OFFSET,
        regs::DW_GDMA_CFG0_DMAC_EN | regs::DW_GDMA_CFG0_INT_EN,
    );
    dlog(format_args!(
        "cfg0={:#x}",
        dma.read::<u32>(regs::DW_GDMA_CFG0_OFFSET)
    ));

    // Pattern source and clean destination lines before the DMA writes.
    // SAFETY: `src`..`dst + BYTES` lies in the reserved camera PSRAM region.
    unsafe {
        let pattern = core::slice::from_raw_parts_mut(
            core::ptr::with_exposed_provenance_mut::<u8>(src),
            BYTES,
        );
        for (i, b) in pattern.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(7).wrapping_add(0x5a);
        }
    }
    dlog(format_args!("sync src writeback"));
    sync(src, BYTES, true)?;
    dlog(format_args!("sync dst writeback"));
    sync(dst, BYTES, true)?;
    dlog(format_args!("setup done"));

    // (bytes, msize field, arlen items): 64 B control burst, 4 KiB with
    // 8-item (64 B) bursts, 4 KiB with 128-item bursts, and the CSI channel's
    // 512-item / 16-burst settings. Stop before any PSRAM read on a stall.
    let cases: [(usize, u32, u32); 4] = [(64, 2, 0), (BYTES, 2, 0), (BYTES, 6, 0), (BYTES, 8, 16)];
    let mut reports = [
        DmaTestReport::default(),
        DmaTestReport::default(),
        DmaTestReport::default(),
        DmaTestReport::default(),
    ];
    for (index, (slot, &(bytes, msize, arlen))) in reports.iter_mut().zip(&cases).enumerate() {
        dlog(format_args!(
            "case {index} arm bytes={bytes} msize={msize} arlen={arlen}"
        ));
        // Software handshakes for a plain memory-to-memory move.
        let cfg1 = (1u32 << 3) | (1u32 << 4) | (1u32 << 17) | (4u32 << 23) | (4u32 << 27);
        let ctl0 = 1u32 | (1u32 << 2) | (3u32 << 8) | (3u32 << 11) | (msize << 14) | (msize << 18);
        let ctl1 = if arlen > 0 {
            (1u32 << 6) | (arlen << 7) | (1u32 << 15) | (arlen << 16)
        } else {
            0
        };
        dma.write::<u32>(regs::DW_GDMA_CHEN0_OFFSET, regs::DW_GDMA_CHEN0_CH2_EN_WE);
        dma.write::<u32>(regs::DW_GDMA_CH2_INTCLEAR0_OFFSET, 0xffff_ffff);
        dma.write::<u32>(regs::DW_GDMA_CH2_CFG0_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_CFG1_OFFSET, cfg1);
        dma.write::<u32>(regs::DW_GDMA_CH2_CTL0_OFFSET, ctl0);
        dma.write::<u32>(regs::DW_GDMA_CH2_CTL1_OFFSET, ctl1);
        dma.write::<u32>(regs::DW_GDMA_CH2_SAR0_OFFSET, src as u32);
        dma.write::<u32>(regs::DW_GDMA_CH2_SAR1_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET, dst as u32);
        dma.write::<u32>(regs::DW_GDMA_CH2_DAR1_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_BLOCK_TS0_OFFSET, (bytes / 8 - 1) as u32);
        dma.write::<u32>(regs::DW_GDMA_CH2_SSTATAR0_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_DSTATAR0_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_LLP0_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_LLP1_OFFSET, 0);
        dma.write::<u32>(regs::DW_GDMA_CH2_INTSTATUS_ENABLE0_OFFSET, 0xffff_ffff);
        cache::fence();
        dlog(format_args!("case {index} enable"));
        dma.write::<u32>(
            regs::DW_GDMA_CHEN0_OFFSET,
            regs::DW_GDMA_CHEN0_CH2_EN | regs::DW_GDMA_CHEN0_CH2_EN_WE,
        );
        dlog(format_args!("case {index} polling"));
        let mut polls = 0u32;
        let mut intstatus = 0u32;
        let mut chen0 = 0u32;
        while polls < 100_000 {
            intstatus = dma.read::<u32>(regs::DW_GDMA_CH2_INTSTATUS0_OFFSET);
            chen0 = dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET);
            if polls % 25_000 == 0 {
                let dar = dma.read::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET);
                dlog(format_args!(
                    "case {index} poll {polls} int={intstatus:#x} chen={chen0:#x} dar={:#x}",
                    dar.wrapping_sub(dst as u32)
                ));
            }
            if intstatus & ((0x3ff << 5) | (0x3f << 16) | (1 << 25) | (1 << 31) | 3) != 0
                || chen0 & regs::DW_GDMA_CHEN0_CH2_EN == 0
            {
                break;
            }
            polls += 1;
            core::hint::spin_loop();
        }
        let status0 = dma.read::<u32>(regs::DW_GDMA_CH2_STATUS0_OFFSET);
        let status1 = dma.read::<u32>(regs::DW_GDMA_CH2_STATUS1_OFFSET);
        let dar_delta = dma
            .read::<u32>(regs::DW_GDMA_CH2_DAR0_OFFSET)
            .wrapping_sub(dst as u32);
        dlog(format_args!(
            "case {index} wait done polls={polls} int={intstatus:#x} chen={chen0:#x} \
             Dar_delta={dar_delta:#x} s0={status0:#x} s1={status1:#x}"
        ));
        if chen0 & regs::DW_GDMA_CHEN0_CH2_EN != 0 {
            dlog(format_args!("case {index} abort"));
            dma.write::<u32>(
                regs::DW_GDMA_CHEN1_OFFSET,
                regs::DW_GDMA_CHEN1_CH2_ABORT | regs::DW_GDMA_CHEN1_CH2_ABORT_WE,
            );
            for _ in 0..50_000 {
                if dma.read::<u32>(regs::DW_GDMA_CHEN1_OFFSET) & regs::DW_GDMA_CHEN1_CH2_ABORT == 0
                {
                    break;
                }
                core::hint::spin_loop();
            }
            dlog(format_args!(
                "case {index} abort reg={:#x}",
                dma.read::<u32>(regs::DW_GDMA_CHEN1_OFFSET)
            ));
            dma.write::<u32>(regs::DW_GDMA_CHEN0_OFFSET, regs::DW_GDMA_CHEN0_CH2_EN_WE);
            dlog(format_args!(
                "case {index} disabled chen0={:#x}",
                dma.read::<u32>(regs::DW_GDMA_CHEN0_OFFSET)
            ));
        }
        dma.write::<u32>(regs::DW_GDMA_CH2_INTCLEAR0_OFFSET, 0xffff_ffff);

        let beats = (bytes / 8) as u32;
        let completed = intstatus & 3 != 0
            || (chen0 & regs::DW_GDMA_CHEN0_CH2_EN == 0 && status0 & 0x3f_ffff == beats);
        if !completed {
            dlog(format_args!(
                "case {index} stalled: PSRAM int_raw={:#x} axi_ctrl={:#x}",
                crate::read_reg(0x5008_e0c8),
                crate::read_reg(0x5008_e178)
            ));
            dlog(format_args!(
                "case {index} skipping PSRAM read after stall; reboot before retry"
            ));
            *slot = DmaTestReport {
                copy_bytes: bytes as u32,
                completed,
                polls,
                mismatch: None,
                intstatus,
                chen0,
                dar_delta,
                status0,
                status1,
                cfg1,
                ctl0,
                ctl1,
                first: [0u8; 16],
            };
            return Ok(reports);
        }
        dlog(format_args!("case {index} sync dst invalidate"));
        sync(dst, BYTES, false)?;
        dlog(format_args!("case {index} compare"));
        // SAFETY: `dst` was just invalidated so the CPU reads what the DMA stored.
        let copied = unsafe {
            core::slice::from_raw_parts(core::ptr::with_exposed_provenance::<u8>(dst), bytes)
        };
        let mismatch = copied
            .iter()
            .enumerate()
            .position(|(i, &b)| b != (i as u8).wrapping_mul(7).wrapping_add(0x5a));
        let mut first = [0u8; 16];
        first.copy_from_slice(&copied[..16]);
        dlog(format_args!(
            "case {index} result completed={completed} mismatch={mismatch:?}"
        ));
        *slot = DmaTestReport {
            copy_bytes: bytes as u32,
            completed,
            polls,
            mismatch,
            intstatus,
            chen0,
            dar_delta,
            status0,
            status1,
            cfg1,
            ctl0,
            ctl1,
            first,
        };
    }
    dlog(format_args!("all cases finished"));
    Ok(reports)
}

fn sync(start: usize, size: usize, writeback: bool) -> Result<(), Error> {
    // Keep IRQ-off intervals short even when invalidating a full 1080p frame.
    const CHUNK: usize = 32 * 1024;
    for offset in (0..size).step_by(CHUNK) {
        if !cache::sync_dma_psram(start + offset, CHUNK.min(size - offset), writeback) {
            return Err(Error::CacheTimeout);
        }
    }
    Ok(())
}
