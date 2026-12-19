use core::time::Duration;
use std::{
    os::arceos::modules::{
        ax_hal::{
            cpu_num,
            platform::{
                boost_cpu_clock,
                camera::{
                    CaptureMode, Error, Preview, SensorClock, Tuning, dmatest as gdma_dmatest,
                    probe_sensor,
                },
                camera_clock_info, init_ramfs_psram,
            },
        },
        ax_runtime::{console::TaskConsoleInput, serial::RxItem},
    },
    print, println, thread,
    time::Instant,
};

/// Report whether the camera is wired and answering, and what it outputs.
pub fn probe() {
    println!("camera: probing GC4023 on LP I2C (SDA=GPIO9, SCL=GPIO10, XCLK=GPIO21)");
    let result = match probe_sensor() {
        Ok(result) => result,
        Err(error) => {
            println!("camera: {error:#x?}");
            return;
        }
    };
    if result.address_count == 0 {
        println!("camera: no device answered on the I2C bus, check the camera cable");
    } else {
        print!("camera: I2C devices:");
        for &addr in &result.addresses[..result.address_count] {
            print!(" 0x{addr:02x}");
        }
        println!();
    }
    match result.sensor {
        Ok(info) => {
            println!("camera: chip id 0x{:04x} (expected 0x4023)", info.chip_id);
            println!(
                "camera: output {}x{} from row {} column {}",
                info.width, info.height, info.row, info.col
            );
            println!(
                "camera: line length {}, frame length {} lines, data type 0x{:02x}, streaming {}",
                info.line_length, info.frame_length, info.data_type, info.streaming
            );
        }
        Err(error) => {
            println!("camera: sensor read failed: {error:?}");
        }
    }
}

pub fn run(input: &TaskConsoleInput) {
    run_preview(input, false, false);
}

pub(super) fn prepare_display_clock() -> bool {
    // The clock handoff masks local interrupts only. Never start it while
    // another core may be executing from flash. No DMA self-test is needed.
    if camera_clock_info().1 == 0 && cpu_num() == 1 {
        if !boost_cpu_clock() || camera_clock_info().1 != 1 {
            println!("LCD: CPLL setup failed, check clock trace");
            return false;
        }
    }
    true
}

pub fn run_preview(input: &TaskConsoleInput, full: bool, diagnostics: bool) {
    println!("camera: GC4023 -> ST7102 (v21), press q to stop");
    if !prepare_display_clock() {
        return;
    }
    let (cpu, source, mem, sys, apb) = camera_clock_info();
    println!(
        "camera: CPU ~{cpu} MHz, root={source} (0=XTAL 1=CPLL), MEM /{mem}, SYS /{sys}, APB /{apb}"
    );
    if let Ok(bank) = init_ramfs_psram() {
        println!(
            "camera: PSRAM {} MHz, MPLL core /{}, DQS {} {:?}, mapped variable dummy={}, write \
             splice={}",
            bank.freq_mhz,
            bank.core_divider,
            bank.dqs_phase,
            bank.delayline,
            bank.variable_dummy,
            bank.write_splice
        );
    }
    // A 12 MHz XCLK never produced a single CSI packet, so only the 24 MHz
    // profiles are worth retrying. A cropped window alone does not change the
    // peak rate within a line.
    let attempts = if full {
        &[CaptureMode::Full][..]
    } else {
        &[
            CaptureMode::Portrait,
            CaptureMode::Full,
            CaptureMode::Preview,
            CaptureMode::Bayer,
        ][..]
    };
    let clock = SensorClock::Native;
    for (index, &mode) in attempts.iter().enumerate() {
        match show(input, mode, clock, diagnostics) {
            Ok(()) => {
                println!("camera: stopped");
                break;
            }
            Err(error) => {
                println!("camera: {error:#x?}");
                let retry = error.can_retry_capture(clock)
                    || (mode == CaptureMode::Portrait
                        && matches!(
                            error,
                            Error::DisplayCopy { .. }
                                | Error::FrameTimeout { .. }
                                | Error::Sensor(_)
                                | Error::Capture(_)
                        ));
                if !retry || index + 1 == attempts.len() {
                    break;
                }
                println!(
                    "camera: retry {}/{} with next timing profile",
                    index + 2,
                    attempts.len()
                );
                thread::sleep(Duration::from_millis(50));
            }
        }
    }
}

pub fn panel(input: &TaskConsoleInput) {
    match Preview::show_color_bars() {
        Ok(session) => {
            println!("camera: ST7102 RGB565 color bars (v19), press q to stop");
            println!("camera: {:#x?}", session.panel_status());
            // CH1 reloads the static surface autonomously. Sleep on UART RX,
            // just like the shell prompt, without arming a periodic wakeup.
            loop {
                let mut item = [RxItem::default()];
                match input.read(&mut item) {
                    Ok(1) if is_quit(&item[0]) => break,
                    Ok(_) => continue,
                    Err(error) => {
                        println!("camera: UART0 input failed: {error:?}");
                        break;
                    }
                }
            }
            println!("camera: {:#x?}", session.panel_status());
        }
        Err(error) => {
            println!("camera: {error:#x?}");
        }
    }
}

fn quit_requested(input: &TaskConsoleInput) -> bool {
    let mut item = [RxItem::default()];
    input.try_read(&mut item) != 0 && is_quit(&item[0])
}

fn is_quit(item: &RxItem) -> bool {
    matches!(
        item,
        RxItem::Byte {
            byte: b'q' | b'Q' | 3 | 27,
            ..
        }
    )
}

fn show(
    input: &TaskConsoleInput,
    mode: CaptureMode,
    clock: SensorClock,
    diagnostics: bool,
) -> Result<(), Error> {
    let (width, height) = mode.dimensions();
    let format = match mode {
        CaptureMode::Bayer => "RAW8",
        CaptureMode::Raw => "RAW10",
        CaptureMode::Full | CaptureMode::Preview | CaptureMode::Portrait => "RGB565",
    };
    let path = if mode == CaptureMode::Raw {
        "CSI host -> bridge -> GDMA (ISP bypassed)"
    } else {
        "ISP PLL240"
    };
    println!(
        "camera: GC4023 {width}x{height} RAW10 -> {path} -> {format}, XCLK={} MHz, CSI target={} \
         Mbps/lane, burst={}",
        clock.mhz(),
        clock.lane_mbps(),
        Tuning::DEFAULT.bridge_burst_len
    );
    let portrait = mode == CaptureMode::Portrait;
    if portrait {
        println!("camera: native crop 480x854, CH2 -> CH3 -> CH1, no rotation");
    }
    let mut preview = Preview::start_with_clock(mode, clock)?;
    let mut frames = 0u32;
    let mut drops = 0;
    let mut waiting = 0;
    // Compare each slot with its own previous delivery to catch A/B/A/B
    // replay even when the two buffers contain different stale images.
    let mut previous = [None; 2];
    let mut repeats = [0u32; 2];
    let mut since = Instant::now();
    let mut interval_frames = 0u32;
    let mut processing = 0u32;
    if diagnostics {
        println!("camera: diagnostic readback enabled, hashes top/middle/bottom");
    }
    loop {
        if quit_requested(input) {
            return Ok(());
        }
        let delivered = match preview.poll() {
            Ok(done) => done,
            Err(error) => {
                print_transfer(&preview, frames, "ERROR");
                if frames > 0 && mode != CaptureMode::Raw {
                    print_scanout(&preview);
                }
                return Err(error);
            }
        };
        let r = preview.frame_report();
        if delivered {
            frames = frames.wrapping_add(1);
            waiting = 0;
            interval_frames += 1;
            processing += r.process_ms;
            let ms = since.elapsed().as_millis() as u32;
            if ms >= 2000 {
                let rate = interval_frames * 10_000 / ms;
                let stage = if portrait { "CH3" } else { "cpu" };
                println!(
                    "camera: fps={}.{} n={} drop={} {stage}={}ms wait={}ms",
                    rate / 10,
                    rate % 10,
                    frames,
                    r.dropped,
                    processing / interval_frames,
                    r.elapsed_ms
                );
                since = Instant::now();
                interval_frames = 0;
                processing = 0;
            }
            if !diagnostics {
                continue;
            }
            if portrait {
                if frames <= 2 || frames.is_multiple_of(30) {
                    print_transfer(&preview, frames, "OK");
                    if let Some((src, dst)) = preview.sample_portrait()? {
                        println!(
                            "  CH3={}ms in={src:08x?} out={dst:08x?} match={}",
                            r.process_ms,
                            src == dst
                        );
                    }
                    print_scanout(&preview);
                }
                continue;
            }
            let i = r.slot;
            repeats[i] = if previous[i] == Some(r.input) {
                repeats[i].saturating_add(1)
            } else {
                0
            };
            previous[i] = Some(r.input);
            if frames <= 12 || frames.is_multiple_of(15) || repeats[i] == 3 {
                print_transfer(&preview, frames, "OK");
                println!(
                    "  in={:08x?} same_slot={} cpu={}ms",
                    r.input, repeats[i], r.process_ms
                );
                if mode != CaptureMode::Raw {
                    println!(
                        "  render={:08x?} out={:08x?} match={}",
                        r.rendered,
                        r.output,
                        r.rendered == r.output
                    );
                    print_scanout(&preview);
                }
            }
        } else {
            let dropped = drops != r.dropped;
            drops = r.dropped;
            let interval = r.elapsed_ms / 500;
            if interval > waiting || (diagnostics && dropped && drops <= 4) {
                waiting = interval;
                print_transfer(&preview, frames, if dropped { "SHORT" } else { "WAIT" });
                if frames > 0 && mode != CaptureMode::Raw {
                    print_scanout(&preview);
                }
            }
            if !dropped {
                thread::sleep(Duration::from_millis(1));
            }
        }
    }
}

fn print_transfer(preview: &Preview, frames: u32, event: &str) {
    let report = preview.frame_report();
    let t = report.transfer;
    let slot = if report.slot == 0 { "A" } else { "B" };
    println!(
        "camera: {event} n={frames} slot={slot} CH2 base={:#x} dst={:#x} moved={}/{} irq={:#x} \
         en={} beats={} fifo={} early={:#x} drop={} wait={}ms",
        t.start,
        t.dst,
        t.moved(),
        t.expected,
        t.irq,
        t.enabled,
        t.beats,
        t.fifo,
        report.early,
        report.dropped,
        report.elapsed_ms
    );
}

fn print_scanout(preview: &Preview) {
    let panel = preview.take_scanout_status();
    println!(
        "  CH1 fb={:#x} src={:#x} en={} irq={:#x} beats={} fifo={} dsi={:#x} depth={} under={} \
         vsync={}",
        panel.framebuffer,
        panel.source,
        panel.enabled,
        panel.dma,
        panel.beats,
        panel.fifo,
        panel.bridge,
        panel.depth,
        panel.bridge & 1 != 0,
        panel.bridge & 2 != 0
    );
}

/// Try several CSI bridge / DW-GDMA handshake settings in one run and report
/// how far the capture DMA got with each. A variant whose `dst` keeps growing
/// past the first few bursts is the one the hardware actually wants.
pub fn sweep(input: &TaskConsoleInput) {
    const BASE: Tuning = Tuning::DEFAULT;
    let variants: [(&str, Tuning); 7] = [
        ("idf baseline, full reconfig per arm", BASE),
        (
            "ct1 ioc bit26 set",
            Tuning {
                ct1_ioc: true,
                ..BASE
            },
        ),
        (
            "no status fetch addr",
            Tuning {
                status_fetch: false,
                ..BASE
            },
        ),
        (
            "dma as flow controller",
            Tuning {
                dma_flow_ctrl: true,
                ..BASE
            },
        ),
        (
            "bridge clk always on",
            Tuning {
                bridge_clk_on: true,
                ..BASE
            },
        ),
        (
            "bridge burst 128 + msize 128",
            Tuning {
                bridge_burst_len: 128,
                gdma_msize: 6,
                ..BASE
            },
        ),
        (
            "bridge burst 64 + msize 64",
            Tuning {
                bridge_burst_len: 64,
                gdma_msize: 5,
                ..BASE
            },
        ),
    ];
    for (name, tuning) in variants {
        if quit_requested(input) {
            break;
        }
        println!("camera: === {name}");
        let preview = match Preview::start_tuned(CaptureMode::Full, SensorClock::Native, tuning) {
            Ok(preview) => preview,
            Err(error) => {
                println!("camera: start failed: {error:#x?}");
                continue;
            }
        };
        for step in 1..=3u32 {
            thread::sleep(Duration::from_millis(200));
            let status = preview.capture_status();
            println!(
                "camera: t={:>4}ms brg={:#06x} fifo={:>4}/{:<4} dst={:#x} dma={:#06x} \
                 isp={:#010x} ch={:#x}",
                step * 200,
                status.bridge,
                status.fifo_depth,
                status.bridge_afull,
                status.dst_delta,
                status.dma,
                status.isp,
                status.channels
            );
        }
        drop(preview);
        thread::sleep(Duration::from_millis(100));
    }
}

/// Sample the running pipeline every 100 ms without consuming frames. The
/// bridge interrupts are cleared after each sample, so a bit that keeps coming
/// back means the bridge is still failing instead of having stalled once.
pub fn trace(input: &TaskConsoleInput) {
    println!("camera: live trace of GC4023 1920x1080 RGB565, press q to stop");
    let preview = match Preview::start_with_clock(CaptureMode::Full, SensorClock::Native) {
        Ok(preview) => preview,
        Err(error) => {
            println!("camera: {error:#x?}");
            return;
        }
    };
    println!("camera: {:#x?}", preview.capture_dump());
    for tick in 0..40u32 {
        if quit_requested(input) {
            break;
        }
        let status = preview.capture_status();
        println!(
            "camera: t={:>4}ms brg={:#06x} fifo={:>4}/{:<4} dst={:#x} dma={:#06x} beats={} \
             dfifo={} isp={:#010x} host={:#x} crc={:#x}/{:#x} ch={:#x}",
            tick * 100,
            status.bridge,
            status.fifo_depth,
            status.bridge_afull,
            status.dst_delta,
            status.dma,
            status.beats,
            status.dma_fifo,
            status.isp,
            status.host,
            status.frame_crc,
            status.payload_crc,
            status.channels
        );
        thread::sleep(Duration::from_millis(100));
    }
    println!("camera: {:#x?}", preview.capture_dump());
    match preview.capture_head() {
        Ok(head) => {
            print!("camera: head");
            for byte in head.chunks(16) {
                print!("\n  ");
                for b in byte {
                    print!("{b:02x} ");
                }
            }
            println!();
        }
        Err(error) => {
            println!("camera: head read failed: {error:#x?}");
        }
    }
}

/// Bypass the ISP so the CSI host feeds the CSI bridge directly. This isolates
/// the bridge and DW-GDMA pair from the ISP hand-off.
pub fn raw(input: &TaskConsoleInput) {
    println!("camera: GC4023 RAW10 with the ISP bypassed, press q to stop");
    match show(input, CaptureMode::Raw, SensorClock::Native, true) {
        Ok(()) => {
            println!("camera: stopped");
        }
        Err(error) => {
            println!("camera: {error:#x?}");
        }
    }
}

/// Copy 4 KiB inside PSRAM with DW-GDMA CH2 alone to check the DMA memory
/// write path independent of CSI, ISP and the panel.
pub fn dmatest() {
    println!("camera: standalone GDMA CH2 PSRAM copy (resets DMA, scanout stops)");
    match gdma_dmatest() {
        Ok(reports) => {
            for (index, report) in reports.iter().enumerate() {
                println!("camera: case {index} {report:#x?}");
            }
        }
        Err(error) => {
            println!("camera: {error:#x?}");
        }
    }
}

/// Raise the HP bus from ROM XTAL 40 MHz to CPLL 400 MHz (MEM/AXI 200 MHz),
/// then rerun the safe GDMA PSRAM copy cases to see if the write wedge clears.
pub fn boost() {
    let (cpu, source, mem, sys, apb) = camera_clock_info();
    println!(
        "camera: before CPU ~{cpu} MHz, root={source} (0=XTAL 1=CPLL), MEM /{mem}, SYS /{sys}, \
         APB /{apb}"
    );
    let ok = boost_cpu_clock();
    let (cpu, source, mem, sys, apb) = camera_clock_info();
    println!(
        "camera: boost={ok} CPU ~{cpu} MHz, root={source} (0=XTAL 1=CPLL), MEM /{mem}, SYS \
         /{sys}, APB /{apb}"
    );
    if ok {
        dmatest();
    }
}

/// Drive the panel from the DSI Host pattern generator. No PSRAM, bridge or
/// DMA is involved, so bars here mean the video path itself is healthy.
pub fn vpg(input: &TaskConsoleInput) {
    match Preview::show_vpg() {
        Ok(session) => {
            println!("camera: DSI host pattern bars, bridge and DMA bypassed, press q to stop");
            println!("camera: {:#x?}", session.panel_status());
            loop {
                let mut item = [RxItem::default()];
                match input.read(&mut item) {
                    Ok(1) if is_quit(&item[0]) => break,
                    Ok(_) => continue,
                    Err(error) => {
                        println!("camera: UART0 input failed: {error:?}");
                        break;
                    }
                }
            }
            println!("camera: {:#x?}", session.panel_status());
        }
        Err(error) => {
            println!("camera: {error:#x?}");
        }
    }
}
