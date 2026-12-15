use core::time::Duration;
use std::{
    os::arceos::modules::{
        ax_hal::platform::{
            camera::{CaptureBurst, CaptureMode, Error, Preview, SensorClock, probe_sensor},
            camera_clock_info, init_ramfs_psram,
        },
        ax_runtime::{console::TaskConsoleInput, serial::RxItem},
    },
    print, println, thread,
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
            println!(
                "camera: chip id 0x{:04x} (expected 0x4023)",
                info.chip_id
            );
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
    println!("camera: GC4023 -> ST7102 (v17), press q to stop");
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
    let attempts = [
        (CaptureMode::Full, SensorClock::Native),
        (CaptureMode::Preview, SensorClock::Native),
        (CaptureMode::Bayer, SensorClock::Native),
    ];
    for (index, (mode, clock)) in attempts.into_iter().enumerate() {
        match show(input, mode, clock) {
            Ok(()) => {
                println!("camera: stopped");
                break;
            }
            Err(error) => {
                println!("camera: {error:#x?}");
                let retry = error.can_retry_capture(clock);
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
            println!("camera: ST7102 RGB565 color bars (v17), press q to stop");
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

fn show(input: &TaskConsoleInput, mode: CaptureMode, clock: SensorClock) -> Result<(), Error> {
    let (width, height) = mode.dimensions();
    let format = match mode {
        CaptureMode::Bayer => "RAW8",
        CaptureMode::Raw => "RAW10",
        CaptureMode::Full | CaptureMode::Preview => "RGB565",
    };
    let path = if mode == CaptureMode::Raw {
        "CSI host -> bridge -> GDMA (ISP bypassed)"
    } else {
        "ISP PLL160"
    };
    println!(
        "camera: GC4023 {width}x{height} RAW10 -> {path} -> {format}, XCLK={} MHz, CSI \
         target={} Mbps/lane, burst={}",
        clock.mhz(),
        clock.lane_mbps(),
        CaptureBurst::for_capture(mode, clock).words()
    );
    let mut preview = Preview::start_with_clock(mode, clock)?;
    let mut frames = 0u32;
    loop {
        if quit_requested(input) {
            return Ok(());
        }
        if preview.poll()? {
            frames = frames.saturating_add(1);
            if frames == 1 {
                println!(
                    "camera: first frame {width}x{height} -> {format}, {} bytes moved",
                    preview.capture_progress()
                );
            } else if frames == 10 {
                println!("camera: 10 frames delivered");
                println!("camera: {:#x?}", preview.panel_status());
            }
        } else {
            thread::sleep(Duration::from_millis(2));
        }
    }
}

/// Bypass the ISP so the CSI host feeds the CSI bridge directly. This isolates
/// the bridge and DW-GDMA pair from the ISP hand-off.
pub fn raw(input: &TaskConsoleInput) {
    println!("camera: GC4023 RAW10 with the ISP bypassed, press q to stop");
    match show(input, CaptureMode::Raw, SensorClock::Native) {
        Ok(()) => {
            println!("camera: stopped");
        }
        Err(error) => {
            println!("camera: {error:#x?}");
        }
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
