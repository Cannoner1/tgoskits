use core::time::Duration;
use std::{
    os::arceos::modules::{
        ax_hal::platform::{
            camera::{CaptureBurst, CaptureMode, Error, Preview, SensorClock},
            camera_clock_info, init_ramfs_psram,
        },
        ax_runtime::{console::TaskConsoleInput, serial::RxItem},
    },
    println, thread,
};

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
    // Keep the original framing while reducing the line rate and DMA burst.
    // A cropped window alone does not change the peak rate within a line.
    let attempts = [
        (CaptureMode::Full, SensorClock::Native),
        (CaptureMode::Full, SensorClock::Half),
        (CaptureMode::Preview, SensorClock::Native),
        (CaptureMode::Preview, SensorClock::Half),
        (CaptureMode::Bayer, SensorClock::Native),
        (CaptureMode::Bayer, SensorClock::Half),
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
    let format = if mode == CaptureMode::Bayer {
        "RAW8"
    } else {
        "RGB565"
    };
    println!(
        "camera: GC4023 {width}x{height} RAW10 -> ISP PLL160 -> {format}, XCLK={} MHz, CSI \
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
                println!("camera: first frame {width}x{height} -> 480x854 RGB565");
            } else if frames == 10 {
                println!("camera: 10 frames delivered");
                println!("camera: {:#x?}", preview.panel_status());
            }
        } else {
            thread::sleep(Duration::from_millis(2));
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
