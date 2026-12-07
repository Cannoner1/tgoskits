//! Small UART command prompt for board bring-up without a filesystem.

use core::{str, time::Duration};

use ax_std::{
    os::arceos::{
        api::time::ax_monotonic_time,
        modules::ax_runtime::{console, serial::RxItem},
    },
    print, println, thread,
};

const PROMPT: &str = "p4> ";
const MAX_LINE: usize = 96;

pub(super) fn run() {
    let input = match console::take_input() {
        Ok(input) => input,
        Err(error) => {
            println!("P4_CONSOLE_INPUT_ERROR: {error:?}");
            return;
        }
    };
    println!("P4_CONSOLE_READY (type help)");
    print!("{PROMPT}");

    let mut line = [0; MAX_LINE];
    let mut length = 0;
    let mut discarded = false;
    let mut previous_cr = false;
    let mut batch = [RxItem::default(); 16];

    loop {
        let count = match input.read(&mut batch) {
            Ok(count) => count,
            Err(error) => {
                println!("P4_CONSOLE_INPUT_ERROR: {error:?}");
                return;
            }
        };
        for &item in &batch[..count] {
            let RxItem::Byte { byte, .. } = item else {
                discarded = true;
                continue;
            };
            if byte == b'\n' && previous_cr {
                previous_cr = false;
                continue;
            }
            previous_cr = byte == b'\r';
            match byte {
                b'\r' | b'\n' => {
                    println!();
                    if discarded {
                        println!("Input lost or line too long. Try again.");
                    } else if let Ok(command) = str::from_utf8(&line[..length]) {
                        run_command(command.trim());
                    }
                    length = 0;
                    discarded = false;
                    print!("{PROMPT}");
                }
                _ if discarded => {}
                8 | 127 if length > 0 => {
                    length -= 1;
                    print!("\x08 \x08");
                }
                b' '..=b'~' if length < line.len() => {
                    line[length] = byte;
                    length += 1;
                    print!("{}", char::from(byte));
                }
                b' '..=b'~' => discarded = true,
                _ => {}
            }
        }
    }
}

fn run_command(command: &str) {
    let (name, argument) = command.split_once(' ').unwrap_or((command, ""));
    match name {
        "" => {}
        "help" => {
            println!("Commands: help, uptime, echo <text>, sleep");
        }
        "uptime" => {
            println!("{} ms since boot", ax_monotonic_time().as_millis());
        }
        "echo" => {
            println!("{}", argument.trim_start());
        }
        "sleep" => {
            thread::sleep(Duration::from_secs(1));
            println!("Timer wake OK");
        }
        _ => {
            println!("Unknown command: {name}. Type help.");
        }
    }
}
