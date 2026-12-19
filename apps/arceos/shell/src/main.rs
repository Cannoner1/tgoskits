#![cfg_attr(target_arch = "riscv32", no_std)]
#![cfg_attr(target_arch = "riscv32", no_main)]

#[cfg(target_arch = "riscv32")]
extern crate ax_std as std;
#[cfg(target_arch = "riscv32")]
use std::{os::arceos::modules::ax_hal::platform::camera::terminal::Terminal, print, println};

#[cfg(all(feature = "arceos", not(target_arch = "riscv32")))]
use ax_std as _;

#[cfg(target_arch = "riscv32")]
mod camera;
mod cmd;

use std::io::prelude::*;

const LF: u8 = b'\n';
const CR: u8 = b'\r';
const DL: u8 = b'\x7f';
const BS: u8 = b'\x08';
const SPACE: u8 = b' ';

const MAX_CMD_LEN: usize = 256;

#[cfg(not(target_arch = "riscv32"))]
fn path_to_str(path: &impl AsRef<std::ffi::OsStr>) -> &str {
    path.as_ref().to_str().unwrap()
}

#[cfg(target_arch = "riscv32")]
fn path_to_str(path: &str) -> &str {
    path
}

#[cfg(target_arch = "riscv32")]
static LCD_UNDERRUNS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[cfg(target_arch = "riscv32")]
fn attach_terminal() -> Option<Terminal> {
    if !camera::prepare_display_clock() {
        println!("LCD unavailable, continuing on UART0");
        return None;
    }
    match Terminal::attach() {
        Ok(terminal) => Some(terminal),
        Err(error) => {
            println!("LCD unavailable, continuing on UART0: {error:?}");
            None
        }
    }
}

fn print_prompt() {
    print!(
        "arceos:{}$ ",
        path_to_str(&std::env::current_dir().unwrap())
    );
    std::io::stdout().flush().unwrap();
}

#[cfg(not(target_arch = "riscv32"))]
fn main() {
    let mut stdin = std::io::stdin();
    run_shell(|| {
        let mut byte = [0];
        while stdin.read(&mut byte).ok() != Some(1) {}
        Some(KeyboardEvent::Byte(byte[0]))
    });
}

#[cfg(target_arch = "riscv32")]
#[unsafe(no_mangle)]
pub extern "C" fn main() {
    use std::os::arceos::modules::ax_runtime::{console, serial::RxItem};

    let input = match console::take_input() {
        Ok(input) => input,
        Err(error) => {
            println!("UART0 input unavailable: {error:?}");
            return;
        }
    };
    run_shell(
        || {
            let mut item = [RxItem::default()];
            if let Err(error) = input.read(&mut item) {
                println!("UART0 input failed: {error:?}");
                return None;
            }
            Some(match item[0] {
                RxItem::Byte { byte, .. } => KeyboardEvent::Byte(byte),
                RxItem::Overrun => KeyboardEvent::Overrun,
            })
        },
        &input,
    );
}

enum KeyboardEvent {
    Byte(u8),
    #[cfg(target_arch = "riscv32")]
    Overrun,
}

fn run_shell(
    mut read_event: impl FnMut() -> Option<KeyboardEvent>,
    #[cfg(target_arch = "riscv32")]
    input: &std::os::arceos::modules::ax_runtime::console::TaskConsoleInput,
) {
    let mut stdout = std::io::stdout();
    let mut buf = [0; MAX_CMD_LEN];
    let mut cursor = 0;
    let mut discarded = false;
    let mut previous_cr = false;
    #[cfg(target_arch = "riscv32")]
    let mut terminal = attach_terminal();
    #[cfg(target_arch = "riscv32")]
    if terminal.is_some() {
        let (cpu, root, mem, ..) = std::os::arceos::modules::ax_hal::platform::camera_clock_info();
        println!("ST7102 terminal v21 | 42x36 | 10x20");
        println!("LCD: CPU ~{cpu} MHz root={root} MEM /{mem}");
    }
    cmd::do_help("");
    print_prompt();
    #[cfg(target_arch = "riscv32")]
    let mut recovered = false;
    loop {
        #[cfg(target_arch = "riscv32")]
        if terminal.as_ref().is_some_and(Terminal::take_underrun) {
            LCD_UNDERRUNS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
            // A lost pixel stream can leave the panel out of phase. Retry
            // only once automatically, never reset the display on every key.
            if !recovered {
                recovered = true;
                Terminal::suspend(&mut terminal, true);
                terminal = attach_terminal();
            }
        }
        #[cfg(target_arch = "riscv32")]
        if let Some(screen) = terminal.as_mut()
            && let Err(error) = screen.flush()
        {
            terminal = None;
            println!("LCD refresh failed, continuing on UART0: {error:?}");
            print_prompt();
        }
        let Some(event) = read_event() else { break };
        #[cfg(not(target_arch = "riscv32"))]
        let KeyboardEvent::Byte(mut byte) = event;
        #[cfg(target_arch = "riscv32")]
        let mut byte = match event {
            KeyboardEvent::Byte(byte) => byte,
            KeyboardEvent::Overrun => {
                discarded = true;
                continue;
            }
        };
        #[cfg(target_arch = "riscv32")]
        if terminal
            .as_mut()
            .is_some_and(|screen| screen.history_key(byte))
        {
            continue;
        }
        if byte == LF && previous_cr {
            previous_cr = false;
            continue;
        }
        previous_cr = byte == CR;
        if byte == 0x1b {
            byte = b'^';
        }
        match byte {
            CR | LF => {
                println!();
                if discarded {
                    println!("Input lost or line too long. Try again.");
                } else if cursor > 0 {
                    cmd::run_cmd(
                        &buf[..cursor],
                        #[cfg(target_arch = "riscv32")]
                        input,
                        #[cfg(target_arch = "riscv32")]
                        &mut terminal,
                    );
                }
                cursor = 0;
                discarded = false;
                print_prompt();
            }
            _ if discarded => {}
            BS | DL if cursor > 0 => {
                stdout.write_all(&[BS, SPACE, BS]).unwrap();
                cursor -= 1;
            }
            0..=31 | DL => {}
            byte if cursor < buf.len() => {
                buf[cursor] = byte;
                stdout.write_all(&[byte]).unwrap();
                cursor += 1;
            }
            _ => discarded = true,
        }
    }
}
