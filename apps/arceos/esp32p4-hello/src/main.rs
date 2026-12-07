//! ESP32-P4 ArceOS console and clockevent smoke app.

#![cfg_attr(target_arch = "riscv32", no_std)]
#![cfg_attr(target_arch = "riscv32", no_main)]

#[cfg(target_arch = "riscv32")]
mod shell;

#[cfg(target_arch = "riscv32")]
#[unsafe(no_mangle)]
pub extern "C" fn main() {
    ax_std::println!("Hello from ArceOS on ESP32-P4!");
    ax_std::thread::sleep(core::time::Duration::from_millis(10));
    ax_std::println!("P4_ARCEOS_OK");
    shell::run();
}

#[cfg(not(target_arch = "riscv32"))]
fn main() {}
