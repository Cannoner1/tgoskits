//! RISC-V RV32 M-mode CPU backend.
//!
//! Owns the machine-mode task context and trap frame layout. The platform
//! supplies the ROM entry, trap vector and devices. This port keeps address
//! translation disabled and runs kernel tasks with integer registers.

#[macro_use]
mod macros;

pub(crate) mod context;
mod local_state;
pub(crate) mod trap;

pub mod asm;
pub(crate) mod boot;

pub(crate) mod barrier;
pub(crate) mod cache;
pub(crate) mod interrupt;
pub(crate) mod registers;
pub(crate) mod timer;

// A bounded local invalidation turns into a full flush above this many pages.
pub(crate) const TLB_RANGE_PAGE_LIMIT: usize = 64;

#[cfg(feature = "exception-table")]
compile_error!("riscv32 M-mode exception-table support is not implemented yet");
#[cfg(feature = "uspace")]
compile_error!("riscv32 M-mode user-space support is not implemented yet");
#[cfg(feature = "virtualization")]
compile_error!("riscv32 M-mode virtualization support is not implemented yet");
#[cfg(feature = "fp-simd")]
compile_error!("riscv32 M-mode floating-point context switching is not implemented yet");
