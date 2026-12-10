//! # The ArceOS Standard Library
//!
//! The [ArceOS] Standard Library is a mini-std library, with an interface similar
//! to rust [std], but calling the functions directly in ArceOS modules, instead
//! of using libc and system calls.
//!
//! ## Cargo Features
//!
//! - CPU
//!     - `smp`: Enable SMP (symmetric multiprocessing) support.
//!     - `fp-simd`: Enable floating point and SIMD support.
//! - Interrupts:
//!     - Interrupt handling is always available.
//! - Memory
//!     - `alloc`: Enable dynamic memory allocation.
//!     - `paging`: Enable page table manipulation.
//!     - `tls`: Enable thread-local storage.
//!     - `arceos-bare`: Minimal freestanding baseline without paging, TLS or fd.
//!       On ESP32-P4, `smp` adds the platform's second HP core.
//! - Task management
//!     - Multi-threading and timer-driven scheduling are always available.
//! - Upperlayer stacks
//!     - `fs`: Enable file system support.
//!     - `ext4fs`: Enable the ext4 filesystem.
//!     - `fatfs`: Enable the FAT filesystem.
//!     - `net`: Enable networking support.
//!     - `dns`: Enable DNS lookup support.
//!     - `display`: Enable graphics support.
//! - Device drivers are selected directly through `ax-driver/*` features by
//!   board configurations.
//!
//! [ArceOS]: https://github.com/arceos-org/arceos

#![cfg_attr(all(not(test), not(doc)), no_std)]
#![cfg_attr(doc, feature(doc_cfg))]

#[cfg(all(
    feature = "arceos-bare",
    any(feature = "paging", feature = "tls", feature = "fd")
))]
compile_error!(
    "arceos-bare requires ax-std with default-features = false and excludes paging/TLS/fd"
);

#[cfg(all(
    feature = "arceos-bare",
    feature = "smp",
    not(all(feature = "esp32p4", target_arch = "riscv32"))
))]
compile_error!("arceos-bare only supports SMP on the ESP32-P4 RV32 platform");

extern crate alloc;
extern crate ax_driver as _;

#[cfg(feature = "alloc")]
#[doc(no_inline)]
pub use alloc::{boxed, collections, format, string, vec};
#[doc(no_inline)]
pub use core::{arch, cell, cmp, hint, marker, mem, ops, ptr, slice, str};

#[macro_use]
mod macros;
mod error;

pub use error::{StdError, StdResult};

pub mod env;
pub mod io;
pub mod os;
pub mod process;
pub mod rtos;
pub mod sync;
pub mod thread;
pub mod time;

#[cfg(any(feature = "fs", feature = "ramfs"))]
pub mod fs;
#[cfg(feature = "net")]
pub mod net;
