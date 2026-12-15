//! ROM direct boot handoff to ArceOS.

core::arch::global_asm!(include_str!("kernel_boot.S"), rust_entry = sym rust_entry);

pub(super) const CPU_COUNT: usize = if cfg!(feature = "smp") { 2 } else { 1 };

#[cfg(feature = "smp")]
core::arch::global_asm!(
    r#"
    .section .head.text.secondary, "ax"
    .option push
    .option norelax
    .balign 4
    .global __axplat_secondary_entry
    .type __axplat_secondary_entry, @function
__axplat_secondary_entry:
    csrci mstatus, 8
    fence iorw, iorw
    lla sp, __cpu1_stack_top
    tail {entry}
    .size __axplat_secondary_entry, . - __axplat_secondary_entry
    .option pop
    "#,
    entry = sym secondary_entry,
);

#[cfg(feature = "smp")]
extern "C" fn secondary_entry() -> ! {
    assert_eq!(crate::smp::current_cpu(), 1);
    // SAFETY: CPU1 entered M-mode with its own stack and local IRQs masked.
    unsafe { crate::runtime::init_trap() };
    crate::smp::clear_boot_entry();
    bind_cpu_area(1);
    crate::smp::mark_entered();
    ax_plat::call_secondary_main(1)
}

extern "C" fn rust_entry() -> ! {
    assert!(crate::supported_revision(), "ESP32-P4 v3.x required");
    // SAFETY: The ROM entry has masked MIE and only CPU0 has entered the image.
    unsafe { crate::runtime::init_trap() };
    // SAFETY: Only CPU0 is active and no watchdog consumer has been started.
    assert!(unsafe { crate::release_boot_watchdogs() });
    crate::uart::announce_boot();
    init_percpu_layout();
    bind_cpu_area(0);
    unsafe extern "Rust" {
        fn __axplat_main(cpu_id: usize, arg: usize) -> !;
    }
    // SAFETY: CPU0 enters once after the stack, BSS and CPU area are ready.
    unsafe { __axplat_main(0, 0) }
}

/// Publishes the runtime CPU areas before either CPU binds its local state.
fn init_percpu_layout() {
    use core::{num::NonZeroU32, ptr::NonNull};

    unsafe extern "C" {
        static __percpu_runtime_start: u8;
        static __percpu_runtime_stride_end: u8;
    }
    let start = core::ptr::addr_of!(__percpu_runtime_start) as usize;
    let end = core::ptr::addr_of!(__percpu_runtime_stride_end) as usize;
    let stride = end
        .checked_sub(start)
        .expect("per-CPU runtime area bounds must be ordered");
    let region = ax_percpu::PerCpuRegion::new(
        NonNull::new(start as *mut u8).expect("per-CPU runtime area must not be null"),
        stride,
        NonZeroU32::new(CPU_COUNT as u32).expect("the ESP32-P4 has a boot CPU"),
    );
    // SAFETY: the linker script reserves this exclusively owned, writable and
    // template-aligned area for the image lifetime; no CPU has bound it yet.
    unsafe { ax_percpu::initialize_layout(region) }
        .expect("per-CPU layout initialization must succeed");
}

fn bind_cpu_area(cpu_id: u32) {
    let area = ax_percpu::area(ax_percpu::CpuIndex::from_u32(cpu_id).unwrap())
        .expect("boot CPU area must exist");
    // SAFETY: each offline hart claims its own initialized area once, with
    // local IRQs still masked and before scheduling can migrate execution.
    unsafe { cpu_local::install_cpu_area(area.cpu_area().expect("CPU area prefix must be valid")) }
        .expect("CPU-local area installation must succeed");
}

mod boot_info {
    use ax_plat::mem::VirtAddr;

    /// A boot payload physical range reported to axhal.
    #[derive(Clone, Copy, Debug, Eq, PartialEq)]
    pub struct PhysicalRange {
        /// Physical start address of the range.
        pub start: u64,
        /// Length of the range in bytes.
        pub len: u64,
    }

    /// Returns the boot stack reserved by the platform linker script.
    pub fn boot_stack_bounds(cpu_idx: usize) -> (VirtAddr, usize) {
        unsafe extern "C" {
            static __cpu0_stack: u8;
            static __cpu0_stack_top: u8;
            #[cfg(feature = "smp")]
            static __cpu1_stack: u8;
            #[cfg(feature = "smp")]
            static __cpu1_stack_top: u8;
        }
        let (start, end) = match cpu_idx {
            0 => (&raw const __cpu0_stack, &raw const __cpu0_stack_top),
            #[cfg(feature = "smp")]
            1 => (&raw const __cpu1_stack, &raw const __cpu1_stack_top),
            _ => panic!("invalid ESP32-P4 CPU index {cpu_idx}"),
        };
        (VirtAddr::from(start.addr()), end.addr() - start.addr())
    }

    /// This platform has no firmware-provided boot arguments.
    pub fn bootargs() -> Option<&'static str> {
        None
    }

    /// No external boot payload is installed by the ROM direct boot path.
    pub fn initramfs_range() -> Option<super::InitramfsRange> {
        None
    }

    /// No external boot payload is installed by the ROM direct boot path.
    pub fn take_initramfs_range() -> Option<super::Initramfs> {
        None
    }

    /// No trusted firmware entropy source exists on this boot path.
    pub fn boot_entropy() -> Option<[u8; 32]> {
        None
    }
}

pub use boot_info::{PhysicalRange, boot_entropy, boot_stack_bounds, bootargs};

/// The validated, reserved physical range of a boot payload.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InitramfsRange {
    /// Physical start address of the payload.
    pub start: usize,
    /// Physical end address of the payload.
    pub end: usize,
    /// Whether the payload pages may be returned to the allocator after use.
    pub reclaimable: bool,
}

pub use boot_info::initramfs_range;

/// Unique boot payload ownership.
///
/// The boot path does not install a payload, so this type cannot
/// be constructed outside the platform crate.
#[derive(Debug)]
pub struct Initramfs(());

impl Initramfs {
    /// Returns the immutable payload bytes.
    pub fn bytes(&self) -> &[u8] {
        &[]
    }

    /// Consumes the owner and hands over reclaimable pages.
    pub fn finish(self) -> Option<InitramfsReclaim> {
        None
    }
}

pub use boot_info::take_initramfs_range;

/// One-shot transfer of boot payload pages to the allocator.
///
/// The boot path does not install a payload, so this type cannot
/// be constructed outside the platform crate.
#[derive(Debug)]
pub struct InitramfsReclaim(());

impl InitramfsReclaim {
    /// Returns the physical range owned by this transfer.
    pub fn range(&self) -> PhysicalRange {
        unreachable!("ESP32-P4 has no boot payload to reclaim")
    }

    /// # Safety
    /// The complete range must have been successfully transferred to the
    /// allocator. This platform never constructs the value, so a future boot
    /// payload path must uphold that contract before calling this method.
    pub unsafe fn complete(self) {
        unreachable!("ESP32-P4 has no boot payload to complete")
    }
}
