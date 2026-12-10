//! Allocator and clock shared by memory and block filesystems.

use core::time::Duration;

use ax_fs_ng::os::BlockTimeProvider;

pub(super) static TIME_PROVIDER: RuntimeTimeProvider = RuntimeTimeProvider;

pub(super) struct RuntimeTimeProvider;

impl BlockTimeProvider for RuntimeTimeProvider {
    fn wall_time(&self) -> Duration {
        ax_hal::time::wall_time()
    }

    fn monotonic_time(&self) -> Duration {
        ax_hal::time::monotonic_time()
    }
}

cfg_if::cfg_if! {
    if #[cfg(all(
        feature = "esp32p4",
        feature = "ramfs",
        not(feature = "fs"),
        target_arch = "riscv32",
        not(any(test, feature = "host-test"))
    ))] {
        #[path = "psram.rs"]
        mod psram;
        pub(super) use psram::{PAGE_PROVIDER, init_psram_page_pool};
    } else {
        use ax_alloc::UsageKind;
        use ax_fs_ng::{VfsError, VfsResult, os::{FsPage, FsPageProvider}};

        pub(super) static PAGE_PROVIDER: RuntimePageProvider = RuntimePageProvider;
        pub(super) struct RuntimePageProvider;

        impl FsPageProvider for RuntimePageProvider {
            fn alloc_page(&self) -> VfsResult<FsPage> {
                let addr = ax_alloc::global_allocator()
                    .alloc_pages(1, ax_fs_ng::os::memory::PAGE_SIZE, UsageKind::PageCache)
                    .map_err(|_| VfsError::NoMemory)?;
                // SAFETY: the allocator returns one owned, aligned page in the kernel mapping.
                Ok(unsafe { FsPage::from_raw(addr) })
            }

            fn dealloc_page(&self, page: FsPage) {
                ax_alloc::global_allocator().dealloc_pages(page.addr(), 1, UsageKind::PageCache);
            }

            fn virt_to_phys(&self, vaddr: usize) -> Option<usize> {
                Some(ax_hal::mem::virt_to_phys(ax_hal::mem::VirtAddr::from(vaddr)).as_usize())
            }
        }
    }
}
