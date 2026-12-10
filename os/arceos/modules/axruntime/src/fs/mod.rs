#[cfg(any(feature = "fs", feature = "ramfs"))]
mod memory;

#[cfg(any(feature = "fs", feature = "ramfs"))]
use memory::{PAGE_PROVIDER, TIME_PROVIDER};

cfg_if::cfg_if! {
    if #[cfg(feature = "fs")] {
        mod block;

        pub(crate) fn init(bootargs: Option<&str>) {
            block::init(bootargs);
        }

        #[cfg(all(feature = "smp", feature = "ipi"))]
        pub(crate) fn online_smp() {
            block::online_smp();
        }
    } else {
        pub(crate) fn init(_bootargs: Option<&str>) {
            #[cfg(feature = "ramfs")]
            {
                #[cfg(all(feature = "esp32p4", target_arch = "riscv32", not(any(test, feature = "host-test"))))]
                memory::init_psram_page_pool();
                ax_fs_ng::os::install_memory(&TIME_PROVIDER, &PAGE_PROVIDER);
                ax_fs_ng::root::init_memory_root(axfs_backends::memory::ramfs());
            }
        }

        #[cfg(all(feature = "smp", feature = "ipi"))]
        pub(crate) fn online_smp() {}
    }
}
