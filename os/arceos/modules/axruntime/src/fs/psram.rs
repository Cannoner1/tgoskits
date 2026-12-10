//! Dedicated RAMFS data-page pool for the ESP32-P4 external RAM bank.

use core::ptr::with_exposed_provenance_mut;

use ax_fs_ng::{
    VfsError, VfsResult,
    os::{FsPage, FsPageProvider, memory::PAGE_SIZE},
};

use crate::task::sync::RawSpinLock;

pub(in crate::fs) static PAGE_PROVIDER: PsramPageProvider = PsramPageProvider;
static POOL: RawSpinLock<Option<PagePool>> = RawSpinLock::new(None);

pub(in crate::fs) struct PsramPageProvider;

struct PagePool {
    start: usize,
    next: usize,
    end: usize,
    free_head: usize,
}

pub(in crate::fs) fn init_psram_page_pool() {
    match ax_hal::mem::init_ramfs_psram() {
        Ok(bank) => {
            let mut pool = POOL.lock_irqsave();
            assert!(pool.is_none(), "RAMFS PSRAM pool already initialized");
            let end = bank
                .base
                .checked_add(bank.size_bytes)
                .expect("bounded PSRAM bank");
            assert!(bank.base.is_multiple_of(PAGE_SIZE) && end.is_multiple_of(PAGE_SIZE));
            *pool = Some(PagePool {
                start: bank.base,
                next: bank.base,
                end,
                free_head: 0,
            });
            drop(pool);
            info!(
                "RAMFS PSRAM [{:#x}, {:#x}), {} MiB at {} MHz, vendor {:#x}, DQS {} {:?}",
                bank.base,
                end,
                bank.size_bytes / (1024 * 1024),
                bank.freq_mhz,
                bank.vendor_id,
                bank.dqs_phase,
                bank.delayline,
            );
        }
        Err(error) => {
            warn!("RAMFS PSRAM unavailable: {error:?}; file data allocations are disabled");
        }
    }
}

impl FsPageProvider for PsramPageProvider {
    fn alloc_page(&self) -> VfsResult<FsPage> {
        let mut guard = POOL.lock_irqsave();
        let pool = guard.as_mut().ok_or(VfsError::NoMemory)?;
        let addr = if pool.free_head != 0 {
            let addr = pool.free_head;
            // SAFETY: The free list is owned exclusively by the pool, and every
            // linked page has returned its unique FsPage token.
            pool.free_head = unsafe { with_exposed_provenance_mut::<usize>(addr).read() };
            addr
        } else if pool.next < pool.end {
            let addr = pool.next;
            pool.next += PAGE_SIZE;
            addr
        } else {
            return Err(VfsError::NoMemory);
        };
        // SAFETY: The platform mapped this bank for kernel access, and the lock
        // removed this aligned page from the pool before handing out ownership.
        Ok(unsafe { FsPage::from_raw(addr) })
    }

    fn dealloc_page(&self, page: FsPage) {
        let mut guard = POOL.lock_irqsave();
        let pool = guard
            .as_mut()
            .expect("PSRAM page must have an initialized pool");
        let addr = page.addr();
        assert!(addr >= pool.start && addr < pool.next && addr.is_multiple_of(PAGE_SIZE));
        // SAFETY: The page token is consumed here. Its first word becomes the
        // next free link until the pool hands out a fresh token for the page.
        unsafe { with_exposed_provenance_mut::<usize>(addr).write(pool.free_head) };
        pool.free_head = addr;
    }

    fn virt_to_phys(&self, vaddr: usize) -> Option<usize> {
        let guard = POOL.lock_irqsave();
        let pool = guard.as_ref()?;
        (pool.start..pool.end).contains(&vaddr).then_some(vaddr)
    }
}
