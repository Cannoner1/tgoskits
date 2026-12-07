//! ESP32-P4 static ArceOS platform, HP CPU0 only.

use core::{
    arch::{asm, global_asm},
    mem::{offset_of, size_of},
};

use ax_plat::{
    console::{
        ConsoleDeviceIdError, ConsoleDeviceIdResult, ConsoleHandoffResult, ConsoleIf,
        ConsoleIrqEvent,
    },
    cpu::CpuTopologyIf,
    impl_plat_interface,
    init::InitIf,
    irq::{
        CPU_LOCAL_IRQ_DOMAIN, HwIrq, IpiTarget, IrqAffinity, IrqError, IrqId, IrqIf, IrqOrigin,
        IrqSource, IrqTrigger, TrapVector,
    },
    mem::{
        CpuSharedMemoryModel, DCacheOp, IomapAttrs, IomapDecision, IomapError, MemIf, PhysAddr,
        RawRange, StageOneTlbDomain, VirtAddr, VirtAddrRange, VirtualAddressSpaceError,
        VirtualAddressSpaceLayout,
    },
    platform::PlatformInfoIf,
    power::PowerIf,
    time::{SchedulerClockStability, TimeIf},
};

use crate::{clic::{self, TIMER_IRQ, UART0_IRQ}, uart};

struct PlatformInfoImpl;

#[impl_plat_interface]
impl PlatformInfoIf for PlatformInfoImpl {
    fn platform_name() -> &'static str {
        "esp32p4"
    }
}

struct InitIfImpl;

#[impl_plat_interface]
impl InitIf for InitIfImpl {
    fn init_early(cpu_id: usize, _arg: usize) {
        clic::setup_irq_routes();
        // SAFETY: platform entry bound this CPU area before ax-runtime calls
        // init_early; the scheduler and local IRQs are still offline.
        unsafe { ax_plat::time::init_scheduler_clock(cpu_id) }
            .unwrap_or_else(|error| panic!("failed to initialize scheduler clock: {error}"));
    }

    fn init_later(_cpu_id: usize, _arg: usize) {}
}

struct MemIfImpl;

#[impl_plat_interface]
impl MemIf for MemIfImpl {
    fn cpu_shared_memory_model() -> CpuSharedMemoryModel {
        CpuSharedMemoryModel::Coherent
    }

    fn stage_one_tlb_domain() -> StageOneTlbDomain {
        StageOneTlbDomain::Unavailable
    }

    fn phys_ram_ranges() -> &'static [RawRange] {
        ram_ranges()
    }

    fn reserved_phys_ram_ranges() -> &'static [RawRange] {
        &[]
    }

    fn mmio_ranges() -> &'static [RawRange] {
        &[(0x2080_0000, 0x20_000), (0x5000_0000, 0x20_0000)]
    }

    fn prepare_iomap(
        addr: PhysAddr,
        size: usize,
        attrs: IomapAttrs,
    ) -> Result<IomapDecision, IomapError> {
        if size == 0 || addr.as_usize().checked_add(size).is_none() {
            return Err(IomapError::InvalidInput);
        }
        let supported = IomapAttrs::DEVICE | IomapAttrs::CACHEABLE;
        if attrs.bits() & !supported.bits() != 0 {
            return Err(IomapError::Unsupported);
        }
        // The bare-metal port has no page tables, so every valid address is
        // already reachable through the identity mapping.
        Ok(IomapDecision::UseGeneric(addr))
    }

    fn phys_to_virt(paddr: PhysAddr) -> VirtAddr {
        paddr.as_usize().into()
    }

    fn virt_to_phys(vaddr: VirtAddr) -> PhysAddr {
        vaddr.as_usize().into()
    }

    fn virtual_address_space() -> Result<VirtualAddressSpaceLayout, VirtualAddressSpaceError> {
        // This platform has no user address space; the kernel runs on the
        // identity-mapped RAM window. Keep the user range empty instead of
        // claiming the MMIO apertures as user memory.
        let user = VirtAddrRange::try_from(0usize..0usize)
            .map_err(|()| VirtualAddressSpaceError::InvalidRange)?;
        let kernel = VirtAddrRange::try_from(0x4000_0000usize..0x5020_0000usize)
            .map_err(|()| VirtualAddressSpaceError::InvalidRange)?;
        VirtualAddressSpaceLayout::try_new(user, kernel)
    }

    fn user_aspace_needs_kernel_mappings() -> bool {
        false
    }

    fn dcache_range(_op: DCacheOp, _addr: VirtAddr, _size: usize) {}

    fn dma_coherent_before_map_uncached(_addr: VirtAddr, _size: usize) {}

    fn dma_coherent_before_unmap_uncached(_addr: VirtAddr, _size: usize) {}

    fn dma_coherent_after_mapping_update() {}
}

struct ConsoleIfImpl;

#[impl_plat_interface]
impl ConsoleIf for ConsoleIfImpl {
    fn write_bytes(bytes: &[u8]) {
        crate::write_bytes(bytes);
    }

    fn read_bytes(bytes: &mut [u8]) -> usize {
        // Keep the FIFO count and bounded drain indivisible on HP CPU0.
        with_irqs_masked(|| uart::read_bytes(bytes))
    }

    fn device_id() -> ConsoleDeviceIdResult {
        Err(ConsoleDeviceIdError::NotSpecified)
    }

    fn begin_runtime_handoff() -> ConsoleHandoffResult {
        // UART0 stays HAL-owned. The raw console runtime claims its RX IRQ
        // separately without transferring the UART to an rdrive device.
        Err(ax_plat::console::ConsoleHandoffError::InvalidState)
    }

    fn commit_runtime_handoff() -> ConsoleHandoffResult {
        Err(ax_plat::console::ConsoleHandoffError::InvalidState)
    }

    fn rollback_runtime_handoff() -> ConsoleHandoffResult {
        Err(ax_plat::console::ConsoleHandoffError::InvalidState)
    }

    fn fail_runtime_handoff_closed() {
        // No handoff can be started, so there is no open early path to close.
    }

    fn irq_num() -> Option<IrqId> {
        Some(IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(UART0_IRQ as u32)))
    }

    fn set_input_irq_enabled(enabled: bool) {
        with_irqs_masked(|| uart::set_rx_irq_enabled(enabled));
    }

    fn handle_irq() -> ConsoleIrqEvent {
        uart::handle_rx_irq()
    }
}

struct PowerIfImpl;

#[impl_plat_interface]
impl PowerIf for PowerIfImpl {
    fn system_off() -> ! {
        park()
    }

    fn system_reset() -> ! {
        park()
    }

    fn cpu_num() -> usize {
        1
    }
}

struct CpuTopologyImpl;

#[impl_plat_interface]
impl CpuTopologyIf for CpuTopologyImpl {
    fn resolve_cpu_index(hardware_id: usize) -> Option<usize> {
        (hardware_id == 0).then_some(0)
    }

    fn cpu_capacity(cpu_index: usize) -> Option<u16> {
        (cpu_index == 0).then_some(1024)
    }
}

struct TimeIfImpl;

#[impl_plat_interface]
impl TimeIf for TimeIfImpl {
    fn current_ticks() -> u64 {
        current_ticks()
    }

    fn ticks_to_nanos(ticks: u64) -> u64 {
        ticks.saturating_mul(125) / 2
    }

    fn scheduler_clock_raw_nanos() -> u64 {
        Self::ticks_to_nanos(current_ticks())
    }

    fn nanos_to_ticks(nanos: u64) -> u64 {
        nanos / 125 * 2 + nanos % 125 * 2 / 125
    }

    fn scheduler_clock_stability() -> SchedulerClockStability {
        SchedulerClockStability::Stable
    }

    fn epochoffset_nanos() -> u64 {
        0
    }

    fn irq_num() -> IrqId {
        IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(TIMER_IRQ as u32))
    }

    fn set_oneshot_timer(deadline_ns: u64) {
        // A fractional SYSTIMER tick must not make the comparator fire before its deadline.
        let ticks = deadline_ns / 125 * 2 + (deadline_ns % 125 * 2).div_ceil(125);
        with_irqs_masked(|| clic::program_oneshot(ticks));
    }

    fn oneshot_timer_requires_irq_quiesce() -> bool {
        true
    }

    fn resume_oneshot_timer(deadline_ns: u64) {
        Self::set_oneshot_timer(deadline_ns);
    }

    fn cancel_oneshot_timer() {
        with_irqs_masked(clic::cancel_oneshot);
    }
}

struct IrqIfImpl;

#[impl_plat_interface]
impl IrqIf for IrqIfImpl {
    fn prepare(_vector: TrapVector) {}

    fn init_boot_irqs(_cpu_id: usize) -> Result<(), IrqError> {
        Ok(())
    }

    fn set_enable(irq: IrqId, enabled: bool) -> Result<(), IrqError> {
        let vector = irq.hwirq.0 as usize;
        if irq.domain != CPU_LOCAL_IRQ_DOMAIN || !matches!(vector, TIMER_IRQ | UART0_IRQ) {
            return Err(IrqError::Unsupported);
        }
        clic::set_line(vector, enabled);
        Ok(())
    }

    fn set_trigger(_irq: IrqId, _trigger: IrqTrigger) -> Result<(), IrqError> {
        Err(IrqError::Unsupported)
    }

    fn set_affinity(irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
        // The board routes UART0 statically to CPU0. A fixed CPU0 request
        // confirms that route without modifying an active level interrupt.
        if Some(irq) == <ConsoleIfImpl as ConsoleIf>::irq_num()
            && matches!(affinity, IrqAffinity::Any | IrqAffinity::Fixed(ax_plat::irq::CpuId(0)))
        {
            return Ok(());
        }
        Err(IrqError::Unsupported)
    }

    fn handle(vector: TrapVector, origin: IrqOrigin) -> Option<IrqId> {
        if !matches!(vector.0, TIMER_IRQ | UART0_IRQ) {
            return None;
        }
        let irq = IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(vector.0 as u32));
        ax_plat::irq::dispatch_irq_on(
            irq,
            ax_plat::irq::CpuId(ax_plat::percpu::this_cpu_id()),
            origin,
        );
        Some(irq)
    }

    fn send_ipi(_irq_num: IrqId, _target: IpiTarget) -> Result<(), IrqError> {
        Err(IrqError::Unsupported)
    }

    fn ipi_irq() -> IrqId {
        IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(3))
    }

    fn resolve_source(_source: IrqSource) -> Result<IrqId, IrqError> {
        Err(IrqError::Unsupported)
    }

    fn resolve_percpu(hwirq: HwIrq) -> Result<IrqId, IrqError> {
        Ok(IrqId::new(CPU_LOCAL_IRQ_DOMAIN, hwirq))
    }
}

fn ram_ranges() -> &'static [RawRange] {
    static FREE: ax_lazyinit::OnceLock<[RawRange; 1]> = ax_lazyinit::OnceLock::new();
    unsafe extern "C" {
        static __kernel_code_end: u8;
        static __heap_limit: u8;
    }
    FREE.call_once(|| {
        let start = core::ptr::addr_of!(__kernel_code_end) as usize;
        let end = core::ptr::addr_of!(__heap_limit) as usize;
        [(start, end - start)]
    })
}

fn current_ticks() -> u64 {
    // SYSTIMER has a shared snapshot latch even on this single CPU.
    with_irqs_masked(clic::counter)
}

fn with_irqs_masked<T>(f: impl FnOnce() -> T) -> T {
    let status: usize;
    // SAFETY: Save and clear only this hart's MIE bit, with a compiler memory barrier.
    unsafe { asm!("csrrci {}, mstatus, 8", out(reg) status, options(nostack)) };
    let result = f();
    if status & 8 != 0 {
        // SAFETY: Release the IRQ exclusion only if the caller owned enabled IRQs.
        unsafe { asm!("fence iorw, iorw", "csrsi mstatus, 8", options(nostack)) };
    }
    result
}

fn park() -> ! {
    // SAFETY: Terminal path; prevent further IRQ delivery.
    unsafe { asm!("csrci mstatus, 8", options(nostack)) };
    loop {
        // SAFETY: CPU0 is no longer servicing work.
        unsafe { asm!("wfi", options(nostack)) };
    }
}

use ax_cpu::context::UserRegisters as TrapFrame;
const _: () = {
    assert!(size_of::<TrapFrame>() == 144);
    assert!(offset_of!(TrapFrame, regs) == 0);
    assert!(offset_of!(TrapFrame, mstatus) == 128);
    assert!(offset_of!(TrapFrame, mepc) == 132);
    assert!(offset_of!(TrapFrame, mcause) == 136);
    assert!(offset_of!(TrapFrame, mtval) == 140);
};

global_asm!(include_str!("kernel_trap.S"), trap_handler = sym trap_handler);
unsafe extern "C" {
    fn __axplat_trap_vector();
}

/// Install the boot CPU's CLIC non-vectored machine trap entry.
///
/// # Safety
/// Call once from validated v3.x M-mode startup on CPU0 with MIE off and CPU1 parked.
pub(super) unsafe fn init_trap() {
    let entry = __axplat_trap_vector as *const () as usize | 3;
    // SAFETY: CPU0 boot owns mtvec and mintthresh; MIE is off and the vector is aligned.
    unsafe { asm!("csrw mtvec, {}", "csrwi 0x347, 31", in(reg) entry, options(nostack)) };
}

extern "C" fn trap_handler(frame: &TrapFrame) {
    let vector = frame.mcause & 0x3f;
    if frame.mcause >> 31 != 0 && matches!(vector, TIMER_IRQ | UART0_IRQ) {
        ax_cpu::trap::dispatch_irq(vector, frame.origin(), Some(frame.interrupted_context()));
    } else {
        panic!(
            "P4 trap: cause={:#x} pc={:#x} mtval={:#x}",
            frame.mcause,
            frame.ip(),
            frame.mtval
        );
    }
}
