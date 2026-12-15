//! ESP32-P4 static ArceOS platform, for both HP cores.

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

#[cfg(feature = "smp")]
use crate::smp::{self, IPI_IRQ};
use crate::{
    cache,
    clic::{self, TIMER_IRQ, UART0_IRQ},
    kernel_boot::CPU_COUNT,
    sync::with_irqs_masked,
    uart,
};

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
        // Keep the ROM clock configuration while executing from mapped flash.
        clic::setup_primary_irq_routes();
        // SAFETY: platform entry bound this CPU area before ax-runtime calls
        // init_early; the scheduler and local IRQs are still offline.
        unsafe { ax_plat::time::init_scheduler_clock(cpu_id) }
            .unwrap_or_else(|error| panic!("failed to initialize scheduler clock: {error}"));
    }

    #[cfg(feature = "smp")]
    fn init_early_secondary(cpu_id: usize) {
        ax_plat::irq::init_secondary_boot_irqs(cpu_id)
            .unwrap_or_else(|error| panic!("failed to initialize CPU{cpu_id} IRQs: {error}"));
        // SAFETY: CPU1 has bound its local area and remains offline with IRQs masked.
        unsafe { ax_plat::time::init_scheduler_clock(cpu_id) }.unwrap_or_else(|error| {
            panic!("failed to initialize CPU{cpu_id} scheduler clock: {error}")
        });
    }

    fn init_later(_cpu_id: usize, _arg: usize) {
        // ROM direct boot supplies neither an FDT nor ACPI tables.
        rdrive::init(rdrive::Platform::Static)
            .expect("failed to initialize ESP32-P4 device registry");
    }

    #[cfg(feature = "smp")]
    fn init_later_secondary(_cpu_id: usize) {}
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
        let start = addr.as_usize();
        let end = start.checked_add(size).ok_or(IomapError::InvalidInput)?;
        if size == 0 {
            return Err(IomapError::InvalidInput);
        }
        if attrs == IomapAttrs::DEVICE
            && Self::mmio_ranges()
                .iter()
                .any(|&(base, len)| start >= base && end <= base + len)
        {
            return Ok(IomapDecision::Mapped(Self::phys_to_virt(addr)));
        }
        Err(IomapError::Unsupported)
    }

    fn phys_to_virt(paddr: PhysAddr) -> VirtAddr {
        paddr.as_usize().into()
    }

    fn virt_to_phys(vaddr: VirtAddr) -> PhysAddr {
        cache::physical_address(vaddr.as_usize()).into()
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

    fn dcache_range(op: DCacheOp, addr: VirtAddr, size: usize) {
        cache::sync(op, addr.as_usize(), size);
    }

    fn dma_coherent_alias(paddr: PhysAddr, size: usize) -> Option<VirtAddr> {
        cache::uncached_alias(paddr.as_usize(), size).map(VirtAddr::from)
    }

    fn dma_coherent_before_map_uncached(addr: VirtAddr, size: usize) {
        Self::dcache_range(DCacheOp::CleanInvalidate, addr, size);
    }

    fn dma_coherent_before_unmap_uncached(addr: VirtAddr, size: usize) {
        Self::dcache_range(DCacheOp::Invalidate, addr, size);
    }

    fn dma_coherent_after_mapping_update() {
        cache::fence();
    }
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
    #[cfg(feature = "smp")]
    fn cpu_boot(cpu_id: usize) {
        assert_eq!(cpu_id, 1, "only ESP32-P4 HP Core 1 can be started");
        smp::boot_cpu1();
    }

    fn system_off() -> ! {
        park()
    }

    fn system_reset() -> ! {
        park()
    }

    fn cpu_num() -> usize {
        CPU_COUNT
    }
}

struct CpuTopologyImpl;

#[impl_plat_interface]
impl CpuTopologyIf for CpuTopologyImpl {
    fn resolve_cpu_index(hardware_id: usize) -> Option<usize> {
        (hardware_id < CPU_COUNT).then_some(hardware_id)
    }

    fn cpu_capacity(cpu_index: usize) -> Option<u16> {
        (cpu_index < CPU_COUNT).then_some(1024)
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
        clic::program_oneshot(ticks);
    }

    fn oneshot_timer_requires_irq_quiesce() -> bool {
        true
    }

    fn resume_oneshot_timer(deadline_ns: u64) {
        Self::set_oneshot_timer(deadline_ns);
    }

    fn cancel_oneshot_timer() {
        clic::cancel_oneshot();
    }
}

struct IrqIfImpl;

#[impl_plat_interface]
impl IrqIf for IrqIfImpl {
    fn prepare(_vector: TrapVector) {}

    fn init_boot_irqs(_cpu_id: usize) -> Result<(), IrqError> {
        Ok(())
    }

    #[cfg(feature = "smp")]
    fn init_secondary_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
        if cpu_id != 1 || smp::current_cpu() != cpu_id {
            return Err(IrqError::InvalidCpu);
        }
        clic::setup_secondary_irq_routes();
        Ok(())
    }

    fn set_enable(irq: IrqId, enabled: bool) -> Result<(), IrqError> {
        let vector = irq.hwirq.0 as usize;
        if irq.domain != CPU_LOCAL_IRQ_DOMAIN || !local_irq_supported(vector) {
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
            && matches!(
                affinity,
                IrqAffinity::Any | IrqAffinity::Fixed(ax_plat::irq::CpuId(0))
            )
        {
            return Ok(());
        }
        Err(IrqError::Unsupported)
    }

    fn handle(vector: TrapVector, origin: IrqOrigin) -> Option<IrqId> {
        if !local_irq_supported(vector.0) {
            return None;
        }
        let irq = IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(vector.0 as u32));
        let cpu = ax_plat::irq::CpuId(ax_plat::percpu::this_cpu_id());
        #[cfg(feature = "smp")]
        if vector.0 == IPI_IRQ {
            ax_plat::irq::dispatch_ipi_irq_on(irq, cpu, origin, || smp::clear_ipi(cpu.0));
            return Some(irq);
        }
        ax_plat::irq::dispatch_irq_on(irq, cpu, origin);
        Some(irq)
    }

    #[cfg(feature = "smp")]
    fn send_ipi(irq_num: IrqId, target: IpiTarget) -> Result<(), IrqError> {
        if irq_num != Self::ipi_irq() {
            return Err(IrqError::InvalidIrq);
        }
        let cpu_id = match target {
            IpiTarget::Current => smp::current_cpu(),
            IpiTarget::Cpu(cpu) => {
                if cpu.0 >= CPU_COUNT {
                    return Err(IrqError::InvalidCpu);
                }
                if !ax_plat::irq::is_cpu_online(cpu.0) {
                    return Err(IrqError::CpuOffline);
                }
                cpu.0
            }
        };
        smp::signal_ipi(cpu_id);
        Ok(())
    }

    #[cfg(not(feature = "smp"))]
    fn send_ipi(_irq_num: IrqId, _target: IpiTarget) -> Result<(), IrqError> {
        Err(IrqError::Unsupported)
    }

    fn ipi_irq() -> IrqId {
        #[cfg(feature = "smp")]
        let vector = IPI_IRQ as u32;
        #[cfg(not(feature = "smp"))]
        let vector = 3;
        IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(vector))
    }

    fn resolve_source(_source: IrqSource) -> Result<IrqId, IrqError> {
        Err(IrqError::Unsupported)
    }

    fn resolve_percpu(hwirq: HwIrq) -> Result<IrqId, IrqError> {
        Ok(IrqId::new(CPU_LOCAL_IRQ_DOMAIN, hwirq))
    }
}

fn local_irq_supported(vector: usize) -> bool {
    #[cfg(feature = "smp")]
    if vector == IPI_IRQ {
        return true;
    }
    vector == TIMER_IRQ || (vector == UART0_IRQ && crate::smp::current_cpu() == 0)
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
    clic::counter()
}

fn park() -> ! {
    // SAFETY: Terminal path; prevent further IRQ delivery.
    unsafe { asm!("csrci mstatus, 8", options(nostack)) };
    loop {
        // SAFETY: The calling HP core is no longer servicing work.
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

/// Install the calling HP core's CLIC non-vectored machine trap entry.
///
/// # Safety
/// Call once per HP core from validated v3.x M-mode startup with local MIE off.
pub(super) unsafe fn init_trap() {
    let entry = __axplat_trap_vector as *const () as usize | 3;
    // SAFETY: Both CSRs are core-local; MIE is off and the vector is aligned.
    unsafe { asm!("csrw mtvec, {}", "csrwi 0x347, 31", in(reg) entry, options(nostack)) };
}

extern "C" fn trap_handler(frame: &TrapFrame) {
    let vector = frame.mcause & 0xfff;
    if frame.mcause >> 31 != 0 && local_irq_supported(vector) {
        ax_cpu::trap::dispatch_irq(vector, frame.origin(), Some(frame.interrupted_context()));
    } else {
        crate::clock::trace_hex(
            b"trap cache",
            crate::read_reg(0x3ff1_0098),
            crate::read_reg(0x3ff1_009c),
            crate::read_reg(0x3ff1_0004),
        );
        crate::clock::trace_hex(
            b"trap fail",
            crate::read_reg(0x3ff1_0234),
            crate::read_reg(0x3ff1_0168),
            crate::read_reg(0x3ff1_0394),
        );
        crate::clock::trace_hex(
            b"trap clk",
            crate::read_reg(0x500e_6030),
            crate::read_reg(0x5011_1040),
            crate::read_reg(0x500e_6004),
        );
        crate::clock::trace_hex(
            b"trap bus",
            crate::read_reg(0x500e_6008),
            crate::read_reg(0x500e_600c),
            crate::read_reg(0x5011_5028),
        );
        crate::clock::trace_hex(
            b"trap ldo",
            crate::read_reg(0x5011_51c0),
            crate::read_reg(0x5011_51c4),
            crate::read_reg(0x5011_51d0),
        );
        panic!(
            "P4 trap: cause={:#x} pc={:#x} mtval={:#x}",
            frame.mcause,
            frame.ip(),
            frame.mtval
        );
    }
}
