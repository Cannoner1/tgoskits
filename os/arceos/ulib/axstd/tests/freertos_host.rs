#![cfg(feature = "host-test")]

use core::{cell::Cell, ffi::c_void, ptr};
use std::alloc::{GlobalAlloc, Layout, System};

use ax_std::rtos::freertos;

struct TrackingAllocator;

thread_local! {
    static TRACK_ALLOCATIONS: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
    static DEALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

// SAFETY: delegates directly to the process System allocator while recording
// per-thread allocation/deallocation counts when tracking is enabled.
unsafe impl GlobalAlloc for TrackingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK_ALLOCATIONS.with(|tracking| {
            if tracking.get() {
                ALLOCATIONS.with(|count| count.set(count.get() + 1));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        TRACK_ALLOCATIONS.with(|tracking| {
            if tracking.get() {
                DEALLOCATIONS.with(|count| count.set(count.get() + 1));
            }
        });
        unsafe { System.dealloc(pointer, layout) };
    }
}

#[global_allocator]
static TEST_ALLOCATOR: TrackingAllocator = TrackingAllocator;

fn measure_heap_activity<R>(f: impl FnOnce() -> R) -> (R, usize, usize) {
    ALLOCATIONS.with(|c| c.set(0));
    DEALLOCATIONS.with(|c| c.set(0));
    TRACK_ALLOCATIONS.with(|t| t.set(true));
    let result = f();
    TRACK_ALLOCATIONS.with(|t| t.set(false));
    let allocs = ALLOCATIONS.with(Cell::get);
    let deallocs = DEALLOCATIONS.with(Cell::get);
    (result, allocs, deallocs)
}

#[test]
fn freertos_queue_send_from_isr_performs_zero_heap_allocations() {
    assert!(freertos::x_queue_create(0, 8).is_null());
    assert!(freertos::x_queue_create(usize::MAX, 2).is_null());

    let queue = freertos::x_queue_create(4, core::mem::size_of::<u64>());
    assert!(!queue.is_null());

    let ((), allocs, deallocs) = measure_heap_activity(|| {
        let mut higher_woken = freertos::PD_FALSE;
        for val in 1u64..=4 {
            assert_eq!(
                unsafe {
                    freertos::x_queue_send_from_isr(
                        queue,
                        (&raw const val).cast::<c_void>(),
                        &raw mut higher_woken,
                    )
                },
                freertos::PD_PASS
            );
        }
        let overflow = 99u64;
        assert_eq!(
            unsafe {
                freertos::x_queue_send_from_isr(
                    queue,
                    (&raw const overflow).cast::<c_void>(),
                    &raw mut higher_woken,
                )
            },
            freertos::PD_FAIL
        );
        // Null destination buffer must fail before popping an item.
        assert_eq!(
            unsafe { freertos::x_queue_receive(queue, ptr::null_mut(), 0) },
            freertos::PD_FAIL
        );
        assert_eq!(unsafe { freertos::ux_queue_messages_waiting(queue) }, 4);

        for expected in 1u64..=4 {
            let mut out = 0u64;
            assert_eq!(
                unsafe { freertos::x_queue_receive(queue, (&raw mut out).cast::<c_void>(), 0) },
                freertos::PD_PASS
            );
            assert_eq!(out, expected);
        }
        assert_eq!(unsafe { freertos::ux_queue_messages_waiting(queue) }, 0);

        let reuse = 0xDEAD_BEEF_CAFE_BABEu64;
        assert_eq!(
            unsafe {
                freertos::x_queue_send_from_isr(
                    queue,
                    (&raw const reuse).cast::<c_void>(),
                    ptr::null_mut(),
                )
            },
            freertos::PD_PASS
        );
        let mut out = 0u64;
        assert_eq!(
            unsafe { freertos::x_queue_receive(queue, (&raw mut out).cast::<c_void>(), 0) },
            freertos::PD_PASS
        );
        assert_eq!(out, reuse);
    });

    unsafe { freertos::v_queue_delete(queue) };
    assert_eq!(
        allocs, 0,
        "xQueueSendFromISR and non-blocking xQueueReceive must not allocate on the heap"
    );
    assert_eq!(
        deallocs, 0,
        "xQueueSendFromISR and non-blocking xQueueReceive must not free on the heap"
    );

    // Zero-sized-item queues must also operate allocation-free.
    let zero_q = freertos::x_queue_create(2, 0);
    assert!(!zero_q.is_null());
    let ((), z_allocs, z_deallocs) = measure_heap_activity(|| {
        assert_eq!(
            unsafe { freertos::x_queue_send_from_isr(zero_q, ptr::null(), ptr::null_mut()) },
            freertos::PD_PASS
        );
        assert_eq!(
            unsafe { freertos::x_queue_send_from_isr(zero_q, ptr::null(), ptr::null_mut()) },
            freertos::PD_PASS
        );
        assert_eq!(
            unsafe { freertos::x_queue_send_from_isr(zero_q, ptr::null(), ptr::null_mut()) },
            freertos::PD_FAIL
        );
        assert_eq!(
            unsafe { freertos::x_queue_receive(zero_q, ptr::null_mut(), 0) },
            freertos::PD_PASS
        );
        assert_eq!(
            unsafe { freertos::x_queue_receive(zero_q, ptr::null_mut(), 0) },
            freertos::PD_PASS
        );
        assert_eq!(
            unsafe { freertos::x_queue_receive(zero_q, ptr::null_mut(), 0) },
            freertos::PD_FAIL
        );
    });
    unsafe { freertos::v_queue_delete(zero_q) };
    assert_eq!(z_allocs, 0);
    assert_eq!(z_deallocs, 0);
}

#[test]
fn freertos_binary_and_counting_semaphores_enforce_upper_bounds() {
    assert!(freertos::x_semaphore_create_counting(0, 0).is_null());
    assert!(freertos::x_semaphore_create_counting(2, 3).is_null());

    let bin = freertos::x_semaphore_create_binary();
    assert!(!bin.is_null());
    let ((), b_allocs, b_deallocs) = measure_heap_activity(|| {
        assert_eq!(
            unsafe { freertos::x_semaphore_take(bin, 0) },
            freertos::PD_FALSE
        );
        assert_eq!(
            unsafe { freertos::x_semaphore_give(bin) },
            freertos::PD_TRUE
        );
        assert_eq!(
            unsafe { freertos::x_semaphore_give(bin) },
            freertos::PD_FALSE
        );
        assert_eq!(
            unsafe { freertos::x_semaphore_give_from_isr(bin, ptr::null_mut()) },
            freertos::PD_FALSE
        );
        assert_eq!(
            unsafe { freertos::x_semaphore_take(bin, 0) },
            freertos::PD_TRUE
        );
        assert_eq!(
            unsafe { freertos::x_semaphore_take(bin, 0) },
            freertos::PD_FALSE
        );
        let mut higher_woken = freertos::PD_FALSE;
        assert_eq!(
            unsafe { freertos::x_semaphore_give_from_isr(bin, &raw mut higher_woken) },
            freertos::PD_TRUE
        );
        assert_eq!(
            higher_woken,
            freertos::PD_FALSE,
            "xSemaphoreGiveFromISR must leave higher_priority_task_woken false when no waiter was \
             woken"
        );
        // Preserving an already-true caller flag matches FreeRTOS sticky ISR convention.
        let mut sticky_woken = freertos::PD_TRUE;
        assert_eq!(
            unsafe { freertos::x_semaphore_take(bin, 0) },
            freertos::PD_TRUE
        );
        assert_eq!(
            unsafe { freertos::x_semaphore_give_from_isr(bin, &raw mut sticky_woken) },
            freertos::PD_TRUE
        );
        assert_eq!(sticky_woken, freertos::PD_TRUE);
        assert_eq!(
            unsafe { freertos::x_semaphore_take(bin, 0) },
            freertos::PD_TRUE
        );
    });
    unsafe { freertos::v_semaphore_delete(bin) };
    assert_eq!(b_allocs, 0);
    assert_eq!(b_deallocs, 0);

    let cnt = freertos::x_semaphore_create_counting(2, 0);
    assert!(!cnt.is_null());
    assert_eq!(
        unsafe { freertos::x_semaphore_give(cnt) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give(cnt) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give(cnt) },
        freertos::PD_FALSE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_give_from_isr(cnt, ptr::null_mut()) },
        freertos::PD_FALSE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(cnt, 0) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(cnt, 0) },
        freertos::PD_TRUE
    );
    assert_eq!(
        unsafe { freertos::x_semaphore_take(cnt, 0) },
        freertos::PD_FALSE
    );
    unsafe { freertos::v_semaphore_delete(cnt) };
}

#[test]
fn freertos_event_group_set_bits_from_isr_defers_via_bounded_zero_alloc_queue() {
    let eg = freertos::x_event_group_create();
    assert!(!eg.is_null());
    // Ensure any leftover entries from other tests are drained first.
    let _ = freertos::drain_deferred_event_bits_for_test();

    let cap = freertos::DEFERRED_EVENT_QUEUE_CAPACITY;
    let ((), allocs, deallocs) = measure_heap_activity(|| {
        let mut higher_woken = freertos::PD_FALSE;
        for i in 0..cap {
            let bit = 1u32 << (i % 24);
            assert_eq!(
                unsafe {
                    freertos::x_event_group_set_bits_from_isr(eg, bit, &raw mut higher_woken)
                },
                freertos::PD_PASS
            );
        }
        // Queue is now full: an additional ISR call must fail fast with PD_FAIL.
        assert_eq!(
            unsafe {
                freertos::x_event_group_set_bits_from_isr(eg, 1u32 << 25, &raw mut higher_woken)
            },
            freertos::PD_FAIL
        );
        // No daemon task is blocked in host-test, so higher_priority_task_woken must stay false.
        assert_eq!(higher_woken, freertos::PD_FALSE);
        // Bits must NOT be visible synchronously before the deferred queue is drained.
        assert_eq!(unsafe { freertos::x_event_group_get_bits(eg) }, 0);
    });
    assert_eq!(
        allocs, 0,
        "xEventGroupSetBitsFromISR must not allocate on the heap"
    );
    assert_eq!(
        deallocs, 0,
        "xEventGroupSetBitsFromISR must not free on the heap"
    );

    // Draining in task context applies all queued bits and frees queue capacity.
    assert_eq!(freertos::drain_deferred_event_bits_for_test(), cap);
    assert_eq!(unsafe { freertos::x_event_group_get_bits(eg) }, 0x00FF_FFFF);

    // Enqueue one more command, delete the handle before draining, and verify
    // stale queued commands become harmless no-ops without UAF.
    assert_eq!(
        unsafe { freertos::x_event_group_set_bits_from_isr(eg, 1u32 << 30, ptr::null_mut()) },
        freertos::PD_PASS
    );
    unsafe { freertos::v_event_group_delete(eg) };
    assert_eq!(freertos::drain_deferred_event_bits_for_test(), 1);
}
