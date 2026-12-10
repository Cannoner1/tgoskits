use std::{
    hint::black_box,
    sync::{Arc, Barrier},
    time::Instant,
};

use ax_std::{
    os::arceos::{
        api::task::{AxCpuMask, ax_set_current_affinity},
        modules::ax_hal::percpu::this_cpu_id,
        task::sched::cpu_topology_len,
    },
    thread::Builder,
};

const LIMIT: u32 = 100_000;
const EXPECTED_PRIMES: usize = 9_592;
const REPEATS: usize = 3;

pub fn run() -> crate::TestResult {
    let guest_cpus = cpu_topology_len().map_err(|_| "cannot read CPU topology")?;
    if guest_cpus != 2 {
        println!("ARCEOS_SMP_BENCH_FAILED expected 2 CPUs, found {guest_cpus}");
        return Err("SMP benchmark requires exactly two CPUs");
    }
    // The suite runner restores its original affinity after this test returns.
    ax_set_current_affinity(AxCpuMask::one_shot(0)).map_err(|_| "cannot pin runner to CPU0")?;

    let started = Instant::now();
    let first = count_on_cpu(0, 3)?;
    let second = count_on_cpu(0, 5)?;
    let single_us = started.elapsed().as_micros();
    check_counts(first, second)?;

    let dual_us = measure_dual()?;

    if single_us == 0 || dual_us == 0 {
        return Err("monotonic timer did not advance during the benchmark");
    }
    let ratio = single_us * 1_000 / dual_us;
    println!(
        "ARCEOS_SMP_BENCH_RESULT single_cpu=0 dual_cpus=0,1 primes={EXPECTED_PRIMES} \
         single_us={single_us} dual_us={dual_us} speedup={}.{:03}x faster={} \
         guest_cpus={guest_cpus} timing=compute_only",
        ratio / 1_000,
        ratio % 1_000,
        dual_us < single_us,
    );
    Ok(())
}

fn measure_dual() -> Result<u128, &'static str> {
    let ready = Arc::new(Barrier::new(2));
    let worker_ready = Arc::clone(&ready);
    let worker = Builder::new()
        .name("smp-bench-cpu1".into())
        .spawn(move || {
            let pinned = ax_set_current_affinity(AxCpuMask::one_shot(1))
                .map_err(|_| "cannot pin worker to CPU1");
            // Let CPU0 leave the barrier even if the affinity change failed.
            worker_ready.wait();
            let start = Instant::now();
            let counts = pinned.and_then(|()| count_on_cpu(1, 5));
            (start, Instant::now(), counts)
        })
        .map_err(|_| "cannot create CPU1 worker")?;

    ready.wait();
    let cpu0_start = Instant::now();
    let first = count_on_cpu(0, 3);
    let cpu0_end = Instant::now();
    let (cpu1_start, cpu1_end, second) = worker.join().map_err(|_| "cannot join CPU1 worker")?;
    check_counts(first?, second?)?;

    // Each CPU records its own compute window, so join cannot inflate the measurement.
    let started = cpu0_start.min(cpu1_start);
    let finished = cpu0_end.max(cpu1_end);
    Ok(finished.duration_since(started).as_micros())
}

fn count_on_cpu(expected_cpu: usize, first_odd: u32) -> Result<[usize; REPEATS], &'static str> {
    let before = this_cpu_id();
    let counts = std::array::from_fn(|_| {
        (black_box(first_odd)..=black_box(LIMIT))
            .step_by(4)
            .filter(|&n| is_prime(n))
            .count()
    });
    let after = this_cpu_id();
    if before != expected_cpu || after != expected_cpu {
        println!(
            "ARCEOS_SMP_BENCH_FAILED expected CPU{expected_cpu}, ran on CPU{before}/CPU{after}"
        );
        return Err("prime counting ran on the wrong CPU");
    }
    Ok(counts)
}

fn check_counts(first: [usize; REPEATS], second: [usize; REPEATS]) -> crate::TestResult {
    for (first, second) in first.into_iter().zip(second) {
        // The two batches cover all odd candidates. Add 2, the only even prime.
        let primes = first + second + 1;
        if primes != EXPECTED_PRIMES {
            println!("ARCEOS_SMP_BENCH_FAILED expected {EXPECTED_PRIMES} primes, got {primes}");
            return Err("wrong prime count");
        }
    }
    Ok(())
}

fn is_prime(n: u32) -> bool {
    let mut divisor = 3;
    while divisor * divisor <= n {
        if n.is_multiple_of(divisor) {
            return false;
        }
        divisor += 2;
    }
    true
}
