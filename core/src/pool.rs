//! A persistent pool of worker threads for [`crate::world::par_map`].
//!
//! Spawning threads for every evaluation cost more than the evaluations at
//! the default resolution (measured 2026-12-09: the carve bench at 0.5 mm
//! cells ran 7.1 / 7.5 / 8.6 ms per step on 1 / 2 / 4 threads). The pool's
//! workers live for the process, spin briefly between jobs (a step's jobs
//! come back to back) and then sleep; a job wakes them only if one sleeps.
//! Indices are claimed one at a time from a shared counter, so expensive
//! terms (the contact's elements) and cheap ones (rods, joints) balance, and
//! longest first by each index's duration in the last job of the same size,
//! so that no long index starts last. Results do not depend on which thread
//! ran an index, or when: each index's output is its own, and the caller
//! combines them in index order.

use std::cell::UnsafeCell;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, OnceLock};
use std::time::{Duration, Instant};

/// How long an idle worker spins before it sleeps.
const SPIN: Duration = Duration::from_micros(200);

/// The job: a borrowed task and its index count. The pointer is only
/// dereferenced between the job's start and the moment the last worker
/// reports done, while the caller holds the task alive.
#[derive(Clone, Copy)]
struct Job {
    task: *const (dyn Fn(usize) + Sync),
    n: usize,
    /// The claim order (n indices) and the durations to record, by claim
    /// position, both owned by `Shared` and unchanged during the job.
    order: *const usize,
    cost: *const AtomicU64,
}
// SAFETY: the task is Sync, and the pointer outlives every use (see Job).
unsafe impl Send for Job {}

/// For one call site and job size: the claim order and the last
/// durations (ns).
struct ClaimTable {
    order: Vec<usize>,
    /// The last job's durations by claim position, and by index.
    at: Vec<AtomicU64>,
    cost: Vec<u64>,
}

// SAFETY: `job` is accessed as its doc says; everything else is Sync.
unsafe impl Sync for Shared {}

struct Shared {
    /// Written by the caller only while no worker reads it: before the
    /// epoch that announces the job (Release), and after every worker has
    /// reported done (`pending`, Acquire); so no worker takes a lock at
    /// a job's start.
    job: UnsafeCell<Option<Job>>,
    epoch: AtomicU64,
    next: AtomicUsize,
    pending: AtomicUsize,
    panicked: AtomicBool,
    /// Workers asleep (or about to sleep) on `wake`.
    sleepers: AtomicUsize,
    sleep: Mutex<()>,
    wake: Condvar,
    /// Per call site and job size: the claim plan and the last durations.
    tables: Mutex<std::collections::HashMap<(usize, usize), ClaimTable>>,
}

pub(crate) struct Pool {
    workers: usize,
    shared: &'static Shared,
    run: Mutex<()>,
}

thread_local! {
    static WORKER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// True on a pool worker, or on a caller while its job runs (a nested
/// `par_map` there runs serially instead of waiting on the pool).
pub(crate) fn in_worker() -> bool {
    WORKER.with(|w| w.get())
}

impl Pool {
    /// The process's pool with `threads` threads in all (the caller is one).
    pub(crate) fn get(threads: usize) -> &'static Pool {
        static POOL: OnceLock<Pool> = OnceLock::new();
        POOL.get_or_init(|| {
            let shared: &'static Shared = Box::leak(Box::new(Shared {
                job: UnsafeCell::new(None),
                epoch: AtomicU64::new(0),
                next: AtomicUsize::new(0),
                pending: AtomicUsize::new(0),
                panicked: AtomicBool::new(false),
                sleepers: AtomicUsize::new(0),
                sleep: Mutex::new(()),
                wake: Condvar::new(),
                tables: Mutex::new(std::collections::HashMap::new()),
            }));
            let workers = threads.saturating_sub(1);
            for w in 0..workers {
                std::thread::Builder::new().name(format!("edge-worker-{w}")).spawn(move || worker(shared)).expect("spawn worker");
            }
            Pool { workers, shared, run: Mutex::new(()) }
        })
    }

    /// Runs `task(i)` for every i < n on the pool and the calling thread;
    /// returns when all have finished. `site` (the caller's location) and
    /// n key the durations the claim order is planned from: jobs of one
    /// size from different places cost differently.
    pub(crate) fn run(&self, site: &'static std::panic::Location<'static>, n: usize, task: &(dyn Fn(usize) + Sync)) {
        let _one_job = self.run.lock().expect("pool");
        let t_run = Instant::now();
        let s = self.shared;
        // SAFETY: the lifetime is erased for the workers; `run` does not
        // return until every worker has finished with the job.
        let task: *const (dyn Fn(usize) + Sync) = unsafe { std::mem::transmute::<&(dyn Fn(usize) + Sync), &'static (dyn Fn(usize) + Sync)>(task) };
        // Each index's last duration, kept per call site and job size.
        let mut tables = s.tables.lock().expect("pool");
        let t = tables.entry((site as *const _ as usize, n)).or_insert_with(|| ClaimTable { order: (0..n).collect(), at: (0..n).map(|_| AtomicU64::new(0)).collect(), cost: vec![0; n] });
        for (&i, a) in t.order.iter().zip(&t.at) {
            t.cost[i] = a.load(Ordering::Relaxed);
        }
        // Longest first: a long index claimed last would leave the others
        // idle.
        let cost = &t.cost;
        t.order.sort_unstable_by_key(|&i| std::cmp::Reverse(cost[i]));
        let job = Job { task, n, order: t.order.as_ptr(), cost: t.at.as_ptr() };
        // SAFETY: no worker reads the job until the epoch below.
        unsafe { *s.job.get() = Some(job) };
        s.next.store(0, Ordering::Relaxed);
        s.panicked.store(false, Ordering::Relaxed);
        s.pending.store(self.workers, Ordering::Relaxed);
        s.epoch.fetch_add(1, Ordering::SeqCst);
        // A worker counts itself a sleeper before its last look at the
        // epoch (both SeqCst), so one that missed the new epoch is seen
        // here and woken.
        if s.sleepers.load(Ordering::SeqCst) > 0 {
            let _g = s.sleep.lock().expect("pool");
            s.wake.notify_all();
        }
        WORKER.with(|w| w.set(true));
        claim(s, job);
        WORKER.with(|w| w.set(false));
        let mut spins = 0u32;
        while s.pending.load(Ordering::Acquire) != 0 {
            spins += 1;
            if spins < 1 << 16 {
                std::hint::spin_loop();
            } else {
                std::thread::yield_now();
            }
        }
        // SAFETY: every worker has reported done with the job.
        unsafe { *s.job.get() = None };
        crate::stats::pool_run(t_run.elapsed().as_nanos() as u64);
        if crate::stats::simulating() {
            let mut c: Vec<u64> = t.at.iter().map(|a| a.load(Ordering::Relaxed)).collect();
            crate::stats::pool_sim(&mut c);
        }
        if s.panicked.load(Ordering::Relaxed) {
            panic!("a pool task panicked");
        }
    }
}

/// Claims and runs indices of `job` until none are left.
fn claim(s: &Shared, job: Job) {
    // Task time summed here and reported once, not a contended shared
    // write per task.
    let mut sum = 0u64;
    let mut t0 = Instant::now();
    loop {
        let k = s.next.fetch_add(1, Ordering::Relaxed);
        if k >= job.n {
            break;
        }
        // SAFETY: see Job; `order` and `cost` hold n entries.
        let (task, i) = unsafe { (&*job.task, *job.order.add(k)) };
        if catch_unwind(AssertUnwindSafe(|| task(i))).is_err() {
            s.panicked.store(true, Ordering::Relaxed);
        }
        // One clock read per task: its end is the next one's start.
        let t1 = Instant::now();
        let ns = (t1 - t0).as_nanos() as u64;
        t0 = t1;
        sum += ns;
        unsafe { &*job.cost.add(k) }.store(ns, Ordering::Relaxed);
    }
    crate::stats::pool_task(sum);
}

fn worker(s: &'static Shared) {
    WORKER.with(|w| w.set(true));
    let mut seen = 0u64;
    loop {
        // Wait for a new job: spin, then sleep.
        let start = Instant::now();
        let mut k = 0u32;
        while s.epoch.load(Ordering::Acquire) == seen {
            k += 1;
            if k.is_multiple_of(64) && start.elapsed() > SPIN {
                let mut g = s.sleep.lock().expect("pool");
                s.sleepers.fetch_add(1, Ordering::SeqCst);
                while s.epoch.load(Ordering::SeqCst) == seen {
                    g = s.wake.wait(g).expect("pool");
                }
                s.sleepers.fetch_sub(1, Ordering::SeqCst);
                break;
            }
            std::hint::spin_loop();
        }
        seen = s.epoch.load(Ordering::Acquire);
        // SAFETY: written before the epoch this worker has seen (Acquire),
        // and not again until it reports done.
        let job = unsafe { *s.job.get() };
        if let Some(job) = job {
            claim(s, job);
        }
        s.pending.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Output slots written by index from several threads.
pub(crate) struct Slots<R>(pub(crate) Vec<UnsafeCell<Option<R>>>);
// SAFETY: each slot is written by exactly one task (its index is claimed
// once) and read only after the job has finished.
unsafe impl<R: Send> Sync for Slots<R> {}

impl<R> Slots<R> {
    /// Writes slot i.
    ///
    /// # Safety
    /// No other thread may access slot i during the job.
    pub(crate) unsafe fn put(&self, i: usize, v: R) {
        // SAFETY: the caller guarantees exclusive access to slot i.
        unsafe { *self.0[i].get() = Some(v) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Per-job overhead (run with --ignored --nocapture, release).
    #[test]
    #[ignore]
    fn job_overhead() {
        let pool = Pool::get(4);
        for (n, work) in [(150usize, 0u64), (150, 1000), (600, 0), (600, 300)] {
            let spin = |ns: u64| {
                let t = Instant::now();
                while (t.elapsed().as_nanos() as u64) < ns {
                    std::hint::spin_loop();
                }
            };
            let task = |_i: usize| spin(work);
            for _ in 0..200 {
                pool.run(std::panic::Location::caller(), n, &task);
            }
            let reps = 2000;
            let t = Instant::now();
            for _ in 0..reps {
                pool.run(std::panic::Location::caller(), n, &task);
            }
            let per = t.elapsed().as_nanos() as f64 / reps as f64;
            let ideal = (n as u64 * work) as f64 / 4.0;
            println!("n {n} work {work} ns: {:.1} µs per job, ideal {:.1}, overhead {:.1} µs", per * 1e-3, ideal * 1e-3, (per - ideal) * 1e-3);
        }
    }
}
