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
    /// The claim order (n indices) and the per-index durations to record,
    /// both owned by `Shared` and unchanged during the job.
    order: *const usize,
    cost: *const AtomicU64,
}
// SAFETY: the task is Sync, and the pointer outlives every use (see Job).
unsafe impl Send for Job {}

/// A claim order and per-index durations (ns) for one job size.
type ClaimTable = (Vec<usize>, Vec<AtomicU64>);

struct Shared {
    job: Mutex<Option<Job>>,
    epoch: AtomicU64,
    next: AtomicUsize,
    pending: AtomicUsize,
    panicked: AtomicBool,
    /// Workers asleep (or about to sleep) on `wake`.
    sleepers: AtomicUsize,
    sleep: Mutex<()>,
    wake: Condvar,
    /// Per job size n: the order indices are claimed in (a permutation of
    /// 0..n) and each index's last measured duration (ns).
    tables: Mutex<std::collections::HashMap<usize, ClaimTable>>,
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
                job: Mutex::new(None),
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
    /// returns when all have finished.
    pub(crate) fn run(&self, n: usize, task: &(dyn Fn(usize) + Sync)) {
        let _one_job = self.run.lock().expect("pool");
        let t_run = Instant::now();
        let s = self.shared;
        // SAFETY: the lifetime is erased for the workers; `run` does not
        // return until every worker has finished with the job.
        let task: *const (dyn Fn(usize) + Sync) = unsafe { std::mem::transmute::<&(dyn Fn(usize) + Sync), &'static (dyn Fn(usize) + Sync)>(task) };
        // Longest first (by each index's last duration, kept per job
        // size): a long index claimed last would leave the others idle.
        let mut tables = s.tables.lock().expect("pool");
        let (order, cost) = tables.entry(n).or_insert_with(|| ((0..n).collect(), (0..n).map(|_| AtomicU64::new(0)).collect()));
        order.sort_by_key(|&i| std::cmp::Reverse(cost[i].load(Ordering::Relaxed)));
        let job = Job { task, n, order: order.as_ptr(), cost: cost.as_ptr() };
        *s.job.lock().expect("pool") = Some(job);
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
        *s.job.lock().expect("pool") = None;
        crate::stats::pool_run(t_run.elapsed().as_nanos() as u64);
        if crate::stats::simulating() {
            let mut c: Vec<u64> = cost.iter().map(|a| a.load(Ordering::Relaxed)).collect();
            crate::stats::pool_sim(&mut c);
        }
        if s.panicked.load(Ordering::Relaxed) {
            panic!("a pool task panicked");
        }
    }
}

/// Claims and runs indices of `job` until none are left.
fn claim(s: &Shared, job: Job) {
    loop {
        let k = s.next.fetch_add(1, Ordering::Relaxed);
        if k >= job.n {
            break;
        }
        // SAFETY: see Job; `order` and `cost` hold n entries for the job.
        let (task, i) = unsafe { (&*job.task, *job.order.add(k)) };
        let t0 = Instant::now();
        if catch_unwind(AssertUnwindSafe(|| task(i))).is_err() {
            s.panicked.store(true, Ordering::Relaxed);
        }
        let ns = t0.elapsed().as_nanos() as u64;
        crate::stats::pool_task(ns);
        unsafe { &*job.cost.add(i) }.store(ns, Ordering::Relaxed);
    }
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
        let job = *s.job.lock().expect("pool");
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
