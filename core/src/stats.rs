//! Process-wide timing counters for profiling: a clock read and a relaxed
//! add per step phase and per pool task, cheap next to what they time. Read
//! them with [`snapshot`]; the perf suite prints per-step means with
//! `POOLSTAT=1` (`bench/examples/perfsuite.rs`).

use std::sync::atomic::AtomicU64;
use std::sync::atomic::Ordering::Relaxed;
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;

/// The step's phases, in [`Snapshot::phase_ns`] order. The last three are
/// parts of `imprint`.
pub const PHASES: [&str; 10] = ["predict", "begin", "residual+jacobian", "factor", "line search", "commit", "imprint", "raise", "forget", "settle"];
pub(crate) const PREDICT: usize = 0;
pub(crate) const BEGIN: usize = 1;
pub(crate) const RESIDUAL: usize = 2;
pub(crate) const FACTOR: usize = 3;
pub(crate) const LINE: usize = 4;
pub(crate) const COMMIT: usize = 5;
pub(crate) const IMPRINT: usize = 6;
pub(crate) const RAISE: usize = 7;
pub(crate) const FORGET: usize = 8;
pub(crate) const SETTLE: usize = 9;

static PHASE_NS: [AtomicU64; 10] = [const { AtomicU64::new(0) }; 10];
static POOL_RUNS: AtomicU64 = AtomicU64::new(0);
static POOL_RUN_NS: AtomicU64 = AtomicU64::new(0);
static POOL_TASK_NS: AtomicU64 = AtomicU64::new(0);

/// A start time for [`phase`]; nothing on WebAssembly, which has no clock
/// (`Instant::now` panics there), so the counters stay at zero.
#[derive(Clone, Copy)]
pub(crate) struct Mark(#[cfg(not(target_arch = "wasm32"))] Instant);

pub(crate) fn mark() -> Mark {
    Mark(
        #[cfg(not(target_arch = "wasm32"))]
        Instant::now(),
    )
}

/// Adds the time since `t0` to phase `i`.
pub(crate) fn phase(i: usize, t0: Mark) {
    #[cfg(not(target_arch = "wasm32"))]
    PHASE_NS[i].fetch_add(t0.0.elapsed().as_nanos() as u64, Relaxed);
    #[cfg(target_arch = "wasm32")]
    let _ = (i, t0);
}

/// Records a pool job's wall time (the caller's, start to finish).
pub(crate) fn pool_run(ns: u64) {
    POOL_RUNS.fetch_add(1, Relaxed);
    POOL_RUN_NS.fetch_add(ns, Relaxed);
}

/// Records one pool task's time (on whichever thread ran it).
pub(crate) fn pool_task(ns: u64) {
    POOL_TASK_NS.fetch_add(ns, Relaxed);
}

/// Totals since the process started (subtract two with [`Snapshot::since`]).
#[derive(Clone, Copy, Debug, Default)]
pub struct Snapshot {
    /// Time in each of [`PHASES`] (ns).
    pub phase_ns: [u64; 10],
    /// Pool jobs run, their wall time and the sum of their tasks' times
    /// (ns): wall time outside jobs is serial, and task time over job time
    /// is the parallelism achieved.
    pub pool_runs: u64,
    pub pool_run_ns: u64,
    pub pool_task_ns: u64,
}

impl Snapshot {
    /// The counts accumulated between `earlier` and this snapshot.
    pub fn since(&self, earlier: &Snapshot) -> Snapshot {
        let mut d = *self;
        for (a, b) in d.phase_ns.iter_mut().zip(&earlier.phase_ns) {
            *a -= b;
        }
        d.pool_runs -= earlier.pool_runs;
        d.pool_run_ns -= earlier.pool_run_ns;
        d.pool_task_ns -= earlier.pool_task_ns;
        d
    }
}

pub fn snapshot() -> Snapshot {
    Snapshot {
        phase_ns: PHASE_NS.each_ref().map(|a| a.load(Relaxed)),
        pool_runs: POOL_RUNS.load(Relaxed),
        pool_run_ns: POOL_RUN_NS.load(Relaxed),
        pool_task_ns: POOL_TASK_NS.load(Relaxed),
    }
}
