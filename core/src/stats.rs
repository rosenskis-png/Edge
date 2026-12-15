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
/// Each phase's time outside pool jobs (the caller's own work).
static PHASE_SERIAL_NS: [AtomicU64; 10] = [const { AtomicU64::new(0) }; 10];

/// Event counts, in [`Snapshot::counts`] order: the column contact's
/// element passes by kind and the columns they evaluated.
pub const COUNTS: [&str; 9] = ["record passes", "frozen passes", "plain passes", "recorded columns", "frozen columns", "raster rows", "raster visits", "sweep visits", "sweep candidates"];
pub(crate) const N_RECORD: usize = 0;
pub(crate) const N_FROZEN: usize = 1;
pub(crate) const N_PLAIN: usize = 2;
pub(crate) const N_RECORD_COLS: usize = 3;
pub(crate) const N_FROZEN_COLS: usize = 4;
/// Rows and columns the f64 pass rasterizes (columns inside a triangle's
/// plan, before the depth test).
pub(crate) const N_ROWS: usize = 5;
pub(crate) const N_VISITS: usize = 6;
/// Columns the step's sweep visits under its swept edges (before the
/// depth test), and the candidates it keeps (one per column).
pub(crate) const N_SWEEP_VISITS: usize = 7;
pub(crate) const N_SWEEP_CANDS: usize = 8;

static COUNT: [AtomicU64; COUNTS.len()] = [const { AtomicU64::new(0) }; COUNTS.len()];

/// Adds `n` to count `i`.
pub(crate) fn count(i: usize, n: u64) {
    COUNT[i].fetch_add(n, Relaxed);
}
static POOL_RUNS: AtomicU64 = AtomicU64::new(0);
static POOL_RUN_NS: AtomicU64 = AtomicU64::new(0);
static POOL_TASK_NS: AtomicU64 = AtomicU64::new(0);
/// Each job's makespan were its tasks (as timed) spread longest first over
/// 4 and over 16 threads, summed (ns; only while [`simulating`]).
static POOL_SIM_NS: [AtomicU64; 2] = [const { AtomicU64::new(0) }; 2];
/// The 16-thread makespans since the last [`phase`] ended, and each
/// phase's (the jobs that ran in it and not in a phase nested in it).
static SIM16_OPEN: AtomicU64 = AtomicU64::new(0);
static PHASE_SIM16_NS: [AtomicU64; 10] = [const { AtomicU64::new(0) }; 10];
/// The same for the jobs' summed task times and their longest tasks.
static TASK_OPEN: [AtomicU64; 2] = [const { AtomicU64::new(0) }; 2];
static PHASE_TASK_NS: [[AtomicU64; 2]; 10] = [const { [const { AtomicU64::new(0) }; 2] }; 10];

/// Whether pool jobs record their simulated makespans (`POOLSTAT` set):
/// a sort per job, kept off the timed path otherwise.
pub(crate) fn simulating() -> bool {
    #[cfg(not(target_arch = "wasm32"))]
    {
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *ON.get_or_init(|| std::env::var("POOLSTAT").is_ok())
    }
    #[cfg(target_arch = "wasm32")]
    false
}

/// Records a job's simulated makespans from its tasks' times: greedy
/// longest first onto the least loaded of 4 and of 16 threads (as the
/// pool claims them, by last duration), ignoring dispatch.
pub(crate) fn pool_sim(costs: &mut [u64]) {
    costs.sort_unstable_by(|a, b| b.cmp(a));
    TASK_OPEN[0].fetch_add(costs.iter().sum(), Relaxed);
    TASK_OPEN[1].fetch_add(costs.first().copied().unwrap_or(0), Relaxed);
    for (k, p) in [4usize, 16].into_iter().enumerate() {
        let mut load = vec![0u64; p];
        for &c in costs.iter() {
            let m = (0..p).min_by_key(|&i| load[i]).expect("threads");
            load[m] += c;
        }
        let m = load.into_iter().max().unwrap_or(0);
        POOL_SIM_NS[k].fetch_add(m, Relaxed);
        if p == 16 {
            SIM16_OPEN.fetch_add(m, Relaxed);
        }
    }
}

/// A start time for [`phase`]; nothing on WebAssembly, which has no clock
/// (`Instant::now` panics there), so the counters stay at zero.
#[derive(Clone, Copy)]
pub(crate) struct Mark(#[cfg(not(target_arch = "wasm32"))] (Instant, u64));

pub(crate) fn mark() -> Mark {
    Mark(
        #[cfg(not(target_arch = "wasm32"))]
        (Instant::now(), POOL_RUN_NS.load(Relaxed)),
    )
}

/// Adds the time since `t0` to phase `i`.
pub(crate) fn phase(i: usize, t0: Mark) {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let ns = t0.0.0.elapsed().as_nanos() as u64;
        PHASE_NS[i].fetch_add(ns, Relaxed);
        let pooled = POOL_RUN_NS.load(Relaxed).saturating_sub(t0.0.1);
        PHASE_SERIAL_NS[i].fetch_add(ns.saturating_sub(pooled), Relaxed);
        PHASE_SIM16_NS[i].fetch_add(SIM16_OPEN.swap(0, Relaxed), Relaxed);
        for k in 0..2 {
            PHASE_TASK_NS[i][k].fetch_add(TASK_OPEN[k].swap(0, Relaxed), Relaxed);
        }
    }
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
    /// The part of each outside pool jobs (ns).
    pub phase_serial_ns: [u64; 10],
    /// Pool jobs run, their wall time and the sum of their tasks' times
    /// (ns): wall time outside jobs is serial, and task time over job time
    /// is the parallelism achieved.
    pub pool_runs: u64,
    pub pool_run_ns: u64,
    pub pool_task_ns: u64,
    /// [`pool_sim`]'s makespans over 4 and 16 threads (ns), and the
    /// 16-thread ones per phase (a phase's own jobs, not its nested
    /// phases').
    pub pool_sim_ns: [u64; 2],
    pub phase_sim16_ns: [u64; 10],
    /// Per phase, its jobs' summed task times and summed longest tasks
    /// (ns; while simulating).
    pub phase_task_ns: [[u64; 2]; 10],
    /// The [`COUNTS`].
    pub counts: [u64; COUNTS.len()],
}

impl Snapshot {
    /// The counts accumulated between `earlier` and this snapshot.
    pub fn since(&self, earlier: &Snapshot) -> Snapshot {
        let mut d = *self;
        for (a, b) in d.phase_ns.iter_mut().zip(&earlier.phase_ns) {
            *a -= b;
        }
        for (a, b) in d.phase_serial_ns.iter_mut().zip(&earlier.phase_serial_ns) {
            *a -= b;
        }
        d.pool_runs -= earlier.pool_runs;
        d.pool_run_ns -= earlier.pool_run_ns;
        d.pool_task_ns -= earlier.pool_task_ns;
        for (a, b) in d.pool_sim_ns.iter_mut().zip(&earlier.pool_sim_ns) {
            *a -= b;
        }
        for (a, b) in d.phase_sim16_ns.iter_mut().zip(&earlier.phase_sim16_ns) {
            *a -= b;
        }
        for (a, b) in d.phase_task_ns.iter_mut().flatten().zip(earlier.phase_task_ns.iter().flatten()) {
            *a -= b;
        }
        for (a, b) in d.counts.iter_mut().zip(&earlier.counts) {
            *a -= b;
        }
        d
    }
}

pub fn snapshot() -> Snapshot {
    Snapshot {
        phase_ns: PHASE_NS.each_ref().map(|a| a.load(Relaxed)),
        phase_serial_ns: PHASE_SERIAL_NS.each_ref().map(|a| a.load(Relaxed)),
        pool_runs: POOL_RUNS.load(Relaxed),
        pool_run_ns: POOL_RUN_NS.load(Relaxed),
        pool_task_ns: POOL_TASK_NS.load(Relaxed),
        pool_sim_ns: POOL_SIM_NS.each_ref().map(|a| a.load(Relaxed)),
        phase_sim16_ns: PHASE_SIM16_NS.each_ref().map(|a| a.load(Relaxed)),
        phase_task_ns: PHASE_TASK_NS.each_ref().map(|p| p.each_ref().map(|a| a.load(Relaxed))),
        counts: COUNT.each_ref().map(|a| a.load(Relaxed)),
    }
}
