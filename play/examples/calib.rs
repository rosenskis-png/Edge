//! The prototype recorder's calibration reference (decision 0013): wall
//! time of the Milestone 1 rig run (`identity_run`, the workload the page
//! times on the phone) on this machine, one thread.
//! Usage: EDGE_THREADS=1 calib [steps] (default 300).
use std::time::Instant;

fn main() {
    let n: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(300);
    edge_bench::golden::identity_run(20);
    let mut best = f64::INFINITY;
    for _ in 0..5 {
        let t0 = Instant::now();
        let d = edge_bench::golden::identity_run(n).0;
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        best = best.min(ms);
        println!("identity_run({n}): {ms:.1} ms (digest {d:016x})");
    }
    println!("best {best:.1} ms");
}
