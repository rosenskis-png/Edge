//! Stage 0 of 0018, natively: wall time per game second for each probe
//! scenario, snow and cell. `SECS` game seconds after settling (default 1),
//! `CELLS` in mm (default "0.5,2,5,10,20"), `SNOWS` (default "0,1,2,3,4"),
//! `H` step in ms (default 2).
use std::time::Instant;

use edge_bench::probe::{Probe, SCENARIOS, probe_snow};
use edge_core::ski::Discretization;

fn list(k: &str, d: &str) -> Vec<f64> {
    std::env::var(k).unwrap_or(d.into()).split(',').map(|v| v.trim().parse().unwrap()).collect()
}

fn main() {
    let secs: f64 = std::env::var("SECS").map_or(1.0, |v| v.parse().unwrap());
    let h = list("H", "2")[0] * 1e-3;
    let disc = Discretization { element_length: list("ELEM", "0.09")[0], max_turn: list("TURN", "0.08")[0], station_spacing: list("STATION", "0.04")[0] };
    let scen: Vec<usize> = list("SCEN", "0,1,2,3").iter().map(|&v| v as usize).collect();
    for snow in list("SNOWS", "0,1,2,3,4") {
        let snow = snow as u32;
        println!("# {}", probe_snow(snow).name);
        for cell in list("CELLS", "0.5,2,5,10,20") {
            for &k in &scen {
                let name = SCENARIOS[k];
                let mut p = Probe::with_disc(k as u32, snow, cell * 1e-3, h, disc, list("RING", "10")[0] * 1e-3);
                p.run(p.settle);
                let z0 = p.height();
                let s0 = edge_core::stats::snapshot();
                let t = Instant::now();
                let n = (secs / h).round() as u32;
                let ok = p.run(n);
                let ms = t.elapsed().as_secs_f64() * 1e3 / secs;
                if std::env::var("POOLSTAT").is_ok() {
                    let d = edge_core::stats::snapshot().since(&s0);
                    let st = n.max(1) as f64;
                    let ph: Vec<String> = edge_core::stats::PHASES.iter().zip(d.phase_ns).map(|(nm, t)| format!("{nm} {:.3}", t as f64 * 1e-6 / st)).collect();
                    println!("    ms/step: {}", ph.join(", "));
                }
                println!("cell {cell:>4} mm  {name:<22} {ms:>8.0} ms/game-s  iters/step {:>5.2}  retries {:>3}  columns {:>6}  bodies {:>3}  settle z {:.4} m{}", p.iters as f64 / p.steps as f64, p.retries, p.columns(), p.bodies(), z0, if ok { "" } else { "  FAILED" });
            }
        }
    }
}
