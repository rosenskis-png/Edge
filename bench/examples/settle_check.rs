//! Diagnostic: the one-ski rig on flat snow; does the snow carry the
//! carriage once it has settled? Prints load, sinkage and carriage
//! velocity over time.
//!
//! Usage: settle_check <H N/mm³> <edge deg> [sweep 0|1]
use edge_bench::rig::{Rig, RigSpec};
use edge_core::ski::ContactSettings;
use edge_core::snow::Snowpack;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let hv: f64 = a.get(1).map_or(0.67, |s| s.parse().unwrap());
    let edge: f64 = a.get(2).map_or(35.0, |s| s.parse().unwrap());
    let sweep = a.get(3).is_none_or(|s| s != "0");
    let mut pack = Snowpack::mossner("check", hv * 1e9);
    let env = |k: &str| std::env::var(k).ok().and_then(|s| s.parse::<f64>().ok());
    if let Some(m) = env("MU_CRUSH") {
        pack.mu_crush = m;
    }
    if let Some(m) = env("MU") {
        pack.mu_static = m;
        pack.mu_kinetic = m;
    }
    let mut spec = RigSpec::new("GS race", pack);
    spec.edge_angle = edge.to_radians();
    spec.h = 1e-3;
    spec.contact = ContactSettings { step_sweep: sweep, ..ContactSettings::default() };
    let mut rig = Rig::build(&spec);
    let w = spec.load * 9.81;
    for i in 1..=300 {
        if let Err(e) = rig.world.step() {
            println!("step {i}: {e:?}");
            rig.world.jump_report = Some(Vec::new());
            rig.world.newton_trace = Some(Vec::new());
            let _ = rig.world.step();
            for r in rig.world.newton_trace.take().unwrap().iter().take(8) {
                println!("    r0 {:.3e} α {:.4} r {:.3e} |d| {:.3e} probe {:+.3} {:+.3}", r[0], r[1], r[2], r[3], r[4], r[5]);
            }
            for r in rig.world.jump_report.take().unwrap() {
                println!("  {r}");
            }
            return;
        }
        if i % 20 == 0 {
            let rep = rig.contact().reports();
            let n: f64 = rep.iter().map(|r| r.load).sum();
            let fz: f64 = rep.iter().map(|r| r.force.z).sum();
            let d = rep.iter().map(|r| r.max_sinkage).fold(0.0, f64::max);
            let c = &rig.world.bodies[rig.carriage];
            println!("t {:.2} s  N {n:7.1}  F_z {fz:7.1} (weight {w:.0})  δ_max {:.3} mm  v_carriage ({:+.4}, {:+.4}, {:+.4}) m/s  facets {}", i as f64 * 1e-3, d * 1e3, c.v.x, c.v.y, c.v.z, rig.world.snow.memory.facet_count());
        }
    }
}
