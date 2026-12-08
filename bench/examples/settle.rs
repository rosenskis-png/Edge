//! Drop the rig onto each snow type and watch it settle.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::snow::Snowpack;

fn main() {
    let h: f64 = std::env::args().nth(1).map(|s| s.parse().unwrap()).unwrap_or(5e-4);
    let iters: usize = std::env::var("ITERS").ok().map(|s| s.parse().unwrap()).unwrap_or(40);
    let fric: bool = std::env::var("NOFRIC").is_err();
    let dur: f64 = std::env::var("DUR").ok().map(|s| s.parse().unwrap()).unwrap_or(0.3);
    let which: String = std::env::var("SNOW").unwrap_or_default();
    for mut pack in [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::hard_piste(), Snowpack::glacier()] {
        if !pack.name.to_lowercase().starts_with(&which.to_lowercase()) {
            continue;
        }
        if !fric {
            pack.mu_static = 0.0;
            pack.mu_kinetic = 0.0;
        }
        let mut spec = RigSpec::new("All-mountain", pack.clone());
        // A station-contact diagnostic.
        spec.columns = None;
        spec.h = h;
        let mut rig = Rig::build(&spec);
        rig.world.newton.max_iters = iters;
        let e0 = rig.energy();
        let mut emax_rise: f64 = 0.0;
        let mut prev = e0;
        let steps = (dur / h) as usize;
        let t0 = std::time::Instant::now();
        let mut worst_corr: f64 = 0.0;
        for i in 0..steps {
            let st = rig.world.step().expect("step");
            worst_corr = worst_corr.max(st.last_correction);
            let e = rig.energy();
            emax_rise = emax_rise.max(e - prev);
            prev = e;
            if i % (steps / 6) == 0 {
                let c = rig.contact();
                let load: f64 = c.reports().iter().map(|r| r.force.z).sum();
                let sink = c.reports().iter().map(|r| r.max_sinkage).fold(0.0, f64::max);
                println!("  t={:.3} vz={:+.4} Fz={:.1} N  max sink={:.2} µm", rig.world.t, rig.world.bodies[rig.carriage].v.z, load, sink * 1e6);
            }
        }
        let c = rig.contact();
        let load: f64 = c.reports().iter().map(|r| r.force.z).sum();
        let sink = c.reports().iter().map(|r| r.max_sinkage).fold(0.0, f64::max);
        let weight: f64 = rig.world.bodies.iter().filter(|b| b.is_dynamic()).map(|b| b.mass * 9.81).sum();
        println!(
            "{:<20} h={h:e}: Fz={load:.2} N (weight {weight:.2}), max sinkage {:.2} µm, tiles {}, max energy rise/step {emax_rise:.3e} J, worst Newton corr {worst_corr:.2e}, {:.2} s wall",
            pack.name,
            sink * 1e6,
            rig.world.snow.memory.tile_count(),
            t0.elapsed().as_secs_f64()
        );
    }
}
