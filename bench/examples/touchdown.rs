//! First steps after touchdown: energy, forces, Newton corrections.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::snow::Snowpack;

fn main() {
    let iters: usize = std::env::var("ITERS").ok().map(|s| s.parse().unwrap()).unwrap_or(40);
    let n: usize = std::env::var("N").ok().map(|s| s.parse().unwrap()).unwrap_or(120);
    let mut pack = Snowpack::groomed();
    pack.mu_static = 0.0;
    pack.mu_kinetic = 0.0;
    let mut spec = RigSpec::new("All-mountain", pack);
    // A station-contact diagnostic.
    spec.columns = None;
    spec.h = 5e-4;
    let mut rig = Rig::build(&spec);
    rig.world.newton.max_iters = iters;
    let mut prev = rig.energy();
    for i in 0..n {
        let st = rig.world.step().expect("step");
        let e = rig.energy();
        let c = rig.contact();
        let fz: f64 = c.reports().iter().map(|r| r.force.z).sum();
        let nact = c.reports().iter().filter(|r| r.load > 0.0).count();
        let sink = c.reports().iter().map(|r| r.max_sinkage).fold(0.0, f64::max);
        println!(
            "{i:3} E={e:+.5e} dE={:+.2e} Fz={fz:9.1} active={nact:2} sink={:6.2}µm vz={:+.4} corr={:.2e} res={:.2e}",
            e - prev,
            sink * 1e6,
            rig.world.bodies[rig.carriage].v.z,
            st.last_correction,
            st.residual
        );
        prev = e;
    }
}
