//! The rig in free fall (no snow): internal energy must not grow.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::snow::{Snow, Snowpack};

fn main() {
    let iters: usize = std::env::var("ITERS").ok().map(|s| s.parse().unwrap()).unwrap_or(40);
    let mut spec = RigSpec::new("All-mountain", Snowpack::groomed());
    spec.h = 5e-4;
    let mut rig = Rig::build(&spec);
    rig.world.snow = Snow::none();
    rig.world.newton.max_iters = iters;
    rig.world.gravity = edge_core::math::Vec3::ZERO;
    // Kick the carriage.
    let c = rig.carriage;
    rig.world.bodies[c].v = edge_core::math::Vec3::new(0.0, 0.0, -0.1);
    let mut prev = rig.world.energy();
    println!("E0 = {prev}");
    for i in 0..400 {
        let st = rig.world.step().expect("step");
        let e = rig.world.energy();
        if i % 40 == 0 || e > prev + 1e-9 {
            println!("step {i}: E = {e:.6e} dE = {:+.3e} corr {:.2e}", e - prev, st.last_correction);
        }
        prev = e;
    }
}
