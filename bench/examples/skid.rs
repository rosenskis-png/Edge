//! Sideways skid on crush-front snow: the rig (40 kg carriage on a ski, edge
//! angle held by the guide) is settled, then given a sideways velocity, and
//! the deceleration is measured. With the step sweep the result should not
//! depend on the time step; with memory frozen within the step it loses hold
//! as the step grows (0003, 2026-12-07 b). Also reports Newton effort.
//!
//! Usage: skid [v_side m/s] [edge deg]   (env SWEEP, H, MU_CRUSH, TRACE, SETTLE,
//! SERIES=0: the age rule in place of the series element, 0022; WINDOWS=n
//! runs n windows of 20 ms after the kick and adds each window's mean
//! deceleration, to tell the kick's transient from the steady skid)
use edge_bench::rig::{Rig, RigSpec};
use edge_core::math::Vec3;
use edge_core::snow::Snowpack;

fn main() {
    let v_side: f64 = std::env::args().nth(1).map(|s| s.parse().unwrap()).unwrap_or(1.0);
    let edge: f64 = std::env::args().nth(2).map(|s| s.parse().unwrap()).unwrap_or(20.0);
    println!("skid {v_side} m/s across the ski, edge {edge}°, Federolf average piste, 40 kg");
    println!("  sweep  h(ms)  Δv_side over 20 ms (m/s)  mean decel (m/s²)  depth (mm)  Newton it/step  non-descent");
    let sweeps: Vec<bool> = match std::env::var("SWEEP").as_deref() {
        Ok("0") => vec![false],
        Ok("1") => vec![true],
        _ => vec![true, false],
    };
    let hs: Vec<f64> = std::env::var("H").map(|s| s.split(',').map(|x| x.parse::<f64>().unwrap() * 1e-3).collect()).unwrap_or(vec![1e-3, 5e-4, 2.5e-4]);
    for &sweep in &sweeps {
        for &h in &hs {
            let mut pack = Snowpack::federolf_average();
            if let Some(v) = std::env::var("MU_CRUSH").ok().and_then(|s| s.parse().ok()) {
                pack.mu_crush = v;
            }
            if let Ok(v) = std::env::var("SERIES") {
                pack.series = v != "0";
            }
            let mut spec = RigSpec::new("All-mountain", pack);
            spec.edge_angle = edge.to_radians();
            spec.h = h;
            spec.set_step_sweep(sweep);
            let mut rig = Rig::build(&spec);
            // Settle under gravity (SETTLE s, default 0.6). After 0.15 s, the
            // old default, the rig still rang (F_z 2.7× its weight at the
            // kick), and the result measured that transient (2026-12-08).
            let settle_s = std::env::var("SETTLE").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.6);
            let settle = (settle_s / h) as usize;
            for i in 0..settle {
                if let Err(e) = rig.world.step() {
                    panic!("settle step {i} of {settle}: {e:?}");
                }
            }
            // Sideways: world +y, the side the tilted base faces (into the
            // snow the edge must cut), as in `machining`. The kick resets
            // the integrator history.
            let side = Vec3::new(0.0, 1.0, 0.0);
            let ids: Vec<_> = rig.ski.bodies.iter().copied().chain([rig.carriage]).collect();
            for &b in &ids {
                rig.world.bodies[b].v += side * v_side;
                rig.world.bodies[b].reset_history();
            }
            let v0 = rig.world.bodies[rig.carriage].v.y;
            let n = (0.02 / h) as usize;
            let windows: usize = std::env::var("WINDOWS").ok().and_then(|s| s.parse().ok()).unwrap_or(1).max(1);
            let mut wv = vec![v0];
            let (mut it, mut nd) = (0usize, 0usize);
            let mut v1_first = None;
            for i in 0..n * windows {
                if i == n {
                    wv.push(rig.world.bodies[rig.carriage].v.y);
                    // The first window's reading, as without WINDOWS.
                    v1_first = Some((rig.world.bodies[rig.carriage].v.y, rig.view().reports().iter().map(|r| r.max_sinkage).fold(0.0, f64::max), it, nd));
                } else if i > n && i % n == 0 {
                    wv.push(rig.world.bodies[rig.carriage].v.y);
                }
                if std::env::var("TRACE").is_ok() && i % (n / 10).max(1) == 0 {
                    let f = rig.view().reports().iter().fold(Vec3::ZERO, |a, r| a + r.force);
                    let c = &rig.world.bodies[rig.carriage];
                    let sk = &rig.world.bodies[rig.ski.bodies[rig.ski.bodies.len() / 2]];
                    println!("    t {:5.1} ms carriage v ({:+.3},{:+.3},{:+.3}) ski-mid v ({:+.3},{:+.3},{:+.3}) F_snow ({:+.0},{:+.0},{:+.0})", i as f64 * h * 1e3, c.v.x, c.v.y, c.v.z, sk.v.x, sk.v.y, sk.v.z, f.x, f.y, f.z);
                }
                let st = rig.world.step().expect("skid");
                it += st.iterations;
                nd += st.non_descent;
            }
            wv.push(rig.world.bodies[rig.carriage].v.y);
            let (v1, depth, it, nd) = v1_first.unwrap_or((rig.world.bodies[rig.carriage].v.y, rig.view().reports().iter().map(|r| r.max_sinkage).fold(0.0, f64::max), it, nd));
            let later: String = wv.windows(2).skip(1).map(|w| format!("  {:7.2}", (w[0] - w[1]) / 0.02)).collect();
            println!(
                "  {:<5}  {:5.3}  {:+8.4}                  {:8.2}           {:6.3}      {:5.2}           {nd}{later}",
                sweep,
                h * 1e3,
                v1 - v0,
                (v0 - v1) / 0.02,
                depth * 1e3,
                it as f64 / n as f64
            );
        }
    }
}
