//! Ringing after touchdown: frequency and decay rate of the rig's load
//! oscillation, to compare with the damping the model contains.
//! env SNOW (prefix), NOFRIC, DUR, KE_SCALE (multiplies k_e); arg h.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::snow::Snowpack;

fn main() {
    let h: f64 = std::env::args().nth(1).map(|s| s.parse().unwrap()).unwrap_or(5e-4);
    let fric = std::env::var("NOFRIC").is_err();
    let dur: f64 = std::env::var("DUR").ok().map(|s| s.parse().unwrap()).unwrap_or(1.5);
    let which = std::env::var("SNOW").unwrap_or_default();
    for mut pack in [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::hard_piste(), Snowpack::glacier()] {
        if !pack.name.to_lowercase().starts_with(&which.to_lowercase()) {
            continue;
        }
        if !fric {
            pack.mu_static = 0.0;
            pack.mu_kinetic = 0.0;
        }
        if let Ok(s) = std::env::var("KE_SCALE") {
            pack.ke *= s.parse::<f64>().unwrap();
        }
        let mut spec = RigSpec::new("All-mountain", pack.clone());
        spec.h = h;
        let mut rig = Rig::build(&spec);
        let steps = (dur / h) as usize;
        let mut series = Vec::with_capacity(steps);
        for _ in 0..steps {
            rig.world.step().expect("step");
            let fz: f64 = rig.contact().reports().iter().map(|r| r.force.z).sum();
            series.push((rig.world.t, fz));
        }
        // Mean over the last third; peaks of |F − mean| between zero crossings.
        let tail = &series[2 * steps / 3..];
        let mean = tail.iter().map(|p| p.1).sum::<f64>() / tail.len() as f64;
        let mut crossings = Vec::new();
        let mut peaks: Vec<(f64, f64)> = Vec::new();
        let mut cur = (0.0, 0.0);
        for w in series.windows(2) {
            let (a, b) = (w[0].1 - mean, w[1].1 - mean);
            if b.abs() > cur.1 {
                cur = (w[1].0, b.abs());
            }
            if a.signum() != b.signum() {
                crossings.push(w[1].0);
                peaks.push(cur);
                cur = (0.0, 0.0);
            }
        }
        let n = crossings.len();
        let (f, zeta) = if n > 8 {
            let t_a = crossings[n / 4];
            let t_b = crossings[n - 1];
            let cycles = (n - 1 - n / 4) as f64 / 2.0;
            let f = cycles / (t_b - t_a);
            // log decrement on peak envelope, same window
            let p = &peaks[n / 4..];
            let (pa, pb) = (p[1].1, p[p.len() - 1].1);
            let dt = p[p.len() - 1].0 - p[1].0;
            let sigma = edge_core::math::det::ln(pa / pb) / dt; // decay rate 1/s
            (f, sigma / (2.0 * std::f64::consts::PI * f))
        } else {
            (f64::NAN, f64::NAN)
        };
        let amp_end = peaks.last().map(|p| p.1).unwrap_or(0.0);
        println!(
            "{:<20} weight-borne Fz {mean:.1} N, ringing {f:.1} Hz, ζ ≈ {:.2} %, last peak ±{:.1} % at t = {dur} s",
            pack.name,
            zeta * 100.0,
            100.0 * amp_end / mean
        );
    }
}
