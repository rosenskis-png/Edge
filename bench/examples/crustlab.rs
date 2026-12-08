//! Crust lab (decision 0011): a crust plate on the snow below, loaded on
//! the bench with no ski.
//!
//! 1. Elastic checks against closed forms on a linear foundation: a strip
//!    of uniform pressure (Hetényi's beam on an elastic foundation, the
//!    plate in cylindrical bending) and a point load (Hertz's plate:
//!    w = P / (8·√(k·D))).
//! 2. Break or hold: a rigid strip as wide as a ski (70 mm), uniform along
//!    its length, pressed into a crust over soft snow in depth steps. The
//!    crust cracks where its bending stress passes its strength; the load
//!    per metre of strip at the first crack is the most it holds.
//!
//! Usage: crustlab [check | break]   env H (node spacing in units of ℓ, 1/6)
use edge_core::math::det;
use edge_core::snow::{Crust, Plate, Snowpack};

fn main() {
    let which = std::env::args().nth(1).unwrap_or_default();
    if which != "break" {
        check();
    }
    if which != "check" {
        breaks();
    }
}

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

fn check() {
    let crust = Crust { thickness: 0.01, modulus: 50e6, poisson: 0.2, strength: f64::INFINITY };
    let k = 1e6;
    let pack = Snowpack::mossner("Winkler (linear, loading only)", k);
    let d = crust.rigidity();
    let l = crust.length(k);
    let beta = (k / (4.0 * d)).sqrt().sqrt();
    println!("elastic checks on a two-way linear bed: t {} mm, E {} MPa, D {d:.3} N·m, k {k:.0e} Pa/m, ℓ {:.1} mm", crust.thickness * 1e3, crust.modulus * 1e-6, l * 1e3);
    for frac in [1.0 / 4.0, 1.0 / 6.0, 1.0 / 10.0] {
        let h = l * frac;
        // Strip: half-width a = 35 mm of uniform pressure q, uniform along y.
        let (a, q) = (0.035, 5e3);
        let ny = 2 * ((10.0 * l + a) / h).ceil() as usize + 1;
        let mut p = Plate::new(crust, h, 7, ny, [0.0, -((ny / 2) as f64) * h]);
        p.bilateral = true;
        p.periodic_x = true;
        let n = p.len();
        let depth = vec![f64::NAN; n];
        let force: Vec<f64> = (0..n)
            .map(|kk| {
                let x = p.position(kk)[1];
                // Node share of the strip [-a, a] over its cell [x - h/2, x + h/2].
                let cover = ((x + 0.5 * h).min(a) - (x - 0.5 * h).max(-a)).max(0.0);
                q * cover * h
            })
            .collect();
        let s = p.solve(&pack, &depth, &force).expect("strip");
        let c = p.node(3, ny / 2);
        let w0 = q / k * (1.0 - det::exp(-beta * a) * det::cos(beta * a));
        let m0 = q / (2.0 * beta * beta) * det::exp(-beta * a) * det::sin(beta * a);
        println!(
            "  h = ℓ/{:.0}: strip  w(0) {:.4} mm (Hetényi {:.4}), M(0) {:.4} N·m/m (Hetényi {:.4}), {} Newton its",
            1.0 / frac,
            p.w[c] * 1e3,
            w0 * 1e3,
            p.moments(c)[1],
            m0,
            s.iterations
        );
        // Point load P at the centre.
        let pl = 100.0;
        let nx = 2 * (8.0 * l / h).ceil() as usize + 1;
        let mut p = Plate::new(crust, h, nx, nx, [0.0, 0.0]);
        p.bilateral = true;
        let n = p.len();
        let mut force = vec![0.0; n];
        let c = p.node(nx / 2, nx / 2);
        force[c] = pl;
        p.solve(&pack, &vec![f64::NAN; n], &force).expect("point");
        println!("            point  w(0) {:.4} mm (Hertz {:.4})", p.w[c] * 1e3, pl / (8.0 * (k * d).sqrt()) * 1e3);
    }
}

fn breaks() {
    let pack = Snowpack::federolf_soft();
    let k = pack.column.max_slope();
    let frac = env("H").unwrap_or(1.0 / 6.0);
    println!("\nbreak or hold: rigid strip 70 mm wide on a crust over {} (hardening {k:.0e} Pa/m)", pack.name);
    println!("  crust (t, E, σ_t)            ℓ (mm)   holds up to (N/m)   at depth (mm)   peak (N/m)   load after breaking (N/m at depth)");
    for (t, e, st) in [(0.005, 50e6, 200e3), (0.01, 50e6, 200e3), (0.02, 50e6, 200e3), (0.03, 50e6, 200e3), (0.01, 400e6, 120e3), (0.02, 400e6, 120e3)] {
        let crust = Crust { thickness: t, modulus: e, poisson: 0.2, strength: st };
        let l = crust.length(k);
        let h = l * frac;
        let b = 0.035;
        let ny = 2 * ((8.0 * l + b) / h).ceil() as usize + 1;
        let mut p = Plate::new(crust, h, 7, ny, [0.0, -((ny / 2) as f64) * h]);
        let n = p.len();
        let span = 7.0 * h;
        p.periodic_x = true;
        let force = vec![0.0; n];
        let (mut first, mut peak, mut after) = (None, 0.0_f64, (0.0, 0.0));
        let step = 0.05e-3;
        let press = |p: &mut Plate, z: f64| -> f64 {
            let depth: Vec<f64> = (0..n).map(|kk| if p.position(kk)[1].abs() <= b + 1e-12 { z } else { f64::NAN }).collect();
            p.solve(&pack, &depth, &force).expect("solve").indenter_load / span
        };
        for i in 1..=400 {
            let z = i as f64 * step;
            let snapshot = (p.w.clone(), p.dp.clone());
            let intact = press(&mut p, z);
            if first.is_none() && p.crack() > 0 {
                // Bisect the depth of the first crack from the last
                // uncracked state.
                p.cracked.iter_mut().for_each(|c| *c = false);
                let (mut lo, mut hi) = (z - step, z);
                let mut at = intact;
                for _ in 0..12 {
                    let mid = 0.5 * (lo + hi);
                    (p.w, p.dp) = snapshot.clone();
                    let f = press(&mut p, mid);
                    if p.cracked.iter().any(|&c| c) || {
                        let k = p.crack();
                        p.cracked.iter_mut().for_each(|c| *c = false);
                        k > 0
                    } {
                        hi = mid;
                        at = f;
                    } else {
                        lo = mid;
                    }
                }
                first = Some((at, hi));
                (p.w, p.dp) = snapshot.clone();
                press(&mut p, z);
            }
            let mut load = press(&mut p, z);
            while p.crack() > 0 {
                load = press(&mut p, z);
            }
            peak = peak.max(load);
            after = (load, z);
            p.commit(&pack);
            if first.is_some() && z > first.unwrap().1 * 3.0 + 2e-3 {
                break;
            }
        }
        let (f1, z1) = first.unwrap_or((f64::NAN, f64::NAN));
        let mut cracks: Vec<i64> = (0..n).filter(|&kk| p.cracked[kk]).map(|kk| (p.position(kk)[1] * 1e3).round() as i64).collect();
        cracks.sort();
        cracks.dedup();
        // The same strip on the snow alone at the final depth.
        let bare = pack.virgin_f64(after.1) * 2.0 * b;
        println!(
            "  {:2.0} mm, {:3.0} MPa, {:3.0} kPa      {:6.1}   {:10.0}          {:8.2}       {:8.0}     {:.0} at {:.2} mm (no crust {bare:.0}); cracks at y = {cracks:?} mm",
            t * 1e3,
            e * 1e-6,
            st * 1e-3,
            l * 1e3,
            f1,
            z1 * 1e3,
            peak,
            after.0,
            after.1 * 1e3
        );
    }
}
