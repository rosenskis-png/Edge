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
//! 3. Ski on crust: Mössner's GS ski lying flat on the crust, its bending
//!    stiffness, width and camber from the profile, solved with the plate.
//!    A skier's load on the boot sole ramps up until the crust cracks; the
//!    ski's sinkage at the boot is reported before and after, and against
//!    the same ski on the snow alone.
//!
//! Usage: crustlab [check | break | ski]   env H (node spacing in units of
//! ℓ; 1/6 for the strip, 1/4 for the ski), CRUST (one ski row, 0-based)
use edge_bench::sledge::mossner_ski;
use edge_core::math::det;
use edge_core::ski::SkiProfile;
use edge_core::snow::{Beam, Crust, Plate, Snowpack};

fn main() {
    let which = std::env::args().nth(1).unwrap_or_default();
    if which.is_empty() || which == "check" {
        check();
    }
    if which.is_empty() || which == "break" {
        breaks();
    }
    if which.is_empty() || which == "ski" {
        ski();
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

/// The GS ski flat on a crust over soft snow, loaded through the boot sole
/// (±150 mm about the boot centre, uniform).
fn ski() {
    let pack = Snowpack::federolf_soft();
    let k = pack.column.max_slope();
    let frac = env("H").unwrap_or(0.25);
    let prof = SkiProfile::new(mossner_ski("gs"));
    let len = prof.length();
    let mount = prof.s_mount();
    let sole = 0.15;
    println!("\nski on crust: Mössner GS ({len} m, EI at the boot {:.0} N·m²) flat on a crust over {}", prof.section(mount).ei_flap, pack.name);
    println!("  load on the boot sole ±{} mm; sinkage of the base below the surface at the boot centre (camber {:.1} mm closes first)", sole * 1e3, prof.base_height(mount) * 1e3);
    println!("  crust (t, E, σ_t)          ℓ (mm)  h (mm)   holds up to (N)  sinkage there (mm)  after breaking (mm)  no crust (mm)  cracked span (mm)");
    let crusts = [(0.005, 50e6, 200e3), (0.01, 50e6, 200e3), (0.02, 50e6, 200e3), (0.01, 400e6, 120e3), (0.02, 400e6, 120e3)];
    // env CRUST: run only that row (0-based).
    let only = env("CRUST").map(|c| c as usize);
    for (i, (t, e, st)) in crusts.into_iter().enumerate() {
        if only.is_some_and(|o| o != i) {
            continue;
        }
        let crust = Crust { thickness: t, modulus: e, poisson: 0.2, strength: st };
        let l = crust.length(k);
        // At least three nodes across the waist's half-width.
        let h = (l * frac).min(prof.width(0.5 * len) / 6.0);
        let margin = 3.0 * l + 2.0 * h;
        let ny = ((len + 2.0 * margin) / h).ceil() as usize + 1;
        let half_x = 0.5 * 0.1 + margin;
        let nx = 2 * (half_x / h).ceil() as usize + 1;
        let origin = [-((nx / 2) as f64) * h, -margin];
        let make = || {
            let mut p = Plate::new(crust, h, nx, ny, origin);
            let s_at = |j: usize| origin[1] + j as f64 * h;
            let on: Vec<bool> = (0..ny).map(|j| (0.0..=len).contains(&s_at(j))).collect();
            let loaded: Vec<bool> = (0..ny).map(|j| (s_at(j) - mount).abs() <= sole).collect();
            let nl = loaded.iter().filter(|&&b| b).count() as f64;
            p.beam = Some(Beam {
                x: 0.0,
                ei: (0..ny).map(|j| if on[j] { prof.section(s_at(j)).ei_flap } else { 0.0 }).collect(),
                half_width: (0..ny).map(|j| if on[j] { 0.5 * prof.width(s_at(j)) } else { 0.0 }).collect(),
                lift: (0..ny).map(|j| if on[j] { prof.base_height(s_at(j)) } else { 0.0 }).collect(),
                load: (0..ny).map(|j| if loaded[j] { 1.0 / nl } else { 0.0 }).collect(),
                on,
                v: vec![0.0; ny],
            });
            p
        };
        let boot = ((mount - origin[1]) / h).round() as usize;
        let n = nx * ny;
        let depth = vec![f64::NAN; n];
        let force = vec![0.0; n];
        let unit: Vec<f64> = make().beam.unwrap().load;
        let press = |p: &mut Plate, load: f64| -> f64 {
            let b = p.beam.as_mut().unwrap();
            for (l, u) in b.load.iter_mut().zip(&unit) {
                *l = load * u;
            }
            p.solve(&pack, &depth, &force).expect("solve");
            // Sinkage of the base: the contact line's drop less the
            // camber that closes first.
            let b = p.beam.as_ref().unwrap();
            b.v[boot] - b.lift[boot]
        };
        // The same ski on the snow alone: every node cracked.
        let mut bare = make();
        bare.cracked.iter_mut().for_each(|c| *c = true);

        let mut p = make();
        let step = 50.0;
        let mut first = None;
        let mut load = 0.0;
        for _ in 0..80 {
            load += step;
            let snap = (p.w.clone(), p.dp.clone(), p.beam.as_ref().unwrap().v.clone());
            let restore = |p: &mut Plate, s: &(Vec<f64>, Vec<f64>, Vec<f64>)| {
                p.w.clone_from(&s.0);
                p.dp.clone_from(&s.1);
                p.beam.as_mut().unwrap().v.clone_from(&s.2);
            };
            press(&mut p, load);
            if p.crack() > 0 {
                p.cracked.iter_mut().for_each(|c| *c = false);
                let (mut lo, mut hi) = (load - step, load);
                let mut sink = 0.0;
                for _ in 0..10 {
                    let mid = 0.5 * (lo + hi);
                    restore(&mut p, &snap);
                    let v = press(&mut p, mid);
                    let k = p.crack();
                    p.cracked.iter_mut().for_each(|c| *c = false);
                    if k > 0 {
                        hi = mid;
                    } else {
                        lo = mid;
                        sink = v;
                    }
                }
                restore(&mut p, &snap);
                press(&mut p, hi);
                let mut v = 0.0;
                while p.crack() > 0 {
                    v = press(&mut p, hi);
                }
                let vb = press(&mut bare, hi);
                first = Some((lo, sink, v, vb));
                break;
            }
            p.commit(&pack);
        }
        let ys: Vec<f64> = (0..n).filter(|&kk| p.cracked[kk]).map(|kk| p.position(kk)[1]).collect();
        let span = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - ys.iter().cloned().fold(f64::INFINITY, f64::min);
        match first {
            Some((f, v0, v1, vb)) => println!(
                "  {:2.0} mm, {:3.0} MPa, {:3.0} kPa    {:6.1}  {:5.1}   {:12.0}     {:12.2}       {:12.1}       {:10.1}    {:8.0}",
                t * 1e3,
                e * 1e-6,
                st * 1e-3,
                l * 1e3,
                h * 1e3,
                f,
                v0 * 1e3,
                v1 * 1e3,
                vb * 1e3,
                span * 1e3
            ),
            None => println!("  {:2.0} mm, {:3.0} MPa, {:3.0} kPa    {:6.1}  {:5.1}   holds past {load:.0} N", t * 1e3, e * 1e-6, st * 1e-3, l * 1e3, h * 1e3),
        }
    }
}
