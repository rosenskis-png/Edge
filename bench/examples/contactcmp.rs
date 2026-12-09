//! The old contact (stations, memory on grid edges) against the column
//! contact (decision 0010) on the same ski, poses and prescribed motion:
//! both start on fresh snow, are moved rigidly at fixed depth along a
//! straight line or a circle (a pure carve), committing and imprinting each
//! step, and report the snow force without friction, its yaw moment about
//! the mount point, and how the lateral and vertical forces spread along
//! the ski.
//!
//! Usage: contactcmp [edge_deg]
//! Env: DEPTH (mm, lowest point below the surface; 1), R (m; circle of
//! that radius, left turn; straight if unset), V (m/s, 8), H (ms, 2),
//! STEPS (150), CELL (column cell, mm; 0.25), MEM (memory cell, mm; 2),
//! MU_CRUSH (0), SWEEP=0, BINS (8), SLIP (deg, the ski yawed about the
//! mount against its path for the whole run, tip into the turn positive),
//! KICK (deg, a further yaw at the final pose only: out of its own groove).

use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::mossner_ski;
use edge_core::body::BodyState;
use edge_core::math::{Mat3, Vec3};
use edge_core::ski::{ColumnContact, ColumnSettings, ContactSettings, Discretization, SkiContact};
use edge_core::snow::{Columns, Memory, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

fn main() {
    let edge: f64 = std::env::args().nth(1).map(|s| s.parse().unwrap()).unwrap_or(15.0);
    let depth = env("DEPTH").unwrap_or(1.0) * 1e-3;
    let (v, h, steps, bins) = (env("V").unwrap_or(8.0), env("H").unwrap_or(2.0) * 1e-3, env("STEPS").unwrap_or(150.0) as usize, env("BINS").unwrap_or(8.0) as usize);
    let mut pack = Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9);
    pack.mu_crush = env("MU_CRUSH").unwrap_or(0.0);
    let sweep = std::env::var("SWEEP").as_deref() != Ok("0");
    let spec = CornerSpec {
        ski: mossner_ski("gs"),
        pack: pack.clone(),
        load: 43.0,
        edge_angle: -edge.to_radians(),
        pitch_kr: 0.0,
        h,
        disc: Discretization::default(),
        contact: ContactSettings { step_sweep: sweep, ..ContactSettings::default() },
        columns: None,
    };
    let c = Corner::build(&spec);
    let ski = &c.ski;
    let mut old = SkiContact::new(ski, spec.contact);
    let mut col = ColumnContact::new(ski, ColumnSettings { step_sweep: sweep, crease_filter: std::env::var("FILTER").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0), filter_depth: std::env::var("FDEPTH").is_ok(), ..ColumnSettings::default() });
    let mut snow_old = Snow::new(Terrain::flat(0.0), pack.clone());
    snow_old.memory = Memory::new(env("MEM").unwrap_or(2.0) * 1e-3);
    let mut snow_col = Snow::new(Terrain::flat(0.0), pack.clone());
    snow_col.columns = Columns::new(env("CELL").unwrap_or(0.25) * 1e-3);

    // Base pose: the build leaves the lowest vertex 10 µm above the snow.
    let mut base = c.world.states();
    for &b in &ski.bodies {
        base[b].x.z -= depth + 1e-5;
    }
    let mount = {
        let (t, hl) = (ski.toe.expect("binding"), ski.heel.expect("binding"));
        (base[ski.bodies[t.node]].point(t.local) + base[ski.bodies[hl.node]].point(hl.local)) * 0.5
    };
    // Yaw by `deg` about the vertical through `p`.
    let yaw = |s: &mut Vec<BodyState<f64>>, p: Vec3, deg: f64| {
        let rz = Mat3::exp_rot(Vec3::new(0.0, 0.0, deg.to_radians()));
        for &b in &ski.bodies {
            s[b].x = p + rz.mul_vec(s[b].x - p);
            s[b].r = rz.mul(&s[b].r);
        }
    };
    let (slip, kick) = (env("SLIP").unwrap_or(0.0), env("KICK").unwrap_or(0.0));
    yaw(&mut base, mount, slip);
    let radius = env("R");
    // Rigid motion after travel u along the path: (states, mount, heading).
    let at = |u: f64| -> (Vec<BodyState<f64>>, Vec3, Vec3) {
        let mut s = base.clone();
        match radius {
            None => {
                for &b in &ski.bodies {
                    s[b].x.x += u;
                    s[b].v = Vec3::new(v, 0.0, 0.0);
                }
                (s, mount + Vec3::new(u, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0))
            }
            Some(r) => {
                let phi = u / r;
                let centre = mount + Vec3::new(0.0, r, 0.0);
                let rz = Mat3::exp_rot(Vec3::new(0.0, 0.0, phi));
                for &b in &ski.bodies {
                    s[b].x = centre + rz.mul_vec(base[b].x - centre);
                    s[b].r = rz.mul(&base[b].r);
                    s[b].w = Vec3::new(0.0, 0.0, v / r);
                    s[b].v = Vec3::new(0.0, 0.0, v / r).cross(s[b].x - centre);
                }
                (s, centre + rz.mul_vec(mount - centre), rz.mul_vec(Vec3::new(1.0, 0.0, 0.0)))
            }
        }
    };
    let t0 = std::time::Instant::now();
    for i in 0..steps {
        let (s, _, _) = at(v * h * i as f64);
        let ctx_o = EvalCtx { t: h * i as f64, h, snow: &snow_old };
        old.commit(&ctx_o, &s);
        old.imprint(&s, &mut snow_old);
        snow_old.finish_step();
        let ctx_c = EvalCtx { t: h * i as f64, h, snow: &snow_col };
        col.begin_step(&ctx_c, &s);
        col.commit(&ctx_c, &s);
        col.imprint(&s, &mut snow_col);
        snow_col.finish_step();
    }
    let (mut s, m0, head) = at(v * h * steps as f64);
    yaw(&mut s, m0, kick);
    let side = Vec3::new(-head.y, head.x, 0.0);
    println!(
        "contact comparison: edge {edge}°, depth {:.2} mm, {}, {} steps of {:.1} mm, sweep {sweep}, μ_c {}, slip {slip}°, kick {kick}°  ({:.1} s)",
        depth * 1e3,
        radius.map_or("straight".to_string(), |r| format!("circle R {r} m")),
        steps,
        v * h * 1e3,
        pack.mu_crush,
        t0.elapsed().as_secs_f64()
    );
    // (along-ski coordinate, force, moment about the point, point).
    let old_w: Vec<(Vec3, Vec3, Vec3)> = (0..old.stations().len()).map(|k| { let (p, f, m, _) = old.station_wrench(k, &snow_old, &s); (p, f, m) }).collect();
    let col_w = col.ring_wrenches(&snow_col, &s);
    let report = |name: &str, w: &[(Vec3, Vec3, Vec3)]| -> Vec<(f64, f64)> {
        let (mut f, mut mz) = (Vec3::ZERO, 0.0);
        for (p, fk, mk) in w {
            f += *fk;
            mz += ((*p - m0).cross(*fk) + *mk).z;
        }
        println!("  {name:<8} F_lat {:+8.1} N  F_z {:+8.1} N  F_fore {:+7.1} N  M_z {:+7.2} N·m", f.dot(side), f.z, f.dot(head), mz);
        // Bins along the ski.
        let xs: Vec<f64> = w.iter().map(|(p, _, _)| (*p - m0).dot(head)).collect();
        let (lo, hi) = (-1.0, 0.9);
        let mut out = vec![(0.0, 0.0); bins];
        for (k, (_, fk, _)) in w.iter().enumerate() {
            let b = (((xs[k] - lo) / (hi - lo) * bins as f64).floor() as isize).clamp(0, bins as isize - 1) as usize;
            out[b].0 += fk.dot(side);
            out[b].1 += fk.z;
        }
        out
    };
    let a = report("old", &old_w);
    let b = report("columns", &col_w);
    println!("  bin (m from mount)    F_lat old / col (N)     F_z old / col (N)");
    for k in 0..bins {
        let x0 = -1.0 + 1.9 * k as f64 / bins as f64;
        println!("  {:+5.2} … {:+5.2}   {:+8.1} {:+8.1}    {:+8.1} {:+8.1}", x0, x0 + 1.9 / bins as f64, a[k].0, b[k].0, a[k].1, b[k].1);
    }
}
