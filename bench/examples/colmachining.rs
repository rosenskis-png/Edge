//! `machining` on the column contact (decision 0010): an edged tool under
//! a fixed vertical load per unit length is pushed sideways through flat
//! snow, imprinting as it goes; F_c/N, the sideways over the vertical snow
//! force, is reported in units of tan Ψ. Frictionless (μ_c via MU_CRUSH)
//! it should be 1 at any step, up to springback (0003).
//!
//! Usage: colmachining [load_N_per_m] [deg]
//! Env: CELLS (comma-separated mm; 0.5,0.25,0.125), STEPS (240), SWEEP=0,
//! MU_CRUSH (0), STATE (1 average, 2 hard Federolf; both), HV (N/mm³: a
//! Mössner snow, once), COARSE (the blocks' largest stride; 5, 1: off), COARSE_N, TRACE.

use edge_core::body::BodyState;
use edge_core::math::{Mat3, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Columns, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

const LENGTH: f64 = 0.3;
const WIDTH: f64 = 0.07;

fn main() {
    let load: f64 = std::env::args().nth(1).map(|s| s.parse().unwrap()).unwrap_or(700.0);
    let degs: Vec<f64> = std::env::args().nth(2).map(|s| vec![s.parse().unwrap()]).unwrap_or(vec![15.0, 30.0, 45.0, 60.0]);
    let cells: Vec<f64> = std::env::var("CELLS").ok().map(|s| s.split(',').map(|x| x.parse::<f64>().unwrap() * 1e-3).collect()).unwrap_or(vec![0.5e-3, 0.25e-3, 0.125e-3]);
    let mu_c: f64 = std::env::var("MU_CRUSH").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0);
    let states: Vec<usize> = std::env::var("STATE").ok().map(|s| vec![s.parse().unwrap()]).unwrap_or(vec![1, 2]);
    println!("column machining: load {load} N/m, μ_c {mu_c}, F_c/N in units of tan Ψ");
    for st in states {
        // HV (N/mm³): a Mössner snow instead (the cell calibration, 0010).
        let mut pack = match std::env::var("HV").ok().and_then(|s| s.parse::<f64>().ok()) {
            Some(hv) => Snowpack::mossner("H_V", hv * 1e9),
            None if st == 1 => Snowpack::federolf_average(),
            None => Snowpack::federolf_hard(),
        };
        pack.mu_crush = mu_c;
        for &deg in &degs {
            for &cell in &cells {
                let t0 = std::time::Instant::now();
                let (e, ratio, ncol) = run(&pack, cell, deg.to_radians(), load * LENGTH);
                let t = det::tan(deg.to_radians());
                println!(
                    "  {:<24} {deg:3.0}°  cell {:6.4} mm  depth {:6.3} mm  F_c/N {:6.3} ({:5.3} tan Ψ)  columns {ncol:6}  {:.1} s",
                    pack.name,
                    cell * 1e3,
                    e * 1e3,
                    ratio,
                    ratio / t,
                    t0.elapsed().as_secs_f64()
                );
            }
        }
    }
}

/// (depth at the end, mean F_c/N over the last half of the travel, columns in contact).
fn run(pack: &Snowpack, cell: f64, theta: f64, n_total: f64) -> (f64, f64, usize) {
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(theta, 0.0, 0.0));
    let place = Placement { origin: Vec3::ZERO, rot };
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(LENGTH, WIDTH, 0.014)), Discretization::default(), place, None);
    let settings = ColumnSettings { step_sweep: std::env::var("SWEEP").as_deref() != Ok("0"), crease_filter: std::env::var("FILTER").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0), filter_depth: std::env::var("FDEPTH").is_ok(), coarse: std::env::var("COARSE").ok().and_then(|s| s.parse().ok()).unwrap_or(ColumnSettings::default().coarse), coarse_res: std::env::var("COARSE_N").ok().and_then(|s| s.parse().ok()).unwrap_or(ColumnSettings::default().coarse_res), ..ColumnSettings::default() };
    let mut c = ColumnContact::new(&m, settings);
    let base = w.states();
    let lowest = (0..c.stations().len())
        .flat_map(|k| {
            let st = &c.stations()[k];
            let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
            c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min);
    let mut snow = Snow::new(Terrain::flat(0.0), pack.clone());
    snow.columns = Columns::new(cell);
    let at = |dy: f64, depth: f64| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, dy, -lowest - depth);
        }
        s
    };
    let solve = |c: &ColumnContact, snow: &Snow, y: f64| -> f64 {
        let (mut lo, mut hi) = (0.0, 1e-4);
        while c.snow_force(snow, &at(y, hi)).0.z < n_total {
            hi *= 2.0;
            assert!(hi < 0.5, "load not carried");
        }
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if c.snow_force(snow, &at(y, mid)).0.z < n_total {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        hi
    };
    let mut e = 0.0;
    for _ in 0..20 {
        e = solve(&c, &snow, 0.0);
        let s = at(0.0, e);
        // The step protocol, as the World runs it: begin_step (the sweep
        // since the last commit, fresh pass caches), then the commit. The
        // commit evaluates on what begin_step set up.
        let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    let travel = (12.0 * e / det::tan(theta)).max(5e-3);
    let n: usize = std::env::var("STEPS").ok().and_then(|s| s.parse().ok()).unwrap_or(240);
    let (mut sum, mut cnt) = (0.0, 0);
    for i in 1..=n {
        let y = travel * i as f64 / n as f64;
        e = solve(&c, &snow, y);
        let s = at(y, e);
        let f = c.snow_force(&snow, &s).0;
        if i > n / 2 {
            sum += -f.y / f.z;
            cnt += 1;
        }
        if std::env::var("TRACE").is_ok() && (i % (n / 12).max(1) == 0 || (std::env::var("TRACE").as_deref() == Ok("all") && i > n / 2 && i < n / 2 + 16)) {
            println!("    y {:6.2} mm  depth {:.4} mm  F_c/N {:.4}", y * 1e3, e * 1e3, -f.y / f.z);
            if std::env::var("TRACE").as_deref() == Ok("all") {
                for (k, ff) in c.face_forces(&snow, &s).iter().enumerate() {
                    if ff.norm() > 1e-3 {
                        let v = c.sections()[0].verts[k];
                        println!("        face {k:2} at ({:+.2}, {:.2}) mm: F ({:+8.3}, {:+8.3}, {:+8.3})", v[0] * 1e3, v[1] * 1e3, ff.x, ff.y, ff.z);
                    }
                }
            }
        }
        let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    (e, sum / cnt as f64, c.last_columns)
}
