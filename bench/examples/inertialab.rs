//! The crush front's momentum on the column contact (decision 0021):
//! prescribed motions run twice, with the inertia off and on, through the
//! World's step protocol (begin_step, commit, imprint), and the difference
//! read against ρ*·v_n² on the face (ρ* = ρ₀ρ₁/(ρ₁ − ρ₀)).
//!
//! PLUNGE: a flat plate pushed straight down at v. Expected
//!   ΔF_z = ρ*·v²·A, A the plate's crushing area (F_off / p_v(d)).
//! SKID: the plate edged at θ, held at depth d, moved sideways at u with
//!   its base leading and its lower edge trailing (a skidding ski).
//!   Expected ΔF_y = −ρ*·u²·d·L·sin²θ.
//!
//! FLOAT: the plate pitched nose-up by α, moving along its length at v
//!   under a fixed mean pressure q, its depth solved each step: the
//!   front's momentum, ρ*·v²·sin²α on the crushing base, lifts it as
//!   speed grows (planing). Snow `new10` by default.
//!
//! Usage: inertialab
//! Env: MODE (plunge, skid; both), SPEEDS (m/s, comma-separated), STEPS_H
//! (step sizes in ms; 1,0.5,0.25), CELLS (mm; 1,0.5), STATE (0 soft, 1
//! average, 2 hard Federolf; 1), DEG (skid edge angle; 30), DEPTH (skid
//! depth, mm; 4), ALPHA (float pitch, deg; 10), Q (float pressure, Pa;
//! 3000), SNOW (float: new10, favg).

use edge_core::body::BodyState;
use edge_core::math::{Mat3, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Columns, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

const LENGTH: f64 = 0.3;
const WIDTH: f64 = 0.07;

fn list(var: &str, scale: f64, default: &[f64]) -> Vec<f64> {
    std::env::var(var).ok().map(|s| s.split(',').map(|x| x.parse::<f64>().unwrap() * scale).collect()).unwrap_or(default.iter().map(|x| x * scale).collect())
}

fn main() {
    let mode = std::env::var("MODE").unwrap_or_default();
    let state: usize = std::env::var("STATE").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
    let pack = [Snowpack::federolf_soft(), Snowpack::federolf_average(), Snowpack::federolf_hard()][state].clone();
    let hs = list("STEPS_H", 1e-3, &[1.0, 0.5, 0.25]);
    let cells = list("CELLS", 1e-3, &[1.0, 0.5]);
    let rs = pack.front_density();
    println!("crush-front momentum: {}  ρ₀ {} ρ₁ {} kg/m³  ρ* {:.0} kg/m³", pack.name, pack.density, pack.crushed_density, rs);
    if mode.is_empty() || mode == "plunge" {
        let speeds = list("SPEEDS", 1.0, &[0.5, 2.0, 5.0]);
        println!("PLUNGE  ΔF_z against ρ*·v²·A");
        for &v in &speeds {
            for &cell in &cells {
                for &h in &hs {
                    let (off, _) = plunge(&pack, cell, h, v, false);
                    let (on, rep) = plunge(&pack, cell, h, v, true);
                    let d = rep.depth;
                    let area = off.z / pack.virgin_f64(d);
                    let want = rs * v * v * area;
                    println!(
                        "  v {v:4.1} m/s  cell {:4.2} mm  h {:5.3} ms  depth {:5.2} mm  F_off {:8.2} N  ΔF_z {:8.3} N  ρ*v²A {:8.3} N  ratio {:6.4}  reported {:8.3} N  front {:7.4} g/step (ρ*·A·v·h {:7.4})",
                        cell * 1e3,
                        h * 1e3,
                        d * 1e3,
                        off.z,
                        on.z - off.z,
                        want,
                        (on.z - off.z) / want,
                        rep.inertia.z,
                        rep.front * 1e3,
                        rs * area * v * h * 1e3
                    );
                }
            }
        }
    }
    if mode == "float" {
        let pack = match std::env::var("SNOW").as_deref() {
            Ok("favg") => Snowpack::federolf_average(),
            _ => Snowpack::new_snow_10(),
        };
        let speeds = list("SPEEDS", 1.0, &[2.0, 5.0, 10.0, 20.0]);
        let alpha: f64 = std::env::var("ALPHA").ok().and_then(|s| s.parse().ok()).unwrap_or(10.0);
        let q: f64 = std::env::var("Q").ok().and_then(|s| s.parse().ok()).unwrap_or(3000.0);
        let cell = cells[0];
        let rs = pack.front_density();
        println!("FLOAT  {}  ρ* {:.0} kg/m³  pitch {alpha}°, mean pressure {q} Pa, cell {} mm", pack.name, rs, cell * 1e3);
        for &v in &speeds {
            let (d_off, f_off) = float(&pack, cell, v, alpha.to_radians(), q, false);
            let (d_on, f_on) = float(&pack, cell, v, alpha.to_radians(), q, true);
            let sa = det::sin(alpha.to_radians());
            println!(
                "  v {v:5.1} m/s  depth off {:6.2} mm  on {:6.2} mm  (−{:5.1} %)  ρ*v²sin²α {:7.1} Pa  F_z {:6.2}/{:6.2} N  drag F_x {:+7.3}/{:+7.3} N",
                d_off * 1e3,
                d_on * 1e3,
                100.0 * (1.0 - d_on / d_off),
                rs * v * v * sa * sa,
                f_off.z,
                f_on.z,
                f_off.x,
                f_on.x
            );
        }
        return;
    }
    if mode.is_empty() || mode == "skid" {
        let speeds = list("SPEEDS", 1.0, &[2.0, 5.0, 10.0]);
        let deg: f64 = std::env::var("DEG").ok().and_then(|s| s.parse().ok()).unwrap_or(30.0);
        let depth: f64 = std::env::var("DEPTH").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(4.0) * 1e-3;
        let th = deg.to_radians();
        println!("SKID  edge {deg}°, depth {:.1} mm: ΔF_y against ρ*·u²·d·L·sin²θ (L the rings' span)", depth * 1e3);
        for &u in &speeds {
            for &cell in &cells {
                for &h in &hs {
                    let (off, _) = skid(&pack, cell, h, u, th, depth, false);
                    let (on, rep) = skid(&pack, cell, h, u, th, depth, true);
                    let want = rs * u * u * depth * rep.span * det::sin(th) * det::sin(th);
                    println!(
                        "  u {u:4.1} m/s  cell {:4.2} mm  h {:5.3} ms  F_off ({:+8.2}, {:8.2}) N  ΔF ({:+8.3}, {:+8.3}) N  ρ*u²dL·sin²θ {:8.3} N  ratio {:6.4}  reported ({:+8.3}, {:+8.3})  front/(ρ*·d·L·u·h) {:6.4}",
                        cell * 1e3,
                        h * 1e3,
                        off.y,
                        off.z,
                        on.y - off.y,
                        on.z - off.z,
                        want,
                        (off.y - on.y).abs() / want,
                        rep.inertia.y,
                        rep.inertia.z,
                        rep.front / (rs * depth * rep.span * u * h)
                    );
                }
            }
        }
    }
}

struct Rep {
    depth: f64,
    /// The rings' span along the plate: the contact's length.
    span: f64,
    inertia: Vec3,
    front: f64,
}

/// Mean snow force (no friction) over the last quarter of the run, with
/// the inertia diagnostics.
fn drive(pack: &Snowpack, cell: f64, h: f64, theta: f64, inertia: bool, n: usize, pose: &dyn Fn(usize) -> (f64, f64)) -> (Vec3, Rep) {
    let mut w = World::new(h);
    let rot = Mat3::exp_rot(Vec3::new(theta, 0.0, 0.0));
    let place = Placement { origin: Vec3::ZERO, rot };
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(LENGTH, WIDTH, 0.014)), Discretization::default(), place, None);
    let settings = ColumnSettings { inertia, ..ColumnSettings::default() };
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
    let ss: Vec<f64> = c.stations().iter().map(|st| st.s).collect();
    let span = ss.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - ss.iter().cloned().fold(f64::INFINITY, f64::min);
    let (mut f, mut rep, mut cnt) = (Vec3::ZERO, Rep { depth: 0.0, span, inertia: Vec3::ZERO, front: 0.0 }, 0);
    for i in 0..=n {
        let (y, d) = pose(i);
        let s = at(y, d);
        let ctx = EvalCtx { t: i as f64 * h, h, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        if i > 3 * n / 4 {
            f += c.reports().iter().fold(Vec3::ZERO, |a, r| a + r.force);
            rep.inertia += c.last_inertia;
            rep.front += c.last_front_mass;
            cnt += 1;
        }
        rep.depth = d;
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    let k = 1.0 / cnt as f64;
    rep.inertia = rep.inertia * k;
    rep.front *= k;
    (f * k, rep)
}

/// Pitched nose-up by α, moving +x at v over 2 plate lengths at 2 mm a
/// step, its trailing edge's depth solved each step so that the snow
/// carries q over the rings' span × width: the depth and force over the
/// last quarter.
fn float(pack: &Snowpack, cell: f64, v: f64, alpha: f64, q: f64, inertia: bool) -> (f64, Vec3) {
    let h = 2e-3 / v;
    let mut w = World::new(h);
    // Rolled about y by −α: the +x end (leading) rises.
    let rot = Mat3::exp_rot(Vec3::new(0.0, -alpha, 0.0));
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(LENGTH, WIDTH, 0.014)), Discretization::default(), Placement { origin: Vec3::ZERO, rot }, None);
    let mut c = ColumnContact::new(&m, ColumnSettings { inertia, ..ColumnSettings::default() });
    let base = w.states();
    let lowest = (0..c.stations().len())
        .flat_map(|k| {
            let st = &c.stations()[k];
            let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
            c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min);
    let ss: Vec<f64> = c.stations().iter().map(|st| st.s).collect();
    let span = ss.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - ss.iter().cloned().fold(f64::INFINITY, f64::min);
    let load = q * span * WIDTH;
    let mut snow = Snow::new(Terrain::flat(0.0), pack.clone());
    snow.columns = Columns::new(cell);
    let at = |dx: f64, depth: f64| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(dx, 0.0, -lowest - depth);
        }
        s
    };
    let n = (2.0 * LENGTH / (v * h)).round() as usize;
    let (mut d, mut dsum, mut fsum, mut cnt) = (1e-3_f64, 0.0, Vec3::ZERO, 0);
    for i in 0..=n {
        let x = v * h * i as f64;
        // Bracket and Illinois-secant on the depth: F_z rises with it.
        let fz = |c: &ColumnContact, snow: &Snow, dd: f64| c.snow_force_h(snow, &at(x, dd), h).0.z - load;
        let (mut lo, mut hi) = (0.0, d.max(1e-4));
        let (mut flo, mut fhi) = (-load, fz(&c, &snow, hi));
        while fhi < 0.0 {
            (lo, flo) = (hi, fhi);
            hi *= 1.5;
            fhi = fz(&c, &snow, hi);
            assert!(hi < 0.5, "load not carried");
        }
        let mut side = 0;
        for _ in 0..40 {
            let mid = (lo * fhi - hi * flo) / (fhi - flo);
            let fm = fz(&c, &snow, mid);
            if fm.abs() < 1e-4 * load || hi - lo < 1e-7 {
                d = mid;
                break;
            }
            if fm < 0.0 {
                (lo, flo) = (mid, fm);
                if side == -1 {
                    fhi *= 0.5;
                }
                side = -1;
            } else {
                (hi, fhi) = (mid, fm);
                if side == 1 {
                    flo *= 0.5;
                }
                side = 1;
            }
            d = mid;
        }
        let s = at(x, d);
        let ctx = EvalCtx { t: i as f64 * h, h, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        if i > 3 * n / 4 {
            dsum += d;
            fsum += c.reports().iter().fold(Vec3::ZERO, |a, r| a + r.force);
            cnt += 1;
        }
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    (dsum / cnt as f64, fsum * (1.0 / cnt as f64))
}

/// Pushed down at v from 1 mm to 1 mm + 20 mm·(v ≥ 1 ? 1 : v).
fn plunge(pack: &Snowpack, cell: f64, h: f64, v: f64, inertia: bool) -> (Vec3, Rep) {
    let travel = 0.01;
    let n = (travel / (v * h)).round() as usize;
    drive(pack, cell, h, 0.0, inertia, n, &|i| (0.0, 1e-3 + v * h * i as f64))
}

/// Edged at θ, pressed to `depth` in place, then moved sideways at u
/// with the base leading, over TRAVEL (m; 0.3) and at least 400
/// steps.
fn skid(pack: &Snowpack, cell: f64, h: f64, u: f64, theta: f64, depth: f64, inertia: bool) -> (Vec3, Rep) {
    let travel: f64 = std::env::var("TRAVEL").ok().and_then(|s| s.parse().ok()).unwrap_or(0.3);
    let n0 = 20;
    let n = n0 + ((travel / (u * h)).round() as usize).max(400);
    // Rolled by +θ about x, the plate's low edge is on −y and its base
    // faces (0, sin θ, −cos θ): moving +y the base advances into the
    // snow and the edge trails, as a skidding ski's does.
    drive(pack, cell, h, theta, inertia, n, &|i| if i < n0 { (0.0, depth * i as f64 / n0 as f64) } else { (u * h * (i - n0) as f64, depth) })
}
