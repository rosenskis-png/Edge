//! The crush front's momentum (decision 0021) on prescribed motions through
//! the step protocol (begin_step, commit, imprint): a plate pushed straight
//! down gains ρ*·v²·A over the same motion without it, A its crushing area,
//! whatever the step; an edged plate skidding base-first gains ρ*·u²·d·L·sin²θ
//! along its base normal. `bench/examples/inertialab.rs` prints the sweeps.

use edge_core::math::{Mat3, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Columns, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

const LENGTH: f64 = 0.3;
const WIDTH: f64 = 0.07;

/// The plate rolled by θ about x, moved to (0, y(i), −depth(i)) below the
/// surface at step i of h: the mean snow force over the last quarter, and
/// the rings' span.
fn drive(h: f64, theta: f64, inertia: bool, n: usize, pose: &dyn Fn(usize) -> (f64, f64)) -> (Vec3, f64) {
    let mut w = World::new(h);
    let place = Placement { origin: Vec3::ZERO, rot: Mat3::exp_rot(Vec3::new(theta, 0.0, 0.0)) };
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(LENGTH, WIDTH, 0.014)), Discretization::default(), place, None);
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
    let mut snow = Snow::new(Terrain::flat(0.0), Snowpack::federolf_average());
    snow.columns = Columns::new(1e-3);
    let (mut f, mut cnt) = (Vec3::ZERO, 0);
    for i in 0..=n {
        let (y, d) = pose(i);
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, y, -lowest - d);
        }
        let ctx = EvalCtx { t: i as f64 * h, h, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        if i > 3 * n / 4 {
            f += c.reports().iter().fold(Vec3::ZERO, |a, r| a + r.force);
            cnt += 1;
        }
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    (f * (1.0 / cnt as f64), span)
}

#[test]
fn plunge_gains_rho_star_v_squared() {
    let rs = Snowpack::federolf_average().front_density();
    assert!((rs - 1260.0).abs() < 1e-9);
    let v = 5.0;
    let mut gains = Vec::new();
    for h in [1e-3_f64, 0.5e-3] {
        let n = (0.01 / (v * h)).round() as usize;
        let pose = |i: usize| (0.0, 1e-3 + v * h * i as f64);
        let (off, span) = drive(h, 0.0, false, n, &pose);
        let (on, _) = drive(h, 0.0, true, n, &pose);
        // The crushing area: the flat face over the rings' span (the
        // cell-averaged law integrates a flat face exactly, `columns.rs`).
        // Not the force over p_v at the depth: under the series element
        // (0022) a 5 m/s crush stands above the quasi-static curve.
        let area = WIDTH * span;
        gains.push((on.z - off.z, rs * v * v * area));
    }
    assert!((gains[0].0 - gains[0].1).abs() < 1e-9 * gains[0].1, "ΔF_z {} against ρ*v²A {}", gains[0].0, gains[0].1);
    // The same gain at half the step: no dependence on h.
    assert!((gains[1].0 - gains[0].0).abs() < 1e-6 * gains[0].0, "{} at 0.5 ms against {} at 1 ms", gains[1].0, gains[0].0);
}

#[test]
fn skid_gains_along_the_base_normal() {
    let rs = Snowpack::federolf_average().front_density();
    let (u, th, depth, h) = (5.0, 30f64.to_radians(), 4e-3, 1e-3);
    let n0 = 20;
    let n = n0 + 400;
    let pose = |i: usize| if i < n0 { (0.0, depth * i as f64 / n0 as f64) } else { (u * h * (i - n0) as f64, depth) };
    let (off, span) = drive(h, th, false, n, &pose);
    let (on, _) = drive(h, th, true, n, &pose);
    let d = on - off;
    let want = rs * u * u * depth * span * det::sin(th) * det::sin(th);
    assert!((-d.y / want - 1.0).abs() < 0.03, "ΔF_y {} against ρ*u²dL·sin²θ {}", -d.y, want);
    // Along the base normal (0, sin θ, −cos θ): the snow pushes back (−sin θ, cos θ).
    assert!((d.z / -d.y - 1.0 / det::tan(th)).abs() < 0.01, "direction {} against cot θ {}", d.z / -d.y, 1.0 / det::tan(th));
}
