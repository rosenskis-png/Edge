//! Ski–snow contact: the force is the exact gradient of the contact work,
//! and the column law gives Mössner's F_n = H_V·V.

use edge_core::body::{BodyState, Wrench};
use edge_core::math::{Mat3, Vec3};
use edge_core::ski::{ContactSettings, Discretization, Placement, SkiContact, SkiModel, SkiProfile, preset, uniform_test_beam};
use edge_core::snow::{Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

fn ski(world: &mut World, name: &str, place: Placement) -> (SkiModel, SkiContact) {
    let p = SkiProfile::new(preset(name).unwrap());
    let m = SkiModel::build(world, p, Discretization::default(), place, Some(0.31));
    // Memory frozen within the step: these checks are of the force law over
    // a fixed field (the step sweep makes the field depend on the pose).
    let c = SkiContact::new(&m, ContactSettings { step_sweep: false, ..ContactSettings::default() });
    (m, c)
}

/// Lowest point of a station's section below the terrain (m).
fn depth(c: &SkiContact, k: usize, states: &[BodyState<f64>], nodes: &[usize], terrain: &Terrain) -> f64 {
    let st = &c.stations()[k];
    let (p, r) = st.pose(&states[nodes[st.node]], &states[nodes[st.node + 1]]);
    c.sections()[k]
        .verts
        .iter()
        .map(|v| {
            let q = p + r.mul_vec(Vec3::new(0.0, v[0], v[1]));
            terrain.height(q.x, q.y) - q.z
        })
        .fold(f64::NEG_INFINITY, f64::max)
}

/// For an edged, pitched, yawed ski on a slope, over snow whose memory has
/// a groove in it: the station force on both nodes equals −∇E for every one
/// of the 12 node coordinates.
#[test]
fn force_is_gradient_of_contact_work() {
    gradient_check(Snowpack::groomed());
    // Crush-front snow with the plate-scale k_e: its 0.4 mm elastic band is
    // wide enough for this groove to show every regime (the surface k_e
    // leaves a 20 µm band; same code path as groomed).
    gradient_check(Snowpack::federolf_plate(1));
    gradient_check(Snowpack::federolf_plate(2));
}

fn gradient_check(mut pack: Snowpack) {
    // Crushing friction dissipates and is not part of the column work.
    pack.mu_crush = 0.0;
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(0.0, 0.0, 0.4)).mul(&Mat3::exp_rot(Vec3::new(0.02, 0.0, 0.0))).mul(&Mat3::exp_rot(Vec3::new(0.55, 0.0, 0.0)));
    let place = Placement { origin: Vec3::new(0.1, 0.2, 1.0), rot };
    let (m, mut c) = ski(&mut w, "All-mountain", place);
    let states = w.states();
    let k = c.stations().len() / 2;
    let st = c.stations()[k].clone();
    let st = &st;
    let (p, _) = st.pose(&states[m.bodies[st.node]], &states[m.bodies[st.node + 1]]);
    // Plane slope through the station, then lower it until the edge is 3 mm in.
    let mk = |z: f64| Terrain::slope(Vec3::new(p.x, p.y, z), 0.3, vec![]);
    let d0 = depth(&c, k, &states, &m.bodies, &mk(p.z));
    let terrain = mk(p.z - d0 + 3e-3);
    let mut snow = Snow::new(terrain, pack);
    // Groove: the ski's own imprint from a pose 0.3 mm deeper and 0.5 mm to
    // the side, so the section now sees free, elastic-reload and virgin
    // snow, with steep memory gradients at the groove walls.
    let mut shifted = states.clone();
    for &b in &m.bodies {
        shifted[b].x += Vec3::new(0.0, 0.0005, -0.0003);
    }
    c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &shifted);
    c.imprint(&shifted, &mut snow);
    snow.finish_step();
    assert!(snow.memory.tile_count() > 0);
    let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
    let (ia, ib) = (m.bodies[st.node], m.bodies[st.node + 1]);
    let mut out = [Wrench::zero(); 2];
    c.eval_f64(k, &ctx, &[states[ia], states[ib]], &mut out);
    let fz = out[0].f.z + out[1].f.z;
    assert!(fz > 10.0, "station must be loaded: {fz} N");
    let e0 = c.station_work(k, &snow, &states);
    // Regimes present on the section.
    {
        let (pp, r) = st.pose(&states[ia], &states[ib]);
        let sec = &c.sections()[k];
        let n = sec.verts.len();
        let mut kinds = [0; 3];
        for j in 0..n {
            let (a, b) = (sec.verts[j], sec.verts[(j + 1) % n]);
            for f in 0..2000 {
                let t = f as f64 / 2000.0;
                let q = pp + r.mul_vec(Vec3::new(0.0, a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t));
                let dl = snow.terrain.height(q.x, q.y) - q.z;
                let dp = snow.memory.at(q.x, q.y);
                if dl <= dp { kinds[0] += 1 } else if snow.pack.pressure(dl, dp) < snow.pack.ke * (dl - dp) * (1.0 - 1e-9) { kinds[2] += 1 } else { kinds[1] += 1 }
            }
        }
        assert!(kinds.iter().all(|&n| n > 20), "all regimes on the section: {kinds:?}");
    }
    assert!(e0 > 0.0);
    let scale = out.iter().map(|w| w.f.norm()).fold(0.0, f64::max);
    for (slot, body) in [(0, ia), (1, ib)] {
        for d in 0..6 {
            let eps = 1e-7;
            let perturb = |sgn: f64| {
                let mut s = states.clone();
                let mut e = Vec3::ZERO;
                match d % 3 {
                    0 => e.x = sgn * eps,
                    1 => e.y = sgn * eps,
                    _ => e.z = sgn * eps,
                }
                if d < 3 {
                    s[body].x += e;
                } else {
                    s[body].r = Mat3::exp_rot(e).mul(&s[body].r);
                }
                c.station_work(k, &snow, &s)
            };
            let g = (perturb(1.0) - perturb(-1.0)) / (2.0 * eps);
            let w = &out[slot];
            let got = [w.f.x, w.f.y, w.f.z, w.t.x, w.t.y, w.t.z][d];
            // Torque units: compare against force scale × lever (~0.1 m).
            let tol = 1e-7 * scale * if d < 3 { 1.0 } else { 0.1 };
            assert!((got + g).abs() < tol, "node {slot} coord {d}: force {got} vs −∂E {}", -g);
        }
    }
}

/// A flat-based beam pressed flat into Mössner snow: vertical force H_V·V.
#[test]
fn flat_press_gives_hardness_times_volume() {
    let mut w = World::new(1e-3);
    let place = Placement { origin: Vec3::new(0.0, 0.0, 0.0), rot: Mat3::identity() };
    let p = SkiProfile::new(uniform_test_beam(1.6, 0.08, 0.014));
    let m = SkiModel::build(&mut w, p, Discretization::default(), place, None);
    let c = SkiContact::new(&m, ContactSettings::default());
    let delta = 1.5e-4;
    let pack = Snowpack::hard_piste();
    let hv = pack.column.initial_hardness();
    let snow = Snow::new(Terrain::flat(delta), pack);
    let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
    let states = w.states();
    let mut fz = 0.0;
    let mut out = [Wrench::zero(); 2];
    for k in 0..c.term_count() {
        let st = &c.stations()[k];
        c.eval_f64(k, &ctx, &[states[m.bodies[st.node]], states[m.bodies[st.node + 1]]], &mut out);
        fz += out[0].f.z + out[1].f.z;
        assert!(out[0].f.x.abs() + out[1].f.x.abs() < 1e-9 * fz.abs().max(1.0));
    }
    // Footprint: full width less the rounded edge corners (r = 0.05 mm,
    // sinkage 0.15 mm, so the corner arcs are fully under the surface).
    let v = delta * 0.08 * 1.6;
    let expect = hv * v;
    assert!((fz - expect).abs() < 2e-3 * expect, "F = {fz} N, H·V = {expect} N");
}

/// The dual-number Jacobian the solver uses, against finite differences of
/// the force. It omits only the station map's geometric stiffness (measured
/// here at ~1e-5 of the contact stiffness).
#[test]
fn jacobian_matches_finite_differences() {
    jacobian_check(Snowpack::groomed(), false);
    jacobian_check(Snowpack::federolf_plate(1), false);
    // With the step sweep: the strip the section swept since the last
    // commit, whose floor moves with the vertex, and the crush-work flux.
    jacobian_check(Snowpack::groomed(), true);
    jacobian_check(Snowpack::federolf_average(), true);
}

fn jacobian_check(pack: Snowpack, sweep: bool) {
    use edge_core::math::{Dual, perturb_rot};
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(0.0, 0.0, 0.4)).mul(&Mat3::exp_rot(Vec3::new(0.02, 0.0, 0.0))).mul(&Mat3::exp_rot(Vec3::new(0.55, 0.0, 0.0)));
    let place = Placement { origin: Vec3::new(0.1, 0.2, 1.0), rot };
    let (m, mut c) = ski(&mut w, "All-mountain", place);
    let states = w.states();
    let k = c.stations().len() / 2;
    let st = c.stations()[k].clone();
    let (p, _) = st.pose(&states[m.bodies[st.node]], &states[m.bodies[st.node + 1]]);
    let mk = |z: f64| Terrain::slope(Vec3::new(p.x, p.y, z), 0.3, vec![]);
    let d0 = depth(&c, k, &states, &m.bodies, &mk(p.z));
    let mut snow = Snow::new(mk(p.z - d0 + 3e-3), pack);
    let mut shifted = states.clone();
    for &b in &m.bodies {
        shifted[b].x += Vec3::new(0.0, 0.0005, -0.0003);
    }
    c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &shifted);
    c.imprint(&shifted, &mut snow);
    snow.finish_step();
    let mut c = SkiContact::new(&m, ContactSettings { step_sweep: sweep, ..ContactSettings::default() }); // fresh bristles
    if sweep {
        // Last commit at the shifted pose (at rest, so the bristles stay at
        // zero): the section has since moved 0.5 mm across and 0.3 mm up.
        c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &shifted);
    }
    let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
    let (ia, ib) = (m.bodies[st.node], m.bodies[st.node + 1]);
    let base = [states[ia], states[ib]];
    // AD: seed positions only.
    let seed = |s: &BodyState<f64>, o: usize| {
        let var = |i: usize| Dual::<12>::var(0.0, o + i);
        BodyState::<Dual<12>> { x: Vec3::cst(s.x) + Vec3::new(var(0), var(1), var(2)), r: perturb_rot(&s.r, Vec3::new(var(3), var(4), var(5))), v: Vec3::cst(s.v), w: Vec3::cst(s.w) }
    };
    let mut out = [Wrench::<Dual<12>>::zero(); 2];
    c.eval_d12(k, &ctx, &[seed(&base[0], 0), seed(&base[1], 6)], &mut out);
    let comps = |w: &[Wrench<f64>; 2]| [w[0].f.x, w[0].f.y, w[0].f.z, w[0].t.x, w[0].t.y, w[0].t.z, w[1].f.x, w[1].f.y, w[1].f.z, w[1].t.x, w[1].t.y, w[1].t.z];
    let ad: Vec<[f64; 12]> = {
        let o = [out[0].f.x, out[0].f.y, out[0].f.z, out[0].t.x, out[0].t.y, out[0].t.z, out[1].f.x, out[1].f.y, out[1].f.z, out[1].t.x, out[1].t.y, out[1].t.z];
        o.iter().map(|d| d.d).collect()
    };
    let eps = 1e-8;
    let (mut num, mut den, mut worst) = (0.0, 0.0, 0.0f64);
    for col in 0..12 {
        let eval = |sgn: f64| {
            let mut s = base;
            let b = col / 6;
            let mut e = Vec3::ZERO;
            match col % 3 {
                0 => e.x = sgn * eps,
                1 => e.y = sgn * eps,
                _ => e.z = sgn * eps,
            }
            if col % 6 < 3 {
                s[b].x += e;
            } else {
                s[b].r = Mat3::exp_rot(e).mul(&s[b].r);
            }
            let mut o = [Wrench::zero(); 2];
            c.eval_f64(k, &ctx, &s, &mut o);
            comps(&o)
        };
        let (fp, fm) = (eval(1.0), eval(-1.0));
        for row in 0..12 {
            let fd = (fp[row] - fm[row]) / (2.0 * eps);
            num += (ad[row][col] - fd) * (ad[row][col] - fd);
            den += fd * fd;
            worst = worst.max((ad[row][col] - fd).abs());
        }
    }
    let rel = (num / den).sqrt();
    assert!(rel < 1e-4, "Jacobian relative error {rel:.3e} (worst entry {worst:.3e}, norm {:.3e})", den.sqrt());
}

/// Sideways cutting at fixed depth: with the step sweep the force after one
/// long step matches ten short ones; with memory frozen at the step start
/// the trailing face re-crushes the strip the edge swept and the sideways
/// force falls (0003, 2026-12-07 b).
#[test]
fn step_sweep_removes_step_dependence() {
    let (theta, depth, dy) = (45f64.to_radians(), 2e-3, 1e-3);
    let run = |sweep: bool, steps: usize| -> Vec3 {
        let mut w = World::new(1e-3);
        let place = Placement { origin: Vec3::ZERO, rot: Mat3::exp_rot(Vec3::new(theta, 0.0, 0.0)) };
        let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(0.3, 0.07, 0.014)), Discretization::default(), place, None);
        let mut c = SkiContact::new(&m, ContactSettings { step_sweep: sweep, ..ContactSettings::default() });
        let base = w.states();
        let lowest = (0..c.stations().len())
            .flat_map(|k| {
                let st = &c.stations()[k];
                let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
                c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
            })
            .fold(f64::INFINITY, f64::min);
        let mut snow = Snow::new(Terrain::flat(0.0), Snowpack::federolf_average());
        snow.memory = edge_core::snow::Memory::new(2e-3);
        let at = |y: f64| {
            let mut s = base.clone();
            for &b in &m.bodies {
                s[b].x += Vec3::new(0.0, y, -lowest - depth);
            }
            s
        };
        let step = |c: &mut SkiContact, snow: &mut Snow, y: f64| {
            let s = at(y);
            c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow }, &s);
            c.imprint(&s, snow);
            snow.finish_step();
        };
        // Cut a groove in short steps, then advance by dy in `steps` steps.
        for i in 0..=30 {
            step(&mut c, &mut snow, 1e-4 * i as f64);
        }
        for i in 1..steps {
            step(&mut c, &mut snow, 3e-3 + dy * i as f64 / steps as f64);
        }
        let s = at(3e-3 + dy);
        (0..c.stations().len()).map(|k| c.station_wrench(k, &snow, &s).1).fold(Vec3::ZERO, |a, b| a + b)
    };
    let fine = run(true, 10);
    let swept = run(true, 1);
    let frozen = run(false, 1);
    let ratio = |f: Vec3| -f.y / f.z;
    let (rf, rs, rz) = (ratio(fine), ratio(swept), ratio(frozen));
    eprintln!("F_c/N fine {rf:.4}, swept {rs:.4}, frozen {rz:.4}");
    assert!((rs - rf).abs() < 0.1 * (rz - rf).abs(), "F_c/N fine {rf:.4}, swept {rs:.4}, frozen {rz:.4}");
    assert!(rz < rf, "frozen memory loses hold: {rz:.4} vs {rf:.4}");
}
