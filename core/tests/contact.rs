//! Ski–snow contact: the compaction force is the exact gradient of the
//! contact work (with removed snow and the lateral memory shift), the column
//! law gives Mössner's F_n = H_V·V, the whole force has a consistent
//! Jacobian, and sideways failure yields at Mössner's S_f·e.

use edge_core::body::{BodyState, Wrench};
use edge_core::math::{Mat3, Vec3};
use edge_core::ski::{ContactSettings, Discretization, Placement, SkiContact, SkiModel, SkiProfile, preset, uniform_test_beam};
use edge_core::snow::{Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

fn ski(world: &mut World, name: &str, place: Placement) -> (SkiModel, SkiContact) {
    let p = SkiProfile::new(preset(name).unwrap());
    let m = SkiModel::build(world, p, Discretization::default(), place, Some(0.31));
    let c = SkiContact::new(&m, ContactSettings::default());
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

/// Snow at the test station: a groove imprinted 0.5 mm to the side and
/// 0.3 mm deeper, a band of removed snow over part of the footprint, and the
/// contact anchored at a third pose, so the memory is read with a lateral
/// shift.
fn prepared_snow(m: &SkiModel, c: &mut SkiContact, states: &[BodyState<f64>], k: usize) -> Snow {
    let st = c.stations()[k].clone();
    let (p, r) = st.pose(&states[m.bodies[st.node]], &states[m.bodies[st.node + 1]]);
    let mk = |z: f64| Terrain::Slope { origin: Vec3::new(p.x, p.y, z), slope: 0.3, waves: vec![] };
    let d0 = depth(c, k, states, &m.bodies, &mk(p.z));
    let mut snow = Snow::new(mk(p.z - d0 + 3e-3), Snowpack::groomed());
    // First a removed band over the middle of the footprint, 1.5 mm deep
    // (the edge is 3 mm in, so the snow below the band is loaded).
    let x = r.col(0);
    let lat = Vec3::new(-x.y, x.x, 0.0) * (1.0 / (x.x * x.x + x.y * x.y).sqrt());
    let (mut u0, mut u1) = (f64::INFINITY, f64::NEG_INFINITY);
    let sec = &c.sections()[k];
    for (a, b) in sec.verts.iter().zip(sec.verts.iter().cycle().skip(1)) {
        for f in 0..50 {
            let t = f as f64 / 50.0;
            let q = p + r.mul_vec(Vec3::new(0.0, a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t));
            if snow.terrain.height(q.x, q.y) - q.z > 0.0 {
                let u = lat.dot(q - p);
                u0 = u0.min(u);
                u1 = u1.max(u);
            }
        }
    }
    let cell = snow.memory.cell();
    let (ci, cj) = ((p.x / cell).round() as i64, (p.y / cell).round() as i64);
    for i in -100..100 {
        for j in -100..100 {
            let (gi, gj) = (ci + i, cj + j);
            let u = lat.dot(Vec3::new(gi as f64 * cell - p.x, gj as f64 * cell - p.y, 0.0));
            if u > u0 + 0.3 * (u1 - u0) && u < u0 + 0.6 * (u1 - u0) {
                snow.memory.remove_to(gi, gj, 1.5e-3);
            }
        }
    }
    // Then the groove, compacted from the removed surface where they overlap.
    let mut shifted = states.to_vec();
    for &b in &m.bodies {
        shifted[b].x += Vec3::new(0.0, 0.0005, -0.0003);
    }
    c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &shifted);
    c.imprint(&shifted, &mut snow);
    // Anchor elsewhere: the memory is read with a lateral shift.
    let mut anchor_pose = states.to_vec();
    for &b in &m.bodies {
        anchor_pose[b].x += Vec3::new(0.0002, -0.0004, 0.0001);
    }
    c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &anchor_pose);
    snow
}

/// For an edged, pitched, yawed ski on a slope, over snow whose memory has
/// a groove and a removed band in it, read with a lateral shift: the station
/// compaction force on both nodes equals −∇E for every one of the 12 node
/// coordinates.
#[test]
fn force_is_gradient_of_contact_work() {
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(0.0, 0.0, 0.4)).mul(&Mat3::exp_rot(Vec3::new(0.02, 0.0, 0.0))).mul(&Mat3::exp_rot(Vec3::new(0.55, 0.0, 0.0)));
    let place = Placement { origin: Vec3::new(0.1, 0.2, 1.0), rot };
    let (m, mut c) = ski(&mut w, "All-mountain", place);
    let states = w.states();
    let k = c.stations().len() / 2;
    let st = c.stations()[k].clone();
    let st = &st;
    let snow = prepared_snow(&m, &mut c, &states, k);
    assert!(snow.memory.tile_count() > 0);
    let sv = c.lateral_shift(k, &states);
    assert!(sv.norm() > 1e-4, "memory must be read with a lateral shift: {sv:?}");
    let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
    let (ia, ib) = (m.bodies[st.node], m.bodies[st.node + 1]);
    let mut out = [Wrench::zero(); 2];
    c.eval_f64(k, &ctx, &[states[ia], states[ib]], &mut out);
    let fz = out[0].f.z + out[1].f.z;
    assert!(fz > 100.0, "station must be loaded: {fz} N");
    let e0 = c.station_work(k, &snow, &states);
    // Regimes present on the section, and removed snow under it.
    {
        let (pp, r) = st.pose(&states[ia], &states[ib]);
        let sec = &c.sections()[k];
        let n = sec.verts.len();
        let mut kinds = [0; 4];
        for j in 0..n {
            let (a, b) = (sec.verts[j], sec.verts[(j + 1) % n]);
            for f in 0..2000 {
                let t = f as f64 / 2000.0;
                let q = pp + r.mul_vec(Vec3::new(0.0, a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t));
                let (mx, my) = (q.x - sv.x, q.y - sv.y);
                let dl = snow.terrain.height(q.x, q.y) - snow.memory.removed_at(mx, my) - q.z;
                let dp = snow.memory.at(mx, my);
                if dl <= dp {
                    kinds[0] += 1
                } else if snow.pack.pressure(dl, dp) < snow.pack.ke * (dl - dp) * (1.0 - 1e-9) {
                    kinds[2] += 1
                } else {
                    kinds[1] += 1
                }
                if snow.memory.removed_at(mx, my) > 0.0 && dl > dp {
                    kinds[3] += 1;
                }
            }
        }
        assert!(kinds.iter().all(|&n| n > 20), "free / elastic / virgin / loaded-on-removed: {kinds:?}");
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
/// the whole force (compaction, shear, friction), with friction and shear
/// both sticking and sliding. It omits only the station map's geometric
/// stiffness (measured here at ~1e-5 of the contact stiffness).
#[test]
fn jacobian_matches_finite_differences() {
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(0.0, 0.0, 0.4)).mul(&Mat3::exp_rot(Vec3::new(0.02, 0.0, 0.0))).mul(&Mat3::exp_rot(Vec3::new(0.55, 0.0, 0.0)));
    let place = Placement { origin: Vec3::new(0.1, 0.2, 1.0), rot };
    let (m, mut c) = ski(&mut w, "All-mountain", place);
    let states = w.states();
    let k = c.stations().len() / 2;
    let st = c.stations()[k].clone();
    let snow = prepared_snow(&m, &mut c, &states, k);
    // Fresh bristles and shear elements, anchored away from the test pose.
    let mut c2 = SkiContact::new(&m, ContactSettings::default());
    let mut anchor_pose = states.clone();
    for &b in &m.bodies {
        anchor_pose[b].x += Vec3::new(0.0002, -0.0004, 0.0001);
    }
    c2.anchor_unset(&anchor_pose);
    let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
    let (ia, ib) = (m.bodies[st.node], m.bodies[st.node + 1]);
    // Velocities: friction and shear stick at the slow speed and slide at
    // the fast one.
    for (speed, what) in [(1e-4, "sticking"), (0.3, "sliding")] {
        let mut base = [states[ia], states[ib]];
        for b in base.iter_mut() {
            b.v = Vec3::new(0.7, 0.5, -0.1) * speed;
            b.w = Vec3::new(0.3, -0.2, 0.1) * speed;
        }
        let mut full = states.clone();
        full[ia] = base[0];
        full[ib] = base[1];
        let w0 = c2.station_wrenches(k, &snow, &full, 1e-3);
        assert!(w0.shear.0.norm() > 1e-2 && w0.friction.0.norm() > 1e-4, "{what}: shear {:?} friction {:?}", w0.shear.0, w0.friction.0);
        jacobian_check(&c2, k, &ctx, base, what);
    }
}

fn jacobian_check(c: &SkiContact, k: usize, ctx: &EvalCtx, base: [BodyState<f64>; 2], what: &str) {
    use edge_core::math::{Dual, perturb_rot};
    // AD: seed positions only.
    let seed = |s: &BodyState<f64>, o: usize| {
        let var = |i: usize| Dual::<12>::var(0.0, o + i);
        BodyState::<Dual<12>> {
            x: Vec3::cst(s.x) + Vec3::new(var(0), var(1), var(2)),
            r: perturb_rot(&s.r, Vec3::new(var(3), var(4), var(5))),
            v: Vec3::cst(s.v),
            w: Vec3::cst(s.w),
        }
    };
    let mut out = [Wrench::<Dual<12>>::zero(); 2];
    c.eval_d12(k, ctx, &[seed(&base[0], 0), seed(&base[1], 6)], &mut out);
    let comps = |w: &[Wrench<f64>; 2]| [w[0].f.x, w[0].f.y, w[0].f.z, w[0].t.x, w[0].t.y, w[0].t.z, w[1].f.x, w[1].f.y, w[1].f.z, w[1].t.x, w[1].t.y, w[1].t.z];
    let ad: Vec<[f64; 12]> = {
        let o =
            [out[0].f.x, out[0].f.y, out[0].f.z, out[0].t.x, out[0].t.y, out[0].t.z, out[1].f.x, out[1].f.y, out[1].f.z, out[1].t.x, out[1].t.y, out[1].t.z];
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
            c.eval_f64(k, ctx, &s, &mut o);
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
    assert!(rel < 1e-4, "{what}: Jacobian relative error {rel:.3e} (worst entry {worst:.3e}, norm {:.3e})", den.sqrt());
}

/// Mössner's lateral shear test (decision 0003 gate, fast version of the
/// `lateral_shear` bench example): a vertical blade pressed 1 mm into flat
/// snow and pushed sideways resists with the preset's S_f·L·e, whatever the
/// memory cell size, with no plowing left in the compaction force; the swept
/// snow is removed down to the blade's depth.
#[test]
fn lateral_push_yields_at_shear_strength() {
    const H: f64 = 1e-3;
    let (len, e) = (0.3, 1e-3);
    for pack in [Snowpack::groomed(), Snowpack::glacier()] {
        for cell in [2e-3, 0.5e-3] {
            let mut w = World::new(H);
            let place = Placement { origin: Vec3::ZERO, rot: Mat3::exp_rot(Vec3::new(std::f64::consts::FRAC_PI_2, 0.0, 0.0)) };
            let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(len, 0.07, 0.014)), Discretization::default(), place, None);
            let mut c = SkiContact::new(&m, ContactSettings::default());
            let base = w.states();
            let lowest = (0..c.stations().len())
                .flat_map(|k| {
                    let st = &c.stations()[k];
                    let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
                    c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
                })
                .fold(f64::INFINITY, f64::min);
            let mut snow = Snow::new(Terrain::flat(0.0), pack.clone()).with_cell(cell);
            let at = |dy: f64, depth: f64, v: Vec3| {
                let mut s = base.clone();
                for &b in &m.bodies {
                    s[b].x += Vec3::new(0.0, dy, -lowest - depth);
                    s[b].v = v;
                }
                s
            };
            c.anchor_unset(&at(0.0, 0.0, Vec3::ZERO));
            let push = |c: &mut SkiContact, s: &[BodyState<f64>], snow: &mut Snow| {
                let (mut fy, mut cy) = (0.0, 0.0);
                for k in 0..c.stations().len() {
                    let wr = c.station_wrenches(k, snow, s, H);
                    fy += wr.compaction.0.y + wr.shear.0.y;
                    cy += wr.compaction.0.y;
                }
                c.commit(&EvalCtx { t: 0.0, h: H, snow }, s);
                c.imprint(s, snow);
                (-fy / len, cy)
            };
            for i in 1..=20 {
                push(&mut c, &at(0.0, e * i as f64 / 20.0, Vec3::new(0.0, 0.0, -e / 20.0 / H)), &mut snow);
            }
            let dy = 0.02e-3;
            let mut last = 0.0;
            for i in 1..=100 {
                let (res, comp) = push(&mut c, &at(dy * i as f64, e, Vec3::new(0.0, dy / H, 0.0)), &mut snow);
                assert!(comp.abs() < 1e-9, "{} cell {cell}: compaction pushes sideways ({comp} N)", pack.name);
                last = res;
            }
            let sf = last / e;
            assert!((sf - pack.s_f).abs() < 1e-6 * pack.s_f, "{} cell {cell}: S_f {sf} vs {}", pack.name, pack.s_f);
            let removed = (-300..=300).map(|i| snow.memory.removed_at(0.0, i as f64 * 1e-4)).fold(0.0, f64::max);
            assert!((removed - e).abs() < 1e-6, "{} cell {cell}: removed to {removed}", pack.name);
        }
    }
}
