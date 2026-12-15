//! Column contact (decision 0010): the column law gives Mössner's
//! F_n = H_V·V under a flat press, and each element term's dual-number
//! Jacobian (what Newton uses) agrees with central differences of the
//! force on an edged tool in a groove it has cut, with the step sweep on.
//! The bench diagnostic `coljac` prints the same check per term.

use edge_core::body::{BodyState, Wrench};
use edge_core::math::{Dual, Mat3, Real, Vec3, perturb_rot};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Columns, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

fn lowest(c: &ColumnContact, m: &SkiModel, s: &[BodyState<f64>]) -> f64 {
    (0..c.stations().len())
        .flat_map(|k| {
            let st = &c.stations()[k];
            let (p, r) = st.pose(&s[m.bodies[st.node]], &s[m.bodies[st.node + 1]]);
            c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min)
}

/// A flat beam pressed 0.15 mm into hard snow: the vertical force is H_V
/// times the displaced volume over the contact's length (the rings span the
/// ski less half a station spacing at each end), and nothing sideways.
/// Exact to rounding: the cell-averaged law integrates a flat face exactly.
/// Mössner's presses are quasi-static, so this one is slow: a step of 1 s,
/// far beyond the series element's τ, in which its Kelvin strain relaxes
/// (decision 0022; a press within 1 ms reads 10 % stiffer).
#[test]
fn flat_press_gives_hardness_times_volume() {
    let mut w = World::new(1e-3);
    let p = SkiProfile::new(uniform_test_beam(1.6, 0.08, 0.014));
    let m = SkiModel::build(&mut w, p, Discretization::default(), Placement { origin: Vec3::ZERO, rot: Mat3::identity() }, None);
    let mut c = ColumnContact::new(&m, ColumnSettings::default());
    let states = w.states();
    let delta = 1.5e-4;
    let pack = Snowpack::hard_piste();
    let hv = pack.column.initial_hardness();
    let snow = Snow::new(Terrain::flat(lowest(&c, &m, &states) + delta), pack);
    let ctx = EvalCtx { t: 0.0, h: 1.0, snow: &snow };
    c.begin_step(&ctx, &states);
    let (mut f, mut out) = (Vec3::ZERO, [Wrench::zero(); 2]);
    for i in 0..c.term_count() {
        let ids = c.term_bodies(i);
        let ids = ids.as_slice();
        c.eval_f64(i, &ctx, &[states[ids[0]], states[ids[1]]], &mut out);
        f += out[0].f + out[1].f;
    }
    let st = c.stations();
    let length = st[st.len() - 1].s - st[0].s;
    let expect = hv * delta * 0.08 * length;
    assert!((f.z - expect).abs() < 1e-9 * expect, "F_z = {} N, H·V = {expect} N", f.z);
    assert!(f.x.abs() + f.y.abs() < 1e-6 * f.z, "sideways {} {} N", f.x, f.y);
}

/// Each term's dual Jacobian against central differences (positions 1e-7 m,
/// rotations 1e-6 rad), relative to the term's largest entry, after an
/// imprint, a sideways sweep and a deeper press. Measured 1.2e-5 at 35°
/// and 4.7e-6 at 55° on 2026-12-09.
#[test]
fn jacobian_matches_central_differences() {
    for (deg, depth) in [(35.0f64, 1e-3), (55.0, 0.5e-3)] {
        let worst = jacobian_worst(deg, depth);
        assert!(worst < 1e-4, "{deg}°: worst relative error {worst:.2e}");
    }
}

fn jacobian_worst(deg: f64, depth: f64) -> f64 {
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(deg.to_radians(), 0.0, 0.0)).mul(&Mat3::exp_rot(Vec3::new(0.0, 0.0, 0.1)));
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(0.3, 0.07, 0.014)), Discretization::default(), Placement { origin: Vec3::ZERO, rot }, None);
    let mut c = ColumnContact::new(&m, ColumnSettings::default());
    let base = w.states();
    let low = lowest(&c, &m, &base);
    let mut snow = Snow::new(Terrain::flat(0.0), Snowpack::federolf_average());
    snow.columns = Columns::new(0.25e-3);
    let at = |dy: f64, dz: f64| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, dy, -low - dz);
            s[b].v = Vec3::new(1.0, 0.3, 0.0);
        }
        s
    };
    for (i, dy) in [0.0, 0.2e-3, 0.4e-3].iter().enumerate() {
        let s = at(*dy, depth * (0.8 + 0.1 * i as f64));
        let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    let s = at(0.9e-3, depth);
    let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
    c.begin_step(&ctx, &s);
    let comps = |w: &[Wrench<f64>; 2]| [w[0].f.x, w[0].f.y, w[0].f.z, w[0].t.x, w[0].t.y, w[0].t.z, w[1].f.x, w[1].f.y, w[1].f.z, w[1].t.x, w[1].t.y, w[1].t.z];
    let (mut worst, mut loaded) = (0.0f64, 0);
    for i in 0..c.term_count() {
        let ids = c.term_bodies(i);
        let ids = ids.as_slice();
        let st = [s[ids[0]], s[ids[1]]];
        let var = |k: usize| Dual::<12>::var(0.0, k);
        let seed = |b: &BodyState<f64>, o: usize| BodyState::<Dual<12>> { x: Vec3::cst(b.x) + Vec3::new(var(o), var(o + 1), var(o + 2)), r: perturb_rot(&b.r, Vec3::new(var(o + 3), var(o + 4), var(o + 5))), v: Vec3::cst(b.v), w: Vec3::cst(b.w) };
        let mut od = [Wrench::<Dual<12>>::zero(); 2];
        c.eval_d12(i, &ctx, &[seed(&st[0], 0), seed(&st[1], 6)], &mut od);
        if od[0].f.x.val() == 0.0 && od[0].f.z.val() == 0.0 {
            continue;
        }
        loaded += 1;
        let dv = [od[0].f.x, od[0].f.y, od[0].f.z, od[0].t.x, od[0].t.y, od[0].t.z, od[1].f.x, od[1].f.y, od[1].f.z, od[1].t.x, od[1].t.y, od[1].t.z];
        let f_at = |k: usize, e: f64| {
            let mut p = st;
            let (o, kk) = (k / 6, k % 6);
            let mut d = [0.0; 3];
            d[kk % 3] = e;
            if kk < 3 {
                p[o].x += Vec3::from_array(d);
            } else {
                p[o].r = perturb_rot(&p[o].r, Vec3::from_array(d));
            }
            let mut out = [Wrench::<f64>::zero(); 2];
            c.eval_f64(i, &ctx, &p, &mut out);
            comps(&out)
        };
        let (mut scale, mut err) = (0.0f64, 0.0f64);
        for k in 0..12 {
            let e = if k % 6 < 3 { 1e-7 } else { 1e-6 };
            let (fp, fm) = (f_at(k, e), f_at(k, -e));
            for r in 0..12 {
                let fd = (fp[r] - fm[r]) / (2.0 * e);
                scale = scale.max(fd.abs());
                err = err.max((fd - dv[r].d[k]).abs());
            }
        }
        worst = worst.max(err / scale);
    }
    assert!(loaded > 0, "no term in contact");
    worst
}
