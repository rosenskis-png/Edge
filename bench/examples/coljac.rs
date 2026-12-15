//! Column contact: each element term's dual-number Jacobian against central
//! differences, on an edged tool pressed into snow with memory (0010).
//! Usage: coljac [deg] [depth_mm]; env SWEEP=0, CELL (mm), INERTIA=0 (no
//! crush-front momentum, 0021), SERIES=0 (the age rule in place of Theile's series element, 0022).

use edge_core::body::{BodyState, Wrench};
use edge_core::math::{Dual, Mat3, Real, Vec3, perturb_rot};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Columns, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

fn main() {
    let arg = |i: usize, d: f64| std::env::args().nth(i).map(|s| s.parse().unwrap()).unwrap_or(d);
    let (deg, depth) = (arg(1, 35.0), arg(2, 1.0) * 1e-3);
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(deg.to_radians(), 0.0, 0.0)).mul(&Mat3::exp_rot(Vec3::new(0.0, 0.0, 0.1)));
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(0.3, 0.07, 0.014)), Discretization::default(), Placement { origin: Vec3::ZERO, rot }, None);
    let settings = ColumnSettings { step_sweep: std::env::var("SWEEP").as_deref() != Ok("0"), crease_filter: std::env::var("FILTER").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0), filter_depth: std::env::var("FDEPTH").is_ok(), inertia: std::env::var("INERTIA").as_deref() != Ok("0"), ..ColumnSettings::default() };
    let mut c = ColumnContact::new(&m, settings);
    let base = w.states();
    let lowest = (0..c.stations().len())
        .flat_map(|k| {
            let st = &c.stations()[k];
            let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
            c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min);
    // HV (N/mm³): a Mössner snow instead. KI: the reload's instantaneous
    // ratio (decision 0019; 1 is the age-free law).
    let mut pack = match std::env::var("HV").ok().and_then(|s| s.parse::<f64>().ok()) {
        Some(hv) => Snowpack::mossner("Mössner (HV)", hv * 1e9),
        None => Snowpack::federolf_average(),
    };
    if let Some(k) = std::env::var("KI").ok().and_then(|s| s.parse::<f64>().ok()) {
        pack.reload_instant = k;
    }
    // SERIES=0: the age rule (0019) in place of Theile's series element
    // per column (decision 0022); SERIES=1 the element.
    if let Ok(v) = std::env::var("SERIES") {
        pack.series = v != "0";
    }
    if std::env::var("NOFRIC").is_ok() {
        (pack.mu_static, pack.mu_kinetic) = (0.0, 0.0);
    }
    if std::env::var("NOCRUSH").is_ok() {
        pack.mu_crush = 0.0;
    }
    let mut snow = Snow::new(Terrain::flat(0.0), pack);
    snow.columns = Columns::new(std::env::var("CELL").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.25) * 1e-3);
    let at = |dy: f64, dz: f64| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, dy, -lowest - dz);
            s[b].v = Vec3::new(1.0, 0.3, 0.0);
        }
        s
    };
    // Imprint a groove, then move sideways (sweep active) and deeper.
    for (i, dy) in [0.0, 0.2e-3, 0.4e-3].iter().enumerate() {
        let s = at(*dy, depth * (0.8 + 0.1 * i as f64));
        // Steps 1 ms apart, so the columns differ in age (decision 0019).
        let ctx = EvalCtx { t: (i + 1) as f64 * 1e-3, h: 1e-3, snow: &snow };
        c.begin_step(&ctx, &s);
        c.commit(&ctx, &s);
        c.imprint(&s, &mut snow);
        snow.finish_step();
    }
    // DY (mm): where it is evaluated, 0.4 mm on from the last commit by default.
    let s = at(std::env::var("DY").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.9) * 1e-3, depth);
    let t_eval = std::env::var("TEVAL").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(4e-3);
    let ctx = EvalCtx { t: t_eval, h: 1e-3, snow: &snow };
    c.begin_step(&ctx, &s);
    let mut worst: f64 = 0.0;
    for i in 0..c.term_count() {
        let ids = c.term_bodies(i);
        let ids = ids.as_slice();
        let st = [s[ids[0]], s[ids[1]]];
        let var = |k: usize| Dual::<12>::var(0.0, k);
        let seed = |b: &BodyState<f64>, o: usize| BodyState::<Dual<12>> { x: Vec3::cst(b.x) + Vec3::new(var(o), var(o + 1), var(o + 2)), r: perturb_rot(&b.r, Vec3::new(var(o + 3), var(o + 4), var(o + 5))), v: Vec3::cst(b.v), w: Vec3::cst(b.w) };
        let sd = [seed(&st[0], 0), seed(&st[1], 6)];
        let mut od = [Wrench::<Dual<12>>::zero(); 2];
        c.eval_d12(i, &ctx, &sd, &mut od);
        if od[0].f.x.val() == 0.0 && od[0].f.z.val() == 0.0 {
            continue;
        }
        let f_at = |k: usize, e: f64| {
            let mut p = st;
            let o = k / 6;
            let kk = k % 6;
            if kk < 3 {
                let mut d = [0.0; 3];
                d[kk] = e;
                p[o].x += Vec3::from_array(d);
            } else {
                let mut d = [0.0; 3];
                d[kk - 3] = e;
                p[o].r = perturb_rot(&p[o].r, Vec3::from_array(d));
            }
            let mut out = [Wrench::<f64>::zero(); 2];
            c.eval_f64(i, &ctx, &p, &mut out);
            [out[0].f.x, out[0].f.y, out[0].f.z, out[0].t.x, out[0].t.y, out[0].t.z, out[1].f.x, out[1].f.y, out[1].f.z, out[1].t.x, out[1].t.y, out[1].t.z]
        };
        let dual = |r: usize, k: usize| {
            let wv = [od[0].f.x, od[0].f.y, od[0].f.z, od[0].t.x, od[0].t.y, od[0].t.z, od[1].f.x, od[1].f.y, od[1].f.z, od[1].t.x, od[1].t.y, od[1].t.z];
            wv[r].d[k]
        };
        let mut scale: f64 = 0.0;
        let mut err: f64 = 0.0;
        let mut at_k = (0, 0, 0.0, 0.0);
        for k in 0..12 {
            let sc: f64 = std::env::var("EPS").ok().and_then(|s| s.parse().ok()).unwrap_or(1.0); let e = sc * if k % 6 < 3 { 1e-7 } else { 1e-6 };
            let (fp, fm) = (f_at(k, e), f_at(k, -e));
            for r in 0..12 {
                let fd = (fp[r] - fm[r]) / (2.0 * e);
                scale = scale.max(fd.abs());
                if (fd - dual(r, k)).abs() > err {
                    err = (fd - dual(r, k)).abs();
                    at_k = (r, k, fd, dual(r, k));
                }
            }
        }
        worst = worst.max(err / scale);
        println!("term {i:2}: force {:8.2} N  max |J| {scale:.3e}  max err {err:.3e} ({:.1e} rel) at row {} col {}: fd {:.4e} dual {:.4e}", od[0].f.val().norm() + od[1].f.val().norm(), err / scale, at_k.0, at_k.1, at_k.2, at_k.3);
    }
    println!("worst relative error {worst:.2e}");
}
