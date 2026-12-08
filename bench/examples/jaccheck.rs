//! At the state where a step stalls, compare each station's AD Jacobian
//! with finite differences.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::body::{BodyState, Wrench};
use edge_core::math::{Dual, Mat3, Vec3, perturb_rot};
use edge_core::ski::SkiContact;
use edge_core::snow::Snowpack;
use edge_core::system::{EvalCtx, ForceSystem};

fn main() {
    let upto: usize = std::env::var("UPTO").ok().map(|s| s.parse().unwrap()).unwrap_or(188);
    let mut pack = Snowpack::soft_piste();
    pack.mu_static = 0.0;
    pack.mu_kinetic = 0.0;
    let mut spec = RigSpec::new("All-mountain", pack);
    // A station-contact diagnostic.
    spec.columns = None;
    spec.h = 5e-4;
    let mut rig = Rig::build(&spec);
    for _ in 0..upto {
        rig.world.step().expect("step");
    }
    let states = rig.world.states();
    let c: &SkiContact = rig.contact();
    let snow = &rig.world.snow;
    let ctx = EvalCtx { t: 0.0, h: spec.h, snow };
    let nodes = &rig.ski.bodies;
    for k in 0..c.stations().len() {
        let st = &c.stations()[k];
        let base = [states[nodes[st.node]], states[nodes[st.node + 1]]];
        let seed = |s: &BodyState<f64>, o: usize| {
            let var = |i: usize| Dual::<12>::var(0.0, o + i);
            BodyState::<Dual<12>> { x: Vec3::cst(s.x) + Vec3::new(var(0), var(1), var(2)), r: perturb_rot(&s.r, Vec3::new(var(3), var(4), var(5))), v: Vec3::cst(s.v), w: Vec3::cst(s.w) }
        };
        let mut out = [Wrench::<Dual<12>>::zero(); 2];
        c.eval_d12(k, &ctx, &[seed(&base[0], 0), seed(&base[1], 6)], &mut out);
        let o = [out[0].f.x, out[0].f.y, out[0].f.z, out[0].t.x, out[0].t.y, out[0].t.z, out[1].f.x, out[1].f.y, out[1].f.z, out[1].t.x, out[1].t.y, out[1].t.z];
        if o.iter().all(|x| x.v == 0.0) {
            continue;
        }
        let comps = |w: &[Wrench<f64>; 2]| [w[0].f.x, w[0].f.y, w[0].f.z, w[0].t.x, w[0].t.y, w[0].t.z, w[1].f.x, w[1].f.y, w[1].f.z, w[1].t.x, w[1].t.y, w[1].t.z];
        for eps in [1e-8, 1e-10] {
            let (mut num, mut den) = (0.0, 0.0);
            let mut worst = (0.0, 0, 0);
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
                    let mut w = [Wrench::zero(); 2];
                    c.eval_f64(k, &ctx, &s, &mut w);
                    comps(&w)
                };
                let (fp, fm) = (eval(1.0), eval(-1.0));
                for row in 0..12 {
                    let fd = (fp[row] - fm[row]) / (2.0 * eps);
                    let e = o[row].d[col] - fd;
                    num += e * e;
                    den += fd * fd;
                    if e.abs() > worst.0 {
                        worst = (e.abs(), row, col);
                    }
                }
            }
            println!("station {k:2} eps {eps:e}: Fz {:8.2} N  rel err {:.2e}  worst {:.2e} at ({}, {})  |J| {:.2e}", o[2].v + o[8].v, (num / den).sqrt(), worst.0, worst.1, worst.2, den.sqrt());
        }
    }
}
