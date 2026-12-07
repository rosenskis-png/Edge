//! Six-degree-of-freedom elastic joints between two bodies.
//!
//! Used for the ski's discrete Cosserat rod (each joint is the integrated
//! compliance of the real section between two nodes), for binding
//! interfaces, and for test fixtures. The strain is measured in a joint frame
//! carried by body `a`:
//!
//! - Δ = R_jaᵀ (p_b − p_a): relative displacement of the attachment points;
//! - φ = log(R_jaᵀ R_jb): relative rotation of the attachment frames.
//!
//! Stress σ = K e + C ė with diagonal K, C in the joint frame. The wrenches
//! are the exact transpose of the strain-rate map (virtual work), so the
//! elastic part is the exact gradient of ½ eᵀ K e (energy-consistent) and the
//! damping part always dissipates: power = −ėᵀ C ė. Linear and angular
//! momentum are conserved exactly.

use crate::body::{BodyId, BodyState, Wrench};
use crate::forward_terms;
use crate::math::{Mat3, Real, Vec3, jl_inv};
use crate::system::{EvalCtx, ForceSystem, TermBodies};

#[derive(Clone, Debug)]
pub struct Joint6 {
    pub a: BodyId,
    pub b: BodyId,
    /// Attachment points in each body's coordinates (coincide at rest).
    pub pa: Vec3,
    pub pb: Vec3,
    /// Joint frame in each body's coordinates (coincide at rest).
    pub fa: Mat3,
    pub fb: Mat3,
    /// Stiffness and damping, translational (x, y, z) then rotational
    /// (about x, y, z), in the joint frame.
    pub k: [f64; 6],
    pub c: [f64; 6],
}

/// Strain of a joint: (Δ, φ) in the joint frame, and its rate.
#[derive(Clone, Copy, Debug)]
pub struct JointStrain<T: Real> {
    pub delta: Vec3<T>,
    pub phi: Vec3<T>,
    pub delta_dot: Vec3<T>,
    pub phi_dot: Vec3<T>,
}

impl Joint6 {
    /// A joint whose rest configuration is the bodies' current poses, at
    /// world point `p` with world frame `frame`.
    #[allow(clippy::too_many_arguments)]
    pub fn at_rest(a: BodyId, sa: &BodyState<f64>, b: BodyId, sb: &BodyState<f64>, p: Vec3, frame: &Mat3, k: [f64; 6], c: [f64; 6]) -> Self {
        Self {
            a,
            b,
            pa: sa.r.tmul_vec(p - sa.x),
            pb: sb.r.tmul_vec(p - sb.x),
            fa: sa.r.transpose().mul(frame),
            fb: sb.r.transpose().mul(frame),
            k,
            c,
        }
    }

    pub fn strain<T: Real>(&self, sa: &BodyState<T>, sb: &BodyState<T>) -> JointStrain<T> {
        let ra = sa.r.mul_vec(Vec3::cst(self.pa));
        let rb = sb.r.mul_vec(Vec3::cst(self.pb));
        let d = (sb.x + rb) - (sa.x + ra);
        let rja = sa.r.mul(&Mat3::cst(&self.fa));
        let rjb = sb.r.mul(&Mat3::cst(&self.fb));
        let delta = rja.tmul_vec(d);
        let phi = rja.transpose().mul(&rjb).log_rot();
        let vpa = sa.v + sa.w.cross(ra);
        let vpb = sb.v + sb.w.cross(rb);
        let delta_dot = rja.tmul_vec(vpb - vpa - sa.w.cross(d));
        let phi_dot = jl_inv(phi).mul_vec(rja.tmul_vec(sb.w - sa.w));
        JointStrain { delta, phi, delta_dot, phi_dot }
    }

    /// Wrenches on `a` and `b`.
    pub fn wrench<T: Real>(&self, sa: &BodyState<T>, sb: &BodyState<T>) -> (Wrench<T>, Wrench<T>) {
        let ra = sa.r.mul_vec(Vec3::cst(self.pa));
        let rb = sb.r.mul_vec(Vec3::cst(self.pb));
        let d = (sb.x + rb) - (sa.x + ra);
        let rja = sa.r.mul(&Mat3::cst(&self.fa));
        let rjb = sb.r.mul(&Mat3::cst(&self.fb));
        let delta = rja.tmul_vec(d);
        let phi = rja.transpose().mul(&rjb).log_rot();
        let jli = jl_inv(phi);
        let vpa = sa.v + sa.w.cross(ra);
        let vpb = sb.v + sb.w.cross(rb);
        let delta_dot = rja.tmul_vec(vpb - vpa - sa.w.cross(d));
        let phi_dot = jli.mul_vec(rja.tmul_vec(sb.w - sa.w));
        let k = &self.k;
        let c = &self.c;
        let sf = Vec3::new(
            delta.x * k[0] + delta_dot.x * c[0],
            delta.y * k[1] + delta_dot.y * c[1],
            delta.z * k[2] + delta_dot.z * c[2],
        );
        let sm = Vec3::new(phi.x * k[3] + phi_dot.x * c[3], phi.y * k[4] + phi_dot.y * c[4], phi.z * k[5] + phi_dot.z * c[5]);
        let fa = rja.mul_vec(sf);
        let ma = rja.mul_vec(jli.tmul_vec(sm));
        let wa = Wrench { f: fa, t: (ra + d).cross(fa) + ma };
        let wb = Wrench { f: -fa, t: rb.cross(-fa) - ma };
        (wa, wb)
    }

    /// Elastic energy ½ eᵀ K e.
    pub fn energy(&self, sa: &BodyState<f64>, sb: &BodyState<f64>) -> f64 {
        let e = self.strain(sa, sb);
        let k = &self.k;
        0.5 * (k[0] * e.delta.x * e.delta.x
            + k[1] * e.delta.y * e.delta.y
            + k[2] * e.delta.z * e.delta.z
            + k[3] * e.phi.x * e.phi.x
            + k[4] * e.phi.y * e.phi.y
            + k[5] * e.phi.z * e.phi.z)
    }
}

/// A set of joints as one force system (e.g. a ski's rod).
#[derive(Clone, Debug)]
pub struct Joints {
    pub name: String,
    pub joints: Vec<Joint6>,
}

impl Joints {
    pub fn new(name: impl Into<String>, joints: Vec<Joint6>) -> Self {
        Self { name: name.into(), joints }
    }
    fn term<T: Real>(&self, i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (wa, wb) = self.joints[i].wrench(&s[0], &s[1]);
        out[0] = wa;
        out[1] = wb;
    }
    pub fn energy(&self, states: &[BodyState<f64>]) -> f64 {
        self.joints.iter().map(|j| j.energy(&states[j.a], &states[j.b])).sum()
    }
}

impl ForceSystem for Joints {
    fn name(&self) -> &str {
        &self.name
    }
    fn term_count(&self) -> usize {
        self.joints.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::two(self.joints[i].a, self.joints[i].b)
    }
    fn potential_energy(&self, states: &[BodyState<f64>]) -> f64 {
        self.energy(states)
    }
    forward_terms!();
}

/// A constant force (world) at a body point and a constant torque (world).
/// For test loads. The application point moves with the body.
#[derive(Clone, Debug)]
pub struct PointLoads {
    pub name: String,
    pub loads: Vec<PointLoad>,
}

#[derive(Clone, Copy, Debug)]
pub struct PointLoad {
    pub body: BodyId,
    pub local: Vec3,
    pub force: Vec3,
    pub torque: Vec3,
}

impl PointLoads {
    pub fn new(name: impl Into<String>, loads: Vec<PointLoad>) -> Self {
        Self { name: name.into(), loads }
    }
    fn term<T: Real>(&self, i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let l = &self.loads[i];
        let r = s[0].r.mul_vec(Vec3::cst(l.local));
        let mut w = Wrench::at(Vec3::cst(l.force), r);
        w.t += Vec3::cst(l.torque);
        out[0] = w;
    }
}

impl ForceSystem for PointLoads {
    fn name(&self) -> &str {
        &self.name
    }
    fn term_count(&self) -> usize {
        self.loads.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::one(self.loads[i].body)
    }
    forward_terms!();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn st(x: Vec3, rv: Vec3, v: Vec3, w: Vec3) -> BodyState<f64> {
        BodyState { x, r: Mat3::exp_rot(rv), v, w }
    }

    /// The elastic wrench is minus the gradient of the energy under world
    /// translations and left rotations; momentum is conserved; damping
    /// dissipates.
    #[test]
    fn joint_is_energy_consistent() {
        let sa0 = st(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
        let sb0 = st(Vec3::new(0.1, 0.0, 0.0), Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
        let mut j = Joint6::at_rest(0, &sa0, 1, &sb0, Vec3::new(0.05, 0.0, 0.0), &Mat3::identity(), [3e5, 2e5, 1e5, 40.0, 70.0, 900.0], [0.0; 6]);
        let sa = st(Vec3::new(0.001, -0.002, 0.0005), Vec3::new(0.01, -0.02, 0.015), Vec3::ZERO, Vec3::ZERO);
        let sb = st(Vec3::new(0.1013, 0.0021, -0.0012), Vec3::new(-0.03, 0.025, 0.01), Vec3::ZERO, Vec3::ZERO);
        let (wa, wb) = j.wrench(&sa, &sb);
        let h = 1e-7;
        let e = |a: &BodyState<f64>, b: &BodyState<f64>| j.energy(a, b);
        for k in 0..3 {
            let mut dx = Vec3::ZERO;
            match k {
                0 => dx.x = h,
                1 => dx.y = h,
                _ => dx.z = h,
            }
            // translation of b
            let (mut bp, mut bm) = (sb, sb);
            bp.x += dx;
            bm.x -= dx;
            let g = (e(&sa, &bp) - e(&sa, &bm)) / (2.0 * h);
            assert!((wb.f[k] + g).abs() < 1e-3 * (1.0 + g.abs()), "fb {k}: {} vs {}", wb.f[k], -g);
            // rotation of a
            let (mut ap, mut am) = (sa, sa);
            ap.r = Mat3::exp_rot(dx).mul(&sa.r);
            am.r = Mat3::exp_rot(-dx).mul(&sa.r);
            let g = (e(&ap, &sb) - e(&am, &sb)) / (2.0 * h);
            assert!((wa.t[k] + g).abs() < 1e-4 * (1.0 + g.abs()), "ta {k}: {} vs {}", wa.t[k], -g);
            // rotation of b
            let (mut bp, mut bm) = (sb, sb);
            bp.r = Mat3::exp_rot(dx).mul(&sb.r);
            bm.r = Mat3::exp_rot(-dx).mul(&sb.r);
            let g = (e(&sa, &bp) - e(&sa, &bm)) / (2.0 * h);
            assert!((wb.t[k] + g).abs() < 1e-4 * (1.0 + g.abs()), "tb {k}: {} vs {}", wb.t[k], -g);
        }
        // Momentum: total force zero, total torque about the origin zero.
        let tf = wa.f + wb.f;
        let tt = wa.t + sa.x.cross(wa.f) + wb.t + sb.x.cross(wb.f);
        assert!(tf.norm() < 1e-9 && tt.norm() < 1e-9);
        // Damping dissipates.
        j.c = [30.0, 20.0, 10.0, 0.4, 0.7, 9.0];
        j.k = [0.0; 6];
        let sa = BodyState { v: Vec3::new(0.3, -0.1, 0.2), w: Vec3::new(1.0, -2.0, 0.5), ..sa };
        let sb = BodyState { v: Vec3::new(-0.2, 0.4, 0.1), w: Vec3::new(-0.5, 1.5, 2.0), ..sb };
        let (wa, wb) = j.wrench(&sa, &sb);
        let power = wa.f.dot(sa.v) + wa.t.dot(sa.w) + wb.f.dot(sb.v) + wb.t.dot(sb.w);
        let e = j.strain(&sa, &sb);
        let c = &j.c;
        let expect = -(c[0] * e.delta_dot.x * e.delta_dot.x
            + c[1] * e.delta_dot.y * e.delta_dot.y
            + c[2] * e.delta_dot.z * e.delta_dot.z
            + c[3] * e.phi_dot.x * e.phi_dot.x
            + c[4] * e.phi_dot.y * e.phi_dot.y
            + c[5] * e.phi_dot.z * e.phi_dot.z);
        assert!(power < 0.0 && (power - expect).abs() < 1e-9 * expect.abs());
        let _ = Quat::IDENTITY;
    }
}
