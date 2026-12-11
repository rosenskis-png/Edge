//! The ski-first body (decision 0018): a point mass on two collinear legs.
//!
//! Everything above the knee is one body at the centre of mass. Each leg is
//! a massless link from the centre of mass to a knee point on its boot (the
//! ankle is locked in the boot, so boot, shank and ski move as one). The
//! leg's force acts along a line through the centre of mass, so it puts no
//! torque on the body: balance is a real inverted pendulum.
//!
//! The force has two parts:
//! - **axial** (along the leg): a goal force set by the brain each step,
//!   less a passive damping on the leg's rate, limited by the push's
//!   force–velocity law and flexion, and by the pull; skeleton stops at a
//!   full squat and a straight leg;
//! - **transverse**: an impedance toward a target place of the centre of
//!   mass in the boot's frame (fore and lateral), which exists only as the
//!   joint moment M = d × F⊥, capped per axis in the boot's frame (pitch:
//!   the boot-levered shin; roll: knee and hip angulation), then rebuilt as
//!   F⊥ = (M × d)/|d|².
//!
//! The boot takes −F on the line through the centre of mass: −F at the
//! knee and the joint moment, which the locked ankle passes into it.
//!
//! A rotary couple about the boot's normal turns the boot against the
//! body's heading; the body takes the reaction. Every force and couple is
//! internal. The values are game feel (0018, "Starting parameters").

use crate::body::{BodyId, BodyState, Wrench};
use crate::forward_terms;
use crate::math::{Real, Vec3};
use crate::system::{EvalCtx, ForceSystem, TermBodies};

/// A leg's strength and compliance (game feel, 0018).
#[derive(Clone, Copy, Debug)]
pub struct StanceParams {
    /// Isometric push (N) per leg; the force–velocity law's v0 (m/s) and
    /// its eccentric ceiling; the push's share left at a full squat.
    pub push: f64,
    pub v0: f64,
    pub ecc: f64,
    pub flexed: f64,
    /// The largest pull (N).
    pub pull: f64,
    /// Passive axial damping (N·s/m): the legs dissipate.
    pub c_axial: f64,
    /// Transverse impedance (N/m, N·s/m) along the boot's x (fore) and y
    /// (lateral).
    pub k_fore: f64,
    pub c_fore: f64,
    pub k_lat: f64,
    pub c_lat: f64,
    /// Joint moment caps (N·m) in the boot's frame: pitch holding the
    /// centre of mass ahead of the knee (shin on the tongue), behind it,
    /// and roll either way.
    pub m_fwd: f64,
    pub m_back: f64,
    pub m_roll: f64,
    /// Angulation: roll stiffness (N·m/rad) and damping (N·m·s/rad)
    /// between the leg's line and the boot (knee and hip, boot compliance).
    pub k_roll: f64,
    pub c_roll: f64,
    /// Rotary couple: stiffness (N·m/rad), damping (N·m·s/rad), cap (N·m).
    pub k_rot: f64,
    pub c_rot: f64,
    pub m_rot: f64,
    /// Skeleton stops on the knee–centre of mass distance (m), force
    /// k·x² + c·x·ẋ.
    pub len_min: f64,
    pub len_max: f64,
    pub k_stop: f64,
    pub c_stop: f64,
}

impl StanceParams {
    /// 0018's starting values for a body of `mass` (kg) above the knees.
    pub fn expert(mass: f64) -> Self {
        Self {
            push: 15.0 * (mass + 19.0),
            v0: 3.0,
            ecc: 1.6,
            flexed: 0.4,
            pull: 300.0,
            c_axial: 600.0,
            k_fore: 8.0e3,
            c_fore: 400.0,
            k_lat: 8.0e3,
            c_lat: 400.0,
            m_fwd: 250.0,
            m_back: 150.0,
            m_roll: 200.0,
            k_roll: 2.0e3,
            c_roll: 60.0,
            k_rot: 120.0,
            c_rot: 10.0,
            m_rot: 60.0,
            len_min: 0.18,
            len_max: 0.62,
            k_stop: 5.0e6,
            c_stop: 2.0e4,
        }
    }
}

#[derive(Clone, Debug)]
pub struct StanceLeg {
    pub body: BodyId,
    pub boot: BodyId,
    /// The knee point in the boot's coordinates.
    pub knee: Vec3,
    /// The centre of mass's target place from the knee, in the boot's frame
    /// (x fore, y lateral; z is unused: the axial force is a goal).
    pub target: Vec3,
    /// The axial force the brain asks for (N, pushing the body away).
    pub goal: f64,
    /// The boot's heading against the body's (rad, about the boot's z).
    pub yaw: f64,
    /// The boot's roll against the leg's line (rad): the angulation.
    pub roll: f64,
    pub p: StanceParams,
}

/// `s` limited smoothly to [−lo, hi].
fn sat2<T: Real>(s: T, lo: f64, hi: f64) -> T {
    let lim = if s.val() >= 0.0 { hi } else { lo };
    if lim <= 0.0 {
        return T::zero();
    }
    let q = s * (1.0 / lim);
    s * (T::cst(1.0) / (q * q + T::cst(1.0)).sqrt())
}

/// Smooth min and max (blend width `e`).
fn smin<T: Real>(a: T, b: T, e: f64) -> T {
    let d = a - b;
    (a + b - (d * d + T::cst(e * e)).sqrt()) * T::cst(0.5)
}
fn smax<T: Real>(a: T, b: T, e: f64) -> T {
    let d = a - b;
    (a + b + (d * d + T::cst(e * e)).sqrt()) * T::cst(0.5)
}

/// What a leg did, for the brain and the readout.
#[derive(Clone, Copy, Debug, Default)]
pub struct LegReading {
    /// Knee to centre of mass (m), world.
    pub d: Vec3,
    /// Axial force (N) and the moments asked and given (N·m, boot frame).
    pub axial: f64,
    pub m_asked: Vec3,
    pub m_given: Vec3,
    pub rot: f64,
    /// The force on the boot (N, world) and its point.
    pub force: Vec3,
    pub knee: Vec3,
}

impl StanceLeg {
    /// Wrenches on the body and the boot.
    pub fn wrench<T: Real>(&self, sa: &BodyState<T>, sb: &BodyState<T>) -> (Wrench<T>, Wrench<T>, [f64; 8]) {
        let p = &self.p;
        let rk = sb.r.mul_vec_cst(self.knee);
        let d = sa.x - (sb.x + rk);
        let len = d.dot(d).sqrt();
        let u = d * (T::cst(1.0) / len);
        let vk = sb.v + sb.w.cross(rk);
        let dv = sa.v - vk;
        let rate = u.dot(dv);
        // Axial.
        let lv = len.val();
        let fa = T::cst(self.goal) - rate * p.c_axial;
        let fa = if fa.val() >= 0.0 {
            // Exact derivatives throughout (the solve's Jacobian is forward-
            // mode AD of this): smooth clamps, no f64 shortcuts.
            let fv = smax(smin(T::cst(1.0) - rate * (1.0 / p.v0), T::cst(p.ecc), 0.05), T::cst(0.05), 0.05);
            let flex = smax(smin((len - T::cst(p.len_min)) * (1.0 / (p.len_max - p.len_min)), T::cst(1.0), 0.05), T::zero(), 0.05);
            let lim = fv * (flex * (1.0 - p.flexed) + T::cst(p.flexed)) * p.push;
            let q = fa / lim;
            fa / (q * q + T::cst(1.0)).sqrt()
        } else {
            sat2(fa, p.pull, 0.0)
        };
        let stop = if lv < p.len_min {
            let x = T::cst(p.len_min) - len;
            x * x * p.k_stop - x * rate * p.c_stop
        } else if lv > p.len_max {
            let x = len - T::cst(p.len_max);
            -(x * x * p.k_stop + x * rate * p.c_stop)
        } else {
            T::zero()
        };
        // Transverse, in two parts. Fore: an impedance toward the target
        // along the boot's x. Lateral (stance and balance, the hip's
        // adductors and abductors): an impedance toward the target across
        // the ski in a frame that does not roll with the boot (the boot's
        // heading, world up). Both act on the centre of mass, so their
        // reaction reaches the boot along the line through it.
        let xb = sb.r.col(0);
        let up = Vec3::new(T::zero(), T::zero(), T::cst(1.0));
        let lw = up.cross(xb);
        let lw = lw * (T::cst(1.0) / lw.dot(lw).sqrt());
        let dx = xb.dot(d);
        let dy = lw.dot(d);
        let vx = xb.dot(dv - sb.w.cross(d));
        let vy = lw.dot(dv - sb.w.cross(d));
        let fi = xb * ((T::cst(self.target.x) - dx) * p.k_fore - vx * p.c_fore) + lw * ((T::cst(self.target.y) - dy) * p.k_lat - vy * p.c_lat);
        let fperp = fi - u * u.dot(fi);
        // The angulation: a roll spring between the leg's line and the
        // boot (knee and hip), toward `roll` (rad, + the boot's z rolled to
        // the left of the leg about the boot's x).
        let side = u.cross(xb);
        let side = side * (T::cst(1.0) / side.dot(side).sqrt());
        let zb0 = sb.r.col(2);
        let rel = (-(zb0.dot(side))).atan2(zb0.dot(u));
        // Its rate: the boot's spin about x, less the leg line's.
        let wrel = sb.w.dot(xb) - u.cross(dv).dot(xb) * (T::cst(1.0) / len);
        let m_roll = xb * ((T::cst(self.roll) - rel) * p.k_roll - wrel * p.c_roll);
        // The reaction on the body is a force, so the roll moment exists
        // only as d × F⊥: its part about the boot's x across d.
        let m = d.cross(fperp) - m_roll;
        let mb = sb.r.tmul_vec(m);
        // Holding the centre of mass ahead of the knee takes a negative
        // moment about the boot's y (the force on the body points back).
        let mg = Vec3::new(sat2(mb.x, p.m_roll, p.m_roll), sat2(mb.y, p.m_fwd, p.m_back), mb.z);
        let mw = sb.r.mul_vec(mg);
        let fperp = mw.cross(d) * (T::cst(1.0) / (len * len));
        let f = u * (fa + stop) + fperp;
        // Rotary: the boot's heading against the body's, about the boot's z.
        let zb = sb.r.col(2);
        let bx = sa.r.col(0);
        let psi = (-(bx.dot(sb.r.col(1)))).atan2(bx.dot(sb.r.col(0)));
        let wyaw = (sb.w - sa.w).dot(zb);
        let tau = sat2((T::cst(self.yaw) - psi) * p.k_rot - wyaw * p.c_rot, p.m_rot, p.m_rot);
        let wa = Wrench { f, t: zb * (-tau) };
        // A massless link: the boot takes −F along the same line, through the
        // centre of mass (−F at the knee plus the joint moment −d × F).
        let wb = Wrench { f: -f, t: (rk + d).cross(-f) + zb * tau };
        let info = [(fa + stop).val(), mb.x.val(), mb.y.val(), mg.x.val(), mg.y.val(), tau.val(), psi.val(), lv];
        (wa, wb, info)
    }

    /// The leg's reading at `sa`, `sb`.
    pub fn read(&self, sa: &BodyState<f64>, sb: &BodyState<f64>) -> LegReading {
        let (_, wb, i) = self.wrench(sa, sb);
        let knee = sb.x + sb.r.mul_vec(self.knee);
        LegReading { d: sa.x - knee, axial: i[0], m_asked: Vec3::new(i[1], i[2], 0.0), m_given: Vec3::new(i[3], i[4], 0.0), rot: i[5], force: wb.f, knee }
    }
}

/// The legs as one force system.
#[derive(Clone, Debug)]
pub struct Stance {
    pub legs: Vec<StanceLeg>,
}

impl Stance {
    fn term<T: Real>(&self, i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (wa, wb, _) = self.legs[i].wrench(&s[0], &s[1]);
        out[0] = wa;
        out[1] = wb;
    }
}

impl ForceSystem for Stance {
    fn name(&self) -> &str {
        "stance"
    }
    fn term_count(&self) -> usize {
        self.legs.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::two(self.legs[i].body, self.legs[i].boot)
    }
    forward_terms!();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Mat3;

    /// Body and boot get equal and opposite forces and no net moment, and
    /// the force on the body passes through its centre (no torque but the
    /// rotary couple).
    #[test]
    fn stance_forces_are_internal() {
        let mut leg = StanceLeg { body: 0, boot: 1, knee: Vec3::new(0.0, 0.0, 0.45), target: Vec3::new(0.05, 0.2, 0.0), goal: 420.0, yaw: 0.3, roll: 0.2, p: StanceParams::expert(68.0) };
        for (i, &(dx, rot)) in [(Vec3::new(0.02, 0.05, 0.95), Vec3::new(0.1, 0.2, 0.3)), (Vec3::new(0.3, -0.2, 0.7), Vec3::new(-0.4, 0.3, 0.9)), (Vec3::new(-0.1, 0.1, 0.6), Vec3::new(0.0, 0.0, -1.0))].iter().enumerate() {
            leg.goal = 300.0 * i as f64 - 100.0;
            let a = BodyState { x: Vec3::new(1.0, 2.0, 0.5) + dx, r: Mat3::exp_rot(rot), v: Vec3::new(3.0, -1.0, 2.0), w: Vec3::new(0.5, -2.0, 1.0) };
            let b = BodyState { x: Vec3::new(1.0, 2.0, 0.5), r: Mat3::exp_rot(rot * -0.5), v: Vec3::new(2.5, 0.5, -1.0), w: Vec3::new(-1.0, 0.3, 4.0) };
            let (wa, wb, _) = leg.wrench(&a, &b);
            let f = wa.f + wb.f;
            let m = wa.t + a.x.cross(wa.f) + wb.t + b.x.cross(wb.f);
            assert!(f.norm() < 1e-9 * (1.0 + wa.f.norm()), "pose {i}: net force {f:?}");
            assert!(m.norm() < 1e-9 * (1.0 + wa.f.norm()), "pose {i}: net moment {m:?}");
            let zb = b.r.col(2);
            assert!((wa.t - zb * wa.t.dot(zb)).norm() < 1e-9, "pose {i}: torque on the body beyond the rotary couple");
        }
    }
}
