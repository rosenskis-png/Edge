//! The two-ski platform's own force systems (the user's picture, 0018's
//! forces-first step): the capped hold that stands in for the missing
//! body's balance, and the rotary effort against an upper-body inertia.

use edge_core::body::{BodyId, BodyState, Wrench};
use edge_core::forward_terms;
use edge_core::math::{Real, Vec3};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};

/// `s` limited smoothly to ±`lim`.
fn sat<T: Real>(s: T, lim: f64) -> T {
    let q = s * (1.0 / lim);
    s * (T::cst(1.0) / (q * q + T::cst(1.0)).sqrt())
}

/// The stand-in for the body's balance: a capped roll and pitch hold on the
/// platform toward an up direction the driver sets each step (the balance
/// lean from the motion, never a commanded lean). The one external effort
/// in the model; what it does is logged as the body's missing work.
#[derive(Clone, Debug)]
pub struct Hold {
    pub body: BodyId,
    /// The up direction to hold toward, and the axes it is held about: the
    /// travel (roll) and across it (pitch).
    pub up: Vec3,
    pub roll_axis: Vec3,
    pub pitch_axis: Vec3,
    pub k: f64,
    pub c: f64,
    pub cap_roll: f64,
    pub cap_pitch: f64,
}

impl Hold {
    /// The roll and pitch torques (N·m) at `s`, before and after the caps.
    pub fn torques<T: Real>(&self, s: &BodyState<T>) -> (T, T, T, T) {
        let z = s.r.col(2);
        let up = Vec3::new(T::cst(self.up.x), T::cst(self.up.y), T::cst(self.up.z));
        let e = z.cross(up);
        let (ra, pa) = (self.roll_axis, self.pitch_axis);
        let ra = Vec3::new(T::cst(ra.x), T::cst(ra.y), T::cst(ra.z));
        let pa = Vec3::new(T::cst(pa.x), T::cst(pa.y), T::cst(pa.z));
        let tr = e.dot(ra) * self.k - s.w.dot(ra) * self.c;
        let tp = e.dot(pa) * self.k - s.w.dot(pa) * self.c;
        (tr, tp, sat(tr, self.cap_roll), sat(tp, self.cap_pitch))
    }

    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (_, _, tr, tp) = self.torques(&s[0]);
        let ra = Vec3::new(T::cst(self.roll_axis.x), T::cst(self.roll_axis.y), T::cst(self.roll_axis.z));
        let pa = Vec3::new(T::cst(self.pitch_axis.x), T::cst(self.pitch_axis.y), T::cst(self.pitch_axis.z));
        out[0] = Wrench { f: Vec3::zero(), t: ra * tr + pa * tp };
    }
}

impl ForceSystem for Hold {
    fn name(&self) -> &str {
        "hold"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::one(self.body)
    }
    forward_terms!();
}

/// The rotary effort: a torque about the platform's z between the platform
/// (with the skis) and the upper body's yaw inertia, which turns the other
/// way. `effort` is set by the driver (N·m, capped there); the damper and a
/// weak spring return the upper body toward the platform's heading.
#[derive(Clone, Debug)]
pub struct Rotary {
    pub platform: BodyId,
    pub torso: BodyId,
    pub effort: f64,
    pub k: f64,
    pub c: f64,
}

impl Rotary {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (p, q) = (&s[0], &s[1]);
        let z = p.r.col(2);
        // The torso's heading against the platform's, about its z.
        let (xp, yp, xq) = (p.r.col(0), p.r.col(1), q.r.col(0));
        let psi = xq.dot(yp).atan2(xq.dot(xp));
        let wrel = (q.w - p.w).dot(z);
        let tau = T::cst(self.effort) + psi * self.k + wrel * self.c;
        out[0] = Wrench { f: Vec3::zero(), t: z * tau };
        out[1] = Wrench { f: Vec3::zero(), t: z * (-tau) };
    }
}

impl ForceSystem for Rotary {
    fn name(&self) -> &str {
        "rotary"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::two(self.platform, self.torso)
    }
    forward_terms!();
}

/// The stance's width, locked between the feet (not each foot's spot under
/// the platform, which would forbid the crossover's sideways tilt of both
/// legs): a stiff damped bar between the two ankles. Its force is the
/// adductors' demand.
#[derive(Clone, Debug)]
pub struct Width {
    pub a: BodyId,
    pub b: BodyId,
    pub pa: Vec3,
    pub pb: Vec3,
    pub w0: f64,
    pub k: f64,
    pub c: f64,
}

impl Width {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (sa, sb) = (&s[0], &s[1]);
        let (ra, rb) = (sa.r.mul_vec_cst(self.pa), sb.r.mul_vec_cst(self.pb));
        let d = (sb.x + rb) - (sa.x + ra);
        let len = d.dot(d).sqrt();
        let u = d * (T::cst(1.0) / len);
        let rate = u.dot((sb.v + sb.w.cross(rb)) - (sa.v + sa.w.cross(ra)));
        // Positive: the bar pulls the feet together.
        let f = (len - T::cst(self.w0)) * self.k + rate * self.c;
        out[0] = Wrench::at(u * f, ra);
        out[1] = Wrench::at(u * (-f), rb);
    }

    /// The bar's tension (N): positive pulling the feet together.
    pub fn tension(&self, sa: &BodyState<f64>, sb: &BodyState<f64>) -> f64 {
        let (ra, rb) = (sa.r.mul_vec(self.pa), sb.r.mul_vec(self.pb));
        let d = (sb.x + rb) - (sa.x + ra);
        let len = d.norm();
        let u = d * (1.0 / len);
        let rate = u.dot((sb.v + sb.w.cross(rb)) - (sa.v + sa.w.cross(ra)));
        (len - self.w0) * self.k + rate * self.c
    }
}

impl ForceSystem for Width {
    fn name(&self) -> &str {
        "width"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::two(self.a, self.b)
    }
    forward_terms!();
}
