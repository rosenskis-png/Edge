//! The skier's body (decision 0017): a body on legs above the boots.
//!
//! Each leg is an actuated joint between the body and one boot. Its muscles
//! act as an impedance toward a target pose of the boot in the body's
//! frame, which the skier's control sets every step, and each axis is
//! limited in strength. Along the leg the push also falls with extension
//! speed and rises when the leg is compressed. The skeleton stops the
//! hip–ankle distance at a full squat and a straight leg. Every force is
//! internal: equal and opposite on body and boot, collinear where it is a
//! force pair, so only gravity and the snow move the skier as a whole.
//!
//! The body's values (stiffness, strength, geometry) are game feel, tuned
//! for an expert's responsiveness, not measured (0017). The snow and the
//! skis stay physics.

use crate::body::{BodyId, BodyState, Wrench};
use crate::forward_terms;
use crate::math::{Mat3, Real, Vec3, det, jl_inv};
use crate::system::{EvalCtx, ForceSystem, TermBodies};

/// A leg's muscles and skeleton.
#[derive(Clone, Copy, Debug)]
pub struct LegParams {
    /// Impedance toward the target pose, in the body's frame: translation
    /// along x (forward), y (left), z (up), then rotation about x, y, z.
    pub k: [f64; 6],
    pub c: [f64; 6],
    /// Strength: the largest stress per axis (N, N·m; 0: none). Along z it
    /// is the isometric push F0, scaled by the force–velocity factor
    /// 1 − v/`v0` (v the extension speed), between 0.05 and `ecc`.
    pub limit: [f64; 6],
    pub v0: f64,
    pub ecc: f64,
    /// The largest pull along z (N): lifting the boot.
    pub pull: f64,
    /// Skeleton: hip–ankle distance at a full squat and a straight leg (m);
    /// a stop's force k·x² + c·x·ẋ at penetration x.
    pub len_min: f64,
    pub len_max: f64,
    pub k_stop: f64,
    pub c_stop: f64,
}

#[derive(Clone, Debug)]
pub struct Leg {
    pub body: BodyId,
    pub boot: BodyId,
    /// The hip in the body's coordinates; the ankle in the boot's.
    pub hip: Vec3,
    pub ankle: Vec3,
    /// Target: the ankle relative to the hip in the body's frame, and the
    /// boot's frame in the body's frame. Set by the skier's control.
    pub target_pos: Vec3,
    pub target_rot: Mat3,
    /// A push held along z (N) besides the impedance: the share of the
    /// body's weight the leg carries, so a soft leg holds its length.
    pub preload: f64,
    pub p: LegParams,
}

/// What the right stick asks of the legs (0017): absorb (untouched: an
/// expert soaking up the terrain), stiff (held up), tuck (held low), and
/// extend (the push of a jump: full strength toward a straight leg).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LegMode {
    Absorb,
    Stiff,
    Tuck,
    Extend,
}

impl LegParams {
    /// The expert's legs (game feel, 0017). Strength along the leg after
    /// Samozino et al. (2012)'s jump force–velocity profiles: F0 ≈ 30 N/kg
    /// for both legs, v0 ≈ 3 m/s.
    pub fn expert(body_mass: f64) -> Self {
        Self {
            k: [2.0e4, 2.0e4, 6.0e3, 3.0e3, 3.0e3, 1.0e3],
            c: [1.0e3, 1.0e3, 1.0e3, 60.0, 60.0, 20.0],
            limit: [1500.0, 1500.0, 15.0 * body_mass, 300.0, 300.0, 100.0],
            v0: 3.0,
            ecc: 1.6,
            pull: 300.0,
            len_min: 0.35,
            len_max: 0.86,
            k_stop: 5.0e6,
            c_stop: 2.0e4,
        }
    }
}

impl Leg {
    /// Set the leg for `mode`, carrying `weight` (N) of the body's weight.
    /// Lengths are hip to ankle: 0.70 m absorbing, 0.80 stiff, 0.50 tucked,
    /// 0.86 (straight) extending.
    pub fn set_mode(&mut self, mode: LegMode, weight: f64) {
        let (len, kz, cz, pre) = match mode {
            LegMode::Absorb => (0.70, 6.0e3, 1.0e3, weight),
            LegMode::Stiff => (0.80, 3.0e4, 2.0e3, weight),
            LegMode::Tuck => (0.50, 6.0e3, 1.0e3, weight),
            LegMode::Extend => (0.86, 3.0e4, 0.0, weight),
        };
        self.target_pos.z = -len;
        self.p.k[2] = kz;
        self.p.c[2] = cz;
        self.preload = pre;
    }
}

/// `s` limited smoothly to ±`lim`: s/√(1 + (s/lim)²) (none when lim ≤ 0).
fn sat<T: Real>(s: T, lim: f64) -> T {
    if lim <= 0.0 {
        return s;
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

impl Leg {
    /// Hip and ankle in world coordinates.
    pub fn ends(&self, sa: &BodyState<f64>, sb: &BodyState<f64>) -> (Vec3, Vec3) {
        (sa.x + sa.r.mul_vec(self.hip), sb.x + sb.r.mul_vec(self.ankle))
    }

    /// Wrenches on the body and the boot.
    pub fn wrench<T: Real>(&self, sa: &BodyState<T>, sb: &BodyState<T>) -> (Wrench<T>, Wrench<T>) {
        let p = &self.p;
        // The impedance: a joint whose rest pose is the target (the joint
        // frame is the body's, and the boot's frame in it is target_rot).
        let ra = sa.r.mul_vec_cst(self.hip + self.target_pos);
        let rb = sb.r.mul_vec_cst(self.ankle);
        let d = (sb.x + rb) - (sa.x + ra);
        let rja = sa.r;
        let rjb = sb.r.mul_cst(&self.target_rot.transpose());
        let delta = rja.tmul_vec(d);
        let phi = rja.transpose().mul(&rjb).log_rot();
        let jli = jl_inv(phi);
        let vpa = sa.v + sa.w.cross(ra);
        let vpb = sb.v + sb.w.cross(rb);
        let delta_dot = rja.tmul_vec(vpb - vpa - sa.w.cross(d));
        let phi_dot = jli.mul_vec(rja.tmul_vec(sb.w - sa.w));
        let (k, c) = (&p.k, &p.c);
        // Along z a positive stress pushes the body up off the boot.
        let sz = T::cst(self.preload) + delta.z * k[2] + delta_dot.z * c[2];
        let sz = if sz.val() >= 0.0 {
            // Extension speed: the ankle moving away from the hip.
            let fv = T::cst(1.0) + delta_dot.z * (1.0 / p.v0);
            let fv = smax(smin(fv, T::cst(p.ecc), 0.05), T::cst(0.05), 0.05);
            let lim = fv * p.limit[2];
            let q = sz / lim;
            sz / (q * q + T::cst(1.0)).sqrt()
        } else {
            sat(sz, p.pull)
        };
        let sf = Vec3::new(sat(delta.x * k[0] + delta_dot.x * c[0], p.limit[0]), sat(delta.y * k[1] + delta_dot.y * c[1], p.limit[1]), sz);
        let sm = Vec3::new(sat(phi.x * k[3] + phi_dot.x * c[3], p.limit[3]), sat(phi.y * k[4] + phi_dot.y * c[4], p.limit[4]), sat(phi.z * k[5] + phi_dot.z * c[5], p.limit[5]));
        let fa = rja.mul_vec(sf);
        let ma = rja.mul_vec(jli.tmul_vec(sm));
        let mut wa = Wrench { f: fa, t: (ra + d).cross(fa) + ma };
        let mut wb = Wrench { f: -fa, t: rb.cross(-fa) - ma };
        // The skeleton's stops on the hip–ankle distance.
        let rh = sa.r.mul_vec_cst(self.hip);
        let dv = (sb.x + rb) - (sa.x + rh);
        let len = dv.dot(dv).sqrt();
        let u = dv * (T::cst(1.0) / len);
        let rate = u.dot(vpb - (sa.v + sa.w.cross(rh)));
        let lv = len.val();
        let f = if lv < p.len_min {
            let x = T::cst(p.len_min) - len;
            // Pushes the ends apart.
            x * x * p.k_stop - x * rate * p.c_stop
        } else if lv > p.len_max {
            let x = len - T::cst(p.len_max);
            -(x * x * p.k_stop + x * rate * p.c_stop)
        } else {
            T::zero()
        };
        if lv < p.len_min || lv > p.len_max {
            wa += Wrench::at(u * (-f), rh);
            wb += Wrench::at(u * f, rb);
        }
        (wa, wb)
    }
}

/// The legs as one force system.
#[derive(Clone, Debug)]
pub struct Legs {
    pub legs: Vec<Leg>,
}

impl Legs {
    fn term<T: Real>(&self, i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (wa, wb) = self.legs[i].wrench(&s[0], &s[1]);
        out[0] = wa;
        out[1] = wb;
    }
}

impl ForceSystem for Legs {
    fn name(&self) -> &str {
        "legs"
    }
    fn term_count(&self) -> usize {
        self.legs.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::two(self.legs[i].body, self.legs[i].boot)
    }
    forward_terms!();
}

/// What the skier's brain reads each step (perfect state, 0017): the
/// centre of mass of everything the snow carries (skier and skis) and its
/// velocity, the snow's force on the skis, the middle of the support (the
/// skis' running edges under the boots) and its velocity, the snow's normal
/// and the direction of travel.
#[derive(Clone, Copy, Debug)]
pub struct Sense {
    pub com: Vec3,
    pub com_v: Vec3,
    pub snow_force: Vec3,
    pub support: Vec3,
    pub support_v: Vec3,
    pub normal: Vec3,
    pub heading: Vec3,
}

/// The skier's balance (0017, stage 2): the brain keeps the centre of mass
/// on the line of the snow's force through the middle of the support, by
/// placing the feet, and the skis at the edge asked for, by angulation
/// within what it can give. Perfect state, no delay, game-tuned gains; it
/// acts only by setting the legs' targets, so every force stays internal.
#[derive(Clone, Debug)]
pub struct Balance {
    /// The edge angle asked for (rad): the skis' roll from the snow's normal
    /// about the direction of travel, the bench's sign (negative rolls them
    /// onto their left edges, for a left turn).
    pub edge: f64,
    /// The most angulation the body gives (rad): the edge beyond its lean.
    pub max_angulation: f64,
    /// The feet's shift toward the side the centre of mass lies off the
    /// force's line: per metre off it (`kp`), per metre·second (`ki`, 1/s)
    /// and per m/s (`kd`, s); at most `max_shift` (m).
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub max_shift: f64,
    /// The angulation's give per radian of the body's lean error (`k_lean`)
    /// and per rad/s of its roll rate (`d_lean`, s).
    pub k_lean: f64,
    pub d_lean: f64,
    /// Low-pass time (s) of the snow's force: the turn's demand, not the
    /// legs' own pushes.
    pub tau_force: f64,
    /// Each leg's neutral target (the ankle relative to the hip).
    pub base: Vec<Vec3>,
    /// Open-loop offsets added to the feet's shift (m, along the body's y)
    /// and to the angulation (rad): for probing the controller.
    pub probe: (f64, f64),
    force: Option<Vec3>,
    integral: Vec3,
    /// Last readings: the body's lean (rad, the edge's sign), the
    /// angulation given (rad), the centre of mass's offset from the force's
    /// line (m, signed along the left) and the feet's shift (m).
    pub lean: f64,
    pub angulation: f64,
    pub offset: f64,
    pub shift: f64,
}

impl Balance {
    /// An expert's balance (game feel) for legs whose neutral targets are
    /// `base`.
    pub fn expert(edge: f64, base: Vec<Vec3>) -> Self {
        Self { edge, max_angulation: 0.6, kp: 0.8, ki: 6.0, kd: 0.12, max_shift: 0.25, k_lean: 1.5, d_lean: 0.15, tau_force: 0.15, base, probe: (0.0, 0.0), force: None, integral: Vec3::ZERO, lean: 0.0, angulation: 0.0, offset: 0.0, shift: 0.0 }
    }

    /// Start the force's low-pass at `f` (N): what the turn is expected to
    /// ask at launch.
    pub fn prime(&mut self, f: Vec3) {
        self.force = Some(f);
    }

    /// Set the legs' targets for the next step `h` (s) from the body's state
    /// and what the brain reads.
    pub fn control(&mut self, h: f64, body: &BodyState<f64>, s: &Sense, legs: &mut [Leg]) {
        let n = s.normal;
        let f = match self.force {
            Some(f0) => f0 + (s.snow_force - f0) * (h / (self.tau_force + h)),
            None => s.snow_force,
        };
        self.force = Some(f);
        let t = s.heading - n * s.heading.dot(n);
        let t = t * (1.0 / t.norm().max(1e-9));
        let lat = n.cross(t);
        // In the plane across the direction of travel: the line along the
        // snow's force through the middle of the support, and the centre of
        // mass's offset from it and the offset's rate.
        let fp = f - t * f.dot(t);
        let fh = if fp.norm() > 1e-6 { fp * (1.0 / fp.norm()) } else { n };
        let across = |v: Vec3| {
            let v = v - t * v.dot(t);
            v - fh * v.dot(fh)
        };
        let off = across(s.com - s.support);
        let rate = across(s.com_v - s.support_v);
        self.integral += off * (self.ki * h);
        if self.integral.norm() > self.max_shift {
            self.integral = self.integral * (self.max_shift / self.integral.norm());
        }
        let mut sh = self.integral + off * self.kp + rate * self.kd;
        if sh.norm() > self.max_shift {
            sh = sh * (self.max_shift / sh.norm());
        }
        let shb = body.r.tmul_vec(sh);
        // The edge: angulation is the edge asked for beyond the lean the
        // turn asks (the force's), less the body's error from that lean:
        // a body falling out of the turn is rolled back against the skis,
        // which press the outside ski (the ankles' share of balance).
        let lean_f = det::atan2(-fh.dot(lat), fh.dot(n));
        let zb = body.r.col(2);
        let lean = det::atan2(-zb.dot(lat), zb.dot(n));
        let lean_rate = body.w.dot(t);
        let a = (self.edge - lean_f + (lean - lean_f) * self.k_lean + lean_rate * self.d_lean + self.probe.1).clamp(-self.max_angulation, self.max_angulation);
        let rot = Mat3::exp_rot(Vec3::new(a, 0.0, 0.0));
        for (leg, b) in legs.iter_mut().zip(&self.base) {
            leg.target_pos.x = b.x;
            leg.target_pos.y = b.y + shb.y + self.probe.0;
            leg.target_rot = rot;
        }
        (self.lean, self.angulation, self.offset, self.shift) = (lean, a, off.dot(lat), shb.y);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The legs' forces are internal: on any pose, body and boot get equal
    /// and opposite forces and no net moment, in the middle, against a stop
    /// and under saturation.
    #[test]
    fn leg_forces_are_internal() {
        let mut leg = Leg { body: 0, boot: 1, hip: Vec3::new(0.0, 0.09, -0.15), ankle: Vec3::new(0.01, -0.02, 0.03), target_pos: Vec3::new(0.0, 0.035, -0.70), target_rot: Mat3::exp_rot(Vec3::new(0.1, -0.05, 0.2)), preload: 350.0, p: LegParams::expert(86.0) };
        let poses = [
            (Vec3::new(0.0, 0.0, 0.85), Vec3::new(0.02, 0.1, 0.03), 0.70),
            (Vec3::new(0.3, -0.2, 0.40), Vec3::new(-0.4, 0.3, 0.9), 0.30),
            (Vec3::new(-0.1, 0.5, 1.30), Vec3::new(0.2, -0.7, -0.3), 0.95),
        ];
        for (i, &(dx, rot, len)) in poses.iter().enumerate() {
            leg.target_pos.z = -len;
            let a = BodyState { x: Vec3::new(1.0, 2.0, 0.5) + dx, r: Mat3::exp_rot(rot), v: Vec3::new(3.0, -1.0, 2.0), w: Vec3::new(0.5, -2.0, 1.0) };
            let b = BodyState { x: Vec3::new(1.0, 2.0, 0.5), r: Mat3::exp_rot(rot * -0.5), v: Vec3::new(2.5, 0.5, -1.0), w: Vec3::new(-1.0, 0.3, 4.0) };
            let (wa, wb) = leg.wrench(&a, &b);
            let f = wa.f + wb.f;
            let m = wa.t + a.x.cross(wa.f) + wb.t + b.x.cross(wb.f);
            let scale = 1.0 + wa.f.norm();
            assert!(f.norm() < 1e-9 * scale, "pose {i}: net force {f:?}");
            assert!(m.norm() < 1e-9 * scale, "pose {i}: net moment {m:?}");
            assert!(wa.f.norm() > 1.0, "pose {i}: the leg pushes");
        }
    }
}
