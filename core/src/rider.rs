//! The rider (decision 0018): a functional skier for testing ski feel.
//!
//! Three bodies: a trunk (pelvis, torso, head, arms and thighs, lumped)
//! and two boots (boot, foot and shank: the shank is locked in the boot,
//! so the ankle neither rolls nor yaws). Each leg is an actuated joint
//! between a boot and the trunk, an impedance toward a target pose of the
//! trunk *in the boot's frame*: the hip's place above the ankle and the
//! trunk's orientation. With the hip held in the boot's fore-aft plane the
//! edge angle is the leg's tilt, as in a ski boot: edging comes from the
//! knees and hips. A hip offset across the boot stands in for the knee's
//! axial rotation, which a bent knee allows and a straight one does not,
//! so a flexed skier can angulate more.
//!
//! The brain ([`Rider`]) sees the whole state with no delay and turns the
//! pad's inputs (`docs/controls.md`) into leg targets. It balances by
//! steering: the lean is the state and the edge is the actuator, as on a
//! bicycle. Leaning in too far, it edges more, the turn tightens and pushes
//! the body back out; leaning out, it releases. Entering a turn, the same
//! law first edges the other way to tip the body in.
//!
//! The body is game feel: its values are tuned for play and may cheat (the
//! user, 2026-12-10), but every force it puts on the skis is internal. The
//! snow and the skis stay physics.

use crate::body::{BodyId, BodyState, Wrench};
use crate::forward_terms;
use crate::math::{Mat3, Real, Vec3, det, jl_inv};
use crate::skier::LegParams;
use crate::system::{EvalCtx, ForceSystem, TermBodies};

/// `s` limited smoothly to ±`lim`: s/√(1 + (s/lim)²) (none when lim ≤ 0).
fn sat<T: Real>(s: T, lim: f64) -> T {
    if lim <= 0.0 {
        return s;
    }
    let q = s * (1.0 / lim);
    s * (T::cst(1.0) / (q * q + T::cst(1.0)).sqrt())
}

fn smin<T: Real>(a: T, b: T, e: f64) -> T {
    let d = a - b;
    (a + b - (d * d + T::cst(e * e)).sqrt()) * T::cst(0.5)
}

fn smax<T: Real>(a: T, b: T, e: f64) -> T {
    let d = a - b;
    (a + b + (d * d + T::cst(e * e)).sqrt()) * T::cst(0.5)
}

/// A leg: an impedance from a boot to the trunk.
#[derive(Clone, Debug)]
pub struct RiderLeg {
    pub boot: BodyId,
    pub trunk: BodyId,
    /// The ankle in the boot's coordinates; the hip in the trunk's.
    pub ankle: Vec3,
    pub hip: Vec3,
    /// Target: the hip relative to the ankle in the boot's frame, and the
    /// trunk's frame in the boot's frame.
    pub target_hip: Vec3,
    pub target_rot: Mat3,
    /// A push held along the boot's z besides the impedance (N): the
    /// share of the load the leg carries, so a soft leg keeps its length.
    pub preload: f64,
    pub p: LegParams,
}

impl RiderLeg {
    /// Hip and ankle in world coordinates.
    pub fn ends(&self, boot: &BodyState<f64>, trunk: &BodyState<f64>) -> (Vec3, Vec3) {
        (trunk.x + trunk.r.mul_vec(self.hip), boot.x + boot.r.mul_vec(self.ankle))
    }

    /// Wrenches on the boot and the trunk. Equal and opposite, the force
    /// pair collinear: internal.
    pub fn wrench<T: Real>(&self, sb: &BodyState<T>, st: &BodyState<T>) -> (Wrench<T>, Wrench<T>) {
        let p = &self.p;
        let (k, c) = (&p.k, &p.c);
        let ra = sb.r.mul_vec_cst(self.ankle + self.target_hip);
        let rb = st.r.mul_vec_cst(self.hip);
        let d = (st.x + rb) - (sb.x + ra);
        let rja = sb.r;
        let rjb = st.r.mul_cst(&self.target_rot.transpose());
        let delta = rja.tmul_vec(d);
        let phi = rja.transpose().mul(&rjb).log_rot();
        let jli = jl_inv(phi);
        let vpa = sb.v + sb.w.cross(ra);
        let vpb = st.v + st.w.cross(rb);
        let delta_dot = rja.tmul_vec(vpb - vpa - sb.w.cross(d));
        let phi_dot = jli.mul_vec(rja.tmul_vec(st.w - sb.w));
        // Along z a positive stress pushes the trunk up off the boot; the
        // push falls with extension speed (force–velocity) and rises when
        // the leg is forced shorter (eccentric).
        let sz = T::cst(self.preload) - delta.z * k[2] - delta_dot.z * c[2];
        let sz = if sz.val() >= 0.0 {
            let fv = T::cst(1.0) - delta_dot.z * (1.0 / p.v0);
            let fv = smax(smin(fv, T::cst(p.ecc), 0.05), T::cst(0.05), 0.05);
            let q = sz / (fv * p.limit[2]);
            sz / (q * q + T::cst(1.0)).sqrt()
        } else {
            sat(sz, p.pull)
        };
        let sf = Vec3::new(sat(-(delta.x * k[0] + delta_dot.x * c[0]), p.limit[0]), sat(-(delta.y * k[1] + delta_dot.y * c[1]), p.limit[1]), sz);
        let sm = Vec3::new(sat(-(phi.x * k[3] + phi_dot.x * c[3]), p.limit[3]), sat(-(phi.y * k[4] + phi_dot.y * c[4]), p.limit[4]), sat(-(phi.z * k[5] + phi_dot.z * c[5]), p.limit[5]));
        let ft = rja.mul_vec(sf);
        let mt = rja.mul_vec(jli.tmul_vec(sm));
        let mut wt = Wrench { f: ft, t: rb.cross(ft) + mt };
        let mut wb = Wrench { f: -ft, t: (ra + d).cross(-ft) - mt };
        // The skeleton: stops on the hip–ankle distance, quadratic onset.
        let rk = sb.r.mul_vec_cst(self.ankle);
        let dv = (st.x + rb) - (sb.x + rk);
        let len = dv.dot(dv).sqrt();
        let u = dv * (T::cst(1.0) / len);
        let rate = u.dot(vpb - (sb.v + sb.w.cross(rk)));
        let lv = len.val();
        if lv < p.len_min || lv > p.len_max {
            // Positive f pushes hip and ankle apart.
            let f = if lv < p.len_min {
                let x = T::cst(p.len_min) - len;
                x * x * p.k_stop - x * rate * p.c_stop
            } else {
                let x = len - T::cst(p.len_max);
                -(x * x * p.k_stop + x * rate * p.c_stop)
            };
            wt += Wrench::at(u * f, rb);
            wb += Wrench::at(u * (-f), rk);
        }
        (wb, wt)
    }
}

/// The legs as one force system.
#[derive(Clone, Debug)]
pub struct RiderLegs {
    pub legs: Vec<RiderLeg>,
}

impl RiderLegs {
    fn term<T: Real>(&self, i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (wb, wt) = self.legs[i].wrench(&s[0], &s[1]);
        out[0] = wb;
        out[1] = wt;
    }
}

impl ForceSystem for RiderLegs {
    fn name(&self) -> &str {
        "rider legs"
    }
    fn term_count(&self) -> usize {
        self.legs.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::two(self.legs[i].boot, self.legs[i].trunk)
    }
    forward_terms!();
}

/// The longest leg the brain asks for (hip to ankle, m): short of the
/// skeleton's stop.
const LEG_MAX: f64 = 0.87;

/// The rider's legs (game feel, 0018): stiff across and along the ski, a
/// soft roll (the hips' place sets the edge), the femur's rotation in yaw.
/// Along the leg the push F₀ is 20 N/kg of skier per leg, slightly beyond
/// an elite skier's (Samozino et al. 2012 give ≈ 15), with v₀ 3.5 m/s and
/// 1.8× eccentric. The skeleton's stops are soft so a landing that
/// bottoms out does not stall the solve.
pub fn rider_leg_params(mass: f64) -> LegParams {
    LegParams {
        k: [6.0e4, 6.0e4, 6.0e3, 2.0e3, 3.0e3, 1.5e3],
        c: [2.5e3, 2.5e3, 1.0e3, 120.0, 150.0, 30.0],
        limit: [1500.0, 1500.0, 20.0 * mass, 300.0, 400.0, 150.0],
        v0: 3.5,
        ecc: 1.8,
        pull: 300.0,
        len_min: 0.36,
        len_max: 0.90,
        k_stop: 2.0e5,
        c_stop: 2.0e3,
    }
}

/// The balance hand (a cheat, 0018): a torque on the trunk the brain sets
/// each step. External: it is metered, and off unless asked for.
#[derive(Clone, Debug)]
pub struct Hand {
    pub body: BodyId,
    pub torque: Vec3,
}

impl Hand {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, _s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        out[0] = Wrench { f: Vec3::<T>::zero(), t: Vec3::cst(self.torque) };
    }
}

impl ForceSystem for Hand {
    fn name(&self) -> &str {
        "balance hand"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::one(self.body)
    }
    forward_terms!();
}

/// The pad (`docs/controls.md`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RiderInput {
    /// Left stick X, −1…1: the edge asked for; + rolls the skis onto
    /// their left edges (a left turn).
    pub turn: f64,
    /// Left stick Y, −1…1, + forward: fore and aft in the air.
    pub fore: f64,
    /// Triggers 0…1: rotate the skis anticlockwise (left) or clockwise
    /// against the direction of travel, up to 90°. Both: a wedge.
    pub rot_left: f64,
    pub rot_right: f64,
    /// Right stick Y, −1…1: up stiff and tall, down tuck; a flick from
    /// down to up jumps.
    pub legs: f64,
}

/// What the brain reads each step (perfect state). Boots in the order
/// [left, right].
#[derive(Clone, Copy, Debug)]
pub struct RiderSense {
    pub trunk: BodyState<f64>,
    pub boots: [BodyState<f64>; 2],
    /// Centre of mass of everything the snow carries (skier and skis),
    /// its velocity and the mass.
    pub com: Vec3,
    pub com_v: Vec3,
    pub mass: f64,
    /// The snow's total force on the skis, and each ski's load (N).
    pub snow_force: Vec3,
    pub load: [f64; 2],
    pub gravity: Vec3,
    /// The snow's normal under the skier.
    pub normal: Vec3,
}

/// The body's geometry and masses (game feel, 0018).
#[derive(Clone, Copy, Debug)]
pub struct RiderGeom {
    /// Hips in the trunk's coordinates [left, right]; the trunk's centre
    /// of mass is its origin.
    pub hip: [Vec3; 2],
    /// The ankle's height above the ski's base (m) and the base's half
    /// width under the boot (m).
    pub ankle_height: f64,
    pub half_width: f64,
    /// Thigh and shank (m): the knee for the drawing and the bend.
    pub thigh: f64,
    pub shank: f64,
    pub trunk_mass: f64,
    /// The ankle in the boot's coordinates.
    pub ankle: Vec3,
}

impl Default for RiderGeom {
    fn default() -> Self {
        Self { hip: [Vec3::new(-0.13, 0.09, -0.15), Vec3::new(-0.13, -0.09, -0.15)], ankle_height: 0.16, half_width: 0.033, thigh: 0.44, shank: 0.45, trunk_mass: 72.3, ankle: Vec3::ZERO }
    }
}

/// The right stick's leg modes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RiderMode {
    Absorb,
    Stiff,
    Tuck,
    Extend,
}

/// A trigger's meaning, latched when it is pulled (`docs/controls.md`):
/// rotation, or forward pressure while carving the other way.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Latch {
    Off,
    Rotate,
    Press,
}

/// The motion the brain's pull model reads: speed along and across the
/// skis (m/s), gravity into the snow and across the skis (m/s²) and how
/// much of the motion is a skid (0…1).
#[derive(Clone, Copy, Debug)]
struct Motion {
    along: f64,
    across: f64,
    gn: f64,
    gl: f64,
    skid: f64,
}

fn smoothstep(x: f64, a: f64, b: f64) -> f64 {
    let u = ((x - a) / (b - a)).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.norm().max(1e-12))
}

fn rx(a: f64) -> Mat3 {
    Mat3::exp_rot(Vec3::new(a, 0.0, 0.0))
}
fn ry(a: f64) -> Mat3 {
    Mat3::exp_rot(Vec3::new(0.0, a, 0.0))
}
fn rz(a: f64) -> Mat3 {
    Mat3::exp_rot(Vec3::new(0.0, 0.0, a))
}

/// The brain (0018). Gains and limits are game feel.
#[derive(Clone, Debug)]
pub struct Rider {
    pub geom: RiderGeom,
    /// The skis' sidecut radius (m): the brain knows its skis.
    pub r_sc: f64,
    /// The edge a full stick asks for, the most angulation the body gives
    /// and the fastest edge change (rad, rad/s).
    pub edge_full: f64,
    pub alpha_max: f64,
    /// The angulation kept in hand for balance: the stick's edge balances
    /// within α_max less this.
    pub alpha_margin: f64,
    pub edge_rate: f64,
    /// The lean's closed-loop frequency (rad/s) and damping ratio.
    pub omega: f64,
    pub zeta: f64,
    /// Skis first (a cheat for testing the skis, the user, 2026-12-10):
    /// the edges are what the stick asks, within the angulation of the
    /// turn's force lean, and the balance hand holds the body on the snow
    /// force's line. Off: the body balances by steering alone.
    pub skis_first: bool,
    /// The balance hand: the largest roll torque on the trunk (N·m, 0:
    /// none) and its gains on the centre of mass's angle off the snow
    /// force's line (N·m/rad, N·m·s/rad). A pure torque: the snow's total
    /// force stays m(a − g).
    pub hand_max: f64,
    pub hand_k: f64,
    pub hand_c: f64,
    /// Skis first: the trunk's roll hold (N·m/rad, N·m·s/rad, N·m). A
    /// pure torque: the snow's total force stays m(a − g). Past its limit
    /// the skier falls.
    pub roll_k: f64,
    pub roll_c: f64,
    pub roll_limit: f64,
    /// The lean reference's fastest change (rad/s) and acceleration
    /// (rad/s²): how fast the skier tips into and out of a turn.
    pub lean_rate_max: f64,
    pub lean_acc_max: f64,
    /// How far ahead (s) the law reads the lean: the snow's force comes
    /// some 0.1 s after the edge changes, so the law acts on the lean the
    /// present force will bring.
    pub predict: f64,
    // State.
    t: f64,
    edge_cmd: f64,
    lean_ref: f64,
    lean_ref_rate: f64,
    lean_body: f64,
    lean_rate_lp: f64,
    f_lp: Vec3,
    kappa: f64,
    mode: RiderMode,
    z_cmd: f64,
    tuck_at: f64,
    extend_until: f64,
    absorb_until: f64,
    unweight_from: f64,
    latch: [Latch; 2],
    rel_yaw: [f64; 2],
    hips_prev: Option<[Vec3; 2]>,
    air_t: f64,
    fall_t: f64,
    started: bool,
    /// Readings after the last control (rad, m, N·m): the lean of the
    /// centre of mass from the support (+ left), the lean the asked turn
    /// balances, the snow force's lean, the edge commanded and the skis'
    /// mean edge, the angulation, κ (the turn's measured lateral pull over
    /// the sidecut model's), the hand's torque, the time in the air (s),
    /// and whether the skier has fallen.
    pub lean: f64,
    pub lean_target: f64,
    pub lean_force: f64,
    pub edge: f64,
    pub edge_actual: f64,
    pub angulation: f64,
    pub kappa_read: f64,
    pub hand: Vec3,
    pub air: f64,
    /// How much of the motion the pull model reads as a skid (0…1).
    pub skid: f64,
    pub fallen: bool,
    pub height: f64,
}

/// What the brain sets: per leg [left, right] the hip and the trunk's
/// frame in the boot's frame, the preload, and the stiffness and damping
/// along the leg.
#[derive(Clone, Copy, Debug)]
pub struct LegTargets {
    pub hip: [Vec3; 2],
    pub rot: [Mat3; 2],
    pub preload: [f64; 2],
    pub kz: f64,
    pub cz: f64,
    /// Skis first: the trunk's roll (rad, + left) about its heading from
    /// the snow's normal, held by a roll spring-damper (N·m/rad, N·m·s/rad)
    /// limited to `roll_limit` (N·m); the gains 0 when not held.
    pub trunk_roll: f64,
    pub normal: Vec3,
    pub roll_k: f64,
    pub roll_c: f64,
    pub roll_limit: f64,
}

impl Rider {
    pub fn new(geom: RiderGeom, r_sc: f64) -> Self {
        Self {
            geom,
            r_sc,
            edge_full: 70f64.to_radians(),
            alpha_max: 28f64.to_radians(),
            alpha_margin: 8f64.to_radians(),
            edge_rate: 400f64.to_radians(),
            omega: 4.0,
            zeta: 1.0,
            lean_rate_max: 60f64.to_radians(),
            lean_acc_max: 300f64.to_radians(),
            predict: 0.12,
            skis_first: true,
            hand_max: 0.0,
            hand_k: 6000.0,
            hand_c: 900.0,
            roll_k: 2.0e4,
            roll_c: 1500.0,
            roll_limit: 1200.0,
            t: 0.0,
            edge_cmd: 0.0,
            lean_ref: 0.0,
            lean_ref_rate: 0.0,
            lean_body: 0.0,
            lean_rate_lp: 0.0,
            f_lp: Vec3::ZERO,
            kappa: 1.0,
            mode: RiderMode::Absorb,
            z_cmd: 0.79,
            tuck_at: f64::NEG_INFINITY,
            extend_until: f64::NEG_INFINITY,
            absorb_until: f64::NEG_INFINITY,
            unweight_from: f64::NEG_INFINITY,
            latch: [Latch::Off; 2],
            rel_yaw: [0.0; 2],
            hips_prev: None,
            air_t: 0.0,
            fall_t: 0.0,
            started: false,
            lean: 0.0,
            lean_target: 0.0,
            lean_force: 0.0,
            edge: 0.0,
            edge_actual: 0.0,
            angulation: 0.0,
            kappa_read: 1.0,
            hand: Vec3::ZERO,
            air: 0.0,
            skid: 0.0,
            fallen: false,
            height: 0.0,
        }
    }

    pub fn mode(&self) -> RiderMode {
        self.mode
    }

    /// The modes' leg (hip to ankle, m), stiffness
    /// and damping along it, the hip's place fore and aft of the ankle and
    /// the trunk's pitch forward (rad).
    fn mode_shape(m: RiderMode) -> (f64, f64, f64, f64) {
        match m {
            RiderMode::Absorb => (0.79, 6.0e3, 1.0e3, 0.0),
            RiderMode::Stiff => (0.85, 2.5e4, 2.0e3, -0.1),
            RiderMode::Tuck => (0.50, 6.0e3, 1.0e3, 0.55),
            RiderMode::Extend => (0.87, 3.0e4, 0.0, -0.15),
        }
    }

    /// The brain's model of the snow's force across the skis per unit mass
    /// (m/s², toward +l for a positive edge) at edge `edge`, for the motion
    /// `mo`: a carve along the skis turns at v²/(R_sc cos θ)·κ, engaging
    /// over the first 12°, its force that less gravity across; a skid
    /// across them brakes at g·(0.07 + 1.25 sin θ) on the trailing edge
    /// (catalogue 3.36: 0.41/0.66/0.96 g at 15/30/45°) and at base friction
    /// on the leading one, which catches. Monotone in the edge.
    fn pull(&self, edge: f64, mo: &Motion, kappa: f64) -> f64 {
        let a = edge.abs().min(80f64.to_radians());
        let ramp = smoothstep(a, 0.0, 12f64.to_radians());
        let carve = edge.signum() * kappa * mo.along * mo.along / (self.r_sc * det::cos(a)) * ramp - mo.gl;
        let sgn = -det::tanh(mo.across / 0.3);
        let trail = smoothstep(edge * sgn.signum(), 0.0, 2f64.to_radians());
        let skid = sgn * mo.gn * (0.07 + 1.25 * det::sin(a) * trail);
        (1.0 - mo.skid) * carve + mo.skid * skid
    }

    /// The edge whose pull is `need` (m/s²): bisection on the monotone
    /// model, within ±75°.
    fn edge_for(&self, need: f64, mo: &Motion) -> f64 {
        let top = 75f64.to_radians();
        let (mut lo, mut hi) = (-top, top);
        for _ in 0..40 {
            let m = 0.5 * (lo + hi);
            if self.pull(m, mo, self.kappa) < need {
                lo = m;
            } else {
                hi = m;
            }
        }
        0.5 * (lo + hi)
    }

    /// Geometry of a configuration in the outside boot's frame, origin at
    /// its ankle: the hips for the outside leg's hip `t_out`, the trunk's
    /// frame `rel` and the ankles' separation `d` (inside − outside), and
    /// the centre of mass of the whole skier (trunk, boots at the ankles,
    /// the rest at the base) relative to the support `sup`.
    fn com_in_boot(&self, t_out: Vec3, rel: &Mat3, h: Vec3, sup: Vec3, m_tot: f64) -> Vec3 {
        let g = &self.geom;
        let mid = t_out + h * 0.5;
        let hip_mid = (g.hip[0] + g.hip[1]) * 0.5;
        let com_t = mid - rel.mul_vec(hip_mid);
        let m_rest = (m_tot - g.trunk_mass).max(0.0);
        (com_t * g.trunk_mass + (sup + Vec3::new(0.0, 0.0, 0.12)) * m_rest) * (1.0 / m_tot) - sup
    }

    /// The hips for a configuration, each relative to its ankle in its
    /// boot's frame: angulation `alpha`, the outside leg's length `l_o`
    /// (hip to ankle), the centre of mass `x_c` ahead of the support, the
    /// trunk's frame in each boot's `rel`, the ankles' separation `d_b`
    /// (inside − outside, in the outside boot's frame), the outside ski's
    /// share and edge. The across-boot offset of the outside hip (the
    /// knees) is solved for the angulation, its fore-aft for the centre of
    /// mass, both within the leg's length: angulating, the hips sink. The
    /// inside hip follows from the hip line, its leg no longer than the
    /// skeleton allows.
    #[allow(clippy::too_many_arguments)]
    pub fn solve_hips(&self, io: usize, alpha: f64, l_o: f64, x_c: f64, rel: &[Mat3; 2], d_b: Vec3, share_o: f64, edge_o: f64, m: f64) -> [Vec3; 2] {
        let g = &self.geom;
        let ii = 1 - io;
        let hip_line = rel[io].mul_vec(g.hip[ii] - g.hip[io]);
        let ank_to_sup = Vec3::new(0.0, g.half_width * (edge_o / 3f64.to_radians()).clamp(-1.0, 1.0), -g.ankle_height);
        let sup_b = ank_to_sup * share_o + (d_b + ank_to_sup) * (1.0 - share_o);
        let l_o = l_o.min(LEG_MAX);
        // The knees' reach across the boot at this bend.
        let y_max = 0.12 + 0.40 * det::sin(self.knee_bend(l_o).min(std::f64::consts::FRAC_PI_2));
        let along = |x: f64, y: f64| (l_o * l_o - x * x - y * y).max(0.09).sqrt();
        let mut t_out = Vec3::new(-0.11, 0.0, along(-0.11, 0.0));
        for _ in 0..4 {
            let c0 = self.com_in_boot(t_out, &rel[io], hip_line, sup_b, m);
            // In the boot's frame the angulation leans the centre of mass
            // from the boot's z toward −y by α (θ > 0).
            let want_y = -det::tan(alpha) * c0.z;
            t_out.y = (t_out.y + (want_y - c0.y) * m / g.trunk_mass).clamp(-y_max, y_max);
            t_out.x = (t_out.x + (x_c - c0.x) * m / g.trunk_mass).clamp(-0.35, 0.2);
            t_out.z = along(t_out.x, t_out.y);
        }
        let mut t_in = t_out + hip_line - d_b;
        t_in.z = t_in.z.max(0.30);
        let l_in = t_in.norm();
        if l_in > LEG_MAX {
            let (x, y) = (t_in.x, t_in.y);
            t_in.z = (LEG_MAX * LEG_MAX - x * x - y * y).max(0.09).sqrt();
        }
        let mut out = [Vec3::ZERO; 2];
        out[io] = t_out;
        out[ii] = rel[ii].mul(&rel[io].transpose()).mul_vec(t_in);
        out
    }

    /// The knee's bend (rad) for a hip–ankle distance `d` (m).
    pub fn knee_bend(&self, d: f64) -> f64 {
        let g = &self.geom;
        let c = ((g.thigh * g.thigh + g.shank * g.shank - d * d) / (2.0 * g.thigh * g.shank)).clamp(-1.0, 1.0);
        std::f64::consts::PI - det::acos(c)
    }

    /// The trunk's frame in a boot's frame for angulation `alpha`, the
    /// boot turned `yaw` against the trunk, and the trunk pitched forward.
    pub fn trunk_in_boot(alpha: f64, yaw: f64, pitch: f64) -> Mat3 {
        rz(-yaw).mul(&rx((0.5 * alpha).clamp(-0.45, 0.45))).mul(&ry(pitch))
    }

    /// Set the legs for the next step `h` (s).
    pub fn control(&mut self, h: f64, inp: &RiderInput, s: &RiderSense) -> LegTargets {
        let g = self.geom;
        let t = self.t;
        self.t += h;
        let n = unit(s.normal);
        let gn = (-s.gravity.dot(n)).max(0.1);
        let m = s.mass;
        // The direction of travel: the centre of mass's velocity in the
        // snow plane, blending into the trunk's heading when slow.
        let vt = s.com_v - n * s.com_v.dot(n);
        let speed = vt.norm();
        let hx = s.trunk.r.col(0);
        let hx = unit(hx - n * hx.dot(n));
        let wv = smoothstep(speed, 0.3, 1.5);
        let tv = unit(vt * (wv / speed.max(1e-9)) + hx * (1.0 - wv));
        let lv = n.cross(tv);
        // The skis' frame: their mean heading in the snow plane. Lean and
        // edges are read across it, so a skid and a hockey stop balance as
        // a carve does.
        let bxs = s.boots[0].r.col(0) + s.boots[1].r.col(0);
        let ts = unit(bxs - n * bxs.dot(n));
        let ls = n.cross(ts);
        let g_l = s.gravity.dot(ls);
        let (along, across) = (vt.dot(ts), vt.dot(ls));
        let slip = det::atan2(across.abs(), along.abs());
        let mo = Motion { along, across, gn, gl: g_l, skid: smoothstep(slip, 6f64.to_radians(), 20f64.to_radians()) * smoothstep(speed, 0.5, 2.0) };
        // The snow's force, low-passed (the legs' own pushes ride on it).
        let a_f = h / (0.05 + h);
        self.f_lp = if self.started { self.f_lp + (s.snow_force - self.f_lp) * a_f } else { s.snow_force };
        self.started = true;
        let load = s.load[0] + s.load[1];
        self.air_t = if load < 0.05 * m * gn { self.air_t + h } else { 0.0 };
        let air = self.air_t > 0.04;
        // The skis' edges: each boot's roll about the travel from the
        // normal (+: onto the left edges).
        let edges: Vec<f64> = s.boots.iter().map(|b| det::atan2(b.r.col(2).dot(ls), b.r.col(2).dot(n))).collect();
        let edge_act = 0.5 * (edges[0] + edges[1]);
        // Which ski is outside: the right one in a left turn.
        let side = if self.edge_cmd.abs() > 2f64.to_radians() { self.edge_cmd.signum() } else if edge_act.abs() > 2f64.to_radians() { edge_act.signum() } else { 1.0 };
        let (io, ii) = if side >= 0.0 { (1, 0) } else { (0, 1) };
        let share_o = 0.5 + 0.15 * (self.edge_cmd.abs() / 40f64.to_radians()).min(1.0);
        // The support: each ski's running edge under its boot (the down
        // edge, blending through flat), weighted by the share asked for.
        let mut sup = Vec3::ZERO;
        let mut sup_v = Vec3::ZERO;
        let mut ankle = [Vec3::ZERO; 2];
        for k in 0..2 {
            let b = &s.boots[k];
            let ey = g.half_width * det::tanh(edges[k] / 6f64.to_radians());
            let r_ank = b.r.mul_vec(self.ankle_local());
            let r = b.r.mul_vec(self.ankle_local() + Vec3::new(0.0, ey, -g.ankle_height));
            let w = if k == io { share_o } else { 1.0 - share_o };
            sup += (b.x + r) * w;
            sup_v += (b.v + b.w.cross(r)) * w;
            ankle[k] = b.x + r_ank;
        }
        let u = s.com - sup;
        let uv = s.com_v - sup_v;
        let (ul, un) = (u.dot(ls), u.dot(n));
        let hc = (ul * ul + un * un).sqrt().max(0.2);
        let lean = det::atan2(ul, un);
        let lean_rate_raw = (uv.dot(ls) * un - uv.dot(n) * ul) / (hc * hc);
        self.lean_rate_lp += (lean_rate_raw - self.lean_rate_lp) * (h / (0.03 + h));
        let lean_rate = self.lean_rate_lp;
        self.height = un;
        let lean_f = det::atan2(self.f_lp.dot(ls), self.f_lp.dot(n));
        // κ: the turn's measured pull over the model's, slowly.
        if !air && edge_act.abs() > 15f64.to_radians() && speed > 4.0 && mo.skid < 0.2 {
            let a_meas = self.f_lp.dot(ls) / m + g_l;
            let a_mod = self.pull(edge_act, &Motion { skid: 0.0, gl: 0.0, ..mo }, 1.0);
            if a_mod.abs() > 0.5 {
                let k = (a_meas / a_mod).clamp(0.5, 1.6);
                self.kappa += (k - self.kappa) * h / 0.5;
            }
        }
        // Fallen: the trunk low over the support or far off the force's
        // line for a while. The brain then lets go.
        let up = s.trunk.r.col(2).dot(n);
        let bad = !air && (hc < 0.45 || (lean - lean_f).abs() > 50f64.to_radians() || up < 0.2);
        self.fall_t = if bad { self.fall_t + h } else { 0.0 };
        if self.fall_t > 0.3 {
            self.fallen = true;
        }
        // The leg mode from the right stick; a flick from tuck to up jumps.
        if inp.legs < -0.5 {
            self.tuck_at = t;
        }
        let want = if inp.legs > 0.5 { RiderMode::Stiff } else if inp.legs < -0.5 { RiderMode::Tuck } else { RiderMode::Absorb };
        if want == RiderMode::Stiff && !matches!(self.mode, RiderMode::Stiff | RiderMode::Extend) && t >= self.absorb_until && t - self.tuck_at < 0.35 && !air {
            self.extend_until = t + 0.3;
            self.absorb_until = t + 0.9;
        }
        self.mode = if t < self.extend_until {
            RiderMode::Extend
        } else if t < self.absorb_until {
            RiderMode::Absorb
        } else {
            want
        };
        let (z_mode, kz, cz, pitch) = Self::mode_shape(self.mode);
        let zr = if self.mode == RiderMode::Extend { 1e3 } else { 1.5 };
        self.z_cmd += (z_mode - self.z_cmd).clamp(-zr * h, zr * h);
        // The triggers: latched on pull. Forward pressure while carving the
        // other way (edged, loaded, turning), rotation otherwise.
        let trig = [inp.rot_left, inp.rot_right];
        let mut rot_common = 0.0;
        let mut press = 0.0;
        for k in 0..2 {
            let dir = if k == 0 { 1.0 } else { -1.0 };
            if trig[k] < 0.05 {
                self.latch[k] = Latch::Off;
            } else if self.latch[k] == Latch::Off {
                let carving_other = edge_act * dir < -12f64.to_radians() && load > 0.5 * m * gn && speed > 3.0;
                self.latch[k] = if carving_other { Latch::Press } else { Latch::Rotate };
                if self.latch[k] == Latch::Rotate && !air {
                    self.unweight_from = t;
                }
            }
            match self.latch[k] {
                Latch::Rotate => rot_common += dir * trig[k],
                Latch::Press => press = f64::max(press, trig[k]),
                Latch::Off => {}
            }
        }
        let splay = if self.latch == [Latch::Rotate; 2] { trig[0].min(trig[1]) } else { 0.0 };
        let rot_common = rot_common * 90f64.to_radians();
        let splay = splay * 25f64.to_radians();
        // The edge asked for, within what the body can balance at the
        // speed (catalogue 7.22): θ − φ*(θ) ≤ α_max.
        let lean_for = |me: &Self, e: f64| det::atan2(me.pull(e, &mo, me.kappa), gn);
        let mut ask = inp.turn.clamp(-1.0, 1.0) * self.edge_full;
        let a_ask = self.alpha_max - self.alpha_margin;
        if (ask - lean_for(self, ask)).abs() > a_ask {
            let (mut lo, mut hi) = (0.0, ask);
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                if (mid - lean_for(self, mid)).abs() > a_ask {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            ask = lo;
        }
        let lean_target = lean_for(self, ask);
        // The reference: toward the target at a rate that can stop in time.
        let gap = lean_target - self.lean_ref;
        let stop = (2.0 * self.lean_acc_max * gap.abs()).sqrt();
        let want_rate = (gap.signum() * stop).clamp(-self.lean_rate_max, self.lean_rate_max);
        let ar = self.lean_acc_max * h;
        self.lean_ref_rate += (want_rate - self.lean_ref_rate).clamp(-ar, ar);
        self.lean_ref += self.lean_ref_rate * h;
        // Balance by steering: the pendulum over the support,
        // h·φ̈ = g sin φ − f cos φ with f the snow's force across per unit
        // mass, asked to close on the target lean at ω with damping ζ; the
        // edge is the one the pull model gives that force.
        let mut edge_cmd = if air {
            self.edge_cmd
        } else if self.skis_first {
            inp.turn.clamp(-1.0, 1.0) * self.edge_full
        } else {
            // What holds the torso up is the snow's force across, the
            // centripetal force of the turn: the lean accelerates as
            // h·φ̈ = f_n sin φ − f_l cos φ with the measured force per unit
            // mass. Read the lean `predict` ahead on it.
            let (f_l, f_n) = (self.f_lp.dot(ls) / m, self.f_lp.dot(n) / m);
            let acc = (f_n * det::sin(lean) - f_l * det::cos(lean)) / hc;
            let tp = self.predict;
            let lean_p = lean + lean_rate * tp + 0.5 * acc * tp * tp;
            let rate_p = lean_rate + acc * tp;
            let ref_p = self.lean_ref + self.lean_ref_rate * tp;
            let lc = lean_p.clamp(-1.4, 1.4);
            let f_des = gn * det::tan(lc) + hc * (self.omega * self.omega * (lean_p - ref_p) + 2.0 * self.zeta * self.omega * (rate_p - self.lean_ref_rate)) / det::cos(lc);
            let bal = self.edge_for(f_des, &mo);
            // Slow: the two skis' base carries the balance; the edge is
            // what the stick asks.
            let wv = smoothstep(speed, 3.0, 6.0);
            // Skidding with the stick on the leading edges: the brain obeys,
            // and the edge catches (controls.md, order 4).
            let leading = mo.skid > 0.5 && ask * across > 0.0 && ask.abs() > 3f64.to_radians();
            if leading { ask } else { wv * bal + (1.0 - wv) * ask }
        };
        if self.fallen {
            edge_cmd = edge_act;
        }
        // The edge within the body's angulation of the lean it holds: the
        // force's line when the hand holds it there.
        if !air {
            self.lean_body += (lean_f - self.lean_body) * (h / (0.1 + h));
        }
        let lean_hold = if self.skis_first && !air { self.lean_body } else { lean };
        let edge_cmd = edge_cmd.clamp(lean_hold - self.alpha_max, lean_hold + self.alpha_max).clamp(-75f64.to_radians(), 75f64.to_radians());
        let er = self.edge_rate * h;
        self.edge_cmd += (edge_cmd - self.edge_cmd).clamp(-er, er);
        // The posture's lean: at speed the measured one, so the edge is the
        // actuator and steering balances; slow, the target, so the legs
        // hold the centre of mass over the two skis' base.
        let wl = if air { 1.0 } else { smoothstep(speed, 2.0, 5.0) };
        let alpha = if self.skis_first && !air { self.edge_cmd - self.lean_body } else { self.edge_cmd - (wl * lean + (1.0 - wl) * self.lean_ref) };
        // The trunk in the outside boot's frame: rolled back toward upright
        // by half the angulation (the hips), turned against the skis by the
        // asked rotation, pitched by the mode.
        let b_o = &s.boots[io];
        let r_o = b_o.r;
        let bx = r_o.col(0);
        let bxh = unit(bx - n * bx.dot(n));
        let ski_yaw = |b: &BodyState<f64>| {
            let x = b.r.col(0);
            det::atan2(x.dot(lv), x.dot(tv))
        };
        let trunk_yaw = det::atan2(hx.dot(lv), hx.dot(tv));
        let trunk_yaw_want = -0.15 * self.edge_cmd + 0.5 * rot_common;
        let mut rel_rot = [Mat3::identity(); 2];
        let fore_air = if air { inp.fore.clamp(-1.0, 1.0) } else { 0.0 };
        let pitch = pitch + 0.25 * fore_air;
        // With no trigger the legs hold the trunk's yaw on the boots (a
        // little counter-rotation, facing out of the turn): body and skis
        // turn together and the snow alone sets their heading. A trigger
        // turns the skis against the travel.
        let trig_on = smoothstep(trig[0].max(trig[1]), 0.0, 0.15);
        let counter = 0.15 * self.edge_cmd;
        for k in 0..2 {
            let splay_k = if k == 0 { -splay } else { splay };
            let want = rot_common + splay_k;
            let act = ski_yaw(&s.boots[k]) - trunk_yaw;
            let rel = if self.fallen {
                act
            } else {
                let steer = (want - trunk_yaw + 0.3 * (trunk_yaw - trunk_yaw_want)).clamp(-70f64.to_radians(), 70f64.to_radians());
                let yr = 6.0 * h;
                let slewed = self.rel_yaw[k] + (steer - self.rel_yaw[k]).clamp(-yr, yr);
                let held = self.rel_yaw[k] + (counter - self.rel_yaw[k]).clamp(-yr, yr);
                trig_on * slewed + (1.0 - trig_on) * held
            };
            self.rel_yaw[k] = rel;
            rel_rot[k] = Self::trunk_in_boot(alpha, rel, pitch);
        }
        // The stance: the inside ski toward the turn's centre, wider with
        // the edge (shins parallel), leading a little; along the normal
        // the skis lie where the snow has them.
        let w = 0.22 + 0.12 * det::sin(self.edge_cmd.abs());
        let lead = 0.06 * (self.edge_cmd.abs() / 60f64.to_radians()).min(1.0);
        let sy = n.cross(bxh);
        let left_of_out = if io == 1 { 1.0 } else { -1.0 };
        let d_act = ankle[ii] - ankle[io];
        let d_des = bxh * lead + sy * (left_of_out * w) + n * d_act.dot(n);
        let d_b = r_o.tmul_vec(d_des);
        // Fore and aft: the centre of mass over the support, leaning with
        // the snow force along the ski, forward with pressure.
        let f_t = self.f_lp.dot(bxh);
        let f_n = self.f_lp.dot(n).max(1.0);
        let x_c = (0.03 + 0.07 * press + hc * (f_t / f_n).clamp(-0.4, 0.4) + 0.08 * fore_air).clamp(-0.25, 0.25);
        let unweight = t - self.unweight_from < 0.15;
        let z_o = self.z_cmd - if unweight { 0.07 } else { 0.0 };
        let mut hips = self.solve_hips(io, alpha, z_o, x_c, &rel_rot, d_b, share_o, edges[io], m);
        // The hips move at most 1 m/s against their boots (a jump's
        // extension aside): a target that drops faster pulls the trunk down
        // and unloads the skis.
        if let Some(prev) = self.hips_prev {
            let v = if self.mode == RiderMode::Extend { 5.0 } else { 1.0 } * h;
            for k in 0..2 {
                let d = hips[k] - prev[k];
                let dn = d.norm();
                if dn > v {
                    hips[k] = prev[k] + d * (v / dn);
                }
            }
        }
        self.hips_prev = Some(hips);
        // Preloads: each leg's share of the trunk's load along its boot, for
        // the turn the lean balances (g/cos φ), not the measured force: a
        // dip in load must not soften the legs, or they fold.
        let f_mag = g.trunk_mass * gn / det::cos(lean.clamp(-1.15, 1.15));
        let unload = if unweight && t - self.unweight_from < 0.09 { 0.25 } else { 1.0 };
        let pre = if air { 0.0 } else { f_mag * det::cos(alpha) * unload };
        let hold = self.skis_first && !air && !self.fallen;
        let (rk, rc, rl) = if hold { (self.roll_k, self.roll_c, self.roll_limit) } else { (0.0, 0.0, 0.0) };
        let trunk_roll = self.edge_cmd - (0.5 * alpha).clamp(-0.45, 0.45);
        let mut out = LegTargets { hip: [Vec3::ZERO; 2], rot: [Mat3::identity(); 2], preload: [0.0; 2], kz, cz, trunk_roll, normal: n, roll_k: rk, roll_c: rc, roll_limit: rl };
        out.hip = hips;
        out.rot = rel_rot;
        out.preload[io] = pre * share_o;
        out.preload[ii] = pre * (1.0 - share_o);
        if self.fallen {
            out.preload = [0.3 * out.preload[0], 0.3 * out.preload[1]];
        }
        // The balance hand: a roll torque on the trunk about the travel,
        // pushing the centre of mass toward the snow force's line (a
        // positive torque about the travel rolls the body to the right).
        self.hand = if self.hand_max > 0.0 && !air && !self.fallen {
            let tq = self.hand_k * (lean - lean_f) + self.hand_c * lean_rate;
            tv * tq.clamp(-self.hand_max, self.hand_max)
        } else {
            Vec3::ZERO
        };
        self.skid = mo.skid;
        (self.lean, self.lean_target, self.lean_force, self.edge, self.edge_actual, self.angulation, self.kappa_read, self.air) = (lean, lean_target, lean_f, self.edge_cmd, edge_act, alpha, self.kappa, self.air_t);
        out
    }

    /// The ankle in the boot's coordinates.
    pub fn ankle_local(&self) -> Vec3 {
        self.geom.ankle
    }
}
