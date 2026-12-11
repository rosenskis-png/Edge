//! The game brain (0018): perfect state, no delay, bounded strength. It
//! turns the player's intent (an edge, a skid, a pressure) into the legs'
//! targets; it never sets a ski's angle and never pushes on anything but
//! through the legs.

use edge_core::math::{Mat3, Vec3, det};
use edge_core::skier::Leg;

/// What the player asks, each in −1…1 (left positive for edge and skid).
#[derive(Clone, Copy, Debug, Default)]
pub struct Input {
    /// The edge tried for: + rolls the skis onto their left edges.
    pub edge: f64,
    /// The skid tried for: + turns the tips left of the travel.
    pub skid: f64,
    /// Pressure: + heavy and extended, − light and tucked.
    pub press: f64,
    /// Snowplough (both triggers).
    pub plough: f64,
}

/// What the brain reads (perfect state).
pub struct Sense {
    pub h: f64,
    pub com: Vec3,
    pub com_v: Vec3,
    pub body_rot: Mat3,
    /// The snow's normal under the skier, the middle of the boots' soles
    /// and its velocity.
    pub n: Vec3,
    pub support: Vec3,
    pub support_v: Vec3,
    pub boot_rot: [Mat3; 2],
    /// Each boot's sole (world).
    pub feet: [Vec3; 2],
    /// Each ski's load from the snow (N), and its columns in contact.
    pub load: [f64; 2],
    pub columns: [u32; 2],
    /// The ski's sidecut radius (m).
    pub r_sc: f64,
    pub mass: f64,
}

/// The brain's gains and limits (game feel, 0018).
#[derive(Clone, Copy, Debug)]
pub struct BrainParams {
    pub max_edge: f64,
    pub max_angulation: f64,
    pub k_theta: f64,
    pub d_theta: f64,
    pub max_skid: f64,
    pub max_yaw: f64,
    pub yaw_rate: f64,
    pub lat_rate: f64,
    pub l_mid: f64,
    pub l_range: f64,
    pub k_stroke: f64,
    pub c_stroke: f64,
    pub plough: f64,
    pub half_stance: f64,
    pub k_shift: f64,
    pub d_shift: f64,
    pub max_shift: f64,
}

impl Default for BrainParams {
    fn default() -> Self {
        Self {
            max_edge: 60f64.to_radians(),
            max_angulation: 35f64.to_radians(),
            k_theta: 1.2,
            d_theta: 0.15,
            max_skid: 85f64.to_radians(),
            max_yaw: 40f64.to_radians(),
            yaw_rate: 5.0,
            lat_rate: 1.5,
            l_mid: 0.72,
            l_range: 0.14,
            k_stroke: 4.0e3,
            c_stroke: 900.0,
            plough: 22f64.to_radians(),
            half_stance: 0.11,
            k_shift: 1.0,
            d_shift: 0.15,
            max_shift: 0.2,
        }
    }
}

/// What the brain did, for the readout.
#[derive(Clone, Copy, Debug, Default)]
pub struct Readout {
    pub theta: f64,
    pub theta_eq: f64,
    pub phi_cmd: f64,
    pub phi: f64,
    pub edge: [f64; 2],
    pub angulation: f64,
    pub skid: f64,
    pub goal: [f64; 2],
    pub contact: f64,
}

pub struct Brain {
    pub p: BrainParams,
    yaw: [f64; 2],
    lat: [f64; 2],
    prev_press: (f64, f64),
    pop: f64,
    pub out: Readout,
}

fn wrap(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    a - t * ((a + 0.5 * t) / t).floor()
}

impl Brain {
    pub fn new() -> Self {
        Self { p: BrainParams::default(), yaw: [0.0; 2], lat: [f64::NAN; 2], prev_press: (0.0, 0.0), pop: 0.0, out: Readout::default() }
    }

    pub fn control(&mut self, s: &Sense, inp: &Input, legs: &mut [Leg]) {
        let p = self.p;
        let g = 9.81;
        let n = s.n;
        let vt = s.com_v - n * s.com_v.dot(n);
        let speed = vt.norm();
        let bx = s.body_rot.col(0);
        let bxt = bx - n * bx.dot(n);
        let t = if speed > 1.0 { vt * (1.0 / speed) } else { bxt * (1.0 / bxt.norm().max(1e-9)) };
        let lat = n.cross(t);
        // Lean: the centre of mass from the middle of the soles (geometric,
        // 0017 lesson 1), about the travel, from the snow's normal.
        let r = s.com - s.support;
        let theta = det::atan2(r.dot(lat), r.dot(n));
        let rr = r.dot(n).max(0.2);
        let theta_dot = (s.com_v - s.support_v).dot(lat) / rr;
        // The edge asked for, with an expo response.
        let e = inp.edge.clamp(-1.0, 1.0);
        let phi_cmd = e.signum() * e.abs().powf(1.4) * p.max_edge;
        // The balanced lean, from the motion (0017 lesson 2): the snow's
        // force points from the soles through the centre of mass, along
        // a − g; a is the turn the asked edge carves (Howe's R_sc·cos φ, no
        // more than the grip cap's 0.75 g), and on a traverse gravity has a
        // share across the skis too.
        let rad = (s.r_sc * det::cos(phi_cmd)).max(3.0);
        let a_lat = phi_cmd.signum() * (speed * speed / rad).min(0.75 * g) * (phi_cmd.abs() / 0.05).min(1.0);
        let up = Vec3::new(0.0, 0.0, g);
        let theta_eq = det::atan2(a_lat + up.dot(lat), up.dot(n));
        // Steer into the fall, like a bicycle, once there is speed to turn.
        let fade = ((speed - 3.0) / 5.0).clamp(0.0, 1.0);
        let phi = (phi_cmd + fade * (p.k_theta * (theta - theta_eq) + p.d_theta * theta_dot)).clamp(-p.max_edge - 0.2, p.max_edge + 0.2);
        // Angulation: the boots' roll against the trunk, from the edge and
        // the balanced lean, never the measured lean (0017 lesson 3).
        let ang = (phi - theta_eq).clamp(-p.max_angulation, p.max_angulation);
        // The feet go under the centre of mass: where the line from it along
        // a − g meets the snow, against the middle of the soles.
        let off = r.dot(lat) - r.dot(n) * det::tan(theta_eq);
        let off_rate = (s.com_v - s.support_v).dot(lat);
        let shift = (p.k_shift * off + p.d_shift * off_rate).clamp(-p.max_shift, p.max_shift);
        // Contact, from geometry (the snow's load is the legs' own push).
        let w = s.mass * g;
        let contact = ((s.columns[0] + s.columns[1]) as f64 / 40.0).clamp(0.0, 1.0);
        let turn = (1.0 / det::cos(theta_eq.clamp(-1.2, 1.2))).min(2.5);
        let total = contact * w * n.z.max(0.3) * turn;
        // A pop: a flick from light to heavy.
        let (pp, pt) = self.prev_press;
        let pt = if inp.press < -0.5 { 0.0 } else { pt + s.h };
        if inp.press > 0.6 && pp <= 0.6 && pt < 0.25 && contact > 0.5 {
            self.pop = 0.16;
        }
        self.prev_press = (inp.press, pt);
        let (total, len) = if self.pop > 0.0 {
            self.pop -= s.h;
            (2.5 * w, 0.86)
        } else {
            (total, p.l_mid + p.l_range * inp.press.clamp(-1.0, 1.0))
        };
        // The split, by statics (the lever rule where that line meets the
        // support), with a lean on the outside ski in a turn.
        let side = |k: usize| (s.feet[k] - s.support).dot(lat);
        let (s0, s1) = (side(0), side(1));
        let lever = if (s0 - s1).abs() > 0.05 { ((off - s1) / (s0 - s1)).clamp(0.0, 1.0) } else { 0.5 };
        let bias = 0.2 * (theta_eq.abs() / 0.6).clamp(0.0, 1.0) * if (s0 < s1) == (a_lat >= 0.0) { 1.0 } else { -1.0 };
        let share0 = (lever + if a_lat.abs() > 0.5 { bias } else { 0.0 }).clamp(0.05, 0.95);
        // The rotary: the boots' heading against the trunk's.
        let beta = inp.skid.clamp(-1.0, 1.0) * p.max_skid;
        let body_h = det::atan2(bxt.dot(lat), bxt.dot(t));
        // The shift in the trunk's frame (its lateral axis).
        let shb = s.body_rot.tmul_vec(lat * shift);
        let mut edges = [0.0; 2];
        for (k, leg) in legs.iter_mut().enumerate() {
            let zb = s.boot_rot[k].col(2);
            edges[k] = det::atan2(zb.dot(lat), zb.dot(n));
            let sgn = if k == 0 { 1.0 } else { -1.0 };
            let ty = sgn * (p.half_stance - leg.hip.y.abs()) + shb.y;
            let ty0 = if self.lat[k].is_nan() { ty } else { self.lat[k] };
            let ty = ty0 + (ty - ty0).clamp(-p.lat_rate * s.h, p.lat_rate * s.h);
            self.lat[k] = ty;
            leg.target_pos = Vec3::new(0.0, ty, -len);
            leg.preload = total * if k == 0 { share0 } else { 1.0 - share0 };
            let splay = inp.plough.clamp(0.0, 1.0) * p.plough * sgn;
            let want = if inp.skid.abs() > 0.05 || speed < 2.0 {
                if speed < 2.0 { beta } else { wrap(beta - body_h) }
            } else {
                0.0
            } + splay;
            let want = want.clamp(-p.max_yaw - p.plough, p.max_yaw + p.plough);
            self.yaw[k] += (want - self.yaw[k]).clamp(-p.yaw_rate * s.h, p.yaw_rate * s.h);
            // Boot in trunk: heading, then roll (+ about x rolls it right, so
            // a left edge is −).
            leg.target_rot = Mat3::exp_rot(Vec3::new(0.0, 0.0, self.yaw[k])).mul(&Mat3::exp_rot(Vec3::new(-ang, 0.0, 0.0)));
        }
        self.out = Readout { theta, theta_eq, phi_cmd, phi, edge: edges, angulation: ang, skid: shift, goal: [legs[0].preload, legs[1].preload], contact };
    }
}

impl Default for Brain {
    fn default() -> Self {
        Self::new()
    }
}
