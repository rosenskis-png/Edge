//! The driver of the two-ski platform (the user's picture; 0018). It turns
//! the player's intent into capped efforts: each foot's edge and pitch
//! (impedances toward a pose on the snow, capped at human size), each foot's
//! pressure (a goal force with slow stroke centring), the rotary effort
//! against the upper body, and where the balance hold points (the balance
//! lean from the motion, never from the snow's force: 0017 lesson 2).

use edge_core::math::{Mat3, Vec3, det};
use edge_core::skier::Leg;

use crate::platform::{Hold, Rotary};

/// The boot's centre (the ankle) above the ski's base (m).
pub const BASE_BELOW: f64 = 0.13;

/// What the player asks, each in −1…1 (left positive for edge and skid).
#[derive(Clone, Copy, Debug, Default)]
pub struct Input {
    /// The edge tried for, against the snow: + the left edges.
    pub edge: f64,
    /// The rotary effort: + turns the skis left.
    pub skid: f64,
    /// Pressure: + extended, − tucked; a quick − to + is a pop.
    pub press: f64,
    /// Fore–aft: + toward the tips.
    pub fore: f64,
}

/// What the driver reads (perfect state).
pub struct Sense {
    pub h: f64,
    pub v: Vec3,
    pub w: Vec3,
    /// The boots' mean velocity: the support's motion, where the balance
    /// direction is read (the platform's own tipping never feeds it).
    pub support_v: Vec3,
    /// The centre of mass (the platform's) and the skis' bases under the
    /// feet, mean (world).
    pub com: Vec3,
    pub support: Vec3,
    pub rot: Mat3,
    pub n: Vec3,
    /// Each leg's hip-to-ankle along the platform's z (m).
    pub stroke: [f64; 2],
    pub boot_rot: [Mat3; 2],
    pub columns: [u32; 2],
    /// The hold's torques at the last step (roll, pitch; N·m, uncapped).
    pub hold: [f64; 2],
    /// The mass the legs carry (kg).
    pub mass: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct DriverParams {
    pub max_edge: f64,
    pub tau_bal: f64,
    pub max_rotary: f64,
    pub max_fore: f64,
    pub l_mid: f64,
    pub l_range: f64,
    pub k_centre: f64,
    pub edge_rate: f64,
    pub tau_trim: f64,
    pub k_steer: f64,
    pub tau_steer: f64,
    pub max_shift: f64,
}

impl Default for DriverParams {
    fn default() -> Self {
        Self { max_edge: 60f64.to_radians(), tau_bal: 0.15, max_rotary: 60.0, max_fore: 0.10, l_mid: 0.80, l_range: 0.10, k_centre: 3000.0, edge_rate: 3.0, tau_trim: std::env::var("TRIM").map_or(1e9, |v| v.parse().unwrap()), max_shift: 0.15, k_steer: std::env::var("KSTEER").map_or(0.0, |v| v.parse().unwrap()), tau_steer: 0.2 }
    }
}

/// What the driver did, for the readout.
#[derive(Clone, Copy, Debug, Default)]
pub struct Readout {
    pub phi_bal: f64,
    pub phi_cmd: f64,
    pub edge: [f64; 2],
    pub goal: [f64; 2],
    pub contact: f64,
}

pub struct Brain {
    pub p: DriverParams,
    phi_bal: f64,
    phi: f64,
    trim: Vec3,
    v_prev: Option<Vec3>,
    acc: Vec3,
    centre_mean: f64,
    prev_press: f64,
    tucked: f64,
    pop: f64,
    pub out: Readout,
}

impl Default for Brain {
    fn default() -> Self {
        Self::new()
    }
}

impl Brain {
    pub fn new() -> Self {
        Self { p: DriverParams::default(), phi_bal: 0.0, phi: 0.0, trim: Vec3::ZERO, v_prev: None, acc: Vec3::ZERO, centre_mean: 0.0, prev_press: 0.0, tucked: 1.0, pop: 0.0, out: Readout::default() }
    }

    pub fn control(&mut self, s: &Sense, inp: &Input, legs: &mut [Leg], hold: &mut Hold, rotary: &mut Rotary) {
        let p = self.p;
        let g = 9.81;
        let n = s.n;
        let vt = s.v - n * s.v.dot(n);
        let speed = vt.norm();
        let xp = s.rot.col(0);
        let xs = xp - n * xp.dot(n);
        let xs = xs * (1.0 / xs.norm().max(1e-9));
        let t = if speed > 1.0 { vt * (1.0 / speed) } else { xs };
        // The balance direction from the motion: the specific force g + a
        // of the platform's own acceleration, low-passed (in a steady turn
        // atan(v·ω/g) across, in a glide the snow's normal along), never
        // the snow's force.
        let th = t - Vec3::Z * t.z;
        let th = th * (1.0 / th.norm().max(1e-9));
        let lat_h = Vec3::Z.cross(th);
        // Across: v·ω (the yaw rate, stiff to the skis); along: the
        // support's change of speed. Both low-passed.
        let sp = s.support_v.norm();
        let dsp = match self.v_prev {
            Some(v0) => (sp - v0.x) / s.h,
            None => 0.0,
        };
        self.v_prev = Some(Vec3::new(sp, 0.0, 0.0));
        let target = Vec3::new(dsp.clamp(-g, g), speed * s.w.z, 0.0);
        self.acc += (target - self.acc) * (s.h / (p.tau_bal + s.h));
        let a = th * self.acc.x + lat_h * self.acc.y;
        let a = if a.norm() > 1.2 * g { a * (1.2 * g / a.norm()) } else { a };
        let f = Vec3::Z * g + a;
        let up = if f.z > 0.3 * g { f * (1.0 / f.norm()) } else { Vec3::Z };
        self.phi_bal = det::atan2(up.dot(lat_h), up.z);
        hold.up = up;
        hold.roll_axis = th;
        hold.pitch_axis = lat_h;
        // Each foot's pose: the platform's heading laid on the snow, rolled
        // onto the edge asked for (expo response).
        let e = inp.edge.clamp(-1.0, 1.0);
        // Steer into the fall (0017 lesson 4): a platform leaning past what
        // the turn holds up gets more edge that way, so the turn tightens
        // and rights it; at a transition the old turn finishes first.
        // The lean: the support line (bases to centre of mass) against the
        // balance direction, about the travel (0017 lesson 1).
        let sl = s.com - s.support;
        let sl = sl * (1.0 / sl.norm().max(1e-9));
        let lean = det::asin(sl.cross(hold.up).dot(hold.roll_axis).clamp(-1.0, 1.0));
        let lean_rate = -s.w.dot(hold.roll_axis);
        let fix = p.k_steer * (lean + p.tau_steer * lean_rate);
        let want = (e.signum() * e.abs().powf(1.3) * p.max_edge + fix).clamp(-p.max_edge, p.max_edge);
        let slew = p.edge_rate * s.h;
        self.phi += (want - self.phi).clamp(-slew, slew);
        let phi = self.phi;
        let ys = n.cross(xs);
        let (c, sn) = (det::cos(phi), det::sin(phi));
        let foot = Mat3::from_cols(xs, ys * c - n * sn, n * c + ys * sn);
        let target_rot = s.rot.transpose().mul(&foot);
        // Pressure: the weight and the turn's share, with slow stroke
        // centring along the platform's z; a quick tuck-and-extend pops.
        let contact = ((s.columns[0] + s.columns[1]) as f64 / 30.0).clamp(0.0, 1.0);
        let w = s.mass * g / det::cos(self.phi_bal).max(0.4);
        let len = p.l_mid + p.l_range * inp.press.clamp(-1.0, 1.0);
        self.tucked = if inp.press < -0.5 { 0.0 } else { self.tucked + s.h };
        if inp.press > 0.5 && self.prev_press <= 0.5 && self.tucked < 0.3 && contact > 0.5 {
            self.pop = 0.15;
        }
        self.prev_press = inp.press;
        let pop = if self.pop > 0.0 {
            self.pop -= s.h;
            1.2 * s.mass * g
        } else {
            0.0
        };
        // More on the outside ski in a turn (leg 0 is the left ski).
        let bias = 0.2 * (self.phi_bal.abs() / 0.6).min(1.0);
        let lat = n.cross(t);
        // Stroke centring on the mean stroke; the legs' difference follows
        // the snow under the hips (the snow plane in the platform's frame).
        let mean = 0.5 * (s.stroke[0] + s.stroke[1]);
        self.centre_mean = (self.centre_mean + p.k_centre * (len - mean) * s.h * contact).clamp(-0.5 * s.mass * g, 0.5 * s.mass * g);
        let np = s.rot.tmul_vec(n);
        let up_p = s.rot.tmul_vec(hold.up);
        // Steer the support under the fall (0017 lesson 4), slowly: a hold
        // carrying a steady torque means the centre of mass is off the
        // support by about torque/weight, and the feet step that way.
        let mg = s.mass * g;
        let k_trim = s.h / (p.tau_trim * mg);
        self.trim.y = (self.trim.y + s.hold[0] * k_trim).clamp(-p.max_shift, p.max_shift);
        self.trim.x = (self.trim.x - s.hold[1] * k_trim).clamp(-p.max_shift, p.max_shift);
        let mut edges = [0.0; 2];
        for (k, leg) in legs.iter_mut().enumerate() {
            let zb = s.boot_rot[k].col(2);
            edges[k] = det::atan2(zb.dot(lat), zb.dot(n));
            let outside = (k == 0) == (self.phi_bal < 0.0);
            let share = 0.5 + if outside { bias } else { -bias };
            leg.preload = contact * w * share + self.centre_mean + pop * 0.5;
            let fx = inp.fore.clamp(-1.0, 1.0) * p.max_fore + self.trim.x;
            let yk = leg.hip.y;
            // The ski's base under the platform's centre (0017 lesson 1, a
            // geometric support): a rolled foot swings its base out from
            // under the ankle, so the ankle is placed the other way.
            let base = target_rot.mul_vec(Vec3::new(0.0, 0.0, -BASE_BELOW * std::env::var("BASEF").map_or(0.6, |v| v.parse().unwrap())));
            // The crossover: both legs' sideways actuators (capped) aim the
            // support at the balance line through the centre of mass, so the
            // legs tilt together (long and short) and the width stays
            // locked by the bar between the feet.
            let y_des = -(len + BASE_BELOW) * up_p.y / up_p.z.max(0.3);
            leg.target_pos = Vec3::new(fx, y_des - base.y + self.trim.y, -len - (np.x * fx + np.y * yk) / np.z.max(0.3));
            leg.target_rot = target_rot;
        }
        rotary.effort = inp.skid.clamp(-1.0, 1.0) * p.max_rotary;
        self.out = Readout { phi_bal: self.phi_bal, phi_cmd: phi, edge: edges, goal: [legs[0].preload, legs[1].preload], contact };
    }
}
