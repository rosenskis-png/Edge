//! The rider's nervous system, version 1 (decision 0013).
//!
//! The player is the conscious skier; this is the trained one (README
//! Principle 3). It reads only [`Senses`], delayed by a reflex time, and
//! acts only by setting the legs' targets ([`LegTarget`]): never a force
//! on the snow, never a ski state.
//!
//! **Balance.** The rider holds its body line along the force it feels
//! through its feet (gravity and the turn together, the specific force),
//! and keeps both feet on the snow. In the frame where the trunk is
//! upright along that force, it places the ankles on a line parallel to
//! the snow under them: the inside leg shortens as the body inclines, so
//! the snow itself turns the trunk to the commanded lean. Fore and aft the
//! skis lie along the snow and the trunk stays along the felt force.
//!
//! **Player commands** (README "Controls"), each in −1…1:
//! - `tip`: tip the feet and knees (angulation, the boots' roll against
//!   the body line), with a small lean of the body line into the new turn,
//!   so crossing into a turn is the commanded imbalance it should be;
//! - `fore_aft`: the ankles forward of or behind the body line;
//! - `flex`: crouch (−) or extend (+); a quick extension pops, as fast as
//!   the legs' strength allows;
//! - `rotary`: the feet turned against the trunk (hip rotation).
//!
//! The edge angle is never a target: it is the body's lean plus its
//! angulation, as the snow and the turn let them be.

use std::collections::VecDeque;

use edge_core::math::{Mat3, Vec3, det};
use edge_core::skier::{LegTarget, Senses};

/// Player commands, each in −1…1 (README "Controls").
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Commands {
    pub tip: f64,
    pub fore_aft: f64,
    pub flex: f64,
    pub rotary: f64,
}

/// The rider's capability and posture (decision 0013; values and sources
/// in docs/constants.md).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RiderParams {
    /// Reflex delay (s) on every sense.
    pub delay: f64,
    /// Time constant (s) the felt foot force is smoothed over.
    pub feel_tau: f64,
    /// Time constant (s) of voluntary movements following the commands.
    pub move_tau: f64,
    /// Hip–ankle distance (m) in the neutral stance, and its range down
    /// (crouch) and up (extend) under `flex`.
    pub leg: f64,
    pub crouch: f64,
    pub extend: f64,
    /// Ankle spacing across the stance (m).
    pub stance: f64,
    /// Hip points: below the trunk's centre of mass, half their spacing (m).
    pub hip_below: f64,
    pub hip_half: f64,
    /// Largest angulation (rad) under `tip`, and lean into the turn (rad).
    pub angulation: f64,
    pub lean: f64,
    /// Largest ankle shift fore and aft (m) under `fore_aft`.
    pub fore_aft: f64,
    /// Largest foot rotation against the trunk (rad) under `rotary`.
    pub rotary: f64,
    /// Below this share of body weight felt through the feet the rider is
    /// airborne and holds its posture.
    pub air: f64,
    /// Time constant (s) the wanted body line follows the felt force with.
    pub line_tau: f64,
    /// Deep-snow prototype, absorption reflex: the legs shorten by this
    /// much (m) per body weight felt above one (and lengthen below it),
    /// within the flex range, following over `absorb_tau` (s). 0: off.
    pub absorb: f64,
    pub absorb_tau: f64,
    /// Scale on the felt sideways acceleration in the body line (1).
    pub lat_gain: f64,
    /// Where the boots' roll is set from: 0, the trunk (the edge angle is
    /// the body line's lean plus the angulation, so leaning edges the
    /// skis); 1, the snow (the edge angle is `tip`·`edge_max` from the
    /// felt snow normal, the legs angulating against the lean).
    pub edge_from_snow: f64,
    /// Largest edge angle (rad) under `tip` when the edge is set from the
    /// snow.
    pub edge_max: f64,
    /// Share of the extension range the legs reach for in the air (0: back
    /// to neutral; 1: fully extended, the most stroke for the landing).
    pub pre_extend: f64,
}

impl Default for RiderParams {
    fn default() -> Self {
        Self {
            delay: 0.05,
            feel_tau: 0.03,
            move_tau: 0.15,
            leg: 0.66,
            crouch: 0.26,
            extend: 0.10,
            stance: 0.22,
            hip_below: 0.20,
            hip_half: 0.10,
            angulation: 30f64.to_radians(),
            lean: 8f64.to_radians(),
            fore_aft: 0.10,
            rotary: 90f64.to_radians(),
            air: 0.3,
            line_tau: 0.30,
            absorb: 0.0,
            absorb_tau: 0.10,
            lat_gain: 1.0,
            edge_from_snow: 0.0,
            edge_max: 50f64.to_radians(),
            pre_extend: 0.0,
        }
    }
}

/// What the rider is doing, for the overlays and the recorder.
#[derive(Clone, Copy, Debug, Default)]
pub struct RiderState {
    /// The felt force's lean from the snow normal, across and along the
    /// skis (rad, + to the left and forward), as the rider last felt it.
    pub felt_roll: f64,
    pub felt_pitch: f64,
    /// Whether the rider felt itself airborne.
    pub airborne: bool,
    /// The body line the rider wants (world, unit): the felt force's
    /// direction leaned into the commanded turn.
    pub up_world: Vec3,
}

pub struct Rider {
    pub params: RiderParams,
    hist: VecDeque<Senses>,
    feel: Option<Vec3>,
    vf: Option<Vec3>,
    af: Vec3,
    /// The felt "up" (specific force direction) and the snow normal, in
    /// the trunk's frame, as last felt on the snow.
    up: Vec3,
    normal: Vec3,
    cmd: Commands,
    last_t: f64,
    /// The absorption reflex's current leg offset (m).
    absorb: f64,
    pub state: RiderState,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.norm())
}

/// Rotation by `a` (rad) about unit axis `u`.
fn rot(u: Vec3, a: f64) -> Mat3 {
    Mat3::exp_rot(u * a)
}

impl Rider {
    pub fn new(params: RiderParams) -> Self {
        Self { params, hist: VecDeque::new(), feel: None, vf: None, af: Vec3::ZERO, up: Vec3::Z, normal: Vec3::Z, cmd: Commands::default(), last_t: f64::NAN, absorb: 0.0, state: RiderState { up_world: Vec3::Z, ..RiderState::default() } }
    }

    /// The commands as the body carries them out (smoothed toward the
    /// player's).
    pub fn moving(&self) -> Commands {
        self.cmd
    }

    /// Takes the senses at the end of a step and the player's commands;
    /// returns the legs' targets for the next step (left, right).
    pub fn update(&mut self, s: &Senses, cmd: &Commands) -> [LegTarget; 2] {
        let p = self.params;
        let dt = if self.last_t.is_finite() { (s.t - self.last_t).max(0.0) } else { 0.0 };
        self.last_t = s.t;
        // Voluntary movement toward the commands.
        let a = if dt > 0.0 { dt / (p.move_tau + dt) } else { 1.0 };
        let c = &mut self.cmd;
        c.tip += (cmd.tip.clamp(-1.0, 1.0) - c.tip) * a;
        c.fore_aft += (cmd.fore_aft.clamp(-1.0, 1.0) - c.fore_aft) * a;
        c.flex += (cmd.flex.clamp(-1.0, 1.0) - c.flex) * a;
        // Flight build: the feet turn slower than the body tips (0.35 s).
        let ar = if dt > 0.0 { dt / (0.35 + dt) } else { 1.0 };
        c.rotary += (cmd.rotary.clamp(-1.0, 1.0) - c.rotary) * ar;
        // The senses as they arrive, a reflex delay late.
        self.hist.push_back(*s);
        while self.hist.len() > 1 && self.hist[1].t <= s.t - p.delay {
            self.hist.pop_front();
        }
        let d = self.hist[0];
        let b = if dt > 0.0 { dt / (p.feel_tau + dt) } else { 1.0 };
        let ff = match self.feel {
            Some(f) => f + (d.foot_force - f) * b,
            None => d.foot_force,
        };
        self.feel = Some(ff);
        let weight = d.mass * 9.81;
        self.state.airborne = ff.norm() < p.air * weight;
        if !self.state.airborne {
            self.up = unit(d.trunk_rot.tmul_vec(ff));
            self.normal = unit(d.trunk_rot.tmul_vec(d.snow_normal));
        } else if p.edge_from_snow > 0.0 {
            // With the edge set from the snow, in the air it is set from
            // the snow below (the landing the rider looks at), not the
            // slope it left.
            self.normal = unit(d.trunk_rot.tmul_vec(d.snow_normal));
        }
        // Absorption reflex: give under load above body weight, reach
        // back toward neutral when the load falls away (the air included).
        let want = if self.state.airborne { p.pre_extend * p.extend } else { (-p.absorb * (ff.norm() / weight - 1.0)).clamp(-p.crouch, p.extend) };
        let k = if dt > 0.0 { dt / (p.absorb_tau + dt) } else { 1.0 };
        self.absorb += (want - self.absorb) * k;
        let tg = self.targets();
        // This branch: the body line is set from the trunk's path, not the
        // felt foot force (which chatters): the snow normal leaned by the
        // turn's sideways acceleration (balance in a steady turn), plus the
        // commanded lean. The trunk's path is smooth, so this cannot feed
        // the snow's chatter back into the lean.
        let e = if dt > 0.0 { dt / (p.line_tau + dt) } else { 1.0 };
        let vf = match self.vf { Some(v) => v + (s.trunk_v - v) * e, None => s.trunk_v };
        if let (true, Some(v0)) = (dt > 0.0, self.vf) {
            let acc = (vf - v0) * (1.0 / dt);
            self.af = self.af + (acc - self.af) * e;
        }
        self.vf = Some(vf);
        let n = s.snow_normal;
        let vt = vf - n * vf.dot(n);
        // Flight build: in the air the felt force is the air drag alone
        // (~0.1 g), with nothing to balance on; leaning into it (over the
        // 1 m/s² floor below) stood the body plumb over a 33° landing. In
        // the air the body line is the snow's normal under the feet, the
        // landing a skier looks at, leaned by the commands (`fore_aft` < 0,
        // weight forward, pitches it forward).
        let up = if self.state.airborne {
            let lat = unit(n.cross(if vt.norm() > 0.5 { vt } else { Vec3::X }));
            let lon = lat.cross(n);
            unit(n - lat * det::tan(self.cmd.tip * p.lean) - lon * det::tan(0.35 * self.cmd.fore_aft))
        } else if vt.norm() > 0.5 {
            // Flight branch: the whole felt force a − g, across and along
            // the motion, so a skid that brakes leans the body back against
            // it and a traverse stands the body plumb (edges into the hill).
            let lat = unit(n.cross(vt));
            let lon = unit(vt);
            let f = self.af + Vec3::Z * 9.81;
            let f_n = f.dot(n).max(1.0);
            let r = (det::atan2(f.dot(lat) * p.lat_gain, f_n) - self.cmd.tip * p.lean).clamp(-1.05, 1.05);
            let q = det::atan2(f.dot(lon), f_n).clamp(-0.6, 0.6);
            unit(n + lat * det::tan(r) + lon * det::tan(q))
        } else {
            n
        };
        self.state.up_world = up;
        tg
    }

    /// The legs' targets from the felt up, the snow normal (trunk frame)
    /// and the commands being carried out.
    fn targets(&mut self) -> [LegTarget; 2] {
        let p = self.params;
        let c = self.cmd;
        // T: the trunk frame the rider wants, upright along the felt force,
        // leaning into the commanded turn. Tipping right (+) leans right
        // (toward −y), a rotation about +x.
        // This branch: the upright assist holds the trunk; the legs work
        // in the trunk's own frame.
        let t = Mat3::identity();
        // The snow normal in T.
        let n = unit(t.tmul_vec(self.normal));
        self.state.felt_roll = det::atan2(-n.y, n.z);
        self.state.felt_pitch = det::atan2(n.x, n.z);
        // Along and across the snow, in T.
        let e_fa = unit(Vec3::X - n * n.x);
        let e_lat = n.cross(e_fa);
        let leg = (p.leg + if c.flex < 0.0 { c.flex * p.crouch } else { c.flex * p.extend } + self.absorb).clamp(p.leg - p.crouch, p.leg + p.extend);
        // Ankles' midpoint: on the body line, `leg` below the hips, shifted
        // fore or aft along the snow.
        let mid = Vec3::new(0.0, 0.0, -(p.hip_below + leg)) + e_fa * (c.fore_aft * p.fore_aft);
        let k = p.edge_from_snow.clamp(0.0, 1.0);
        let tip = c.tip * (p.angulation + k * (p.edge_max - p.angulation));
        let yaw = c.rotary * p.rotary;
        [1.0, -1.0].map(|side| {
            let ankle = mid + e_lat * (0.5 * side * p.stance);
            let hip = Vec3::new(0.0, side * p.hip_half, -p.hip_below);
            // Boot: along the snow, turned by `yaw` about the normal, its
            // base normal the body line's, rolled by the angulation.
            let bx = rot(n, -yaw).mul_vec(e_fa);
            let up = unit(Vec3::Z * (1.0 - k) + n * k);
            let bz = unit(up - bx * bx.dot(up));
            let boot = Mat3::from_cols(bx, bz.cross(bx), bz).mul(&rot(Vec3::X, tip));
            // From T to the trunk's own frame (the hip is a trunk point).
            LegTarget { pos: t.mul_vec(ankle) - hip, rot: t.mul(&boot) }
        })
    }
}
