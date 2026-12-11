//! The rider's nervous system, version 2 (flight build, 2026-12-11).
//!
//! The player is the conscious skier; this is the trained one (README
//! Principle 3). It reads only [`Senses`], a reflex time late, and acts
//! only by setting the legs' targets ([`LegTarget`]): never a force on the
//! snow, never a ski state.
//!
//! Version 1 (and its flight-build patches) switched between an "on the
//! snow" and an "in the air" posture on a delayed, smoothed load flag, set
//! the edge from the snow while leaning only half the felt turn, and
//! reached for full leg extension in the air. On a bouncing ski each of
//! those became a limit cycle: the edge swung 35°↔62° at 3–4 Hz with the
//! flag, and a 50° edge under a 25° lean put the snow's force where the
//! body was not, so skis chattered and, in deep snow, spun. Version 2:
//!
//! - **One posture law, weighted by load.** How loaded the feet are
//!   (0 in the air, 1 at a third of body weight and up) blends every law
//!   continuously; nothing switches.
//! - **Turn intent.** `tip` asks for a turn (a lateral acceleration, up to
//!   the lesser of `turn_g` and v²/`turn_radius`), not an edge.
//! - **Edge = lean, led by the turn felt.** The snow pushes the skis
//!   along their bases' normal (the column contact), so the force through
//!   the feet leans exactly as far as the edges, and passes through the
//!   centre of mass only if the body leans as far too: an edge set ahead of
//!   the body (version 1's "edge from the snow", and a feet-first cut of
//!   this rewrite) shoves the ski out from under a trunk the upright assist
//!   is holding, and it chatters at ~20 Hz with no turn. So the boots sit
//!   square to the body line. Following the felt force's direction for the
//!   lean is circular (the force follows the edge, which follows the body;
//!   another cut of this rewrite ran away to its bound that way). Instead
//!   the lean across is the angle whose tangent is the sideways force the
//!   asked turn needs (with gravity's share on a traverse) over gravity's
//!   push into the snow, held to within `lead` of the same angle from the
//!   sideways force felt: a turn the snow does not give is not leaned into,
//!   and through a transition the body crosses over as the old turn's
//!   force lets go. Driving the lean faster than that swings the centre of
//!   mass about the pinned feet and throws it off the snow.
//! - **Balance along the skis** follows the felt force, which there is not
//!   circular: its fore-aft lean is the skis' drag over their load, and a
//!   body leaning back against it is balanced. In the air there is nothing
//!   to balance on, and the body line relaxes to the snow's normal below.
//! - **Cross-under.** Leaning at φ with the legs at a fixed length puts the
//!   centre of mass (hip_below + leg)·cos φ above the feet: a transition
//!   from 60° to 0° raises it ~0.4 m in a few tenths of a second and
//!   throws the skier off the snow. The legs shorten through the
//!   transition and lengthen in the turn, holding the centre of mass near
//!   `ride_height` above the ankles while the legs' range allows.
//! - **Frames.** The legs' targets are in the trunk's own frame (the
//!   upright assist holds the trunk along the body line); the snow normal,
//!   read a reflex late, is carried to the present by the trunk's own
//!   rotation rate (a forward model of the delay).
//!
//! **Player commands** (README "Controls"), each in −1…1: `tip` (turn, to
//! the right when positive), `fore_aft` (ankles ahead of or behind the body line), `flex`
//! (crouch − or extend +), `rotary` (feet turned against the trunk).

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

/// The rider's capability and posture (values in docs/constants.md; the
/// flight-build ones are judgement, marked so there).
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
    /// Furthest the body line leans past the lean the felt turn supports
    /// (rad).
    pub lead: f64,
    /// Centre of mass height above the ankles (m) the legs hold while
    /// their range allows (cross-under).
    pub ride_height: f64,
    /// Leg shortening (m) per g of load beyond what the body's lean
    /// balances: the legs yield to a carve that bites harder than the lean
    /// holds, and to a landing.
    pub absorb: f64,
    /// Full `tip` asks for this lateral acceleration (g) at speed, and for
    /// a turn this tight (m) when slow.
    pub turn_g: f64,
    pub turn_radius: f64,
    /// Largest ankle shift fore and aft (m) under `fore_aft`.
    pub fore_aft: f64,
    /// Largest foot rotation against the trunk (rad) under `rotary`.
    pub rotary: f64,
    /// Pivoting: the feet turn toward `rotary` with this time constant (s)
    /// on flat skis, ever slower as the edges rise, down to `pivot_min` of
    /// that rate at `pivot_edge` (rad) and above. An edged ski swept across
    /// hard snow digs in (2–3 g, then off the snow), so the feet pivot at
    /// the transition, where the skis are flat, as real skiers do.
    pub pivot_tau: f64,
    pub pivot_edge: f64,
    pub pivot_min: f64,
    /// Felt load (share of body weight) at which the feet count as off
    /// the snow, and fully on it.
    pub load_off: f64,
    pub load_on: f64,
    /// Time constant (s) the body line follows its target with, and the
    /// fastest it turns (rad/s).
    pub line_tau: f64,
    pub line_rate: f64,
    /// Largest lean of the body line from the snow's normal (rad), across
    /// and along the skis.
    pub max_roll: f64,
    pub max_pitch: f64,
}

impl Default for RiderParams {
    fn default() -> Self {
        Self {
            delay: 0.05,
            feel_tau: 0.04,
            move_tau: 0.15,
            leg: 0.66,
            crouch: 0.26,
            extend: 0.10,
            stance: 0.22,
            hip_below: 0.20,
            hip_half: 0.10,
            lead: 20f64.to_radians(),
            ride_height: 0.60,
            absorb: 0.08,
            turn_g: 2.0,
            turn_radius: 8.0,
            fore_aft: 0.10,
            rotary: 90f64.to_radians(),
            pivot_tau: 0.12,
            pivot_edge: 25f64.to_radians(),
            pivot_min: 0.1,
            load_off: 0.15,
            load_on: 0.35,
            line_tau: 0.15,
            line_rate: 3.0,
            max_roll: 65f64.to_radians(),
            max_pitch: 0.35,
        }
    }
}

/// What the rider is doing, for the overlays and the recorder.
#[derive(Clone, Copy, Debug, Default)]
pub struct RiderState {
    /// The body's lean from the snow normal, across and along the skis
    /// (rad, + to the left and forward).
    pub felt_roll: f64,
    pub felt_pitch: f64,
    /// Whether the feet are more off the snow than on it.
    pub airborne: bool,
    /// How loaded the feet are (0 off the snow, 1 on it).
    pub contact: f64,
    /// The body line the rider wants (world, unit).
    pub up_world: Vec3,
    /// The turn asked for and the turn felt (m/s², + right); the lean
    /// across the snow each needs, and the lean set (rad, + right).
    pub turn_want: f64,
    pub turn_felt: f64,
    pub lean_want: f64,
    pub lean_felt: f64,
    pub lean: f64,
}

pub struct Rider {
    pub params: RiderParams,
    hist: VecDeque<Senses>,
    /// Smoothed felt force (world, N).
    feel: Option<Vec3>,
    cmd: Commands,
    last_t: f64,
    /// The body line (world), and the legs' yield (m).
    up: Option<Vec3>,
    /// The skis' heading on the snow (world, unit).
    heading: Option<Vec3>,
    give: f64,
    /// The snow normal in the trunk frame, carried to the present.
    normal: Vec3,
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
        Self { params, hist: VecDeque::new(), feel: None, cmd: Commands::default(), last_t: f64::NAN, give: 0.0, heading: None, up: None, normal: Vec3::Z, state: RiderState { up_world: Vec3::Z, contact: 1.0, ..RiderState::default() } }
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
        let lp = |tau: f64| if dt > 0.0 { dt / (tau + dt) } else { 1.0 };
        // Voluntary movement toward the commands; the feet pivot as the
        // edges allow (the body's lean from the snow, as last felt).
        let edge_now = det::atan2(self.normal.y, self.normal.z).abs();
        let (a, ar) = (lp(p.move_tau), lp(p.pivot_tau) * (1.0 - edge_now / p.pivot_edge).clamp(p.pivot_min, 1.0));
        let c = &mut self.cmd;
        c.tip += (cmd.tip.clamp(-1.0, 1.0) - c.tip) * a;
        c.fore_aft += (cmd.fore_aft.clamp(-1.0, 1.0) - c.fore_aft) * a;
        c.flex += (cmd.flex.clamp(-1.0, 1.0) - c.flex) * a;
        c.rotary += (cmd.rotary.clamp(-1.0, 1.0) - c.rotary) * ar;
        let c = self.cmd;
        // The senses as they arrive, a reflex delay late.
        self.hist.push_back(*s);
        while self.hist.len() > 1 && self.hist[1].t <= s.t - p.delay {
            self.hist.pop_front();
        }
        let d = self.hist[0];
        let ff = match self.feel {
            Some(f) => f + (d.foot_force - f) * lp(p.feel_tau),
            None => d.foot_force,
        };
        self.feel = Some(ff);
        // Contact weight: how loaded the feet are.
        let w = ((ff.norm() / (d.mass * 9.81) - p.load_off) / (p.load_on - p.load_off)).clamp(0.0, 1.0);
        self.state.contact = w;
        self.state.airborne = w < 0.5;
        // The snow and the motion along it, a reflex late.
        let n = d.snow_normal;
        let vt = d.trunk_v - n * d.trunk_v.dot(n);
        let speed = vt.norm();
        // The frame balance is kept in: along the motion while the skis run
        // roughly along it, turning to the skis' own axis as they are
        // thrown across it (20° to 60° of skid): in a hockey stop, leaning
        // back against the braking is leaning across the skis, and edges
        // them. The skis' mean heading is kept pointing the way it last did
        // (it does not flip as a skid passes 90°).
        let hx = d.trunk_rot.mul_vec(d.boot_rel[0].col(0) + d.boot_rel[1].col(0));
        let hx = hx - n * hx.dot(n);
        let along = if speed > 0.5 { vt * (1.0 / speed) } else { unit(d.trunk_rot.col(0) - n * d.trunk_rot.col(0).dot(n)) };
        let prev = self.heading.unwrap_or(along);
        let ski = if hx.norm() > 1e-3 { let h = unit(hx); if h.dot(prev) < 0.0 { -h } else { h } } else { along };
        self.heading = Some(ski);
        let skid = det::acos(ski.dot(along).abs().min(1.0));
        let b = ((skid - 20f64.to_radians()) / 40f64.to_radians()).clamp(0.0, 1.0);
        let fwd = if speed > 0.5 { unit(along * (1.0 - b) + (if ski.dot(along) < 0.0 { -ski } else { ski }) * b + ski * 1e-6) } else { ski };
        let right = fwd.cross(n);
        // Turn: asked (tip) and felt (the path's sideways acceleration,
        // from the felt force: a = F/m + g).
        let want = c.tip * (p.turn_g * 9.81).min(speed * speed / p.turn_radius);
        let felt = (ff * (1.0 / d.mass) - Vec3::Z * 9.81).dot(right);
        self.state.turn_want = want;
        self.state.turn_felt = felt;
        // The lean across the snow a turn needs: the sideways force per unit
        // mass (the turn, and gravity's share on a traverse) over gravity's
        // push into the snow.
        let (g_r, g_n) = (9.81 * right.z, 9.81 * n.z.max(0.2));
        let lean_want = det::atan2(want + g_r, g_n).clamp(-p.max_roll, p.max_roll);
        let lean_felt = det::atan2(felt + g_r, g_n).clamp(-p.max_roll, p.max_roll);
        self.state.lean_want = lean_want;
        self.state.lean_felt = lean_felt;
        let lean = lean_want.clamp(lean_felt - p.lead, lean_felt + p.lead);
        self.state.lean = lean;
        // Along the skis: the felt force's lean (drag over load), bounded,
        // plus `fore_aft` (< 0, weight forward, pitches it forward).
        let pitch = if ff.norm() > 1e-6 { det::atan2(ff.dot(fwd), ff.dot(n)).clamp(-p.max_pitch, p.max_pitch) } else { 0.0 };
        let pitch_cmd = -0.35 * c.fore_aft;
        let ground = unit(n * det::cos(lean) + right * det::sin(lean) + fwd * det::tan(pitch + pitch_cmd));
        let air = unit(n + fwd * det::tan(pitch_cmd));
        let target = unit(ground * w + air * (1.0 - w));
        let up = match self.up {
            None => target,
            Some(u0) => {
                let u1 = unit(u0 + (target - u0) * lp(p.line_tau));
                let turn = det::acos(u0.dot(u1).clamp(-1.0, 1.0));
                let max = p.line_rate * dt;
                if turn > max { unit(u0 + (u1 - u0) * (max / turn)) } else { u1 }
            }
        };
        self.up = Some(up);
        self.state.up_world = up;
        // The snow normal in the trunk's frame now: the delayed trunk
        // orientation carried forward by its delayed rotation rate.
        let r_now = Mat3::exp_rot(d.trunk_w * (s.t - d.t)).mul(&d.trunk_rot);
        let nt = unit(r_now.tmul_vec(n));
        self.normal = nt;
        // Yield: the load beyond what gravity's push into the snow needs at
        // the body's present lean (in g), a reflex late.
        let excess = (ff.dot(r_now.col(2)) / d.mass - g_n / nt.z.max(0.3)) / 9.81;
        let give_t = (p.absorb * excess).clamp(0.0, p.crouch);
        self.give += (give_t - self.give) * lp(if give_t > self.give { 0.03 } else { 0.15 });
        self.state.felt_roll = det::atan2(-nt.y, nt.z);
        self.state.felt_pitch = det::atan2(nt.x, nt.z);
        self.targets()
    }

    /// The legs' targets, in the trunk's frame.
    fn targets(&self) -> [LegTarget; 2] {
        let p = self.params;
        let c = self.cmd;
        let n = self.normal;
        // Along and across the snow, in the trunk's frame.
        let e_fa = unit(Vec3::X - n * n.x);
        let e_lat = n.cross(e_fa);
        // Cross-under: the legs hold the centre of mass at `ride_height`
        // above the ankles at the body's present lean from the snow, within
        // their range; `flex` moves the whole range.
        let cosl = n.z.max(0.3);
        let base = (p.ride_height / cosl - p.hip_below).clamp(p.leg - p.crouch, p.leg + p.extend);
        let leg = (base - self.give + if c.flex < 0.0 { c.flex * p.crouch } else { c.flex * p.extend }).clamp(p.leg - p.crouch, p.leg + p.extend);
        // Ankles' midpoint: on the body line (the trunk's z), `leg` below
        // the hips, shifted fore or aft along the snow; the ankles on a
        // line parallel to the snow, so the inside leg shortens as the body
        // inclines.
        let mid = Vec3::new(0.0, 0.0, -(p.hip_below + leg)) + e_fa * (c.fore_aft * p.fore_aft);
        let yaw = c.rotary * p.rotary;
        [1.0, -1.0].map(|side| {
            let ankle = mid + e_lat * (0.5 * side * p.stance);
            let hip = Vec3::new(0.0, side * p.hip_half, -p.hip_below);
            // Boot: along the snow, turned by `yaw` about its normal, its
            // base square to the body line.
            let bx = rot(n, -yaw).mul_vec(e_fa);
            let bz = unit(Vec3::Z - bx * bx.dot(Vec3::Z));
            let boot = Mat3::from_cols(bx, bz.cross(bx), bz);
            LegTarget { pos: ankle - hip, rot: boot }
        })
    }
}
