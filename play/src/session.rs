//! One run: the terrain, two skis, the skier and the rider, stepped
//! together (decision 0013, "Loop and step size").
//!
//! - **Fixed steps, nothing dropped.** The physics steps at h whatever it
//!   costs; when it cannot keep up, game time slows. The client times each
//!   step and keeps the recorder.
//! - **The step follows the skis.** h is the shortest
//!   `Snowpack::step_limit` over the two skis at their current edge angles,
//!   quantised to a few levels with hysteresis, since each change restarts
//!   BDF2 at first order. A step that strays more than four contact widths
//!   from its guess is split (`World::max_stray`); a failed solve is
//!   retried in halves (`World::step_retry`).
//! - **Floating origin** every 32 m (0012), so the run can be long.
//! - **Senses → rider → legs** between steps: the rider sees the state at
//!   the end of each step and sets the legs' targets for the next.

use std::sync::Arc;

use edge_bench::rig::{BINDING_BETA, BINDING_K, BINDING_KR, BOOT_SOLE, COLUMN_CHORD, COLUMN_NEWTON_TOL, HEEL_K_LONG};
use edge_bench::sledge::{AirDrag, RETRY_DEPTH, mossner_ski};
use edge_core::body::BodyId;
use edge_core::math::{Mat3, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, ContactView, Discretization, Placement, SkiModel, SkiProfile};
use edge_core::skier::{BindingSpec, BodySpec, LegMuscle, Skier};
use edge_core::snow::{Columns, HeightField, Snow, Snowpack, Terrain};
use edge_core::world::{SystemId, World};
use edge_rider::{Commands, Rider, RiderParams};

use crate::terrain::{self, Run};

/// The snows on offer (one per run: HANDOFF open item 3).
pub const SNOWS: [&str; 8] = ["groomed (Mössner H_V 1)", "Stuben piste (Mössner)", "soft piste (Federolf)", "average piste (Federolf)", "hard piste (Federolf)", "hard (Mössner H_V 10)", "deep powder (diagnostic)", "bottomless powder (guess)"];

pub fn snowpack(k: u32) -> Snowpack {
    match k {
        1 => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        2 => Snowpack::federolf_soft(),
        3 => Snowpack::federolf_average(),
        4 => Snowpack::federolf_hard(),
        5 => Snowpack::hard_piste(),
        6 => Snowpack::deep_powder_diagnostic(),
        7 => Snowpack::bottomless_powder_guess(),
        _ => Snowpack::groomed(),
    }
}

/// Step levels (s): each a factor √2 from the next.
pub const H_LEVELS: [f64; 5] = [2.0e-3, 1.414_213_562e-3, 1.0e-3, 0.707_106_781e-3, 0.5e-3];
/// A longer step is taken only once the rule has allowed it this long (s).
const H_UP_AFTER: f64 = 0.05;
/// Stray limit in contact widths (0010, "A step per snow").
const STRAY_WIDTHS: f64 = 4.0;
/// Time (s) the skier stands before the launch.
const SETTLE: f64 = 0.4;

/// How finely the physics resolves the snow and the skis (this branch:
/// function over accuracy). Env overrides in `Fidelity::from_env`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fidelity {
    /// Column cell (m).
    pub cell: f64,
    /// Ring spacing within an element (m).
    pub ring: f64,
    pub element: f64,
    pub station: f64,
    /// Newton tolerance.
    pub tol: f64,
    /// Iteration budget and its looser tolerance (m/s), and chord steps
    /// (`NewtonSettings`).
    pub accept_after: usize,
    pub accept_tol: f64,
    pub chord: bool,
    /// Newton trust region: largest trial move (m) and turn (rad).
    pub max_move: f64,
    pub max_turn: f64,
    /// Fixed step (s); the snow's step rule is ignored.
    pub h: f64,
}

impl Default for Fidelity {
    fn default() -> Self {
        Self { cell: 6e-3, ring: 0.03, element: 0.50, station: 0.15, tol: 1e-3, h: 4e-3, accept_after: 0, accept_tol: 0.0, chord: false, max_move: 0.05, max_turn: 0.3 }
    }
}

impl Fidelity {
    pub fn from_env() -> Self {
        let e = |k: &str| std::env::var(k).ok().and_then(|s| s.parse::<f64>().ok());
        let d = Self::default();
        Self { cell: e("CELL").map_or(d.cell, |v| v * 1e-3), ring: e("RING").map_or(d.ring, |v| v * 1e-3), element: e("ELEM").map_or(d.element, |v| v * 1e-3), station: e("STATION").map_or(d.station, |v| v * 1e-3), tol: e("TOL").unwrap_or(d.tol), h: e("H").map_or(d.h, |v| v * 1e-3), accept_after: e("ACCEPT").map_or(d.accept_after, |v| v as usize), accept_tol: e("ACCEPT_TOL").unwrap_or(d.accept_tol), chord: e("CHORD").map_or(d.chord, |v| v > 0.0), max_move: e("MOVE").map_or(d.max_move, |v| v * 1e-3), max_turn: e("TURN").unwrap_or(d.max_turn) }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Config {
    pub fid: Fidelity,
    pub seed: u64,
    /// Index into [`SNOWS`].
    pub snow: u32,
    /// "gs" or "ca" (Mössner 2014's GS and carver skis).
    pub ski: &'static str,
    /// Speed (m/s) at the launch, straight down the run.
    pub speed: f64,
    /// Flight build: the level (index into `terrain::LEVELS`), and a start
    /// (field x, y, heading) other than the level's, for tests.
    pub level: u32,
    pub start: Option<(f64, f64, f64)>,
}

impl Default for Config {
    fn default() -> Self {
        Self { fid: Fidelity::default(), seed: 1, snow: 3, ski: "ca", speed: 3.0, level: 0, start: None }
    }
}

/// The body (decision 0013, "The skier, version 1"; values and sources in
/// docs/constants.md): 80 kg, segment masses after Dempster via Winter.
pub fn body_spec(rider: &RiderParams) -> BodySpec {
    let mass = 80.0;
    // Head, arms and trunk 0.678, thighs 2 × 0.100, shank 0.0465 and
    // foot 0.0145 each side.
    let trunk = mass * (0.678 + 2.0 * 0.100);
    let boot = mass * (0.0465 + 0.0145) + 1.8;
    let w = mass * 9.81;
    BodySpec {
        trunk_mass: trunk,
        trunk_box: Vec3::new(0.30, 0.42, 1.05),
        boot_mass: boot,
        boot_box: Vec3::new(0.32, 0.12, 0.35),
        boot_com: 0.15,
        ankle: 0.10,
        hip_below: rider.hip_below,
        hip_half: rider.hip_half,
        muscle: LegMuscle {
            k: [2.5e4, 2.5e4, 2.5e4, 8.0e3, 8.0e3, 1.5e3],
            c: [3.5e3, 3.5e3, 3.5e3, 9.0e2, 9.0e2, 120.0],
            cap: [1.5 * w, 1.5 * w, 4.0 * w, 400.0, 400.0, 60.0],
            // Hill force–velocity on leg length (HILL=0: off): extension
            // speed limit 3.5 m/s, a jump's take-off speed at no load.
            v_max: if std::env::var("HILL").map_or(true, |v| v != "0") { [0.0, 0.0, 3.5, 0.0, 0.0, 0.0] } else { [0.0; 6] },
        },
        binding: BindingSpec { k: BINDING_K, k_heel_long: HEEL_K_LONG, kr: BINDING_KR, beta: BINDING_BETA, sole: BOOT_SOLE },
    }
}

/// The upright assist (this branch's departure from README Principle 1):
/// a torque on the trunk toward the body line the rider wants, and a
/// soft hold of its heading to the skis'. A stand-in for balance the
/// rider cannot yet do on its own.
#[derive(Clone, Debug)]
pub struct Upright {
    pub body: BodyId,
    pub up: Vec3,
    pub fwd: Vec3,
    pub k: f64,
    pub k_yaw: f64,
    pub c: f64,
    /// Largest torque (N·m; 0, none), approached smoothly.
    pub cap: f64,
}

impl Upright {
    fn term<T: edge_core::math::Real>(&self, _i: usize, _ctx: &edge_core::system::EvalCtx, s: &[edge_core::body::BodyState<T>], out: &mut [edge_core::body::Wrench<T>]) {
        let st = &s[0];
        let z = st.r.col(2);
        let up = Vec3::cst(self.up);
        // Heading: the trunk's x toward the skis' mean heading, across the
        // body line (yaw held softly, so rotary turns the feet against it).
        let f = Vec3::cst(self.fwd);
        let f = f - up * f.dot(up);
        let e = z.cross(up) + st.r.col(0).cross(f) * T::cst(self.k_yaw / self.k);
        let w = st.w;
        let t = e * T::cst(self.k) - w * T::cst(self.c);
        let t = if self.cap > 0.0 { let u = t.norm() * (1.0 / self.cap); t * (T::cst(1.0) / (u * u + 1.0).sqrt()) } else { t };
        out[0] = edge_core::body::Wrench { f: Vec3::<T>::zero(), t };
    }
}

impl edge_core::system::ForceSystem for Upright {
    fn name(&self) -> &str {
        "upright assist"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> edge_core::system::TermBodies {
        edge_core::system::TermBodies::one(self.body)
    }
    edge_core::forward_terms!();
}

/// Flight build: a skating push (an assist, like the upright one): a set
/// force on the trunk, the client's alternate taps' stand-in for the
/// legs' push-off, which this rider cannot yet do.
#[derive(Clone, Debug)]
pub struct Push {
    pub body: BodyId,
    pub f: Vec3,
}

impl Push {
    fn term<T: edge_core::math::Real>(&self, _i: usize, _ctx: &edge_core::system::EvalCtx, _s: &[edge_core::body::BodyState<T>], out: &mut [edge_core::body::Wrench<T>]) {
        out[0] = edge_core::body::Wrench { f: Vec3::cst(self.f), t: Vec3::<T>::zero() };
    }
}

impl edge_core::system::ForceSystem for Push {
    fn name(&self) -> &str {
        "skating push"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> edge_core::system::TermBodies {
        edge_core::system::TermBodies::one(self.body)
    }
    edge_core::forward_terms!();
}

/// Skating push: peak force (N), duration (s), the speed (m/s) it fades
/// to nothing at, and its sideways share (away from the pushing foot).
pub const SKATE_F: f64 = 420.0;
pub const SKATE_T: f64 = 0.35;
pub const SKATE_V: f64 = 9.0;
pub const SKATE_SIDE: f64 = 0.25;

/// One step's record (the recorder's row; the client adds wall time).
#[derive(Clone, Copy, Debug, Default)]
pub struct StepRow {
    pub step: u64,
    /// Game time at the end of the step (s) and the step (s).
    pub t: f64,
    pub h: f64,
    /// Newton iterations of the last solve, line-search evaluations, and
    /// solves the step took (1: no split or retry).
    pub iters: u32,
    pub line: u32,
    pub solves: u32,
    /// Columns in contact under each ski.
    pub columns: [u32; 2],
    /// Trunk speed (m/s).
    pub speed: f64,
    /// Each ski's edge angle (deg, + rolled onto its right edges) and
    /// normal load (N), left then right.
    pub edge: [f64; 2],
    pub load: [f64; 2],
    /// Felt force over body weight (g).
    pub g: f64,
    pub airborne: bool,
    /// The player's commands this step.
    pub cmd: Commands,
}

pub struct Session {
    pub upright: SystemId,
    pub drag: SystemId,
    pub push: SystemId,
    /// Flight build: scraping on rock, at each boot.
    pub rock_push: [SystemId; 2],
    /// The share of ski nodes on rock this step (0–1): the skier has no
    /// control while it is over 0.
    pub on_rock: f64,
    v_prev: Vec3,
    /// When the skis last left the snow (NaN on it), and soft landings taken.
    pub air_since: f64,
    pub landings: u32,
    /// Why the run ended, when it did by a hazard (flight build): 1 down,
    /// 2 knocked down on rock, 3 a cornice or crevasse face, 4 a tree,
    /// 5 a landing too hard.
    pub crash: u32,
    /// The last landing judged: closing speed (m/s), trunk tilt, ski
    /// pitch and yaw to the motion (deg).
    pub last_landing: [f64; 4],
    /// The last skating push: its foot (−1 left, +1 right) and start time.
    pub skate: (f64, f64),
    pub world: World,
    pub skis: [SkiModel; 2],
    pub contacts: [SystemId; 2],
    pub skier: Skier,
    pub rider: Rider,
    pub run: Run,
    pub field: Arc<HeightField>,
    pub pack: Snowpack,
    pub cfg: Config,
    /// The player's commands, applied from the next step on.
    pub cmd: Commands,
    pub steps: u64,
    /// Mass on the snow (kg): body and skis.
    pub carried: f64,
    level: usize,
    up_since: f64,
    /// Since when (game s) the skier has been down, NaN while up.
    down_since: f64,
    settle_steps: u64,
    pub launched: bool,
    pub failed: Option<String>,
    pub last: StepRow,
}

/// Edge angle (rad) of a boot frame `r` on snow of normal `n`: the base
/// normal's roll from the snow normal about the ski's axis, + onto the
/// right edges.
pub fn edge_angle(r: &Mat3, n: Vec3) -> f64 {
    let x = r.col(0);
    let z = r.col(2);
    let zp = z - x * z.dot(x);
    let np = n - x * n.dot(x);
    det::atan2(np.cross(zp).dot(x), np.dot(zp))
}

impl Session {
    pub fn new(cfg: Config) -> Self {
        let run = terrain::generate(cfg.seed, cfg.level);
        let field = Arc::new(run.field.clone());
        let pack = snowpack(run.snow.unwrap_or(cfg.snow));
        // World origin at the start point, on the snow.
        let (x0, y0) = cfg.start.map_or(run.start, |s| (s.0, s.1));
        let z0 = field.height(x0, y0);
        let terrain = Terrain::field(Vec3::new(-x0, -y0, -z0), field.clone());
        // Deep-snow prototype: the cell follows the snow, eight cells over
        // the sinkage under a standing skier's ~5 kPa, 6–24 mm (6 mm, the
        // default, on piste). A set CELL wins.
        let mut fid = cfg.fid;
        if std::env::var("CELL").is_err() {
            fid.cell = (pack.column.sinkage(5.0e3).0 / 8.0).clamp(6e-3, 24e-3);
        }
        let _ = COLUMN_NEWTON_TOL;
        let mut world = World::new(fid.h);
        world.newton.tol_velocity = fid.tol;
        world.newton.tol_residual = fid.tol;
        world.newton.accept_after = fid.accept_after;
        world.newton.accept_tol = fid.accept_tol;
        world.newton.chord = fid.chord;
        world.newton.max_move = fid.max_move;
        world.newton.max_turn = fid.max_turn;
        (world.newton.accept_after, world.newton.accept_tol) = EFFORT[0];
        // Frozen column lists reused within 0.3 mm of their recording pose
        // (1 mm margin), not 10 µm: ~25% less contact work per step.
        if std::env::var("FREEZE_MOVE").is_err() {
            edge_core::ski::columns::set_freeze(300e-6, 1000e-6);
        }
        world.newton.extrapolate = std::env::var("EXTRAP").map_or(true, |v| v != "0");
        if let Some(c) = std::env::var("C2").ok().and_then(|v| v.parse().ok()) {
            world.newton.line_c2 = c;
        }
        world.newton.chord = COLUMN_CHORD;
        world.recentre = Some(32.0);
        let n = terrain.normal(0.0, 0.0);
        // Heading: the level's (flight build), in the snow's plane.
        let hd = cfg.start.map_or(run.heading, |s| s.2);
        let hv = Vec3::new(det::cos(hd), det::sin(hd), 0.0);
        let fx = hv - n * n.dot(hv);
        let fx = fx * (1.0 / fx.norm());
        let rot = Mat3::from_cols(fx, n.cross(fx), n);
        let envf = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<f64>().ok());
        let d = RiderParams::default();
        let rp = RiderParams { pivot_min: envf("PIVMIN").unwrap_or(d.pivot_min), pivot_edge: envf("PIVEDGE").map_or(d.pivot_edge, f64::to_radians), absorb: envf("ABSORB").unwrap_or(d.absorb), lead: envf("LEAD").map_or(d.lead, f64::to_radians), ride_height: envf("RIDEH").unwrap_or(d.ride_height), line_tau: envf("LINETAU").unwrap_or(d.line_tau), turn_g: envf("TURNG").unwrap_or(d.turn_g), line_rate: envf("LINERATE").unwrap_or(d.line_rate), ..d };
        let design = mossner_ski(run.ski.unwrap_or(cfg.ski));
        let mut skis = Vec::new();
        let mut contacts = Vec::new();
        for side in [1.0, -1.0] {
            let profile = SkiProfile::new(design.clone());
            let s_mount = profile.s_mount();
            let origin = rot.mul_vec(Vec3::new(-s_mount, 0.5 * side * rp.stance, 0.05));
            let ski = SkiModel::build(&mut world, profile, Discretization { element_length: fid.element, station_spacing: fid.station, ..Discretization::default() }, Placement { origin, rot }, Some(BOOT_SOLE));
            let contact = ColumnContact::new(&ski, ColumnSettings { ring_spacing: fid.ring, ..ColumnSettings::default() });
            // Lower until the lowest section vertex is 10 µm above the snow.
            let states = world.states();
            let mut gap = f64::INFINITY;
            for (k, st) in contact.stations().iter().enumerate() {
                let (p, r) = st.pose(&states[ski.bodies[st.node]], &states[ski.bodies[st.node + 1]]);
                for v in &contact.sections()[k].verts {
                    let q = p + r.mul_vec(Vec3::new(0.0, v[0], v[1]));
                    gap = gap.min(q.z - terrain.height(q.x, q.y));
                }
            }
            let shift = Vec3::new(0.0, 0.0, -(gap - 1e-5));
            for &b in &ski.bodies {
                world.bodies[b].x += shift;
            }
            let mut ski = ski;
            ski.placement = Placement { origin: origin + shift, rot };
            skis.push(ski);
            contacts.push(contact);
        }
        let spec = body_spec(&rp);
        let skier = Skier::build(&mut world, [&skis[0], &skis[1]], &spec, rp.leg, &rot);
        let drag = world.add_system(Box::new(AirDrag { body: skier.trunk, k: AIR_K }));
        let push = world.add_system(Box::new(Push { body: skier.trunk, f: Vec3::ZERO }));
        let rock_push = skier.boots.map(|b| world.add_system(Box::new(Push { body: b, f: Vec3::ZERO })));
        let upright = world.add_system(Box::new(Upright { body: skier.trunk, up: n, fwd: Vec3::X, k: UPRIGHT_K * std::env::var("UPK").ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(1.0), k_yaw: UPRIGHT_K_YAW, c: UPRIGHT_C * std::env::var("UPK").ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(1.0).sqrt(), cap: std::env::var("UPCAP").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0) }));
        let contacts: Vec<SystemId> = contacts.into_iter().map(|c| world.add_system(Box::new(c))).collect();
        // Deep-snow prototype: the snow above a buried ski's top (powder.rs).
        let mut nodes = Vec::new();
        for ski in &skis {
            let xs: Vec<Vec3> = ski.bodies.iter().map(|&b| world.bodies[b].x).collect();
            for k in 0..xs.len() {
                let back = if k > 0 { (xs[k] - xs[k - 1]).norm() } else { 0.0 };
                let fwd = if k + 1 < xs.len() { (xs[k + 1] - xs[k]).norm() } else { 0.0 };
                nodes.push((ski.bodies[k], 0.5 * (back + fwd)));
            }
        }
        if pack.name.contains("powder") && std::env::var("BURIED").map_or(true, |v| v != "0") { world.add_system(Box::new(crate::powder::BuriedSki { pack: pack.clone(), nodes, rho: crate::powder::RHO_NEW, inertia: std::env::var("INERTIA").map_or(true, |v| v != "0"), sweep: std::env::var("SWEEP").map_or(true, |v| v != "0"), memory: std::env::var("MEMORY").map_or(true, |v| v != "0"), v0: std::env::var("V0").ok().and_then(|v| v.parse().ok()).unwrap_or(crate::powder::V0), trench: Vec::new(), cap: 0.8 * pack.column.layers().iter().filter(|l| l.capacity.is_finite()).map(|l| l.capacity).sum::<f64>() })); }
        world.snow = Snow::new(terrain, pack.clone());
        world.snow.columns = Columns::new(fid.cell);
        let carried = skier.mass(&world) + skis.iter().map(|s| s.mass(&world)).sum::<f64>();
        let skis: [SkiModel; 2] = skis.try_into().unwrap_or_else(|_| unreachable!());
        let settle_steps = (SETTLE / fid.h).round() as u64;
        let mut s = Self { upright, drag, push, rock_push, on_rock: 0.0, v_prev: Vec3::ZERO, skate: (0.0, f64::NEG_INFINITY), air_since: f64::NAN, landings: 0, crash: 0, last_landing: [0.0; 4], world, skis, contacts: [contacts[0], contacts[1]], skier, rider: Rider::new(rp), run, field, pack, cfg, cmd: Commands::default(), steps: 0, carried, level: 0, up_since: 0.0, down_since: f64::NAN, settle_steps, launched: false, failed: None, last: StepRow::default() };
        s.adjust_step();
        s
    }

    pub fn contact(&self, k: usize) -> &ColumnContact {
        self.world.system::<ColumnContact>(self.contacts[k])
    }

    /// Each boot's edge angle (rad) on the snow under it.
    pub fn edges(&self) -> [f64; 2] {
        self.skier.boots.map(|b| {
            let bd = &self.world.bodies[b];
            edge_angle(&bd.rot(), self.world.snow.terrain.normal(bd.x.x, bd.x.y))
        })
    }

    /// Picks h and the stray limit from the skis' current edge angles.
    fn adjust_step(&mut self) {
        let e = self.edges();
        let r = self.skis[0].profile.d.edge.radius;
        let want = e.iter().map(|a| self.pack.step_limit(r, *a)).fold(f64::INFINITY, f64::min);
        let width = e.iter().map(|a| self.pack.contact_width(r, *a)).fold(f64::INFINITY, f64::min);
        self.world.max_stray = width.is_finite().then_some(STRAY_WIDTHS * width);
        if self.cfg.fid.h > 0.0 {
            return;
        }
        let fit = H_LEVELS.iter().position(|&h| h <= want * (1.0 + 1e-9)).unwrap_or(H_LEVELS.len() - 1);
        let t = self.world.t;
        if fit > self.level {
            self.level = fit;
            self.world.set_h(H_LEVELS[fit]);
            self.up_since = t;
        } else if fit < self.level {
            if t - self.up_since >= H_UP_AFTER {
                self.level -= 1;
                self.world.set_h(H_LEVELS[self.level]);
                self.up_since = t;
            }
        } else {
            self.up_since = t;
        }
    }

    /// Sets every body moving at `speed` along the skis' heading.
    fn launch(&mut self, speed: f64) {
        let x = self.world.bodies[self.skier.boots[0]].rot().col(0);
        for b in self.world.bodies.iter_mut().filter(|b| b.is_dynamic()) {
            b.v = x * speed;
            b.w = Vec3::ZERO;
            b.reset_history();
        }
        self.launched = true;
    }

    /// One physics step with the current commands. On a failed solve the
    /// session stops (`failed`); nothing falls back.
    pub fn step(&mut self) -> Result<StepRow, String> {
        if let Some(e) = &self.failed {
            return Err(e.clone());
        }
        if !self.launched && self.steps >= self.settle_steps {
            self.launch(self.cfg.speed);
        }
        let senses = self.skier.sense(&self.world, [self.contact(0) as &dyn ContactView, self.contact(1)], self.carried);
        // Flight build: on rock the skis have no hold, and the skier no control.
        let cmd = if self.launched && self.on_rock == 0.0 { self.cmd } else { Commands::default() };
        let targets = self.rider.update(&senses, &cmd);
        for (leg, t) in self.skier.legs_mut(&mut self.world).legs.iter_mut().zip(targets) {
            leg.target = t;
        }
        let up = self.rider.state.up_world;
        // Flight branch: the trunk faces the direction of travel (along the
        // snow), so `rotary` turns the skis against the motion: a skid of
        // up to 90°. Slow or still, it faces the skis.
        let skis_fwd = self.skier.boots.iter().fold(Vec3::ZERO, |a, &b| a + self.world.bodies[b].rot().col(0));
        let v = self.world.bodies[self.skier.trunk].v;
        let vt = v - up * v.dot(up);
        let fwd = if vt.norm() > 2.0 { vt } else { skis_fwd };
        // Tuck halves the frontal drag (C_dA ≈ 0.25 m² tucked, 0.5 upright).
        let flex = self.rider.moving().flex;
        self.world.system_mut::<AirDrag>(self.drag).k = AIR_K * (1.0 + 0.5 * flex.min(0.0));
        // Skating: forward along the skis, a little away from the pushing
        // foot, sin² over the push, fading with speed; only on the snow.
        let u = (self.world.t - self.skate.1) / SKATE_T;
        let f = if (0.0..1.0).contains(&u) && !self.rider.state.airborne {
            let fx = skis_fwd - up * skis_fwd.dot(up);
            let fx = fx * (1.0 / fx.norm().max(1e-9));
            let left = up.cross(fx);
            let s = det::sin(core::f64::consts::PI * u);
            let fade = (1.0 - v.norm() / SKATE_V).max(0.0);
            (fx + left * (self.skate.0 * SKATE_SIDE)) * (SKATE_F * s * s * fade)
        } else {
            Vec3::ZERO
        };
        self.world.system_mut::<Push>(self.push).f = f;
        // Scraping on rock: friction 0.4 of the weight on it, against the
        // motion along the snow, at the boots.
        let scrape = if self.on_rock > 0.0 && vt.norm() > 0.5 { vt * (-0.4 * 9.81 * self.carried * self.on_rock * 0.5 / vt.norm()) } else { Vec3::ZERO };
        for k in 0..2 {
            self.world.system_mut::<Push>(self.rock_push[k]).f = scrape;
        }
        let u = self.world.system_mut::<Upright>(self.upright);
        u.up = up;
        u.fwd = fwd;
        let h = self.world.h();
        self.soft_landing(h);
        match self.world.step_retry(RETRY_DEPTH) {
            Ok((st, solves)) => {
                self.steps += 1;
                if self.crash == 0 {
                    let (c, r) = self.hazards();
                    self.crash = c;
                    self.on_rock = r;
                }
                self.v_prev = self.world.bodies[self.skier.trunk].v;
                // Flight build, a cost cheat: a step that needed many
                // solves or Newton iterations with the trunk tipped past
                // 55° is a skier going down; end the run there rather than
                // grind the fall out.
                if self.crash == 0 && (solves >= 24 || st.iterations >= 16) && self.tilt_deg() > 55.0 {
                    self.crash = 1;
                }
                if self.crash != 0 {
                    // A hazard ends the run at once.
                    if self.down_since.is_nan() {
                        self.down_since = self.world.t - 1.0;
                    }
                } else if !self.down() {
                    self.down_since = f64::NAN;
                } else if self.down_since.is_nan() {
                    self.down_since = self.world.t;
                }
                let e = self.edges();
                let ff = senses.foot_force.norm();
                let tr = &self.world.bodies[self.skier.trunk];
                let row = StepRow {
                    step: self.steps,
                    t: self.world.t,
                    h,
                    iters: st.iterations as u32,
                    line: st.line_evals as u32,
                    solves: solves as u32,
                    columns: [0, 1].map(|k| self.contact(k).last_columns as u32),
                    speed: tr.v.norm(),
                    edge: e.map(f64::to_degrees),
                    load: senses.loads,
                    g: ff / (self.carried * 9.81),
                    airborne: self.rider.state.airborne,
                    cmd,
                };
                self.last = row;
                self.adjust_step();
                Ok(row)
            }
            Err(e) => {
                let msg = format!("solve failed at t {:.3} s (h {:.2} ms): {e:?}", self.world.t, h * 1e3);
                self.failed = Some(msg.clone());
                Err(msg)
            }
        }
    }

    /// Flight build, a landing cheat: after 0.15 s in the air, in the step
    /// before a ski reaches the snow, every body's velocity into the snow
    /// is cut to 15% and its spin to 30%. Speed along the snow is kept. One
    /// soft touch then takes the place of the bounces of a real landing,
    /// which cost the solver 20–40 iterations and split steps each.
    fn soft_landing(&mut self, h: f64) {
        let on = self.contacts.iter().enumerate().any(|(k, _)| self.contact(k).last_columns > 0);
        let t = self.world.t;
        if on {
            self.air_since = f64::NAN;
            return;
        }
        if self.air_since.is_nan() {
            self.air_since = t;
        }
        if !self.launched || t - self.air_since < 0.15 {
            return;
        }
        let terrain = &self.world.snow.terrain;
        // Closest approach of any ski node, and the closing speed there.
        let mut close = false;
        for ski in &self.skis {
            for &b in &ski.bodies {
                let bd = &self.world.bodies[b];
                let n = terrain.normal(bd.x.x, bd.x.y);
                // The edge, not the node, meets the snow first when the
                // ski is rolled (half width 5 cm), and the ski bows
                // between nodes (2 cm): measured from the lowest edge.
                let gap = (bd.x.z - terrain.height(bd.x.x, bd.x.y)) * n.z - 0.05 * bd.rot().col(1).dot(n).abs() - 0.02;
                let vn = bd.v.dot(n);
                if gap < 0.08 + (-vn).max(0.0) * 2.5 * h {
                    close = true;
                }
            }
        }
        if !close {
            return;
        }
        let p = self.world.bodies[self.skier.trunk].x;
        let n = terrain.normal(p.x, p.y);
        // Judged first (flight build): how hard, and how the body and skis
        // meet the slope. An elite's limits: 11 m/s into the snow; 7 m/s
        // if the trunk is tipped over 25° from the snow's normal or the
        // skis meet it tips or tails first by over 25°; tipped over 50°
        // or pitched over 40° at any speed; sideways (over 50°) at 4 m/s.
        let tr = &self.world.bodies[self.skier.trunk];
        let impact = -tr.v.dot(n);
        let tilt = det::acos(tr.rot().col(2).dot(n).clamp(-1.0, 1.0)).to_degrees();
        let bx = self.skier.boots.iter().fold(Vec3::ZERO, |a, &b| a + self.world.bodies[b].rot().col(0));
        let bx = bx * (1.0 / bx.norm().max(1e-9));
        let pitch = det::asin(bx.dot(n).clamp(-1.0, 1.0)).to_degrees().abs();
        let vt = tr.v - n * tr.v.dot(n);
        let bt = bx - n * bx.dot(n);
        let yaw = if vt.norm() > 1.0 && bt.norm() > 1e-6 { det::acos((vt.dot(bt) / (vt.norm() * bt.norm())).clamp(-1.0, 1.0)).to_degrees() } else { 0.0 };
        let yaw = yaw.min(180.0 - yaw);
        self.last_landing = [impact, tilt, pitch, yaw];
        // Play notes: "can't take hard enough landings"; raised from 11,
        // 7/25°, 50°, 40°, 50°@4 m/s.
        // Deep snow adds its compaction capacity D to the legs' stroke
        // (crouch + extend, 0.36 m): at the same deceleration the
        // survivable impact speed grows by √(1 + D/stroke) (1 on piste).
        let stroke = self.rider.params.crouch + self.rider.params.extend;
        let k = (1.0 + self.pack.column.layers().iter().filter(|l| l.capacity.is_finite()).map(|l| l.capacity).sum::<f64>() / stroke).sqrt();
        if std::env::var("NOJUDGE").is_err() && (impact > 14.0 * k || (impact > 9.0 * k && (tilt > 30.0 || pitch > 30.0)) || tilt > 60.0 || pitch > 45.0 || (yaw > 55.0 && impact > 6.0 * k)) {
            self.crash = 5;
        }
        let cheat = std::env::var("NOCHEAT").is_err();
        for b in self.world.bodies.iter_mut().filter(|b| cheat && b.is_dynamic()) {
            let vn = b.v.dot(n);
            if vn < 0.0 {
                b.v -= n * (0.85 * vn);
            }
            b.w = b.w * 0.3;
            b.reset_history();
        }
        self.air_since = f64::NAN;
        self.landings += 1;
    }

    /// The level's code (0 snow, 1 rock, 2 cornice or crevasse face) at a
    /// field point.
    pub fn code_at(&self, x: f64, y: f64) -> u8 {
        let f = &self.run.field;
        let (i, j) = ((x / f.spacing).round(), (y / f.spacing).round());
        if i < 0.0 || j < 0.0 || i as usize >= f.nx || j as usize >= f.ny {
            return 1;
        }
        self.run.mask[j as usize * f.nx + i as usize]
    }

    /// Flight build: what the skier has hit, if anything (see `crash`).
    /// The trunk within 0.7 m of rock or a cornice face (down on it), a ski node within
    /// 15 cm of one while moving (2 m/s), or the trunk within 0.45 m of a
    /// tree's axis.
    fn hazards(&self) -> (u32, f64) {
        if !self.launched {
            return (0, 0.0);
        }
        let terrain = &self.world.snow.terrain;
        let tr = &self.world.bodies[self.skier.trunk];
        let p = self.to_field(tr.x);
        if self.run.trees.iter().any(|t| sq(t[0] - p.x) + sq(t[1] - p.y) < 0.45 * 0.45) {
            return (4, 0.0);
        }
        // The trunk down on rock or a cornice face: knocked down.
        let c = self.code_at(p.x, p.y);
        // Flight build (play notes): 0.45 m, the trunk nearly on the
        // ground; 0.7 m caught a skier crouched over a lip.
        if c != 0 && tr.x.z - terrain.height(tr.x.x, tr.x.y) < 0.45 {
            return (u32::from(c) + 1, 0.0);
        }
        // Ski nodes on rock (no hold: no control), on a rock face steeper
        // than 50° (hitting it), or on a cornice or crevasse face.
        let (mut rock, mut all) = (0usize, 0usize);
        let wall = det::tan(50f64.to_radians());
        for ski in &self.skis {
            for &b in &ski.bodies {
                all += 1;
                let bd = &self.world.bodies[b];
                if bd.x.z - terrain.height(bd.x.x, bd.x.y) > 0.15 {
                    continue;
                }
                let q = self.to_field(bd.x);
                match self.code_at(q.x, q.y) {
                    0 => {}
                    1 => {
                        // Knocked down only by hitting a face: over 4 m/s
                        // into a face steeper than 50°. Brushing along
                        // rock (play notes: launched at a touch) is "on
                        // rock": no hold, a scrape.
                        let (gx, gy) = terrain.gradient(bd.x.x, bd.x.y);
                        let into = -bd.v.dot(terrain.normal(bd.x.x, bd.x.y));
                        if into > 4.0 && gx * gx + gy * gy > wall * wall {
                            return (2, 1.0);
                        }
                        rock += 1;
                    }
                    c => {
                        if tr.v.norm() > 2.0 {
                            return (u32::from(c) + 1, 0.0);
                        }
                    }
                }
            }
        }
        let on = rock as f64 / all.max(1) as f64;
        // Stopped hard while on rock (over 5 g along the motion): hit it.
        let h = self.world.h();
        let vp = self.v_prev;
        if on > 0.0 && vp.norm() > 3.0 && (vp - tr.v).dot(vp * (1.0 / vp.norm())) > 50.0 * h {
            return (2, on);
        }
        (0, on)
    }

    /// A skating push off foot `side` (−1 left, +1 right): taken only
    /// alternating with the last one, once that one is done.
    pub fn skate(&mut self, side: f64) {
        let t = self.world.t;
        let side = if side < 0.0 { -1.0 } else { 1.0 };
        if self.launched && (side != self.skate.0 || t - self.skate.1 > 1.0) && t - self.skate.1 > 0.6 * SKATE_T {
            self.skate = (side, t);
        }
    }

    /// The skis' heading against the trunk's motion (deg, + skis turned
    /// to the left of it), along the snow; 0 when slow.
    pub fn skid_deg(&self) -> f64 {
        let fwd = self.skier.boots.iter().fold(Vec3::ZERO, |a, &b| a + self.world.bodies[b].rot().col(0));
        let p = self.world.bodies[self.skier.trunk].x;
        let n = self.world.snow.terrain.normal(p.x, p.y);
        let v = self.world.bodies[self.skier.trunk].v;
        let (vt, ft) = (v - n * v.dot(n), fwd - n * fwd.dot(n));
        if vt.norm() < 1.0 || ft.norm() < 1e-6 {
            return 0.0;
        }
        det::atan2(vt.cross(ft).dot(n), vt.dot(ft)).to_degrees()
    }

    /// The trunk's height (m) above the undisturbed snow, along the normal.
    /// Mean depth (m) of each ski's nodes below the undisturbed snow
    /// surface, along its normal (positive = buried). Diagnostic.
    pub fn ski_depth(&self) -> [f64; 2] {
        let t = &self.world.snow.terrain;
        let mut d = [0.0; 2];
        for (k, ski) in self.skis.iter().enumerate() {
            let n = ski.bodies.len().max(1) as f64;
            d[k] = ski.bodies.iter().map(|&b| { let p = self.world.bodies[b].x; (t.height(p.x, p.y) - p.z) * t.normal(p.x, p.y).z }).sum::<f64>() / n;
        }
        d
    }

    pub fn trunk_height(&self) -> f64 {
        let p = self.world.bodies[self.skier.trunk].x;
        let t = &self.world.snow.terrain;
        (p.z - t.height(p.x, p.y)) * t.normal(p.x, p.y).z
    }

    /// Whether the skier is down: the trunk within 0.25 m of the snow or
    /// tipped more than 80° from its normal.
    /// Solver effort ([`EFFORT`]): from level 0 (accept a step after 6
    /// Newton iterations once its correction is under 0.05 m/s) to 2 (3
    /// iterations, under 3 m/s). Fewer is not cheaper: at 2 iterations the
    /// steps accepted early make the next ones harder (mean RT 1.55 against
    /// 0.79 at 3), and one alone (linearly implicit) is unstable (the skis
    /// sink through the snow within 0.15 s). A level's tolerance bounds the
    /// iterate's position error per step by that times γh (at 4 ms: 0.13
    /// mm at level 0, ~3–30 mm at 1–3, mostly in the light ski elements).
    /// The client raises the level when the physics falls behind real time.
    pub fn set_effort(&mut self, level: u32) {
        let (after, tol) = EFFORT[(level as usize).min(EFFORT.len() - 1)];
        self.world.newton.accept_after = after;
        self.world.newton.accept_tol = tol;
    }

    /// Down for good: down (see [`Session::down`]) for 0.4 s on end, so a
    /// hard landing that folds the legs for a moment is not a fall.
    pub fn fallen(&self) -> bool {
        self.down_since.is_finite() && self.world.t - self.down_since >= 0.4
    }

    /// The trunk on the snow, tipped past 80° from its normal, or both
    /// skis rolled past 80° (on their sides; a hard carve is 60–70°).
    pub fn down(&self) -> bool {
        let e = self.edges();
        self.trunk_height() < 0.25 || self.tilt_deg() > 80.0 || (e[0].abs() > 80.0 && e[1].abs() > 80.0)
    }

    /// The trunk's tilt from the snow's normal under the boots (deg):
    /// the snow the skier stands on, not what is under the trunk (over a
    /// lip, that is the face below).
    pub fn tilt_deg(&self) -> f64 {
        let b = &self.world.bodies[self.skier.trunk];
        let [l, r] = self.skier.boots.map(|k| self.world.bodies[k].x);
        let m = (l + r) * 0.5;
        let n = self.world.snow.terrain.normal(m.x, m.y);
        det::acos(b.rot().col(2).dot(n).clamp(-1.0, 1.0)).to_degrees()
    }

    /// Position in the field's own coordinates of a world point.
    pub fn to_field(&self, p: Vec3) -> Vec3 {
        match &self.world.snow.terrain {
            Terrain::Field { origin, .. } => p - *origin,
            _ => p,
        }
    }

    /// The body whose pose the camera follows.
    pub fn trunk(&self) -> BodyId {
        self.skier.trunk
    }
}

/// ½ρC_dA (kg/m) of the skier upright: ρ 1.0 kg/m³ (≈ 2000 m), C_dA
/// 0.5 m² (docs/constants.md).
pub const AIR_K: f64 = 0.25;

/// Effort levels: (iteration budget, accept tolerance m/s).
pub const EFFORT: [(usize, f64); 3] = [(6, 0.05), (4, 1.0), (3, 3.0)];

/// Upright assist stiffness (N·m/rad) and damping (N·m·s/rad). Rider v2
/// (2026-12-11): 30000/3000 → 6000/1340 (same damping ratio). At 30000 the
/// assist, an external torque ~50× gravity's at a 30° lean, swung a leaned
/// body upright over its pinned feet faster than the legs could follow:
/// the feet were driven into the snow (2–3 g) and the skier launched at
/// the end of every turn. `UPK` scales both (c by its root), `UPCAP` caps
/// the torque, for tests.
pub const UPRIGHT_K: f64 = 6000.0;
pub const UPRIGHT_C: f64 = 1340.0;
/// Heading hold (N·m/rad): the trunk turns with the skis.
pub const UPRIGHT_K_YAW: f64 = 3000.0;

fn sq(v: f64) -> f64 {
    v * v
}
