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
pub const SNOWS: [&str; 6] = ["groomed (Mössner H_V 1)", "Stuben piste (Mössner)", "soft piste (Federolf)", "average piste (Federolf)", "hard piste (Federolf)", "hard (Mössner H_V 10)"];

pub fn snowpack(k: u32) -> Snowpack {
    match k {
        1 => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        2 => Snowpack::federolf_soft(),
        3 => Snowpack::federolf_average(),
        4 => Snowpack::federolf_hard(),
        5 => Snowpack::hard_piste(),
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

#[derive(Clone, Debug, PartialEq)]
pub struct Config {
    pub seed: u64,
    /// Index into [`SNOWS`].
    pub snow: u32,
    /// "gs" or "ca" (Mössner 2014's GS and carver skis).
    pub ski: &'static str,
    /// Speed (m/s) at the launch, straight down the run.
    pub speed: f64,
}

impl Default for Config {
    fn default() -> Self {
        Self { seed: 1, snow: 0, ski: "ca", speed: 10.0 }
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
            k: [3.0e4, 3.0e4, 3.0e4, 8.0e3, 8.0e3, 1.5e3],
            c: [1.6e3, 1.6e3, 1.6e3, 4.0e2, 4.0e2, 60.0],
            cap: [1.0 * w, 1.0 * w, 2.5 * w, 300.0, 300.0, 60.0],
        },
        binding: BindingSpec { k: BINDING_K, k_heel_long: HEEL_K_LONG, kr: BINDING_KR, beta: BINDING_BETA, sole: BOOT_SOLE },
    }
}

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
    -det::atan2(np.cross(zp).dot(x), np.dot(zp))
}

impl Session {
    pub fn new(cfg: Config) -> Self {
        let run = terrain::generate(cfg.seed);
        let field = Arc::new(run.field.clone());
        let pack = snowpack(cfg.snow);
        // World origin at the start point, on the snow.
        let (x0, y0) = (terrain::START_X, run.centre[(terrain::START_X / terrain::SPACING) as usize] + 0.5 * terrain::WIDTH);
        let z0 = field.height(x0, y0);
        let terrain = Terrain::field(Vec3::new(-x0, -y0, -z0), field.clone());
        let mut world = World::new(H_LEVELS[0]);
        world.newton.tol_velocity = COLUMN_NEWTON_TOL;
        world.newton.tol_residual = COLUMN_NEWTON_TOL;
        world.newton.chord = COLUMN_CHORD;
        world.recentre = Some(32.0);
        let n = terrain.normal(0.0, 0.0);
        // Heading: down the run (+x) in the snow's plane.
        let fx = Vec3::X - n * n.x;
        let fx = fx * (1.0 / fx.norm());
        let rot = Mat3::from_cols(fx, n.cross(fx), n);
        let rp = RiderParams::default();
        let design = mossner_ski(cfg.ski);
        let mut skis = Vec::new();
        let mut contacts = Vec::new();
        for side in [1.0, -1.0] {
            let profile = SkiProfile::new(design.clone());
            let s_mount = profile.s_mount();
            let origin = rot.mul_vec(Vec3::new(-s_mount, 0.5 * side * rp.stance, 0.05));
            let ski = SkiModel::build(&mut world, profile, Discretization::default(), Placement { origin, rot }, Some(BOOT_SOLE));
            let contact = ColumnContact::new(&ski, ColumnSettings::default());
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
        world.add_system(Box::new(AirDrag { body: skier.trunk, k: AIR_K }));
        let contacts: Vec<SystemId> = contacts.into_iter().map(|c| world.add_system(Box::new(c))).collect();
        world.snow = Snow::new(terrain, pack.clone());
        world.snow.columns = Columns::new(pack.column_cell());
        let carried = skier.mass(&world) + skis.iter().map(|s| s.mass(&world)).sum::<f64>();
        let skis: [SkiModel; 2] = skis.try_into().unwrap_or_else(|_| unreachable!());
        let settle_steps = (SETTLE / H_LEVELS[0]).round() as u64;
        let mut s = Self { world, skis, contacts: [contacts[0], contacts[1]], skier, rider: Rider::new(rp), run, field, pack, cfg, cmd: Commands::default(), steps: 0, carried, level: 0, up_since: 0.0, settle_steps, launched: false, failed: None, last: StepRow::default() };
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
        let cmd = if self.launched { self.cmd } else { Commands::default() };
        let targets = self.rider.update(&senses, &cmd);
        for (leg, t) in self.skier.legs_mut(&mut self.world).legs.iter_mut().zip(targets) {
            leg.target = t;
        }
        let h = self.world.h();
        match self.world.step_retry(RETRY_DEPTH) {
            Ok((st, solves)) => {
                self.steps += 1;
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

    /// The trunk's height (m) above the undisturbed snow, along the normal.
    pub fn trunk_height(&self) -> f64 {
        let p = self.world.bodies[self.skier.trunk].x;
        let t = &self.world.snow.terrain;
        (p.z - t.height(p.x, p.y)) * t.normal(p.x, p.y).z
    }

    /// Whether the skier is down: the trunk within 0.45 m of the snow.
    pub fn fallen(&self) -> bool {
        self.trunk_height() < 0.45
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
