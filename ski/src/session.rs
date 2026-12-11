//! One run on an area (0018): two skis bound to boots, a rigid trunk on two
//! legs (`skier::Legs`), the brain, and air drag. Stepped one physics step at a
//! time; everything the client draws is read from here.

use std::sync::Arc;

use edge_bench::rig::{BINDING_BETA, BINDING_K, BINDING_KR, BOOT_SOLE, COLUMN_CHORD, COLUMN_NEWTON_TOL, HEEL_K_LONG};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::body::{Body, BodyId, BodyState, Wrench};
use edge_core::forward_terms;
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Real, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile};
use edge_core::snow::{Columns, Snow, Snowpack, Terrain};
use edge_core::skier::{Leg, LegParams, Legs};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::{SystemId, World};

use crate::brain::{Brain, Input, Sense};
use crate::platform::{Hold, Rotary, Width};
use crate::terrain::Area;

/// Air drag on the body: ½ρ·C_dA·|v|·v, C_dA 0.5 m² (an upright skier;
/// tucked about 0.25). Physics, not an assist.
#[derive(Clone, Debug)]
pub struct Drag {
    pub body: BodyId,
    pub cda: f64,
}

impl Drag {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let v = s[0].v;
        let sp = (v.dot(v) + T::cst(1e-6)).sqrt();
        out[0] = Wrench { f: v * (sp * (-0.5 * 1.2 * self.cda)), t: Vec3::zero() };
    }
}

impl ForceSystem for Drag {
    fn name(&self) -> &str {
        "drag"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::one(self.body)
    }
    forward_terms!();
}

/// The ski-first build's snows (unsourced: the 0018 departure ledger).
/// Crush-front snows tuned to sink about 1–2 cm (0) and 3–4 cm (1) under
/// a standing skier.
pub fn snow(k: u32) -> Snowpack {
    match k {
        1 => edge_bench::probe::soft_snow(1),
        2 => Snowpack::federolf_soft(),
        3 => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        4 => Snowpack::mossner("Soft H_V 0.003 (ski-first, unsourced)", 3.0e6),
        _ => edge_bench::probe::soft_snow(0),
    }
}

/// How finely the run is resolved (0018 "Cost").
#[derive(Clone, Copy, Debug)]
pub struct Fidelity {
    pub cell: f64,
    pub ring: f64,
    pub element: f64,
    pub h: f64,
}

impl Default for Fidelity {
    fn default() -> Self {
        Self { cell: 10e-3, ring: 0.04, element: 0.3, h: 2e-3 }
    }
}

/// What one step did.
#[derive(Clone, Copy, Debug, Default)]
pub struct StepInfo {
    pub iters: u32,
    pub solves: u32,
    pub columns: [u32; 2],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Log {
    pub hold: [f64; 2],
    pub hold_raw: [f64; 2],
    pub roll: [f64; 2],
    pub side: [f64; 2],
    pub pitch: [f64; 2],
    /// The width bar's tension (N, + pulling the feet together).
    pub width: f64,
}

pub struct Session {
    pub world: World,
    pub area: Arc<Area>,
    pub skis: [SkiModel; 2],
    pub contacts: [SystemId; 2],
    pub boots: [BodyId; 2],
    /// The platform (the skier's mass, the legs' hips) and the upper body
    /// (its yaw inertia, the rotary effort's reaction).
    pub body: BodyId,
    pub torso: BodyId,
    pub stance: SystemId,
    pub hold: SystemId,
    pub rotary: SystemId,
    pub width: SystemId,
    pub drag: SystemId,
    pub brain: Brain,
    pub input: Input,
    pub mass: f64,
    pub r_sc: f64,
    pub fallen: Option<&'static str>,
    pub failed: bool,
    pub last: StepInfo,
    pub steps: u64,
    /// Seconds a fall condition has held, and the hold saturated.
    fall_t: f64,
    sat_t: f64,
    /// The hold's work and the logs (0018 platform): hold roll and pitch
    /// torque (N·m), each foot's roll torque against the platform (N·m) and
    /// sideways force (the adductor demand, N).
    pub hold_work: f64,
    pub log: Log,
}

/// The platform's layout: hips beside its centre of mass, hip to ankle
/// (the boot's centre) at mid-stroke, half the skis' spacing (m); the
/// platform and the upper body's yaw inertia (kg, kg·m²).
const HIP_HALF: f64 = 0.11;
const LEG: f64 = 0.80;
const HALF_STANCE: f64 = 0.11;
const PLATFORM_MASS: f64 = 57.0;
const TORSO_MASS: f64 = 10.0;
const TORSO_YAW: f64 = 1.8;
const BOOT_MASS: f64 = 7.0;

fn envf(k: &str, d: f64) -> f64 {
    std::env::var(k).map_or(d, |v| v.parse().unwrap())
}

impl Session {
    pub fn new(area: Arc<Area>, snow_k: u32, ski: &str, fid: Fidelity) -> Self {
        let (sx, sy, _) = area.start;
        let a0 = envf("START_ANGLE", 50.0).to_radians();
        Self::new_at(area, snow_k, ski, fid, (sx, sy), a0)
    }

    /// A run started at `(sx, sy)`, `a0` (rad) off the fall line (+ left).
    pub fn new_at(area: Arc<Area>, snow_k: u32, ski: &str, fid: Fidelity, start: (f64, f64), a0: f64) -> Self {
        let mut world = World::new(fid.h);
        world.newton.tol_velocity = COLUMN_NEWTON_TOL;
        world.newton.tol_residual = COLUMN_NEWTON_TOL;
        world.newton.chord = COLUMN_CHORD && std::env::var("NOCHORD").is_err();
        // The flight build's speed settings (opt-in in the core): a looser
        // tolerance, an iteration budget, a looser line search, wider frozen
        // column lists.
        // The flight build's tolerance (1e-3 m/s): 1.9 Newton iterations a
        // step against 5.6 at the column benches' 1e-7.
        let _ = COLUMN_NEWTON_TOL;
        world.newton.tol_velocity = envf("TOL", 1e-3);
        world.newton.tol_residual = envf("TOL", 1e-3);
        world.newton.accept_after = envf("ACCEPT", 0.0) as usize;
        world.newton.accept_tol = envf("ACCEPT_TOL", 0.05);
        world.newton.line_c2 = envf("C2", 0.25);
        if let Ok(f) = std::env::var("FREEZE") {
            let m: f64 = f.parse().unwrap();
            edge_core::ski::columns::set_freeze(m * 1e-6, 3.0 * m * 1e-6);
        }
        if std::env::var("DEBUG").is_ok() {
            world.jump_report = Some(Vec::new());
        }
        let terrain = if std::env::var("PLANE").is_ok() {
            let (sx, sy) = start;
            let (gx, _) = area.field.gradient(sx, sy);
            Terrain::slope(Vec3::new(sx, sy, area.field.height(sx, sy)), det::atan(gx), vec![])
        } else {
            Terrain::field(Vec3::ZERO, Arc::new(area.field.clone()))
        };
        let plane = terrain.clone();
        let (sx, sy) = start;
        // The skis' frame: along the fall line at the start, on the snow.
        let (gx, gy) = area.field.gradient(sx, sy);
        let down = Vec3::new(-gx, -gy, 0.0);
        let down = if down.norm() > 1e-6 { down * (1.0 / down.norm()) } else { Vec3::X };
        let n = Vec3::new(-gx, -gy, 1.0);
        let n = n * (1.0 / n.norm());
        // Start 50° off the fall line: moving, but slowly.
        let across = n.cross(down);
        let fwd = down * det::cos(a0) + across * det::sin(a0);
        let fwd = (fwd - n * fwd.dot(n)) * (1.0 / fwd.norm());
        let rot = Mat3::from_cols(fwd, n.cross(fwd), n);
        let base = Vec3::new(sx, sy, area.field.height(sx, sy));
        let disc = Discretization { element_length: fid.element, max_turn: std::env::var("TURN").map_or(0.08, |v| v.parse().unwrap()), station_spacing: envf("STATION", 40.0) * 1e-3 };
        let cs = ColumnSettings { ring_spacing: fid.ring, ..ColumnSettings::default() };
        let mut skis = Vec::new();
        let mut contacts = Vec::new();
        for dy in [HALF_STANCE, -HALF_STANCE] {
            let profile = SkiProfile::new(mossner_ski(ski));
            let s_mount = profile.s_mount();
            let origin = base + rot.mul_vec(Vec3::new(-s_mount, dy, 0.05));
            let s = SkiModel::build(&mut world, profile, disc, Placement { origin, rot }, Some(BOOT_SOLE));
            let c = ColumnContact::new(&s, cs);
            let states = world.states();
            let mut gap = f64::INFINITY;
            for (k, st) in c.stations().iter().enumerate() {
                let (p, r) = st.pose(&states[s.bodies[st.node]], &states[s.bodies[st.node + 1]]);
                for v in &c.sections()[k].verts {
                    let q = p + r.mul_vec(Vec3::new(0.0, v[0], v[1]));
                    gap = gap.min(q.z - plane.height(q.x, q.y));
                }
            }
            let shift = Vec3::new(0.0, 0.0, -(gap - 1e-5));
            for &b in &s.bodies {
                world.bodies[b].x += shift;
            }
            let mut s = s;
            s.placement = Placement { origin: origin + shift, rot };
            skis.push(s);
            contacts.push(c);
        }
        world.snow = Snow::new(terrain, snow(snow_k));
        world.snow.columns = Columns::new(fid.cell);
        // Boots and bindings.
        let box_inertia = |m: f64, l: [f64; 3]| Mat3::diag(Vec3::new(m * (l[1] * l[1] + l[2] * l[2]) / 12.0, m * (l[0] * l[0] + l[2] * l[2]) / 12.0, m * (l[0] * l[0] + l[1] * l[1]) / 12.0));
        let q = Quat::from_mat(&rot);
        let mut boots = Vec::new();
        let mut joints = Vec::new();
        let kb = |kx: f64| [kx, BINDING_K, BINDING_K, BINDING_KR, BINDING_KR, BINDING_KR];
        let cb = |k: [f64; 6]| k.map(|x| x * BINDING_BETA);
        let mut mid = Vec3::ZERO;
        let mut ankles = Vec::new();
        let noboot = std::env::var("BOOTS").is_err();
        for s in &skis {
            let (toe, heel) = (s.toe.expect("binding"), s.heel.expect("binding"));
            let (bt, bh) = (s.bodies[toe.node], s.bodies[heel.node]);
            let (tw, hw) = (world.bodies[bt].point(toe.local), world.bodies[bh].point(heel.local));
            let centre = (tw + hw) * 0.5 + rot.mul_vec(Vec3::new(0.0, 0.0, 0.1));
            mid += centre * 0.5;
            if noboot {
                // No boot body: the leg ends on the rod's body under the toe
                // piece, at the boot's centre (the stiff bindings and the
                // light boot were the solve's stiffest part).
                let st = &world.bodies[bt];
                ankles.push(st.q.to_mat().tmul_vec(centre - st.x));
                boots.push(bt);
                continue;
            }
            ankles.push(Vec3::ZERO);
            let b = world.add_body(Body::new("boot", BOOT_MASS, box_inertia(BOOT_MASS, [0.3, 0.12, 0.2]), centre, q));
            let states = world.states();
            joints.push(Joint6::at_rest(b, &states[b], bt, &states[bt], tw, &rot, kb(BINDING_K), cb(kb(BINDING_K))));
            joints.push(Joint6::at_rest(b, &states[b], bh, &states[bh], hw, &rot, kb(HEEL_K_LONG), cb(kb(HEEL_K_LONG))));
            boots.push(b);
        }
        if !joints.is_empty() {
            world.add_system(Box::new(Joints::new("binding", joints)));
        }
        // The platform (the user's picture): one body carrying the skier's
        // mass, hips either side of its centre of mass; each foot (the boot)
        // on a capped six-axis impedance (`skier::Legs`, exact Jacobians):
        // stiff fore-aft and sideways (locked width), stiff yaw, a capped
        // edging roll, a compliant capped pitch, and a goal force over a soft
        // spring along the platform's z.
        let com = mid + Vec3::Z * LEG;
        let qp = Quat::from_mat(&Mat3::from_cols(Vec3::new(fwd.x, fwd.y, 0.0) * (1.0 / (fwd.x * fwd.x + fwd.y * fwd.y).sqrt()), Vec3::Z.cross(Vec3::new(fwd.x, fwd.y, 0.0)) * (1.0 / (fwd.x * fwd.x + fwd.y * fwd.y).sqrt()), Vec3::Z));
        let body = world.add_body(Body::new("platform", PLATFORM_MASS, box_inertia(PLATFORM_MASS, [0.25, 0.35, 0.9]), com, qp));
        let torso = world.add_body(Body::new("upper body", TORSO_MASS, Mat3::diag(Vec3::new(0.3, 0.3, TORSO_YAW)), com, qp));
        {
            let states = world.states();
            let pr = states[body].r;
            let kt = [1e5, 1e5, 1e5, 1e4, 1e4, 0.0];
            let ct = [2e3, 2e3, 2e3, 100.0, 100.0, 0.0];
            world.add_system(Box::new(Joints::new("waist", vec![Joint6::at_rest(body, &states[body], torso, &states[torso], com, &pr, kt, ct)])));
        }
        let carried = PLATFORM_MASS + TORSO_MASS;
        let mass = carried + 2.0 * BOOT_MASS + skis.iter().map(|s| s.bodies.iter().map(|&b| world.bodies[b].mass).sum::<f64>()).sum::<f64>();
        let mut lp = LegParams::expert(carried);
        // Sideways: a soft capped actuator the driver aims (the crossover,
        // 0018's long leg / short leg); the width is held by the bar.
        lp.k = [4.0e4, envf("KY", 3000.0), 1500.0, 1500.0, 300.0, 3.0e3];
        lp.c = [1.5e3, envf("CY", 600.0), 600.0, 30.0, 40.0, 60.0];
        lp.limit = [3000.0, envf("FY", 600.0), 15.0 * carried, 120.0, 150.0, 300.0];
        lp.len_min = 0.55;
        lp.len_max = 0.95;
        let states = world.states();
        let legs: Vec<Leg> = boots
            .iter()
            .enumerate()
            .map(|(k, &b)| {
                let side = if k == 0 { 1.0 } else { -1.0 };
                let hip = Vec3::new(0.0, side * HIP_HALF, 0.0);
                let (sa, sb) = (&states[body], &states[b]);
                let ankle = ankles[k];
                let target_pos = sa.r.tmul_vec(sb.x + sb.r.mul_vec(ankle) - (sa.x + sa.r.mul_vec(hip)));
                Leg { body, boot: b, hip, ankle, target_pos, target_rot: sa.r.transpose().mul(&sb.r), preload: 0.5 * carried * 9.81, p: lp }
            })
            .collect();
        let width = {
            let (a, b) = (boots[0], boots[1]);
            let (pa, pb) = (ankles[0], ankles[1]);
            let w0 = ((states[b].x + states[b].r.mul_vec(pb)) - (states[a].x + states[a].r.mul_vec(pa))).norm();
            world.add_system(Box::new(Width { a, b, pa, pb, w0, k: 4.0e4, c: 1.5e3 }))
        };
        let stance = world.add_system(Box::new(Legs { legs }));
        let hold = world.add_system(Box::new(Hold { body, up: Vec3::Z, roll_axis: Vec3::new(fwd.x, fwd.y, 0.0) * (1.0 / (fwd.x * fwd.x + fwd.y * fwd.y).sqrt()), pitch_axis: Vec3::Z.cross(Vec3::new(fwd.x, fwd.y, 0.0)) * (1.0 / (fwd.x * fwd.x + fwd.y * fwd.y).sqrt()), k: envf("HOLDK", 1500.0), c: envf("HOLDC", 500.0), cap_roll: envf("HOLDCAP", 250.0), cap_pitch: envf("HOLDCAP", 250.0) }));
        let rotary = world.add_system(Box::new(Rotary { platform: body, torso, effort: 0.0, k: 20.0, c: 10.0 }));
        let drag = world.add_system(Box::new(Drag { body, cda: 0.5 }));
        let r_sc = skis[0].profile.sidecut_radius();
        let mut cs = contacts.into_iter();
        let c0 = world.add_system(Box::new(cs.next().unwrap()));
        let c1 = world.add_system(Box::new(cs.next().unwrap()));
        let mut it = skis.into_iter();
        let skis = [it.next().unwrap(), it.next().unwrap()];
        Self { world, area, skis, contacts: [c0, c1], boots: [boots[0], boots[1]], body, torso, stance, hold, rotary, width, drag, brain: Brain::new(), input: Input::default(), mass, r_sc, fallen: None, failed: false, last: StepInfo::default(), steps: 0, fall_t: 0.0, sat_t: 0.0, hold_work: 0.0, log: Log::default() }
    }

    pub fn contact(&self, k: usize) -> &ColumnContact {
        self.world.system::<ColumnContact>(self.contacts[k])
    }

    pub fn load(&self, k: usize) -> f64 {
        self.contact(k).reports().iter().map(|r| r.load).sum()
    }

    /// The snow's normal under the body.
    pub fn normal(&self) -> Vec3 {
        let b = &self.world.bodies[self.body];
        self.world.snow.terrain.normal(b.x.x, b.x.y)
    }

    pub fn speed(&self) -> f64 {
        self.world.bodies[self.body].v.norm()
    }

    /// The brain reads, then one physics step.
    pub fn step(&mut self) -> bool {
        if self.failed {
            return false;
        }
        let states = self.world.states();
        let body = &states[self.body];
        let legs_now = self.world.system::<Legs>(self.stance).legs.clone();
        let stroke = [0, 1].map(|k| {
            let l = &legs_now[k];
            let (h, a) = l.ends(body, &states[l.boot]);
            -body.r.tmul_vec(a - h).z
        });
        let sense = Sense {
            h: self.world.h(),
            v: body.v,
            w: body.w,
            support_v: (states[self.boots[0]].v + states[self.boots[1]].v) * 0.5,
            com: body.x,
            support: {
                let base = |k: usize| {
                    let l = &legs_now[k];
                    let sb = &states[l.boot];
                    sb.x + sb.r.mul_vec(l.ankle) + sb.r.col(2) * (-crate::brain::BASE_BELOW)
                };
                (base(0) + base(1)) * 0.5
            },
            rot: body.r,
            n: self.normal(),
            stroke,
            boot_rot: [states[self.boots[0]].r, states[self.boots[1]].r],
            columns: [self.contact(0).last_columns as u32, self.contact(1).last_columns as u32],
            hold: self.log.hold_raw,
            mass: PLATFORM_MASS + TORSO_MASS,
        };
        let inp = self.input;
        let mut legs_now = legs_now;
        let mut hold = self.world.system::<Hold>(self.hold).clone();
        let mut rotary = self.world.system::<Rotary>(self.rotary).clone();
        if std::env::var("NOBRAIN").is_err() {
            self.brain.control(&sense, &inp, &mut legs_now, &mut hold, &mut rotary);
        }
        self.world.system_mut::<Legs>(self.stance).legs = legs_now;
        *self.world.system_mut::<Hold>(self.hold) = hold;
        *self.world.system_mut::<Rotary>(self.rotary) = rotary;
        match self.world.step_retry(RETRY_DEPTH) {
            Ok((s, solves)) => {
                self.last = StepInfo { iters: s.iterations as u32, solves: solves as u32, columns: [self.contact(0).last_columns as u32, self.contact(1).last_columns as u32] };
            }
            Err(e) => {
                if std::env::var("DEBUG").is_ok() {
                    eprintln!("step failed: {e:?}");
                    if let Some(r) = &self.world.jump_report {
                        for l in r {
                            eprintln!("  jump: {l}");
                        }
                    }
                    let b = &self.world.bodies[self.body];
                    eprintln!("body v {:?} w {:?}", b.v, b.w);
                }
                self.failed = true;
                return false;
            }
        }
        self.steps += 1;
        self.record();
        self.observe_fall(&sense);
        true
    }

    /// The logs after a step: the hold's torques and work, each foot's roll
    /// torque and sideways force against the platform.
    fn record(&mut self) {
        let states = self.world.states();
        let b = &states[self.body];
        let hold = self.world.system::<Hold>(self.hold);
        let (rr, rp, tr, tp) = hold.torques(b);
        self.hold_work += (tr * b.w.dot(hold.roll_axis) + tp * b.w.dot(hold.pitch_axis)).abs() * self.world.h();
        let legs = &self.world.system::<Legs>(self.stance).legs;
        let mut roll = [0.0; 2];
        let mut side = [0.0; 2];
        let mut pitch = [0.0; 2];
        for (k, l) in legs.iter().enumerate() {
            let (wa, _) = l.wrench(b, &states[l.boot]);
            // The torque on the boot about the platform's x, and the force
            // along its y (on the boot).
            let (_, wb) = l.wrench(b, &states[l.boot]);
            roll[k] = wb.t.dot(b.r.col(0));
            pitch[k] = wb.t.dot(b.r.col(1));
            side[k] = -wa.f.dot(b.r.col(1));
        }
        self.log = Log { hold: [tr, tp], hold_raw: [rr, rp], roll, side, pitch, width: { let w = self.world.system::<Width>(self.width); w.tension(&states[w.a], &states[w.b]) } };
    }

    /// Falls are only observed (0018): the centre of mass near the snow, or
    /// far outside the skis for long enough.
    fn observe_fall(&mut self, s: &Sense) {
        if self.fallen.is_some() {
            return;
        }
        let b = &self.world.bodies[self.body];
        let above = (b.x.z - self.world.snow.terrain.height(b.x.x, b.x.y)) * s.n.z;
        self.fall_t = if above < 0.35 { self.fall_t + s.h } else { 0.0 };
        if self.fall_t > 0.15 {
            self.fallen = Some("down");
        }
        // The hold stands in for the body's balance: held at its cap for
        // 0.3 s or more, the skier would have fallen.
        let cap = self.world.system::<Hold>(self.hold).cap_roll;
        let sat = self.log.hold_raw[0].abs() > cap || self.log.hold_raw[1].abs() > cap;
        self.sat_t = if sat { self.sat_t + s.h } else { 0.0 };
        if self.sat_t >= 0.3 && self.world.t > 2.0 {
            self.fallen = Some("off balance");
        }
        let (x0, x1) = self.area.field.extent();
        if b.x.x < x0[0] + 5.0 || b.x.x > x0[1] - 5.0 || b.x.y < x1[0] + 5.0 || b.x.y > x1[1] - 5.0 {
            self.fallen = Some("left the area");
        }
        for t in &self.area.trees {
            let (dx, dy) = (b.x.x - t[0], b.x.y - t[1]);
            if dx * dx + dy * dy < 0.25 {
                self.fallen = Some("tree");
            }
        }
    }
}
