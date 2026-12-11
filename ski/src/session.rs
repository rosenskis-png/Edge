//! One run on an area (0018): two skis bound to boots, a point-mass body on
//! collinear legs, the brain, and air drag. Stepped one physics step at a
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
use edge_core::stance::{Stance, StanceLeg, StanceParams};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::{SystemId, World};

use crate::brain::{Brain, Input, Sense};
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

pub struct Session {
    pub world: World,
    pub area: Arc<Area>,
    pub skis: [SkiModel; 2],
    pub contacts: [SystemId; 2],
    pub boots: [BodyId; 2],
    pub body: BodyId,
    pub stance: SystemId,
    pub drag: SystemId,
    pub brain: Brain,
    pub input: Input,
    pub mass: f64,
    pub r_sc: f64,
    pub fallen: Option<&'static str>,
    pub failed: bool,
    pub last: StepInfo,
    pub steps: u64,
    /// Seconds a fall condition has held.
    fall_t: f64,
}

/// The leg's lower end in the boot (m above its centre): at the sole, so
/// the axial force's line passes through the ski's centre line and only
/// the capped transverse moment edges the ski.
const KNEE: f64 = -0.10;
const HALF_STANCE: f64 = 0.08;
const BODY_MASS: f64 = 67.0;
const BOOT_MASS: f64 = 6.7;

impl Session {
    pub fn new(area: Arc<Area>, snow_k: u32, ski: &str, fid: Fidelity) -> Self {
        let mut world = World::new(fid.h);
        world.newton.tol_velocity = COLUMN_NEWTON_TOL;
        world.newton.tol_residual = COLUMN_NEWTON_TOL;
        world.newton.chord = COLUMN_CHORD;
        if std::env::var("DEBUG").is_ok() {
            world.jump_report = Some(Vec::new());
        }
        let terrain = Terrain::field(Vec3::ZERO, Arc::new(area.field.clone()));
        let (sx, sy, _) = area.start;
        // The skis' frame: along the fall line at the start, on the snow.
        let (gx, gy) = area.field.gradient(sx, sy);
        let down = Vec3::new(-gx, -gy, 0.0);
        let down = if down.norm() > 1e-6 { down * (1.0 / down.norm()) } else { Vec3::X };
        let n = Vec3::new(-gx, -gy, 1.0);
        let n = n * (1.0 / n.norm());
        // Start 50° off the fall line: moving, but slowly.
        let across = n.cross(down);
        let a0 = std::env::var("START_ANGLE").map_or(50.0_f64, |v| v.parse().unwrap_or(50.0)).to_radians();
        let fwd = down * det::cos(a0) + across * det::sin(a0);
        let fwd = (fwd - n * fwd.dot(n)) * (1.0 / fwd.norm());
        let rot = Mat3::from_cols(fwd, n.cross(fwd), n);
        let base = Vec3::new(sx, sy, area.field.height(sx, sy));
        let disc = Discretization { element_length: fid.element, max_turn: 0.3, station_spacing: 0.04 };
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
                    gap = gap.min(q.z - area.field.height(q.x, q.y));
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
        let mut knee_mid = Vec3::ZERO;
        for s in &skis {
            let (toe, heel) = (s.toe.expect("binding"), s.heel.expect("binding"));
            let (bt, bh) = (s.bodies[toe.node], s.bodies[heel.node]);
            let (tw, hw) = (world.bodies[bt].point(toe.local), world.bodies[bh].point(heel.local));
            let centre = (tw + hw) * 0.5 + rot.mul_vec(Vec3::new(0.0, 0.0, 0.1));
            let b = world.add_body(Body::new("boot", BOOT_MASS, box_inertia(BOOT_MASS, [0.3, 0.12, 0.2]), centre, q));
            let states = world.states();
            joints.push(Joint6::at_rest(b, &states[b], bt, &states[bt], tw, &rot, kb(BINDING_K), cb(kb(BINDING_K))));
            joints.push(Joint6::at_rest(b, &states[b], bh, &states[bh], hw, &rot, kb(HEEL_K_LONG), cb(kb(HEEL_K_LONG))));
            knee_mid += (centre + rot.mul_vec(Vec3::new(0.0, 0.0, KNEE))) * 0.5;
            boots.push(b);
        }
        world.add_system(Box::new(Joints::new("binding", joints)));
        let l0 = 0.88;
        let com = knee_mid + n * l0;
        let body = world.add_body(Body::new("skier", BODY_MASS, Mat3::diag(Vec3::new(1.8, 1.8, 1.8)), com, q));
        let mass = BODY_MASS + 2.0 * BOOT_MASS + skis.iter().map(|s| s.bodies.iter().map(|&b| world.bodies[b].mass).sum::<f64>()).sum::<f64>();
        let mut sp = StanceParams::expert(BODY_MASS);
        // Lengths from the sole; lateral and fore stiffness for a roll
        // compliance of about 2 kN·m/rad at this length (0018).
        (sp.len_min, sp.len_max, sp.k_lat, sp.c_lat, sp.k_fore, sp.c_fore) = (0.55, 1.02, 3000.0, 300.0, 4000.0, 250.0);
        let off = std::env::var("OFF").unwrap_or_default();
        if off.contains("rot") {
            (sp.k_rot, sp.c_rot) = (0.0, 0.0);
        }
        if off.contains("lat") {
            (sp.k_lat, sp.c_lat, sp.k_fore, sp.c_fore) = (0.0, 0.0, 0.0, 0.0);
        }
        if let Ok(c) = std::env::var("MROLL") {
            sp.m_roll = c.parse().unwrap();
        }
        if let Ok(c) = std::env::var("KLAT") {
            sp.k_lat = c.parse().unwrap();
        }
        if let Ok(c) = std::env::var("CAX") {
            sp.c_axial = c.parse().unwrap();
        }
        let legs = boots
            .iter()
            .enumerate()
            .map(|(k, &b)| {
                let off = if k == 0 { HALF_STANCE } else { -HALF_STANCE };
                StanceLeg { body, boot: b, knee: Vec3::new(0.0, 0.0, KNEE), target: Vec3::new(0.03, -off, 0.0), goal: 0.5 * BODY_MASS * 9.81, yaw: 0.0, roll: 0.0, p: sp }
            })
            .collect();
        let stance = world.add_system(Box::new(Stance { legs }));
        let drag = world.add_system(Box::new(Drag { body, cda: 0.5 }));
        let r_sc = skis[0].profile.sidecut_radius();
        let mut cs = contacts.into_iter();
        let c0 = world.add_system(Box::new(cs.next().unwrap()));
        let c1 = world.add_system(Box::new(cs.next().unwrap()));
        let mut it = skis.into_iter();
        let skis = [it.next().unwrap(), it.next().unwrap()];
        Self { world, area, skis, contacts: [c0, c1], boots: [boots[0], boots[1]], body, stance, drag, brain: { let mut b = Brain::new(); b.p.half_stance = HALF_STANCE; b }, input: Input::default(), mass, r_sc, fallen: None, failed: false, last: StepInfo::default(), steps: 0, fall_t: 0.0 }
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
        let st = self.world.system::<Stance>(self.stance);
        let legs = [st.legs[0].read(&states[self.body], &states[self.boots[0]]), st.legs[1].read(&states[self.body], &states[self.boots[1]])];
        let soles: Vec<(Vec3, Vec3)> = self.boots.iter().map(|&b| {
            let s = &states[b];
            let r = s.r.mul_vec(Vec3::new(0.0, 0.0, -0.1));
            (s.x + r, s.v + s.w.cross(r))
        }).collect();
        let body = &states[self.body];
        let sense = Sense {
            h: self.world.h(),
            com: body.x,
            com_v: body.v,
            body_rot: body.r,
            n: self.normal(),
            support: (soles[0].0 + soles[1].0) * 0.5,
            support_v: (soles[0].1 + soles[1].1) * 0.5,
            boot_rot: [states[self.boots[0]].r, states[self.boots[1]].r],
            legs,
            load: [self.load(0), self.load(1)],
            columns: [self.contact(0).last_columns as u32, self.contact(1).last_columns as u32],
            r_sc: self.r_sc,
            mass: BODY_MASS,
        };
        let inp = self.input;
        let mut legs_now = self.world.system::<Stance>(self.stance).legs.clone();
        self.brain.control(&sense, &inp, &mut legs_now);
        self.world.system_mut::<Stance>(self.stance).legs = legs_now;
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
                    for (k, l) in sense.legs.iter().enumerate() {
                        let leg = &self.world.system::<Stance>(self.stance).legs[k];
                        eprintln!("leg {k}: len {:.3} axial {:.0} asked {:?} given {:?} rot {:.1} target {:?} goal {:.0} yaw {:.3}", l.d.norm(), l.axial, l.m_asked, l.m_given, l.rot, leg.target, leg.goal, leg.yaw);
                    }
                    let b = &self.world.bodies[self.body];
                    eprintln!("body v {:?} w {:?}", b.v, b.w);
                }
                self.failed = true;
                return false;
            }
        }
        self.steps += 1;
        self.observe_fall(&sense);
        true
    }

    /// Falls are only observed (0018): the centre of mass near the snow, or
    /// far outside the skis for long enough.
    fn observe_fall(&mut self, s: &Sense) {
        if self.fallen.is_some() {
            return;
        }
        let b = &self.world.bodies[self.body];
        let above = (b.x.z - self.world.snow.terrain.height(b.x.x, b.x.y)) * s.n.z;
        let tilt = (self.brain.out.theta - 0.5 * (self.brain.out.edge[0] + self.brain.out.edge[1])).abs();
        let bad = above < 0.35 || tilt > 1.1;
        self.fall_t = if bad { self.fall_t + s.h } else { 0.0 };
        if self.fall_t > 0.15 {
            self.fallen = Some(if above < 0.35 { "down" } else { "thrown" });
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
