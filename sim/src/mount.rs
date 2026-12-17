// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
use edge_core::body::{Body, BodyId, BodyState, Wrench};
use edge_core::forward_terms;
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Real, Vec3, det};
use edge_core::ski::{
    ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile,
};

use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::{SystemId, World};

use crate::{Input, Start};
use edge_core::obstacle::{ObstacleContact, SkiSampling};
use edge_core::ski::{EdgeTune, Plate, SkiDesign, base};
use std::collections::VecDeque;
// Binding, air and CA/GS measured tables from bench/src/{rig,sledge}.rs
// cf01b4e. These are the constructors called by 7071c29.
const BOOT_SOLE: f64 = 0.31;
const BINDING_K: f64 = 2.0e6;
const HEEL_K_LONG: f64 = 1.0e5;
const BINDING_KR: f64 = 2.0e4;
const BINDING_BETA: f64 = 2.0e-4;
// Evaluation counters for the cost executable only. During an ordinary
// step (chord and diagnostics off), core 75f08f5 calls this one term
// once as Dual<6> per Newton iteration and once as f64 per line trial.
// Counts include failed attempts, early residual exits and retry halves.
#[derive(Default)]
pub(crate) struct Counts {
    pub iterations: std::sync::atomic::AtomicU64,
    pub trials: std::sync::atomic::AtomicU64,
}
pub struct AirDrag {
    pub(crate) committed: Vec<f64>,
    pub(crate) counts: Option<Counts>,
    pub body: BodyId,
    /// ½ρC_dA (kg/m).
    pub k: f64,
}

impl AirDrag {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        if let Some(c) = &self.counts {
            let counter = if std::mem::size_of::<T>() == std::mem::size_of::<f64>() {
                &c.trials
            } else {
                &c.iterations
            };
            counter.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        let v = s[0].v;
        // |v| smoothed at 1 mm/s so the Jacobian stays finite at rest.
        let speed = (v.dot(v) + T::cst(1e-6)).sqrt();
        out[0] = Wrench::at(v * (-(T::cst(self.k) * speed)), Vec3::cst(Vec3::ZERO));
    }
}

impl ForceSystem for AirDrag {
    fn name(&self) -> &str {
        "air drag"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::one(self.body)
    }
    fn commit(&mut self, ctx: &EvalCtx, _: &[BodyState<f64>]) {
        self.committed.push(ctx.h);
    }
    edge_core::forward_terms!();
}

pub const GS_C: [(f64, f64, f64); 18] = [
    (0.1, 0.5, 0.5),
    (0.2, 0.8, 0.65),
    (0.3, 1.3, 0.8),
    (0.4, 2.2, 1.5),
    (0.5, 3.5, 2.8),
    (0.6, 5.0, 3.2),
    (0.7, 6.3, 3.5),
    (0.8, 7.0, 3.7),
    (0.9, 7.4, 3.9),
    (1.0, 7.1, 4.1),
    (1.1, 6.0, 4.3),
    (1.2, 4.8, 3.6),
    (1.3, 3.3, 2.3),
    (1.4, 2.0, 1.3),
    (1.5, 1.3, 0.9),
    (1.6, 0.8, 0.6),
    (1.7, 0.6, 0.5),
    (1.8, 0.5, 0.4),
];
/// Carver ski. C_T at 0.2 m interpolated, at 1.45 m extrapolated.
pub const CA_C: [(f64, f64, f64); 15] = [
    (0.1, 0.6, 0.6),
    (0.2, 1.0, 1.05),
    (0.3, 1.6, 1.5),
    (0.4, 3.2, 2.0),
    (0.5, 3.8, 2.4),
    (0.6, 4.2, 2.5),
    (0.7, 4.5, 2.5),
    (0.8, 4.0, 2.5),
    (0.9, 3.5, 2.3),
    (1.0, 2.8, 2.0),
    (1.1, 2.0, 1.6),
    (1.2, 1.5, 1.2),
    (1.3, 1.0, 0.9),
    (1.4, 0.7, 0.6),
    (1.45, 0.5, 0.5),
];

/// EI, GJ (N·m²) from spring constants: C = EI/L_seg with L_seg = L/19.
fn table(c: &[(f64, f64, f64)], length: f64) -> &'static [(f64, f64, f64)] {
    let l_seg = length / 19.0;
    Box::leak(
        c.iter()
            .map(|&(x, cb, ct)| (x, cb * 1e3 * l_seg, ct * 1e3 * l_seg))
            .collect::<Vec<_>>()
            .into_boxed_slice(),
    )
}

/// The two skis of Mössner et al. (2014): "gs" (giant slalom, 1.97 m) or
/// "ca" (carver, 1.65 m), with their measured stiffness tables.
fn mossner_ski(which: &str) -> SkiDesign {
    match which {
        "gs" => {
            let length = 1.97;
            SkiDesign {
                length,
                tail_width: 0.086,
                tail_at: 0.012,
                waist_width: 0.066,
                waist_at: 0.43,
                tip_width: 0.096,
                tip_at: 0.93,
                thickness: [0.0065, 0.019, 0.0055],
                camber: 0.007,
                shovel: 0.05,
                kick: 0.012,
                mount: 0.84 - 0.5 * length,
                stand_height: 0.052,
                plate: Plate {
                    length: 0.40,
                    ei_add: 0.0,
                    mass: 0.6,
                },
                binding_mass: 1.4,
                edge: EdgeTune::NORMAL,
                measured_stiffness: Some(GS.get_or_init(|| table(&GS_C, length))),
                ..base("Mössner 2014 GS")
            }
        }
        "ca" => {
            let length = 1.65;
            SkiDesign {
                length,
                tail_width: 0.100,
                tail_at: 0.012,
                waist_width: 0.062,
                waist_at: 0.41,
                tip_width: 0.110,
                tip_at: 0.91,
                mount: 0.70 - 0.5 * length,
                edge: EdgeTune::NORMAL,
                measured_stiffness: Some(CA.get_or_init(|| table(&CA_C, length))),
                ..base("Mössner 2014 carver")
            }
        }
        _ => panic!("mossner_ski: gs or ca"),
    }
}
type Measured = std::sync::OnceLock<&'static [(f64, f64, f64)]>;
static CA: Measured = Measured::new();
static GS: Measured = Measured::new();
// Half the skier (one plate plus half of B), also the existing plate inertia scale.
const MASS: f64 = 40.;
const BODY_MASS: f64 = 2. * (MASS - PLATE);
fn body(x: Vec3, q: Quat) -> Body {
    Body::new(
        "body",
        BODY_MASS,
        Mat3::diag(Vec3::new(4.47, 3.60, 4.47)),
        x,
        q,
    )
}
fn plate_inertia() -> Mat3 {
    Mat3::diag(Vec3::new(0.12 * 0.12 + 0.04, 0.09 + 0.04, 0.09 + 0.12 * 0.12) * (MASS / 12.))
}
const PLATE: f64 = 4.;

// interim, unsourced (physics, 2026-12-17)
const SWING_K: f64 = 4500.; // interim, unsourced (physics, 2026-12-17)
const SWING_C: f64 = 120.; // interim, unsourced (physics, 2026-12-17)
const LEAN_TIME: f64 = 0.05; // interim, unsourced (physics, 2026-12-17)
const LEAN_LIMIT: f64 = 65_f64.to_radians(); // interim, unsourced (physics, 2026-12-17)
const FOLLOW_K: f64 = 50.; // interim, unsourced (physics, 2026-12-17)
const FOLLOW_C: f64 = 15.; // interim, unsourced (physics, 2026-12-17)
const STOP_K: f64 = 5e4; // interim, unsourced (physics, 2026-12-17)
const STOP_LAMBDA: f64 = 1.5; // interim, unsourced (physics, 2026-12-17)
const STOP_ANGLE: f64 = std::f64::consts::FRAC_PI_2; // interim, unsourced (physics, 2026-12-17)
const STOP_W: f64 = 1f64.to_radians(); // interim, unsourced (physics, 2026-12-17)
const RATE_W: f64 = 0.05; // interim, unsourced (physics, 2026-12-17)
const SUSP_W: f64 = 0.002; // interim, unsourced (physics, 2026-12-17)
const ROLL_FRACTION: f64 = 0.1; // interim, unsourced (physics, 2026-12-17)

#[inline]
fn smax<T: Real>(x: T, w: f64) -> T {
    if x.val() < -w {
        T::zero()
    } else if x.val() > w {
        x
    } else {
        (x + w).sq() / T::cst(4. * w)
    }
}
// The contact-dependent cap is frozen during each Newton solve.
fn limited<T: Real>(x: T, cap: T) -> T {
    let w = cap.val() * ROLL_FRACTION;
    if w == 0. {
        return T::zero();
    }
    if x.val() > cap.val() - w {
        cap - smax(cap - x, w)
    } else if x.val() < -cap.val() + w {
        smax(x + cap, w) - cap
    } else {
        x
    }
}
fn stop_on_plate<T: Real>(phi: T, rate: T) -> T {
    let sign = if phi.val() < 0. { -1. } else { 1. };
    let e = smax(phi.abs() - STOP_ANGLE, STOP_W);
    let edot = rate * sign;
    e.sq() * (sign * STOP_K) * smax(edot * STOP_LAMBDA + 1., RATE_W)
}
fn clamp<T: Real>(x: T, limit: f64) -> T {
    x.max_r(T::cst(-limit)).min_r(T::cst(limit))
}
pub(crate) fn edge<T: Real>(s: &BodyState<T>, n: Vec3<T>) -> T {
    (-s.r.col(1).dot(n)).atan2(s.r.col(2).dot(n))
}

// One leg. The guide measures the moving hip, but applies both
// forces at the plate centre. Pair owns the two terms sharing B.
pub(crate) struct Mount {
    side: f64,
    pub(crate) a: BodyId,
    pub(crate) b: BodyId,
    pub(crate) n: Vec3,
    // DEPARTURE (HANDOFF review item 16): lean axis, stand-in for balance (Open 2).
    pub(crate) lean: Vec3,
    body_weight: f64,
    stance: f64,
    goal: f64,
    pub(crate) target: f64,
    pub(crate) contact: f64,
    pub(crate) pitch: f64,
    pub(crate) drive: f64,
}
impl Mount {
    fn roll<T: Real>(&self, a: &BodyState<T>) -> (T, T) {
        let n = Vec3::cst(self.n);
        (
            (edge(a, n) - self.target) * 1200. - a.w.dot(a.r.col(0)) * 24.,
            T::cst(120. * self.contact),
        )
    }
    fn relative<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>) -> T {
        let n = a.r.col(2);
        let x = a.r.col(0);
        let y = b.r.col(0);
        n.dot(x.cross(y)).atan2(x.dot(y) - x.dot(n) * y.dot(n))
    }
    // Torque on the plate. The body receives the negative.
    fn rotary<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>) -> Vec3<T> {
        let za = a.r.col(2);
        let zb = b.r.col(2);
        let dw = b.w - a.w;
        let rate = dw.dot(za);
        let phi = self.relative(a, b);
        // DEPARTURE (HANDOFF review item 15): body follows skis.
        let twist = phi * FOLLOW_K + rate * FOLLOW_C + stop_on_plate(phi, rate);
        // DEPARTURE (HANDOFF review item 15b): internal swing coupling.
        let swing_slider = zb.cross(za).scale(SWING_K) - (dw - za * rate).scale(SWING_C);
        // DEPARTURE (HANDOFF review item 3): Player stays about the surface normal.
        let drive = Vec3::cst(self.n) * clamp(T::cst(self.drive), 60.);
        drive + za * twist - swing_slider
    }
    // Force on the plate. The guide axis remains fixed throughout Newton.
    fn guide<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>) -> Vec3<T> {
        let n = Vec3::cst(self.lean);
        let hip = b.r.col(1).scale(self.side);
        let d = b.x + hip - a.x;
        let v = b.v + b.w.cross(hip) - a.v;
        let (z, u) = (d.dot(n), v.dot(n));
        let tangential = (d - n * z).scale(2e5) + (v - n * u).scale(1400.);
        // DEPARTURE (HANDOFF review item 4)
        let axial = {
            let mut f = (z + 0.10 * self.stance.min(0.)) * (1500. + self.stance.max(0.) * 6000.)
                + u * (600. + self.stance.max(0.) * 400.)
                - self.goal;
            for sign in [-1., 1.] {
                let x = smax(z * sign - 0.15, SUSP_W);
                f += x * (x * 5e6 + u * (sign * 2e4)) * sign;
            }
            f
        };
        tangential + n * axial
    }
    fn follow_force(&mut self, force: Vec3, n: Vec3, h: f64) {
        let magnitude = force.norm();
        let blend = if magnitude > 0. && self.body_weight > 0. {
            let w = (magnitude / self.body_weight).clamp(0., 1.);
            force * (w / magnitude) + n * (1. - w)
        } else {
            n
        };
        // Exactly opposite vectors can cancel at half weight.
        let target = if blend.dot(blend) > 0. {
            blend.normalized()
        } else {
            n
        };
        let axis = (self.lean + (target - self.lean) * (h / LEAN_TIME)).normalized();
        let dot = axis.dot(n);
        self.lean = if dot >= det::cos(LEAN_LIMIT) {
            axis
        } else {
            let lateral = axis - n * dot;
            if lateral.dot(lateral) > 0. {
                n * det::cos(LEAN_LIMIT) + lateral.normalized() * det::sin(LEAN_LIMIT)
            } else {
                n
            }
        };
    }
    fn term<T: Real>(&self, _: usize, _: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (a, b) = (&s[0], &s[1]);
        // The line of action passes through the plate, not the hip.
        let d = b.x - a.x;
        let force = self.guide(a, b);
        let pair = self.rotary(a, b);
        let (raw, cap) = self.roll(a);
        // DEPARTURE (HANDOFF review item 1)
        let roll = a.r.col(0) * limited(raw, cap);
        // DEPARTURE (HANDOFF review item 2)
        let external = roll + a.r.col(1).scale(self.pitch * self.contact);
        out[0] = Wrench {
            f: force,
            t: external + pair,
        };
        out[1] = Wrench {
            f: -force,
            t: d.cross(force) - pair,
        };
    }
}
struct Pair {
    legs: [Mount; 2],
    max_error: f64,
}
impl Pair {
    fn term<T: Real>(&self, i: usize, c: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        self.legs[i].term(i, c, s, out)
    }
}
impl ForceSystem for Pair {
    fn name(&self) -> &str {
        "two legs"
    }
    fn term_count(&self) -> usize {
        2
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::two(self.legs[i].a, self.legs[i].b)
    }
    fn commit(&mut self, c: &EvalCtx, s: &[BodyState<f64>]) {
        let [l, r] = &mut self.legs;
        let b = &s[l.b];
        let a = &s[l.a];
        let d = &s[r.a];
        self.max_error = self.max_error.max(((a.x - d.x).norm() - 0.22).abs());
        // Advance once per accepted leaf and broadcast to both terms.
        let f = -l.guide(a, b) - r.guide(d, b);
        l.follow_force(f, c.snow.terrain.normal(b.x.x, b.x.y), c.h);
        r.lean = l.lean;
    }
    forward_terms!();
}
#[cfg(test)]
impl ForceSystem for Mount {
    fn name(&self) -> &str {
        "suspended mount"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _: usize) -> TermBodies {
        TermBodies::two(self.a, self.b)
    }
    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        // Only an accepted solve updates the axis, including each accepted
        // retry half. Take exactly out[1].f before changing the guide.
        let a = &states[self.a];
        let force = -self.guide(a, &states[self.b]);
        let n = ctx.snow.terrain.normal(a.x.x, a.x.y);
        self.follow_force(force, n, ctx.h);
    }
    forward_terms!();
}

pub(crate) struct Unit {
    pub drag: SystemId,
    pub ski: SkiModel,
    pub mount: SystemId,
    index: usize,
    pub contact: SystemId,
    pub target: f64,
    pub radius: f64,
    mass: f64,
    last: Vec3,
    accel: Vec3,
    history: VecDeque<(f64, f64, f64)>,
}
pub(crate) fn build(
    w: &mut World,
    c: Start,
    p: Vec3,
    initial: f64,
    race: bool,
    obs: &mut ObstacleContact,
) -> [Unit; 2] {
    let n = w.snow.terrain.normal(p.x, p.y);
    let f = Vec3::new(det::cos(c.heading), det::sin(c.heading), 0.);
    let x = (f - n * f.dot(n)).normalized();
    let y = n.cross(x);
    let r = Mat3::from_cols(x, y, n).mul(&Mat3::exp_rot(Vec3::new(-initial, 0., 0.)));
    let b = w.add_body(body(p, Quat::from_mat(&Mat3::from_cols(x, y, n))));
    // Preserve the two former 0.115 drag contributions on B.
    let drag = w.add_system(Box::new(AirDrag {
        body: b,
        k: 0.23,
        counts: None,
        committed: Vec::new(),
    }));
    let [(mut left, l), (mut right, r)] = [0.11, -0.11].map(|side| {
        let design = mossner_ski(if race { "gs" } else { "ca" });
        let radius = design.edge.radius;
        let profile = SkiProfile::new(design);
        let sm = profile.s_mount();
        let origin = p + y * side - x * sm;
        let ski = SkiModel::build(
            w,
            profile,
            Discretization {
                element_length: 0.3,
                max_turn: 0.08,
                station_spacing: 0.04,
            },
            Placement { origin, rot: r },
            Some(BOOT_SOLE),
        );
        let contact = ColumnContact::new(&ski, ColumnSettings::default());
        let st = w.states();
        let mut gap = f64::INFINITY;
        for (i, k) in contact.stations().iter().enumerate() {
            let (q, m) = k.pose(&st[ski.bodies[k.node]], &st[ski.bodies[k.node + 1]]);
            for v in &contact.sections()[i].verts {
                let a = q + m.mul_vec(Vec3::new(0., v[0], v[1]));
                gap = gap.min(a.z - w.snow.terrain.height(a.x, a.y));
            }
        }
        let shift = Vec3::Z * (1e-5 - gap);
        for &id in &ski.bodies {
            w.bodies[id].x += shift;
        }
        let ends = [ski.toe.unwrap(), ski.heel.unwrap()].map(|k| {
            let id = ski.bodies[k.node];
            (id, w.bodies[id].point(k.local))
        });
        let centre = (ends[0].1 + ends[1].1) * 0.5 + r.col(2) * 0.1;
        let q = Quat::from_mat(&r);

        let a = w.add_body(Body::new("plate", PLATE, plate_inertia(), centre, q));
        let st = w.states();
        let joints = ends
            .iter()
            .enumerate()
            .map(|(j, &(id, pos))| {
                let k = [
                    if j == 0 { BINDING_K } else { HEEL_K_LONG },
                    BINDING_K,
                    BINDING_K,
                    BINDING_KR,
                    BINDING_KR,
                    BINDING_KR,
                ];
                Joint6::at_rest(
                    a,
                    &st[a],
                    id,
                    &st[id],
                    pos,
                    &r,
                    k,
                    k.map(|v| v * BINDING_BETA),
                )
            })
            .collect();
        w.add_system(Box::new(Joints::new("binding", joints)));
        let contact = w.add_system(Box::new(contact));
        let leg = Mount {
            side,
            a,
            b,
            n,
            lean: n,
            body_weight: 0.,
            stance: 0.,
            goal: 0.,
            target: initial,
            contact: 0.,
            pitch: 0.,
            drive: 0.,
        };
        obs.add_ski(&ski, SkiSampling::default());
        (
            Unit {
                drag,
                index: 0,
                mount: 0,
                contact,
                radius,
                history: VecDeque::new(),
                mass: MASS + ski.mass(w),
                ski,
                last: Vec3::ZERO,
                accel: Vec3::ZERO,

                target: initial,
            },
            leg,
        )
    });
    w.bodies[b].x = (w.bodies[l.a].x + w.bodies[r.a].x) * 0.5;
    w.bodies[b].reset_history();
    let id = w.add_system(Box::new(Pair {
        legs: [l, r],
        max_error: 0.,
    }));
    left.mount = id;
    right.mount = id;
    right.index = 1;
    [left, right]
}
pub(crate) fn slip(a: &BodyState<f64>, n: Vec3) -> f64 {
    let x = a.r.col(0);
    det::atan2(n.dot(a.v.cross(x)), a.v.dot(x) - a.v.dot(n) * x.dot(n))
}
fn velocity(w: &World, m: &Mount) -> Vec3 {
    (w.bodies[m.a].v * PLATE + w.bodies[m.b].v * (MASS - PLATE)) * (1. / MASS)
}

impl Unit {
    pub fn gap(&self, w: &World) -> f64 {
        w.system::<Pair>(self.mount).max_error
    }
    pub fn leg<'a>(&self, w: &'a World) -> &'a Mount {
        &w.system::<Pair>(self.mount).legs[self.index]
    }
    pub fn leg_mut<'a>(&self, w: &'a mut World) -> &'a mut Mount {
        &mut w.system_mut::<Pair>(self.mount).legs[self.index]
    }
    pub fn measurements(&self, w: &World) -> (f64, f64) {
        let m = self.leg(w);
        let a = w.bodies[m.a].state();
        let n = w.snow.terrain.normal(a.x.x, a.x.y);
        (edge(&a, n), slip(&a, n))
    }
    pub fn phi(&self, w: &World) -> f64 {
        let m = self.leg(w);
        m.relative(&w.bodies[m.a].state(), &w.bodies[m.b].state())
    }
    pub fn prime(&mut self, v: Vec3) {
        self.last = v;
        self.accel = Vec3::ZERO;
        self.history.clear();
    }
    pub fn update(&mut self, w: &World, h: f64) {
        let v = velocity(w, self.leg(w));
        self.accel += ((v - self.last) * (1. / h) - self.accel) * (h / (0.15 + h));
        self.last = v;
    }
    pub fn request(&mut self, w: &mut World, input: Input, settle: bool, pitch: f64, delay: f64) {
        let h = w.h();
        let stick = input.edge;
        let trigger = input.rotary;
        let u = self;
        let now = w.t;
        let id = u.leg(w).a;
        let a = w.bodies[id].state();
        let n = w.snow.terrain.normal(a.x.x, a.x.y);
        let load: f64 = w
            .system::<ColumnContact>(u.contact)
            .reports()
            .iter()
            .map(|r| r.load)
            .sum();
        let g = -w.gravity.dot(n);
        let velocity_now = velocity(w, u.leg(w));
        let weight = (MASS - PLATE) * w.gravity.norm();
        let m = u.leg_mut(w);
        m.body_weight = 2. * weight;
        m.contact = if load == 0. {
            0.
        } else {
            (load / (u.mass * g)).clamp(0., 1.)
        };
        m.stance += (input.stance - m.stance).clamp(-3. * h, 3. * h);

        m.n = n;
        let wanted = stick.clamp(-1., 1.) * 62_f64.to_radians();
        if !settle {
            u.target += (wanted - u.target).clamp(-3. * h, 3. * h);
        }
        m.target = u.target;
        m.goal = weight;
        m.pitch = if settle { 0. } else { pitch.clamp(-80., 80.) };
        let tr = trigger.clamp(-1., 1.);
        // Feed back slip and its rate through the internal actuator only.
        // The snow remains the sole source of horizontal force.
        let v = velocity_now - n * velocity_now.dot(n);
        let speed = v.norm();
        let heading = a.r.col(0);
        let beta = det::atan2(n.dot(v.cross(heading)), v.dot(heading));
        let rate = a.w.dot(n) - n.dot(v.cross(u.accel)) / v.dot(v).max(4.);
        u.history.push_back((now, beta, rate));
        while u.history.len() > 1 && u.history[1].0 <= now - delay {
            u.history.pop_front();
        }
        let (_, beta, rate) = u.history[0];
        let flat = (1. - u.target.abs() / 0.40).clamp(0., 1.);
        let k = 18. + 28. * flat.max(tr.abs());
        let moment = 60. * tr - k * beta - 12. * rate;
        m.drive = moment.clamp(-40., 40.) * m.contact * (speed / 2.).min(1.);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::math::{Dual, exp_rot};
    use edge_core::snow::{Snow, Terrain};
    fn mount() -> Mount {
        Mount {
            side: 0.,
            a: 0,
            b: 1,
            n: Vec3::Z,
            lean: Vec3::Z,
            body_weight: 0.,
            stance: 0.,
            goal: 0.,
            target: 0.,
            contact: 0.,
            pitch: 0.,
            drive: 0.,
        }
    }
    fn rest() -> BodyState<f64> {
        BodyState {
            x: Vec3::ZERO,
            r: Mat3::identity(),
            v: Vec3::ZERO,
            w: Vec3::ZERO,
        }
    }
    #[test]
    fn signed_stop_and_twist_rate() {
        let m = mount();
        let a = rest();
        let mut worst = f64::NEG_INFINITY;
        let mut count = 0;
        for sign in [-1., 1.] {
            for depth in [-1.5_f64, -1., -0.5, 0., 0.5, 1., 2., 5., 10.] {
                let angle = sign * (90. + depth).to_radians();
                for rate in [-8_f64, -2., -0.7, -2. / 3., -0.65, -0.1, 0., 0.1, 2., 8.] {
                    let spin = rate * sign;
                    let power = -(stop_on_plate(angle, spin) - stop_on_plate(angle, 0.)) * spin;
                    worst = worst.max(power);
                    assert!(power <= 0.);
                    if rate != 0. && depth > -1. {
                        assert!(power < 0.);
                    }
                    count += 1;
                }
            }
            let mut b = rest();
            b.r = Mat3::exp_rot(Vec3::Z * (sign * 95_f64.to_radians()));
            b.w = Vec3::Z * (sign * 2.);
            let got = m.rotary(&a, &b).z;
            let e = 5_f64.to_radians();
            let expected = sign
                * (FOLLOW_K * 95_f64.to_radians()
                    + FOLLOW_C * 2.
                    + STOP_K * e * e * (1. + STOP_LAMBDA * 2.));
            assert!((got - expected).abs() < 1e-8);
            let mut out = [Wrench::zero(); 2];
            let snow = Snow::new(Terrain::flat(0.), edge_world::palette::stuben());
            m.eval_f64(
                0,
                &EvalCtx {
                    h: 1. / 500.,
                    t: 0.,
                    snow: &snow,
                },
                &[a, b],
                &mut out,
            );
            assert_eq!(out[0].t.z, got);
            assert_eq!(out[1].t.z, -got);
            // A common tilt leaves the projected twist and relative spin invariant.
            let q = Mat3::exp_rot(Vec3::X * 0.6);
            let mut ta = rest();
            ta.r = q;
            b.r = q.mul(&b.r);
            b.w = q.mul_vec(b.w);
            let tilted = m.rotary(&ta, &b);
            assert!((tilted - q.col(2) * got).norm() < 1e-8);
        }
        eprintln!(
            "stop dissipation n={count} max W {worst} at 95 outward 2 power {}",
            -2. * (stop_on_plate(95_f64.to_radians(), 2.) - stop_on_plate(95_f64.to_radians(), 0.))
        );
    }
    // Four directional columns of the actual term. Vary plate spin for
    // the roll limiter, slider height, relative azimuth, and slider spin.
    fn component<T: Real>(ctx: &EvalCtx, axis: usize, sign: f64, v: T) -> T {
        let mut m = mount();
        m.contact = 1.;
        let mut a = BodyState::cst(&rest());
        let mut b = BodyState::cst(&rest());
        match axis {
            0 => a.w.x = v,
            1 => {
                b.x.z = v;
                b.v.z = T::cst(0.3);
            }
            2 => {
                b.r = exp_rot(Vec3::cst(Vec3::Z) * v);
                b.w.z = T::cst(sign * 2.);
            }
            _ => {
                b.r = Mat3::cst(&Mat3::exp_rot(Vec3::Z * (sign * 95_f64.to_radians())));
                b.w.z = v;
            }
        }
        let mut out = [Wrench::zero(); 2];
        m.term(0, ctx, &[a, b], &mut out);
        match axis {
            0 => out[0].t.x,
            1 => out[0].f.z,
            _ => out[0].t.z,
        }
    }
    #[test]
    fn band_jacobians() {
        let snow = Snow::new(Terrain::flat(0.), edge_world::palette::stuben());
        let ctx = EvalCtx {
            h: 1. / 500.,
            t: 0.,
            snow: &snow,
        };
        let mut peak = [0_f64; 4];
        for sign in [-1., 1.] {
            for edge in [-1., 1.] {
                let bounds = [
                    ((120. + edge * 120. * ROLL_FRACTION) / 24., 1e-6),
                    (0.15 + edge * SUSP_W, 1e-9),
                    (STOP_ANGLE + edge * STOP_W, 1e-7),
                    ((-1. + edge * RATE_W) / STOP_LAMBDA, 1e-6),
                ];
                for (axis, (boundary, eps)) in bounds.into_iter().enumerate() {
                    for offset in [-4., 0., 4.] {
                        let x = sign * boundary + offset * eps;
                        let d = component(&ctx, axis, sign, Dual::<6>::var(x, 0)).d[0];
                        let f = |h: f64| component(&ctx, axis, sign, x + h);
                        let central = |h: f64| (f(h) - f(-h)) / (2. * h);
                        // C1 joins have O(h) centred error exactly on a join.
                        let fd = 2. * central(eps * 0.5) - central(eps);
                        let err = (fd - d).abs() / 1f64.max(d.abs());
                        peak[axis] = peak[axis].max(err);
                        assert!(err < 2e-5, "axis {axis} at {x} AD {d} FD {fd} error {err}");
                    }
                }
            }
        }
        eprintln!("48 Jacobian comparisons, max scaled errors roll, axial, yaw, yaw rate {peak:?}");
    }
    #[test]
    fn tilted_joint_jacobian() {
        // Perturb both orientations and spins on a bank, including
        // the projection of the damper and the world-space drive.
        fn torque<T: Real>(q: T) -> Vec3<T> {
            let mut m = mount();
            m.drive = 26.;
            let mut a = BodyState::cst(&rest());
            let mut b = BodyState::cst(&rest());
            a.r = exp_rot(Vec3::cst(Vec3::new(1., -0.2, 0.05)) * q);
            b.r = exp_rot(Vec3::cst(Vec3::new(0.6, 0.12, -0.17)) * q);
            a.w = Vec3::cst(Vec3::new(0.2, -0.8, 1.)) * q;
            b.w = Vec3::cst(Vec3::new(-0.2, 0.7, -1.)) * q;
            m.rotary(&a, &b)
        }
        for x in [-0.65, 0.42, 0.95] {
            let t = torque(Dual::<6>::var(x, 0));
            let ad = Vec3::new(t.x.d[0], t.y.d[0], t.z.d[0]);
            let fd = (torque(x + 1e-6) - torque(x - 1e-6)) * 0.5e6;
            assert!((ad - fd).norm() < 1e-6);
        }
    }
    fn airborne(bank: f64, twist: f64, drive: f64) -> (World, SystemId) {
        let mut w = World::new(1. / 500.);
        w.gravity = Vec3::ZERO;
        let mut m = mount();

        let qa = Quat::exp(Vec3::X * bank);
        m.a = w.add_body(Body::new("plate", PLATE, plate_inertia(), Vec3::ZERO, qa));
        m.b = w.add_body(Body::new(
            "slider",
            MASS - PLATE,
            Mat3::diag(Vec3::new(1.8, 1.8, 1.8)),
            Vec3::ZERO,
            qa * Quat::exp(Vec3::Z * twist),
        ));
        m.drive = drive;
        let id = w.add_system(Box::new(m));
        (w, id)
    }
    fn joint(w: &World, id: SystemId) -> (f64, f64) {
        let m = w.system::<Mount>(id);
        let a = w.bodies[m.a].state();
        let b = w.bodies[m.b].state();
        (
            m.relative(&a, &b),
            a.r.col(2).dot(b.r.col(2)).clamp(-1., 1.),
        )
    }
    #[test]
    fn yaw_stop() {
        // The two isolated inertias, without drag, contacts or gravity.
        // Player normally gates the rotor off in air. Inject full ±1
        // directly at the rotor. A shared 30 degree bank excites swing
        // without preloading the joint or changing the drive axis.
        for bank in [0_f64, 30.] {
            for sign in [-1., 1.] {
                let (mut w, id) = airborne(bank.to_radians(), 0., sign * 40.);
                let mut peak = 0f64;
                let mut swing = 0f64;
                let mut dl = 0f64;
                let mut axes = [0f64; 3];
                for _ in 0..1500 {
                    w.step_retry(8).unwrap();
                    let (phi, c) = joint(&w, id);
                    peak = peak.max(phi.abs().to_degrees());
                    swing = swing.max(det::acos(c).to_degrees());
                    let mut l = Vec3::ZERO;
                    for b in &w.bodies {
                        let (p, h) = b.momentum();
                        l += h + b.x.cross(p);
                    }
                    dl = dl.max(l.norm());
                    for (axis, x) in axes.iter_mut().zip(l.to_array()) {
                        *axis = axis.max(x.abs());
                    }
                }
                eprintln!(
                    "air bank {bank} rotary {sign} peak twist {peak:.9} swing {swing:.9} max delta L {dl:e} per-axis {axes:?}"
                );
                assert!(peak < 95. && dl < 1e-10);
                if bank != 0. {
                    assert!(swing > 0.);
                }
            }
        }
    }
    #[test]
    fn undriven_release() {
        for sign in [-1., 1.] {
            let (mut w, id) = airborne(0., sign * 30f64.to_radians(), 0.);
            // Coincident centres, no translation, stops out of reach.
            let energy = |w: &World| {
                let (phi, c) = joint(w, id);
                assert!(phi.abs() < STOP_ANGLE - STOP_W);
                w.bodies.iter().map(Body::kinetic_energy).sum::<f64>()
                    + 0.5 * FOLLOW_K * phi * phi
                    + SWING_K * (1. - c)
            };
            let initial = energy(&w);
            let mut last = initial;
            let mut growth = 0f64;
            for _ in 0..1500 {
                w.step_retry(8).unwrap();
                let e = energy(&w);
                growth = growth.max(e - last);
                last = e;
            }
            eprintln!(
                "undriven {sign} start {initial:.13} end {last:e} delta {} largest increment {growth:e}",
                last - initial
            );
            assert!(last < initial && growth < 1e-10);
        }
    }
    #[test]
    fn rotating_hip() {
        let mut b = rest();
        b.r = Mat3::exp_rot(Vec3::new(0.4, 0.1, -0.3));
        b.w = Vec3::new(0.2, -1., 2.);
        for side in [0.11, -0.11] {
            let mut m = mount();
            m.side = side;
            let mut a = rest();
            let arm = b.r.col(1) * side;
            a.x = b.x + arm;
            a.v = b.v + b.w.cross(arm);
            assert_eq!(m.guide(&a, &b), Vec3::ZERO);
        }
    }
    #[test]
    fn paired_air() {
        for bank in [0f64, 30.] {
            for sign in [-1., 1.] {
                let mut w = World::new(1. / 500.);
                w.gravity = Vec3::ZERO;
                let q = Quat::exp(Vec3::X * bank.to_radians());
                let b = w.add_body(body(Vec3::ZERO, q));
                let legs = [0.11, -0.11].map(|side| {
                    let mut m = mount();
                    m.side = side;
                    m.b = b;
                    m.a = w.add_body(Body::new(
                        "plate",
                        PLATE,
                        plate_inertia(),
                        q.rotate(Vec3::Y * side),
                        q,
                    ));
                    m.drive = 40. * sign;
                    m
                });
                let id = w.add_system(Box::new(Pair {
                    legs,
                    max_error: 0.,
                }));
                let mut peak = 0f64;
                for _ in 0..1500 {
                    w.step_retry(8).unwrap();
                    let mut l = Vec3::ZERO;
                    for a in &w.bodies {
                        let (p, h) = a.momentum();
                        l += h + a.x.cross(p);
                    }
                    peak = peak.max(l.norm());
                }
                eprintln!(
                    "paired bank {bank} drive {sign} max delta L {peak:e} spacing {}",
                    w.system::<Pair>(id).max_error
                );
                assert!(peak.is_finite());
            }
        }
    }
    #[test]
    fn lean_filter() {
        let mut m = mount();
        m.body_weight = 360.;
        let step = 0.002;
        m.follow_force(Vec3::ZERO, Vec3::Z, step);
        assert_eq!(m.lean, Vec3::Z);
        m.follow_force(Vec3::X * 180., Vec3::Z, step);
        let expected = (Vec3::Z * 0.96 + (Vec3::X + Vec3::Z).normalized() * 0.04).normalized();
        assert!((m.lean - expected).norm() < 1e-14);
        for _ in 0..500 {
            m.follow_force(Vec3::X * 700., Vec3::Z, step);
            assert!(m.lean.z >= det::cos(LEAN_LIMIT) - 1e-14);
        }
        assert!((m.lean.z - det::cos(LEAN_LIMIT)).abs() < 1e-14);
        m.follow_force(Vec3::ZERO, Vec3::Z, step);
        assert!(m.lean.z > det::cos(LEAN_LIMIT));
    }
}
