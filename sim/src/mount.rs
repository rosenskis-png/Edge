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
pub struct AirDrag {
    pub body: BodyId,
    /// ½ρC_dA (kg/m).
    pub k: f64,
}

impl AirDrag {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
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
const MASS: f64 = 40.;
const PLATE: f64 = 4.;

fn clamp<T: Real>(x: T, limit: f64) -> T {
    x.max_r(T::cst(-limit)).min_r(T::cst(limit))
}
pub(crate) fn edge<T: Real>(s: &BodyState<T>, n: Vec3<T>) -> T {
    (-s.r.col(1).dot(n)).atan2(s.r.col(2).dot(n))
}

// The sprung mass doubles as a spherical reaction inertia. The tangential
// guide acts through the plate centre, including its moment on the slider.
pub(crate) struct Mount {
    pub(crate) a: BodyId,
    pub(crate) b: BodyId,
    pub(crate) n: Vec3,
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
        let n = Vec3::cst(self.n);
        let x = a.r.col(0);
        let y = b.r.col(0);
        n.dot(x.cross(y)).atan2(x.dot(y) - x.dot(n) * y.dot(n))
    }
    // d azimuth/dt of the projected forward axis. The normal is held
    // fixed during this solve. Simply projecting omega onto n is only
    // exact for an axis perpendicular to n.
    fn heading_rate<T: Real>(&self, s: &BodyState<T>) -> T {
        let n = Vec3::cst(self.n);
        let x = s.r.col(0);
        let y = n.cross(x);
        y.dot(s.w.cross(x)) / y.dot(y)
    }
    fn rotary<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>) -> T {
        // DEPARTURE (HANDOFF review item 3)
        let phi = self.relative(a, b);
        let e = phi.abs() - std::f64::consts::FRAC_PI_2;
        let drive = clamp(T::cst(self.drive), 60.);
        if e.val() <= 0. {
            return drive;
        }
        let rate = self.heading_rate(b) - self.heading_rate(a);
        // interim value, unsourced (physics, 2026-12-17)
        // Signed relative rate per brief. The slider gets the negative of this.
        let stop = (e * e * 2000. + e * rate * 400.) * if phi.val() < 0. { -1. } else { 1. };
        drive + stop
    }
    fn term<T: Real>(&self, _: usize, _: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (a, b) = (&s[0], &s[1]);
        let n = Vec3::cst(self.n);
        let d = b.x - a.x;
        let v = b.v - a.v;
        let (z, u) = (d.dot(n), v.dot(n));
        let tangential = (d - n * z).scale(2e5) + (v - n * u).scale(1400.);
        // DEPARTURE (HANDOFF review item 4)
        let axial = {
            let mut f = (z + 0.10 * self.stance.min(0.)) * (1500. + self.stance.max(0.) * 6000.)
                + u * (600. + self.stance.max(0.) * 400.)
                - self.goal;
            for sign in [-1., 1.] {
                let x = (z * sign - 0.15).max_r(T::zero());
                f += x * (x * 5e6 + u * (sign * 2e4)) * sign;
            }
            f
        };
        let force = tangential + n * axial;
        let yaw = n * self.rotary(a, b);
        let (raw, cap) = self.roll(a);
        // DEPARTURE (HANDOFF review item 1)
        let roll = a.r.col(0) * raw.max_r(-cap).min_r(cap);
        // DEPARTURE (HANDOFF review item 2)
        let external = roll + a.r.col(1).scale(self.pitch * self.contact);
        out[0] = Wrench {
            f: force,
            t: external + yaw,
        };
        out[1] = Wrench {
            f: -force,
            t: d.cross(force) - yaw,
        };
    }
}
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
    forward_terms!();
}

pub(crate) struct Unit {
    pub ski: SkiModel,
    pub mount: SystemId,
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
    side: f64,
    initial: f64,
    race: bool,
    obs: &mut ObstacleContact,
) -> Unit {
    let n = w.snow.terrain.normal(p.x, p.y);
    let f = Vec3::new(det::cos(c.heading), det::sin(c.heading), 0.);
    let x = (f - n * f.dot(n)).normalized();
    let y = n.cross(x);
    let r = Mat3::from_cols(x, y, n).mul(&Mat3::exp_rot(Vec3::new(-initial, 0., 0.)));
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
    let i = Vec3::new(0.12 * 0.12 + 0.04, 0.09 + 0.04, 0.09 + 0.12 * 0.12) * (MASS / 12.);
    let a = w.add_body(Body::new("plate", PLATE, Mat3::diag(i), centre, q));
    let b = w.add_body(Body::new(
        "slider",
        MASS - PLATE,
        Mat3::diag(Vec3::new(1.8, 1.8, 1.8)),
        centre,
        q,
    ));
    let st = w.states();
    // DEPARTURE (HANDOFF review item 5)
    w.add_system(Box::new(AirDrag { body: b, k: 0.115 }));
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
    let mount = w.add_system(Box::new(Mount {
        a,
        b,
        n,
        stance: 0.,
        goal: 0.,
        target: initial,
        contact: 0.,
        pitch: 0.,
        drive: 0.,
    }));
    obs.add_ski(&ski, SkiSampling::default());
    Unit {
        mount,
        contact,
        radius,
        history: VecDeque::new(),
        mass: MASS + ski.mass(w),
        ski,
        last: Vec3::ZERO,
        accel: Vec3::ZERO,

        target: initial,
    }
}
pub(crate) fn slip(a: &BodyState<f64>, n: Vec3) -> f64 {
    let x = a.r.col(0);
    det::atan2(n.dot(a.v.cross(x)), a.v.dot(x) - a.v.dot(n) * x.dot(n))
}
fn velocity(w: &World, m: &Mount) -> Vec3 {
    (w.bodies[m.a].v * PLATE + w.bodies[m.b].v * (MASS - PLATE)) * (1. / MASS)
}

impl Unit {
    pub fn measurements(&self, w: &World) -> (f64, f64) {
        let m = w.system::<Mount>(self.mount);
        let a = w.bodies[m.a].state();
        let n = w.snow.terrain.normal(a.x.x, a.x.y);
        (edge(&a, n), slip(&a, n))
    }
    pub fn phi(&self, w: &World) -> f64 {
        let m = w.system::<Mount>(self.mount);
        m.relative(&w.bodies[m.a].state(), &w.bodies[m.b].state())
    }
    pub fn prime(&mut self, v: Vec3) {
        self.last = v;
        self.accel = Vec3::ZERO;
        self.history.clear();
    }
    pub fn update(&mut self, w: &World, h: f64) {
        let v = velocity(w, w.system::<Mount>(self.mount));
        self.accel += ((v - self.last) * (1. / h) - self.accel) * (h / (0.15 + h));
        self.last = v;
    }
    pub fn request(
        &mut self,
        w: &mut World,
        k: usize,
        input: Input,
        settle: bool,
        pitch: f64,
        delay: f64,
    ) {
        let h = w.h();
        let stick = input.edge;
        let trigger = input.rotary;
        let u = self;
        let now = w.t;
        let id = w.system::<Mount>(u.mount).a;
        let a = w.bodies[id].state();
        let n = w.snow.terrain.normal(a.x.x, a.x.y);
        let load: f64 = w
            .system::<ColumnContact>(u.contact)
            .reports()
            .iter()
            .map(|r| r.load)
            .sum();
        let g = -w.gravity.dot(n);
        let velocity_now = velocity(w, w.system::<Mount>(u.mount));
        let m = w.system_mut::<Mount>(u.mount);
        m.contact = (load / (u.mass * g)).clamp(0., 1.);
        m.stance += (input.stance - m.stance).clamp(-3. * h, 3. * h);

        m.n = n;
        let wanted = stick.clamp(-1., 1.) * 62_f64.to_radians();
        if !settle {
            u.target += (wanted - u.target).clamp(-3. * h, 3. * h);
        }
        m.target = u.target;
        // Equal and opposite changes in goal pressure, left ski inside on positive edge.
        let bias = 0.4 * u.target / 45_f64.to_radians() * if k == 0 { -1. } else { 1. };
        m.goal = (MASS - PLATE) * g * (1. + bias);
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
    #[test]
    fn signed_stop_and_heading_rate() {
        let m = Mount {
            a: 0,
            b: 1,
            n: Vec3::Z,
            stance: 0.,
            goal: 0.,
            target: 0.,
            contact: 0.,
            pitch: 0.,
            drive: 0.,
        };
        let a = BodyState {
            x: Vec3::ZERO,
            r: Mat3::identity(),
            v: Vec3::ZERO,
            w: Vec3::ZERO,
        };
        for sign in [-1., 1.] {
            let mut b = a;
            let angle = sign * 95_f64.to_radians();
            b.r = Mat3::exp_rot(Vec3::Z * angle);
            b.w = Vec3::Z * (sign * 2.);
            let e = 5_f64.to_radians();
            let expected = sign * (2000. * e * e + 400. * e * sign * 2.);
            let got = m.rotary(&a, &b);
            let da = BodyState::<edge_core::math::Dual<6>>::cst(&a);
            let mut db = BodyState::cst(&b);
            db.w.z = edge_core::math::Dual::var(b.w.z, 0);
            // Forward-mode derivative wrt slider spin, with both signs of yaw.
            let slope = m.rotary(&da, &db).d[0];
            assert!((slope - 400. * sign * e).abs() < 1e-9);
            let mut out = [Wrench::zero(); 2];
            let snow = edge_core::snow::Snow::new(
                edge_core::snow::Terrain::flat(0.),
                edge_world::palette::stuben(),
            );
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
            assert!((got - expected).abs() < 1e-9);
            // Measure the signed damping power separately from the spring.
            let power = -(got - sign * 2000. * e * e) * b.w.z;
            eprintln!("phi {} deg damping {} W", 95. * sign, power);
            assert_eq!(power > 0., sign < 0.);
            b.w = Vec3::new(-0.6, 2., 0.9);
            b.r = b.r.mul(&Mat3::exp_rot(Vec3::new(0., 0.3, 0.)));
            let at = |h: f64| {
                m.relative(
                    &a,
                    &BodyState {
                        r: Mat3::exp_rot(b.w * h).mul(&b.r),
                        ..b
                    },
                )
            };
            let numerical = (at(1e-6) - at(-1e-6)) / 2e-6;
            assert!((numerical - m.heading_rate(&b)).abs() < 1e-8);
        }
    }
}
