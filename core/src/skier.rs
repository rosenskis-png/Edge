//! The skier's body, version 1 (decision 0013): a trunk and two boots.
//!
//! - **Trunk:** one rigid body for head, arms, torso, pelvis and thighs.
//! - **Boots:** one body per foot for shank, foot and boot shell, bound
//!   to its ski at the toe and heel by six-DOF joints, as on the rig.
//! - **Legs:** each leg is an actuator between a hip point on the trunk and
//!   an ankle point on the boot: a spring–damper toward a commanded rest
//!   pose (the ankle's place under the hip and the boot's orientation, both
//!   in the trunk's frame), whose force and torque saturate smoothly at the
//!   leg's strength. Muscles, not a joint chain: version 2 adds thigh and
//!   shank if this cannot ski.
//!
//! No controller logic lives here. The rider (`edge-rider`) senses the
//! body and sets [`LegTarget`]s between steps; the legs are the only way
//! it can push (README Principle 7, interface separation). Every force on
//! the body from outside comes from the skis' contact with the snow and
//! from the air.

use crate::body::{Body, BodyId, BodyState, Wrench};
use crate::forward_terms;
use crate::joint::{Joint6, Joints};
use crate::math::{Mat3, Quat, Real, Vec3, jl_inv};
use crate::ski::{ContactView, SkiModel};
use crate::system::{EvalCtx, ForceSystem, TermBodies};
use crate::world::{SystemId, World};

/// A leg's muscle: stiffness, damping and strength per axis of the leg
/// frame (translation x, y, z, then rotation about x, y, z). The frame is
/// the boot's commanded orientation: x along the ski, z out of its base.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegMuscle {
    /// Stiffness (N/m, N·m/rad).
    pub k: [f64; 6],
    /// Damping (N·s/m, N·m·s/rad).
    pub c: [f64; 6],
    /// Strength (N, N·m): the force or torque the spring–damper's output
    /// approaches as it saturates, smoothly (σ/√(1 + (σ/cap)²)) so the
    /// solver keeps a continuous Jacobian.
    pub cap: [f64; 6],
    /// Hill force–velocity (0: off, the plain saturating spring–damper):
    /// the largest shortening speed (m/s, rad/s) of the muscle along each
    /// axis. Shortening (the leg pushing while it extends: positive work)
    /// the strength falls as (1 − u)/(1 + 4u), u = speed/v_max; lengthening
    /// (yielding while it pushes: negative work) it rises toward 1.5×.
    /// A saturated leg then absorbs a landing and cannot throw the body
    /// back up at full strength (A. V. Hill 1938; Zajac 1989).
    pub v_max: [f64; 6],
}

/// What a leg holds: the ankle's place relative to the hip (m) and the
/// boot's orientation, both in the trunk's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegTarget {
    pub pos: Vec3,
    pub rot: Mat3,
}

#[derive(Clone, Debug)]
pub struct Leg {
    pub trunk: BodyId,
    pub boot: BodyId,
    /// Hip point in trunk coordinates; ankle point in boot coordinates.
    pub hip: Vec3,
    pub ankle: Vec3,
    pub target: LegTarget,
    pub muscle: LegMuscle,
}

/// What a leg's muscle does at a state: the strain from its target in the
/// leg frame and the force and torque it applies to the boot (world).
#[derive(Clone, Copy, Debug)]
pub struct LegReading {
    pub delta: Vec3,
    pub phi: Vec3,
    pub force: Vec3,
    pub torque: Vec3,
}

impl Leg {
    /// The leg's wrenches on the trunk and the boot.
    pub fn wrench<T: Real>(&self, st: &BodyState<T>, sb: &BodyState<T>) -> (Wrench<T>, Wrench<T>, Vec3<T>, Vec3<T>) {
        let ra = st.r.mul_vec_cst(self.hip);
        let rb = sb.r.mul_vec_cst(self.ankle);
        let d = (sb.x + rb) - (st.x + ra);
        let rj = st.r.mul_cst(&self.target.rot);
        let delta = rj.tmul_vec(d) - Vec3::cst(self.target.rot.tmul_vec(self.target.pos));
        let phi = rj.transpose().mul(&sb.r).log_rot();
        let jli = jl_inv(phi);
        let vpa = st.v + st.w.cross(ra);
        let vpb = sb.v + sb.w.cross(rb);
        let delta_dot = rj.tmul_vec(vpb - vpa - st.w.cross(d));
        let phi_dot = jli.mul_vec(rj.tmul_vec(sb.w - st.w));
        let m = &self.muscle;
        // `rate`: the strain rate along the axis. The trunk is pushed along
        // +x when the boot is; the muscle shortens (does work) when the
        // output and the strain rate have opposite signs.
        let sat = |x: T, rate: T, k: usize| {
            let cap = if m.v_max[k] > 0.0 {
                let e = 0.05 * m.cap[k];
                let sgn = x / (x * x + e * e).sqrt();
                let u = -(rate * sgn) * (1.0 / m.v_max[k]);
                if u.val() >= 0.0 {
                    let u = u.min_r(T::cst(0.95));
                    (-u + 1.0) / (u * 4.0 + 1.0) * m.cap[k]
                } else {
                    (-(T::cst(0.5) / (-u * 10.0 + 1.0)) + 1.5) * m.cap[k]
                }
            } else {
                T::cst(m.cap[k])
            };
            let u = x / cap;
            x / (u * u + 1.0).sqrt()
        };
        let sf = Vec3::new(sat(delta.x * m.k[0] + delta_dot.x * m.c[0], delta_dot.x, 0), sat(delta.y * m.k[1] + delta_dot.y * m.c[1], delta_dot.y, 1), sat(delta.z * m.k[2] + delta_dot.z * m.c[2], delta_dot.z, 2));
        let sm = Vec3::new(sat(phi.x * m.k[3] + phi_dot.x * m.c[3], phi_dot.x, 3), sat(phi.y * m.k[4] + phi_dot.y * m.c[4], phi_dot.y, 4), sat(phi.z * m.k[5] + phi_dot.z * m.c[5], phi_dot.z, 5));
        let fa = rj.mul_vec(sf);
        let ma = rj.mul_vec(jli.tmul_vec(sm));
        let wa = Wrench { f: fa, t: (ra + d).cross(fa) + ma };
        let wb = Wrench { f: -fa, t: rb.cross(-fa) - ma };
        (wa, wb, delta, phi)
    }

    /// The leg's reading at the given trunk and boot states.
    pub fn reading(&self, st: &BodyState<f64>, sb: &BodyState<f64>) -> LegReading {
        let (_, wb, delta, phi) = self.wrench(st, sb);
        let rb = sb.r.mul_vec(self.ankle);
        // Torque on the boot about its ankle point.
        LegReading { delta, phi, force: wb.f, torque: wb.t - rb.cross(wb.f) }
    }
}

/// The two legs as one force system.
#[derive(Clone, Debug)]
pub struct Legs {
    pub legs: [Leg; 2],
}

impl Legs {
    fn term<T: Real>(&self, i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (wa, wb, _, _) = self.legs[i].wrench(&s[0], &s[1]);
        out[0] = wa;
        out[1] = wb;
    }
}

impl ForceSystem for Legs {
    fn name(&self) -> &str {
        "legs"
    }
    fn term_count(&self) -> usize {
        2
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::two(self.legs[i].trunk, self.legs[i].boot)
    }
    forward_terms!();
}

/// The binding: toe and heel joints between boot and ski, as on the rig
/// (`edge-bench` `rig.rs` holds the provisional values).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BindingSpec {
    /// Translational stiffness (N/m); the heel's along the ski (N/m).
    pub k: f64,
    pub k_heel_long: f64,
    /// Rotational stiffness at each piece (N·m/rad).
    pub kr: f64,
    /// Damping time constant c/k (s).
    pub beta: f64,
    /// Boot sole length (m): the toe and heel attachments' spacing.
    pub sole: f64,
}

/// The body's build: masses, sizes and the legs' muscles.
#[derive(Clone, Debug, PartialEq)]
pub struct BodySpec {
    /// Trunk mass (kg) and the box (m: depth, width, height) its inertia
    /// is taken from.
    pub trunk_mass: f64,
    pub trunk_box: Vec3,
    /// Boot body mass (kg: shank, foot, shell) and its box.
    pub boot_mass: f64,
    pub boot_box: Vec3,
    /// Boot body centre of mass and ankle point above the sole (m).
    pub boot_com: f64,
    pub ankle: f64,
    /// Hip points below the trunk's centre of mass and half their spacing (m).
    pub hip_below: f64,
    pub hip_half: f64,
    pub muscle: LegMuscle,
    pub binding: BindingSpec,
}

fn box_inertia(m: f64, b: Vec3) -> Mat3 {
    Mat3::diag(Vec3::new(m * (b.y * b.y + b.z * b.z) / 12.0, m * (b.x * b.x + b.z * b.z) / 12.0, m * (b.x * b.x + b.y * b.y) / 12.0))
}

/// The skier in a world: its bodies and systems.
#[derive(Clone, Debug)]
pub struct Skier {
    pub trunk: BodyId,
    pub boots: [BodyId; 2],
    pub legs: SystemId,
    pub bindings: SystemId,
}

impl Skier {
    /// Adds the body onto two skis built in `world` (each with toe and
    /// heel attachments), standing with its hips `leg` (m, hip to ankle)
    /// above the ankles, the trunk oriented as `trunk_rot`. Each boot
    /// takes its ski's orientation at the mount. The legs start at rest.
    pub fn build(world: &mut World, skis: [&SkiModel; 2], spec: &BodySpec, leg: f64, trunk_rot: &Mat3) -> Self {
        let b = &spec.binding;
        let mut boots = [0; 2];
        let mut joints = Vec::new();
        let mut ankles = [Vec3::ZERO; 2];
        for (k, ski) in skis.iter().enumerate() {
            let (toe, heel) = (ski.toe.expect("binding"), ski.heel.expect("binding"));
            let (bt, bh) = (ski.bodies[toe.node], ski.bodies[heel.node]);
            let (toe_w, heel_w) = (world.bodies[bt].point(toe.local), world.bodies[bh].point(heel.local));
            let rot = ski.placement.rot;
            let up = rot.col(2);
            let sole = (toe_w + heel_w) * 0.5;
            let com = sole + up * spec.boot_com;
            ankles[k] = sole + up * spec.ankle;
            let boot = world.add_body(Body::new(if k == 0 { "left boot" } else { "right boot" }, spec.boot_mass, box_inertia(spec.boot_mass, spec.boot_box), com, Quat::from_mat(&rot)));
            boots[k] = boot;
            let states = world.states();
            let kb = |kx: f64| [kx, b.k, b.k, b.kr, b.kr, b.kr];
            let cb = |k: [f64; 6]| k.map(|x| x * b.beta);
            let (toe_k, heel_k) = (kb(b.k), kb(b.k_heel_long));
            joints.push(Joint6::at_rest(boot, &states[boot], bt, &states[bt], toe_w, &rot, toe_k, cb(toe_k)));
            joints.push(Joint6::at_rest(boot, &states[boot], bh, &states[bh], heel_w, &rot, heel_k, cb(heel_k)));
        }
        let bindings = world.add_system(Box::new(Joints::new("binding", joints)));
        // Trunk: its centre of mass above the ankles' midpoint along its
        // own axis, the hips `leg` above the ankles.
        let mid = (ankles[0] + ankles[1]) * 0.5;
        let z = trunk_rot.col(2);
        let com = mid + z * (leg + spec.hip_below);
        let trunk = world.add_body(Body::new("trunk", spec.trunk_mass, box_inertia(spec.trunk_mass, spec.trunk_box), com, Quat::from_mat(trunk_rot)));
        let states = world.states();
        let st = &states[trunk];
        let legs = [0, 1].map(|k| {
            let boot = boots[k];
            let sb = &states[boot];
            // Hip on the boot's side of the trunk's centre line.
            let side = st.r.tmul_vec(ankles[k] - mid).y.signum();
            let hip = Vec3::new(0.0, side * spec.hip_half, -spec.hip_below);
            let ankle = sb.r.tmul_vec(ankles[k] - sb.x);
            let pos = st.r.tmul_vec(ankles[k] - st.point_world(hip));
            let rot = st.r.transpose().mul(&sb.r);
            Leg { trunk, boot, hip, ankle, target: LegTarget { pos, rot }, muscle: spec.muscle }
        });
        let legs = world.add_system(Box::new(Legs { legs }));
        Self { trunk, boots, legs, bindings }
    }

    pub fn legs<'a>(&self, world: &'a World) -> &'a Legs {
        world.system::<Legs>(self.legs)
    }
    pub fn legs_mut<'a>(&self, world: &'a mut World) -> &'a mut Legs {
        world.system_mut::<Legs>(self.legs)
    }
    /// Mass (kg) of trunk and boots.
    pub fn mass(&self, world: &World) -> f64 {
        world.bodies[self.trunk].mass + self.boots.iter().map(|&b| world.bodies[b].mass).sum::<f64>()
    }
}

/// What the rider can know, as of the end of a step (README, "Rider":
/// inner ear, foot pressures, joint angles, vision). Exact, no noise: the
/// precision of body sensing is a listed unreal element. Delays are the
/// rider's to apply.
#[derive(Clone, Copy, Debug)]
pub struct Senses {
    pub t: f64,
    /// Trunk orientation (trunk → world), angular velocity (world), velocity.
    pub trunk_rot: Mat3,
    pub trunk_w: Vec3,
    pub trunk_v: Vec3,
    /// The snow's total force on both skis (N, world): what the feet feel.
    pub foot_force: Vec3,
    /// Each ski's normal load (N), left then right.
    pub loads: [f64; 2],
    /// Upward normal of the undisturbed snow under the boots' midpoint.
    pub snow_normal: Vec3,
    /// Each boot's orientation and ankle point in the trunk's frame (the
    /// ankle relative to the trunk's centre of mass).
    pub boot_rel: [Mat3; 2],
    pub ankle_rel: [Vec3; 2],
    /// Mass (kg) of everything the snow carries: body, boots and skis.
    pub mass: f64,
}

impl Skier {
    /// The rider's senses now. `contacts` are the two skis' contacts and
    /// `carried` the total mass on the snow (body and skis).
    pub fn sense(&self, world: &World, contacts: [&dyn ContactView; 2], carried: f64) -> Senses {
        let tr = &world.bodies[self.trunk];
        let r = tr.rot();
        let legs = self.legs(world);
        let mut foot_force = Vec3::ZERO;
        let mut loads = [0.0; 2];
        for (k, c) in contacts.iter().enumerate() {
            for rep in c.reports() {
                foot_force += rep.force;
                loads[k] += rep.load;
            }
        }
        let boot_rel = self.boots.map(|b| r.transpose().mul(&world.bodies[b].rot()));
        let ankles = [0, 1].map(|k| world.bodies[self.boots[k]].point(legs.legs[k].ankle));
        let ankle_rel = ankles.map(|a| r.tmul_vec(a - tr.x));
        let mid = (ankles[0] + ankles[1]) * 0.5;
        let snow_normal = world.snow.terrain.normal(mid.x, mid.y);
        Senses { t: world.t, trunk_rot: r, trunk_w: tr.w, trunk_v: tr.v, foot_force, loads, snow_normal, boot_rel, ankle_rel, mass: carried }
    }
}

impl BodyState<f64> {
    /// World position of a point given in body coordinates.
    pub fn point_world(&self, local: Vec3) -> Vec3 {
        self.x + self.r.mul_vec(local)
    }
}
