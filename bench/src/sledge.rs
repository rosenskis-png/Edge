//! A sledge on two skis: the system-level validation fixture of Mössner et
//! al. (2014) (field runs: Mössner et al. 2001, Stuben). A rigid frame holds
//! both skis at a fixed edge angle through bindings; nothing steers it, so
//! the turn it makes on a planar slope is the skis' and the snow's alone.
//!
//! The frame is one rigid body; each ski hangs from it by the toe and heel
//! binding joints of [`crate::rig`], with the heel free along the ski (the
//! paper's heel slide) and, at both, the pitch free (their spherical
//! boot-sole joints, [`SledgeSpec::pitch_kr`]): the ski bends under the
//! boot. Clamped there instead, a GS ski on their hard snow keeps its
//! centre off the snow and turns at ~44 m, not the measured ~25 m. Both skis are placed edged on the slope
//! before the frame is fixed to them, so the frame's legs have whatever
//! lengths that takes. Air drag acts at the frame's centre of mass.
//!
//! Not given by the paper and so assumptions here (docs/provenance.md):
//! stance width, centre-of-mass height and lateral position, frame inertia.

use crate::rig::{BINDING_BETA, BINDING_K, BINDING_KR, BOOT_SOLE, HEEL_K_LONG};
use edge_core::body::{Body, BodyId, BodyState, Wrench};
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Real, Vec3};
use edge_core::ski::{ContactSettings, Discretization, Placement, SkiContact, SkiDesign, SkiModel, SkiProfile};
use edge_core::snow::{Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::{SystemId, World};

/// Half-step retries allowed per step ([`World::step_retry`]): down to h/32.
/// The steps that fail are the step sweep's (0003 e): its bridges switch
/// as the swept hull changes topology, and its crush flux also loads the
/// friction. At h/32 the across travel per step falls under SWEEP_RAMP,
/// where the sweep blends out.
pub const RETRY_DEPTH: u32 = 5;

/// Quadratic air drag F = −½ρC_dA|v|v at a body's centre of mass.
#[derive(Clone, Debug)]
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

/// Linear and angular damping of a body against the ground, for settling
/// the sledge into the snow before the run (off during the run).
#[derive(Clone, Debug)]
pub struct Damper {
    pub body: BodyId,
    /// N·s/m and N·m·s/rad.
    pub c: f64,
    pub c_ang: f64,
}

impl Damper {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let mut w = Wrench::at(s[0].v * T::cst(-self.c), Vec3::cst(Vec3::ZERO));
        w.t += s[0].w * T::cst(-self.c_ang);
        out[0] = w;
    }
}

impl ForceSystem for Damper {
    fn name(&self) -> &str {
        "settling damper"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::one(self.body)
    }
    edge_core::forward_terms!();
}

#[derive(Clone, Debug)]
pub struct SledgeSpec {
    pub ski: SkiDesign,
    pub pack: Snowpack,
    /// Slope of the snow (rad); the fall line is −x.
    pub slope: f64,
    /// Total mass, skis included (kg).
    pub mass: f64,
    /// Edge angle of both skis relative to the slope (rad), rig convention:
    /// negative tilts the topsheets to the skis' left, a left turn.
    pub edge_angle: f64,
    /// Heading of the ski axis (tail → tip) from world +x about the slope
    /// normal (rad): π points the tips down the fall line.
    pub heading: f64,
    /// Lateral distance between the two boot centres in the slope plane (m).
    pub stance: f64,
    /// Height of the frame's centre of mass above the slope (m).
    pub com_height: f64,
    /// Lateral position of the centre of mass from the outer boot toward
    /// the inner, as a fraction of the stance.
    pub com_lateral: f64,
    /// ½ρC_dA (kg/m).
    pub drag: f64,
    /// Rotational stiffness of each binding joint about the ski's lateral
    /// axis (N·m/rad). Their model joins boot sole and binding with
    /// spherical joints (Mössner et al. 2014), so 0: the ski bends freely
    /// between toe and heel. [`BINDING_KR`] clamps it straight there.
    pub pitch_kr: f64,
    pub h: f64,
    pub disc: Discretization,
    pub contact: ContactSettings,
}

pub struct Sledge {
    pub world: World,
    /// Outer (turn's outside) ski first.
    pub skis: [SkiModel; 2],
    pub contacts: [SystemId; 2],
    pub frame: BodyId,
    pub damper: SystemId,
    /// Unit vector along the heading in the slope plane.
    pub forward: Vec3,
    /// Slope plane: unit downhill and unit normal.
    pub downhill: Vec3,
    pub normal: Vec3,
}

impl Sledge {
    pub fn build(spec: &SledgeSpec) -> Self {
        let mut world = World::new(spec.h);
        let terrain = Terrain::Slope { origin: Vec3::ZERO, slope: spec.slope, waves: vec![] };
        let tilt = Mat3::exp_rot(Vec3::new(0.0, -spec.slope, 0.0));
        let normal = tilt.mul_vec(Vec3::Z);
        let downhill = tilt.mul_vec(Vec3::new(-1.0, 0.0, 0.0));
        let yaw = tilt.mul(&Mat3::exp_rot(Vec3::new(0.0, 0.0, spec.heading)));
        let rot = yaw.mul(&Mat3::exp_rot(Vec3::new(spec.edge_angle, 0.0, 0.0)));
        // The inner ski is on the side the topsheets lean toward.
        let inward = yaw.mul_vec(Vec3::Y) * (-spec.edge_angle.signum());
        let profile = SkiProfile::new(spec.ski.clone());
        let s_mount = profile.s_mount();
        let mut skis = Vec::new();
        let mut contacts = Vec::new();
        for i in 0..2 {
            let mount = inward * (spec.stance * i as f64);
            let origin = mount - rot.mul_vec(Vec3::new(s_mount, 0.0, 0.0)) + normal * 0.05;
            let ski = SkiModel::build(&mut world, profile.clone(), spec.disc, Placement { origin, rot }, Some(BOOT_SOLE));
            let contact = SkiContact::new(&ski, spec.contact);
            // Lower until the lowest section vertex is 10 µm above the snow.
            let states = world.states();
            let mut gap = f64::INFINITY;
            for (k, st) in contact.stations().iter().enumerate() {
                let (p, r) = st.pose(&states[ski.bodies[st.node]], &states[ski.bodies[st.node + 1]]);
                for v in &contact.sections()[k].verts {
                    let q = p + r.mul_vec(Vec3::new(0.0, v[0], v[1]));
                    gap = gap.min((q.z - terrain.height(q.x, q.y)) * normal.z);
                }
            }
            let shift = normal * (-(gap - 1e-5));
            for &b in &ski.bodies {
                world.bodies[b].x += shift;
            }
            let mut ski = ski;
            ski.placement = Placement { origin: origin + shift, rot };
            skis.push(ski);
            contacts.push(contact);
        }
        let ski_mass: f64 = skis.iter().flat_map(|s| s.bodies.iter()).map(|&b| world.bodies[b].mass).sum();
        let m = spec.mass - ski_mass;
        assert!(m > 0.0, "sledge mass {} kg below the skis' {ski_mass:.2} kg", spec.mass);
        // Frame centre of mass: over the boot centres, at com_height above
        // the slope plane (through the origin).
        let lateral = inward * (spec.stance * spec.com_lateral);
        let centre = lateral + normal * spec.com_height;
        let (lx, ly, lz) = (0.6, spec.stance + 0.2, 0.4);
        let inertia = Mat3::diag(Vec3::new(m * (ly * ly + lz * lz) / 12.0, m * (lx * lx + lz * lz) / 12.0, m * (lx * lx + ly * ly) / 12.0));
        let frame = world.add_body(Body::new("sledge", m, inertia, centre, Quat::from_mat(&yaw)));
        let states = world.states();
        let kb = |kx: f64| [kx, BINDING_K, BINDING_K, BINDING_KR, BINDING_KR, BINDING_KR];
        let cb = |k: [f64; 6]| k.map(|x| x * BINDING_BETA);
        let (mut toe_k, mut heel_k) = (kb(BINDING_K), kb(HEEL_K_LONG));
        toe_k[4] = spec.pitch_kr;
        heel_k[4] = spec.pitch_kr;
        let mut binding = Vec::new();
        for ski in &skis {
            let (toe, heel) = (ski.toe.expect("binding"), ski.heel.expect("binding"));
            let (bt, bh) = (ski.bodies[toe.node], ski.bodies[heel.node]);
            let toe_w = world.bodies[bt].point(toe.local);
            let heel_w = world.bodies[bh].point(heel.local);
            binding.push(Joint6::at_rest(frame, &states[frame], bt, &states[bt], toe_w, &rot, toe_k, cb(toe_k)));
            binding.push(Joint6::at_rest(frame, &states[frame], bh, &states[bh], heel_w, &rot, heel_k, cb(heel_k)));
        }
        world.add_system(Box::new(Joints::new("binding", binding)));
        world.add_system(Box::new(AirDrag { body: frame, k: spec.drag }));
        let contacts: Vec<SystemId> = contacts.into_iter().map(|c| world.add_system(Box::new(c))).collect();
        world.snow = Snow::new(terrain, spec.pack.clone());
        let damper = world.add_system(Box::new(Damper { body: frame, c: 0.0, c_ang: 0.0 }));
        let mut it = skis.into_iter();
        let skis = [it.next().unwrap(), it.next().unwrap()];
        Self { world, skis, contacts: [contacts[0], contacts[1]], frame, damper, forward: yaw.mul_vec(Vec3::X), downhill, normal }
    }

    /// Let the sledge sink into the snow under its weight for `duration`
    /// (s) with the frame damped (c, c_ang: N·s/m, N·m·s/rad), so the run
    /// starts from a settled imprint rather than a drop.
    /// Returns the number of steps that needed the half-step retry.
    pub fn settle(&mut self, duration: f64, c: f64, c_ang: f64) -> Result<usize, String> {
        *self.world.system_mut::<Damper>(self.damper) = Damper { body: self.frame, c, c_ang };
        let n = (duration / self.world.h()).round() as usize;
        let mut retried = 0;
        for i in 0..n {
            match self.world.step_retry(RETRY_DEPTH) {
                Ok((_, k)) => retried += usize::from(k > 1),
                Err(e) => return Err(format!("settle step {i} of {n}: {e:?}{}", self.retrace())),
            }
            self.print_retries();
        }
        self.world.system_mut::<Damper>(self.damper).c = 0.0;
        self.world.system_mut::<Damper>(self.damper).c_ang = 0.0;
        Ok(retried)
    }

    /// With RETRY_LOG set, prints (and clears) the world's record of split
    /// steps.
    pub fn print_retries(&mut self) {
        if std::env::var("RETRY_LOG").is_err() {
            return;
        }
        for m in self.world.retry_log.get_or_insert_with(Vec::new).drain(..) {
            println!("  retried: {m}");
        }
    }

    /// After a failed step: with NEWTON_TRACE set, retry it recording the
    /// Newton iterates (residual before, step length, residual after, full
    /// correction, descent probes at ε = 1e-4 and 1e-8).
    pub fn retrace(&mut self) -> String {
        if std::env::var("NEWTON_TRACE").is_err() {
            return String::new();
        }
        self.world.newton_trace = Some(Vec::new());
        let _ = self.world.step();
        let rows = self.world.newton_trace.take().unwrap_or_default();
        rows.iter().map(|r| format!("\n    r0 {:.3e} α {:.4} r {:.3e} |d| {:.3e} probe {:+.3} {:+.3}", r[0], r[1], r[2], r[3], r[4], r[5])).collect()
    }

    /// Start the run: every body moves along the heading at `speed`.
    pub fn launch(&mut self, speed: f64) {
        let v0 = self.forward * speed;
        for b in self.world.bodies.iter_mut() {
            b.v = v0;
            b.w = Vec3::ZERO;
            b.reset_history();
        }
    }

    pub fn contact(&self, i: usize) -> &SkiContact {
        self.world.system::<SkiContact>(self.contacts[i])
    }

    /// Base centre of ski `i` at its mount point (world), interpolated
    /// between the contact stations either side, and the frame of the
    /// nearer station (x along the ski, z the base normal).
    pub fn mount_pose(&self, i: usize) -> (Vec3, Mat3) {
        let c = self.contact(i);
        let sm = self.skis[i].profile.s_mount();
        let st = c.stations();
        let k = st.partition_point(|x| x.s <= sm).clamp(1, st.len() - 1);
        let states = self.world.states();
        let pose = |j: usize| {
            let s = &st[j];
            s.pose(&states[self.skis[i].bodies[s.node]], &states[self.skis[i].bodies[s.node + 1]])
        };
        let ((a, ra), (b, rb)) = (pose(k - 1), pose(k));
        let w = (sm - st[k - 1].s) / (st[k].s - st[k - 1].s);
        (a + (b - a) * w, if w < 0.5 { ra } else { rb })
    }
}
