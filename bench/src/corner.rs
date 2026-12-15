//! Cornering bench: one ski on a carriage on flat snow, yaw free. A drive
//! holds the edge angle (roll and pitch, not yaw), keeps the speed along
//! the heading and pushes the carriage sideways with a set force, standing
//! in for the pull of gravity across a slope. The snow alone sets the path:
//! a ski that carves runs on its own edge line, R_path ≈ R_e, whatever the
//! side force; one that does not shows it in minutes rather than the
//! sledge's hours (0007).
//!
//! Bindings as on the sledge: toe and heel joints, heel free along the
//! ski, pitch stiffness `pitch_kr` (0: free, as in Mössner et al. 2014).

use crate::rig::{BINDING_BETA, BINDING_K, BINDING_KR, BOOT_SOLE, HEEL_K_LONG};
use edge_core::body::{Body, BodyId, BodyState, Wrench};
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Real, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, ContactView, Discretization, Placement, SkiDesign, SkiModel, SkiProfile};
use edge_core::snow::{Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::{SystemId, World};

/// The carriage drive. Speed: a damper toward `speed` along the heading
/// (the carriage x axis in the snow plane). Side force: `lateral` along the
/// heading's left (+ toward the ski's +y side, the inside when the edge
/// angle is negative), plus damping `c_lat` of the side velocity (for
/// settling). Attitude: a rotational spring-damper toward the heading frame
/// rolled by `edge`, with its yaw component removed so yaw stays free.
/// With `pitch_free` the spring acts about the heading only (roll), so the
/// carriage pitches freely and the snow's centre of pressure settles under
/// it, as under a balanced skier.
/// With `path` the speed damper and the side force act along and across
/// the carriage's horizontal velocity instead of its heading, so a skidding
/// ski keeps its speed and the push stays normal to the path. With
/// `slip` (rad) as well, the yaw spring-damper (`yaw_k`, `yaw_c`) holds the
/// heading at that slip from the path (the report's sign: the velocity's
/// angle from the heading), for a steady skid.
/// Normal damping `c_n` (diagnostic, off while 0): of the carriage's
/// velocity along `n`, standing in for a skier's legs. Without it the
/// carriage rings on the snow's elastic reload (≈ 25 Hz, barely damped;
/// 0010).
/// Yaw lock (diagnostic, off while `yaw_k` is 0): a spring-damper about
/// `n` toward heading `yaw_dir` and yaw rate `yaw_rate`, to force a pure
/// carve and read the yaw moment the snow then fails to supply.
/// A fall lets go: once the body's up axis lies more than `FALL_TILT` from
/// `n` at the end of a step, the drive applies nothing for the rest of the
/// run (`fallen`, the time). Its frame is the body's x axis in the snow
/// plane, which flips as a falling body pitches through 90°; holding the
/// flipped frame threw the stiff kicker's skier round with 10⁵ J the hold
/// supplied (0017, 2026-12-15). No run that stays up gets near the tilt
/// (a 65° edge is the most).
#[derive(Clone, Debug)]
pub struct Drive {
    pub body: BodyId,
    pub n: Vec3,
    pub edge: f64,
    pub speed: f64,
    pub c_v: f64,
    pub lateral: f64,
    pub c_lat: f64,
    pub c_n: f64,
    pub k_r: f64,
    pub c_r: f64,
    pub pitch_free: bool,
    pub path: bool,
    pub slip: Option<f64>,
    pub yaw_k: f64,
    pub yaw_c: f64,
    pub yaw_dir: Vec3,
    pub yaw_rate: f64,
    pub fallen: Option<f64>,
}

/// The tilt from the snow normal past which the drive lets the body go
/// (rad): 80°.
pub const FALL_TILT: f64 = 80.0 * std::f64::consts::PI / 180.0;

impl Drive {
    fn term<T: Real>(&self, _i: usize, _ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        if self.fallen.is_some() {
            out[0] = Wrench { f: Vec3::zero(), t: Vec3::zero() };
            return;
        }
        let st = &s[0];
        let n = Vec3::cst(self.n);
        let x = st.r.col(0);
        let xh = x - n * x.dot(n);
        let xh = xh * (T::cst(1.0) / xh.dot(xh).sqrt());
        let yh = n.cross(xh);
        let (se, ce) = (T::cst(det::sin(self.edge)), T::cst(det::cos(self.edge)));
        let target = [xh, yh * ce + n * se, n * ce - yh * se];
        // Small-rotation error R·R_tᵀ ≈ I + [e]×: e = ½ Σ t_i × r_i.
        let mut e = Vec3::<T>::zero();
        for (k, t) in target.iter().enumerate() {
            e += t.cross(st.r.col(k)) * T::cst(0.5);
        }
        let (e, w) = if self.pitch_free { (xh * e.dot(xh), xh * st.w.dot(xh)) } else { (e - n * e.dot(n), st.w - n * st.w.dot(n)) };
        let mut torque = e * T::cst(-self.k_r) + w * T::cst(-self.c_r);
        if let (Some(b), true) = (self.slip, self.path) {
            // Target heading: the path direction turned by −slip about n.
            let vh = st.v - n * st.v.dot(n);
            let ph = vh * (T::cst(1.0) / vh.dot(vh).sqrt());
            let t = ph * T::cst(det::cos(-b)) + n.cross(ph) * T::cst(det::sin(-b));
            let s = t.cross(xh).dot(n);
            torque += n * (s * T::cst(-self.yaw_k) - st.w.dot(n) * T::cst(self.yaw_c));
        } else if self.yaw_k > 0.0 {
            let s = Vec3::cst(self.yaw_dir).cross(xh).dot(n);
            torque += n * (s * T::cst(-self.yaw_k) - (st.w.dot(n) - T::cst(self.yaw_rate)) * T::cst(self.yaw_c));
        }
        let (xh, yh) = if self.path {
            let vh = st.v - n * st.v.dot(n);
            let ph = vh * (T::cst(1.0) / vh.dot(vh).sqrt());
            (ph, n.cross(ph))
        } else {
            (xh, yh)
        };
        let v_x = st.v.dot(xh);
        let v_y = st.v.dot(yh);
        let f = xh * ((T::cst(self.speed) - v_x) * T::cst(self.c_v)) + yh * (T::cst(self.lateral) - v_y * T::cst(self.c_lat)) - n * (st.v.dot(n) * T::cst(self.c_n));
        out[0] = Wrench { f, t: torque };
    }

    /// Yaw torque (N·m, about `n`) the lock applies at `st`.
    pub fn yaw_torque(&self, st: &BodyState<f64>) -> f64 {
        if self.yaw_k == 0.0 {
            return 0.0;
        }
        let x = st.r.col(0);
        let xh = x - self.n * x.dot(self.n);
        let xh = xh * (1.0 / xh.norm());
        if let (Some(b), true) = (self.slip, self.path) {
            let vh = st.v - self.n * st.v.dot(self.n);
            let ph = vh * (1.0 / vh.norm());
            let t = ph * det::cos(-b) + self.n.cross(ph) * det::sin(-b);
            return -self.yaw_k * t.cross(xh).dot(self.n) - self.yaw_c * st.w.dot(self.n);
        }
        -self.yaw_k * self.yaw_dir.cross(xh).dot(self.n) - self.yaw_c * (st.w.dot(self.n) - self.yaw_rate)
    }
}

impl ForceSystem for Drive {
    fn name(&self) -> &str {
        "carriage drive"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _i: usize) -> TermBodies {
        TermBodies::one(self.body)
    }
    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        if self.fallen.is_none() && states[self.body].r.col(2).dot(self.n) < det::cos(FALL_TILT) {
            self.fallen = Some(ctx.t);
        }
    }
    edge_core::forward_terms!();
}

#[derive(Clone, Debug)]
pub struct CornerSpec {
    pub ski: SkiDesign,
    pub pack: Snowpack,
    /// Carriage mass (kg), the ski's load.
    pub load: f64,
    /// Edge angle (rad), rig convention: negative tilts the topsheet to the
    /// ski's left, a left turn.
    pub edge_angle: f64,
    pub pitch_kr: f64,
    pub h: f64,
    pub disc: Discretization,
    /// The column contact's settings (decision 0010).
    pub columns: ColumnSettings,
}

pub struct Corner {
    pub world: World,
    pub ski: SkiModel,
    pub contact: SystemId,
    pub carriage: BodyId,
    pub drive: SystemId,
    /// The second ski of [`Corner::build_pair`] and its contact.
    pub second: Option<(SkiModel, SystemId)>,
    /// With a skier ([`Corner::build_skier`]): the boots and the legs; the
    /// carriage is then the skier's body.
    pub boots: Vec<BodyId>,
    pub legs: Option<SystemId>,
    /// The skier's air drag ([`edge_core::skier::AirDrag`]), when on.
    pub drag: Option<SystemId>,
}

/// A ski's toe and heel binding bodies and their world points.
type BindingEnds = (BodyId, BodyId, Vec3, Vec3);

/// The skier of [`Corner::build_skier`] (0017): boots of `boot_mass` (kg:
/// boot, foot and shank) bound to the skis, a body of the rest of the
/// mass on legs `leg_len` (m, hip to ankle) long, its centre `com_above_hip`
/// above hips `hip_half_width` either side of its centre line.
#[derive(Clone, Debug)]
pub struct SkierSpec {
    pub boot_mass: f64,
    pub leg_len: f64,
    pub com_above_hip: f64,
    pub hip_half_width: f64,
    /// The body's roll at build (rad, the edge's sign; None: with the skis).
    /// A balanced skier leans less than the skis are edged; the difference
    /// is angulation.
    pub lean: Option<f64>,
    /// Air drag on the body (0023).
    pub drag: bool,
}

impl Default for SkierSpec {
    fn default() -> Self {
        Self { boot_mass: 6.7, leg_len: 0.70, com_above_hip: 0.15, hip_half_width: 0.09, lean: None, drag: true }
    }
}

impl Corner {
    pub fn build(spec: &CornerSpec) -> Self {
        Self::build_skis(spec, &[0.0])
    }

    /// Two skis `stance` (m) apart between their centre lines, side by side
    /// across the heading, bound to one carriage of twice `spec.load`, each
    /// with its own contact on the one snow: the second ski meets the
    /// first's track. `contact`, `ski` and the edge radius are the first
    /// ski's (+y side).
    pub fn build_pair(spec: &CornerSpec, stance: f64) -> Self {
        Self::build_skis(spec, &[0.5 * stance, -0.5 * stance])
    }

    fn build_skis(spec: &CornerSpec, offsets: &[f64]) -> Self {
        let (mut world, skis, rot) = Self::place_skis(spec, offsets);
        let ends = Self::binding_ends(&world, &skis);
        let n = offsets.len() as f64;
        let mid = ends.iter().fold(Vec3::ZERO, |a, e| a + (e.2 + e.3) * (0.5 / n));
        let centre = mid + rot.mul_vec(Vec3::new(0.0, 0.0, 0.1));
        let m = spec.load * n;
        let span = offsets.iter().fold(0.0f64, |a, &o| a.max(o)) - offsets.iter().fold(0.0f64, |a, &o| a.min(o));
        let (lx, ly, lz) = (0.3, 0.12 + span, 0.2);
        let inertia = Mat3::diag(Vec3::new(m * (ly * ly + lz * lz) / 12.0, m * (lx * lx + lz * lz) / 12.0, m * (lx * lx + ly * ly) / 12.0));
        let carriage = world.add_body(Body::new("carriage", m, inertia, centre, Quat::from_mat(&rot)));
        let ends: Vec<_> = ends.into_iter().map(|e| (carriage, e)).collect();
        Self::finish(world, spec, skis, &ends, rot, carriage, n, Vec::new(), None)
    }

    /// A skier on two skis `stance` (m) apart, or on one ski (stance 0):
    /// a boot bound to each ski, the body on a leg per boot (0017). The
    /// drive acts on the body, so the legs stand between it and the skis.
    /// Total mass `spec.load` per ski, as on the carriage.
    pub fn build_skier(spec: &CornerSpec, stance: f64, sk: &SkierSpec) -> Self {
        use edge_core::skier::{AirDrag, Leg, LegParams, Legs};
        let offsets: Vec<f64> = if stance > 0.0 { vec![0.5 * stance, -0.5 * stance] } else { vec![0.0] };
        let n = offsets.len() as f64;
        let (mut world, skis, rot) = Self::place_skis(spec, &offsets);
        let ends = Self::binding_ends(&world, &skis);
        let box_inertia = |m: f64, l: [f64; 3]| Mat3::diag(Vec3::new(m * (l[1] * l[1] + l[2] * l[2]) / 12.0, m * (l[0] * l[0] + l[2] * l[2]) / 12.0, m * (l[0] * l[0] + l[1] * l[1]) / 12.0));
        let q = Quat::from_mat(&rot);
        let mut boots = Vec::new();
        let mut bound = Vec::new();
        let mut ankle_mid = Vec3::ZERO;
        for e in ends {
            let centre = (e.2 + e.3) * 0.5 + rot.mul_vec(Vec3::new(0.0, 0.0, 0.1));
            let b = world.add_body(Body::new("boot", sk.boot_mass, box_inertia(sk.boot_mass, [0.3, 0.12, 0.2]), centre, q));
            ankle_mid += centre * (1.0 / n);
            boots.push(b);
            bound.push((b, e));
        }
        let m_body = spec.load * n - n * sk.boot_mass;
        let brot = sk.lean.map_or(rot, |l| Mat3::exp_rot(Vec3::new(l, 0.0, 0.0)));
        let com = ankle_mid + brot.mul_vec(Vec3::new(0.0, 0.0, sk.leg_len + sk.com_above_hip));
        let body = world.add_body(Body::new("skier", m_body, box_inertia(m_body, [0.25, 0.35, 0.9]), com, Quat::from_mat(&brot)));
        let states = world.states();
        let params = LegParams::expert(spec.load * n);
        let legs: Vec<Leg> = boots
            .iter()
            .zip(&offsets)
            .map(|(&b, &dy)| {
                let hip = Vec3::new(0.0, if stance > 0.0 { sk.hip_half_width * dy.signum() } else { 0.0 }, -sk.com_above_hip);
                let (sa, sb) = (&states[body], &states[b]);
                let target_pos = sa.r.tmul_vec(sb.x - (sa.x + sa.r.mul_vec(hip)));
                Leg { body, boot: b, hip, ankle: Vec3::ZERO, target_pos, target_rot: sa.r.transpose().mul(&sb.r), preload: m_body * 9.81 / n, p: params }
            })
            .collect();
        let drag = sk.drag.then(|| AirDrag::skier(&legs, &world.bodies, &states));
        let legs = world.add_system(Box::new(Legs { legs }));
        let mut c = Self::finish(world, spec, skis, &bound, rot, body, n, boots, Some(legs));
        c.drag = drag.map(|d| c.world.add_system(Box::new(d)));
        // The drive's roll hold, while it holds, holds the body's lean.
        c.drive_mut().edge = sk.lean.unwrap_or(spec.edge_angle);
        c
    }

    /// The world with the skis placed `offsets` (m) across, edged and
    /// lowered onto flat snow; and the rotation of the edge.
    fn place_skis(spec: &CornerSpec, offsets: &[f64]) -> (World, Vec<(SkiModel, ColumnContact)>, Mat3) {
        let mut world = World::new(spec.h);
        world.newton.tol_velocity = crate::rig::COLUMN_NEWTON_TOL;
        world.newton.tol_residual = crate::rig::COLUMN_NEWTON_TOL;
        world.newton.chord = crate::rig::COLUMN_CHORD;
        let terrain = Terrain::slope(Vec3::ZERO, 0.0, vec![]);
        let rot = Mat3::exp_rot(Vec3::new(spec.edge_angle, 0.0, 0.0));
        let mut skis: Vec<(SkiModel, ColumnContact)> = Vec::new();
        for &dy in offsets {
            let profile = SkiProfile::new(spec.ski.clone());
            let s_mount = profile.s_mount();
            let origin = rot.mul_vec(Vec3::new(-s_mount, 0.0, 0.0)) + Vec3::new(0.0, dy, 0.05);
            let ski = SkiModel::build(&mut world, profile, spec.disc, Placement { origin, rot }, Some(BOOT_SOLE));
            let contact = ColumnContact::new(&ski, spec.columns);
            // Lower until the lowest section vertex is 10 µm above the snow.
            let states = world.states();
            let mut gap = f64::INFINITY;
            for (k, st) in contact.stations().iter().enumerate() {
                let (p, r) = st.pose(&states[ski.bodies[st.node]], &states[ski.bodies[st.node + 1]]);
                for v in &contact.sections()[k].verts {
                    gap = gap.min((p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z);
                }
            }
            let shift = Vec3::new(0.0, 0.0, -(gap - 1e-5));
            for &b in &ski.bodies {
                world.bodies[b].x += shift;
            }
            let mut ski = ski;
            ski.placement = Placement { origin: origin + shift, rot };
            skis.push((ski, contact));
        }
        world.snow = Snow::new(terrain, spec.pack.clone());
        (world, skis, rot)
    }

    /// Each ski's toe and heel binding bodies and world points.
    fn binding_ends(world: &World, skis: &[(SkiModel, ColumnContact)]) -> Vec<BindingEnds> {
        skis.iter()
            .map(|(ski, _)| {
                let (toe, heel) = (ski.toe.expect("binding"), ski.heel.expect("binding"));
                let (bt, bh) = (ski.bodies[toe.node], ski.bodies[heel.node]);
                (bt, bh, world.bodies[bt].point(toe.local), world.bodies[bh].point(heel.local))
            })
            .collect()
    }

    /// Bindings from each `(boot, ends)`, the contacts and the drive on `driven`.
    #[allow(clippy::too_many_arguments)]
    fn finish(mut world: World, spec: &CornerSpec, skis: Vec<(SkiModel, ColumnContact)>, bound: &[(BodyId, BindingEnds)], rot: Mat3, driven: BodyId, n: f64, boots: Vec<BodyId>, legs: Option<SystemId>) -> Self {
        let states = world.states();
        let kb = |kx: f64| [kx, BINDING_K, BINDING_K, BINDING_KR, spec.pitch_kr, BINDING_KR];
        let cb = |k: [f64; 6]| k.map(|x| x * BINDING_BETA);
        let (toe_k, heel_k) = (kb(BINDING_K), kb(HEEL_K_LONG));
        let mut binding = Vec::new();
        for &(boot, (bt, bh, toe_w, heel_w)) in bound {
            binding.push(Joint6::at_rest(boot, &states[boot], bt, &states[bt], toe_w, &rot, toe_k, cb(toe_k)));
            binding.push(Joint6::at_rest(boot, &states[boot], bh, &states[bh], heel_w, &rot, heel_k, cb(heel_k)));
        }
        world.add_system(Box::new(Joints::new("binding", binding)));
        let m: f64 = world.bodies.iter().filter(|b| b.name == "carriage" || b.name == "skier" || b.name == "boot").map(|b| b.mass).sum();
        let mut skis = skis.into_iter();
        let (ski, contact) = skis.next().expect("a ski");
        let contact = world.add_system(Box::new(contact));
        let second = skis.next().map(|(s, c)| (s, world.add_system(Box::new(c))));
        let drive = world.add_system(Box::new(Drive { body: driven, n: Vec3::Z, edge: spec.edge_angle, speed: 0.0, c_v: 10.0 * m, lateral: 0.0, c_lat: 10.0 * m, c_n: 0.0, k_r: 2.0e5 * n, c_r: 2.0e5 * n * 2.0e-3, pitch_free: false, path: false, slip: None, yaw_k: 0.0, yaw_c: 0.0, yaw_dir: Vec3::X, yaw_rate: 0.0, fallen: None }));
        Self { world, ski, contact, carriage: driven, drive, second, boots, legs, drag: None }
    }

    pub fn contact(&self) -> &dyn ContactView {
        self.world.system::<ColumnContact>(self.contact)
    }

    /// Columns in contact at the last commit (column contact only).
    pub fn column_count(&self) -> usize {
        self.world.system::<ColumnContact>(self.contact).last_columns
    }

    pub fn drive_mut(&mut self) -> &mut Drive {
        self.world.system_mut::<Drive>(self.drive)
    }

    /// Set every body moving along the carriage heading at `speed` and
    /// turning at `omega` (rad/s) about the vertical through the carriage.
    pub fn launch(&mut self, speed: f64, omega: f64) {
        self.launch_at(speed, omega, 0.0);
    }

    /// [`Corner::launch`] with the velocity at `slip` (rad, the report's
    /// sign) from the heading.
    pub fn launch_at(&mut self, speed: f64, omega: f64, slip: f64) {
        let c = self.world.bodies[self.carriage].x;
        let x = self.world.bodies[self.carriage].rot().col(0);
        let xh = Vec3::new(x.x, x.y, 0.0) * (1.0 / (x.x * x.x + x.y * x.y).sqrt());
        let xh = xh * det::cos(slip) + Vec3::Z.cross(xh) * det::sin(slip);
        let w = Vec3::new(0.0, 0.0, omega);
        for b in self.world.bodies.iter_mut() {
            b.v = xh * speed + w.cross(b.x - c);
            b.w = w;
            b.reset_history();
        }
    }

    /// Signed radius (m) of the ski's edge line as it lies in the snow; see
    /// [`edge_line_radius`].
    pub fn edge_radius(&self) -> f64 {
        let x = self.world.bodies[self.carriage].rot().col(1);
        let inside = Vec3::new(x.x, x.y, 0.0);
        edge_line_radius(&self.world, &self.ski, self.contact(), Vec3::Z, inside)
    }
}

/// Radius (m) of the circle through the lowest section vertex of each
/// loaded station (load > 0.5 N), in the plane normal to `n`, least squares
/// (Kåsa). Positive when its centre lies toward `inside`. NaN with fewer
/// than three loaded stations.
pub fn edge_line_radius(world: &World, ski: &SkiModel, c: &dyn ContactView, n: Vec3, inside: Vec3) -> f64 {
    let states = world.states();
    let a = if n.x.abs() < 0.9 { n.cross(Vec3::X) } else { n.cross(Vec3::Y) };
    let a = a * (1.0 / a.norm());
    let b = n.cross(a);
    let mut pts = Vec::new();
    for (k, (st, rep)) in c.stations().iter().zip(c.reports()).enumerate() {
        if rep.load <= 0.5 {
            continue;
        }
        let (p, r) = st.pose(&states[ski.bodies[st.node]], &states[ski.bodies[st.node + 1]]);
        let q = c.sections()[k].verts.iter().map(|v| p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).min_by(|x, y| x.dot(n).total_cmp(&y.dot(n))).unwrap();
        pts.push((q.dot(a), q.dot(b)));
    }
    if pts.len() < 3 {
        return f64::NAN;
    }
    let m = pts.len() as f64;
    let (cx, cy) = (pts.iter().map(|p| p.0).sum::<f64>() / m, pts.iter().map(|p| p.1).sum::<f64>() / m);
    // Normal equations of x² + y² + D x + E y + F = 0, centred coordinates.
    let mut a3 = [[0.0f64; 3]; 3];
    let mut b3 = [0.0f64; 3];
    for &(x, y) in &pts {
        let (x, y) = (x - cx, y - cy);
        let row = [x, y, 1.0];
        for r in 0..3 {
            for cc in 0..3 {
                a3[r][cc] += row[r] * row[cc];
            }
            b3[r] -= row[r] * (x * x + y * y);
        }
    }
    let det3 = |m: &[[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let dt = det3(&a3);
    let mut sol = [0.0; 3];
    for (j, x) in sol.iter_mut().enumerate() {
        let mut mj = a3;
        for r in 0..3 {
            mj[r][j] = b3[r];
        }
        *x = det3(&mj) / dt;
    }
    let side = -0.5 * (sol[0] * inside.dot(a) + sol[1] * inside.dot(b));
    (0.25 * (sol[0] * sol[0] + sol[1] * sol[1]) - sol[2]).sqrt() * side.signum()
}
