//! The discretized ski: a geometrically exact (Cosserat) rod.
//!
//! - **Nodes** are rigid bodies at chord coordinates s₀ = 0 < s₁ < … < s_N = L.
//!   Each carries the mass and rotational inertia of its tributary length,
//!   integrated from the continuous profile. Its body frame is the rest
//!   tangent frame of the neutral axis at sᵢ (x toward the tip, y to the
//!   ski's left, z out of the topsheet).
//! - **Elements** join consecutive nodes with a six-DOF elastic joint at the
//!   element midpoint whose stiffnesses are the integrated compliances of the
//!   real section over the element: 1/k = ∫ ds_arc / (EA, κGA, GJ, EI).
//!   Damping is stiffness-proportional per deformation family, placed so
//!   that the first free-free mode of each family has the design loss factor.
//! - **Stations** are where the snow touches the ski. They are decoupled
//!   from the structural resolution: a station's pose is a smooth function
//!   of its two neighbouring nodes (cubic Hermite position from the nodes'
//!   positions and tangents, interpolated rotation), corrected so the rest
//!   pose is exact. Forces on stations reach the nodes through the
//!   transpose of that map (virtual work), so no energy is created. This
//!   avoids the polygonal base a chain of rigid segments would have: on ice,
//!   where penetration is ~0.1 mm, a 0.06 mm sagitta per segment would put
//!   artificial pressure spikes at every joint.
//!
//! Nodes are forced at the binding toe and heel attachment points so the
//! binding loads the rod exactly where real screws are.

use super::profile::{RefOmegas, SkiProfile};
use crate::body::{Body, BodyId, BodyState};
use crate::joint::{Joint6, Joints};
use crate::math::{Mat3, Quat, Real, Vec3, det, exp_rot};
use crate::world::{SystemId, World};

/// Discretization settings. Resolution must not change results beyond the
/// convergence tolerance (Milestone 1 gate).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Discretization {
    /// Longest structural element (m).
    pub element_length: f64,
    /// Largest rest turning angle of the neutral axis across one element
    /// (rad): concentrates elements in the shovel and kick, where the rest
    /// shape bends sharply and couples torsion with edgewise bending.
    pub max_turn: f64,
    /// Contact station spacing (m).
    pub station_spacing: f64,
}

impl Default for Discretization {
    fn default() -> Self {
        Self { element_length: 0.09, max_turn: 0.08, station_spacing: 0.04 }
    }
}

/// Where the ski is put in the world: maps ski reference coordinates
/// (origin on the contact line at the tail end, x along the chord toward the
/// tip, z out of the topsheet) to world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub origin: Vec3,
    pub rot: Mat3,
}

impl Placement {
    pub fn apply(&self, p: Vec3) -> Vec3 {
        self.origin + self.rot.mul_vec(p)
    }
}

/// A contact station: geometry and how its pose follows the nodes.
#[derive(Clone, Debug)]
pub struct Station {
    /// Chord coordinate.
    pub s: f64,
    /// Length of ski this station represents (m).
    pub tributary: f64,
    /// Element (node pair `node`, `node + 1`) the station lies in, and the
    /// fraction along it.
    pub node: usize,
    pub w: f64,
    /// Neutral-axis points of the two nodes in their body coordinates.
    pub la: Vec3,
    pub lb: Vec3,
    /// Rest arc length of the element (scales the Hermite tangents).
    pub arc: f64,
    /// Rest correction: base-centre offset and frame relative to the
    /// interpolated frame.
    pub c_off: Vec3,
    pub c_rot: Mat3,
    pub half_width: f64,
    pub thickness: f64,
}

impl Station {
    /// World pose of the station's base centre: point on the base at the
    /// ski's centreline, and frame (x along the ski, y to its left, z the
    /// base normal pointing out of the topsheet). `a`, `b` are the states of
    /// nodes `node` and `node + 1`.
    pub fn pose<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>) -> (Vec3<T>, Mat3<T>) {
        self.pose_rel(a, b, Self::rel_log(a, b))
    }
    /// The nodes' relative rotation log(R_aᵀ R_b), which every station of
    /// an element shares.
    pub fn rel_log<T: Real>(a: &BodyState<T>, b: &BodyState<T>) -> Vec3<T> {
        a.r.transpose().mul(&b.r).log_rot()
    }
    /// [`Station::pose`] given the element's [`Station::rel_log`].
    pub fn pose_rel<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>, rel: Vec3<T>) -> (Vec3<T>, Mat3<T>) {
        let pa = a.point(self.la);
        let pb = b.point(self.lb);
        let ta = a.r.col(0) * T::cst(self.arc);
        let tb = b.r.col(0) * T::cst(self.arc);
        let ph = hermite(pa, ta, pb, tb, self.w);
        let rw = a.r.mul(&exp_rot(rel * T::cst(self.w)));
        let p = ph + rw.mul_vec(Vec3::cst(self.c_off));
        let r = rw.mul(&Mat3::cst(&self.c_rot));
        (p, r)
    }
}

/// Where a binding piece attaches: node index and attachment point/frame in
/// that node's body coordinates (the boot-sole level above the topsheet).
#[derive(Clone, Copy, Debug)]
pub struct Attachment {
    pub node: usize,
    pub local: Vec3,
    pub frame: Mat3,
}

#[derive(Clone, Debug)]
pub struct SkiModel {
    pub profile: SkiProfile,
    pub disc: Discretization,
    pub node_s: Vec<f64>,
    pub bodies: Vec<BodyId>,
    /// Neutral-axis point at sᵢ in node body coordinates.
    pub node_point: Vec<Vec3>,
    pub rod: SystemId,
    pub stations: Vec<Station>,
    pub toe: Option<Attachment>,
    pub heel: Option<Attachment>,
    pub omegas: RefOmegas,
    pub placement: Placement,
}

/// Rest tangent frame of the neutral axis at `s` in ski coordinates.
fn tangent_frame(p: &SkiProfile, s: f64) -> Mat3 {
    let m = p.neutral_slope(s);
    let n = (1.0 + m * m).sqrt();
    let ex = Vec3::new(1.0 / n, 0.0, m / n);
    let ey = Vec3::Y;
    Mat3::from_cols(ex, ey, ex.cross(ey))
}

fn neutral_point(p: &SkiProfile, s: f64) -> Vec3 {
    Vec3::new(s, 0.0, p.neutral_height(s))
}

fn hermite<T: Real>(pa: Vec3<T>, ta: Vec3<T>, pb: Vec3<T>, tb: Vec3<T>, w: f64) -> Vec3<T> {
    let (w2, w3) = (w * w, w * w * w);
    let h00 = 2.0 * w3 - 3.0 * w2 + 1.0;
    let h10 = w3 - 2.0 * w2 + w;
    let h01 = -2.0 * w3 + 3.0 * w2;
    let h11 = w3 - w2;
    pa.scale(h00) + ta.scale(h10) + pb.scale(h01) + tb.scale(h11)
}

/// Mass, CoM and inertia (about the CoM, in the frame `frame`) of the ski
/// between chord coordinates a and b, plus optional point masses.
fn mass_properties(p: &SkiProfile, a: f64, b: f64, points: &[(f64, Vec3)], frame: &Mat3) -> (f64, Vec3, Mat3) {
    // Accumulate mass, first and second moments in ski coordinates.
    let mut m = 0.0;
    let mut mx = Vec3::ZERO;
    let mut j = [[0.0; 3]; 3]; // Σ m p pᵀ + section terms (as a second-moment tensor)
    let add_point = |dm: f64, pos: Vec3, sec: Option<(&Mat3, Vec3)>, m: &mut f64, mx: &mut Vec3, j: &mut [[f64; 3]; 3]| {
        *m += dm;
        *mx += pos * dm;
        let pa = pos.to_array();
        for r in 0..3 {
            for c in 0..3 {
                j[r][c] += dm * pa[r] * pa[c];
            }
        }
        // Section spread as a second-moment tensor diag(sx, sy, sz) in the
        // local tangent frame (already multiplied by mass).
        if let Some((rl, sdiag)) = sec {
            let sd = Mat3::diag(sdiag);
            let s = rl.mul(&sd).mul(&rl.transpose());
            for r in 0..3 {
                for c in 0..3 {
                    j[r][c] += s.m[r][c];
                }
            }
        }
    };
    // Quadrature over the length: reuse the profile's integrator by
    // sampling into closures is awkward with several outputs, so integrate
    // each quadrature point explicitly with the same rule.
    let cuts = {
        let mut c = vec![a];
        for x in p.breakpoints() {
            if x > a && x < b {
                c.push(x);
            }
        }
        c.push(b);
        c
    };
    for win in cuts.windows(2) {
        let (lo, hi) = (win[0], win[1]);
        let n = ((hi - lo) / 0.005).ceil().max(1.0) as usize;
        let hstep = (hi - lo) / n as f64;
        for k in 0..n {
            let c = lo + (k as f64 + 0.5) * hstep;
            for (x, wq) in GAUSS4 {
                let s = c + 0.5 * hstep * x;
                let ds = wq * 0.5 * hstep * p.arc_factor(s);
                let sm = p.section_mass(s);
                let rl = tangent_frame(p, s);
                let o = neutral_point(p, s);
                let (w, t) = (sm.width, sm.thickness);
                let ez = rl.col(2);
                let ey = rl.col(1);
                // Laminate: rectangle w × t about the neutral axis. The
                // second-moment tensor of the section (∫ q qᵀ dm per length)
                // is diag(0, w²/12, t²/12) in (x, y, z) of the tangent frame.
                let ml = sm.laminate * ds;
                add_point(ml, o, Some((&rl, Vec3::new(0.0, w * w / 12.0, t * t / 12.0) * ml)), &mut m, &mut mx, &mut j);
                // Steel edges at (±w/2, −t/2).
                let me = 0.5 * sm.steel * ds;
                for sgn in [-1.0, 1.0] {
                    add_point(me, o + ey * (sgn * 0.5 * w) - ez * (0.5 * t), None, &mut m, &mut mx, &mut j);
                }
                // Base at −t/2, plate at +t/2, both spread across the width.
                let mb = sm.base * ds;
                add_point(mb, o - ez * (0.5 * t), Some((&rl, Vec3::new(0.0, w * w / 12.0, 0.0) * mb)), &mut m, &mut mx, &mut j);
                let mp = sm.plate * ds;
                if mp > 0.0 {
                    add_point(mp, o + ez * (0.5 * t), Some((&rl, Vec3::new(0.0, w * w / 12.0, 0.0) * mp)), &mut m, &mut mx, &mut j);
                }
            }
        }
    }
    for &(dm, pos) in points {
        add_point(dm, pos, None, &mut m, &mut mx, &mut j);
    }
    let com = mx * (1.0 / m);
    // Second moments about the CoM, then inertia I = tr(J) 1 − J.
    let ca = com.to_array();
    let mut jc = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            jc[r][c] = j[r][c] - m * ca[r] * ca[c];
        }
    }
    let tr = jc[0][0] + jc[1][1] + jc[2][2];
    let mut inertia = Mat3::zero();
    for r in 0..3 {
        for c in 0..3 {
            inertia.m[r][c] = if r == c { tr } else { 0.0 } - jc[r][c];
        }
    }
    let inertia_local = frame.transpose().mul(&inertia).mul(frame);
    (m, com, inertia_local)
}

/// A station at chord coordinate `s` in element `i` (nodes i, i + 1),
/// standing for `tributary` of ski.
fn make_station(profile: &SkiProfile, node_s: &[f64], node_point: &[Vec3], i: usize, s: f64, tributary: f64) -> Station {
    let w = (s - node_s[i]) / (node_s[i + 1] - node_s[i]);
    let arc = profile.integrate(node_s[i], node_s[i + 1], |x| profile.arc_factor(x));
    // Rest interpolation in ski coordinates.
    let (pa, pb) = (neutral_point(profile, node_s[i]), neutral_point(profile, node_s[i + 1]));
    let (fa, fb) = (tangent_frame(profile, node_s[i]), tangent_frame(profile, node_s[i + 1]));
    let ph = hermite(pa, fa.col(0) * arc, pb, fb.col(0) * arc, w);
    let rw = fa.mul(&exp_rot(fa.transpose().mul(&fb).log_rot() * w));
    let base = Vec3::new(s, 0.0, profile.base_height(s));
    let c_off = rw.tmul_vec(base - ph);
    let c_rot = rw.transpose().mul(&tangent_frame(profile, s));
    Station {
        s,
        tributary,
        node: i,
        w,
        la: node_point[i],
        lb: node_point[i + 1],
        arc,
        c_off,
        c_rot,
        half_width: 0.5 * profile.width(s),
        thickness: profile.thickness(s),
    }
}

/// 4-point Gauss–Legendre nodes and weights on [−1, 1].
const GAUSS4: [(f64, f64); 4] = [
    (-0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
    (-0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
];

/// Node positions: within each span between required nodes, elements
/// equidistribute the density ρ(s) = max(1/ℓ_max, |κ(s)|/θ_max), where κ is
/// the rest curvature of the neutral axis. Each element is then no longer
/// than ℓ_max and turns by no more than about θ_max.
fn layout(p: &SkiProfile, req: &[f64], disc: &Discretization) -> Vec<f64> {
    let angle = |s: f64| det::atan(p.neutral_slope(s));
    let density = |s: f64| {
        let h = 1e-4;
        let l = p.length();
        let (a, b) = ((s - h).max(0.0), (s + h).min(l));
        let kappa = (angle(b) - angle(a)) / (b - a) / p.arc_factor(s);
        f64::max(1.0 / disc.element_length, kappa.abs() / disc.max_turn)
    };
    let mut nodes = vec![req[0]];
    for win in req.windows(2) {
        let (a, b) = (win[0], win[1]);
        // Cumulative measure on a fine grid.
        let m = ((b - a) / 1e-3).ceil().max(1.0) as usize;
        let ds = (b - a) / m as f64;
        let mut cum = vec![0.0; m + 1];
        for k in 0..m {
            cum[k + 1] = cum[k] + density(a + (k as f64 + 0.5) * ds) * ds;
        }
        let total = cum[m];
        let n = total.ceil().max(1.0) as usize;
        let mut k = 0;
        for j in 1..n {
            let target = total * j as f64 / n as f64;
            while cum[k + 1] < target {
                k += 1;
            }
            let f = (target - cum[k]) / (cum[k + 1] - cum[k]);
            nodes.push(a + (k as f64 + f) * ds);
        }
        nodes.push(b);
    }
    nodes
}

impl SkiModel {
    /// Build the ski into `world` at `placement`, at rest (unloaded shape).
    /// With `boot_sole_length`, nodes are placed at the toe and heel
    /// attachment points (boot centre at the mount mark) and the binding's
    /// mass is carried there.
    pub fn build(world: &mut World, profile: SkiProfile, disc: Discretization, placement: Placement, boot_sole_length: Option<f64>) -> Self {
        let l = profile.length();
        let d = profile.d.clone();
        // Node layout.
        let mut req = vec![0.0, l];
        let (s_heel, s_toe) = match boot_sole_length {
            Some(bsl) => {
                let sm = profile.s_mount();
                (Some(sm - 0.5 * bsl), Some(sm + 0.5 * bsl))
            }
            None => (None, None),
        };
        if let (Some(h), Some(t)) = (s_heel, s_toe) {
            assert!(h > 0.0 && t < l, "boot must fit on the ski");
            req.push(h);
            req.push(t);
        }
        req.sort_by(|a, b| a.total_cmp(b));
        let node_s = layout(&profile, &req, &disc);
        let nn = node_s.len();
        let find = |s: f64| node_s.iter().position(|&x| (x - s).abs() < 1e-12).expect("required node");
        let toe_node = s_toe.map(find);
        let heel_node = s_heel.map(find);
        // Binding mass: half at each piece, centred half-way up the stand height.
        let bind_point = |s: f64| neutral_point(&profile, s) + tangent_frame(&profile, s).col(2) * (0.5 * profile.thickness(s) + 0.5 * d.stand_height);
        // Nodes.
        let mut bodies = Vec::with_capacity(nn);
        let mut node_point = Vec::with_capacity(nn);
        let mut frames = Vec::with_capacity(nn);
        for i in 0..nn {
            let a = if i == 0 { 0.0 } else { 0.5 * (node_s[i - 1] + node_s[i]) };
            let b = if i == nn - 1 { l } else { 0.5 * (node_s[i] + node_s[i + 1]) };
            let mut pts = Vec::new();
            if Some(i) == toe_node || Some(i) == heel_node {
                pts.push((0.5 * d.binding_mass, bind_point(node_s[i])));
            }
            let frame = tangent_frame(&profile, node_s[i]);
            let (m, com, inertia) = mass_properties(&profile, a, b, &pts, &frame);
            let body = Body::new(format!("{} node {i}", d.name), m, inertia, placement.apply(com), Quat::from_mat(&placement.rot.mul(&frame)));
            node_point.push(frame.tmul_vec(neutral_point(&profile, node_s[i]) - com));
            frames.push(frame);
            bodies.push(world.add_body(body));
        }
        // Elements.
        let omegas = profile.reference_omegas();
        let eta = d.loss_factor;
        // Damping coefficient β per joint component: (axial, shear y, shear z, torsion, flap, edge).
        let beta = [eta / omegas.axial, eta / omegas.edge, eta / omegas.flap, eta / omegas.torsion, eta / omegas.flap, eta / omegas.edge];
        let mut joints = Vec::with_capacity(nn - 1);
        for i in 0..nn - 1 {
            let (a, b) = (node_s[i], node_s[i + 1]);
            let comp = |f: &dyn Fn(&super::profile::SectionProps) -> f64| profile.integrate(a, b, |s| profile.arc_factor(s) / f(&profile.section(s)));
            let k = [
                1.0 / comp(&|x| x.ea),
                1.0 / comp(&|x| x.ga_edge),
                1.0 / comp(&|x| x.ga_flap),
                1.0 / comp(&|x| x.gj),
                1.0 / comp(&|x| x.ei_flap),
                1.0 / comp(&|x| x.ei_edge),
            ];
            let mut c = [0.0; 6];
            for q in 0..6 {
                c[q] = beta[q] * k[q];
            }
            let sm = 0.5 * (a + b);
            let p = placement.apply(neutral_point(&profile, sm));
            let fr = placement.rot.mul(&tangent_frame(&profile, sm));
            let sa = world.bodies[bodies[i]].state();
            let sb = world.bodies[bodies[i + 1]].state();
            joints.push(Joint6::at_rest(bodies[i], &sa, bodies[i + 1], &sb, p, &fr, k, c));
        }
        let rod = world.add_system(Box::new(Joints::new(format!("{} rod", d.name), joints)));
        // Stations.
        let ns = (l / disc.station_spacing).ceil().max(1.0) as usize;
        let ds = l / ns as f64;
        let mut stations = Vec::with_capacity(ns);
        for k in 0..ns {
            let s = (k as f64 + 0.5) * ds;
            let i = (0..nn - 1).find(|&i| s >= node_s[i] && s <= node_s[i + 1]).expect("station inside the ski");
            stations.push(make_station(&profile, &node_s, &node_point, i, s, ds));
        }
        // Binding attachments at boot-sole level, in node frames.
        let attach = |node: usize| {
            let s = node_s[node];
            let up = 0.5 * profile.thickness(s) + d.stand_height;
            Attachment { node, local: node_point[node] + Vec3::Z * up, frame: Mat3::identity() }
        };
        Self {
            toe: toe_node.map(attach),
            heel: heel_node.map(attach),
            profile,
            disc,
            node_s,
            bodies,
            node_point,
            rod,
            stations,
            omegas,
            placement,
        }
    }

    /// A station at chord coordinate `s` in element `i` (nodes i, i + 1).
    pub fn station_at(&self, i: usize, s: f64, tributary: f64) -> Station {
        make_station(&self.profile, &self.node_s, &self.node_point, i, s, tributary)
    }

    /// World pose of a station's base centre (see [`Station::pose`]).
    pub fn station_pose<T: Real>(&self, st: &Station, a: &BodyState<T>, b: &BodyState<T>) -> (Vec3<T>, Mat3<T>) {
        st.pose(a, b)
    }

    /// World states of all nodes (for viewers and diagnostics).
    pub fn node_states(&self, world: &World) -> Vec<BodyState<f64>> {
        self.bodies.iter().map(|&b| world.bodies[b].state()).collect()
    }

    /// Total mass of the ski as built (nodes, including binding mass).
    pub fn mass(&self, world: &World) -> f64 {
        self.bodies.iter().map(|&b| world.bodies[b].mass).sum()
    }

    /// Unloaded base point at chord coordinate s in ski coordinates (for
    /// tests and viewers).
    pub fn rest_base_point(&self, s: f64) -> Vec3 {
        Vec3::new(s, 0.0, self.profile.base_height(s))
    }
}
