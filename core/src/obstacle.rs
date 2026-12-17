//! Rocks and trees: rigid obstacles in and on the snow (decision 0027).
//!
//! An obstacle is a rigid shape given by its signed distance d(p) (m,
//! negative inside): a sphere, a capsule (a tree's trunk) or a box with
//! rounded edges (a rock, a ledge). The snow's columns do not know about
//! it, and need not. Where a rock stands above the snow, a ski on it rests
//! on rock and never reaches the snow below the rock's top. Where a rock
//! lies under a thin cover, the columns crush the cover until the rock
//! stops the ski. A big rock or a tree is the same law on a taller shape:
//! the game reads the forces ([`ObstacleContact::reports`]) and decides
//! what a crash is.
//!
//! **The law, per contact point.** With penetration x = −d:
//! - Normal force f_n = k·x, rounded over the onset ε (C¹: k·x²/2ε below
//!   ε), times Hunt–Crossley damping (1 + 1.5·α·ẋ) ≥ 0. The force is
//!   continuous at first touch, and α sets how much of the approach speed
//!   is lost (restitution e ≈ 1 − α·v at low speed).
//! - Friction: Coulomb, μ by the pair of surfaces ([`friction`]),
//!   regularized in the sliding speed: −μ·f_n·v_t/√(|v_t|² + v_ε²).
//! - The stiffness is the moving side's compliance, the obstacle being
//!   rigid: per area for a ski (its base and core compress), per collider
//!   for a body.
//!
//! **What the ski offers.** Points sampled per station of each element:
//! across the base (P-Tex), at the two steel edges, on the sidewalls and at
//! the top corners (plastic). The section's own vertices are too sparse:
//! the flat base is a single segment between its bevels, and a rock under
//! the middle of the base would pass between them. Spacing along the ski
//! is [`SkiSampling::along`]. A rock's rounding radius should be at least
//! twice that, or the force ripples as points pass its edges.
//!
//! **What a body offers:** spheres fixed in its frame (the torso as a
//! chain of them, the boots).
//!
//! Every value of the law is an estimate (constants.md, decision 0027): no
//! measurement of a ski on rock was found.
use crate::body::{BodyId, BodyState, Wrench};
use crate::math::{Mat3, Real, Vec3};
use crate::ski::model::{SkiModel, Station};
use crate::math::det;
use crate::snow::Snow;
use crate::snow::cover::{Cover, densities};
use crate::system::{EvalCtx, ForceSystem, Shift, TermBodies};

/// What an obstacle is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Material {
    Rock,
    Wood,
    /// A park rail or a box's coping: steel tube or flat bar (0029).
    Steel,
    /// A park box's top sheet: UHMW or HDPE (0029).
    Polyethylene,
}

/// What touches it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Surface {
    /// The ski's sintered polyethylene base (P-Tex, UHMWPE).
    Base,
    /// The steel edges.
    Steel,
    /// Sidewall and topsheet.
    Plastic,
    /// A skier's clothed body.
    Body,
}

/// Kinetic friction coefficient between a surface and an obstacle (dry).
/// Estimates, bracketed by what was found (constants.md, 0027):
/// - UHMWPE on steel, dry, ≈ 0.10, measured; rock is far rougher, and the
///   soft base is abraded.
/// - Steel on steel, dry, 0.4–0.6 (handbook tables).
/// - Granite on granite ≈ 0.95, corundum on granite ≈ 0.7, measured.
/// - UHMWPE on steel, dynamic 0.07–0.20, and on UHMWPE 0.20–0.30
///   (manufacturers' data, 0029).
pub fn friction(s: Surface, m: Material) -> f64 {
    match (s, m) {
        (Surface::Base, Material::Rock) => 0.30,
        (Surface::Steel, Material::Rock) => 0.50,
        (Surface::Plastic, Material::Rock) => 0.35,
        (Surface::Body, Material::Rock) => 0.50,
        (Surface::Base, Material::Wood) => 0.25,
        (Surface::Steel, Material::Wood) => 0.35,
        (Surface::Plastic, Material::Wood) => 0.30,
        (Surface::Body, Material::Wood) => 0.40,
        (Surface::Base, Material::Steel) => 0.10,
        (Surface::Steel, Material::Steel) => 0.45,
        (Surface::Plastic, Material::Steel) => 0.30,
        (Surface::Body, Material::Steel) => 0.25,
        (Surface::Base, Material::Polyethylene) => 0.25,
        (Surface::Steel, Material::Polyethylene) => 0.20,
        (Surface::Plastic, Material::Polyethylene) => 0.25,
        (Surface::Body, Material::Polyethylene) => 0.25,
    }
}

/// A rigid shape in world coordinates.
#[derive(Clone, Debug)]
pub enum Shape {
    Sphere { c: Vec3, r: f64 },
    /// The segment a–b swept by radius r: a trunk, a branch, a post.
    Capsule { a: Vec3, b: Vec3, r: f64 },
    /// A box of half extents `half` (inner, before rounding) in the frame
    /// `rot` (its columns the box's axes in world), centred at `c`, its
    /// edges and faces rounded by r.
    RoundedBox { c: Vec3, rot: Mat3, half: Vec3, r: f64 },
}

impl Shape {
    /// Signed distance from p to the surface (m, negative inside), and the
    /// outward unit normal at the nearest surface point.
    pub fn distance<T: Real>(&self, p: Vec3<T>) -> (T, Vec3<T>) {
        match self {
            Shape::Sphere { c, r } => {
                let d = p - Vec3::cst(*c);
                let l = safe_norm(d);
                (l - T::cst(*r), unit(d, l))
            }
            Shape::Capsule { a, b, r } => {
                let ab = *b - *a;
                let t = ((p - Vec3::cst(*a)).dot(Vec3::cst(ab)) * T::cst(1.0 / ab.norm2())).max_r(T::zero()).min_r(T::cst(1.0));
                let d = p - (Vec3::cst(*a) + Vec3::cst(ab) * t);
                let l = safe_norm(d);
                (l - T::cst(*r), unit(d, l))
            }
            Shape::RoundedBox { c, rot, half, r } => {
                let rot_t = Mat3::<T>::cst(rot);
                let q = rot_t.tmul_vec(p - Vec3::cst(*c));
                let s = [q.x, q.y, q.z].map(|v| if v.val() < 0.0 { -T::cst(1.0) } else { T::cst(1.0) });
                let e = [q.x.abs() - T::cst(half.x), q.y.abs() - T::cst(half.y), q.z.abs() - T::cst(half.z)];
                if e.iter().any(|v| v.val() > 0.0) {
                    // Outside the inner box: distance to it, less the rounding.
                    let o = Vec3::new(e[0].max_r(T::zero()) * s[0], e[1].max_r(T::zero()) * s[1], e[2].max_r(T::zero()) * s[2]);
                    let l = safe_norm(o);
                    (l - T::cst(*r), rot_t.mul_vec(unit(o, l)))
                } else {
                    // Inside it: the nearest face.
                    let k = if e[0].val() >= e[1].val() && e[0].val() >= e[2].val() {
                        0
                    } else if e[1].val() >= e[2].val() {
                        1
                    } else {
                        2
                    };
                    let mut n = Vec3::<T>::zero();
                    match k {
                        0 => n.x = s[0],
                        1 => n.y = s[1],
                        _ => n.z = s[2],
                    }
                    (e[k] - T::cst(*r), rot_t.mul_vec(n))
                }
            }
        }
    }
    /// A sphere that holds the shape: (centre, radius).
    pub fn bound(&self) -> (Vec3, f64) {
        match self {
            Shape::Sphere { c, r } => (*c, *r),
            Shape::Capsule { a, b, r } => ((*a + *b) * 0.5, 0.5 * (*b - *a).norm() + r),
            Shape::RoundedBox { c, half, r, .. } => (*c, half.norm() + r),
        }
    }
    fn shift(&mut self, d: Vec3) {
        match self {
            Shape::Sphere { c, .. } | Shape::RoundedBox { c, .. } => *c += d,
            Shape::Capsule { a, b, .. } => {
                *a += d;
                *b += d;
            }
        }
    }
}

/// |v|, kept off zero so that its derivative stays finite (a point exactly
/// at a sphere's centre or on a box's inner surface has no direction).
fn safe_norm<T: Real>(v: Vec3<T>) -> T {
    (v.norm2() + T::cst(1e-24)).sqrt()
}

fn unit<T: Real>(v: Vec3<T>, l: T) -> Vec3<T> {
    v * (T::cst(1.0) / l)
}

/// One obstacle.
#[derive(Clone, Debug)]
pub struct Obstacle {
    pub shape: Shape,
    pub material: Material,
}

impl Obstacle {
    pub fn rock(shape: Shape) -> Self {
        Self { shape, material: Material::Rock }
    }
    /// A tree's trunk: a vertical capsule of radius r from `foot` (on or
    /// below the snow) up `height`.
    pub fn tree(foot: Vec3, height: f64, r: f64) -> Self {
        Self { shape: Shape::Capsule { a: foot, b: foot + Vec3::new(0.0, 0.0, height), r }, material: Material::Wood }
    }
    /// A round steel rail from a to b, of tube radius r (0029). A kinked
    /// or curved rail is several, end to end: the capsules' round ends
    /// meet without a step.
    pub fn rail(a: Vec3, b: Vec3, r: f64) -> Self {
        Self { shape: Shape::Capsule { a, b, r }, material: Material::Steel }
    }
    /// A steel flat-bar rail or a metal-topped box: a rounded box.
    pub fn steel(shape: Shape) -> Self {
        Self { shape, material: Material::Steel }
    }
    /// A park box with a polyethylene top: a rounded box (0029).
    pub fn park_box(shape: Shape) -> Self {
        Self { shape, material: Material::Polyethylene }
    }
}

/// The obstacles of a world, kept with its snow ([`crate::snow::Snow`]).
#[derive(Clone, Debug, Default)]
pub struct Obstacles {
    pub list: Vec<Obstacle>,
}

impl Obstacles {
    pub fn is_empty(&self) -> bool {
        self.list.is_empty()
    }
    pub fn push(&mut self, o: Obstacle) {
        self.list.push(o);
    }
    /// Indices of the obstacles whose bounding sphere comes within `r` of `c`.
    pub fn near(&self, c: Vec3, r: f64, out: &mut Vec<u32>) {
        out.clear();
        for (i, o) in self.list.iter().enumerate() {
            let (oc, or) = o.shape.bound();
            if (oc - c).norm() <= r + or {
                out.push(i as u32);
            }
        }
    }
    /// The world's origin moved to d: every position becomes x − d.
    pub fn shift(&mut self, d: Vec3) {
        for o in &mut self.list {
            o.shape.shift(-d);
        }
    }
}

/// The contact law's constants (estimates; constants.md).
#[derive(Clone, Copy, Debug)]
pub struct ObstacleLaw {
    /// A ski's compliance against rigid rock, per area of contact (Pa/m):
    /// the base (UHMWPE, E ≈ 0.8 GPa, 1.2–1.5 mm) in series with the core
    /// (wood across the grain, E ≈ 0.3–1 GPa over about 10 mm).
    pub ski_stiffness: f64,
    /// Hunt–Crossley damping of a ski on rock (s/m).
    pub ski_alpha: f64,
    /// Onset over which the normal force rounds in (m).
    pub onset: f64,
    /// Sliding speed over which Coulomb friction is regularized (m/s).
    pub v_eps: f64,
}

impl Default for ObstacleLaw {
    fn default() -> Self {
        Self { ski_stiffness: 5.0e10, ski_alpha: 0.3, onset: 1.0e-4, v_eps: 0.01 }
    }
}

/// Where the ski is sampled for obstacles.
#[derive(Clone, Copy, Debug)]
pub struct SkiSampling {
    /// Station spacing along the ski (m).
    pub along: f64,
    /// Point spacing across the base (m).
    pub across: f64,
    /// Width of base the steel edge's point stands for (m).
    pub edge_width: f64,
}

impl Default for SkiSampling {
    fn default() -> Self {
        Self { along: 0.005, across: 0.01, edge_width: 0.002 }
    }
}

/// A sphere fixed in a body's frame.
#[derive(Clone, Copy, Debug)]
pub struct Collider {
    /// Centre in body coordinates (m).
    pub centre: Vec3,
    pub r: f64,
}

/// A chain of `n` spheres of radius r along the body's z axis, from z0 to
/// z1 (m, body coordinates): a torso.
pub fn chain(z0: f64, z1: f64, r: f64, n: usize) -> Vec<Collider> {
    (0..n).map(|k| Collider { centre: Vec3::new(0.0, 0.0, z0 + (z1 - z0) * k as f64 / (n.max(2) - 1) as f64), r }).collect()
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    station: u32,
    y: f64,
    z: f64,
    /// Stiffness of this point (N/m): the law's per-area stiffness times
    /// the area it stands for.
    k: f64,
    surface: Surface,
}

#[derive(Clone, Debug)]
enum Term {
    /// One ski element: its two node bodies, the stations sampled in it,
    /// the points per station.
    Ski { a: BodyId, b: BodyId, stations: Vec<Station>, samples: Vec<Sample>, extent: f64 },
    /// A rigid body's colliders, with the stiffness (N/m) and damping (s/m)
    /// of each.
    Body { body: BodyId, colliders: Vec<Collider>, k: f64, alpha: f64, extent: f64 },
}

/// What a term touched in the last accepted step.
#[derive(Clone, Copy, Debug, Default)]
pub struct ObstacleReport {
    /// Total normal force (N).
    pub normal: f64,
    /// Total friction force magnitude (N).
    pub friction: f64,
    /// Deepest penetration (m).
    pub depth: f64,
    /// Contact points in force.
    pub points: u32,
    /// The obstacle carrying the most normal force, if any.
    pub obstacle: Option<u32>,
    /// Normal force (N) on the ground under thin snow or bare (0028),
    /// included in `normal`.
    pub ground: f64,
    /// Which part: an index into [`ObstacleContact::labels`].
    pub term: u32,
}

/// The ground under the snow (decision 0028), as a rigid surface at the
/// depth where a ski's crush front meets it ([`Cover::stop`]).
struct Ground<'a> {
    snow: &'a Snow,
    cover: &'a Cover,
    /// 1 − ρ₀/ρ₁, and ρ₀/ρ₁.
    crush: f64,
    left: f64,
    /// The snow's kinetic friction.
    mu_snow: f64,
}

/// The densities ρ₀, ρ₁ and kinetic friction of the snow over the ground
/// at plan point (x, y) (decision 0028): its class's snowpack, or under
/// state fields (0030) its state's law's ([`crate::snow::state::ground`]).
fn ground_snow(snow: &Snow, x: f64, y: f64) -> (f64, f64, f64) {
    match &snow.state {
        Some(f) => crate::snow::state::ground(&f.at(x, y), &snow.pack),
        None => {
            let pack = snow.pack_of(snow.class_at(x, y));
            let (r0, r1) = densities(pack);
            (r0, r1, pack.mu_kinetic)
        }
    }
}

/// Crushed snow this thick (m) between ski and ground halves the
/// difference between the rock's friction and the snow's (judgment call,
/// 0028): a film of a few millimetres keeps the base off the rock.
pub const GROUND_FILM: f64 = 0.002;

impl<'a> Ground<'a> {
    /// Under snow of densities ρ₀, ρ₁ and kinetic friction μ
    /// ([`ground_snow`]).
    fn new(snow: &'a Snow, cover: &'a Cover, (r0, r1, mu): (f64, f64, f64)) -> Self {
        Self { snow, cover, crush: 1.0 - r0 / r1, left: r0 / r1, mu_snow: mu }
    }
    /// Signed distance of p above the ground as the ski meets it (first
    /// order: the gap to the surface along its normal, less the depth at
    /// which the crush front meets the ground), the outward normal, and
    /// the crushed snow left between them there (m).
    fn distance<T: Real>(&self, p: Vec3<T>) -> (T, Vec3<T>, f64) {
        let t = &self.snow.terrain;
        if t.is_none() {
            return (T::cst(f64::INFINITY), Vec3::new(T::zero(), T::zero(), T::cst(1.0)), 0.0);
        }
        let s = t.height(p.x, p.y);
        let (gx, gy) = t.gradient(p.x, p.y);
        let nz = T::cst(1.0) / (gx * gx + gy * gy + T::cst(1.0)).sqrt();
        let d = self.cover.depth(p.x, p.y);
        let (dx, dy) = self.cover.gradient(p.x, p.y);
        let c = self.crush;
        let dist = (p.z - s) * nz + d * c;
        let n = Vec3::new(dx * c - gx * nz, dy * c - gy * nz, nz);
        let l = n.norm();
        (dist, n * (T::cst(1.0) / l), d.val() * self.left)
    }
    /// Friction of a ski surface on the ground through `left` (m) of
    /// crushed snow: the rock's for none, toward the snow's as it thickens.
    fn friction(&self, s: Surface, left: f64) -> f64 {
        let w = det::exp(-left * std::f64::consts::LN_2 / GROUND_FILM);
        self.mu_snow + (friction(s, Material::Rock) - self.mu_snow) * w
    }
}

/// Rigid obstacles against skis and bodies, as one force system.
pub struct ObstacleContact {
    name: String,
    law: ObstacleLaw,
    terms: Vec<Term>,
    labels: Vec<String>,
    /// Per term, the obstacles within reach this step (from the guess).
    cand: Vec<Vec<u32>>,
    /// Per term, whether the ground under the snow (0028) is within reach.
    near_ground: Vec<Option<(f64, f64, f64)>>,
    reports: Vec<ObstacleReport>,
}

/// Accumulates a term's contact for its report.
#[derive(Default)]
struct Acc {
    normal: f64,
    friction: f64,
    depth: f64,
    points: u32,
    per_obstacle: Vec<(u32, f64)>,
    ground: f64,
}

impl ObstacleContact {
    pub fn new(name: &str, law: ObstacleLaw) -> Self {
        Self { name: name.into(), law, terms: Vec::new(), labels: Vec::new(), cand: Vec::new(), near_ground: Vec::new(), reports: Vec::new() }
    }
    /// The ski's elements as terms, sampled per [`SkiSampling`].
    pub fn add_ski(&mut self, model: &SkiModel, sampling: SkiSampling) {
        let law = self.law;
        for i in 0..model.node_s.len() - 1 {
            let (sa, sb) = (model.node_s[i], model.node_s[i + 1]);
            let n = ((sb - sa) / sampling.along).ceil().max(1.0) as usize;
            let ds = (sb - sa) / n as f64;
            let mut stations = Vec::with_capacity(n);
            let mut samples = Vec::new();
            let mut extent: f64 = 0.0;
            for k in 0..n {
                let st = model.station_at(i, sa + ds * (k as f64 + 0.5), ds);
                let (hw, th) = (st.half_width, st.thickness);
                let j = stations.len() as u32;
                let nb = ((2.0 * hw - 2.0 * sampling.edge_width) / sampling.across).ceil().max(1.0) as usize;
                let wb = (2.0 * hw - 2.0 * sampling.edge_width) / nb as f64;
                for m in 0..nb {
                    let y = -hw + sampling.edge_width + wb * (m as f64 + 0.5);
                    samples.push(Sample { station: j, y, z: 0.0, k: law.ski_stiffness * ds * wb, surface: Surface::Base });
                }
                for side in [-1.0, 1.0] {
                    samples.push(Sample { station: j, y: side * hw, z: 0.0, k: law.ski_stiffness * ds * sampling.edge_width, surface: Surface::Steel });
                    samples.push(Sample { station: j, y: side * hw, z: 0.5 * th, k: law.ski_stiffness * ds * 0.5 * th, surface: Surface::Plastic });
                    samples.push(Sample { station: j, y: side * hw, z: th, k: law.ski_stiffness * ds * 0.5 * th, surface: Surface::Plastic });
                }
                // How far a point can lie from the element's chord midpoint:
                // half the chord plus the rest offsets (camber, shovel) and
                // the section.
                extent = extent.max(st.c_off.norm() + hw + th);
                stations.push(st);
            }
            extent += 0.5 * (sb - sa);
            self.labels.push(format!("{} element {i}", model.profile.d.name));
            self.terms.push(Term::Ski { a: model.bodies[i], b: model.bodies[i + 1], stations, samples, extent });
        }
        self.sync();
    }
    /// A rigid body's colliders, each of stiffness `k` (N/m) and
    /// Hunt–Crossley damping `alpha` (s/m), of surface [`Surface::Body`].
    pub fn add_body(&mut self, label: &str, body: BodyId, colliders: Vec<Collider>, k: f64, alpha: f64) {
        let extent = colliders.iter().map(|c| c.centre.norm() + c.r).fold(0.0, f64::max);
        self.labels.push(label.into());
        self.terms.push(Term::Body { body, colliders, k, alpha, extent });
        self.sync();
    }
    fn sync(&mut self) {
        self.cand.resize(self.terms.len(), Vec::new());
        self.near_ground.resize(self.terms.len(), None);
        self.reports.resize(self.terms.len(), ObstacleReport::default());
    }
    /// What each term touched in the last accepted step.
    pub fn reports(&self) -> &[ObstacleReport] {
        &self.reports
    }
    /// A name per term (`ObstacleReport::term` indexes it).
    pub fn labels(&self) -> &[String] {
        &self.labels
    }
    /// The force at one point (world), on the moving side, and its report.
    #[allow(clippy::too_many_arguments)]
    fn point<T: Real>(&self, p: Vec3<T>, v: Vec3<T>, k: f64, alpha: f64, surface: Surface, o: &Obstacle, oi: u32, acc: &mut Option<&mut Acc>) -> Option<Vec3<T>> {
        let (d, n) = o.shape.distance(p);
        self.contact(d, n, v, k, alpha, friction(surface, o.material), Some(oi), acc)
    }
    /// The law at a point a signed distance `d` from a rigid surface of
    /// outward normal `n`, moving at `v`: normal force and friction.
    /// `tag`: the obstacle, or none for the ground.
    #[allow(clippy::too_many_arguments)]
    fn contact<T: Real>(&self, d: T, n: Vec3<T>, v: Vec3<T>, k: f64, alpha: f64, mu: f64, tag: Option<u32>, acc: &mut Option<&mut Acc>) -> Option<Vec3<T>> {
        if d.val() >= 0.0 {
            return None;
        }
        let x = -d;
        let eps = self.law.onset;
        let fe = if x.val() < eps { x.sq() * T::cst(0.5 * k / eps) } else { (x - T::cst(0.5 * eps)) * T::cst(k) };
        let xdot = -n.dot(v);
        let damp = (T::cst(1.0) + xdot * T::cst(1.5 * alpha)).max_r(T::zero());
        let fnorm = fe * damp;
        let vt = v - n * n.dot(v);
        let reg = (vt.norm2() + T::cst(self.law.v_eps * self.law.v_eps)).sqrt();
        let ft = vt * (-(fnorm * T::cst(mu)) / reg);
        if let Some(a) = acc {
            let (fv, tv) = (fnorm.val(), ft.val().norm());
            a.normal += fv;
            a.friction += tv;
            a.depth = a.depth.max(x.val());
            a.points += 1;
            match tag {
                Some(oi) => match a.per_obstacle.iter_mut().find(|e| e.0 == oi) {
                    Some(e) => e.1 += fv,
                    None => a.per_obstacle.push((oi, fv)),
                },
                None => a.ground += fv,
            }
        }
        Some(n * fnorm + ft)
    }
    fn eval<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>], mut acc: Option<&mut Acc>) {
        for w in out.iter_mut() {
            *w = Wrench::zero();
        }
        let cand = &self.cand[i];
        let ground = self.near_ground[i].and_then(|k| ctx.snow.cover.as_ref().map(|c| Ground::new(ctx.snow, c, k)));
        if cand.is_empty() && ground.is_none() {
            return;
        }
        let obs = &ctx.snow.obstacles.list;
        match &self.terms[i] {
            Term::Ski { stations, samples, .. } => {
                let (a, b) = (&s[0], &s[1]);
                let mut k0 = 0;
                for (j, st) in stations.iter().enumerate() {
                    let k1 = k0 + samples[k0..].iter().take_while(|q| q.station as usize == j).count();
                    let (c, r) = st.pose(a, b);
                    let cv = c.val();
                    let reach = st.half_width + st.thickness + 0.01;
                    // The ground under thin snow (0028), where this station
                    // can reach it.
                    if let Some(g) = &ground
                        && g.distance(cv).0 <= reach
                    {
                        for q in &samples[k0..k1] {
                            let p = c + r.mul_vec_cst(Vec3::new(0.0, q.y, q.z));
                            let w = T::cst(st.w);
                            let va = a.v + a.w.cross(p - a.x);
                            let vb = b.v + b.w.cross(p - b.x);
                            let v = va * (T::cst(1.0) - w) + vb * w;
                            let (d, n, left) = g.distance(p);
                            if let Some(f) = self.contact(d, n, v, q.k, self.law.ski_alpha, g.friction(q.surface, left), None, &mut acc) {
                                let (fa, fb) = (f * (T::cst(1.0) - w), f * w);
                                out[0].f += fa;
                                out[0].t += (p - a.x).cross(fa);
                                out[1].f += fb;
                                out[1].t += (p - b.x).cross(fb);
                            }
                        }
                    }
                    for &oi in cand {
                        let o = &obs[oi as usize];
                        if o.shape.distance(cv).0 > reach {
                            continue;
                        }
                        for q in &samples[k0..k1] {
                            let p = c + r.mul_vec_cst(Vec3::new(0.0, q.y, q.z));
                            let w = T::cst(st.w);
                            let va = a.v + a.w.cross(p - a.x);
                            let vb = b.v + b.w.cross(p - b.x);
                            let v = va * (T::cst(1.0) - w) + vb * w;
                            if let Some(f) = self.point(p, v, q.k, self.law.ski_alpha, q.surface, o, oi, &mut acc) {
                                let (fa, fb) = (f * (T::cst(1.0) - w), f * w);
                                out[0].f += fa;
                                out[0].t += (p - a.x).cross(fa);
                                out[1].f += fb;
                                out[1].t += (p - b.x).cross(fb);
                            }
                        }
                    }
                    k0 = k1;
                }
            }
            Term::Body { colliders, k, alpha, .. } => {
                let b = &s[0];
                for col in colliders {
                    let p0 = b.x + b.r.mul_vec_cst(col.centre);
                    for &oi in cand {
                        let o = &obs[oi as usize];
                        // The sphere's surface point toward the obstacle: the
                        // obstacle's distance to the centre, less r.
                        let (d, n) = o.shape.distance(p0);
                        if d.val() >= col.r {
                            continue;
                        }
                        let p = p0 - n * T::cst(col.r);
                        let v = b.v + b.w.cross(p - b.x);
                        if let Some(f) = self.point(p, v, *k, *alpha, Surface::Body, o, oi, &mut acc) {
                            out[0].f += f;
                            out[0].t += (p - b.x).cross(f);
                        }
                    }
                }
            }
        }
    }
    fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        self.eval(i, ctx, s, out, None);
    }
    fn bodies_of(&self, i: usize) -> TermBodies {
        match &self.terms[i] {
            Term::Ski { a, b, .. } => TermBodies::two(*a, *b),
            Term::Body { body, .. } => TermBodies::one(*body),
        }
    }
    fn states_of(&self, i: usize, states: &[BodyState<f64>]) -> Vec<BodyState<f64>> {
        self.bodies_of(i).as_slice().iter().map(|&b| states[b]).collect()
    }
}

impl ForceSystem for ObstacleContact {
    fn name(&self) -> &str {
        &self.name
    }
    fn term_count(&self) -> usize {
        self.terms.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        self.bodies_of(i)
    }
    crate::forward_terms!();
    fn begin_step(&mut self, ctx: &EvalCtx, guess: &[BodyState<f64>]) {
        let obs = &ctx.snow.obstacles;
        let cover = ctx.snow.cover.as_ref();
        for (i, t) in self.terms.iter().enumerate() {
            let (c, extent, speed) = match t {
                Term::Ski { a, b, extent, .. } => ((guess[*a].x + guess[*b].x) * 0.5, *extent, guess[*a].v.norm().max(guess[*b].v.norm())),
                Term::Body { body, extent, .. } => (guess[*body].x, *extent, guess[*body].v.norm()),
            };
            // Within reach of what Newton may move it by in a step.
            let reach = extent + 0.05 + 2.0 * speed * ctx.h;
            // The ground acts on skis only: a body has no contact with
            // the snow over it (0027), so it would meet the ground
            // through the snow.
            // The snow over the ground is the class at the element's centre,
            // or its state's (0030).
            self.near_ground[i] = match (t, cover) {
                (Term::Ski { .. }, Some(cv)) => {
                    let g = ground_snow(ctx.snow, c.x, c.y);
                    (Ground::new(ctx.snow, cv, g).distance(c).0 <= reach).then_some(g)
                }
                _ => None,
            };
            let cand = &mut self.cand[i];
            if obs.is_empty() {
                cand.clear();
                continue;
            }
            obs.near(c, reach, cand);
        }
    }
    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        for i in 0..self.terms.len() {
            let mut rep = ObstacleReport { term: i as u32, ..Default::default() };
            if !self.cand[i].is_empty() || self.near_ground[i].is_some() {
                let s = self.states_of(i, states);
                let mut out = vec![Wrench::zero(); s.len()];
                let mut acc = Acc::default();
                self.eval(i, ctx, &s, &mut out, Some(&mut acc));
                rep.normal = acc.normal;
                rep.friction = acc.friction;
                rep.depth = acc.depth;
                rep.points = acc.points;
                rep.obstacle = acc.per_obstacle.iter().max_by(|x, y| x.1.total_cmp(&y.1)).map(|e| e.0);
                rep.ground = acc.ground;
            }
            self.reports[i] = rep;
        }
    }
    fn shift_origin(&mut self, _s: &Shift) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    /// The distance's normal is its gradient: checked by duals and by
    /// differences on every shape, outside and inside.
    #[test]
    fn distance_gradient() {
        let rot = crate::math::rot::exp_rot(Vec3::new(0.3, -0.2, 0.5));
        let shapes = [
            Shape::Sphere { c: Vec3::new(0.1, 0.2, -0.1), r: 0.3 },
            Shape::Capsule { a: Vec3::new(0.0, 0.0, -0.5), b: Vec3::new(0.2, 0.1, 1.5), r: 0.15 },
            Shape::RoundedBox { c: Vec3::new(0.05, -0.1, 0.0), rot, half: Vec3::new(0.4, 0.25, 0.1), r: 0.03 },
        ];
        let pts = [Vec3::new(0.6, 0.3, 0.2), Vec3::new(0.1, 0.15, 0.05), Vec3::new(-0.3, 0.4, 0.9), Vec3::new(0.2, -0.2, 0.11)];
        for sh in &shapes {
            for &p in &pts {
                let pd = Vec3::<Dual<3>>::new(Dual::var(p.x, 0), Dual::var(p.y, 1), Dual::var(p.z, 2));
                let (d, n) = sh.distance(pd);
                let g = Vec3::new(d.d[0], d.d[1], d.d[2]);
                assert!((g - n.val()).norm() < 1e-9, "{sh:?} at {p:?}: gradient {g:?} against normal {:?}", n.val());
                let h = 1e-7;
                let fd = Vec3::new(
                    (sh.distance(p + Vec3::new(h, 0.0, 0.0)).0 - sh.distance(p - Vec3::new(h, 0.0, 0.0)).0) / (2.0 * h),
                    (sh.distance(p + Vec3::new(0.0, h, 0.0)).0 - sh.distance(p - Vec3::new(0.0, h, 0.0)).0) / (2.0 * h),
                    (sh.distance(p + Vec3::new(0.0, 0.0, h)).0 - sh.distance(p - Vec3::new(0.0, 0.0, h)).0) / (2.0 * h),
                );
                assert!((fd - n.val()).norm() < 1e-5, "{sh:?} at {p:?}: differences {fd:?}");
            }
        }
    }

    /// A body's wrench against a rock: its derivative by duals (what Newton
    /// uses) against central differences, in position, rotation, velocity
    /// and spin, with spheres in the linear part of the law, sliding.
    #[test]
    fn body_term_jacobian() {
        use crate::math::rot::{exp_rot, perturb_rot};
        let mut snow = crate::snow::Snow::none();
        snow.obstacles.push(Obstacle::rock(Shape::RoundedBox { c: Vec3::new(0.0, 0.0, -0.5), rot: exp_rot(Vec3::new(0.0, 0.0, 0.3)), half: Vec3::new(0.4, 0.3, 0.48), r: 0.02 }));
        snow.obstacles.push(Obstacle::tree(Vec3::new(0.3, 0.2, -0.5), 3.0, 0.1));
        let mut oc = ObstacleContact::new("t", ObstacleLaw::default());
        oc.add_body("body", 0, chain(-0.1, 0.3, 0.12, 3), 5e4, 1.0);
        let s0 = BodyState { x: Vec3::new(0.1, 0.05, 0.06), r: exp_rot(Vec3::new(1.2, 0.3, -0.2)), v: Vec3::new(3.0, 0.5, -1.0), w: Vec3::new(0.5, -1.0, 2.0) };
        let ctx = EvalCtx { t: 0.0, h: 1e-3, snow: &snow };
        oc.begin_step(&ctx, &[s0]);
        let wrench = |s: BodyState<f64>| {
            let mut out = [Wrench::zero()];
            oc.eval_f64(0, &ctx, &[s], &mut out);
            [out[0].f.x, out[0].f.y, out[0].f.z, out[0].t.x, out[0].t.y, out[0].t.z]
        };
        let w0 = wrench(s0);
        assert!(w0[2] > 100.0, "the test must press: {w0:?}");
        let var = |k: usize| Dual::<12>::var(0.0, k);
        let sd = BodyState::<Dual<12>> {
            x: Vec3::cst(s0.x) + Vec3::new(var(0), var(1), var(2)),
            r: perturb_rot(&s0.r, Vec3::new(var(3), var(4), var(5))),
            v: Vec3::cst(s0.v) + Vec3::new(var(6), var(7), var(8)),
            w: Vec3::cst(s0.w) + Vec3::new(var(9), var(10), var(11)),
        };
        let mut out = [Wrench::zero()];
        oc.eval_d12(0, &ctx, &[sd], &mut out);
        let wd = [out[0].f.x, out[0].f.y, out[0].f.z, out[0].t.x, out[0].t.y, out[0].t.z];
        let scale = w0.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        let e = 1e-7;
        for k in 0..12 {
            let push = |sg: f64| {
                let mut s = s0;
                let d = Vec3::new(if k % 3 == 0 { sg * e } else { 0.0 }, if k % 3 == 1 { sg * e } else { 0.0 }, if k % 3 == 2 { sg * e } else { 0.0 });
                match k / 3 {
                    0 => s.x += d,
                    1 => s.r = exp_rot(d).mul(&s0.r),
                    2 => s.v += d,
                    _ => s.w += d,
                }
                wrench(s)
            };
            let (p, m) = (push(1.0), push(-1.0));
            for i in 0..6 {
                let fd = (p[i] - m[i]) / (2.0 * e);
                assert!((fd - wd[i].d[k]).abs() < 1e-5 * scale / 0.01 + 1e-6 * fd.abs(), "row {i} var {k}: duals {} differences {fd}", wd[i].d[k]);
            }
        }
    }

    /// The ground under a snow cover (0028): its distance's derivative by
    /// duals against differences, on a waved slope under a varying depth;
    /// the stop depth at the surface; the normal along the gradient where
    /// both are planes; the crushed layer left.
    #[test]
    fn ground_distance() {
        use crate::snow::cover::Cover;
        use crate::snow::terrain::{HeightField, Terrain, Wave};
        use std::sync::Arc;
        let mut snow = crate::snow::Snow::none();
        snow.terrain = Terrain::slope(Vec3::new(0.0, 0.0, 0.0), 0.4, vec![Wave { amplitude: 0.05, kx: 2.0, ky: 1.0, phase: 0.3 }]);
        let z: Vec<f64> = (0..64).map(|i| 0.1 + 0.02 * ((i % 8) as f64) + 0.01 * ((i / 8) as f64)).collect();
        let cover = Cover::new([-2.0, -2.0], Arc::new(HeightField::new(8, 8, 0.5, z)));
        let g = Ground { snow: &snow, cover: &cover, crush: 0.6, left: 0.4, mu_snow: 0.05 };
        for &p in &[Vec3::new(0.1, 0.2, 0.0), Vec3::new(-0.4, 0.3, 0.05), Vec3::new(0.5, -0.6, -0.1)] {
            let pd = Vec3::<Dual<3>>::new(Dual::var(p.x, 0), Dual::var(p.y, 1), Dual::var(p.z, 2));
            let (d, _, _) = g.distance(pd);
            let h = 1e-6;
            let e = |k: usize| Vec3::new(if k == 0 { h } else { 0.0 }, if k == 1 { h } else { 0.0 }, if k == 2 { h } else { 0.0 });
            for k in 0..3 {
                let fd = (g.distance(p + e(k)).0 - g.distance(p - e(k)).0) / (2.0 * h);
                assert!((fd - d.d[k]).abs() < 1e-7, "at {p:?} var {k}: duals {} differences {fd}", d.d[k]);
            }
        }
        // At the surface the ground is the stop depth below: D·(1 − ρ₀/ρ₁).
        let p = Vec3::new(0.2, 0.1, 0.0);
        let p = Vec3::new(p.x, p.y, snow.terrain.height(p.x, p.y));
        let (d, _, left) = g.distance(p);
        let dep = cover.depth(p.x, p.y);
        assert!((d - 0.6 * dep).abs() < 1e-12 && (left - 0.4 * dep).abs() < 1e-12);
        // A plane under a linear depth: the normal is the distance's gradient, normalized.
        snow.terrain = Terrain::slope(Vec3::new(0.0, 0.0, 0.0), 0.4, Vec::new());
        let zl: Vec<f64> = (0..64).map(|i| 0.5 + 0.03 * ((i % 8) as f64) - 0.02 * ((i / 8) as f64)).collect();
        let cover = Cover::new([-2.0, -2.0], Arc::new(HeightField::new(8, 8, 0.5, zl)));
        let g = Ground { snow: &snow, cover: &cover, crush: 0.6, left: 0.4, mu_snow: 0.05 };
        let p = Vec3::new(-0.1, 0.4, 0.3);
        let pd = Vec3::<Dual<3>>::new(Dual::var(p.x, 0), Dual::var(p.y, 1), Dual::var(p.z, 2));
        let (d, n, _) = g.distance(pd);
        let grad = Vec3::new(d.d[0], d.d[1], d.d[2]);
        assert!((grad * (1.0 / grad.norm()) - n.val()).norm() < 1e-9, "{grad:?} against {:?}", n.val());
        // Friction: the rock's on bare ground, halfway at one film, the snow's deep.
        let rock = friction(Surface::Base, Material::Rock);
        assert!((g.friction(Surface::Base, 0.0) - rock).abs() < 1e-12);
        assert!((g.friction(Surface::Base, GROUND_FILM) - 0.5 * (rock + 0.05)).abs() < 1e-12);
        assert!((g.friction(Surface::Base, 1.0) - 0.05).abs() < 1e-9);
    }

    /// Distances of known points.
    #[test]
    fn distance_values() {
        let b = Shape::RoundedBox { c: Vec3::zero(), rot: Mat3::identity(), half: Vec3::new(1.0, 0.5, 0.25), r: 0.1 };
        assert!((b.distance(Vec3::new(0.0, 0.0, 1.0)).0 - 0.65).abs() < 1e-12);
        assert!((b.distance(Vec3::new(2.0, 1.5, 0.0)).0 - (2.0f64.sqrt() - 0.1)).abs() < 1e-12);
        assert!((b.distance(Vec3::new(0.0, 0.0, 0.2)).0 - (-0.15)).abs() < 1e-12);
        let t = Obstacle::tree(Vec3::zero(), 10.0, 0.2);
        assert!((t.shape.distance(Vec3::new(1.0, 0.0, 3.0)).0 - 0.8).abs() < 1e-12);
    }
}
