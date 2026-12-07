//! Ski–snow contact: one force term per contact station.
//!
//! A station stands for a slab of ski of length `tributary` along its x
//! axis with the cross-section [`Section`]. The snow's force on it has three
//! parts (Mössner's decomposition; decisions 0002 and 0003):
//!
//! **1. Compaction (normal).** Under the vertical column model the snow
//! takes work ψ(δ, c) per unit horizontal area to push a column from its
//! compaction c to sinkage δ, both measured from the column's surface
//! z₀ − r (r: depth of snow removed by shear). With the snow's memory frozen
//! during a step, the station's contact work is
//!
//!   E = ds · Σ_lower faces ∫ ψ(δ(q), c(m)) · a dℓ,   δ = z₀(q) − r(m) − q_z,
//!
//! over the lower chain of the section (faces whose outward normal n points
//! down), a = −n_z the face's horizontal footprint per unit area (midpoint
//! rule along the ski). The memory is read at m = q − s, where
//! s = l·(l·(p − p₀)) is the station point's lateral displacement since the
//! last commit (l: horizontal unit vector across the ski, fixed at the
//! commit). So within a step the snow state moves with the station
//! sideways but not along the ski: moving along the ski still compacts new
//! snow (forebody drag, groove riding), while moving sideways does not plow.
//! Sideways resistance is part 2's job (decision 0003: plowing through
//! memory was the wrong mechanism, 10–100× too strong on hard snow).
//!
//! The force is the exact gradient of E. With g = (−∇z₀ + ∇r, 1),
//! G = ∇c, t = p·∇r − ψ_c·G (the in-plane traction from memory) and Π = l lᵀ:
//!
//!   F = ds Σ ∫ (p·g − ψ_c·G − Π t) a dℓ,
//!   M = ds Σ ∫ [ r × (p·g − ψ_c·G) a + ψ·(n × ẑ) ] dℓ,
//!
//! where p = ∂ψ/∂δ and ψ_c = ∂ψ/∂c ≤ 0 (r × is the lever from the station
//! point). Rotation still sees the full memory gradient; translation sees it
//! only along the ski.
//!
//! **2. Shear (sideways).** One elastoplastic element per station across the
//! ski, in the terrain plane, acting at the section's deepest point L. Its
//! anchor displacement z gives force −k·z with k = G_s·ds, up to the yield
//! Y = ds·min(S_f·e, plow work at e) ([`Snowpack::lateral_yield`]). e is the
//! depth of L below the snow surface ahead of the footprint in the
//! direction of the trial slip, measured geometrically, so it needs no
//! groove wall resolved in memory. A ski pushed toward a rut wall meets a
//! larger e. When the element slides and shear governs, the snow L sweeps
//! past is removed down to L's depth ([`Memory::remove_to`]): it becomes
//! spray, not compacted snow.
//!
//! **3. Friction.** An elastoplastic bristle per station (true static
//! friction): tangential displacement z of the snow-side anchor relative to
//! the ski, force −(N/z_ref)·z with |z| ≤ μ·z_ref, μ = μ_s while stuck, μ_k
//! while sliding. N is the compaction force's component along each face's
//! inward normal, integrated; it acts at the centroid of that pressure in
//! the plane normal to the resultant compaction force.
//!
//! Integration along each face is exact-piecewise: breakpoints at memory
//! grid crossings (both fields are one plane between them), at contact
//! onset (δ = c), at the elastic→virgin crossing, and every `max_piece`;
//! 3-point Gauss on each piece. The force density is continuous at contact
//! onset and at the crossing, so those breakpoints are found in f64 and held
//! fixed under differentiation. It jumps at grid crossings, so those move
//! with the face (in memory coordinates): the groove wall's stiffness is
//! exactly that motion.
//!
//! Station forces reach the two nodes through the transpose of the station
//! map's Jacobian J (6×12, by dual numbers at the current configuration):
//! exact virtual work. Slip velocities use the same J, so friction and
//! shear power is exactly −F·v_slip ≤ 0 on sliding. The Jacobian of J itself
//! (geometric stiffness of the map) is left out of the Newton matrix:
//! measured at ~1e-5 of the contact stiffness (tests/contact.rs). Residuals
//! are exact.

use super::model::{SkiModel, Station};
use super::section::Section;
use crate::body::{BodyId, BodyState, Wrench};
use crate::math::{Dual, Mat3, Real, Vec3, perturb_rot};
use crate::snow::{Breakpoint, Snow};
use crate::system::{EvalCtx, ForceSystem, TermBodies};

/// 3-point Gauss–Legendre on [−1, 1].
const GAUSS3: [(f64, f64); 3] = [(-0.774_596_669_241_483_4, 5.0 / 9.0), (0.0, 8.0 / 9.0), (0.774_596_669_241_483_4, 5.0 / 9.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSettings {
    /// Longest quadrature piece along a section face (m).
    pub max_piece: f64,
}

impl Default for ContactSettings {
    fn default() -> Self {
        Self { max_piece: 0.01 }
    }
}

/// Friction state of a station.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bristle {
    /// Tangential displacement of the snow anchor relative to the ski (m, world).
    pub z: Vec3,
    pub sliding: bool,
}

/// Sideways (shear) state of a station.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShearState {
    /// Elastic displacement of the snow anchor along the lateral direction ℓ
    /// (m).
    pub z: f64,
    pub sliding: bool,
}

/// The station at the last commit: the snow state is held fixed relative to
/// it for lateral translation during a step.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Anchor {
    /// Station point.
    p: Vec3,
    /// Horizontal unit vector across the ski.
    lat: Vec3,
    /// Deepest point of the section, if it was below the surface.
    low: Option<Vec3>,
}

/// Snow sheared off by a station in the last step, applied in `imprint`:
/// the band swept across the ski by the deepest point, over the slab.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Removal {
    /// Deepest point now.
    low: Vec3,
    /// Its lateral offset at the previous commit (m, along `lat`).
    back: f64,
    lat: Vec3,
    /// Horizontal unit vector along the ski.
    axis: Vec3,
    half: f64,
    /// Depth below the undisturbed surface removed down to (m).
    depth: f64,
}

/// What a station did in the last committed step (diagnostics, viewers).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StationReport {
    /// Normal load N = ∫p dA (N).
    pub load: f64,
    /// Total contact force on the ski (N).
    pub force: Vec3,
    /// Friction part of `force` (N).
    pub friction: Vec3,
    /// Shear (sideways failure) part of `force` (N).
    pub shear: Vec3,
    /// Advancing depth e of the shear element (m).
    pub shear_depth: f64,
    /// Whether shearing off (rather than plowing) sets the yield.
    pub shear_governs: bool,
    pub shear_sliding: bool,
    /// Elastic energy stored in the shear element (J).
    pub shear_energy: f64,
    /// Pressure centroid (world).
    pub centroid: Vec3,
    /// Largest sinkage δ below the undisturbed surface (m).
    pub max_sinkage: f64,
    pub sliding: bool,
}

/// A station's force split by mechanism: (force, moment about the station
/// point) for each. For checks and bench experiments.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StationWrenches {
    pub point: Vec3,
    pub compaction: (Vec3, Vec3),
    pub shear: (Vec3, Vec3),
    pub friction: (Vec3, Vec3),
    /// Advancing depth e (m) and whether shear governs the yield.
    pub shear_depth: f64,
    pub shear_governs: bool,
}

pub struct SkiContact {
    name: String,
    nodes: Vec<BodyId>,
    stations: Vec<Station>,
    sections: Vec<Section>,
    pub settings: ContactSettings,
    bristles: Vec<Bristle>,
    shears: Vec<ShearState>,
    anchors: Vec<Option<Anchor>>,
    removals: Vec<Option<Removal>>,
    reports: Vec<StationReport>,
}

/// Quadrature piece: face index and parameter range on it. An end on a
/// memory grid line moves with the face (∇δ_p jumps there).
#[derive(Clone, Copy, Debug)]
struct Piece {
    face: usize,
    s0: Breakpoint,
    s1: Breakpoint,
}

fn fixed(t: f64) -> Breakpoint {
    Breakpoint { t, line: None }
}

/// Face parameter of a breakpoint for the face (a, b), moving with it.
fn param<T: Real>(bp: &Breakpoint, a: Vec3<T>, b: Vec3<T>) -> T {
    match bp.line {
        Some(l) => l.param(a.x, a.y, b.x, b.y),
        None => T::cst(bp.t),
    }
}

/// The f64 structure of a station's contact at the current configuration.
struct Plan {
    pieces: Vec<Piece>,
}

/// The shear element's evaluation (f64 parts, for commit and reports).
#[derive(Clone, Copy, Debug, Default)]
struct ShearEval {
    active: bool,
    z_trial: f64,
    z_lim: f64,
    k: f64,
    e: f64,
    depth: f64,
    governs: bool,
    low: Vec3,
}

/// Contact forces of one station over any [`Real`].
struct Eval<T: Real> {
    /// Force and moment about the station point (all parts).
    f: Vec3<T>,
    m: Vec3<T>,
    /// Compaction part.
    fc: Vec3<T>,
    mc: Vec3<T>,
    /// Shear part.
    fs: Vec3<T>,
    ms: Vec3<T>,
    load: T,
    friction: Vec3<T>,
    centroid: Vec3<T>,
    /// Bristle displacement before the friction limit is applied.
    z_trial: Vec3<T>,
    shear: ShearEval,
    max_sinkage: f64,
}

/// Horizontal unit vector across the ski for frame `r`.
fn lateral_dir(r: &Mat3) -> Vec3 {
    let x = r.col(0);
    let n = (x.x * x.x + x.y * x.y).sqrt();
    if n > 1e-9 { Vec3::new(-x.y / n, x.x / n, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) }
}

/// Horizontal unit vector along the ski for frame `r`.
fn axis_dir(r: &Mat3) -> Vec3 {
    let l = lateral_dir(r);
    Vec3::new(l.y, -l.x, 0.0)
}

/// Root of `g` in [a, b] given a sign change: Illinois regula falsi with a
/// bisection fallback, to full f64 precision. (Kinks of the integrand sit at
/// these roots; a misplaced root makes the force jump as the pose moves.)
fn root(g: impl Fn(f64) -> f64, mut a: f64, mut b: f64, mut ga: f64, mut gb: f64) -> f64 {
    let mut side = 0;
    for _ in 0..300 {
        let mut c = (a * gb - b * ga) / (gb - ga);
        if !(c > a && c < b) {
            c = 0.5 * (a + b);
            if !(c > a && c < b) {
                break; // a and b are adjacent floats
            }
        }
        let gc = g(c);
        if gc == 0.0 {
            return c;
        }
        if (gc > 0.0) == (gb > 0.0) {
            b = c;
            gb = gc;
            if side == -1 {
                ga *= 0.5;
            }
            side = -1;
        } else {
            a = c;
            ga = gc;
            if side == 1 {
                gb *= 0.5;
            }
            side = 1;
        }
    }
    if ga.abs() <= gb.abs() { a } else { b }
}

/// Jacobian of the station map at the current configuration: rows are the
/// station point velocity and angular velocity, columns (v_a, ω_a, v_b, ω_b).
fn station_jacobian(st: &Station, a: &BodyState<f64>, b: &BodyState<f64>) -> [[f64; 12]; 6] {
    let var = |k: usize| Dual::<12>::var(0.0, k);
    let seed = |s: &BodyState<f64>, o: usize| BodyState::<Dual<12>> {
        x: Vec3::cst(s.x) + Vec3::new(var(o), var(o + 1), var(o + 2)),
        r: perturb_rot(&s.r, Vec3::new(var(o + 3), var(o + 4), var(o + 5))),
        v: Vec3::cst(s.v),
        w: Vec3::cst(s.w),
    };
    let (p, r) = st.pose(&seed(a, 0), &seed(b, 6));
    let rv = r.val();
    let mut j = [[0.0; 12]; 6];
    for k in 0..12 {
        j[0][k] = p.x.d[k];
        j[1][k] = p.y.d[k];
        j[2][k] = p.z.d[k];
        // dR = [δθ]× R  ⇒  [δθ]× = dR Rᵀ.
        let mut s = [[0.0; 3]; 3];
        for i in 0..3 {
            for jj in 0..3 {
                s[i][jj] = (0..3).map(|l| r.m[i][l].d[k] * rv.m[jj][l]).sum();
            }
        }
        j[3][k] = 0.5 * (s[2][1] - s[1][2]);
        j[4][k] = 0.5 * (s[0][2] - s[2][0]);
        j[5][k] = 0.5 * (s[1][0] - s[0][1]);
    }
    j
}

impl SkiContact {
    pub fn new(model: &SkiModel, settings: ContactSettings) -> Self {
        let tune = model.profile.d.edge;
        let sections = model.stations.iter().map(|st| Section::new(st.half_width, st.thickness, &tune)).collect();
        let n = model.stations.len();
        Self {
            name: format!("{} snow contact", model.profile.d.name),
            nodes: model.bodies.clone(),
            stations: model.stations.clone(),
            sections,
            settings,
            bristles: vec![Bristle::default(); n],
            shears: vec![ShearState::default(); n],
            anchors: vec![None; n],
            removals: vec![None; n],
            reports: vec![StationReport::default(); n],
        }
    }

    pub fn reports(&self) -> &[StationReport] {
        &self.reports
    }
    pub fn bristles(&self) -> &[Bristle] {
        &self.bristles
    }
    pub fn shears(&self) -> &[ShearState] {
        &self.shears
    }
    /// Elastic energy stored in the shear elements at the last commit (J).
    pub fn shear_energy(&self) -> f64 {
        self.reports.iter().map(|r| r.shear_energy).sum()
    }

    /// Anchor every station that has no anchor yet at its pose in `states`
    /// (what [`ForceSystem::prepare`] does before a step).
    pub fn anchor_unset(&mut self, states: &[BodyState<f64>]) {
        for k in 0..self.stations.len() {
            if self.anchors[k].is_none() {
                let (a, b) = self.node_states(k, states);
                let (p, r) = self.stations[k].pose(&a, &b);
                self.anchors[k] = Some(Anchor { p, lat: lateral_dir(&r), low: None });
            }
        }
    }

    /// Lateral shift s of the snow memory seen by station `k` at `states`
    /// (m, horizontal). For checks.
    pub fn lateral_shift(&self, k: usize, states: &[BodyState<f64>]) -> Vec3 {
        let (a, b) = self.node_states(k, states);
        let (p, r) = self.stations[k].pose(&a, &b);
        let anc = self.anchor(k, p, &r);
        anc.lat * anc.lat.dot(p - anc.p)
    }

    /// The anchor in force for station `k` at pose (p, r): the last commit's,
    /// or the current pose (zero shift) before the first commit.
    fn anchor(&self, k: usize, p: Vec3, r: &Mat3) -> Anchor {
        self.anchors[k].unwrap_or(Anchor { p, lat: lateral_dir(r), low: None })
    }
    pub fn stations(&self) -> &[Station] {
        &self.stations
    }
    pub fn sections(&self) -> &[Section] {
        &self.sections
    }

    fn world_vert(p: Vec3, r: &Mat3, v: [f64; 2]) -> Vec3 {
        p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))
    }

    /// Lower faces (outward normal pointing down) for frame `r`.
    fn lower(sec: &Section, r: &Mat3) -> Vec<bool> {
        sec.normals.iter().map(|n| r.m[2][1] * n[0] + r.m[2][2] * n[1] < 0.0).collect()
    }

    fn plan(&self, k: usize, snow: &Snow, p: Vec3, r: &Mat3, anc: &Anchor) -> Option<Plan> {
        if snow.terrain.is_none() {
            return None;
        }
        let sec = &self.sections[k];
        let n = sec.len();
        let lower = Self::lower(sec, r);
        let verts: Vec<Vec3> = sec.verts.iter().map(|&v| Self::world_vert(p, r, v)).collect();
        let depth = |q: Vec3| snow.terrain.height(q.x, q.y) - q.z;
        // Quick rejection: no part of the lower chain below the undisturbed
        // surface (memory only lowers the surface).
        let curv = snow.terrain.curvature_bound();
        let mut reach = f64::NEG_INFINITY;
        for j in (0..n).filter(|&j| lower[j]) {
            let (a, b) = (verts[j], verts[(j + 1) % n]);
            let lh2 = (b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y);
            reach = reach.max(depth(a).max(depth(b)) + curv * lh2 / 8.0);
        }
        if reach <= 0.0 {
            return None;
        }
        let pack = &snow.pack;
        let mem = &snow.memory;
        // Memory coordinates: m = q − s.
        let sv = anc.lat * anc.lat.dot(p - anc.p);
        // (δ, c) at q, on the memory plane containing reference point mr.
        let state = |q: Vec3, mr: Vec3| {
            let (mx, my) = (q.x - sv.x, q.y - sv.y);
            (snow.terrain.height(q.x, q.y) - mem.eval_removed_in(mx, my, mr.x, mr.y) - q.z, mem.eval_in(mx, my, mr.x, mr.y))
        };
        let mut pieces = Vec::new();
        let mut ts = Vec::new();
        let mut cuts = Vec::new();
        for j in (0..n).filter(|&j| lower[j]) {
            let (a, b) = (verts[j], verts[(j + 1) % n]);
            let d = b - a;
            let len = d.norm();
            let at = |s: f64| a + d * s;
            mem.breakpoints(a.x - sv.x, a.y - sv.y, b.x - sv.x, b.y - sv.y, &mut ts);
            // Subdivide to the longest allowed piece.
            let max_dt = self.settings.max_piece / len;
            cuts.clear();
            for w in ts.windows(2) {
                let m = ((w[1].t - w[0].t) / max_dt).ceil().max(1.0) as usize;
                cuts.push(w[0]);
                for i in 1..m {
                    cuts.push(fixed(w[0].t + (w[1].t - w[0].t) * i as f64 / m as f64));
                }
            }
            cuts.push(fixed(1.0));
            for w in cuts.windows(2) {
                let (b0, b1) = (w[0], w[1]);
                let (s0, s1) = (b0.t, b1.t);
                let mr = at(0.5 * (s0 + s1)) - sv;
                let g1 = |s: f64| {
                    let (dl, c) = state(at(s), mr);
                    dl - c
                };
                let g2 = |s: f64| {
                    let (dl, c) = state(at(s), mr);
                    pack.ke * (dl - c) - pack.column.pressure_f64(dl)
                };
                // Regime roots (the integrand is continuous across them, so
                // they stay fixed under differentiation).
                let mut sub = vec![b0, b1];
                let (a1, e1) = (g1(s0), g1(s1));
                if (a1 > 0.0) != (e1 > 0.0) {
                    sub.push(fixed(root(g1, s0, s1, a1, e1)));
                }
                sub.sort_by(|x, y| x.t.total_cmp(&y.t));
                let mut fine = sub.clone();
                for v in sub.windows(2) {
                    if g1(0.5 * (v[0].t + v[1].t)) > 0.0 {
                        let (a2, e2) = (g2(v[0].t), g2(v[1].t));
                        if (a2 > 0.0) != (e2 > 0.0) {
                            fine.push(fixed(root(g2, v[0].t, v[1].t, a2, e2)));
                        }
                    }
                }
                fine.sort_by(|x, y| x.t.total_cmp(&y.t));
                for v in fine.windows(2) {
                    if v[1].t - v[0].t <= 0.0 {
                        continue;
                    }
                    let q = at(0.5 * (v[0].t + v[1].t));
                    let (dl, c) = state(q, q - sv);
                    if pack.pressure(dl, c) > 0.0 {
                        pieces.push(Piece { face: j, s0: v[0], s1: v[1] });
                    }
                }
            }
        }
        Some(Plan { pieces })
    }

    /// Contact forces of station `k` given its nodes' states, its plan,
    /// its anchor and its Jacobian (all at the same configuration).
    #[allow(clippy::too_many_arguments)]
    fn evaluate<T: Real>(&self, k: usize, snow: &Snow, plan: &Plan, anc: &Anchor, jac: &[[f64; 12]; 6], h: f64, a: &BodyState<T>, b: &BodyState<T>) -> Eval<T> {
        let st = &self.stations[k];
        let sec = &self.sections[k];
        let n = sec.len();
        let (p, r) = st.pose(a, b);
        let ds = st.tributary;
        let pack = &snow.pack;
        let mem = &snow.memory;
        let vert = |j: usize| p + r.mul_vec(Vec3::new(T::zero(), T::cst(sec.verts[j][0]), T::cst(sec.verts[j][1])));
        let lat = Vec3::<T>::cst(anc.lat);
        // Lateral shift of the memory since the anchor (moves with p).
        let sh = lat * lat.dot(p - Vec3::cst(anc.p));
        let mut fc = Vec3::<T>::zero();
        let mut mc = Vec3::<T>::zero();
        let mut load = T::zero();
        let mut first = Vec3::<T>::zero();
        let mut max_sinkage: f64 = 0.0;
        for pc in &plan.pieces {
            let j = pc.face;
            let (va, vb) = (vert(j), vert((j + 1) % n));
            let nrm = r.mul_vec(Vec3::new(T::zero(), T::cst(sec.normals[j][0]), T::cst(sec.normals[j][1])));
            let foot = -nrm.z;
            let nxz = Vec3::new(nrm.y, -nrm.x, T::zero()); // n × ẑ
            let len = {
                let (ya, yb) = (sec.verts[j], sec.verts[(j + 1) % n]);
                ((yb[0] - ya[0]) * (yb[0] - ya[0]) + (yb[1] - ya[1]) * (yb[1] - ya[1])).sqrt()
            };
            let (s0, s1) = (param(&pc.s0, va - sh, vb - sh), param(&pc.s1, va - sh, vb - sh));
            for (xi, wg) in GAUSS3 {
                let s = s0 + (s1 - s0) * (0.5 * (1.0 + xi));
                let q = va + (vb - va) * s;
                let mq = q - sh;
                let mv = mq.val();
                let c = mem.eval_in(mq.x, mq.y, mv.x, mv.y);
                let rm = mem.eval_removed_in(mq.x, mq.y, mv.x, mv.y);
                let dl = snow.terrain.height(q.x, q.y) - rm - q.z;
                let pr = pack.pressure(dl, c);
                let psi = pack.energy(dl, c);
                let psi_c = pack.energy_dp(dl, c);
                let (tx, ty) = snow.terrain.gradient(q.x, q.y);
                let (gx, gy) = mem.gradient_at(mv.x, mv.y);
                let (rx, ry) = mem.removed_gradient_at(mv.x, mv.y);
                max_sinkage = max_sinkage.max(dl.val());
                let w = (s1 - s0) * (ds * len * 0.5 * wg);
                // In-plane traction from memory, t = p∇r − ψ_c∇c.
                let (mx, my) = (pr * rx - psi_c * gx, pr * ry - psi_c * gy);
                let full = Vec3::new(-pr * tx + mx, -pr * ty + my, pr) * (foot * w);
                // Translation does not see the lateral part (−Π t).
                let trans = full - lat * ((lat.x * mx + lat.y * my) * (foot * w));
                fc += trans;
                mc += (q - p).cross(full) + nxz * (psi * w);
                // Face-normal pressure for friction: −n·φ, where it pushes.
                let pn = -nrm.dot(trans);
                if pn.val() > 0.0 {
                    load += pn;
                    first += q * pn;
                }
            }
        }
        // Station velocity from the same map the forces use.
        let u = [a.v, a.w, b.v, b.w];
        let row = |i: usize| {
            let mut acc = T::zero();
            for (cc, uc) in u.iter().enumerate() {
                acc += uc.x * jac[i][3 * cc] + uc.y * jac[i][3 * cc + 1] + uc.z * jac[i][3 * cc + 2];
            }
            acc
        };
        let vs = Vec3::new(row(0), row(1), row(2));
        let ws = Vec3::new(row(3), row(4), row(5));

        // Shear: the deepest point of the lower chain below the undisturbed
        // surface.
        let mut fs = Vec3::<T>::zero();
        let mut ms = Vec3::<T>::zero();
        let mut shear = ShearEval::default();
        let lower = Self::lower(sec, &r.val());
        let cand: Vec<usize> = (0..n).filter(|&j| lower[j] || lower[(j + n - 1) % n]).collect();
        let depth_of = |q: Vec3<T>| snow.terrain.height(q.x, q.y) - q.z;
        let jl = cand.iter().copied().max_by(|&i, &j| depth_of(vert(i)).val().total_cmp(&depth_of(vert(j)).val()));
        if let Some(jl) = jl {
            let low = vert(jl);
            let depth = depth_of(low);
            if depth.val() > 0.0 {
                let (tx, ty) = snow.terrain.gradient(low.x, low.y);
                let nu = Vec3::new(-tx, -ty, T::cst(1.0));
                let ell = nu.cross(r.col(0)).normalized();
                let v_low = vs + ws.cross(low - p);
                let zs = self.shears[k].z;
                let z_trial = ell.dot(v_low) * T::cst(h) + zs;
                let sigma = if z_trial.val() >= 0.0 { 1.0 } else { -1.0 };
                // Extent of the footprint ahead of L, then the surface beyond it.
                let ahead_of = |j: usize| ell.dot(vert(j) - low) * sigma;
                let jx = cand
                    .iter()
                    .copied()
                    .filter(|&j| depth_of(vert(j)).val() > 0.0)
                    .max_by(|&i, &j| ahead_of(i).val().total_cmp(&ahead_of(j).val()))
                    .unwrap_or(jl);
                let ext = ahead_of(jx).max_r(T::zero());
                let pa = low + ell * ((ext + depth + mem.cell()) * sigma) - sh;
                let pv = pa.val();
                let lowering = mem.eval_removed_in(pa.x, pa.y, pv.x, pv.y) + mem.eval_in(pa.x, pa.y, pv.x, pv.y);
                let e = depth - lowering;
                if e.val() > 0.0 {
                    let (yld, governs) = pack.lateral_yield(e);
                    let kk = pack.g_shear * ds;
                    let z_lim = yld * (ds / kk);
                    let z = if z_trial.val().abs() > z_lim.val() { z_lim * sigma } else { z_trial };
                    fs = ell * (-(z * kk));
                    ms = (low - p).cross(fs);
                    shear =
                        ShearEval { active: true, z_trial: z_trial.val(), z_lim: z_lim.val(), k: kk, e: e.val(), depth: depth.val(), governs, low: low.val() };
                }
                if !shear.active {
                    shear.low = low.val();
                    shear.depth = depth.val();
                }
            }
        }

        // Friction.
        let mut friction = Vec3::<T>::zero();
        let mut centroid = p;
        let mut z_trial = Vec3::<T>::zero();
        if load.val() > 0.0 {
            centroid = first * (T::cst(1.0) / load);
            let nb = if fc.val().norm() > 0.0 { fc.normalized() } else { r.col(2) };
            let vc = vs + ws.cross(centroid - p);
            let br = &self.bristles[k];
            let z0 = Vec3::<T>::cst(br.z);
            let tang = |v: Vec3<T>| v - nb * nb.dot(v);
            z_trial = tang(z0) + tang(vc) * T::cst(h);
            let mu = if br.sliding { pack.mu_kinetic } else { pack.mu_static };
            let lim = mu * pack.z_ref;
            let zn = z_trial.norm();
            let z = if zn.val() > lim { z_trial * (T::cst(lim) / zn) } else { z_trial };
            friction = z * (-load / pack.z_ref);
        }
        let f = fc + fs + friction;
        let m = mc + ms + (centroid - p).cross(friction);
        Eval { f, m, fc, mc, fs, ms, load, friction, centroid, z_trial, shear, max_sinkage }
    }

    /// Map a station wrench (force, moment about the station point) to the
    /// two nodes: Jᵀ W.
    fn to_nodes<T: Real>(jac: &[[f64; 12]; 6], f: Vec3<T>, m: Vec3<T>, out: &mut [Wrench<T>]) {
        let w = [f.x, f.y, f.z, m.x, m.y, m.z];
        let g = |c: usize| {
            let mut acc = T::zero();
            for (rr, wr) in w.iter().enumerate() {
                acc += *wr * jac[rr][c];
            }
            acc
        };
        out[0] = Wrench { f: Vec3::new(g(0), g(1), g(2)), t: Vec3::new(g(3), g(4), g(5)) };
        out[1] = Wrench { f: Vec3::new(g(6), g(7), g(8)), t: Vec3::new(g(9), g(10), g(11)) };
    }

    fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        out[0] = Wrench::zero();
        out[1] = Wrench::zero();
        let (av, bv) = (s[0].val(), s[1].val());
        let st = &self.stations[i];
        let (p, r) = st.pose(&av, &bv);
        let anc = self.anchor(i, p, &r);
        let Some(plan) = self.plan(i, ctx.snow, p, &r, &anc) else {
            return;
        };
        let jac = station_jacobian(st, &av, &bv);
        let e = self.evaluate(i, ctx.snow, &plan, &anc, &jac, ctx.h, &s[0], &s[1]);
        Self::to_nodes(&jac, e.f, e.m, out);
    }

    fn node_states(&self, k: usize, states: &[BodyState<f64>]) -> (BodyState<f64>, BodyState<f64>) {
        let st = &self.stations[k];
        (states[self.nodes[st.node]], states[self.nodes[st.node + 1]])
    }

    /// Contact work E of station `k` (memory frozen, read with the lateral
    /// shift from the station's anchor): the potential whose negative
    /// gradient is the station's compaction force. For checks.
    pub fn station_work(&self, k: usize, snow: &Snow, states: &[BodyState<f64>]) -> f64 {
        let (a, b) = self.node_states(k, states);
        let st = &self.stations[k];
        let sec = &self.sections[k];
        let n = sec.len();
        let (p, r) = st.pose(&a, &b);
        let anc = self.anchor(k, p, &r);
        let Some(plan) = self.plan(k, snow, p, &r, &anc) else {
            return 0.0;
        };
        let sv = anc.lat * anc.lat.dot(p - anc.p);
        let mut e = 0.0;
        for pc in &plan.pieces {
            let j = pc.face;
            let (va, vb) = (Self::world_vert(p, &r, sec.verts[j]), Self::world_vert(p, &r, sec.verts[(j + 1) % n]));
            let nz = r.m[2][1] * sec.normals[j][0] + r.m[2][2] * sec.normals[j][1];
            let len = (vb - va).norm();
            let (s0, s1) = (pc.s0.t, pc.s1.t);
            for (xi, wg) in GAUSS3 {
                let s = s0 + (s1 - s0) * 0.5 * (1.0 + xi);
                let q = va + (vb - va) * s;
                let (mx, my) = (q.x - sv.x, q.y - sv.y);
                let dl = snow.terrain.height(q.x, q.y) - snow.memory.removed_at(mx, my) - q.z;
                let c = snow.memory.at(mx, my);
                e += snow.pack.energy(dl, c) * nz.abs() * st.tributary * len * (s1 - s0) * 0.5 * wg;
            }
        }
        e
    }

    /// Station compaction force and moment (about the station point), as
    /// computed by the force law: the part that is −∇E. For checks.
    pub fn station_wrench(&self, k: usize, snow: &Snow, states: &[BodyState<f64>]) -> (Vec3, Vec3, Vec3) {
        let w = self.station_wrenches(k, snow, states, 0.0);
        (w.point, w.compaction.0, w.compaction.1)
    }

    /// All parts of station `k`'s force at `states` (with their velocities)
    /// for step size `h`, against the bristle and shear states as committed.
    pub fn station_wrenches(&self, k: usize, snow: &Snow, states: &[BodyState<f64>], h: f64) -> StationWrenches {
        let (a, b) = self.node_states(k, states);
        let st = &self.stations[k];
        let (p, r) = st.pose(&a, &b);
        let anc = self.anchor(k, p, &r);
        let zero = (Vec3::ZERO, Vec3::ZERO);
        let Some(plan) = self.plan(k, snow, p, &r, &anc) else {
            return StationWrenches { point: p, compaction: zero, shear: zero, friction: zero, shear_depth: 0.0, shear_governs: false };
        };
        let jac = station_jacobian(st, &a, &b);
        let e = self.evaluate(k, snow, &plan, &anc, &jac, h, &a, &b);
        StationWrenches {
            point: p,
            compaction: (e.fc, e.mc),
            shear: (e.fs, e.ms),
            friction: (e.friction, (e.centroid - p).cross(e.friction)),
            shear_depth: e.shear.e,
            shear_governs: e.shear.governs,
        }
    }

    /// Remove the snow the station's deepest point swept past sideways in the
    /// last step (shear-off; decision 0003): the band between its lateral
    /// positions at the two commits, over the slab, down to its depth.
    fn remove_station(&self, rm: &Removal, snow: &mut Snow) {
        let c = snow.memory.cell();
        let (u0, u1) = (rm.back.min(0.0), rm.back.max(0.0));
        let corners = [
            rm.low + rm.axis * rm.half + rm.lat * u0,
            rm.low + rm.axis * rm.half + rm.lat * u1,
            rm.low - rm.axis * rm.half + rm.lat * u0,
            rm.low - rm.axis * rm.half + rm.lat * u1,
        ];
        let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for q in corners {
            x0 = x0.min(q.x);
            x1 = x1.max(q.x);
            y0 = y0.min(q.y);
            y1 = y1.max(q.y);
        }
        for gi in (x0 / c).ceil() as i64..=(x1 / c).floor() as i64 {
            for gj in (y0 / c).ceil() as i64..=(y1 / c).floor() as i64 {
                let d = Vec3::new(gi as f64 * c - rm.low.x, gj as f64 * c - rm.low.y, 0.0);
                let (u, x) = (rm.lat.dot(d), rm.axis.dot(d));
                if u >= u0 && u <= u1 && x.abs() <= rm.half {
                    snow.memory.remove_to(gi, gj, rm.depth);
                }
            }
        }
    }

    /// Footprint of station `k` in the horizontal plane and its imprint on
    /// the memory grid: δ_p ← max(δ_p, δ − p_col(δ)/k_e) at every grid node
    /// under the slab.
    fn imprint_station(&self, k: usize, states: &[BodyState<f64>], snow: &mut Snow) {
        let (a, b) = self.node_states(k, states);
        let st = &self.stations[k];
        let sec = &self.sections[k];
        let n = sec.len();
        let (p, r) = st.pose(&a, &b);
        let lower = Self::lower(sec, &r);
        // World vertical in station coordinates.
        let bz = Vec3::new(r.m[2][0], r.m[2][1], r.m[2][2]);
        let half = 0.5 * st.tributary;
        let xa = r.col(0);
        let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        let faces: Vec<usize> = (0..n).filter(|&j| lower[j]).collect();
        for &j in &faces {
            for v in [sec.verts[j], sec.verts[(j + 1) % n]] {
                let w = Self::world_vert(p, &r, v);
                for q in [w + xa * half, w - xa * half] {
                    x0 = x0.min(q.x);
                    x1 = x1.max(q.x);
                    y0 = y0.min(q.y);
                    y1 = y1.max(q.y);
                }
            }
        }
        let c = snow.memory.cell();
        let (i0, i1) = ((x0 / c).ceil() as i64, (x1 / c).floor() as i64);
        let (j0, j1) = ((y0 / c).ceil() as i64, (y1 / c).floor() as i64);
        let mut marks = Vec::new();
        for gi in i0..=i1 {
            for gj in j0..=j1 {
                let (x, y) = (gi as f64 * c, gj as f64 * c);
                let loc = r.tmul_vec(Vec3::new(x, y, 0.0) - p);
                // Entry point of the vertical line into the section.
                let mut zs = None;
                for &j in &faces {
                    let (va, vb) = (sec.verts[j], sec.verts[(j + 1) % n]);
                    let (dy, dz) = (vb[0] - va[0], vb[1] - va[1]);
                    let det = dy * bz.z - bz.y * dz;
                    if det.abs() < 1e-15 {
                        continue;
                    }
                    let (ry, rz) = (va[0] - loc.y, va[1] - loc.z);
                    let s = (bz.y * rz - bz.z * ry) / det;
                    if (-1e-12..=1.0 + 1e-12).contains(&s) {
                        let zz = (dy * rz - dz * ry) / det;
                        zs = Some(zs.map_or(zz, |o: f64| o.min(zz)));
                    }
                }
                let Some(zw) = zs else { continue };
                if (loc.x + zw * bz.x).abs() > half {
                    continue;
                }
                let dl = snow.terrain.height(x, y) - snow.memory.node_removed(gi, gj) - zw;
                if dl > 0.0 {
                    marks.push((gi, gj, snow.pack.plastic_after(dl)));
                }
            }
        }
        for (gi, gj, v) in marks {
            snow.memory.raise(gi, gj, v);
        }
    }
}

impl ForceSystem for SkiContact {
    fn name(&self) -> &str {
        &self.name
    }
    fn term_count(&self) -> usize {
        self.stations.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        let st = &self.stations[i];
        TermBodies::two(self.nodes[st.node], self.nodes[st.node + 1])
    }
    crate::forward_terms!();

    /// Anchor any station that has none yet (before the first commit) at the
    /// starting pose, so the lateral shift is a fixed function of the pose
    /// for the whole step.
    fn prepare(&mut self, states: &[BodyState<f64>]) {
        self.anchor_unset(states);
    }

    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        let pack = &ctx.snow.pack;
        for k in 0..self.stations.len() {
            let (a, b) = self.node_states(k, states);
            let st = &self.stations[k];
            let (p, r) = st.pose(&a, &b);
            let anc = self.anchor(k, p, &r);
            self.removals[k] = None;
            let Some(plan) = self.plan(k, ctx.snow, p, &r, &anc) else {
                self.bristles[k] = Bristle::default();
                self.shears[k] = ShearState::default();
                self.anchors[k] = Some(Anchor { p, lat: lateral_dir(&r), low: None });
                self.reports[k] = StationReport { centroid: p, ..Default::default() };
                continue;
            };
            let jac = station_jacobian(st, &a, &b);
            let e = self.evaluate(k, ctx.snow, &plan, &anc, &jac, ctx.h, &a, &b);
            let br = &mut self.bristles[k];
            if e.load <= 0.0 {
                *br = Bristle::default();
            } else {
                let zn = e.z_trial.norm();
                let (ls, lk) = (pack.mu_static * pack.z_ref, pack.mu_kinetic * pack.z_ref);
                if br.sliding {
                    if zn <= lk * (1.0 + 1e-12) {
                        br.sliding = false;
                        br.z = e.z_trial;
                    } else {
                        br.z = e.z_trial * (lk / zn);
                    }
                } else if zn > ls {
                    br.sliding = true;
                    br.z = e.z_trial * (lk / zn);
                } else {
                    br.z = e.z_trial;
                }
            }
            let se = e.shear;
            let sh = &mut self.shears[k];
            let mut shear_energy = 0.0;
            if se.active {
                let sliding = se.z_trial.abs() > se.z_lim;
                sh.z = if sliding { se.z_lim * se.z_trial.signum() } else { se.z_trial };
                sh.sliding = sliding;
                shear_energy = 0.5 * se.k * sh.z * sh.z;
                // Shear-off: the deepest point swept sideways through snow
                // that failed rather than compacted.
                if let (true, true, Some(prev)) = (sliding, se.governs, anc.low) {
                    let lat = lateral_dir(&r);
                    let back = lat.dot(prev - se.low);
                    if back != 0.0 {
                        self.removals[k] = Some(Removal { low: se.low, back, lat, axis: axis_dir(&r), half: 0.5 * st.tributary, depth: se.depth });
                    }
                }
            } else {
                *sh = ShearState::default();
            }
            self.anchors[k] = Some(Anchor { p, lat: lateral_dir(&r), low: (se.depth > 0.0).then_some(se.low) });
            self.reports[k] = StationReport {
                load: e.load,
                force: e.f,
                friction: e.friction,
                shear: e.fs,
                shear_depth: se.e,
                shear_governs: se.governs,
                shear_sliding: sh.sliding,
                shear_energy,
                centroid: e.centroid,
                max_sinkage: e.max_sinkage,
                sliding: br.sliding,
            };
        }
    }

    fn imprint(&self, states: &[BodyState<f64>], snow: &mut Snow) {
        if snow.terrain.is_none() {
            return;
        }
        for rm in self.removals.iter().flatten() {
            self.remove_station(rm, snow);
        }
        for k in 0..self.stations.len() {
            if self.reports[k].load > 0.0 {
                self.imprint_station(k, states, snow);
            }
        }
    }
}
