//! Ski–snow contact: one force term per contact station.
//!
//! A station stands for a slab of ski of length `tributary` along its x
//! axis with the cross-section [`Section`]. Under the vertical column model
//! (docs/decisions/0002-snow-contact.md) the snow takes work ψ(δ, δ_p) per
//! unit horizontal area to push a column from its plastic sinkage δ_p to
//! sinkage δ (stored elastically below the virgin curve, dissipated on it).
//! With memory frozen during a step, the station's contact work is
//!
//!   E = ds · Σ_lower faces ∫ ψ(δ(q), δ_p(q)) · a dℓ,   δ = z₀(q) − q_z,
//!
//! over the lower chain of the section (faces whose outward normal n points
//! down), a = −n_z the face's horizontal footprint per unit area (midpoint
//! rule along the ski). The contact force is its exact gradient. With
//! g = (−∂z₀/∂x, −∂z₀/∂y, 1), G = ∇δ_p and r = q − p:
//!
//!   F = ds Σ ∫ (p·g − ψ_p·G) a dℓ,
//!   M = ds Σ ∫ [ r × (p·g − ψ_p·G) a + ψ·(n × ẑ) ] dℓ,
//!
//! where p = ∂ψ/∂δ and ψ_p = ∂ψ/∂δ_p ≤ 0. So on undisturbed snow a column
//! pushes straight up the terrain normal; sideways support comes only from
//! the snow's memory (−ψ_p·G pushes toward deeper plastic sinkage: a ski is
//! held by the walls of the groove it has cut) and from the terrain's slope.
//! Being an exact gradient, the force is conservative while the snow is
//! elastic for every motion of the slab, and the only dissipation is
//! compaction recorded in memory. What the column model lacks is lateral
//! shear failure of the snow (snow breaking out sideways instead of
//! compacting): flagged in decision 0002, not patched here.
//!
//! Integration along each face is exact-piecewise: breakpoints at memory
//! grid crossings (δ_p is one plane between them), at contact onset
//! (δ = δ_p), at the elastic→virgin crossing, and every `max_piece`; 3-point
//! Gauss on each piece. The force density is continuous at contact onset
//! and at the crossing, so those breakpoints are found in f64 and held
//! fixed under differentiation. It jumps at grid crossings (∇δ_p is
//! piecewise constant), so those move with the face: the groove wall's
//! stiffness is exactly that motion.
//!
//! Friction is an elastoplastic bristle per station (true static friction):
//! tangential displacement z of the snow-side anchor relative to the ski,
//! force −(N/z_ref)·z with |z| ≤ μ·z_ref, μ = μ_s while stuck, μ_k while
//! sliding. N is the snow force's component along each face's inward normal,
//! integrated; it acts at the centroid of that pressure in the plane normal
//! to the resultant contact force.
//!
//! Station forces reach the two nodes through the transpose of the station
//! map's Jacobian J (6×12, by dual numbers at the current configuration):
//! exact virtual work. The friction velocity uses the same J, so friction
//! power is exactly −F·v_slip ≤ 0. The Jacobian of J itself (geometric
//! stiffness of the map) is left out of the Newton matrix: measured at
//! ~1e-5 of the contact stiffness (tests/contact.rs). Residuals are exact.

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

/// What a station did in the last committed step (diagnostics, viewers).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StationReport {
    /// Normal load N = ∫p dA (N).
    pub load: f64,
    /// Total contact force on the ski (N).
    pub force: Vec3,
    /// Friction part of `force` (N).
    pub friction: Vec3,
    /// Pressure centroid (world).
    pub centroid: Vec3,
    /// Largest sinkage δ below the undisturbed surface (m).
    pub max_sinkage: f64,
    pub sliding: bool,
}

pub struct SkiContact {
    name: String,
    nodes: Vec<BodyId>,
    stations: Vec<Station>,
    sections: Vec<Section>,
    pub settings: ContactSettings,
    bristles: Vec<Bristle>,
    reports: Vec<StationReport>,
    /// Station position at the last commit, and at the one before: the
    /// imprint sweeps the section between them (facets, decision 0003).
    last_commit: Vec<Option<Vec3>>,
    sweep_from: Vec<Option<Vec3>>,
}

/// Longest station travel between commits treated as one continuous sweep
/// (m); anything longer is a reset and is not swept.
const MAX_SWEEP: f64 = 0.05;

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

/// Contact forces of one station over any [`Real`].
struct Eval<T: Real> {
    /// Force and moment about the station point (snow + friction).
    f: Vec3<T>,
    m: Vec3<T>,
    load: T,
    friction: Vec3<T>,
    centroid: Vec3<T>,
    /// Bristle displacement before the friction limit is applied.
    z_trial: Vec3<T>,
    max_sinkage: f64,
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
            reports: vec![StationReport::default(); n],
            last_commit: vec![None; n],
            sweep_from: vec![None; n],
        }
    }

    pub fn reports(&self) -> &[StationReport] {
        &self.reports
    }
    pub fn bristles(&self) -> &[Bristle] {
        &self.bristles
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

    fn plan(&self, k: usize, snow: &Snow, p: Vec3, r: &Mat3) -> Option<Plan> {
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
        let mut pieces = Vec::new();
        let mut ts = Vec::new();
        let mut cuts = Vec::new();
        for j in (0..n).filter(|&j| lower[j]) {
            let (a, b) = (verts[j], verts[(j + 1) % n]);
            let d = b - a;
            let len = d.norm();
            let at = |s: f64| a + d * s;
            mem.breakpoints(a.x, a.y, b.x, b.y, &mut ts);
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
                let qm = at(0.5 * (s0 + s1));
                let (xr, yr) = (qm.x, qm.y);
                let g1 = |s: f64| {
                    let q = at(s);
                    depth(q) - mem.eval_in(q.x, q.y, xr, yr)
                };
                // Elastic → virgin boundary δ = δ*(δ_p). (Not k_e(δ−δ_p) − p_v(δ):
                // on virgin snow that is identically zero along the elastic
                // ramp, hiding the kink at the crush onset δ_e.)
                let g2 = |s: f64| {
                    let q = at(s);
                    depth(q) - pack.crossing(mem.eval_in(q.x, q.y, xr, yr).max(0.0))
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
                    let dl = depth(q);
                    if pack.pressure(dl, mem.eval_in(q.x, q.y, q.x, q.y)) > 0.0 {
                        pieces.push(Piece { face: j, s0: v[0], s1: v[1] });
                    }
                }
            }
        }
        Some(Plan { pieces })
    }

    /// Contact forces of station `k` given its nodes' states, its plan and
    /// its Jacobian (all at the same configuration).
    #[allow(clippy::too_many_arguments)]
    fn evaluate<T: Real>(&self, k: usize, snow: &Snow, plan: &Plan, jac: &[[f64; 12]; 6], h: f64, a: &BodyState<T>, b: &BodyState<T>) -> Eval<T> {
        let st = &self.stations[k];
        let sec = &self.sections[k];
        let n = sec.len();
        let (p, r) = st.pose(a, b);
        let ds = st.tributary;
        let pack = &snow.pack;
        let mem = &snow.memory;
        let vert = |j: usize| p + r.mul_vec(Vec3::new(T::zero(), T::cst(sec.verts[j][0]), T::cst(sec.verts[j][1])));
        let mut f = Vec3::<T>::zero();
        let mut m = Vec3::<T>::zero();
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
            let (s0, s1) = (param(&pc.s0, va, vb), param(&pc.s1, va, vb));
            for (xi, wg) in GAUSS3 {
                let s = s0 + (s1 - s0) * (0.5 * (1.0 + xi));
                let q = va + (vb - va) * s;
                let qv = q.val();
                let dl = snow.terrain.height(q.x, q.y) - q.z;
                let dp = mem.eval_in(q.x, q.y, qv.x, qv.y);
                let pr = pack.pressure(dl, dp);
                let psi = pack.energy(dl, dp);
                let psi_p = pack.energy_dp(dl, dp);
                let (tx, ty) = snow.terrain.gradient(q.x, q.y);
                let (gx, gy) = mem.gradient_at(qv.x, qv.y);
                max_sinkage = max_sinkage.max(dl.val());
                let w = (s1 - s0) * (ds * len * 0.5 * wg);
                // (p·g − ψ_p·G)·a·w
                let phi = Vec3::new(-pr * tx - psi_p * gx, -pr * ty - psi_p * gy, pr) * (foot * w);
                f += phi;
                m += (q - p).cross(phi) + nxz * (psi * w);
                // Face-normal pressure for friction: −n·φ, where it pushes.
                let pn = -nrm.dot(phi);
                if pn.val() > 0.0 {
                    load += pn;
                    first += q * pn;
                }
            }
            // Ends on memory lines move with the face. Where δ_p jumps across
            // such a line (the border of a detailed memory cell), moving it
            // changes the work by ψ there: −∂/∂x of ∫ψ over a moving range.
            // Where δ_p is continuous the two pieces' terms cancel.
            let qm = (va + (vb - va) * ((s0 + s1) * 0.5)).val();
            for (end, s, sgn) in [(&pc.s0, s0, -1.0), (&pc.s1, s1, 1.0)] {
                let Some(l) = end.line else { continue };
                let q = va + (vb - va) * s;
                let dl = snow.terrain.height(q.x, q.y) - q.z;
                let dp = mem.eval_in(q.x, q.y, qm.x, qm.y);
                let psi = pack.energy(dl, dp);
                let dn = (vb.x - va.x) * l.a + (vb.y - va.y) * l.b;
                let k = psi * foot * (ds * len * sgn) / dn;
                let fj = Vec3::new(k * l.a, k * l.b, T::zero());
                f += fj;
                m += (q - p).cross(fj);
            }
        }
        // Friction.
        let mut friction = Vec3::<T>::zero();
        let mut centroid = p;
        let mut z_trial = Vec3::<T>::zero();
        if load.val() > 0.0 {
            centroid = first * (T::cst(1.0) / load);
            let nb = if f.val().norm() > 0.0 { f.normalized() } else { r.col(2) };
            let u = [a.v, a.w, b.v, b.w];
            let row = |i: usize| {
                let mut acc = T::zero();
                for (c, uc) in u.iter().enumerate() {
                    acc += uc.x * jac[i][3 * c] + uc.y * jac[i][3 * c + 1] + uc.z * jac[i][3 * c + 2];
                }
                acc
            };
            let vs = Vec3::new(row(0), row(1), row(2));
            let ws = Vec3::new(row(3), row(4), row(5));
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
            f += friction;
            m += (centroid - p).cross(friction);
        }
        Eval { f, m, load, friction, centroid, z_trial, max_sinkage }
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
        let Some(plan) = self.plan(i, ctx.snow, p, &r) else { return };
        let jac = station_jacobian(st, &av, &bv);
        let e = self.evaluate(i, ctx.snow, &plan, &jac, ctx.h, &s[0], &s[1]);
        Self::to_nodes(&jac, e.f, e.m, out);
    }

    fn node_states(&self, k: usize, states: &[BodyState<f64>]) -> (BodyState<f64>, BodyState<f64>) {
        let st = &self.stations[k];
        (states[self.nodes[st.node]], states[self.nodes[st.node + 1]])
    }

    /// Contact work E of station `k` (memory frozen): the potential whose
    /// negative gradient is the station's snow force. For checks.
    pub fn station_work(&self, k: usize, snow: &Snow, states: &[BodyState<f64>]) -> f64 {
        let (a, b) = self.node_states(k, states);
        let st = &self.stations[k];
        let sec = &self.sections[k];
        let n = sec.len();
        let (p, r) = st.pose(&a, &b);
        let Some(plan) = self.plan(k, snow, p, &r) else { return 0.0 };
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
                let dl = snow.terrain.height(q.x, q.y) - q.z;
                let dp = snow.memory.at(q.x, q.y);
                e += snow.pack.energy(dl, dp) * nz.abs() * st.tributary * len * (s1 - s0) * 0.5 * wg;
            }
        }
        e
    }

    /// Station force and moment (about the station point) without friction,
    /// as computed by the force law, and the friction load N (face-normal
    /// pressure, integrated), for checks and benches.
    pub fn station_wrench(&self, k: usize, snow: &Snow, states: &[BodyState<f64>]) -> (Vec3, Vec3, Vec3, f64) {
        let (a, b) = self.node_states(k, states);
        let st = &self.stations[k];
        let (p, r) = st.pose(&a, &b);
        let Some(plan) = self.plan(k, snow, p, &r) else { return (p, Vec3::ZERO, Vec3::ZERO, 0.0) };
        let jac = station_jacobian(st, &a, &b);
        let e = self.evaluate(k, snow, &plan, &jac, 0.0, &a, &b);
        (p, e.f - e.friction, e.m - (e.centroid - p).cross(e.friction), e.load)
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
                let dl = snow.terrain.height(x, y) - zw;
                if dl > 0.0 {
                    marks.push((gi, gj, snow.pack.plastic_after(dl)));
                }
            }
        }
        let facets = Self::facet_imprint(sec, self.sweep_from[k], p, &r, half, snow);
        for (gi, gj, v) in marks {
            snow.memory.raise(gi, gj, v);
        }
        for ((ci, cj), planes) in facets {
            snow.memory.add_facet(ci, cj, planes);
        }
    }

    /// Facets (decision 0003). The station's section, extruded along the ski
    /// over its slab, swept in a straight line from its position at the
    /// previous commit (when there is one): for a convex section the swept
    /// underside is the lower convex hull of the two positions' vertices, so
    /// its imprint stays one concave min-of-planes (rotation between commits
    /// is ignored in the sweep). Cells where that imprint kinks below the
    /// surface (a hull vertex: an edge, a bevel line) or meets it (the front
    /// where the base leaves the snow) are made detailed here, before the
    /// commit raises the nodes. Returned: the facet for every detailed cell
    /// under the sweep, to add after the raise.
    ///
    /// δ_p = plastic_after(δ) = a·(δ − δ_e) past the crush onset δ_e, with a
    /// constant for a linear post-crush law (exact: an affine map keeps the
    /// min-of-planes form); otherwise a is the secant from δ_e to the
    /// deepest point sampled (approximation). Terrain is taken as its tangent plane over a
    /// cell.
    #[allow(clippy::type_complexity)]
    fn facet_imprint(sec: &Section, from: Option<Vec3>, p: Vec3, r: &Mat3, half: f64, snow: &mut Snow) -> Vec<((i64, i64), Vec<[f64; 3]>)> {
        let xa = r.col(0);
        let al = (xa.x * xa.x + xa.y * xa.y).sqrt();
        if al < 1e-9 {
            return Vec::new();
        }
        // u across the ski, w along it (horizontal), and the rise per metre
        // of w along the extrusion.
        let across = |q: Vec3| (-xa.y * q.x + xa.x * q.y) / al;
        let along = |q: Vec3| (xa.x * q.x + xa.y * q.y) / al;
        let rise = xa.z / al;
        let w0 = along(p);
        let to_ref = |q: Vec3| q + xa * ((w0 - along(q)) / al);
        let mut pts: Vec<(f64, f64, Vec3)> = Vec::new();
        let shifts: &[Vec3] = match from {
            Some(q) if (q - p).norm() <= MAX_SWEEP => &[Vec3::zero(), q - p],
            _ => &[Vec3::zero()],
        };
        for &dv in shifts {
            for v in &sec.verts {
                let q = to_ref(Self::world_vert(p, r, *v) + dv);
                pts.push((across(q), q.z, q));
            }
        }
        // Lower convex hull in (u, z) on the line w = w0.
        pts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut hull: Vec<(f64, f64, Vec3)> = Vec::new();
        for pt in pts {
            while hull.len() >= 2 {
                let (o, a) = (hull[hull.len() - 2], hull[hull.len() - 1]);
                if (a.0 - o.0) * (pt.1 - o.1) - (a.1 - o.1) * (pt.0 - o.0) <= 0.0 {
                    hull.pop();
                } else {
                    break;
                }
            }
            hull.push(pt);
        }
        // Each hull edge as a height plane z = c₀ + c_x·x + c_y·y, with its
        // span across the ski.
        let mut fp: Vec<(f64, f64, [f64; 3])> = Vec::new();
        for e in hull.windows(2) {
            let du = e[1].0 - e[0].0;
            if du < 1e-12 {
                continue;
            }
            let s = (e[1].1 - e[0].1) / du;
            // z = z_a + s·(u − u_a) + rise·(w − w0)
            let (cx, cy) = (-s * xa.y / al + rise * xa.x / al, s * xa.x / al + rise * xa.y / al);
            fp.push((e[0].0, e[1].0, [e[0].1 - s * e[0].0 - rise * w0, cx, cy]));
        }
        if fp.is_empty() {
            return Vec::new();
        }
        let terrain = &snow.terrain;
        let depth = |x: f64, y: f64| terrain.height(x, y) - fp.iter().map(|f| f.2[0] + f.2[1] * x + f.2[2] * y).fold(f64::NEG_INFINITY, f64::max);
        // Lines along the ski that trigger detail: interior hull vertices
        // below the surface, and crossings of the surface between vertices.
        let mut lines: Vec<Vec3> = Vec::new();
        let dz: Vec<f64> = hull.iter().map(|h| terrain.height(h.2.x, h.2.y) - h.2.z).collect();
        for k in 0..hull.len() {
            if k > 0 && k + 1 < hull.len() && dz[k] > 0.0 {
                lines.push(hull[k].2);
            }
            if k + 1 < hull.len() && (dz[k] > 0.0) != (dz[k + 1] > 0.0) {
                let t = dz[k] / (dz[k] - dz[k + 1]);
                lines.push(hull[k].2 + (hull[k + 1].2 - hull[k].2) * t);
            }
        }
        let c = snow.memory.cell();
        let cell_of = |q: Vec3| ((q.x / c).floor() as i64, (q.y / c).floor() as i64);
        let steps = ((2.0 * half / (0.125 * c)).ceil() as usize).max(1);
        let mut cells = std::collections::BTreeSet::new();
        for &q0 in &lines {
            for i in 0..=steps {
                cells.insert(cell_of(q0 + xa * (-half + 2.0 * half * i as f64 / steps as f64)));
            }
        }
        for &(ci, cj) in &cells {
            snow.memory.make_detailed(ci, cj);
        }
        // Every detailed cell under the sweep receives the facet.
        let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for h in &hull {
            for q in [h.2 + xa * half, h.2 - xa * half] {
                (x0, x1, y0, y1) = (x0.min(q.x), x1.max(q.x), y0.min(q.y), y1.max(q.y));
            }
        }
        cells.extend(snow.memory.detailed_cells_in(x0, y0, x1, y1));
        let mut out = Vec::new();
        for (ci, cj) in cells {
            let (xc, yc) = ((ci as f64 + 0.5) * c, (cj as f64 + 0.5) * c);
            let corners = [(-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5), (0.5, 0.5)].map(|(dx, dy)| (xc + dx * c, yc + dy * c));
            // Deepest point in the cell: a corner or where a line crosses it.
            let mut dl = corners.iter().map(|&(x, y)| depth(x, y)).fold(f64::NEG_INFINITY, f64::max);
            for &q0 in &lines {
                for i in 0..=steps {
                    let q = q0 + xa * (-half + 2.0 * half * i as f64 / steps as f64);
                    if cell_of(q) == (ci, cj) {
                        dl = dl.max(depth(q.x, q.y));
                    }
                }
            }
            let de = snow.pack.elastic_limit();
            if dl <= de {
                continue;
            }
            let scale = snow.pack.plastic_after(dl) / (dl - de);
            let h0 = terrain.height(xc, yc);
            let (tx, ty) = terrain.gradient(xc, yc);
            let us = corners.map(|(x, y)| across(Vec3::new(x, y, 0.0)));
            let (u0, u1) = us.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &u| (lo.min(u), hi.max(u)));
            let planes: Vec<[f64; 3]> = fp
                .iter()
                .filter(|(lo, hi, _)| *hi >= u0 && *lo <= u1)
                .map(|(_, _, z)| [scale * (h0 - tx * xc - ty * yc - z[0] - de), scale * (tx - z[1]), scale * (ty - z[2])])
                .collect();
            out.push(((ci, cj), planes));
        }
        out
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

    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        let pack = &ctx.snow.pack;
        for k in 0..self.stations.len() {
            let (a, b) = self.node_states(k, states);
            let st = &self.stations[k];
            let (p, r) = st.pose(&a, &b);
            self.sweep_from[k] = self.last_commit[k];
            self.last_commit[k] = Some(p);
            let Some(plan) = self.plan(k, ctx.snow, p, &r) else {
                self.bristles[k] = Bristle::default();
                self.reports[k] = StationReport { centroid: p, ..Default::default() };
                continue;
            };
            let jac = station_jacobian(st, &a, &b);
            let e = self.evaluate(k, ctx.snow, &plan, &jac, ctx.h, &a, &b);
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
            self.reports[k] = StationReport { load: e.load, force: e.f, friction: e.friction, centroid: e.centroid, max_sinkage: e.max_sinkage, sliding: br.sliding };
        }
    }

    fn imprint(&self, states: &[BodyState<f64>], snow: &mut Snow) {
        if snow.terrain.is_none() {
            return;
        }
        for k in 0..self.stations.len() {
            if self.reports[k].load > 0.0 {
                self.imprint_station(k, states, snow);
            }
        }
    }
}
