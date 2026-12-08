//! Ski–snow contact on snow columns (decision 0010).
//!
//! The same physics as [`super::contact`] (decision 0002's vertical column
//! law, Mössner's H_V, the crush front, Tada's crushing friction, the
//! bristle), discretized the other way round: instead of integrating the
//! column work along the ski's faces against a memory field, the work is
//! summed over the snow's own columns ([`crate::snow::Columns`]), each of
//! area c² with one plastic sinkage δ_p:
//!
//!   Π = c² Σ_columns ψ(δ_i, δ_p,i),   δ_i = z₀(x_i, y_i) − z_ski(x_i, y_i),
//!
//! where z_ski is the underside of the ski over the column's centre. The
//! columns do not move with the ski, so the force is −∂Π/∂pose through the
//! ski's surface alone: a column pushes on the ski's underside along its
//! normal (−n/|n_z| per unit plan area). The memory enters only through
//! δ_p values, never through their gradient, so its resolution costs
//! accuracy but not smoothness.
//!
//! **Surface.** The ski's underside is continuous: cross-sections ("rings",
//! the station map evaluated at any chord coordinate) every
//! `ring_spacing` within each rod element, ruled between rings into
//! triangles. Rings at an element's ends are its nodes' own, so neighbouring
//! elements meet. One force term per element (its two nodes).
//!
//! **Step sweep.** Within a step, a column the ski's lower creases (section
//! vertices) passed over has been crushed to the deepest point of the
//! swept surface b, though the ski may since have moved on (decision 0003
//! (c): without this the trailing face re-crushes the swept strip, ≈
//! dy·tan Ψ/e per step). Per column, the incremental potential with the
//! plastic state as internal variable, min over F ≥ max(δ_p, F(b)) of
//! D(δ_p → F) + ψ(δ, F), gives for b > δ (else plain ψ(δ, δ_p)):
//!
//!   ∂Π/∂δ = max(0, p_v(b) − k_e(b − δ)),   ∂Π/∂b = F'(b)·min(p_v(b), k_e(b − δ)),
//!
//! with F(b) = b − p_v(b)/k_e. Both are continuous at b = δ, so Π is C¹
//! whatever the sweep's geometry does. The swept surface of each crease
//! segment is the bilinear patch between its positions at the last commit
//! and now (rotation within a step ignored).
//!
//! **Friction.** One bristle per element at the centroid of face-normal
//! pressure, as in [`super::contact`]; crushing friction μ_c per face.

use super::contact::{Bristle, MAX_SWEEP, StationReport, crush_weight, slope_gate, station_jacobian};
use super::model::{SkiModel, Station};
use super::section::Section;
use crate::body::{BodyId, BodyState, Wrench};
use crate::math::{Real, Vec3};
use crate::snow::{Snow, Snowpack};
use crate::system::{EvalCtx, ForceSystem, TermBodies};
use crate::snow::columns::FixedMap;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColumnSettings {
    /// Longest spacing of the rings within an element (m).
    pub ring_spacing: f64,
    /// Count the floor swept since the last commit (see module doc).
    pub step_sweep: bool,
}

impl Default for ColumnSettings {
    fn default() -> Self {
        Self { ring_spacing: 0.01, step_sweep: true }
    }
}

#[derive(Clone, Debug)]
struct Elem {
    node: usize,
    rings: std::ops::Range<usize>,
}

/// What a commit-time evaluation leaves behind.
#[derive(Default)]
struct Collect {
    raises: Vec<(i64, i64, f64)>,
    max_sinkage: f64,
    columns: usize,
    /// Snow force by section face (diagnostics).
    face: Vec<Vec3>,
}

struct ElemEval<T: Real> {
    out: [Wrench<T>; 2],
    /// Snow force (no friction) on the element, and per ring.
    force: Vec3<T>,
    ring_force: Vec<Vec3<f64>>,
    load: T,
    centroid: Vec3<T>,
    z_trial: Vec3<T>,
    friction: Vec3<T>,
}

/// Sweep candidate of one column: the deepest swept point and where it is.
struct Cand {
    b: f64,
    ring: usize,
    vert: usize,
    sigma: f64,
    tau: f64,
    done: bool,
}

pub struct ColumnContact {
    name: String,
    nodes: Vec<BodyId>,
    rings: Vec<Station>,
    sections: Vec<Section>,
    elems: Vec<Elem>,
    pub settings: ColumnSettings,
    bristles: Vec<Bristle>,
    reports: Vec<StationReport>,
    /// Per ring: section vertices (world) and ring point at the last commit.
    start: Vec<Option<Vec<Vec3>>>,
    ring_last: Vec<Option<Vec3>>,
    pending: Vec<(i64, i64, f64)>,
    t: f64,
    /// Columns in contact at the last commit.
    pub last_columns: usize,
}

fn cross2(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    ax * by - ay * bx
}

/// Is plan point (x, y) inside the clockwise triangle `q`, by edge
/// functions computed in a canonical vertex order, so that a point on an
/// edge two triangles share is inside exactly one of them.
fn inside_cw(q: &[[f64; 2]; 3], x: f64, y: f64) -> bool {
    for k in 0..3 {
        let (p, r) = (q[k], q[(k + 1) % 3]);
        let fwd = (p[0], p[1]) < (r[0], r[1]);
        let (a, b) = if fwd { (p, r) } else { (r, p) };
        let e = cross2(b[0] - a[0], b[1] - a[1], x - a[0], y - a[1]);
        let e = if fwd { e } else { -e };
        if e > 0.0 || (e == 0.0 && !fwd) {
            return false;
        }
    }
    true
}

/// Invert the bilinear plan map of a patch with corners (σ, τ) = (0,0) a,
/// (1,0) b, (0,1) c, (1,1) d at plan point (x, y), by Newton from the
/// centre. `None` when it does not converge inside the unit square.
fn invert_bilinear(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2], x: f64, y: f64) -> Option<(f64, f64)> {
    let (mut s, mut t) = (0.5, 0.5);
    for _ in 0..12 {
        let px = (1.0 - s) * (1.0 - t) * a[0] + s * (1.0 - t) * b[0] + (1.0 - s) * t * c[0] + s * t * d[0] - x;
        let py = (1.0 - s) * (1.0 - t) * a[1] + s * (1.0 - t) * b[1] + (1.0 - s) * t * c[1] + s * t * d[1] - y;
        let (sx, sy) = ((1.0 - t) * (b[0] - a[0]) + t * (d[0] - c[0]), (1.0 - t) * (b[1] - a[1]) + t * (d[1] - c[1]));
        let (tx, ty) = ((1.0 - s) * (c[0] - a[0]) + s * (d[0] - b[0]), (1.0 - s) * (c[1] - a[1]) + s * (d[1] - b[1]));
        let det = sx * ty - sy * tx;
        if det.abs() < 1e-30 {
            return None;
        }
        let ds = (px * ty - py * tx) / det;
        let dt = (sx * py - sy * px) / det;
        s -= ds;
        t -= dt;
        if ds.abs() < 1e-13 && dt.abs() < 1e-13 {
            break;
        }
    }
    let eps = 1e-12;
    (s >= -eps && s <= 1.0 + eps && t >= -eps && t <= 1.0 + eps).then_some((s.clamp(0.0, 1.0), t.clamp(0.0, 1.0)))
}

/// F(b) = b − p_v(b)/k_e and its slope (f64).
fn plastic(pack: &Snowpack, b: f64) -> (f64, f64) {
    let (f, slope) = pack.plastic_raw(b);
    (f.max(0.0), if f > 0.0 { slope } else { 0.0 })
}

impl ColumnContact {
    pub fn new(model: &SkiModel, settings: ColumnSettings) -> Self {
        let tune = model.profile.d.edge;
        let l = model.profile.length();
        let margin = 0.5 * model.disc.station_spacing;
        let (lo, hi) = (margin, l - margin);
        let (mut rings, mut sections, mut elems) = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..model.node_s.len() - 1 {
            let (sa, sb) = (model.node_s[i].max(lo), model.node_s[i + 1].min(hi));
            if sb <= sa {
                continue;
            }
            let n = ((sb - sa) / settings.ring_spacing).ceil().max(1.0) as usize;
            let first = rings.len();
            for k in 0..=n {
                let s = if k == n { sb } else { sa + (sb - sa) * k as f64 / n as f64 };
                let st = model.station_at(i, s, (sb - sa) / n as f64);
                sections.push(Section::new(st.half_width, st.thickness, &tune));
                rings.push(st);
            }
            elems.push(Elem { node: i, rings: first..rings.len() });
        }
        let nr = rings.len();
        let ne = elems.len();
        Self {
            name: format!("{} column contact", model.profile.d.name),
            nodes: model.bodies.clone(),
            rings,
            sections,
            elems,
            settings,
            bristles: vec![Bristle::default(); ne],
            reports: vec![StationReport::default(); nr],
            start: vec![None; nr],
            ring_last: vec![None; nr],
            pending: Vec::new(),
            t: 0.0,
            last_columns: 0,
        }
    }

    /// The rings (cross-sections the surface is built from), as stations.
    pub fn stations(&self) -> &[Station] {
        &self.rings
    }
    pub fn sections(&self) -> &[Section] {
        &self.sections
    }
    /// Per ring: load is the magnitude of the snow force on its vertices.
    pub fn reports(&self) -> &[StationReport] {
        &self.reports
    }
    pub fn bristles(&self) -> &[Bristle] {
        &self.bristles
    }
    /// Forget the last commit (after a teleport or kick).
    pub fn reset_history(&mut self) {
        self.start.iter_mut().for_each(|s| *s = None);
        self.ring_last.iter_mut().for_each(|s| *s = None);
    }

    fn elem_states(&self, e: usize, states: &[BodyState<f64>]) -> (BodyState<f64>, BodyState<f64>) {
        let n = self.elems[e].node;
        (states[self.nodes[n]], states[self.nodes[n + 1]])
    }

    /// Snow force on the whole ski without friction, and the friction load
    /// N, at `states` (for prescribed-motion benches).
    pub fn snow_force(&self, snow: &Snow, states: &[BodyState<f64>]) -> (Vec3, f64) {
        let (mut f, mut n) = (Vec3::ZERO, 0.0);
        for e in 0..self.elems.len() {
            let (a, b) = self.elem_states(e, states);
            let ev = self.eval(e, snow, &a, &b, 0.0, None);
            f += ev.force;
            n += ev.load;
        }
        (f, n)
    }

    /// Snow force by section face (diagnostics; no sweep-only columns).
    pub fn face_forces(&self, snow: &Snow, states: &[BodyState<f64>]) -> Vec<Vec3> {
        let mut col = Collect::default();
        for e in 0..self.elems.len() {
            let (a, b) = self.elem_states(e, states);
            self.eval(e, snow, &a, &b, 0.0, Some(&mut col));
        }
        col.face
    }

    #[allow(clippy::too_many_arguments)]
    fn eval<T: Real>(&self, e: usize, snow: &Snow, a: &BodyState<T>, b: &BodyState<T>, h: f64, mut collect: Option<&mut Collect>) -> ElemEval<T> {
        let el = &self.elems[e];
        let pack = &snow.pack;
        let cols = &snow.columns;
        let c = cols.cell();
        let c2 = c * c;
        let (av, bv) = (a.val(), b.val());
        let nr = el.rings.len();
        let nv = self.sections[el.rings.start].len();
        // Ring poses and vertices.
        let mut ps = Vec::with_capacity(nr);
        let mut verts: Vec<Vec3<T>> = Vec::with_capacity(nr * nv);
        let mut jacs = Vec::with_capacity(nr);
        let mut lower: Vec<bool> = Vec::with_capacity(nr * nv);
        let mut rvs = Vec::with_capacity(nr);
        for ri in el.rings.clone() {
            let st = &self.rings[ri];
            let (p, r) = st.pose(a, b);
            let rv = r.val();
            let sec = &self.sections[ri];
            for (v, n) in sec.verts.iter().zip(&sec.normals) {
                verts.push(p + r.mul_vec(Vec3::new(T::zero(), T::cst(v[0]), T::cst(v[1]))));
                lower.push(rv.m[2][1] * n[0] + rv.m[2][2] * n[1] < 0.0);
            }
            ps.push(p);
            rvs.push(rv);
            jacs.push(station_jacobian(st, &av, &bv));
        }
        let vv: Vec<Vec3> = verts.iter().map(|q| q.val()).collect();
        let vi = |r: usize, k: usize| r * nv + k;
        let mut fv: Vec<Vec3<T>> = vec![Vec3::zero(); nr * nv];
        let z0 = |x: f64, y: f64| snow.terrain.height(x, y);
        let affine = matches!(&snow.terrain, crate::snow::Terrain::Slope { waves, .. } if waves.is_empty());
        let slack = snow.terrain.curvature_bound();
        let mut reader = cols.reader();

        // Sweep candidates.
        let swept = self.settings.step_sweep && el.rings.clone().all(|ri| self.start[ri].is_some());
        let mut cands: FixedMap<(i64, i64), Cand> = FixedMap::default();
        if swept {
            for j in 0..nr - 1 {
                let (s0, s1) = (self.start[el.rings.start + j].as_ref().unwrap(), self.start[el.rings.start + j + 1].as_ref().unwrap());
                for k in 0..nv {
                    if !(lower[vi(j, k)] || lower[vi(j, (k + nv - 1) % nv)]) {
                        continue;
                    }
                    let (a0, b0, a1, b1) = (s0[k], s1[k], vv[vi(j, k)], vv[vi(j + 1, k)]);
                    if (a1 - a0).norm() > MAX_SWEEP || (b1 - b0).norm() > MAX_SWEEP {
                        continue;
                    }
                    let corners = [a0, b0, a1, b1];
                    if corners.iter().all(|q| z0(q.x, q.y) - q.z + slack * 1e-2 <= pack.elastic_limit()) {
                        continue;
                    }
                    let (xlo, xhi) = corners.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, hh), q| (l.min(q.x), hh.max(q.x)));
                    let (ylo, yhi) = corners.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, hh), q| (l.min(q.y), hh.max(q.y)));
                    let (i0, i1) = cols.range(xlo, xhi);
                    let (j0, j1) = cols.range(ylo, yhi);
                    let pl = |q: Vec3| [q.x, q.y];
                    for jj in j0..=j1 {
                        for ii in i0..=i1 {
                            let (x, y) = cols.centre(ii, jj);
                            let Some((s, t)) = invert_bilinear(pl(a0), pl(b0), pl(a1), pl(b1), x, y) else { continue };
                            let z = (1.0 - s) * (1.0 - t) * a0.z + s * (1.0 - t) * b0.z + (1.0 - s) * t * a1.z + s * t * b1.z;
                            let bd = z0(x, y) - z;
                            let (fb, _) = plastic(pack, bd);
                            if fb <= reader.get(ii, jj) {
                                continue;
                            }
                            let ent = cands.entry((ii, jj)).or_insert(Cand { b: f64::NEG_INFINITY, ring: j, vert: k, sigma: s, tau: t, done: false });
                            if bd > ent.b {
                                *ent = Cand { b: bd, ring: j, vert: k, sigma: s, tau: t, done: false };
                            }
                        }
                    }
                }
            }
        }
        // The swept depth b at column (x, y) of a candidate, in T, with its
        // force direction N/N_z and the weights of its two moving corners.
        let start = &self.start;
        let first_ring = el.rings.start;
        let patch = |cd: &Cand, x: f64, y: f64| -> (T, Vec3<T>, f64, f64) {
            let (j, k, s, t) = (cd.ring, cd.vert, cd.sigma, cd.tau);
            let a0 = Vec3::<T>::cst(start[first_ring + j].as_ref().unwrap()[k]);
            let b0 = Vec3::<T>::cst(start[first_ring + j + 1].as_ref().unwrap()[k]);
            let (a1, b1) = (verts[vi(j, k)], verts[vi(j + 1, k)]);
            let p = a0 * T::cst((1.0 - s) * (1.0 - t)) + b0 * T::cst(s * (1.0 - t)) + a1 * T::cst((1.0 - s) * t) + b1 * T::cst(s * t);
            let ps_ = (b0 - a0) * T::cst(1.0 - t) + (b1 - a1) * T::cst(t);
            let pt_ = (a1 - a0) * T::cst(1.0 - s) + (b1 - b0) * T::cst(s);
            let nn = ps_.cross(pt_);
            let dir = nn * (T::cst(1.0) / nn.z);
            // Height over (x, y), first-order exact: back along the tangent
            // plane from where the parameter point moved.
            let z = p.z + dir.x * (p.x - x) + dir.y * (p.y - y);
            (T::cst(z0(x, y)) - z, dir, (1.0 - s) * t, s * t)
        };

        let mut force = Vec3::<T>::zero();
        let mut load = T::zero();
        let mut first = Vec3::<T>::zero();
        let mut ncols = 0usize;
        let mut max_sink: f64 = 0.0;
        // Crushing friction: travel since the last commit.
        let travel = |r: usize| -> Option<Vec3<T>> { self.ring_last[first_ring + r].filter(|q0| (ps[r].val() - *q0).norm() <= MAX_SWEEP).map(|q0| ps[r] - Vec3::cst(q0)) };
        for j in 0..nr - 1 {
            let tr = match (travel(j), travel(j + 1)) {
                (Some(x), Some(y)) => Some((x + y) * T::cst(0.5)),
                _ => None,
            };
            for k in 0..nv {
                let k1 = (k + 1) % nv;
                let quad = [vi(j, k), vi(j, k1), vi(j + 1, k1), vi(j + 1, k)];
                // Outward normal of face k at ring j (for orientation).
                let sec = &self.sections[first_ring + j];
                let out = rvs[j].mul_vec(Vec3::new(0.0, sec.normals[k][0], sec.normals[k][1]));
                for tri in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] {
                    let mut t3 = tri;
                    let nval = (vv[t3[1]] - vv[t3[0]]).cross(vv[t3[2]] - vv[t3[0]]);
                    let nval = if nval.dot(out) < 0.0 {
                        t3.swap(1, 2);
                        -nval
                    } else {
                        nval
                    };
                    let nl = nval.norm();
                    if !(nval.z < -1e-9 * nl) {
                        continue;
                    }
                    let q = [vv[t3[0]], vv[t3[1]], vv[t3[2]]];
                    let d = q.map(|p| z0(p.x, p.y) - p.z);
                    let dmax = d.iter().fold(f64::NEG_INFINITY, |m, &x| m.max(x));
                    let span = (q[1] - q[0]).norm().max((q[2] - q[0]).norm());
                    if dmax + slack * span * span <= 0.0 {
                        continue;
                    }
                    // Plan bounds of the part below the undisturbed surface.
                    let (mut xlo, mut xhi, mut ylo, mut yhi) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                    let mut grow = |x: f64, y: f64| {
                        xlo = xlo.min(x);
                        xhi = xhi.max(x);
                        ylo = ylo.min(y);
                        yhi = yhi.max(y);
                    };
                    for m in 0..3 {
                        let n = (m + 1) % 3;
                        if !affine || d[m] >= 0.0 {
                            grow(q[m].x, q[m].y);
                        }
                        if affine && (d[m] > 0.0) != (d[n] > 0.0) {
                            let f = d[m] / (d[m] - d[n]);
                            grow(q[m].x + f * (q[n].x - q[m].x), q[m].y + f * (q[n].y - q[m].y));
                        }
                    }
                    let (i0, i1) = cols.range(xlo, xhi);
                    let (j0, j1) = cols.range(ylo, yhi);
                    if i0 > i1 || j0 > j1 {
                        continue;
                    }
                    // Plane and barycentric coefficients in T, about q0.
                    let (o_x, o_y) = (q[0].x, q[0].y);
                    let qt = [verts[t3[0]], verts[t3[1]], verts[t3[2]]];
                    let u: [(T, T); 3] = qt.map(|p| (p.x - o_x, p.y - o_y));
                    let nt = (qt[1] - qt[0]).cross(qt[2] - qt[0]);
                    let dir = nt * (T::cst(1.0) / nt.z);
                    // z = α + β x + γ y (x, y about q0).
                    let alpha = qt[0].z + dir.x * u[0].0 + dir.y * u[0].1;
                    let (beta, gamma) = (-dir.x, -dir.y);
                    let dd = (u[1].0 - u[0].0) * (u[2].1 - u[0].1) - (u[1].1 - u[0].1) * (u[2].0 - u[0].0);
                    let inv = T::cst(1.0) / dd;
                    let b1 = (u[2].1 - u[0].1) * inv;
                    let c1 = -(u[2].0 - u[0].0) * inv;
                    let a1 = -(u[0].0 * b1 + u[0].1 * c1);
                    let b2 = -(u[1].1 - u[0].1) * inv;
                    let c2_ = (u[1].0 - u[0].0) * inv;
                    let a2 = -(u[0].0 * b2 + u[0].1 * c2_);
                    let lam = [(T::cst(1.0) - a1 - a2, -b1 - b2, -c1 - c2_), (a1, b1, c1), (a2, b2, c2_)];
                    let plan = [[q[0].x, q[0].y], [q[1].x, q[1].y], [q[2].x, q[2].y]];
                    let (al, be, ga) = (alpha.val(), beta.val(), gamma.val());
                    // Crushing friction on this face.
                    let nhat = nt * (T::cst(1.0) / nt.norm());
                    let (mut kc, mut gate, mut c_hat) = (T::zero(), T::zero(), Vec3::<T>::zero());
                    if let Some(d3) = &tr {
                        let t_ = verts[vi(j + 1, k)] - verts[vi(j, k)];
                        let th = (t_.x.sq() + t_.y.sq()).sqrt();
                        if th.val() > 0.0 {
                            c_hat = Vec3::new(-t_.y / th, t_.x / th, T::zero());
                            let du = c_hat.dot(*d3);
                            kc = crush_weight(du) * (du.val().signum() * pack.mu_crush);
                            if kc.val() != 0.0 && -nhat.z.val() > 1e-9 {
                                gate = slope_gate((nhat.x * c_hat.x + nhat.y * c_hat.y) / (-nhat.z) * kc.val().signum());
                            }
                        }
                    }
                    let crush = gate.val() != 0.0;
                    let (mut s0, mut sx, mut sy) = (T::zero(), T::zero(), T::zero());
                    let (mut k0, mut kx, mut ky) = (T::zero(), T::zero(), T::zero());
                    for jj in j0..=j1 {
                        for ii in i0..=i1 {
                            let (x, y) = cols.centre(ii, jj);
                            if !inside_cw(&plan, x, y) {
                                continue;
                            }
                            let (xr, yr) = (x - o_x, y - o_y);
                            let zg = z0(x, y);
                            let dv = zg - (al + be * xr + ga * yr);
                            let m = reader.get(ii, jj);
                            let cand = if cands.is_empty() { None } else { cands.get_mut(&(ii, jj)) };
                            let dt_ = || T::cst(zg) - (alpha + beta * xr + gamma * yr);
                            let pd = match cand {
                                Some(cd) if cd.b > dv => {
                                    // Swept deeper than the face lies now:
                                    // reload elastically from F(b) (no
                                    // re-crush by a trailing face).
                                    cd.done = true;
                                    let (bt, _, _, _) = patch(cd, x, y);
                                    let delta = dt_();
                                    if let Some(col) = collect.as_deref_mut() {
                                        col.raises.push((ii, jj, plastic(pack, cd.b).0));
                                    }
                                    (pack.virgin(bt) - (bt - delta) * pack.ke).max_r(T::zero())
                                }
                                other => {
                                    if let Some(cd) = other {
                                        cd.done = true;
                                    }
                                    if dv <= m {
                                        continue;
                                    }
                                    let delta = dt_();
                                    let pr = pack.pressure(delta, T::cst(m));
                                    if crush && pr.val() > 0.0 {
                                        let band = pack.crossing(m) - m;
                                        let chi = if band <= 0.0 || dv >= m + band { T::cst(1.0) } else { (delta - m) / band };
                                        let w = chi * pr;
                                        k0 += w;
                                        kx += w * xr;
                                        ky += w * yr;
                                    }
                                    if let Some(col) = collect.as_deref_mut() {
                                        col.raises.push((ii, jj, plastic(pack, dv).0));
                                    }
                                    pr
                                }
                            };
                            ncols += 1;
                            max_sink = max_sink.max(dv);
                            s0 += pd;
                            sx += pd * xr;
                            sy += pd * yr;
                        }
                    }
                    if s0.val() == 0.0 && k0.val() == 0.0 {
                        continue;
                    }
                    let fdir = dir * T::cst(c2);
                    for (m, &(la, lb, lc)) in lam.iter().enumerate() {
                        let wsum = la * s0 + lb * sx + lc * sy;
                        let mut fk = fdir * wsum;
                        if crush {
                            fk = fk - c_hat * (kc * gate * (la * k0 + lb * kx + lc * ky) * c2);
                        }
                        if let Some(col) = collect.as_deref_mut() {
                            if col.face.len() < nv {
                                col.face.resize(nv, Vec3::ZERO);
                            }
                            col.face[k] += fk.val();
                        }
                        fv[t3[m]] += fk;
                    }
                    // Face-normal load and its first moment for the bristle.
                    let area = nt.norm() / (-nt.z) * c2;
                    let ln = s0 * area;
                    if ln.val() > 0.0 {
                        load += ln;
                        let zbar = alpha * s0 + beta * sx + gamma * sy;
                        first += Vec3::new(sx + s0 * o_x, sy + s0 * o_y, zbar) * area;
                    }
                }
            }
        }
        // Columns swept but no longer under a face in contact: memory only.
        if let Some(col) = collect.as_deref_mut() {
            for (&(ii, jj), cd) in cands.iter() {
                if !cd.done {
                    col.raises.push((ii, jj, plastic(pack, cd.b).0));
                }
            }
        }
        // To the nodes.
        let mut out = [Wrench::<T>::zero(), Wrench::<T>::zero()];
        let mut ring_force = Vec::with_capacity(nr);
        for r in 0..nr {
            let (mut f, mut m) = (Vec3::<T>::zero(), Vec3::<T>::zero());
            for k in 0..nv {
                let fk = fv[vi(r, k)];
                if fk.x.val() == 0.0 && fk.y.val() == 0.0 && fk.z.val() == 0.0 {
                    continue;
                }
                f += fk;
                m += (verts[vi(r, k)] - ps[r]).cross(fk);
            }
            ring_force.push(f.val());
            force += f;
            let w = [f.x, f.y, f.z, m.x, m.y, m.z];
            let jac = &jacs[r];
            for (node, o) in out.iter_mut().enumerate() {
                let g = |cc: usize| {
                    let mut acc = T::zero();
                    for (rr, wr) in w.iter().enumerate() {
                        acc += *wr * jac[rr][6 * node + cc];
                    }
                    acc
                };
                o.f += Vec3::new(g(0), g(1), g(2));
                o.t += Vec3::new(g(3), g(4), g(5));
            }
        }
        // Friction: one bristle per element, at the pressure centroid.
        let mut friction = Vec3::<T>::zero();
        let mut z_trial = Vec3::<T>::zero();
        let mut centroid = (a.x + b.x) * T::cst(0.5);
        if load.val() > 0.0 {
            centroid = first * (T::cst(1.0) / load);
            let nb = if force.val().norm() > 0.0 { force.normalized() } else { Vec3::new(T::zero(), T::zero(), T::cst(1.0)) };
            let (xa, xb) = (av.x, bv.x);
            let ab = xb - xa;
            let w = ((centroid.val() - xa).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0);
            let va = a.v + a.w.cross(centroid - a.x);
            let vb = b.v + b.w.cross(centroid - b.x);
            let vc = va * T::cst(1.0 - w) + vb * T::cst(w);
            let br = &self.bristles[e];
            let z0b = Vec3::<T>::cst(br.z);
            let tang = |v: Vec3<T>| v - nb * nb.dot(v);
            z_trial = tang(z0b) + tang(vc) * T::cst(h);
            let mu = if br.sliding { pack.mu_kinetic } else { pack.mu_static };
            let lim = mu * pack.z_ref;
            let zn = z_trial.norm();
            let z = if zn.val() > lim { z_trial * (T::cst(lim) / zn) } else { z_trial };
            friction = z * (-load / pack.z_ref);
            let (fa, fb) = (friction * T::cst(1.0 - w), friction * T::cst(w));
            out[0].f += fa;
            out[0].t += (centroid - a.x).cross(fa);
            out[1].f += fb;
            out[1].t += (centroid - b.x).cross(fb);
        }
        if let Some(col) = collect {
            col.max_sinkage = col.max_sinkage.max(max_sink);
            col.columns += ncols;
        }
        ElemEval { out, force, ring_force, load, centroid, z_trial, friction }
    }

    fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let ev = self.eval(i, ctx.snow, &s[0], &s[1], ctx.h, None);
        out[0] = ev.out[0];
        out[1] = ev.out[1];
    }
}

impl super::contact::ContactView for ColumnContact {
    fn stations(&self) -> &[Station] {
        &self.rings
    }
    fn sections(&self) -> &[Section] {
        &self.sections
    }
    fn reports(&self) -> &[StationReport] {
        &self.reports
    }
}

impl ForceSystem for ColumnContact {
    fn name(&self) -> &str {
        &self.name
    }
    fn term_count(&self) -> usize {
        self.elems.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        let n = self.elems[i].node;
        TermBodies::two(self.nodes[n], self.nodes[n + 1])
    }
    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        let pack = ctx.snow.pack.clone();
        let mut col = Collect::default();
        for e in 0..self.elems.len() {
            let (a, b) = self.elem_states(e, states);
            let ev = self.eval(e, ctx.snow, &a, &b, ctx.h, Some(&mut col));
            let br = &mut self.bristles[e];
            if ev.load <= 0.0 {
                *br = Bristle::default();
            } else {
                let zn = ev.z_trial.norm();
                let (ls, lk) = (pack.mu_static * pack.z_ref, pack.mu_kinetic * pack.z_ref);
                if br.sliding {
                    if zn <= lk * (1.0 + 1e-12) {
                        br.sliding = false;
                        br.z = ev.z_trial;
                    } else {
                        br.z = ev.z_trial * (lk / zn);
                    }
                } else if zn > ls {
                    br.sliding = true;
                    br.z = ev.z_trial * (lk / zn);
                } else {
                    br.z = ev.z_trial;
                }
            }
            let sliding = br.sliding;
            let el = self.elems[e].clone();
            for (r, ri) in el.rings.clone().enumerate() {
                let st = &self.rings[ri];
                let (p, rot) = st.pose(&a, &b);
                let f = ev.ring_force[r];
                self.reports[ri] = StationReport { load: f.norm(), force: f, friction: ev.friction * (f.norm() / ev.force.norm().max(1e-300)), centroid: p, max_sinkage: col.max_sinkage, sliding };
                self.start[ri] = Some(self.sections[ri].verts.iter().map(|v| p + rot.mul_vec(Vec3::new(0.0, v[0], v[1]))).collect());
                self.ring_last[ri] = Some(p);
            }
            let _ = ev.centroid;
        }
        self.pending = col.raises;
        self.last_columns = col.columns;
        self.t = ctx.t;
    }
    fn imprint(&self, _states: &[BodyState<f64>], snow: &mut Snow) {
        for &(i, j, v) in &self.pending {
            snow.columns.raise(i, j, v, self.t);
        }
        snow.columns.forget(self.t);
    }
    crate::forward_terms!();
}
