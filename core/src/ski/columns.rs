//! Ski–snow contact on snow columns (decision 0010).
//!
//! The physics of decisions 0002 and 0003 (the vertical column law,
//! Mössner's H_V, the crush front, Tada's crushing friction, the bristle),
//! discretized the other way round from the station contact it replaced
//! (removed 2026-12-09): instead of integrating the column work along the
//! ski's faces against a memory field, the work is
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
//! and now (rotation within a step ignored). Which columns are swept, and
//! where on their patch, is found once per step at the solver's initial
//! guess (`begin_step`) and kept for the step, the commit included; b
//! itself is evaluated at the current pose. Re-finding them at every
//! evaluation made the force jump between Newton iterates.
//!
//! Only edges along the ski on the silhouette against the motion are
//! swept (`sweep_edges`). Candidates are needed only where the faces will
//! lie below the surface at the end of the step; a patch reaching beyond
//! that (a skid leaves a strip ≈ v·h wide behind the ski) is recorded in
//! the snow as a patch and written into its columns only when a ski is
//! about to stand over them ([`crate::snow::Columns::settle`]). A zero-
//! pressure swept column (swept deeper than the face lies now, reloading
//! from it leaves nothing) is settled in the f64 pass without dual numbers.
//!
//! **Friction.** One bristle ([`super::contact::Bristle`]) per element at
//! the centroid of face-normal pressure; crushing friction μ_c per face.
//!
//! **Cost.** Per element and pose, an f64 pass finds the lower triangles
//! in contact and sums their plain columns' pressure moments (Σp, Σp·x,
//! Σp·y and the stiffness moments); the derivatives follow from the
//! moments by the plane's dual parts (`Moments::lift`), so columns never
//! carry dual numbers. Only swept columns are evaluated over T. The pass is
//! cached by pose: the Newton Jacobian at a line-search point and the
//! commit reuse the residual's. Over T a ring's pose is its value plus its
//! Jacobian applied to the nodes' increments, and rings without contact
//! get no T geometry.

use super::contact::{Bristle, JacobianSeeds, StationReport, crush_weight, slope_gate, station_jacobian_with};
use super::frame::Frame;
use super::model::{SkiModel, Station};
use super::section::Section;
use crate::body::{BodyId, BodyState, Wrench};
use crate::math::{Real, Vec3};
use crate::snow::{ColumnEval, Cross, Snow, Snowpack};
use crate::system::{EvalCtx, ForceSystem, TermBodies};
use crate::scratch::Buf;
use crate::snow::columns::{Bilinear, OldTracks, Decay, FixedMap, Patch, hull, hull_into, hull_spans, range_inv};
use crate::system::Stage;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

/// One element's commit task output: its evaluation and raises, its ring
/// poses and section vertices at the accepted state, its rings' outline
/// points and the region ahead.
type CommitOut = (ElemEval<f64>, Collect, Vec<Vec3>, Vec<Vec<Vec3>>, Vec<[f64; 2]>, Option<Vec<[f64; 2]>>);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColumnSettings {
    /// Longest spacing of the rings within an element (m).
    pub ring_spacing: f64,
    /// Count the floor swept since the last commit (see module doc).
    pub step_sweep: bool,
    /// Width of the box filter across the section's lower creases, in
    /// column cells (0: off). See the module doc.
    pub crease_filter: f64,
    /// Filter the depth too (rounds the edge by the filter width), not
    /// only the force direction.
    pub filter_depth: bool,
    /// Half-width ε (m) over which the column law's corners are rounded
    /// ([`edge_core::snow::ColumnEval`]; 0: sharp).
    pub round: f64,
    /// The momentum of the snow the crush front takes up (decision 0021):
    /// the crushing part of each face (crush weight χ) carries ρ*·v_n²
    /// more, v_n = t_n/h its advance along its normal since the last
    /// commit, ρ* = [`Snowpack::front_density`]. On by default; a snow
    /// with no density has none.
    pub inertia: bool,
    /// Largest stride k (odd; 1: off) of the coarse blocks under faces whose
    /// depth varies little across a block (see [`Blk`]). 5 by default
    /// (decision 0024, "The coarse blocks in the frame").
    pub coarse: u8,
    /// Blocks across the element's depth range a coarse face must keep: a
    /// face's stride k needs |∇d|·k·c ≤ d_max/`coarse_res`, and a block
    /// goes one column at a time where its columns' onsets (memory and
    /// Kelvin strain) spread wider than that same d_max/`coarse_res`.
    pub coarse_res: f64,
    /// Columns along the snow's normal, computed in its frame with the
    /// sweep and its patches ([`Frame`], decision 0024): a uniform slope's
    /// own frame (stages 1–2), on curved terrain a frame per element from
    /// the normal under its centre (stage 3). On by default; off, the
    /// columns are vertical (the old contact, for comparison). Level snow
    /// is the same either way.
    pub slope_frame: bool,
}

/// Default [`ColumnSettings::round`] (decision 0010, 2026-12-09): 1 µm
/// against sinkages of 0.1–5 mm; p moves by at most k_e·ε/4 within it.
pub const COLUMN_ROUND: f64 = 1.0e-6;

impl Default for ColumnSettings {
    fn default() -> Self {
        Self { ring_spacing: 0.01, step_sweep: true, crease_filter: 0.0, filter_depth: false, round: COLUMN_ROUND, inertia: true, coarse: 5, coarse_res: 12.0, slope_frame: true }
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
    /// The tiles `raises` and `xs` reach (runs of one tile listed once).
    tiles: Vec<(i64, i64)>,
    /// Under the series element (decision 0022): the Kelvin strain each
    /// column bearing load at the end of the step keeps.
    xs: Vec<(i64, i64, f32)>,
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
    /// Moment of the ring's snow force about its ring point.
    ring_moment: Vec<Vec3<f64>>,
    load: T,
    /// The load weighted by each column's base share under a top (0028,
    /// two layers, [`Snowpack::base_weight`]); 0 without one.
    wload: f64,
    z_trial: Vec3<T>,
    friction: Vec3<T>,
    /// The part of `force` that is the momentum of crushed snow (0021),
    /// and the mass the crush front took up this step (kg).
    inertia: Vec3<f64>,
    front_mass: f64,
}

/// Sweep candidate of one column: the deepest swept point and where it is.
#[derive(Clone, Copy, Debug)]
struct Cand {
    b: f64,
    /// Under the series element, the column's Kelvin strain E·x₀ (0022).
    xe: f64,
    /// The swept edge, from (ring, vertex) `(ja, ka)` to `(jb, kb)` of the
    /// element.
    ja: usize,
    ka: usize,
    jb: usize,
    kb: usize,
    sigma: f64,
    tau: f64,
}

impl Cand {
    /// Along the ski between neighbouring rings: the only edges the crease
    /// filter's lift applies to.
    fn is_line(&self) -> bool {
        self.ka == self.kb && self.jb == self.ja + 1
    }
}

/// Which mesh edges the step sweep scans (env `SWEEP_EDGES`): `sil-lines`
/// (default: lines along the ski on the silhouette against the motion),
/// `sil` (every silhouette edge), `all` (every edge of a downward
/// triangle: the reference), `lines` (every downward line along the ski).
/// Edges across the ski and the quads' diagonals join faces that differ by
/// ≈ ring spacing / bending radius (≈ 5·10⁻⁴ rad), so their patches cut at
/// most ≈ that angle × travel / 4 (≈ 2 µm at 16 mm per step) below the
/// start and end poses: a tenth of the elastic limit. The sharp creases
/// (edge corner, bevel, sidewall) all run along the ski.
#[derive(Clone, Copy, PartialEq, Eq)]
enum SweepEdges {
    Lines,
    All,
    Silhouette,
    /// Lines along the ski on the silhouette.
    SilLines,
}

/// Depth (m) below which a face's travel along its own normal within a
/// step counts as tangent for the silhouette test: the most a skipped edge
/// can cut below the start and end poses. Well below the 5–10 µm a first
/// load leaves in hard snow (Theile et al. 2009).
const SIL_TOL: f64 = 1e-6;

/// Plan distance (m) the solver's iterates may stray from the step's
/// initial guess, and the next step's pose from its prediction: sweep
/// candidates are kept within it of the guess's outline, and swept patches
/// are written within it of the predicted outline. Beyond it a patch is
/// still read exactly (through [`crate::snow::columns::Reader`]); only a
/// candidate missed changes a result.
const SWEEP_MARGIN: f64 = 2e-3;

/// The swept depth b at column (x, y) under candidate `cd`'s patch: from
/// its crease's ends at the last commit (`start`, the element's rings) and
/// now (`verts`, the element's vertices); `zg` the undisturbed surface. On
/// a slope (`fr`, 0024) `verts`, (x, y) and `zg` are in the snow's frame,
/// and the start (kept in the world) is taken there.
#[allow(clippy::too_many_arguments)]
fn swept_depth<T: Real>(start: &[Option<Vec<Vec3>>], nv: usize, verts: &[Vec3<T>], cd: &Cand, x: f64, y: f64, zg: f64, fr: Option<&Frame>) -> T {
    let (s, t) = (cd.sigma, cd.tau);
    let at = |j: usize, k: usize| {
        let q = start[j].as_ref().expect("start")[k];
        fr.map_or(q, |f| f.point(q))
    };
    let a0 = Vec3::<T>::cst(at(cd.ja, cd.ka));
    let b0 = Vec3::<T>::cst(at(cd.jb, cd.kb));
    let (a1, b1) = (verts[cd.ja * nv + cd.ka], verts[cd.jb * nv + cd.kb]);
    let p = a0 * T::cst((1.0 - s) * (1.0 - t)) + b0 * T::cst(s * (1.0 - t)) + a1 * T::cst((1.0 - s) * t) + b1 * T::cst(s * t);
    let ps_ = (b0 - a0) * T::cst(1.0 - t) + (b1 - a1) * T::cst(t);
    let pt_ = (a1 - a0) * T::cst(1.0 - s) + (b1 - b0) * T::cst(s);
    let nn = ps_.cross(pt_);
    // Height over (x, y), first-order exact: back along the tangent
    // plane from where the parameter point moved, by 1/n_z regularized as
    // n_z/(n_z² + ε²|n|²) (ε = `RIBBON_EPS`). A ribbon near vertical in
    // plan has no height over a point beside it: an edge travelling along
    // itself, as a carving edge does, sweeps a sliver microns wide, and n_z
    // changes sign where a clean carve converges (1/n_z there flipped b
    // between ±10³ m from one iterate to the next: the retries of the
    // 45 m/s ice carve). There the correction fades to nothing and b is
    // the parameter point's own depth, between the start and end edges':
    // all that a sweep along itself cuts. Elsewhere the factor is
    // 1/(1 + ε²/cos²θ) of the exact one (θ the ribbon's tilt): 0.5% at 45°.
    let n2 = nn.dot(nn) + T::cst(1e-300);
    let w = nn.z / (nn.z.sq() + n2 * (RIBBON_EPS * RIBBON_EPS));
    let z = p.z + (nn.x * (p.x - x) + nn.y * (p.y - y)) * w;
    T::cst(zg) - z
}

/// Plan steepness (cos of the tilt) below which a swept ribbon's height
/// over a column fades to its parameter point's ([`swept_depth`]): the
/// tangent plane's slope is capped at 1/(2ε) = 10.
const RIBBON_EPS: f64 = 0.05;

/// Plan points bounding where a pose's faces lie below the undisturbed
/// surface, per element: the section vertices below it and the crossings
/// of the mesh edges, around each ring and from ring to ring. On a plane
/// each face's wetted part is the hull of its own such points, so the
/// faces' columns read in contact lie in the hull of these.
///
/// On a curved terrain the depth g = z₀ − z_face over a face is not linear:
/// with |∂²z₀/∂u²| ≤ κ (`Terrain::curvature_bound`) it exceeds its linear
/// interpolation from the vertices by at most κR²/2, R the radius of the
/// face's smallest enclosing circle in plan, and R ≤ L/√3 for the longest
/// edge L (diagonals included). So the points are taken where the depth
/// plus κL²/6 is ≥ 0: a face whose vertices all lie higher than that above
/// the surface has no wet point, and a ski in the air has no region. (Until
/// 2026-12-10 every vertex counted on a curved terrain, so a ski in the air
/// read the columns under its whole footprint; found by the prototype on
/// the functional branch, decision 0013.)
fn wet_points(vv: &[Vec3], nv: usize, terrain: &crate::snow::Terrain, lift: f64) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    wet_points_into(vv, nv, terrain, lift, &mut out, None);
    out
}

/// [`wet_points`] into `out` (cleared first); each vertex's (x, y) and
/// terrain height into `heights` if given. `lift` is the relief's highest
/// rise above the terrain (decision 0025), 0 without relief: a face lower
/// than that above the terrain may touch.
fn wet_points_into(vv: &[Vec3], nv: usize, terrain: &crate::snow::Terrain, lift: f64, out: &mut Vec<[f64; 2]>, mut heights: Option<&mut Vec<[f64; 3]>>) {
    out.clear();
    let slack = if terrain.is_affine() {
        0.0
    } else {
        // Longest plan edge of any face: around a ring, ring to ring, and
        // the quads' diagonals both ways.
        let plan2 = |a: usize, b: usize| {
            let (dx, dy) = (vv[b].x - vv[a].x, vv[b].y - vv[a].y);
            dx * dx + dy * dy
        };
        let mut l2 = 0.0f64;
        for r in 0..vv.len() / nv {
            for k in 0..nv {
                let (a, b) = (r * nv + k, r * nv + (k + 1) % nv);
                l2 = l2.max(plan2(a, b));
                if (r + 1) * nv < vv.len() {
                    let (c, d) = ((r + 1) * nv + k, (r + 1) * nv + (k + 1) % nv);
                    l2 = l2.max(plan2(a, c)).max(plan2(a, d)).max(plan2(b, c));
                }
            }
        }
        terrain.curvature_bound() * l2 / 6.0
    } + lift;
    let mut dz = Buf::<f64>::take();
    dz.extend(vv.iter().map(|q| {
        let h = terrain.height(q.x, q.y);
        if let Some(hs) = heights.as_deref_mut() {
            hs.push([q.x, q.y, h]);
        }
        h - q.z + slack
    }));
    for r in 0..vv.len() / nv {
        for k in 0..nv {
            let (a, b) = (r * nv + k, r * nv + (k + 1) % nv);
            if dz[a] >= 0.0 {
                out.push([vv[a].x, vv[a].y]);
            }
            let next = (r + 1) * nv + k;
            for b in [b, next] {
                if b < vv.len() && (dz[a] >= 0.0) != (dz[b] >= 0.0) {
                    let f = dz[a] / (dz[a] - dz[b]);
                    out.push([vv[a].x + f * (vv[b].x - vv[a].x), vv[a].y + f * (vv[b].y - vv[a].y)]);
                }
            }
        }
    }
}

/// A column's position where the contact computes: its plan centre at the
/// surface, or in a frame its anchor ([`Frame::column`]); its height is
/// the snow's own surface there, the relief's rise along the column's
/// axis included (decision 0025).
#[inline]
fn col_pos(fr: Option<&Frame>, x: f64, y: f64, snow: &Snow) -> (f64, f64, f64) {
    let (u, v, z) = match fr {
        None => (x, y, snow.terrain.height(x, y)),
        Some(f) => f.column(x, y, &snow.terrain),
    };
    if snow.relief.is_none() { (u, v, z) } else { (u, v, z + snow.relief.height(x, y)) }
}

/// The memory old tracks left at plan point (x, y) (decision 0025): the
/// law's memory of a press to the tracks' depth there, 0 outside them.
/// Old tracks for a reader (decision 0025): their pressed depth from the
/// relief, the memory from the column law; none without tracks.
#[inline]
fn old_tracks<'a>(snow: &Snow, pressed: &'a (dyn Fn(f64, f64) -> f64 + Sync), memory: &'a (dyn Fn(f64) -> f64 + Sync)) -> Option<OldTracks<'a>> {
    snow.relief.has_tracks().then_some(OldTracks { pressed, memory })
}

/// The relief's highest rise above the terrain (0 if none or never
/// above it): the margin by which a face above the terrain may still
/// touch (decision 0025).
#[inline]
fn relief_lift(snow: &Snow) -> f64 {
    snow.relief.bounds().1.max(0.0)
}

/// [`wet_points`] in the snow's frame (decision 0024): `vv` in the frame;
/// each point given as the plan point of its anchor. On a uniform slope
/// the surface is z' = 0; on curved terrain each vertex's depth along the
/// axis is solved for, plus the curvature slack of [`wet_points`].
/// Into `out` (cleared first), with the vertices' anchors and depths
/// ([`Frame::plan_depth`]) if already solved.
fn wet_points_frame_into(vv: &[Vec3], nv: usize, f: &Frame, terrain: &crate::snow::Terrain, lift: f64, solved: Option<&[([f64; 2], f64)]>, out: &mut Vec<[f64; 2]>) {
    out.clear();
    if f.affine {
        for r in 0..vv.len() / nv {
            for k in 0..nv {
                let (a, b) = (r * nv + k, r * nv + (k + 1) % nv);
                let da = lift - vv[a].z;
                if da >= 0.0 {
                    out.push(f.plan(vv[a]));
                }
                let next = (r + 1) * nv + k;
                for b in [b, next] {
                    if b >= vv.len() {
                        continue;
                    }
                    let db = lift - vv[b].z;
                    if (da >= 0.0) != (db >= 0.0) {
                        let t = da / (da - db);
                        out.push(f.plan(vv[a] + (vv[b] - vv[a]) * t));
                    }
                }
            }
        }
        return;
    }
    // Longest edge of any face, as `wet_points_into` takes it (in the
    // frame's plane, where the depth is interpolated).
    let e2 = |a: usize, b: usize| {
        let (dx, dy) = (vv[b].x - vv[a].x, vv[b].y - vv[a].y);
        dx * dx + dy * dy
    };
    let mut l2 = 0.0f64;
    for r in 0..vv.len() / nv {
        for k in 0..nv {
            let (a, b) = (r * nv + k, r * nv + (k + 1) % nv);
            l2 = l2.max(e2(a, b));
            if (r + 1) * nv < vv.len() {
                let (c, d) = ((r + 1) * nv + k, (r + 1) * nv + (k + 1) % nv);
                l2 = l2.max(e2(a, c)).max(e2(a, d)).max(e2(b, c));
            }
        }
    }
    let slack = terrain.curvature_bound() * l2 / 6.0 + lift;
    let own: Vec<([f64; 2], f64)>;
    let pd = match solved {
        Some(p) => p,
        None => {
            own = vv.iter().map(|&q| f.plan_depth(q, terrain)).collect();
            &own
        }
    };
    for r in 0..vv.len() / nv {
        for k in 0..nv {
            let (a, b) = (r * nv + k, r * nv + (k + 1) % nv);
            let da = pd[a].1 + slack;
            if da >= 0.0 {
                out.push(pd[a].0);
            }
            let next = (r + 1) * nv + k;
            for b in [b, next] {
                if b < vv.len() && (da >= 0.0) != (pd[b].1 + slack >= 0.0) {
                    let t = da / (da - pd[b].1 - slack);
                    let (pa, pb) = (pd[a].0, pd[b].0);
                    out.push([pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])]);
                }
            }
        }
    }
}

/// The plane z = a + b·x + c·y of lower triangle `t3` at vertices `vv`
/// (−∞ for a face turned up, which bounds nothing).
fn lower_plane(vv: &[Vec3], t3: [usize; 3]) -> [f64; 3] {
    let q = [vv[t3[0]], vv[t3[1]], vv[t3[2]]];
    let n = (q[1] - q[0]).cross(q[2] - q[0]);
    if n.z >= -1e-9 * n.norm() || n.z.is_nan() {
        return [f64::NEG_INFINITY, 0.0, 0.0];
    }
    let (b, c) = (-n.x / n.z, -n.y / n.z);
    [q[0].z - b * q[0].x - c * q[0].y, b, c]
}

static CHECK_FROZEN: std::sync::OnceLock<bool> = std::sync::OnceLock::new();

/// Plan distance from (x, y) to the segment a–b.
fn seg_dist(a: Vec3, b: Vec3, x: f64, y: f64) -> f64 {
    let (ex, ey) = (b.x - a.x, b.y - a.y);
    let l2 = ex * ex + ey * ey;
    let t = if l2 > 0.0 { (((x - a.x) * ex + (y - a.y) * ey) / l2).clamp(0.0, 1.0) } else { 0.0 };
    let (dx, dy) = (x - a.x - t * ex, y - a.y - t * ey);
    (dx * dx + dy * dy).sqrt()
}

/// Signed distance of `q` inside the edge line a → b of a
/// counter-clockwise polygon (negative outside).
fn inside_edge(a: [f64; 2], b: [f64; 2], q: [f64; 2]) -> f64 {
    let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
    let l = (ex * ex + ey * ey).sqrt();
    if l == 0.0 { f64::INFINITY } else { (ex * (q[1] - a[1]) - ey * (q[0] - a[0])) / l }
}

/// Clip convex polygon `p` to the convex, counter-clockwise polygon `c`
/// grown by `margin` (each edge moved out; Sutherland–Hodgman).
fn clip_convex(mut p: Vec<[f64; 2]>, c: &[[f64; 2]], margin: f64) -> Vec<[f64; 2]> {
    for k in 0..c.len() {
        if p.is_empty() {
            break;
        }
        let (a, b) = (c[k], c[(k + 1) % c.len()]);
        if a == b {
            continue;
        }
        let side = |q: [f64; 2]| inside_edge(a, b, q) + margin;
        let mut out = Vec::with_capacity(p.len() + 2);
        for m in 0..p.len() {
            let (q, r) = (p[m], p[(m + 1) % p.len()]);
            let (sq, sr) = (side(q), side(r));
            if sq >= 0.0 {
                out.push(q);
            }
            if (sq >= 0.0) != (sr >= 0.0) {
                let f = sq / (sq - sr);
                out.push([q[0] + f * (r[0] - q[0]), q[1] + f * (r[1] - q[1])]);
            }
        }
        p = out;
    }
    p
}

/// A mesh edge for the sweep: its two (ring, vertex) ends and its adjacent
/// triangles as (quad index, triangle 0 or 1).
type SweptEdge = ((usize, usize), (usize, usize), [Option<(usize, usize)>; 2]);

/// A swept edge that reaches the snow ([`ColumnContact::scan_into`]): its
/// ends, the heights of its corners [a₀, b₀, a₁, b₁], its plan map and
/// its columns' spans.
struct EdgeScan {
    ja: usize,
    ka: usize,
    jb: usize,
    kb: usize,
    z: [f64; 4],
    inv: Bilinear,
    spans: (usize, usize),
}

fn sweep_edges() -> SweepEdges {
    static MODE: std::sync::OnceLock<SweepEdges> = std::sync::OnceLock::new();
    *MODE.get_or_init(|| match std::env::var("SWEEP_EDGES").as_deref() {
        Ok("all") => SweepEdges::All,
        Ok("sil") => SweepEdges::Silhouette,
        Ok("lines") => SweepEdges::Lines,
        _ => SweepEdges::SilLines,
    })
}

/// A triangle's sums over its columns, in f64: the pressure moments
/// Σp, Σp·x, Σp·y and the same of the stiffness k = ∂p/∂δ with 1, x, y,
/// x², xy, y². With δ_i = z₀ − α − β·x_i − γ·y_i on the triangle's plane,
/// the moments' derivatives follow from the plane's alone
/// (∂p_i = −k_i·(∂α + x_i·∂β + y_i·∂γ)), so the columns need no dual
/// numbers and the Jacobian stays exact.
#[derive(Default, Clone, Copy, Debug)]
struct Moments {
    s: [f64; 3],
    k: [f64; 6],
}

impl Moments {
    fn add(&mut self, p: f64, k: f64, x: f64, y: f64) {
        self.s[0] += p;
        self.s[1] += p * x;
        self.s[2] += p * y;
        self.k[0] += k;
        self.k[1] += k * x;
        self.k[2] += k * y;
        self.k[3] += k * x * x;
        self.k[4] += k * x * y;
        self.k[5] += k * y * y;
    }
    /// The three pressure moments over T, from the plane's perturbations
    /// (dual parts of α, β, γ; zero values).
    fn lift<T: Real>(&self, da: T, db: T, dg: T) -> [T; 3] {
        let k = &self.k;
        [
            T::cst(self.s[0]) - (da * k[0] + db * k[1] + dg * k[2]),
            T::cst(self.s[1]) - (da * k[1] + db * k[3] + dg * k[4]),
            T::cst(self.s[2]) - (da * k[2] + db * k[4] + dg * k[5]),
        ]
    }
}


/// How far (m) the frame point of a face's edge midpoint's anchor may lie
/// from the edge's own midpoint before the face counts as folded (0029):
/// far above the anchor map's departure from affine on smooth terrain
/// (about sin φ·κ·L²/8, 2 mm at a 60° frame, κ 2 /m, L 10 cm), far below
/// a lip's (tens of centimetres).
const FOLD: f64 = 0.01;

/// One element's sweep candidates, by row from `row0`: each row's runs of
/// consecutive columns (first, last, offset of the first in `cands`).
#[derive(Clone, Debug, Default)]
struct Sweep {
    row0: i64,
    rows: Vec<(usize, usize)>,
    runs: Vec<(i64, i64, usize)>,
    cands: Vec<Cand>,
    /// Column bounds of all candidates (i₀, i₁, j₀, j₁).
    bounds: [i64; 4],
    /// The patches swept this step that reach beyond the candidates'
    /// region, for the memory ([`Columns::sweep`]); the candidates keep
    /// their own swept depth.
    patches: Vec<Patch>,
    /// Scratch of [`ColumnContact::scan_into`], kept for its allocation.
    map: FixedMap<(i64, i64), Cand>,
    /// On curved terrain: the guess's vertices, (x, y) and terrain height,
    /// for the step's first pass, which is at the guess (the f64 pass
    /// takes a height only where x and y match bit for bit).
    vz: Vec<[f64; 3]>,
    /// The element's snow frame for the step (0024): a uniform slope's, or
    /// on curved terrain the normal's under the element's centre at the
    /// guess; `None` on level snow. Every pass of the step and its commit
    /// take this one.
    frame: Option<Frame>,
    /// The element's snow for the step (0028): its class at the element's
    /// centre at the guess ([`Snow::class_at`]); every pass of the step and
    /// its commit take this one.
    snow: u8,
    /// The element's snowpack where it differs from its class's: a snow
    /// with a top at the depth under the element's centre at the guess
    /// (0028, two layers, [`Snow::pack_at`]); every pass and the commit take
    /// this one.
    pack: Option<Snowpack>,
    /// Under state fields (decision 0030): the state at the element's centre
    /// at the guess, whose law `pack` is; `snow` is then its grid's band.
    state: Option<crate::snow::state::State>,
    /// In a frame: the guess's vertices (in it), each with its anchor's
    /// plan point and its depth along the axis, for the step's first pass
    /// (taken where the vertex matches bit for bit, as `vz`).
    vpd: Vec<(Vec3, [f64; 2], f64)>,
}

impl Sweep {
    fn is_empty(&self) -> bool {
        self.cands.is_empty()
    }
    /// Every candidate with its column.
    fn iter(&self) -> impl Iterator<Item = ((i64, i64), &Cand)> + '_ {
        self.rows.iter().enumerate().flat_map(move |(r, &(a, b))| {
            self.runs[a..b].iter().flat_map(move |&(i0, i1, o)| (i0..=i1).map(move |ii| ((ii, self.row0 + r as i64), &self.cands[o + (ii - i0) as usize])))
        })
    }
    /// Row `jj`'s runs.
    fn row(&self, jj: i64) -> &[(i64, i64, usize)] {
        let r = jj - self.row0;
        if r < 0 || r as usize >= self.rows.len() {
            return &[];
        }
        let (a, b) = self.rows[r as usize];
        &self.runs[a..b]
    }
}

/// A column of a triangle evaluated over T: swept this step, or near a
/// crease.
#[derive(Clone, Copy, Debug)]
struct SweptCol {
    ii: i64,
    jj: i64,
    x: f64,
    y: f64,
    zg: f64,
    m: f64,
    /// The stored memory's reload stiffness (its age's, decision 0019);
    /// under the series element, the column's Kelvin strain E·x₀ (0022).
    kr: f64,
    cand: Option<Cand>,
    near: bool,
}

/// A lower triangle with columns in contact, from the f64 pass: its strip
/// and face, vertices (oriented), plan origin, whether crushing friction
/// acts, its plain columns' moments, and its ranges in `Pass::swept` and
/// `Pass::rel`.
#[derive(Clone, Copy, Debug)]
struct TriRec {
    j: usize,
    k: usize,
    t3: [usize; 3],
    o: [f64; 2],
    crush: bool,
    mo: Moments,
    mc: Moments,
    /// Moments of the columns' crush weight χ (the crush front's momentum,
    /// decision 0021), with its slope in δ.
    mi: Moments,
    /// Σ w·p over its plain columns, w the base's share of each one's
    /// friction under a top (0028, two layers; 0 without one).
    wp: f64,
    swept: (usize, usize),
    rel: (usize, usize),
}

/// One element's f64 pass at one pose (`key`: both nodes' positions and
/// rotations): the evaluations over T at that pose, the Newton Jacobian
/// and the commit after a residual, share it.
#[derive(Default)]
struct Pass {
    key: Option<[f64; 24]>,
    /// Per ring: its pose's Jacobian (on demand), and the seeds of the
    /// element they share.
    jac: Vec<Option<[[f64; 12]; 6]>>,
    seeds: Option<JacobianSeeds>,
    tris: Vec<TriRec>,
    swept: Vec<SweptCol>,
    rel: Vec<usize>,
    /// Plain columns in contact, their sinkage δ and memory δ_p.
    raises: Vec<(i64, i64, f64, f64)>,
    /// Blocks ([`Blk`]): each of their columns is committed as a plain
    /// column under the block's face.
    braises: Vec<BRaise>,
    /// The same under the series element (decision 0022).
    kraises: Vec<KCol>,
    ncols: usize,
    max_sink: f64,
    /// Each lower triangle's block stride for the step ([`Blk`]; by
    /// (j·nv + k)·2 + t, t the quad's triangle), set by the step's first
    /// full pass (at the guess) and kept by its later ones, so that the
    /// residual stays continuous in Newton; `strides_set` from then.
    strides: Vec<u8>,
    strides_set: bool,
    /// This step's column lists, recorded by the last full pass.
    frozen: Option<Frozen>,
    /// The last step's lists, cleared: their allocations, for the next
    /// recording.
    spare: Option<Frozen>,
    /// Bumped whenever `frozen` or `strides` change, so that a [`Piece`]
    /// computed from other lists is never merged.
    generation: u64,
}

/// How many pieces an element's f64 pass runs in on the pool
/// ([`Stage::Eval`]): a ski's busiest element (a long flat span under the
/// boot) otherwise sets the time of every evaluation on any number of
/// threads. A recording splits by strips, a frozen pass by its triangles.
const PIECES: usize = 4;

/// The columns an element's last pass held for its f64 passes to run in
/// pieces in the next step, and the columns of its last commit's series
/// columns and blocks for its raises to: below these, splitting costs
/// more than it saves (each piece poses the whole element and the merge
/// copies the lists). Measured 2026-12-17 on the edge-sim runtime's two
/// skis, 8 threads: the Stuben glide's two spans under the boot (18 and
/// 32 thousand columns) ran 25% faster in pieces, while splitting every
/// element of the 35° carve (3–4 thousand each) made it 35% slower. With
/// these bounds every case measured ran as fast as unsplit or faster.
/// Numerical, not physics: every path gives the same results bit for bit.
const SPLIT_COLS: usize = 8000;
const SPLIT_RAISE_COLS: usize = 2000;

/// One piece of an element's f64 pass, computed by [`Stage::Eval`] ahead
/// of the terms at the evaluation's pose (`key`), from the pass cache's
/// lists of generation `generation`: a frozen pass over a run of the frozen
/// triangles (`mode` 1), or a recording of a run of strips (`mode` 2),
/// each with its own lists and indices from 0. The term merges the
/// pieces, shifting their indices, into exactly the lists one pass over
/// the whole element makes (every triangle's columns and sums are its
/// own), or makes that pass itself where they do not match.
/// One piece of an element's commit-time raises ([`Stage::Raise`]): from
/// the pass cache's lists (`pass_key`, `generation`) at the commit's pose
/// (`key`), the raises and Kelvin strains of a run of its series columns
/// and blocks (`ColumnContact::expand_raises`). The commit appends the
/// pieces in order, which is the list one run over them all makes, or
/// makes that run itself where they do not match.
#[derive(Default)]
struct RaisePiece {
    ok: bool,
    key: [f64; 24],
    pass_key: [f64; 24],
    generation: u64,
    raises: Vec<(i64, i64, f64)>,
    xs: Vec<(i64, i64, f32)>,
}

#[derive(Default)]
struct Piece {
    key: [f64; 24],
    generation: u64,
    mode: u8,
    pass: Pass,
    rec: Frozen,
}

/// The columns one evaluation stands for: the k×k block of the grid from
/// its origin (ii, jj), the bits of `mask` (row-major, bit r·k + s for
/// column (ii + s, jj + r)) those of its face's own columns; k = 1 and
/// mask 1 for one column.
///
/// Under a face whose depth varies little across a block (the flat base
/// on a wide contact, decision 0010), one column state and one depth, at
/// the centroid of the face's columns in the block, stand for all of them:
/// the face's moments take that column's pressure times their count, and
/// the commit writes its memory to each of them. Every column still
/// belongs to exactly one face (its centre's), and the block is aligned on
/// the grid, so the faces' areas and their first moments are those of the
/// fine grid; only the depth and the memory are sampled.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Blk {
    k: u8,
    mask: u64,
}

impl Blk {
    const ONE: Blk = Blk { k: 1, mask: 1 };
    /// How many columns.
    fn n(self) -> u32 {
        self.mask.count_ones()
    }
    /// Each column, from origin (ii, jj).
    #[inline]
    fn each(self, ii: i64, jj: i64, mut f: impl FnMut(i64, i64)) {
        if self.k == 1 {
            f(ii, jj);
            return;
        }
        let (k, mut m) = (self.k as u32, self.mask);
        while m != 0 {
            let b = m.trailing_zeros();
            f(ii + (b % k) as i64, jj + (b / k) as i64);
            m &= m - 1;
        }
    }
}

/// A column for the commit under the series element (decision 0022): its
/// depth δ, memory δ_p, Kelvin strain E·x₀ and crossing; `load` if it
/// bears load at the end of the step (its strain is then written).
#[derive(Clone, Copy, Debug)]
struct KCol {
    ii: i64,
    jj: i64,
    dv: f64,
    m: f64,
    xe: f64,
    c: Cross,
    load: bool,
}

/// A block ([`Blk`]) for the commit: its columns, and its face's plane
/// through (x, y, zf) (its evaluated column) with slopes `be`, `ga`.
#[derive(Clone, Copy, Debug)]
struct BRaise {
    ii: i64,
    jj: i64,
    b: Blk,
    x: f64,
    y: f64,
    zf: f64,
    be: f64,
    ga: f64,
}

/// The columns a full f64 pass found under each lower triangle, within
/// [`FREEZE_MARGIN`] of contact, so that the step's later passes, at poses
/// within [`FREEZE_MOVE`] of the recording one, evaluate the same columns
/// on the same faces without rasterizing again. A column whose centre
/// crosses a crease between Newton iterates then keeps its face: the
/// residual stays continuous within the step (a face switch is a jump in
/// the force's direction that stalls Newton at |G| ≈ 10⁻⁴), and the
/// assignment lags the pose by at most `FREEZE_MOVE`, far below a cell.
#[derive(Clone, Debug, Default)]
struct Frozen {
    /// Vertices at the recording pose.
    vv: Vec<Vec3>,
    tris: Vec<FrozenTri>,
    /// Plain columns.
    cols: Vec<FCol>,
    /// Each plain column's crossing, for a nonlinear column law only (its
    /// memory holds through the step, so the frozen passes reuse it).
    cross: Vec<Cross>,
    /// Every lower triangle of the element (oriented), and, for each
    /// column near a crease, the ones whose planes bound its surface.
    lower: Vec<[usize; 3]>,
    near_tris: Vec<u32>,
    /// Columns swept this step or near a crease, classified each pass.
    special: Vec<SweptCol>,
    rel: Vec<usize>,
    /// Scratch of the recording pass: one strip's lower triangles (index
    /// in `lower`, plan box).
    strip_lower: Vec<(u32, [f64; 4])>,
}

impl Frozen {
    /// Empty, keeping the allocations.
    fn clear(&mut self) {
        self.vv.clear();
        self.tris.clear();
        self.cols.clear();
        self.cross.clear();
        self.lower.clear();
        self.near_tris.clear();
        self.special.clear();
        self.rel.clear();
        self.strip_lower.clear();
    }
}

/// A frozen plain column: grid index, centre, surface height z₀, δ_p,
/// and its range in `Frozen::near_tris` (empty unless it lies within
/// `CREASE_BAND` of a crease: its depth is then taken under the highest of
/// those planes, the true surface of the convex section, so that a crease
/// moving past it changes its force's direction only, not its depth).
#[derive(Clone, Copy, Debug)]
struct FCol {
    ii: i64,
    jj: i64,
    x: f64,
    y: f64,
    zg: f64,
    m: f64,
    /// As [`SweptCol::kr`].
    kr: f64,
    near: (u32, u32),
    /// The columns it stands for, from (ii, jj): at (x, y) the centroid of
    /// their centres.
    b: Blk,
}

#[derive(Clone, Copy, Debug)]
struct FrozenTri {
    j: usize,
    k: usize,
    t3: [usize; 3],
    crush: bool,
    cols: (usize, usize),
    special: (usize, usize),
    rel: (usize, usize),
}

/// Both nodes' positions and rotations: the pass cache's key.
fn pose_key(av: &BodyState<f64>, bv: &BodyState<f64>) -> [f64; 24] {
    let mut k = [0.0; 24];
    for (s, o) in [(av, 0), (bv, 12)] {
        k[o..o + 3].copy_from_slice(&[s.x.x, s.x.y, s.x.z]);
        for i in 0..3 {
            k[o + 3 + 3 * i..o + 6 + 3 * i].copy_from_slice(&s.r.m[i]);
        }
    }
    k
}

/// The pass cache's pose test: the accepted state is rebuilt from a
/// normalized quaternion, so the commit sees the last residual's pose to
/// roundoff only.
fn same_pose(k: &[f64; 24], key: &[f64; 24]) -> bool {
    k.iter().zip(key).all(|(p, q)| (p - q).abs() <= 1e-12 * (1.0 + q.abs()))
}

/// The largest coordinate travel of any vertex from the frozen lists'
/// recording pose.
fn frozen_moved(f: &Frozen, vv: &[Vec3]) -> f64 {
    f.vv.iter().zip(vv.iter()).fold(0.0f64, |m, (a, b)| m.max((a.x - b.x).abs()).max((a.y - b.y).abs()).max((a.z - b.z).abs()))
}

/// Piece `c` of `n` items of weights `w` ([`PIECES`] consecutive runs of
/// about equal weight, together exactly 0..n).
fn weighted_piece(n: usize, w: impl Fn(usize) -> usize, c: usize) -> std::ops::Range<usize> {
    let total: usize = (0..n).map(&w).sum();
    let (lo, hi) = (total * c / PIECES, total * (c + 1) / PIECES);
    let (mut start, mut end, mut acc) = (n, n, 0usize);
    for i in 0..n {
        if start == n && acc >= lo {
            start = i;
        }
        if acc >= hi {
            end = i;
            break;
        }
        acc += w(i);
    }
    start.min(end)..end
}

/// Piece `c` of `f`'s triangles ([`PIECES`] runs of about equal columns).
fn frozen_piece(f: &Frozen, c: usize) -> std::ops::Range<usize> {
    weighted_piece(f.tris.len(), |i| (f.tris[i].cols.1 - f.tris[i].cols.0) + (f.tris[i].special.1 - f.tris[i].special.0) + 1, c)
}

/// Depth margin (m) of the frozen column lists: columns this far above
/// contact at the recording pose are kept.
const FREEZE_MARGIN: f64 = 40e-6;
/// Largest vertex travel (m, per coordinate) from the recording pose at
/// which the frozen lists are used; beyond it a full pass records anew.
const FREEZE_MOVE: f64 = 10e-6;

/// Plan distance (m) from a crease within which a frozen column takes its
/// depth under the true surface ([`FCol`]): twice the largest travel.
/// The crush front's K = ρ*·v_n² (0021) of a face with unit normal `nh`
/// whose rings travelled `d3` (their mean) since the last commit, in a step
/// of `h`: the value [`ColumnContact::eval`] takes over T, in the same f64
/// operations, so a pass may skip the crush weights where it is zero.
fn front_k(d3: Vec3, nh: Vec3, eps: f64, rho_star: f64, h: f64) -> f64 {
    if h <= 0.0 {
        return 0.0;
    }
    crate::snow::ramp_r(d3.dot(nh), eps).sq() * (rho_star / (h * h))
}

fn crease_band() -> f64 {
    2.0 * freeze_move()
}

fn freeze_move() -> f64 {
    static V: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var("FREEZE_MOVE").ok().and_then(|v| v.parse::<f64>().ok()).map_or(FREEZE_MOVE, |v| v * 1e-6))
}
fn freeze_margin() -> f64 {
    static V: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var("FREEZE_MARGIN").ok().and_then(|v| v.parse::<f64>().ok()).map_or(FREEZE_MARGIN, |v| v * 1e-6))
}

pub struct ColumnContact {
    name: String,
    nodes: Vec<BodyId>,
    rings: Vec<Station>,
    sections: Vec<Section>,
    elems: Vec<Elem>,
    pub settings: ColumnSettings,
    bristles: Vec<Bristle>,
    /// Per element: the base's share b of its friction under a top (0028,
    /// two layers), from the last commit's load (lagged one step).
    base_share: Vec<f64>,
    reports: Vec<StationReport>,
    /// Per ring: section vertices (world) and ring point at the last commit.
    start: Vec<Option<Vec<Vec3>>>,
    /// Per element: its rings' vertex buffers from the commit before the
    /// last, refilled by the next commit (keeping the allocations).
    start_spare: Vec<Mutex<Vec<Vec<Vec3>>>>,
    ring_last: Vec<Option<Vec3>>,
    /// Each element's raises at the last commit and the tiles they reach.
    pending: Vec<Mutex<crate::snow::columns::RaiseList>>,
    /// Plan outline at the last commit: each ring's two widest points.
    outline: Vec<[f64; 2]>,
    /// Per element: where its faces lie below the surface ([`wet_points`]),
    /// moved on by each ring's last step. The next step reads the snow
    /// there, and the swept patches are written there.
    ahead: Vec<Vec<[f64; 2]>>,
    /// Distance from the binding to the farther ski end (m): how far a ski
    /// end can swing from the outline in a pivot, or the ski slide back.
    reach: f64,
    /// Per element: the step's sweep candidates (set in `begin_step`).
    sweeps: Vec<Sweep>,
    /// Per element: the sweep its begin task fills (swapped in by
    /// `begin_step`; then the one before, refilled next time), and what
    /// its commit task leaves for `commit`.
    sweep_buf: Vec<Mutex<Sweep>>,
    commit_out: Vec<Mutex<Option<CommitOut>>>,
    /// Whether the world ran the [`Stage::Begin`] and [`Stage::Commit`]
    /// tasks since `begin_step` and `commit` last ran.
    staged: [AtomicBool; 2],
    /// Per element: its last f64 pass, reused by later evaluations at the
    /// same pose within the step (cleared in `begin_step`).
    passes: Vec<std::sync::RwLock<Pass>>,
    /// Per element, [`PIECES`] pieces of its next f64 pass, computed ahead
    /// of the terms by [`Stage::Eval`] (see [`Piece`]).
    pieces: Vec<Vec<Mutex<Piece>>>,
    /// Per element, [`PIECES`] pieces of its commit's column raises,
    /// computed by [`Stage::Raise`] (see [`RaisePiece`]).
    raise_pieces: Vec<Vec<Mutex<RaisePiece>>>,
    /// Per element, this step: bit 1 if its f64 passes run in pieces,
    /// bit 2 if its commit's raises do ([`SPLIT_COLS`]); and the elements
    /// of each, in order, for the stages' tasks.
    split: Vec<u8>,
    split_eval: Vec<usize>,
    split_raise: Vec<usize>,
    /// `begin_step` has run since the last commit: the commit evaluates on
    /// the sweeps and pass caches it sets up.
    begun: bool,
    t: f64,
    /// Reload stiffness by column age for this step's evaluations (set in
    /// `begin_step`, decision 0019).
    /// One per snowpack of the world ([`Snow::pack_of`], 0028).
    reload: Vec<crate::snow::columns::Reload>,
    /// The step's length (s) and the Kelvin strains' decay by stamp, for
    /// the series element (decision 0022; set in `begin_step`).
    step_h: f64,
    decay: Vec<Decay>,
    /// Each snow's grid cell at the last `begin_step` (0028).
    cells: Vec<f64>,
    /// Columns in contact at the last commit.
    pub last_columns: usize,
    /// At the last commit: the snow force's inertial part (0021) and the
    /// mass the crush front took up that step (kg).
    pub last_inertia: Vec3,
    pub last_front_mass: f64,
    /// The last commit's load (N) and the part of it carried where the
    /// friction is the base's under a top (0028, two layers; Σ w·load), for
    /// the benches.
    pub last_load: (f64, f64),
    /// Under state fields (decision 0030), per element: the band of its next
    /// step (its last law's, [`Snow::band_of`]; `u8::MAX` before a commit),
    /// and where that is a change, the carry its imprint makes into the new
    /// band (from, to, plan box).
    next_band: Vec<u8>,
    carries: Vec<Option<(u8, u8, [f64; 4])>>,
    /// Carries made, and columns they wrote, since the start (for the
    /// benches).
    pub carried: (usize, std::sync::atomic::AtomicUsize),
}

/// a × b for a over T and b in f64.
fn crossf<T: Real>(a: Vec3<T>, b: Vec3) -> Vec3<T> {
    Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

/// Plan distance from a triangle's row span within which the edge
/// functions decide a column (the span ends carry round-off only).
const EDGE_TOL: f64 = 1e-9;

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

/// Is (x, y) within `tol` of triangle `t` (either orientation)? Each
/// edge's line moved out by `tol`, and the bounding box grown by it (a
/// degenerate triangle would otherwise take its whole line).
fn near_tri(t: &[[f64; 2]; 3], x: f64, y: f64, tol: f64) -> bool {
    let (lo, hi) = t.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), p| ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]));
    if x < lo[0] - tol || x > hi[0] + tol || y < lo[1] - tol || y > hi[1] + tol {
        return false;
    }
    let s = if cross2(t[1][0] - t[0][0], t[1][1] - t[0][1], t[2][0] - t[0][0], t[2][1] - t[0][1]) < 0.0 { -1.0 } else { 1.0 };
    (0..3).all(|k| {
        let (p, r) = (t[k], t[(k + 1) % 3]);
        let (ex, ey) = (r[0] - p[0], r[1] - p[1]);
        let l = (ex * ex + ey * ey).sqrt();
        l == 0.0 || s * cross2(ex, ey, x - p[0], y - p[1]) >= -tol * l
    })
}

/// Lower crease k of strip j (between faces k−1 and k): a point on it and
/// its plan unit normal (toward face k), both in plan, and its slope jump
/// κ = (∇z_k − ∇z_{k−1})·ν, from the two triangles that share it.
fn crease_geom<T: Real>(v: &[Vec3<T>], nv: usize, j: usize, k: usize) -> [T; 5] {
    let vi = |r: usize, k: usize| r * nv + k;
    let (km, kp) = ((k + nv - 1) % nv, (k + 1) % nv);
    let (p0, p1) = (v[vi(j, k)], v[vi(j + 1, k)]);
    let grad = |a: Vec3<T>, b: Vec3<T>, c: Vec3<T>| {
        let n = (b - a).cross(c - a);
        (-n.x / n.z, -n.y / n.z)
    };
    let ga = grad(v[vi(j, km)], p0, p1);
    let gb = grad(p0, v[vi(j + 1, kp)], p1);
    let (ex, ey) = (p1.x - p0.x, p1.y - p0.y);
    let el = (ex.sq() + ey.sq()).sqrt();
    let (mut nx, mut ny) = (-ey / el, ex / el);
    let far = v[vi(j, kp)];
    if ((far.x - p0.x) * nx + (far.y - p0.y) * ny).val() < 0.0 {
        nx = -nx;
        ny = -ny;
    }
    let kappa = (gb.0 - ga.0) * nx + (gb.1 - ga.1) * ny;
    [p0.x, p0.y, nx, ny, kappa]
}

/// The box filter of width ρ across a crease at signed distance s: the
/// height it adds per unit slope jump, (ρ/2 − |s|)²/(2ρ), and that
/// height's derivative in s.
fn crease_bump<T: Real>(s: T, rho: f64) -> (T, T) {
    let a = if s.val() < 0.0 { -s } else { s };
    let u = T::cst(0.5 * rho) - a;
    let du = if s.val() < 0.0 { u * (1.0 / rho) } else { -u * (1.0 / rho) };
    (u.sq() * (0.5 / rho), du)
}

/// An element's snowpack for the step: its own at the depth under it
/// where its snow has a top (0028, two layers), else its class's.
#[inline]
fn elem_pack<'a>(snow: &'a Snow, sw: &'a Sweep) -> &'a Snowpack {
    sw.pack.as_ref().unwrap_or_else(|| snow.pack_of(sw.snow))
}

/// F(b) = b − p_v(b)/k_e and its slope (f64).
/// The plastic sinkage a column keeps after being pushed to `b`.
fn plastic(pack: &Snowpack, b: f64) -> f64 {
    pack.plastic_after(b)
}

/// [`plastic`] over any [`Real`] (b may depend on the state).
fn plastic_r<T: Real>(pack: &Snowpack, b: T) -> T {
    if b.val() <= 0.0 {
        return T::zero();
    }
    let f = b - pack.virgin(b) * (1.0 / pack.ke);
    if f.val() > 0.0 { f } else { T::zero() }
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
            base_share: vec![0.0; ne],
            reports: vec![StationReport::default(); nr],
            start: vec![None; nr],
            start_spare: (0..ne).map(|_| Mutex::default()).collect(),
            ring_last: vec![None; nr],
            pending: (0..ne).map(|_| Mutex::default()).collect(),
            outline: Vec::new(),
            ahead: Vec::new(),
            reach: model.profile.s_mount().max(l - model.profile.s_mount()),
            sweeps: vec![Sweep::default(); ne],
            sweep_buf: (0..ne).map(|_| Mutex::default()).collect(),
            commit_out: (0..ne).map(|_| Mutex::default()).collect(),
            staged: [AtomicBool::new(false), AtomicBool::new(false)],
            passes: (0..ne).map(|_| std::sync::RwLock::new(Pass::default())).collect(),
            pieces: (0..ne).map(|_| (0..PIECES).map(|_| Mutex::new(Piece::default())).collect()).collect(),
            raise_pieces: (0..ne).map(|_| (0..PIECES).map(|_| Mutex::new(RaisePiece::default())).collect()).collect(),
            split: vec![0; ne],
            split_eval: Vec::new(),
            split_raise: Vec::new(),
            begun: false,
            t: 0.0,
            reload: vec![Default::default()],
            step_h: 0.0,
            decay: vec![Default::default()],
            cells: vec![0.0],
            last_columns: 0,
            last_inertia: Vec3::ZERO,
            last_front_mass: 0.0,
            last_load: (0.0, 0.0),
            next_band: vec![u8::MAX; ne],
            carries: vec![None; ne],
            carried: (0, std::sync::atomic::AtomicUsize::new(0)),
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
        self.sweeps.iter_mut().for_each(|s| *s = Sweep::default());
        self.passes.iter_mut().for_each(|p| p.get_mut().expect("pass cache").key = None);
        self.next_band.iter_mut().for_each(|b| *b = u8::MAX);
        self.carries.iter_mut().for_each(|c| *c = None);
    }

    /// Begin stage, element `e`: its sweep candidates at the guess, into
    /// its buffer.
    fn begin_task(&self, e: usize, ctx: &EvalCtx, guess: &[BodyState<f64>]) {
        let (a, b) = self.elem_states(e, guess);
        let law = self.elem_law(e, ctx.snow, &a, &b);
        let (h, decay) = Self::kelvin_clock(ctx, law.0);
        self.scan_into(e, ctx.snow, &a, &b, law, (h, &decay), &mut self.sweep_buf[e].lock().expect("sweep"));
    }

    /// Commit stage, element `e`: its evaluation (each element
    /// reuses its last residual's pass when at the same pose), its ring
    /// poses and section vertices at the accepted state, its rings'
    /// outline points and the region ahead. A ring's outline is across
    /// the chord between its neighbours, so the end rings read one pose
    /// of the neighbouring element.
    /// The raise lists and vertex buffers it refills are its own from two
    /// commits ago (applied in `imprint` since), for their allocations.
    fn commit_task(&self, e: usize, ctx: &EvalCtx, states: &[BodyState<f64>]) -> CommitOut {
        let nr = self.rings.len();
        let el = &self.elems[e];
        let (a, b) = self.elem_states(e, states);
        let mut col = Collect::default();
        {
            let (r, t, x) = std::mem::take(&mut *self.pending[e].lock().expect("raises"));
            (col.raises, col.tiles, col.xs) = (r, t, x);
            col.raises.clear();
            col.tiles.clear();
            col.xs.clear();
        }
        let ev = self.eval(e, ctx.snow, &a, &b, ctx.h, &self.sweeps[e], Some(&self.passes[e]), Some(&mut col));
        // The tiles its raises reach, made before they are applied.
        for (i, j, v) in col.raises.iter().copied().chain(col.xs.iter().map(|&(i, j, _)| (i, j, 1.0))) {
            let k = crate::snow::columns::tile_of(i, j);
            if v > 0.0 && col.tiles.last() != Some(&k) {
                col.tiles.push(k);
            }
        }
        let rel = Station::rel_log(&a, &b);
        let mut verts = std::mem::take(&mut *self.start_spare[e].lock().expect("start"));
        verts.resize_with(el.rings.len(), Vec::new);
        let mut poses = Vec::with_capacity(el.rings.len());
        for (ri, vs) in el.rings.clone().zip(verts.iter_mut()) {
            let (p, rot) = self.rings[ri].pose_rel(&a, &b, rel);
            poses.push(p);
            vs.clear();
            vs.extend(self.sections[ri].verts.iter().map(|v| p + rot.mul_vec(Vec3::new(0.0, v[0], v[1]))));
        }
        // Diagnostic (`COL_DUMP=t`): each frozen column's state and pressure
        // at the commit of time t, on stderr.
        static DUMP: std::sync::OnceLock<Option<f64>> = std::sync::OnceLock::new();
        if let Some(tt) = *DUMP.get_or_init(|| std::env::var("COL_DUMP").ok().and_then(|v| v.parse::<f64>().ok()))
            && (ctx.t - tt).abs() < 0.5 * ctx.h
        {
            let fr = self.sweeps[e].frame;
            let flat: Vec<Vec3> = verts.iter().flatten().map(|&q| fr.as_ref().map_or(q, |f| f.point(q))).collect();
            let guard = self.passes[e].read().expect("pass");
            if let Some(fr) = guard.frozen.as_ref() {
                let law = elem_pack(ctx.snow, &self.sweeps[e]).column_eval_at(self.settings.round, self.step_h);
                let mem = |x: f64, y: f64, z: f64| law.swept_memory(ctx.snow.surface(x, y) - z);
                let (pressed, memory) = (|x: f64, y: f64| ctx.snow.relief.pressed(x, y), |b: f64| law.swept_memory(b));
                let mut reader = ctx.snow.columns_of(self.sweeps[e].snow).reader_base(&mem, old_tracks(ctx.snow, &pressed, &memory));
                for ft in &fr.tris {
                    let pl = lower_plane(&flat, ft.t3);
                    for w in &fr.cols[ft.cols.0..ft.cols.1] {
                        let dv = w.zg - (pl[0] + pl[1] * w.x + pl[2] * w.y);
                        let (p, kp, ds) = if law.is_series() { law.kel_pressure_at(dv, w.m, w.kr, &law.cross(w.m)) } else { law.pressure_k_at(dv, w.m, w.kr, &law.cross(w.m)) };
                        let (_, st) = reader.get_st(w.ii, w.jj);
                        eprintln!("DUMP {e} {} {} {} {} {:.6e} {:.6e} {:.6e} {:.6e} {:.4e} {:.4e} {st}", w.ii, w.jj, ft.k, w.b.n(), dv, w.m, ds, w.kr, p, kp);
                    }
                }
            }
        }
        let pose = |ri: usize| -> Vec3 {
            if el.rings.contains(&ri) {
                return poses[ri - el.rings.start];
            }
            // Elements hold consecutive runs of rings.
            let f = if ri < el.rings.start { e - 1 } else { e + 1 };
            debug_assert!(self.elems[f].rings.contains(&ri));
            let (a, b) = self.elem_states(f, states);
            self.rings[ri].pose_rel(&a, &b, Station::rel_log(&a, &b)).0
        };
        let fr = self.sweeps[e].frame;
        let mut outline = Vec::with_capacity(2 * el.rings.len());
        for (ri, vs) in el.rings.clone().zip(&verts) {
            // Across the ski in plan: perpendicular to the ring-to-ring chord.
            let (p0, p1) = (pose(ri.saturating_sub(1)), pose((ri + 1).min(nr - 1)));
            let (ax, ay) = (p1.x - p0.x, p1.y - p0.y);
            let key = |q: &Vec3| q.y * ax - q.x * ay;
            // The first vertex with the least key, and with the greatest.
            let (mut lo, mut hi) = (vs[0], vs[0]);
            let (mut klo, mut khi) = (key(&lo), key(&hi));
            for q in vs.iter() {
                let k = key(q);
                if k < klo {
                    (lo, klo) = (*q, k);
                }
                if k > khi {
                    (hi, khi) = (*q, k);
                }
            }
            match &fr {
                // The anchors under the widest points (0024).
                Some(f) => {
                    outline.push(f.plan_depth(f.point(lo), &ctx.snow.terrain).0);
                    outline.push(f.plan_depth(f.point(hi), &ctx.snow.terrain).0);
                }
                None => {
                    outline.push([lo.x, lo.y]);
                    outline.push([hi.x, hi.y]);
                }
            }
        }
        // Where the element will stand next (its wet points' hull),
        // from this step's motion.
        let nv = self.sections[el.rings.start].len();
        let mut vv = Vec::with_capacity(el.rings.len() * nv);
        for ((ri, vs), &p) in el.rings.clone().zip(&verts).zip(&poses) {
            let d = self.ring_last[ri].map_or(Vec3::ZERO, |q| p - q);
            vv.extend(vs.iter().map(|&q| q + d));
        }
        let ahead = (vv.len() == el.rings.len() * nv).then(|| {
            hull(match &fr {
                Some(f) => {
                    // From the guess's depths (a step or two apart).
                    let vf: Vec<Vec3> = vv.iter().map(|&q| f.point(q)).collect();
                    let gpd = &self.sweeps[e].vpd;
                    let pd: Vec<([f64; 2], f64)> = vf
                        .iter()
                        .enumerate()
                        .map(|(k, &q)| match gpd.get(k) {
                            Some(&(g, _, d)) => f.plan_depth_from(q, &ctx.snow.terrain, d - (q.z - g.z)),
                            None => f.plan_depth(q, &ctx.snow.terrain),
                        })
                        .collect();
                    let mut out = Vec::new();
                    wet_points_frame_into(&vf, nv, f, &ctx.snow.terrain, relief_lift(ctx.snow), Some(&pd), &mut out);
                    out
                }
                None => wet_points(&vv, nv, &ctx.snow.terrain, relief_lift(ctx.snow)),
            })
        });
        (ev, col, poses, verts, outline, ahead)
    }

    /// The snow's frame for an element at poses `a`, `b` (`slope_frame`,
    /// 0024): a uniform slope's own; on curved terrain the frame of the
    /// normal under the element's centre; `None` on level snow.
    fn frame_at(&self, snow: &Snow, a: &BodyState<f64>, b: &BodyState<f64>) -> Option<Frame> {
        if !self.settings.slope_frame {
            return None;
        }
        // `COL_ELEM_FRAME`: a uniform slope computed as curved terrain (a
        // check of that path against the slope's closed forms).
        static ELEM: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if snow.terrain.is_affine() && !*ELEM.get_or_init(|| std::env::var("COL_ELEM_FRAME").is_ok()) {
            return Frame::of(&snow.terrain);
        }
        let c = (a.x + b.x) * 0.5;
        Frame::at(&snow.terrain, c.x, c.y)
    }

    fn elem_states(&self, e: usize, states: &[BodyState<f64>]) -> (BodyState<f64>, BodyState<f64>) {
        let n = self.elems[e].node;
        (states[self.nodes[n]], states[self.nodes[n + 1]])
    }

    /// Snow force on the whole ski without friction, and the friction load
    /// N, at `states` (for prescribed-motion benches).
    pub fn snow_force(&self, snow: &Snow, states: &[BodyState<f64>]) -> (Vec3, f64) {
        self.snow_force_h(snow, states, 0.0)
    }
    /// [`Self::snow_force`] at the end of a step of `h` (s) from the last
    /// commit: with the crush front's momentum (0021) where it is on.
    pub fn snow_force_h(&self, snow: &Snow, states: &[BodyState<f64>], h: f64) -> (Vec3, f64) {
        let (mut f, mut n) = (Vec3::ZERO, 0.0);
        for e in 0..self.elems.len() {
            let (a, b) = self.elem_states(e, states);
            let sw = self.scan(e, snow, &a, &b);
            let ev = self.eval(e, snow, &a, &b, h, &sw, None, None);
            f += ev.force;
            n += ev.load;
        }
        (f, n)
    }

    /// Per ring: its point, and the snow force on it without friction and
    /// that force's moment about the point (for benches).
    pub fn ring_wrenches(&self, snow: &Snow, states: &[BodyState<f64>]) -> Vec<(Vec3, Vec3, Vec3)> {
        let mut out = Vec::new();
        for e in 0..self.elems.len() {
            let (a, b) = self.elem_states(e, states);
            let sw = self.scan(e, snow, &a, &b);
            let ev = self.eval(e, snow, &a, &b, 0.0, &sw, None, None);
            for (r, ri) in self.elems[e].rings.clone().enumerate() {
                let (p, _) = self.rings[ri].pose(&a, &b);
                out.push((p, ev.ring_force[r], ev.ring_moment[r]));
            }
        }
        out
    }

    /// Snow force by section face (diagnostics; no sweep-only columns).
    pub fn face_forces(&self, snow: &Snow, states: &[BodyState<f64>]) -> Vec<Vec3> {
        let mut col = Collect::default();
        for e in 0..self.elems.len() {
            let (a, b) = self.elem_states(e, states);
            let sw = self.scan(e, snow, &a, &b);
            self.eval(e, snow, &a, &b, 0.0, &sw, None, Some(&mut col));
        }
        col.face
    }

    /// The columns the lower creases of element `e` swept between the last
    /// commit and the poses `a`, `b`, each with its deepest swept sinkage
    /// and where on the sweep that was, and the plan boxes of the sweeps.
    fn scan(&self, e: usize, snow: &Snow, a: &BodyState<f64>, b: &BodyState<f64>) -> Sweep {
        let mut sw = Sweep::default();
        let law = self.elem_law(e, snow, a, b);
        let decay = self.decay.get(law.0 as usize).cloned().unwrap_or_default();
        // (The tables are this step's, from begin_step.)
        self.scan_into(e, snow, a, b, law, (self.step_h, &decay), &mut sw);
        sw
    }
    /// The element's snow for the step at node poses `a`, `b`: its grid and,
    /// where it differs from its class's pack, its law. Without state
    /// fields, its class (0028) and a top at the depth under its centre
    /// (0028, two layers). Under state fields (0030), the state at its
    /// centre and its law (kept from last step's for the same state bit for
    /// bit, its top's table shared for the same density: [`state::law`]),
    /// and the band its last commit chose, or its law's before any.
    ///
    /// [`state::law`]: crate::snow::state::law
    #[allow(clippy::type_complexity)]
    fn elem_law(&self, e: usize, snow: &Snow, a: &BodyState<f64>, b: &BodyState<f64>) -> (u8, Option<crate::snow::state::State>, Option<Snowpack>) {
        let (cx, cy) = (0.5 * (a.x.x + b.x.x), 0.5 * (a.x.y + b.x.y));
        match &snow.state {
            None => {
                let k = Self::class_of(snow, a, b);
                (k, None, snow.pack_at(k, cx, cy))
            }
            Some(f) => {
                let st = f.at(cx, cy);
                let prev = &self.sweeps[e];
                let pack = crate::snow::state::law(&st, &snow.pack, prev.state.as_ref().zip(prev.pack.as_ref()));
                let k = match self.next_band.get(e) {
                    Some(&k) if (k as usize) < snow.grid_count() => k,
                    _ => snow.band_of(&pack),
                };
                (k, Some(st), Some(pack))
            }
        }
    }
    /// The step's length and, under the series element (decision 0022),
    /// the Kelvin strains' decay by stamp for forces at the step's end.
    fn kelvin_clock(ctx: &EvalCtx, k: u8) -> (f64, Decay) {
        let pack = ctx.snow.grid_pack(k);
        let decay = if pack.series { ctx.snow.columns_of(k).decay_table(ctx.t, pack) } else { Decay::default() };
        (ctx.h, decay)
    }
    /// The snow class of an element with node poses `a`, `b` (0028): the
    /// class at its centre.
    #[inline]
    fn class_of(snow: &Snow, a: &BodyState<f64>, b: &BodyState<f64>) -> u8 {
        if snow.map.is_none() { 0 } else { snow.class_at(0.5 * (a.x.x + b.x.x), 0.5 * (a.x.y + b.x.y)) }
    }
    /// A column's memory δ_p and, under the series element, its Kelvin
    /// strain decayed to the step's end, E·x₀ (else its reload stiffness).
    #[inline]
    fn column_state(reader: &mut crate::snow::columns::Reader, law: &ColumnEval, reload: &crate::snow::columns::Reload, decay: &Decay, ii: i64, jj: i64) -> (f64, f64) {
        if law.is_series() {
            let (m, _, ks, x) = reader.get_kx(ii, jj);
            (m, if x > 0.0 { x as f64 * decay.of(ks) } else { 0.0 })
        } else {
            let (m, st) = reader.get_st(ii, jj);
            (m, if m > 0.0 { law.ke * reload.of(st) } else { law.ke })
        }
    }
    /// [`ColumnContact::scan`] into `sw`, reusing its allocations, with the
    /// step's [`Self::kelvin_clock`].
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::type_complexity)]
    fn scan_into(&self, e: usize, snow: &Snow, a: &BodyState<f64>, b: &BodyState<f64>, law: (u8, Option<crate::snow::state::State>, Option<Snowpack>), clock: (f64, &Decay), sw: &mut Sweep) {
        let k = law.0;
        let el = &self.elems[e];
        let mut cands = std::mem::take(&mut sw.map);
        cands.clear();
        sw.row0 = 0;
        sw.rows.clear();
        sw.runs.clear();
        sw.cands.clear();
        sw.bounds = [0; 4];
        sw.patches.clear();
        sw.vz.clear();
        sw.vpd.clear();
        sw.frame = self.frame_at(snow, a, b);
        sw.snow = k;
        (sw.state, sw.pack) = (law.1, law.2);
        if !self.settings.step_sweep || !el.rings.clone().all(|ri| self.start[ri].is_some()) {
            sw.map = cands;
            return;
        }
        // On a slope (0024) the sweep is found in the snow's frame: the
        // poses and the start there, each column at its anchor (surface
        // z = 0), the edges' plan quads through the anchor map. That map
        // is affine, so a column's place on a quad, (s, t), is the same in
        // plan as in the frame. On curved terrain the map is not affine:
        // a column's place on a quad is found in the frame's plane, at its
        // anchor.
        let fr = sw.frame;
        let own = sw.pack.clone();
        let pack = own.as_ref().unwrap_or_else(|| snow.pack_of(k));
        // The reload by age as last set (begin_step follows the scan).
        let reload_owned;
        let reload = match self.reload.get(k as usize) {
            Some(r) => r,
            None => {
                reload_owned = crate::snow::columns::Reload::default();
                &reload_owned
            }
        };
        let cols = snow.columns_of(k);
        let z0 = |x: f64, y: f64| snow.terrain.height(x, y);
        let slack = snow.terrain.curvature_bound();
        let lift = relief_lift(snow);
        let law = pack.column_eval_at(self.settings.round, clock.0);
        let mem = |x: f64, y: f64, z: f64| law.swept_memory(snow.surface(x, y) - z);
        let (pressed, memory) = (|x: f64, y: f64| snow.relief.pressed(x, y), |b: f64| law.swept_memory(b));
        let mut reader = cols.reader_base(&mem, old_tracks(snow, &pressed, &memory));
        let nr = el.rings.len();
        let nv = self.sections[el.rings.start].len();
        let mut vv = Buf::<Vec3>::take();
        let mut lower = Buf::<bool>::take();
        let mut outn = Buf::<Vec3>::take();
        for ri in el.rings.clone() {
            let (p, r) = self.rings[ri].pose(a, b);
            let (p, r) = match &fr {
                Some(f) => (f.point(p), f.rot(&r)),
                None => (p, r),
            };
            let rv = r.val();
            let sec = &self.sections[ri];
            for (v, n) in sec.verts.iter().zip(&sec.normals) {
                vv.push(p + r.mul_vec(Vec3::new(0.0, v[0], v[1])));
                lower.push(rv.m[2][1] * n[0] + rv.m[2][2] * n[1] < 0.0);
                outn.push(rv.mul_vec(Vec3::new(0.0, n[0], n[1])));
            }
        }
        let vi = |r: usize, k: usize| r * nv + k;
        // Where the element's faces lie below the surface at the guess and
        // at the start: the columns its faces sweep within the step lie
        // within `SWEEP_MARGIN` of their hull. With the guess's alone, a
        // skid lost the band its edge plowed between one step's end and the
        // next (22 mm a step at 45 m/s, 30° slip: the golden skid's track
        // was up to 1.4 mm too shallow over most of its columns), and a
        // touchdown or lift-off missed the start's side. Found 2026-12-10
        // on the wave scenarios, where the old every-vertex rule on curved
        // terrain had covered it (0014).
        let (mut wet, mut shape) = (Buf::<[f64; 2]>::take(), Buf::<[f64; 2]>::take());
        // The start's vertices (in the frame, if any), and in a frame each
        // vertex's anchor and depth, solved once for the scan: the swept
        // edges' corners are these vertices, each shared by several edges.
        let mut sv = Buf::<Vec3>::take();
        sv.extend(el.rings.clone().flat_map(|ri| self.start[ri].as_deref().unwrap_or_default().iter().map(|&q| fr.as_ref().map_or(q, |f| f.point(q)))));
        let (mut vpd, mut spd) = (Buf::<([f64; 2], f64)>::take(), Buf::<([f64; 2], f64)>::take());
        if let Some(f) = &fr {
            vpd.extend(vv.iter().map(|&q| f.plan_depth(q, &snow.terrain)));
            // The start from the guess's depths (a step apart).
            spd.extend(sv.iter().zip(vv.iter().zip(vpd.iter())).map(|(&q, (g, &(_, d)))| f.plan_depth_from(q, &snow.terrain, d - (q.z - g.z))));
            sw.vpd.extend(vv.iter().zip(vpd.iter()).map(|(&q, &(p, d))| (q, p, d)));
        }
        let vz = (!snow.terrain.is_affine()).then_some(&mut sw.vz);
        match &fr {
            Some(f) => wet_points_frame_into(&vv, nv, f, &snow.terrain, lift, Some(&vpd), &mut wet),
            None => wet_points_into(&vv, nv, &snow.terrain, lift, &mut wet, vz),
        }
        {
            let mut ws = Buf::<[f64; 2]>::take();
            match &fr {
                Some(f) => wet_points_frame_into(&sv, nv, f, &snow.terrain, lift, Some(&spd), &mut ws),
                None => wet_points_into(&sv, nv, &snow.terrain, lift, &mut ws, None),
            }
            wet.extend(ws.iter().copied());
        }
        hull_into(&mut wet, &mut shape);
        let reach = SWEEP_MARGIN;
        let patches = &mut sw.patches;
        let at0 = |r: usize, k: usize| sv[r * nv + k];
        // Outward normals of the two triangles of each quad (j, k), as the
        // f64 pass splits it ([A, B, C], [A, C, D] with A = (j, k),
        // B = (j, k+1), C = (j+1, k+1), D = (j+1, k)), at the guess and at
        // the start.
        let mut tn = Buf::filled((nr - 1) * nv, [[Vec3::ZERO; 2]; 2]);
        for j in 0..nr - 1 {
            for k in 0..nv {
                let k1 = (k + 1) % nv;
                let o = outn[vi(j, k)];
                let orient = |n: Vec3| if n.dot(o) < 0.0 { -n } else { n };
                for (w, q) in [(0, &(|r: usize, m: usize| vv[vi(r, m)]) as &dyn Fn(usize, usize) -> Vec3), (1, &at0)] {
                    let (a_, b_, c_, d_) = (q(j, k), q(j, k1), q(j + 1, k1), q(j + 1, k));
                    tn[j * nv + k][w] = [orient((b_ - a_).cross(c_ - a_)), orient((c_ - a_).cross(d_ - a_))];
                }
            }
        }
        // The swept edges: every mesh edge (along the ski, across it on a
        // ring, the quad diagonals) with its adjacent triangles. The bottom
        // of the swept volume is the start pose (in memory), the end pose
        // (plain columns) and the patches these edges sweep. Under
        // translation only an edge whose two triangles lie on opposite
        // sides of the motion (a silhouette) can be on that bottom.
        let mode = sweep_edges();
        let mut edges = Buf::<SweptEdge>::take();
        let (mut scans, mut spans) = (Buf::<EdgeScan>::take(), Buf::<(bool, i64, i64, i64)>::take());
        let (mut visits, mut jrange) = (0u64, (i64::MAX, i64::MIN));
        for j in 0..nr {
            for k in 0..nv {
                let (k1, km) = ((k + 1) % nv, (k + nv - 1) % nv);
                let strip = |jj: usize, kk: usize, t: usize| Some((jj * nv + kk, t));
                if j + 1 < nr {
                    edges.push(((j, k), (j + 1, k), [strip(j, k, 1), strip(j, km, 0)]));
                    if matches!(mode, SweepEdges::All | SweepEdges::Silhouette) {
                        edges.push(((j, k), (j + 1, k1), [strip(j, k, 0), strip(j, k, 1)]));
                    }
                }
                if matches!(mode, SweepEdges::All | SweepEdges::Silhouette) {
                    let below = if j > 0 { strip(j - 1, k, 1) } else { None };
                    let above = if j + 1 < nr { strip(j, k, 0) } else { None };
                    edges.push(((j, k), (j, k1), [above, below]));
                }
            }
        }
        for &((ja, ka), (jb, kb), adj) in edges.iter() {
            let mut tri_buf = [[Vec3::ZERO; 2]; 2];
            let mut nt = 0;
            for &(q, t) in adj.iter().flatten() {
                tri_buf[nt] = [tn[q][0][t], tn[q][1][t]];
                nt += 1;
            }
            let tris = &tri_buf[..nt];
            // Only edges of triangles facing down (at the guess or start).
            if mode == SweepEdges::Lines {
                if !(lower[vi(ja, ka)] || lower[vi(ja, (ka + nv - 1) % nv)]) {
                    continue;
                }
            } else if !tris.iter().any(|n| n[0].z < 0.0 || n[1].z < 0.0) {
                continue;
            }
            let (a0, b0, a1, b1) = (at0(ja, ka), at0(jb, kb), vv[vi(ja, ka)], vv[vi(jb, kb)]);
            if matches!(mode, SweepEdges::Silhouette | SweepEdges::SilLines) && tris.len() == 2 {
                // Each face's travel along its own normal: a face moving
                // within `SIL_TOL` of its own plane is tangent to the
                // motion, and the edge between it and any other face cuts
                // no deeper than that below the start and end poses.
                let m = ((a1 - a0) + (b1 - b0)) * 0.5;
                let along = |n: Vec3| n.dot(m) / n.norm().max(1e-300);
                let side = |w: usize| {
                    let (d0, d1) = (along(tris[0][w]), along(tris[1][w]));
                    (d0 > SIL_TOL && d1 < -SIL_TOL) || (d0 < -SIL_TOL && d1 > SIL_TOL)
                };
                if !side(0) && !side(1) {
                    continue;
                }
            }
            let corners = [a0, b0, a1, b1];
            // Each corner's anchor and depth (along the axis in a frame).
            let cpd = match &fr {
                Some(_) => [spd[vi(ja, ka)], spd[vi(jb, kb)], vpd[vi(ja, ka)], vpd[vi(jb, kb)]],
                None => corners.map(|q| ([q.x, q.y], z0(q.x, q.y) - q.z)),
            };
            if cpd.iter().all(|c| c.1 + slack * 1e-2 + lift <= pack.elastic_limit()) {
                continue;
            }
            let pts = cpd.map(|c| c.0);
            let within = shape.len() >= 3 && pts.iter().all(|&q| (0..shape.len()).all(|m| inside_edge(shape[m], shape[(m + 1) % shape.len()], q) + reach >= 0.0));
            if !within {
                // A patch is read in plan as z₀ − z (`swept_memory`). In a
                // frame each corner goes at its anchor, its depth along the
                // axis below the surface there: on a uniform slope z₀ is
                // affine, so the patch's depth at any column is its depth
                // along the normal, exactly; on curved terrain to within
                // the surface's departure from its chord over the patch
                // (κL²/8: 7 µm over 20 mm on the 6.9 m crest).
                patches.push(match &fr {
                    Some(_) => std::array::from_fn(|m| [pts[m][0], pts[m][1], z0(pts[m][0], pts[m][1]) - cpd[m].1]),
                    None => corners.map(|q| [q.x, q.y, q.z]),
                });
            }
            let clipped;
            let under: &[[f64; 2]] = if within {
                &pts
            } else if shape.is_empty() {
                &[]
            } else {
                clipped = clip_convex(hull(pts.to_vec()), &shape, reach);
                &clipped
            };
            // The plan map once per edge (`invert_bilinear`'s operations),
            // and the edge's columns as spans, in `hull_cells`' order.
            let inv = match &fr {
                Some(f) if !f.affine => Bilinear::new([a0.x, a0.y], [b0.x, b0.y], [a1.x, a1.y], [b1.x, b1.y]),
                _ => Bilinear::new(pts[0], pts[1], pts[2], pts[3]),
            };
            let s0 = spans.len();
            hull_spans(under, cols.cell(), None, 0.0, |o, line, a, b| {
                spans.push((o == 0, line, a, b));
                visits += (b - a + 1) as u64;
                let (j0, j1) = if o == 0 { (a, b) } else { (line, line) };
                jrange = (jrange.0.min(j0), jrange.1.max(j1));
            });
            scans.push(EdgeScan { ja, ka, jb, kb, z: [a0.z, b0.z, a1.z, b1.z], inv, spans: (s0, spans.len()) });
        }
        crate::stats::count(crate::stats::N_SWEEP_VISITS, visits);
        // A column under an edge is a candidate if the edge sweeps it below
        // its memory; each keeps its deepest sweep (the first on a tie).
        let mut visit = |sc: &EdgeScan, ii: i64, jj: i64| -> Option<Cand> {
            let (x, y) = cols.centre(ii, jj);
            let (s, t, zg) = match &fr {
                None => {
                    let (s, t) = sc.inv.invert(x, y)?;
                    (s, t, z0(x, y))
                }
                Some(f) if f.affine => {
                    let (s, t) = sc.inv.invert(x, y)?;
                    (s, t, 0.0)
                }
                Some(f) => {
                    let q = f.anchor3(x, y, z0(x, y));
                    let (s, t) = sc.inv.invert(q.x, q.y)?;
                    (s, t, q.z)
                }
            };
            // The relief's rise along the column's axis (0025).
            let zg = if snow.relief.is_none() { zg } else { zg + snow.relief.height(x, y) };
            let [za0, zb0, za1, zb1] = sc.z;
            let z = (1.0 - s) * (1.0 - t) * za0 + s * (1.0 - t) * zb0 + (1.0 - s) * t * za1 + s * t * zb1;
            let bd = zg - z;
            // A memory is never negative: no read where nothing is left.
            let xe = if law.is_series() {
                if bd <= 0.0 {
                    return None;
                }
                let (m, xe) = Self::column_state(&mut reader, &law, reload, clock.1, ii, jj);
                law.kel_sweeps(bd, m, xe)?;
                xe
            } else {
                let pb = plastic(pack, bd);
                if pb <= 0.0 || pb <= reader.get(ii, jj) {
                    return None;
                }
                0.0
            };
            Some(Cand { b: bd, xe, ja: sc.ja, ka: sc.ka, jb: sc.jb, kb: sc.kb, sigma: s, tau: t })
        };
        // (A first candidate below −∞, or NaN, keeps −∞ as its depth.)
        let first = |cand: Cand| if cand.b > f64::NEG_INFINITY { cand } else { Cand { b: f64::NEG_INFINITY, ..cand } };
        let keep = |slot: &mut Option<Cand>, cand: Cand| match slot {
            None => *slot = Some(first(cand)),
            Some(ent) => {
                if cand.b > ent.b {
                    *ent = cand;
                }
            }
        };
        let cells = |&(along, line, a, b): &(bool, i64, i64, i64)| (a..=b).map(move |s| if along { (line, s) } else { (s, line) });
        // Each row's span over all edges: the candidates go into a band
        // of rows, dense within each span, so none is hashed or sorted
        // (the 45 m/s skid sweeps 10⁵ columns a step). A sparse sweep (a
        // span mostly empty) keeps the map.
        let nrow = if jrange.0 <= jrange.1 { (jrange.1 - jrange.0 + 1) as usize } else { 0 };
        let mut band = Buf::filled(nrow, (i64::MAX, i64::MIN, 0usize));
        for &(along, line, a, b) in spans.iter() {
            if along {
                for jj in a..=b {
                    let r = &mut band[(jj - jrange.0) as usize];
                    (r.0, r.1) = (r.0.min(line), r.1.max(line));
                }
            } else {
                let r = &mut band[(line - jrange.0) as usize];
                (r.0, r.1) = (r.0.min(a), r.1.max(b));
            }
        }
        let mut size = 0usize;
        for r in band.iter_mut() {
            r.2 = size;
            if r.0 <= r.1 {
                size += (r.1 - r.0 + 1) as usize;
            }
        }
        // The candidates in (jj, ii) order into the sweep's rows and runs
        // of consecutive columns.
        let emit = |sw: &mut Sweep, prev: &mut Option<(i64, i64)>, jj: i64, ii: i64, c: Cand| {
            let r = (jj - sw.row0) as usize;
            if *prev == Some((jj, ii - 1)) {
                sw.runs.last_mut().expect("run").1 = ii;
            } else {
                if sw.rows[r].1 == 0 {
                    sw.rows[r].0 = sw.runs.len();
                }
                sw.runs.push((ii, ii, sw.cands.len()));
            }
            sw.rows[r].1 = sw.runs.len();
            sw.cands.push(c);
            sw.bounds[0] = sw.bounds[0].min(ii);
            sw.bounds[1] = sw.bounds[1].max(ii);
            *prev = Some((jj, ii));
        };
        let start = |sw: &mut Sweep, jlo: i64, jhi: i64| {
            sw.row0 = jlo;
            sw.rows.resize((jhi - jlo + 1) as usize, (0, 0));
            sw.bounds = [i64::MAX, i64::MIN, jlo, jhi];
        };
        let mut prev = None;
        // One loop for both stores, so that `visit` has one call site.
        // The band holds, per column, 1 + the index of its candidate in
        // `pool` (0: none): 4 bytes a slot to clear, not a candidate's 72.
        let in_band = size as u64 <= 2 * visits + 4096;
        let mut dense = if in_band { Buf::filled(size, 0u32) } else { Buf::take() };
        let mut pool = Buf::<Cand>::take();
        for sc in scans.iter() {
            for sp in &spans[sc.spans.0..sc.spans.1] {
                for (ii, jj) in cells(sp) {
                    if let Some(c) = visit(sc, ii, jj) {
                        if in_band {
                            let r = &band[(jj - jrange.0) as usize];
                            let slot = &mut dense[r.2 + (ii - r.0) as usize];
                            if *slot == 0 {
                                pool.push(first(c));
                                *slot = pool.len() as u32;
                            } else {
                                let ent = &mut pool[*slot as usize - 1];
                                if c.b > ent.b {
                                    *ent = c;
                                }
                            }
                        } else {
                            let mut slot = cands.get(&(ii, jj)).copied();
                            keep(&mut slot, c);
                            cands.insert((ii, jj), slot.expect("kept"));
                        }
                    }
                }
            }
        }
        if in_band {
            let filled = |r: &(i64, i64, usize)| r.0 <= r.1 && dense[r.2..r.2 + (r.1 - r.0 + 1) as usize].iter().any(|&k| k != 0);
            let (Some(rlo), Some(rhi)) = (band.iter().position(filled), band.iter().rposition(filled)) else {
                crate::stats::count(crate::stats::N_SWEEP_CANDS, 0);
                sw.map = cands;
                return;
            };
            start(sw, jrange.0 + rlo as i64, jrange.0 + rhi as i64);
            // Row by row, as `emit` would put them: each run of filled
            // slots one run.
            let mut n = 0u64;
            for (r, &(i0, i1, o)) in band.iter().enumerate().take(rhi + 1).skip(rlo) {
                if i0 > i1 {
                    continue;
                }
                let row = &dense[o..o + (i1 - i0 + 1) as usize];
                let rr = (jrange.0 + r as i64 - sw.row0) as usize;
                let mut k = 0;
                while k < row.len() {
                    if row[k] == 0 {
                        k += 1;
                        continue;
                    }
                    let (k0, c0) = (k, sw.cands.len());
                    while let Some(&q) = row.get(k).filter(|&&q| q != 0) {
                        sw.cands.push(pool[q as usize - 1]);
                        k += 1;
                    }
                    if sw.rows[rr].1 == 0 {
                        sw.rows[rr].0 = sw.runs.len();
                    }
                    let (a, b) = (i0 + k0 as i64, i0 + k as i64 - 1);
                    sw.runs.push((a, b, c0));
                    sw.rows[rr].1 = sw.runs.len();
                    sw.bounds[0] = sw.bounds[0].min(a);
                    sw.bounds[1] = sw.bounds[1].max(b);
                    n += (k - k0) as u64;
                }
            }
            crate::stats::count(crate::stats::N_SWEEP_CANDS, n);
            sw.map = cands;
            return;
        }
        crate::stats::count(crate::stats::N_SWEEP_CANDS, cands.len() as u64);
        let mut keys = Buf::<(i64, i64)>::take();
        keys.extend(cands.keys().map(|&(ii, jj)| (jj, ii)));
        keys.sort_unstable();
        let (Some(&(jlo, _)), Some(&(jhi, _))) = (keys.first(), keys.last()) else {
            sw.map = cands;
            return;
        };
        start(sw, jlo, jhi);
        for &(jj, ii) in keys.iter() {
            emit(sw, &mut prev, jj, ii, cands[&(ii, jj)]);
        }
        sw.map = cands;
    }

    /// The f64 pass of element `e` at ring poses `pv`, `rvs` and vertices
    /// `vv`: the lower triangles with columns in contact, each with the
    /// pressure moments of its plain columns and the list of its columns
    /// to evaluate over T (swept, near a crease), and the plain columns'
    /// raises.
    #[allow(clippy::too_many_arguments)]
    fn f64_pass(&self, e: usize, snow: &Snow, h: f64, sw: &Sweep, pv: &[Vec3], rvs: &[crate::math::Mat3], vv: &[Vec3], creases: &[Vec<(usize, [f64; 5])>], out: &mut Pass, mut rec: Option<&mut Frozen>, strips: std::ops::Range<usize>) {
        // Recording: reach FREEZE_MARGIN further into the air.
        let mg = if rec.is_some() { freeze_margin() } else { 0.0 };
        out.tris.clear();
        out.swept.clear();
        out.rel.clear();
        out.raises.clear();
        out.kraises.clear();
        out.braises.clear();
        out.ncols = 0;
        out.max_sink = 0.0;
        let el = &self.elems[e];
        let first_ring = el.rings.start;
        let pack = elem_pack(snow, sw);
        let (reload, decay) = (&self.reload[sw.snow as usize], &self.decay[sw.snow as usize]);
        let law = pack.column_eval_at(self.settings.round, self.step_h);
        let series = law.is_series();
        let topw = law.has_top();
        let cols = snow.columns_of(sw.snow);
        let c = cols.cell();
        let nr = el.rings.len();
        let nv = self.sections[first_ring].len();
        let vi = |r: usize, k: usize| r * nv + k;
        let z0 = |x: f64, y: f64| snow.terrain.height(x, y);
        let affine = snow.terrain.is_affine();
        let slack = snow.terrain.curvature_bound();
        // In a frame the vertices are in the snow's frame (0024): on a
        // uniform slope the surface is z' = 0 and a column's anchor
        // (x', y') = A·(x − o); on curved terrain an anchor is R·(s − o),
        // and a vertex's depth and anchor are solved for along the axis.
        let fr = sw.frame;
        let pd: Vec<([f64; 2], f64)> = match &fr {
            Some(f) => vv
                .iter()
                .enumerate()
                .map(|(k, &q)| match sw.vpd.get(k) {
                    Some(&(g, p, d)) if g.x.to_bits() == q.x.to_bits() && g.y.to_bits() == q.y.to_bits() && g.z.to_bits() == q.z.to_bits() => (p, d),
                    // From the guess's depth, less the vertex's rise along
                    // the axis since.
                    Some(&(g, _, d)) => f.plan_depth_from(q, &snow.terrain, d - (q.z - g.z)),
                    None => f.plan_depth(q, &snow.terrain),
                })
                .collect(),
            None => Vec::new(),
        };
        let half = 0.5 * self.settings.crease_filter * c;
        let mem = |x: f64, y: f64, z: f64| law.swept_memory(snow.surface(x, y) - z);
        let (pressed, memory) = (|x: f64, y: f64| snow.relief.pressed(x, y), |b: f64| law.swept_memory(b));
        let mut reader = cols.reader_base(&mem, old_tracks(snow, &pressed, &memory));
        static ALL_DUAL: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let all_dual = *ALL_DUAL.get_or_init(|| std::env::var("COL_ALL_DUAL").is_ok());
        // Depth of each vertex below the undisturbed surface.
        let dz: Vec<f64> = vv
            .iter()
            .enumerate()
            .map(|(k, q)| {
                if fr.is_some() {
                    return pd[k].1;
                }
                let h = match sw.vz.get(k) {
                    Some(&[x, y, h]) if x.to_bits() == q.x.to_bits() && y.to_bits() == q.y.to_bits() => h,
                    _ => z0(q.x, q.y),
                };
                h - q.z
            })
            .collect();
        // The block strides ([`Blk`]): decided by the step's first full
        // pass, the largest odd k ≤ `coarse` at which a face's depth changes
        // by no more than d_max/`coarse_res` across a block,
        // |∇d|·k·c ≤ d_max/N, d_max the element's deepest vertex. Not under
        // the crease filter or the dual check, nor with no depth below the
        // surface.
        let decide = !out.strides_set;
        if decide {
            out.strides.clear();
            out.strides.resize((nr - 1) * nv * 2, 1);
            out.strides_set = true;
        }
        // At most 7: a block's mask holds its k² columns in a u64.
        let kmax = (self.settings.coarse | 1).min(7);
        // With relief (0025), the depth below the snow's own surface at the
        // vertices: the faces' contact depth scale, for the tolerance.
        let rel = !snow.relief.is_none();
        let lift = relief_lift(snow);
        let dmax_el = if rel {
            dz.iter().enumerate().fold(f64::NEG_INFINITY, |m, (k, &x)| {
                let p = if fr.is_some() { pd[k].0 } else { [vv[k].x, vv[k].y] };
                m.max(x + snow.relief.height(p[0], p[1]))
            })
        } else {
            dz.iter().fold(f64::NEG_INFINITY, |m, &x| m.max(x))
        };
        let coarse_ok = decide && kmax > 1 && half == 0.0 && !all_dual && dmax_el > 0.0;
        let tol = dmax_el / self.settings.coarse_res;
        let moved = cols.moved();
        // The blocks' memory test (below); `COL_SPREAD=0` skips it, to
        // compare.
        static SPREAD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let spread_ok = *SPREAD.get_or_init(|| std::env::var("COL_SPREAD").as_deref() != Ok("0"));
        // Crushing friction: travel since the last commit.
        let travel = |r: usize| -> Option<Vec3> { self.ring_last[first_ring + r].map(|q0| pv[r] - fr.as_ref().map_or(q0, |f| f.point(q0))) };
        // The crush front's momentum (0021): only with a travel to give
        // the faces a speed.
        let inert_pack = self.settings.inertia && pack.front_density() > 0.0;
        let rho_star = pack.front_density();
        // Recording: every lower triangle of each strip with its plan box,
        // for the depth of columns near a crease (`FCol`).
        let band = crease_band();
        let inv_c = 1.0 / c;
        let (mut nrows, mut nvisits) = (0u64, 0u64);
        // Per block of a band of rows: columns, Σi, Σj, mask (`Blk`), and
        // whether it holds a column swept this step.
        let mut blocks: Vec<(i64, i64, i64, u64, bool)> = Vec::new();
        let mut strip_lower: Vec<(u32, [f64; 4])> = rec.as_deref_mut().map(|r| std::mem::take(&mut r.strip_lower)).unwrap_or_default();
        for j in strips {
            let tr_v = match (travel(j), travel(j + 1)) {
                (Some(x), Some(y)) => Some((x + y) * 0.5),
                _ => None,
            };
            if let Some(r) = rec.as_deref_mut() {
                strip_lower.clear();
                for k in 0..nv {
                    let k1 = (k + 1) % nv;
                    let quad = [vi(j, k), vi(j, k1), vi(j + 1, k1), vi(j + 1, k)];
                    let sec = &self.sections[first_ring + j];
                    let outn = rvs[j].mul_vec(Vec3::new(0.0, sec.normals[k][0], sec.normals[k][1]));
                    for tri in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] {
                        let mut t3 = tri;
                        let n = (vv[t3[1]] - vv[t3[0]]).cross(vv[t3[2]] - vv[t3[0]]);
                        let n = if n.dot(outn) < 0.0 {
                            t3.swap(1, 2);
                            -n
                        } else {
                            n
                        };
                        if n.z >= -1e-9 * n.norm() || n.z.is_nan() {
                            continue;
                        }
                        let bx = t3.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, &i| [b[0].min(vv[i].x), b[1].max(vv[i].x), b[2].min(vv[i].y), b[3].max(vv[i].y)]);
                        strip_lower.push((r.lower.len() as u32, bx));
                        r.lower.push(t3);
                    }
                }
            }
            for k in 0..nv {
                let k1 = (k + 1) % nv;
                let quad = [vi(j, k), vi(j, k1), vi(j + 1, k1), vi(j + 1, k)];
                // The quad's two edges along the ski (creases), in plan.
                let crease_lines = [(vv[quad[0]], vv[quad[3]]), (vv[quad[1]], vv[quad[2]])];
                // The whole face above the surface (by the terrain's
                // curvature bound over its extent): no triangle of it
                // can touch.
                let dq = quad.iter().fold(f64::NEG_INFINITY, |m, &i| m.max(dz[i]));
                // The span only matters on curved terrain (slack·sq² is 0
                // on a plane, whatever the span).
                let sq = if slack > 0.0 { (1..4).fold(0.0_f64, |m, i| m.max((vv[quad[i]] - vv[quad[0]]).norm())) } else { 0.0 };
                if dq + slack * sq * sq + mg + lift <= 0.0 {
                    continue;
                }
                // Outward normal of face k at ring j (for orientation).
                let sec = &self.sections[first_ring + j];
                let outn = rvs[j].mul_vec(Vec3::new(0.0, sec.normals[k][0], sec.normals[k][1]));
                for (t, tri) in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]].into_iter().enumerate() {
                    let mut t3 = tri;
                    let nval = (vv[t3[1]] - vv[t3[0]]).cross(vv[t3[2]] - vv[t3[0]]);
                    let nval = if nval.dot(outn) < 0.0 {
                        t3.swap(1, 2);
                        -nval
                    } else {
                        nval
                    };
                    let nl = nval.norm();
                    if nval.z >= -1e-9 * nl || nval.z.is_nan() {
                        continue;
                    }
                    let q = [vv[t3[0]], vv[t3[1]], vv[t3[2]]];
                    // (Raised by the relief's highest rise: the bounds and
                    // the rows' clip below take a face that high as wet.)
                    let d = t3.map(|i| dz[i] + mg + lift);
                    let dmax = d.iter().fold(f64::NEG_INFINITY, |m, &x| m.max(x));
                    let span = if slack > 0.0 { (q[1] - q[0]).norm().max((q[2] - q[0]).norm()) } else { 0.0 };
                    if dmax + slack * span * span <= 0.0 {
                        continue;
                    }
                    // The plan triangle: of the anchors under it on a slope
                    // (an affine map of the frame's, so inside stays inside).
                    let plan = match &fr {
                        Some(_) => t3.map(|i| pd[i].0),
                        None => [[q[0].x, q[0].y], [q[1].x, q[1].y], [q[2].x, q[2].y]],
                    };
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
                            grow(plan[m][0], plan[m][1]);
                        }
                        if affine && (d[m] > 0.0) != (d[n] > 0.0) {
                            let f = d[m] / (d[m] - d[n]);
                            grow(plan[m][0] + f * (plan[n][0] - plan[m][0]), plan[m][1] + f * (plan[n][1] - plan[m][1]));
                        }
                    }
                    let (i0, i1) = cols.range(xlo, xhi);
                    let (j0, j1) = cols.range(ylo, yhi);
                    if i0 > i1 || j0 > j1 {
                        continue;
                    }
                    // The plane z = al + be·x + ga·y (x, y about q0).
                    let (o_x, o_y) = (q[0].x, q[0].y);
                    let dv_ = nval * (1.0 / nval.z);
                    let (al, be, ga) = (q[0].z, -dv_.x, -dv_.y);
                    // Crushing friction on this face: decided in f64.
                    let mut crush = false;
                    if let Some(d3) = tr_v {
                        let t_ = vv[vi(j + 1, k)] - vv[vi(j, k)];
                        let th = (t_.x * t_.x + t_.y * t_.y).sqrt();
                        if th > 0.0 {
                            let ch = Vec3::new(-t_.y / th, t_.x / th, 0.0);
                            let kc = crush_weight(ch.dot(d3)) * (ch.dot(d3).signum() * pack.mu_crush);
                            let nh = nval * (1.0 / nl);
                            crush = kc != 0.0 && -nh.z > 1e-9 && slope_gate((nh.x * ch.x + nh.y * ch.y) / (-nh.z) * kc.signum()) != 0.0;
                        }
                    }
                    // Creases whose filter reaches into this triangle.
                    let rel0 = out.rel.len();
                    for (ci, (_, cg)) in creases[j].iter().enumerate() {
                        let sv = q.map(|p| (p.x - cg[0]) * cg[2] + (p.y - cg[1]) * cg[3]);
                        let (smin, smax) = (sv[0].min(sv[1]).min(sv[2]), sv[0].max(sv[1]).max(sv[2]));
                        if smax > -half && smin < half {
                            out.rel.push(ci);
                        }
                    }
                    let rel1 = out.rel.len();
                    let bd = sw.bounds;
                    let check_sweep = !sw.is_empty() && i0 <= bd[1] && i1 >= bd[0] && j0 <= bd[3] && j1 >= bd[2];
                    let has_rel = rel1 > rel0;
                    let (mut mo, mut mc, mut mi) = (Moments::default(), Moments::default(), Moments::default());
                    let mut wp = 0.0;
                    // The crush weights only where the front's K will
                    // be positive over T as well (eval's own value).
                    let inert = inert_pack && tr_v.is_some_and(|d3| front_k(d3, nval * (1.0 / nl), law.eps, rho_star, h) > 0.0);
                    let sw0 = out.swept.len();
                    let (fc0, fs0) = rec.as_ref().map_or((0, 0), |r| (r.cols.len(), r.special.len()));
                    // The depth (plus margin) is linear over the plan
                    // triangle on affine terrain, and departs from that by
                    // at most ½·κ·L² on curved terrain (L the longest edge,
                    // κ the curvature bound). A column needs d > −ε (its
                    // memory is never negative), so on each row only an
                    // interval of columns can count; the rest are skipped
                    // unless swept (their memory is raised in the air).
                    let (gx, gy) = {
                        let (e1, e2) = ([plan[1][0] - plan[0][0], plan[1][1] - plan[0][1]], [plan[2][0] - plan[0][0], plan[2][1] - plan[0][1]]);
                        let det = e1[0] * e2[1] - e1[1] * e2[0];
                        let (f1, f2) = (d[1] - d[0], d[2] - d[0]);
                        ((f1 * e2[1] - f2 * e1[1]) / det, (e1[0] * f2 - e2[0] * f1) / det)
                    };
                    let lmax = (0..3).fold(0.0_f64, |m, i| {
                        let (p, r) = (plan[i], plan[(i + 1) % 3]);
                        let (ex, ey) = (r[0] - p[0], r[1] - p[1]);
                        m.max((ex * ex + ey * ey).sqrt())
                    });
                    let floor = -(law.eps + 0.5 * slack * lmax * lmax + 1e-9);
                    let clip = !all_dual && gx.is_finite() && gy.is_finite();
                    // A folded face (decision 0029): on curved terrain the
                    // anchors' plan triangle stands for the face only while
                    // the map from anchor to frame is near affine across
                    // it. Over a lip one vertex's axis can pass the edge and
                    // meet the wall far below, and the plan triangle then
                    // holds columns whose axes miss the face by up to a
                    // metre, read through its plane extrapolated (438 m
                    // deep). Tested at the edges' midpoints; a fold takes
                    // each column only within a cell of the face, in the
                    // frame, and no blocks.
                    let fold: Option<[[f64; 2]; 3]> = match &fr {
                        Some(_) if !affine => {
                            let tq = [[q[0].x, q[0].y], [q[1].x, q[1].y], [q[2].x, q[2].y]];
                            (0..3)
                                .any(|m| {
                                    let n = (m + 1) % 3;
                                    let (u, v, _) = col_pos(fr.as_ref(), 0.5 * (plan[m][0] + plan[n][0]), 0.5 * (plan[m][1] + plan[n][1]), snow);
                                    let (du, dw) = (u - 0.5 * (tq[m][0] + tq[n][0]), v - 0.5 * (tq[m][1] + tq[n][1]));
                                    let e2 = du * du + dw * dw;
                                    e2.is_nan() || e2 > FOLD * FOLD
                                })
                                .then_some(tq)
                        }
                        _ => None,
                    };
                    // Per edge, dx/dy (used only where the edge is not
                    // along a row), so that a row's span and range cost no
                    // division: thin faces along the ski cross many rows
                    // with no column centre on them.
                    let slope: [f64; 3] = std::array::from_fn(|m| {
                        let (p, r) = (plan[m], plan[(m + 1) % 3]);
                        (r[0] - p[0]) / (r[1] - p[1])
                    });
                    let inv_gx = 1.0 / gx;
                    // The columns of window [ilo, ihi] × [jlo, jhi] inside the
                    // triangle, one by one.
                    macro_rules! fine_rows {
                        ($ilo:expr, $ihi:expr, $jlo:expr, $jhi:expr) => {
                            for jj in $jlo..=$jhi {
                                nrows += 1;
                                // The triangle's span on this row: columns more
                                // than a cell inside it are inside; the edge
                                // function decides the rest.
                                let y = (jj as f64 + 0.5) * c;
                                let (mut xa, mut xb) = (f64::INFINITY, f64::NEG_INFINITY);
                                for m in 0..3 {
                                    let (p, r) = (plan[m], plan[(m + 1) % 3]);
                                    let (da, db) = (p[1] - y, r[1] - y);
                                    if da * db > 0.0 {
                                        continue;
                                    }
                                    if da == db {
                                        xa = xa.min(p[0].min(r[0]));
                                        xb = xb.max(p[0].max(r[0]));
                                    } else {
                                        let xm = p[0] + (y - p[1]) * slope[m];
                                        xa = xa.min(xm);
                                        xb = xb.max(xm);
                                    }
                                }
                                if xa > xb {
                                    continue;
                                }
                                let (ia, ib) = range_inv(inv_c, xa - EDGE_TOL, xb + EDGE_TOL);
                                let (ia, ib) = (ia.max($ilo), ib.min($ihi));
                                if ia > ib {
                                    continue;
                                }
                                let runs = if check_sweep { sw.row(jj) } else { &[] };
                                let mut run = 0;
                                // This row's depth d₀ + gx·(x − x₀) > floor.
                                let d_row = d[0] + gy * (y - plan[0][1]);
                                let (xc_lo, xc_hi) = if !clip {
                                    (f64::NEG_INFINITY, f64::INFINITY)
                                } else if gx > 0.0 {
                                    (plan[0][0] + (floor - d_row) * inv_gx, f64::INFINITY)
                                } else if gx < 0.0 {
                                    (f64::NEG_INFINITY, plan[0][0] + (floor - d_row) * inv_gx)
                                } else if d_row > floor {
                                    (f64::NEG_INFINITY, f64::INFINITY)
                                } else {
                                    (f64::INFINITY, f64::NEG_INFINITY)
                                };
                                if (xc_lo > xb + EDGE_TOL || xc_hi < xa - EDGE_TOL) && runs.is_empty() {
                                    continue;
                                }
                                for ii in ia..=ib {
                                    let x = (ii as f64 + 0.5) * c;
                                    while run < runs.len() && runs[run].1 < ii {
                                        run += 1;
                                    }
                                    let cand = match runs.get(run) {
                                        Some(&(r0, _, o)) if ii >= r0 => Some(sw.cands[o + (ii - r0) as usize]),
                                        _ => None,
                                    };
                                    if cand.is_none() && (x < xc_lo || x > xc_hi) {
                                        continue;
                                    }
                                    if (x - xa < EDGE_TOL || xb - x < EDGE_TOL) && !inside_cw(&plan, x, y) {
                                        continue;
                                    }
                                    nvisits += 1;
                                    // On a slope, from here on the column is at
                                    // its anchor in the frame, at the surface.
                                    let (x, y, zg) = col_pos(fr.as_ref(), x, y, snow);
                                    if fold.as_ref().is_some_and(|t| !near_tri(t, x, y, c)) {
                                        continue;
                                    }
                                    let (xr, yr) = (x - o_x, y - o_y);
                                    let (m, kr) = Self::column_state(&mut reader, &law, reload, decay, ii, jj);
                                    // Contact onset: the memory, or under the series
                                    // element the memory and its Kelvin strain (the
                                    // age rule's aged onset lies above δ_p as well).
                                    let a0 = if series { m + kr } else { m };
                                    let near = has_rel
                                        && out.rel[rel0..rel1].iter().any(|&ci| {
                                            let cg = &creases[j][ci].1;
                                            ((x - cg[0]) * cg[2] + (y - cg[1]) * cg[3]).abs() < half
                                        });
                                    let mut dv = zg - (al + be * xr + ga * yr);
                                    let mut cached = None;
                                    if let Some(r) = rec.as_deref_mut() {
                                        if near || cand.is_some() || all_dual {
                                            r.special.push(SweptCol { ii, jj, x, y, zg, m, kr, cand, near });
                                        } else if dv > a0 - law.eps - mg {
                                            let n0 = r.near_tris.len() as u32;
                                            if crease_lines.iter().any(|&(a, b)| seg_dist(a, b, x, y) < band) {
                                                for &(ti, bx) in &strip_lower {
                                                    if x > bx[0] - band && x < bx[1] + band && y > bx[2] - band && y < bx[3] + band {
                                                        r.near_tris.push(ti);
                                                    }
                                                }
                                            }
                                            r.cols.push(FCol { ii, jj, x, y, zg, m, kr, near: (n0, r.near_tris.len() as u32), b: Blk::ONE });
                                            if !law.is_linear() {
                                                let c = law.cross(m);
                                                r.cross.push(c);
                                                cached = Some(c);
                                            }
                                            // Its depth as the frozen pass will take
                                            // it (under the highest nearby plane), so
                                            // that the two passes agree at this pose.
                                            if r.near_tris.len() as u32 > n0 {
                                                let mut zs = al + be * xr + ga * yr;
                                                for &ti in &r.near_tris[n0 as usize..] {
                                                    let pl = lower_plane(vv, r.lower[ti as usize]);
                                                    zs = zs.max(pl[0] + pl[1] * x + pl[2] * y);
                                                }
                                                dv = zg - zs;
                                            }
                                        }
                                    }
                                    if let (Some(cd), false, false, true) = (&cand, near, all_dual, half == 0.0) {
                                        // Swept deeper than the face lies now, and
                                        // reloading from it leaves no pressure: zero
                                        // over T as well (the clamp), so no dual
                                        // evaluation. Kept as a raise for the memory.
                                        let bt = swept_depth(&self.start[first_ring..], nv, vv, cd, x, y, zg, fr.as_ref());
                                        if series {
                                            if (bt > dv).then(|| law.kel_sweeps(bt, m, kr)).flatten().is_some_and(|f| f >= m + law.eps && dv <= f + kr - law.eps) {
                                                out.kraises.push(KCol { ii, jj, dv: bt, m, xe: kr, c: law.cross(m), load: false });
                                                out.ncols += 1;
                                                out.max_sink = out.max_sink.max(dv);
                                                continue;
                                            }
                                        } else if bt > dv && law.reload_zero_k(dv, bt, law.kfresh) && (law.kfresh == law.ke || plastic(pack, bt) >= m + law.eps) {
                                            out.raises.push((ii, jj, bt, m));
                                            out.ncols += 1;
                                            out.max_sink = out.max_sink.max(dv);
                                            continue;
                                        }
                                    }
                                    if near || cand.is_some() || all_dual {
                                        out.swept.push(SweptCol { ii, jj, x, y, zg, m, kr, cand, near });
                                        continue;
                                    }
                                    if dv <= a0 - law.eps {
                                        continue;
                                    }
                                    let c = cached.unwrap_or_else(|| law.cross(m));
                                    let (p, kp, ds) = if series { law.kel_pressure_at(dv, m, kr, &c) } else { law.pressure_k_at(dv, m, kr, &c) };
                                    mo.add(p, kp, xr, yr);
                                    if topw && p > 0.0 {
                                        wp += law.base_weight(p, &c) * p;
                                    }
                                    if (crush || inert) && p > 0.0 {
                                        let (chi, dchi) = if series { law.crush_weight_band(dv, a0, ds) } else { law.crush_weight_k(dv, m, ds, kr) };
                                        if crush {
                                            mc.add(chi * p, chi * kp + dchi * p, xr, yr);
                                        }
                                        if inert && (chi > 0.0 || dchi > 0.0) {
                                            mi.add(chi, dchi, xr, yr);
                                        }
                                    }
                                    // Only a column past δ* can raise its memory
                                    // (a nonlinear law skips the solve for the rest);
                                    // under the series element every one keeps its
                                    // strain.
                                    if series {
                                        out.kraises.push(KCol { ii, jj, dv, m, xe: kr, c, load: true });
                                    } else if law.is_linear() || dv > ds {
                                        out.raises.push((ii, jj, dv, m));
                                    }
                                    out.ncols += 1;
                                    out.max_sink = out.max_sink.max(dv);
                                }
                            }
                        };
                    }
                    let slot = (j * nv + k) * 2 + t;
                    let ks = if coarse_ok {
                        let g = (gx * gx + gy * gy).sqrt();
                        let mut ks = if fold.is_some() { 1 } else { kmax };
                        while ks > 1 && (g.is_nan() || g * ks as f64 * c > tol) {
                            ks -= 2;
                        }
                        out.strides[slot] = ks;
                        ks
                    } else if fold.is_some() {
                        1
                    } else {
                        out.strides[slot]
                    };
                    if ks > 1 {
                        // Blocks of ks×ks columns (see `Blk`): each row's
                        // columns inside the triangle exactly as below,
                        // counted into their blocks a band of rows at a
                        // time, then one evaluation per block at the
                        // centroid of its columns.
                        let kk = ks as i64;
                        // How much deeper than its column a block's
                        // deepest column can lie.
                        let spread = (gx.abs() + gy.abs()) * kk as f64 * c;
                        // The lattice is the unmoved grid's: a column's
                        // block does not change when the origin moves.
                        let (pi, pj) = (moved.0.rem_euclid(kk), moved.1.rem_euclid(kk));
                        let bi0 = (i0 + pi).div_euclid(kk);
                        blocks.clear();
                        blocks.resize(((i1 + pi).div_euclid(kk) - bi0 + 1) as usize, (0, 0, 0, 0, false));
                        for bj in (j0 + pj).div_euclid(kk)..=(j1 + pj).div_euclid(kk) {
                            blocks.fill((0, 0, 0, 0, false));
                            let oj = bj * kk - pj;
                            for jj in oj.max(j0)..=(oj + kk - 1).min(j1) {
                                nrows += 1;
                                let y = (jj as f64 + 0.5) * c;
                                let (mut xa, mut xb) = (f64::INFINITY, f64::NEG_INFINITY);
                                for m in 0..3 {
                                    let (p, r) = (plan[m], plan[(m + 1) % 3]);
                                    let (da, db) = (p[1] - y, r[1] - y);
                                    if da * db > 0.0 {
                                        continue;
                                    }
                                    if da == db {
                                        xa = xa.min(p[0].min(r[0]));
                                        xb = xb.max(p[0].max(r[0]));
                                    } else {
                                        let xm = p[0] + (y - p[1]) * slope[m];
                                        xa = xa.min(xm);
                                        xb = xb.max(xm);
                                    }
                                }
                                if xa > xb {
                                    continue;
                                }
                                let (ia, ib) = range_inv(inv_c, xa - EDGE_TOL, xb + EDGE_TOL);
                                let (mut lo, mut hi) = (ia.max(i0), ib.min(i1));
                                let out_ = |ii: i64| {
                                    let x = (ii as f64 + 0.5) * c;
                                    (x - xa < EDGE_TOL || xb - x < EDGE_TOL) && !inside_cw(&plan, x, y)
                                };
                                while lo <= hi && out_(lo) {
                                    lo += 1;
                                }
                                while hi >= lo && out_(hi) {
                                    hi -= 1;
                                }
                                if lo > hi {
                                    continue;
                                }
                                // Blocks holding a column swept this step go
                                // one by one (its swept depth is its own).
                                for &(r0, r1, _) in sw.row(jj) {
                                    let (u0, u1) = (r0.max(lo), r1.min(hi));
                                    if u0 <= u1 {
                                        for bi in (u0 + pi).div_euclid(kk)..=(u1 + pi).div_euclid(kk) {
                                            blocks[(bi - bi0) as usize].4 = true;
                                        }
                                    }
                                }
                                let r = (jj - oj) * kk;
                                for bi in (lo + pi).div_euclid(kk)..=(hi + pi).div_euclid(kk) {
                                    let oi = bi * kk - pi;
                                    let (c0, c1) = (lo.max(oi), hi.min(oi + kk - 1));
                                    let n = c1 - c0 + 1;
                                    let acc = &mut blocks[(bi - bi0) as usize];
                                    acc.0 += n;
                                    acc.1 += (c0 + c1) * n / 2;
                                    acc.2 += jj * n;
                                    acc.3 |= ((1u64 << n) - 1) << (r + c0 - oi);
                                }
                            }
                            for bo in 0..blocks.len() {
                                let (n, si, sj, mask, swept) = blocks[bo];
                                if n == 0 {
                                    continue;
                                }
                                let (oi, nf) = ((bi0 + bo as i64) * kk - pi, n as f64);
                                if swept {
                                    fine_rows!(oi.max(i0), (oi + kk - 1).min(i1), oj.max(j0), (oj + kk - 1).min(j1));
                                    continue;
                                }
                                nvisits += 1;
                                // Its column: the one nearest the centroid
                                // among its own. Its depth, state and
                                // pressure stand for the block's (weight n);
                                // the commit takes each column's own.
                                let (fi, fj) = (si as f64 / nf, sj as f64 / nf);
                                // Ties up (not away from 0), the same wherever the origin is.
                                let (mut ri, mut rj) = ((fi + 0.5).floor() as i64, (fj + 0.5).floor() as i64);
                                if !(oi..oi + kk).contains(&ri) || !(oj..oj + kk).contains(&rj) || mask >> ((rj - oj) * kk + ri - oi) & 1 == 0 {
                                    let b = mask.trailing_zeros() as i64;
                                    (ri, rj) = (oi + b % kk, oj + b / kk);
                                }
                                let (x, y, zg) = col_pos(fr.as_ref(), (ri as f64 + 0.5) * c, (rj as f64 + 0.5) * c, snow);
                                let (xr, yr) = (x - o_x, y - o_y);
                                let mut dv = zg - (al + be * xr + ga * yr);
                                let blk = Blk { k: ks, mask };
                                // With relief (0025): a block whose surface
                                // varies more than the tolerance goes one by
                                // one, and the rest may stand higher than its
                                // column by the rise across it.
                                let (mut rise, mut rspan) = (0.0, 0.0);
                                if rel {
                                    // Bounds over the block's centres' box.
                                    let (bx0, by0) = ((oi as f64 + 0.5) * c, (oj as f64 + 0.5) * c);
                                    let (rlo, rhi) = snow.relief.range_box(bx0, bx0 + (kk - 1) as f64 * c, by0, by0 + (kk - 1) as f64 * c);
                                    if rhi - rlo > tol {
                                        fine_rows!(oi.max(i0), (oi + kk - 1).min(i1), oj.max(j0), (oj + kk - 1).min(j1));
                                        continue;
                                    }
                                    rise = rhi - snow.relief.height((ri as f64 + 0.5) * c, (rj as f64 + 0.5) * c);
                                    rspan = rhi - rlo;
                                }
                                // The memory is never negative, and no column
                                // of the block lies deeper than `spread`.
                                if dv + spread + rise + mg <= -law.eps {
                                    continue;
                                }
                                // A block whose columns' onsets spread wider
                                // than the face's own tolerance (an old
                                // track's edge, a groove) goes one by one: its
                                // column's state would stand for columns it
                                // does not match. With relief, the onsets
                                // as measured from the terrain (a − r) spread
                                // at most by the onsets' spread plus the
                                // relief's.
                                if spread_ok {
                                    let (mut alo, mut ahi) = (f64::INFINITY, f64::NEG_INFINITY);
                                    blk.each(oi, oj, |i, j| {
                                        let (m, kr) = Self::column_state(&mut reader, &law, reload, decay, i, j);
                                        let a = if series { m + kr } else { m };
                                        alo = alo.min(a);
                                        ahi = ahi.max(a);
                                    });
                                    if ahi - alo + rspan > tol {
                                        fine_rows!(oi.max(i0), (oi + kk - 1).min(i1), oj.max(j0), (oj + kk - 1).min(j1));
                                        continue;
                                    }
                                }
                                let (m, kr) = Self::column_state(&mut reader, &law, reload, decay, ri, rj);
                                let a0 = if series { m + kr } else { m };
                                let mut cached = None;
                                let mut zs = al + be * xr + ga * yr;
                                if let Some(r) = rec.as_deref_mut()
                                    && dv + spread > a0 - law.eps - mg
                                {
                                    let n0 = r.near_tris.len() as u32;
                                    if crease_lines.iter().any(|&(a, b)| seg_dist(a, b, x, y) < band) {
                                        for &(ti, bx) in &strip_lower {
                                            if x > bx[0] - band && x < bx[1] + band && y > bx[2] - band && y < bx[3] + band {
                                                r.near_tris.push(ti);
                                            }
                                        }
                                    }
                                    r.cols.push(FCol { ii: oi, jj: oj, x, y, zg, m, kr, near: (n0, r.near_tris.len() as u32), b: blk });
                                    if !law.is_linear() {
                                        let c = law.cross(m);
                                        r.cross.push(c);
                                        cached = Some(c);
                                    }
                                    if r.near_tris.len() as u32 > n0 {
                                        for &ti in &r.near_tris[n0 as usize..] {
                                            let pl = lower_plane(vv, r.lower[ti as usize]);
                                            zs = zs.max(pl[0] + pl[1] * x + pl[2] * y);
                                        }
                                        dv = zg - zs;
                                    }
                                }
                                out.braises.push(BRaise { ii: oi, jj: oj, b: blk, x, y, zf: zs, be, ga });
                                if dv <= a0 - law.eps {
                                    continue;
                                }
                                // In contact as its column is.
                                out.ncols += n as usize;
                                let c = cached.unwrap_or_else(|| law.cross(m));
                                let (p, kp, ds) = if series { law.kel_pressure_at(dv, m, kr, &c) } else { law.pressure_k_at(dv, m, kr, &c) };
                                mo.add(p * nf, kp * nf, xr, yr);
                                if topw && p > 0.0 {
                                    wp += law.base_weight(p, &c) * p * nf;
                                }
                                if (crush || inert) && p > 0.0 {
                                    let (chi, dchi) = if series { law.crush_weight_band(dv, a0, ds) } else { law.crush_weight_k(dv, m, ds, kr) };
                                    if crush {
                                        mc.add(chi * p * nf, (chi * kp + dchi * p) * nf, xr, yr);
                                    }
                                    if inert && (chi > 0.0 || dchi > 0.0) {
                                        mi.add(chi * nf, dchi * nf, xr, yr);
                                    }
                                }
                                out.max_sink = out.max_sink.max(dv);
                            }
                        }
                    } else {
                        fine_rows!(i0, i1, j0, j1);
                    }
                    let sw1 = out.swept.len();
                    if let Some(r) = rec.as_deref_mut() {
                        let (fc1, fs1) = (r.cols.len(), r.special.len());
                        if fc1 > fc0 || fs1 > fs0 {
                            let fr0 = r.rel.len();
                            r.rel.extend_from_slice(&out.rel[rel0..rel1]);
                            r.tris.push(FrozenTri { j, k, t3, crush, cols: (fc0, fc1), special: (fs0, fs1), rel: (fr0, r.rel.len()) });
                        }
                    }
                    if mo.s[0] == 0.0 && mi.s[0] == 0.0 && sw0 == sw1 {
                        out.rel.truncate(rel0);
                        continue;
                    }
                    out.tris.push(TriRec { j, k, t3, o: [o_x, o_y], crush, mo, mc, mi, wp, swept: (sw0, sw1), rel: (rel0, rel1) });
                }
            }
        }
        crate::stats::count(crate::stats::N_ROWS, nrows);
        crate::stats::count(crate::stats::N_VISITS, nvisits);
        if let Some(r) = rec {
            strip_lower.clear();
            r.strip_lower = strip_lower;
        }
    }

    /// The f64 pass from the frozen column lists of this step (see
    /// [`Frozen`]): the same output as [`ColumnContact::f64_pass`] for the
    /// columns and faces recorded, at vertices `vv`.
    /// Diagnostic (`COL_CHECK_FROZEN=1`): the frozen pass at the pose that
    /// recorded it must reproduce the recording pass (same triangles, same
    /// depths), or a Newton iteration sees a jump where the evaluations
    /// switch between them. Prints any mismatch.
    #[allow(clippy::too_many_arguments)]
    fn check_frozen(&self, e: usize, snow: &Snow, h: f64, pv: &[Vec3], vv: &[Vec3], fr: &Frozen, full: &Pass, frame: Option<Frame>) {
        let mut tmp = Pass::default();
        self.frozen_pass(e, snow, h, pv, vv, fr, &mut tmp, frame, 0..fr.tris.len());
        let key = |p: &Pass| p.tris.iter().map(|t| (t.j, t.k, t.t3, t.mo.s[0])).collect::<Vec<_>>();
        let (a, b) = (key(full), key(&tmp));
        let close = |x: f64, y: f64| (x - y).abs() <= 1e-9 * x.abs().max(1.0);
        let missing = |a: &[(usize, usize, [usize; 3], f64)], b: &[(usize, usize, [usize; 3], f64)]| {
            a.iter().filter(|t| !b.iter().any(|u| (u.0, u.1, u.2) == (t.0, t.1, t.2) && close(u.3, t.3))).count()
        };
        let (ma, mb) = (missing(&a, &b), missing(&b, &a));
        if ma + mb > 0 || full.swept.len() != tmp.swept.len() {
            eprintln!(
                "frozen mismatch, ski {e}: {ma} of {} recorded triangles differ, {mb} of {} frozen; swept {} vs {}",
                a.len(),
                b.len(),
                full.swept.len(),
                tmp.swept.len()
            );
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn frozen_pass(&self, e: usize, snow: &Snow, h: f64, pv: &[Vec3], vv: &[Vec3], fr: &Frozen, out: &mut Pass, frm: Option<Frame>, tris: std::ops::Range<usize>) {
        out.tris.clear();
        out.swept.clear();
        out.rel.clear();
        out.raises.clear();
        out.kraises.clear();
        out.braises.clear();
        out.ncols = 0;
        out.max_sink = 0.0;
        let el = &self.elems[e];
        let first_ring = el.rings.start;
        let nv = self.sections[first_ring].len();
        let pack = elem_pack(snow, &self.sweeps[e]);
        let law = pack.column_eval_at(self.settings.round, self.step_h);
        let series = law.is_series();
        let topw = law.has_top();
        let half = 0.5 * self.settings.crease_filter * snow.columns_of(self.sweeps[e].snow).cell();
        let inert_pack = self.settings.inertia && pack.front_density() > 0.0;
        static ALL_DUAL: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let all_dual = *ALL_DUAL.get_or_init(|| std::env::var("COL_ALL_DUAL").is_ok());
        let last = |r: usize| self.ring_last[first_ring + r].map(|q| frm.as_ref().map_or(q, |f| f.point(q)));
        // Planes z = a + b·x + c·y of the lower triangles, for the columns
        // near a crease (a face turned up bounds nothing: −∞).
        let planes: Vec<[f64; 3]> = fr.lower.iter().map(|&t3| lower_plane(vv, t3)).collect();
        for ft in &fr.tris[tris] {
            let t3 = ft.t3;
            let q = [vv[t3[0]], vv[t3[1]], vv[t3[2]]];
            let nval = (q[1] - q[0]).cross(q[2] - q[0]);
            if nval.z >= -1e-9 * nval.norm() || nval.z.is_nan() {
                continue;
            }
            let (o_x, o_y) = (q[0].x, q[0].y);
            let dv_ = nval * (1.0 / nval.z);
            let (al, be, ga) = (q[0].z, -dv_.x, -dv_.y);
            let (mut mo, mut mc, mut mi) = (Moments::default(), Moments::default(), Moments::default());
            let mut wp = 0.0;
            let inert = inert_pack
                && match (last(ft.j), last(ft.j + 1)) {
                    (Some(a), Some(b)) => front_k(((pv[ft.j] - a) + (pv[ft.j + 1] - b)) * 0.5, nval * (1.0 / nval.norm()), law.eps, pack.front_density(), h) > 0.0,
                    _ => false,
                };
            let cross = if law.is_linear() { &[][..] } else { &fr.cross[ft.cols.0..ft.cols.1] };
            for (ci, &FCol { ii, jj, x, y, zg, m, kr, near, b }) in fr.cols[ft.cols.0..ft.cols.1].iter().enumerate() {
                let (xr, yr) = (x - o_x, y - o_y);
                let mut zs = al + be * xr + ga * yr;
                for &ti in &fr.near_tris[near.0 as usize..near.1 as usize] {
                    let pl = planes[ti as usize];
                    zs = zs.max(pl[0] + pl[1] * x + pl[2] * y);
                }
                let dv = zg - zs;
                let a0 = if series { m + kr } else { m };
                if b.k > 1 {
                    out.braises.push(BRaise { ii, jj, b, x, y, zf: zs, be, ga });
                }
                if dv <= a0 - law.eps {
                    continue;
                }
                let c = cross.get(ci).copied().unwrap_or_else(|| law.cross(m));
                let (p, kp, ds) = if series { law.kel_pressure_at(dv, m, kr, &c) } else { law.pressure_k_at(dv, m, kr, &c) };
                // A block's columns by count (1 for one column: exact).
                let w = b.n() as f64;
                mo.add(p * w, kp * w, xr, yr);
                if topw && p > 0.0 {
                    wp += law.base_weight(p, &c) * p * w;
                }
                if (ft.crush || inert) && p > 0.0 {
                    let (chi, dchi) = if series { law.crush_weight_band(dv, a0, ds) } else { law.crush_weight_k(dv, m, ds, kr) };
                    if ft.crush {
                        mc.add(chi * p * w, (chi * kp + dchi * p) * w, xr, yr);
                    }
                    if inert && (chi > 0.0 || dchi > 0.0) {
                        mi.add(chi * w, dchi * w, xr, yr);
                    }
                }
                if b.k > 1 {
                    // Its columns' raises: `braises`, above. Counted in
                    // contact as its column is.
                    out.ncols += b.n() as usize;
                } else if series {
                    out.kraises.push(KCol { ii, jj, dv, m, xe: kr, c, load: true });
                    out.ncols += 1;
                } else {
                    if law.is_linear() || dv > ds {
                        out.raises.push((ii, jj, dv, m));
                    }
                    out.ncols += 1;
                }
                out.max_sink = out.max_sink.max(dv);
            }
            let sw0 = out.swept.len();
            for w in &fr.special[ft.special.0..ft.special.1] {
                let dv = w.zg - (al + be * (w.x - o_x) + ga * (w.y - o_y));
                if let (Some(cd), false, false, true) = (&w.cand, w.near, all_dual, half == 0.0) {
                    let bt = swept_depth(&self.start[first_ring..], nv, vv, cd, w.x, w.y, w.zg, frm.as_ref());
                    if series {
                        if (bt > dv).then(|| law.kel_sweeps(bt, w.m, w.kr)).flatten().is_some_and(|f| f >= w.m + law.eps && dv <= f + w.kr - law.eps) {
                            out.kraises.push(KCol { ii: w.ii, jj: w.jj, dv: bt, m: w.m, xe: w.kr, c: law.cross(w.m), load: false });
                            out.ncols += 1;
                            out.max_sink = out.max_sink.max(dv);
                            continue;
                        }
                    } else if bt > dv && law.reload_zero_k(dv, bt, law.kfresh) && (law.kfresh == law.ke || plastic(pack, bt) >= w.m + law.eps) {
                        out.raises.push((w.ii, w.jj, bt, w.m));
                        out.ncols += 1;
                        out.max_sink = out.max_sink.max(dv);
                        continue;
                    }
                }
                out.swept.push(*w);
            }
            let sw1 = out.swept.len();
            if mo.s[0] == 0.0 && mi.s[0] == 0.0 && sw0 == sw1 {
                continue;
            }
            let rel0 = out.rel.len();
            out.rel.extend_from_slice(&fr.rel[ft.rel.0..ft.rel.1]);
            out.tris.push(TriRec { j: ft.j, k: ft.k, t3, o: [o_x, o_y], crush: ft.crush, mo, mc, mi, wp, swept: (sw0, sw1), rel: (rel0, out.rel.len()) });
        }
    }

    /// Ring poses, rotations and section vertices of element `e` at node
    /// poses `av`, `bv`, in the snow's frame where its sweep has one.
    #[allow(clippy::too_many_arguments)]
    fn pose_f64(&self, e: usize, sw: &Sweep, av: &BodyState<f64>, bv: &BodyState<f64>, pv: &mut Vec<Vec3>, rvs: &mut Vec<crate::math::Mat3>, vv: &mut Vec<Vec3>) {
        let fr = sw.frame;
        let rel = Station::rel_log(av, bv);
        for ri in self.elems[e].rings.clone() {
            let (p, r) = self.rings[ri].pose_rel(av, bv, rel);
            let (p, r) = match &fr {
                Some(f) => (f.point(p), f.rot(&r)),
                None => (p, r),
            };
            for v in &self.sections[ri].verts {
                vv.push(p + r.mul_vec(Vec3::new(0.0, v[0], v[1])));
            }
            pv.push(p);
            rvs.push(r);
        }
    }

    /// The lower creases of each strip of element `e` (both faces facing
    /// down) under a crease filter of width `rho`.
    fn creases_f64(&self, e: usize, rho: f64, rvs: &[crate::math::Mat3], vv: &[Vec3], out: &mut Vec<Vec<(usize, [f64; 5])>>) {
        let first_ring = self.elems[e].rings.start;
        let (nr, nv) = (self.elems[e].rings.len(), self.sections[first_ring].len());
        let lowerf = |j: usize, k: usize| {
            let n = self.sections[first_ring + j].normals[k];
            rvs[j].m[2][1] * n[0] + rvs[j].m[2][2] * n[1] < 0.0
        };
        out.extend((0..nr - 1).map(|j| if rho > 0.0 { (0..nv).filter(|&k| lowerf(j, (k + nv - 1) % nv) && lowerf(j, k)).map(|k| (k, crease_geom(vv, nv, j, k))).collect() } else { Vec::new() }));
    }

    /// [`Stage::Eval`], piece `c` of element `e` at `states`: where the
    /// element's terms will need a new f64 pass (the pass cache holds
    /// another pose), a frozen pass over the piece's run of the frozen
    /// triangles, or else a recording of its run of strips, into the
    /// piece. Reads the pass cache only.
    fn piece_task(&self, e: usize, c: usize, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        let (a, b) = self.elem_states(e, states);
        let sw = &self.sweeps[e];
        let key = pose_key(&a, &b);
        let pass = self.passes[e].read().expect("pass cache");
        if pass.key.is_some_and(|k| same_pose(&k, &key)) {
            return;
        }
        let (mut pv, mut rvs, mut vv) = (Vec::new(), Vec::new(), Vec::new());
        self.pose_f64(e, sw, &a, &b, &mut pv, &mut rvs, &mut vv);
        let mut piece = self.pieces[e][c].lock().expect("piece");
        let piece = &mut *piece;
        piece.mode = 0;
        match pass.frozen.as_ref() {
            Some(fr) if frozen_moved(fr, &vv) <= freeze_move() => {
                let tris = frozen_piece(fr, c);
                self.frozen_pass(e, ctx.snow, ctx.h, &pv, &vv, fr, &mut piece.pass, sw.frame, tris);
                piece.mode = 1;
            }
            _ => {
                let nr = self.elems[e].rings.len();
                let cell = ctx.snow.columns_of(sw.snow).cell();
                let mut creases = Vec::new();
                self.creases_f64(e, self.settings.crease_filter * cell, &rvs, &vv, &mut creases);
                piece.pass.strides_set = pass.strides_set;
                if pass.strides_set {
                    piece.pass.strides.clone_from(&pass.strides);
                }
                piece.rec.clear();
                let strips = (nr - 1) * c / PIECES..(nr - 1) * (c + 1) / PIECES;
                self.f64_pass(e, ctx.snow, ctx.h, sw, &pv, &rvs, &vv, &creases, &mut piece.pass, Some(&mut piece.rec), strips);
                piece.mode = 2;
            }
        }
        (piece.key, piece.generation) = (key, pass.generation);
    }

    /// The commit's raises and Kelvin strains (into `raises`, `xs`) of the
    /// items `range` of the series columns `kraises` followed by the
    /// blocks `braises`, in that order. Under the series element: each
    /// column's state at the end of the step (0022), its strain where it
    /// bears load. A block's columns, each as a plain column: its own
    /// state and its own depth under the block's face, so the memory stays
    /// that of the grid; only the pressure was sampled.
    #[allow(clippy::too_many_arguments)]
    fn expand_raises(&self, snow: &Snow, sw: &Sweep, kraises: &[KCol], braises: &[BRaise], range: std::ops::Range<usize>, raises: &mut Vec<(i64, i64, f64)>, xs: &mut Vec<(i64, i64, f32)>) {
        let pack = elem_pack(snow, sw);
        let (reload, decay) = (&self.reload[sw.snow as usize], &self.decay[sw.snow as usize]);
        let law = pack.column_eval_at(self.settings.round, self.step_h);
        let series = law.is_series();
        let fr = sw.frame;
        let nk = kraises.len();
        for &KCol { ii, jj, dv, m, xe, c, load } in &kraises[range.start.min(nk)..range.end.min(nk)] {
            let (v, x) = law.kel_commit(dv, m, xe, &c);
            if v > m {
                raises.push((ii, jj, v));
            }
            if load && dv > m + xe {
                xs.push((ii, jj, x as f32));
            }
        }
        let blocks = &braises[range.start.max(nk) - nk..range.end.max(nk) - nk];
        if !blocks.is_empty() {
            let mem = |x: f64, y: f64, z: f64| law.swept_memory(snow.surface(x, y) - z);
            let (pressed, memory) = (|x: f64, y: f64| snow.relief.pressed(x, y), |b: f64| law.swept_memory(b));
            let mut reader = snow.columns_of(sw.snow).reader_base(&mem, old_tracks(snow, &pressed, &memory));
            let c = snow.columns_of(sw.snow).cell();
            for &BRaise { ii, jj, b, x, y, zf, be, ga } in blocks {
                b.each(ii, jj, |i, j| {
                    let (xi, yi, zg) = col_pos(fr.as_ref(), (i as f64 + 0.5) * c, (j as f64 + 0.5) * c, snow);
                    let dv = zg - (zf + be * (xi - x) + ga * (yi - y));
                    let (m, kr) = Self::column_state(&mut reader, &law, reload, decay, i, j);
                    let a0 = if series { m + kr } else { m };
                    if dv <= a0 - law.eps {
                        return;
                    }
                    if series {
                        let (v, xk) = law.kel_commit(dv, m, kr, &law.cross(m));
                        if v > m {
                            raises.push((i, j, v));
                        }
                        if dv > m + kr {
                            xs.push((i, j, xk as f32));
                        }
                    } else {
                        let v = plastic(pack, dv);
                        if v > m {
                            raises.push((i, j, v));
                        }
                    }
                });
            }
        }
    }

    /// [`Stage::Raise`], piece `c` of element `e` at the commit's `states`:
    /// where the pass cache holds this pose, its run of the commit's
    /// raises (`expand_raises`) into the piece. Reads the pass cache only.
    fn raise_task(&self, e: usize, c: usize, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        let (a, b) = self.elem_states(e, states);
        let key = pose_key(&a, &b);
        let pass = self.passes[e].read().expect("pass cache");
        let mut piece = self.raise_pieces[e][c].lock().expect("raise piece");
        let piece = &mut *piece;
        piece.ok = false;
        let Some(pk) = pass.key.filter(|k| same_pose(k, &key)) else {
            return;
        };
        let (nk, kr, br) = (pass.kraises.len(), &pass.kraises, &pass.braises);
        let range = weighted_piece(nk + br.len(), |i| if i < nk { 1 } else { br[i - nk].b.n() as usize }, c);
        piece.raises.clear();
        piece.xs.clear();
        self.expand_raises(ctx.snow, &self.sweeps[e], kr, br, range, &mut piece.raises, &mut piece.xs);
        (piece.ok, piece.key, piece.pass_key, piece.generation) = (true, key, pk, pass.generation);
    }

    /// Where every raise piece of element `e` was made at this pose `key`
    /// from the pass cache's lists as they are (`pass_now`: its key and
    /// generation), their raises and strains appended to `col` in order.
    fn take_raise_pieces(&self, e: usize, key: &[f64; 24], pass_now: (Option<[f64; 24]>, u64), col: &mut Collect) -> bool {
        let Some(pk) = pass_now.0 else {
            return false;
        };
        let bits = |a: &[f64; 24], b: &[f64; 24]| a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
        let pieces: Vec<_> = self.raise_pieces[e].iter().map(|m| m.lock().expect("raise piece")).collect();
        if !pieces.iter().all(|p| p.ok && p.generation == pass_now.1 && bits(&p.key, key) && bits(&p.pass_key, &pk)) {
            return false;
        }
        for p in &pieces {
            col.raises.extend_from_slice(&p.raises);
            col.xs.extend_from_slice(&p.xs);
        }
        true
    }

    /// Where every piece of element `e` holds this pose's pass from the
    /// cache's lists (a frozen pass, or with `rec` a recording into it),
    /// the pieces merged into `pass` (and `rec`) in order, their indices
    /// shifted: the lists one pass over the element makes. False, and
    /// nothing changed, where any does not.
    fn merge_pieces(&self, e: usize, key: &[f64; 24], pass: &mut Pass, mut rec: Option<&mut Frozen>, nr: usize, nv: usize) -> bool {
        let mode = if rec.is_some() { 2 } else { 1 };
        let pieces: Vec<_> = self.pieces[e].iter().map(|m| m.lock().expect("piece")).collect();
        if !pieces.iter().all(|p| p.mode == mode && p.generation == pass.generation && p.key.iter().zip(key).all(|(a, b)| a.to_bits() == b.to_bits())) {
            return false;
        }
        pass.tris.clear();
        pass.swept.clear();
        pass.rel.clear();
        pass.raises.clear();
        pass.kraises.clear();
        pass.braises.clear();
        pass.ncols = 0;
        pass.max_sink = 0.0;
        let decide = mode == 2 && !pass.strides_set;
        if decide {
            pass.strides.clear();
            pass.strides.resize((nr - 1) * nv * 2, 1);
            pass.strides_set = true;
        }
        for (c, piece) in pieces.iter().enumerate() {
            let src = &piece.pass;
            let (sb, rb) = (pass.swept.len(), pass.rel.len());
            pass.tris.extend(src.tris.iter().map(|t| TriRec { swept: (t.swept.0 + sb, t.swept.1 + sb), rel: (t.rel.0 + rb, t.rel.1 + rb), ..*t }));
            pass.swept.extend_from_slice(&src.swept);
            pass.rel.extend_from_slice(&src.rel);
            pass.raises.extend_from_slice(&src.raises);
            pass.kraises.extend_from_slice(&src.kraises);
            pass.braises.extend_from_slice(&src.braises);
            pass.ncols += src.ncols;
            pass.max_sink = pass.max_sink.max(src.max_sink);
            if decide {
                let slots = (nr - 1) * c / PIECES * nv * 2..(nr - 1) * (c + 1) / PIECES * nv * 2;
                pass.strides[slots.clone()].copy_from_slice(&src.strides[slots]);
            }
            if let Some(r) = rec.as_deref_mut() {
                let s = &piece.rec;
                let (lb, nb, cb, spb, frb) = (r.lower.len() as u32, r.near_tris.len() as u32, r.cols.len(), r.special.len(), r.rel.len());
                r.lower.extend_from_slice(&s.lower);
                r.near_tris.extend(s.near_tris.iter().map(|&t| t + lb));
                r.cols.extend(s.cols.iter().map(|w| FCol { near: (w.near.0 + nb, w.near.1 + nb), ..*w }));
                r.cross.extend_from_slice(&s.cross);
                r.special.extend_from_slice(&s.special);
                r.rel.extend_from_slice(&s.rel);
                r.tris.extend(s.tris.iter().map(|t| FrozenTri { cols: (t.cols.0 + cb, t.cols.1 + cb), special: (t.special.0 + spb, t.special.1 + spb), rel: (t.rel.0 + frb, t.rel.1 + frb), ..*t }));
            }
        }
        true
    }

    #[allow(clippy::too_many_arguments)]
    fn eval<T: Real>(&self, e: usize, snow: &Snow, a: &BodyState<T>, b: &BodyState<T>, h: f64, sw: &Sweep, cache: Option<&std::sync::RwLock<Pass>>, mut collect: Option<&mut Collect>) -> ElemEval<T> {
        let el = &self.elems[e];
        let pack = elem_pack(snow, sw);
        let law = pack.column_eval_at(self.settings.round, self.step_h);
        let series = law.is_series();
        let topw = law.has_top();
        let aged = !series && law.kfresh != law.ke;
        let c = snow.columns_of(sw.snow).cell();
        // On a slope the contact computes in the snow's frame (0024): ring
        // poses and vertices in it, forces back to the world. A column's
        // cross-section is its anchor's share of the surface, c²/n_z.
        let fr = sw.frame;
        let c2 = fr.as_ref().map_or(c * c, |f| c * c / f.nz);
        let (av, bv) = (a.val(), b.val());
        let nr = el.rings.len();
        let nv = self.sections[el.rings.start].len();
        let first_ring = el.rings.start;
        let last = |r: usize| self.ring_last[first_ring + r].map(|q| fr.as_ref().map_or(q, |f| f.point(q)));
        // Ring poses and vertices in f64; over T (`ensure!`) only for the
        // rings of faces with columns in contact.
        let mut pv = Buf::<Vec3>::take();
        let mut rvs = Buf::<crate::math::Mat3>::take();
        let mut vv = Buf::<Vec3>::take();
        self.pose_f64(e, sw, &av, &bv, &mut pv, &mut rvs, &mut vv);
        // Over T a vertex is lifted when first read (`vert!`): the contact
        // reads a few of a ring's vertices, and these buffers are left as
        // their last user left them (`Buf::take_len`) where not lifted. In
        // f64 every vertex is its value.
        let has_d = std::mem::size_of::<T>() != std::mem::size_of::<f64>();
        let mut verts = if has_d {
            Buf::take_len(nr * nv, Vec3::<T>::zero())
        } else {
            let mut b = Buf::<Vec3<T>>::take();
            b.extend(vv.iter().map(|&q| Vec3::cst(q)));
            b
        };
        let mut ps = Buf::<Vec3<T>>::take();
        ps.extend(pv.iter().map(|&q| Vec3::cst(q)));
        let mut have = Buf::filled(nr, false);
        let mut hv = Buf::filled(nr * nv, !has_d);
        let mut lin_r = if has_d { Buf::take_len(nr, (Vec3::<T>::zero(), Vec3::<T>::zero())) } else { Buf::take() };
        let vi = |r: usize, k: usize| r * nv + k;
        let mut fv = if has_d { Buf::take_len(nr * nv, Vec3::<T>::zero()) } else { Buf::filled(nr * nv, Vec3::<T>::zero()) };
        // Lower creases per strip (both faces facing down), f64, and over T
        // on demand; ρ the filter width.
        let rho = self.settings.crease_filter * c;
        let half = 0.5 * rho;
        let fdepth = self.settings.filter_depth;
        let mut creases = Buf::<Vec<(usize, [f64; 5])>>::take();
        self.creases_f64(e, rho, &rvs, &vv, &mut creases);
        let mut creases_t = Buf::<Option<Vec<[T; 5]>>>::filled(nr - 1, None);
        // The filter's lift at crease k* of strip js, from the strip's
        // creases at their offsets from it (the swept depth is the crease's
        // own, so a swept column sees it rounded as the trial surface is).
        let lift_at = |verts: &[Vec3<T>], cr: &[[T; 5]], js: usize, ks: usize| -> T {
            let pk = verts[js * nv + ks];
            let mut r = T::zero();
            if !fdepth {
                return r;
            }
            for c in cr {
                let s = (pk.x - c[0]) * c[2] + (pk.y - c[1]) * c[3];
                if s.val().abs() < half {
                    r += c[4] * crease_bump(s, rho).0;
                }
            }
            r
        };
        // The swept depth b at column (x, y) of a candidate, over T.
        let patch = |verts: &[Vec3<T>], cd: &Cand, x: f64, y: f64, zg: f64| -> T { swept_depth(&self.start[first_ring..], nv, verts, cd, x, y, zg, fr.as_ref()) };

        // The f64 pass: shared by every evaluation at this pose.
        let key = pose_key(&av, &bv);
        let mut local = Pass::default();
        let mut guard = cache.map(|m| m.write().expect("pass cache"));
        let pass: &mut Pass = match guard.as_deref_mut() {
            Some(p) => p,
            None => &mut local,
        };
        // The accepted state is rebuilt from a normalized quaternion, so
        // the commit sees the last residual's pose to roundoff only.
        let same = pass.key.is_some_and(|k| same_pose(&k, &key));
        // The frozen lists serve every evaluation within FREEZE_MOVE of
        // their recording pose; past it, any evaluation records anew. A
        // line-search trial that records hands its pass to the Jacobian at
        // the same pose (the cache), so a full step costs one pass, not a
        // frozen trial and a record. Lists used further out miss the
        // columns the pose has reached: a line search 9 mm out (fresh snow,
        // the drop) took the shortfall for descent and cycled between two
        // iterates until the step was retried. Every pass is thus within
        // FREEZE_MOVE of its lists, and a chord iterate sees what a full
        // iteration would.
        let stale = pass.frozen.as_ref().is_some_and(|f| frozen_moved(f, &vv) > freeze_move());
        if !same || stale {
            match pass.frozen.take() {
                Some(fr) if !stale => {
                    if self.split[e] & 1 == 0 || !self.merge_pieces(e, &key, pass, None, nr, nv) {
                        self.frozen_pass(e, snow, h, &pv, &vv, &fr, pass, sw.frame, 0..fr.tris.len());
                    }
                    crate::stats::count(crate::stats::N_FROZEN, 1);
                    crate::stats::count(crate::stats::N_FROZEN_COLS, (fr.cols.len() + fr.special.len()) as u64);
                    pass.frozen = Some(fr);
                }
                old if cache.is_some() => {
                    // Record anew, into the stale lists' allocations.
                    let mut fr = old.or_else(|| pass.spare.take()).unwrap_or_default();
                    fr.clear();
                    if self.split[e] & 1 == 0 || !self.merge_pieces(e, &key, pass, Some(&mut fr), nr, nv) {
                        self.f64_pass(e, snow, h, sw, &pv, &rvs, &vv, &creases, pass, Some(&mut fr), 0..nr - 1);
                    }
                    pass.generation += 1;
                    crate::stats::count(crate::stats::N_RECORD, 1);
                    crate::stats::count(crate::stats::N_RECORD_COLS, pass.ncols as u64);
                    fr.vv.clone_from(&vv);
                    if *CHECK_FROZEN.get_or_init(|| std::env::var("COL_CHECK_FROZEN").is_ok()) {
                        self.check_frozen(e, snow, h, &pv, &vv, &fr, pass, sw.frame);
                    }
                    pass.frozen = Some(fr);
                }
                _ => {
                    self.f64_pass(e, snow, h, sw, &pv, &rvs, &vv, &creases, pass, None, 0..nr - 1);
                    crate::stats::count(crate::stats::N_PLAIN, 1);
                }
            }
            pass.key = Some(key);
            pass.jac.clear();
            pass.jac.resize(nr, None);
            pass.seeds = None;
        }
        let pass_now = (pass.key, pass.generation);
        let Pass { tris, swept: sweptv, rel: relv, raises: praises, kraises: pkraises, braises: pbraises, ncols: pncols, max_sink: pmax, jac, seeds, .. } = pass;
        // A ring's pose Jacobian, computed once per pose.
        macro_rules! jac_of {
            ($r:expr) => {{
                let r: usize = $r;
                if jac[r].is_none() {
                    let sd = seeds.get_or_insert_with(|| JacobianSeeds::new(&av, &bv));
                    jac[r] = Some(station_jacobian_with(&self.rings[first_ring + r], sd));
                }
                jac[r].expect("jacobian")
            }};
        }
        // Over T, a ring's pose is its value plus its Jacobian applied to
        // the nodes' increments δq (positions; world-frame rotations from
        // [δθ]× = δR·Rᵀ), exact to the first order duals carry.
        let mut dq = [T::zero(); 12];
        if has_d {
            for (s, sv, o) in [(a, &av, 0), (b, &bv, 6)] {
                let dx = s.x - Vec3::cst(sv.x);
                let dr = |i: usize, j: usize| (0..3).fold(T::zero(), |acc, l| acc + (s.r.m[i][l] - T::cst(sv.r.m[i][l])) * sv.r.m[j][l]);
                dq[o..o + 6].copy_from_slice(&[dx.x, dx.y, dx.z, (dr(2, 1) - dr(1, 2)) * 0.5, (dr(0, 2) - dr(2, 0)) * 0.5, (dr(1, 0) - dr(0, 1)) * 0.5]);
            }
        }
        macro_rules! ensure {
            ($r:expr) => {{
                let r: usize = $r;
                if !have[r] {
                    have[r] = true;
                    if has_d {
                        let jr = jac_of!(r);
                        let lin = |row: usize| (0..12).fold(T::zero(), |acc, k| acc + dq[k] * jr[row][k]);
                        let dp = Vec3::new(lin(0), lin(1), lin(2));
                        let dth = Vec3::new(lin(3), lin(4), lin(5));
                        let (dp, dth) = match &fr {
                            Some(f) => (f.dir(dp), f.dir(dth)),
                            None => (dp, dth),
                        };
                        ps[r] = Vec3::cst(pv[r]) + dp;
                        lin_r[r] = (dp, dth);
                    }
                }
            }};
        }
        // Vertex i over T, its ring's increment applied, and its force
        // zeroed (each when first read).
        macro_rules! vert {
            ($i:expr) => {{
                let i: usize = $i;
                if !hv[i] {
                    hv[i] = true;
                    let r = i / nv;
                    ensure!(r);
                    let (dp, dth) = lin_r[r];
                    let q = vv[i];
                    verts[i] = Vec3::cst(q) + dp + crossf(dth, q - pv[r]);
                    fv[i] = Vec3::zero();
                }
            }};
        }
        // The vertices `crease_geom` reads for strip j's creases.
        macro_rules! crease_verts {
            ($j:expr) => {{
                let j: usize = $j;
                for ci in 0..creases[j].len() {
                    let kk = creases[j][ci].0;
                    let (km, kp) = ((kk + nv - 1) % nv, (kk + 1) % nv);
                    for (r, k) in [(j, kk), (j + 1, kk), (j, km), (j + 1, kp), (j, kp)] {
                        vert!(vi(r, k));
                    }
                }
            }};
        }

        let mut force = Vec3::<T>::zero();
        let mut load = T::zero();
        let mut wload = 0.0;
        let mut first = Vec3::<T>::zero();
        let mut ncols = *pncols;
        let mut max_sink = *pmax;
        let inert = self.settings.inertia && pack.front_density() > 0.0;
        let rho_star = pack.front_density();
        let (mut inertia, mut front) = (Vec3::ZERO, 0.0);
        if let Some(col) = collect.as_deref_mut() {
            // A column reloaded within its memory keeps it (the memory
            // holds the max): only those pushed past it are raised.
            col.raises.extend(praises.iter().map(|&(ii, jj, dv, m)| (ii, jj, plastic(pack, dv), m)).filter(|r| r.2 > r.3).map(|(ii, jj, v, _)| (ii, jj, v)));
            // Under the series element: each column's state at the end of
            // the step (0022), its strain where it bears load; a block's
            // columns, each as a plain column (`expand_raises`).
            if self.split[e] & 2 == 0 || !self.take_raise_pieces(e, &key, pass_now, col) {
                self.expand_raises(snow, sw, pkraises, pbraises, 0..pkraises.len() + pbraises.len(), &mut col.raises, &mut col.xs);
            }
        }
        for rec in tris.iter() {
            let TriRec { j, k, t3, o: [o_x, o_y], crush, mo, mc, mi, wp, .. } = *rec;
            let mut wsp = wp;
            let swept = &sweptv[rec.swept.0..rec.swept.1];
            let rel = &relv[rec.rel.0..rec.rel.1];
            // Over T: plane, barycentric coefficients, force direction.
            ensure!(j);
            ensure!(j + 1);
            for &i in &t3 {
                vert!(i);
            }
            for w in swept {
                if let Some(cd) = &w.cand {
                    ensure!(cd.ja);
                    ensure!(cd.jb);
                    vert!(vi(cd.ja, cd.ka));
                    vert!(vi(cd.jb, cd.kb));
                }
            }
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
            let pert = |v: T| v - T::cst(v.val());
            let (da, db, dg) = (pert(alpha), pert(beta), pert(gamma));
            let [mut s0, mut sx, mut sy] = mo.lift(da, db, dg);
            let [mut k0, mut kx, mut ky] = if crush { mc.lift(da, db, dg) } else { [T::zero(), T::zero(), T::zero()] };
            // The crush front's momentum (decision 0021): the snow a face
            // crushes leaves at its normal speed v_n = t_n/h (t_n the
            // face's advance along its normal since the last commit), so
            // the crushing part of its contact carries ρ*·v_n² more (ρ* =
            // ρ₀ρ₁/(ρ₁ − ρ₀)): a column pressure K·χ along the face, K =
            // ρ*·v_n², χ the column's crush weight (0 on reload, 1 on the
            // virgin curve). It takes no part in crushing friction (whose
            // weight is the quasi-static crush's), and loads the bristle
            // as the face does.
            let (kin, tnv) = if inert && h > 0.0 && self.ring_last[first_ring + j].is_some() && self.ring_last[first_ring + j + 1].is_some() {
                let tt = |r: usize| ps[r] - Vec3::cst(last(r).expect("travel"));
                let d3 = (tt(j) + tt(j + 1)) * T::cst(0.5);
                let nhat = nt * (T::cst(1.0) / nt.norm());
                // Its value is `front_k`'s, by which the passes skip the
                // crush weights where it is zero: keep the two in step.
                let tn = crate::snow::ramp_r(d3.dot(nhat), law.eps);
                (tn.sq() * (rho_star / (h * h)), tn.val() / (-nhat.z.val()))
            } else {
                (T::zero(), 0.0)
            };
            let kv = kin.val();
            let mut inert_p = 0.0;
            if kv > 0.0 && mi.s[0] > 0.0 {
                let [i0, ix, iy] = mi.lift(da, db, dg);
                s0 += kin * i0;
                sx += kin * ix;
                sy += kin * iy;
                inert_p += kv * i0.val();
                front += mi.s[0] * tnv;
            }
            // Crushing friction over T.
            let (mut kc, mut gate, mut c_hat) = (T::zero(), T::zero(), Vec3::<T>::zero());
            if crush {
                let tt = |r: usize| ps[r] - Vec3::cst(last(r).expect("travel"));
                let d3 = (tt(j) + tt(j + 1)) * T::cst(0.5);
                let nhat = nt * (T::cst(1.0) / nt.norm());
                vert!(vi(j, k));
                vert!(vi(j + 1, k));
                let t_ = verts[vi(j + 1, k)] - verts[vi(j, k)];
                let th = (t_.x.sq() + t_.y.sq()).sqrt();
                c_hat = Vec3::new(-t_.y / th, t_.x / th, T::zero());
                let du = c_hat.dot(d3);
                kc = crush_weight(du) * (du.val().signum() * pack.mu_crush);
                gate = slope_gate((nhat.x * c_hat.x + nhat.y * c_hat.y) / (-nhat.z) * kc.val().signum());
            }
            if swept.iter().any(|w| w.near) && creases_t[j].is_none() {
                crease_verts!(j);
                creases_t[j] = Some(creases[j].iter().map(|&(kk, _)| crease_geom(&verts, nv, j, kk)).collect());
            }
            for w in swept {
                let SweptCol { ii, jj, x, y, zg, m, kr, near, .. } = *w;
                let (xr, yr) = (x - o_x, y - o_y);
                // The filtered surface: own plane plus each nearby
                // crease's bump, and the bumps' slopes.
                let (mut zc, mut gx, mut gy) = (T::zero(), T::zero(), T::zero());
                if near {
                    let ct = creases_t[j].as_ref().expect("creases");
                    for &ci in rel {
                        let c = &ct[ci];
                        let sd = (T::cst(x) - c[0]) * c[2] + (T::cst(y) - c[1]) * c[3];
                        if sd.val().abs() < half {
                            let (b_, db_) = crease_bump(sd, rho);
                            if fdepth {
                                zc += c[4] * b_;
                            }
                            gx += c[4] * db_ * c[2];
                            gy += c[4] * db_ * c[3];
                        }
                    }
                }
                let zbar = alpha + beta * xr + gamma * yr + zc;
                let delta = T::cst(zg) - zbar;
                let bt = w.cand.as_ref().map(|cd| {
                    let js = cd.ja;
                    if !cd.is_line() {
                        return patch(&verts, cd, x, y, zg);
                    }
                    if creases_t[js].is_none() {
                        crease_verts!(js);
                        creases_t[js] = Some(creases[js].iter().map(|&(kk, _)| crease_geom(&verts, nv, js, kk)).collect());
                    }
                    patch(&verts, cd, x, y, zg) - lift_at(&verts, creases_t[js].as_ref().unwrap(), js, cd.ka)
                });
                let mut crush_w = T::zero();
                let (pd, cw) = if series {
                    // Under the series element (decision 0022) the sweep
                    // to b on the crush branch leaves F_k(b) (from the
                    // column's own strain E·x₀), and at memory
                    // M = max(δ_p, F_k(b)) with that strain the law's yield
                    // corner lies at b: above b the column reloads on the
                    // step's line, below it crushes, with no blend.
                    let c0 = law.cross(m);
                    let (_, ds0) = law.kel_corners(m, kr, &c0);
                    let sweep = bt.and_then(|b| {
                        if b.val() <= ds0 {
                            return None;
                        }
                        let (f, df, cf) = law.kel_swept(b.val(), kr, c0.sig);
                        (f > m).then(|| ((b - b.val()) * df + f, cf))
                    });
                    let (mt, cm) = sweep.unwrap_or((T::cst(m), c0));
                    let (dv, mv) = (delta.val(), mt.val());
                    if let Some(col) = collect.as_deref_mut() {
                        let (v, x) = law.kel_commit(dv, mv, kr, &cm);
                        if v > m {
                            col.raises.push((ii, jj, v));
                        }
                        if dv > mv + kr {
                            col.xs.push((ii, jj, x as f32));
                        }
                    }
                    if dv <= mv + kr - law.eps {
                        continue;
                    }
                    let (p, kp, kq, ds, dsd) = law.kel_pressure_dp(dv, mv, kr, &cm);
                    let pd = (delta - dv) * kp + (mt - mv) * kq + p;
                    let cw = ((crush || kv > 0.0) && p > 0.0).then(|| {
                        let (c, dc, dcm) = law.crush_weight_band_dp(dv, mv + kr, ds, dsd);
                        (delta - dv) * dc + (mt - mv) * dcm + c
                    });
                    (pd, cw)
                } else {
                    // One law with the memory M = max(δ_p, F(b)): swept to b
                    // this step, the column holds F(b) where that is deeper
                    // than its own. Above b it reloads elastically from F(b)
                    // (no re-crush by a trailing face), below it crushes on the
                    // virgin curve, and the corners' rounding and the crush
                    // weight are the plain law's, so nothing switches at b = δ
                    // or at F(b) = δ_p (a two-branch form jumped there by up to
                    // |k_e − p_v'|·ε/4 a column, and in crushing friction).
                    let fb = bt.map(|b| plastic_r(pack, b));
                    let mt = match fb {
                        Some(f) if f.val() > m => f,
                        _ => T::cst(m),
                    };
                    // Its reload stiffness (decision 0019): fresh where this
                    // step's sweep sets the memory, the stored column's age's
                    // where not, blended C¹ over F(b) − δ_p ∈ (0, ε) so that the
                    // residual does not jump where the sweep reaches the old
                    // floor.
                    let krt = match fb {
                        Some(f) if aged && f.val() > m && law.kfresh != kr => {
                            let z = f - m;
                            if law.eps <= 0.0 || z.val() >= law.eps {
                                T::cst(law.kfresh)
                            } else {
                                let s_ = z * (1.0 / law.eps);
                                s_.sq() * (s_ * -2.0 + 3.0) * (law.kfresh - kr) + kr
                            }
                        }
                        _ => T::cst(kr),
                    };
                    let (dv, mv, krv) = (delta.val(), mt.val(), krt.val());
                    if let Some(col) = collect.as_deref_mut() {
                        let v = plastic(pack, dv).max(mv);
                        if v > m {
                            col.raises.push((ii, jj, v));
                        }
                    }
                    if dv <= mv - law.eps {
                        continue;
                    }
                    let (p, kp, kq, ds, dsd, pk) = law.pressure_dp_k(dv, mv, krv);
                    let mut pd = (delta - dv) * kp + (mt - mv) * kq + p;
                    if aged {
                        pd += (krt - krv) * pk;
                    }
                    let cw = ((crush || kv > 0.0) && p > 0.0).then(|| {
                        let (c, dc, dcm, dck) = law.crush_weight_dp_k(dv, mv, ds, dsd, krv);
                        let mut cw = (delta - dv) * dc + (mt - mv) * dcm + c;
                        if aged {
                            cw += (krt - krv) * dck;
                        }
                        cw
                    });
                    (pd, cw)
                };
                let mut pin = T::zero();
                if let Some(cw) = cw {
                    if kv > 0.0 {
                        pin = kin * cw;
                        inert_p += pin.val();
                        front += cw.val() * tnv;
                    }
                    if crush {
                        let w = cw * pd;
                        if near {
                            crush_w = w;
                        } else {
                            k0 += w;
                            kx += w * xr;
                            ky += w * yr;
                        }
                    }
                }
                ncols += 1;
                max_sink = max_sink.max(delta.val());
                if near {
                    // Straight to the vertices, along the filtered
                    // surface's normal (N/N_z = (−∇z̄, 1)).
                    let dbar = Vec3::new(-(beta + gx), -(gamma + gy), T::cst(1.0));
                    let w = (pd + pin) * c2;
                    if kv > 0.0 {
                        inertia += dbar.val() * (pin.val() * c2);
                        inert_p -= pin.val();
                    }
                    for (mm, &(la, lb, lc)) in lam.iter().enumerate() {
                        let l = la + lb * xr + lc * yr;
                        let mut fk = dbar * (w * l);
                        if crush {
                            fk -= c_hat * (kc * gate * crush_w * (l * c2));
                        }
                        if let Some(col) = collect.as_deref_mut() {
                            if col.face.len() < nv {
                                col.face.resize(nv, Vec3::ZERO);
                            }
                            col.face[k] += fr.as_ref().map_or(fk.val(), |f| f.dir_back(fk.val()));
                        }
                        fv[t3[mm]] += fk;
                    }
                    let ln = w * dbar.norm();
                    if ln.val() > 0.0 {
                        load += ln;
                        if topw && pd.val() > 0.0 {
                            wload += law.base_weight(pd.val(), &law.cross(m)) * pd.val() * c2 * dbar.norm().val();
                        }
                        first += Vec3::new(T::cst(x), T::cst(y), zbar) * ln;
                    }
                    continue;
                }
                if topw && pd.val() > 0.0 {
                    wsp += law.base_weight(pd.val(), &law.cross(m)) * pd.val();
                }
                s0 += pd + pin;
                sx += (pd + pin) * xr;
                sy += (pd + pin) * yr;
            }
            if s0.val() == 0.0 && k0.val() == 0.0 {
                continue;
            }
            let fdir = dir * T::cst(c2);
            inertia += fdir.val() * inert_p;
            for (m, &(la, lb, lc)) in lam.iter().enumerate() {
                let wsum = la * s0 + lb * sx + lc * sy;
                let mut fk = fdir * wsum;
                if crush {
                    fk -= c_hat * (kc * gate * (la * k0 + lb * kx + lc * ky) * c2);
                }
                if let Some(col) = collect.as_deref_mut() {
                    if col.face.len() < nv {
                        col.face.resize(nv, Vec3::ZERO);
                    }
                    col.face[k] += fr.as_ref().map_or(fk.val(), |f| f.dir_back(fk.val()));
                }
                fv[t3[m]] += fk;
            }
            // Face-normal load and its first moment for the bristle.
            let area = nt.norm() / (-nt.z) * c2;
            let ln = s0 * area;
            if ln.val() > 0.0 {
                load += ln;
                wload += wsp * area.val();
                let zbar = alpha * s0 + beta * sx + gamma * sy;
                first += Vec3::new(sx + s0 * o_x, sy + s0 * o_y, zbar) * area;
            }
        }
        // To the nodes.
        let mut out = [Wrench::<T>::zero(), Wrench::<T>::zero()];
        // Per-ring wrenches for the commit's reports and the diagnostics;
        // a Newton term (cached pass, nothing collected) discards them.
        let rings_out = cache.is_none() || collect.is_some();
        let (mut ring_force, mut ring_moment) = if rings_out { (Vec::with_capacity(nr), Vec::with_capacity(nr)) } else { (Vec::new(), Vec::new()) };
        for r in 0..nr {
            let (mut f, mut m) = (Vec3::<T>::zero(), Vec3::<T>::zero());
            if !have[r] {
                if rings_out {
                    ring_force.push(Vec3::ZERO);
                    ring_moment.push(Vec3::ZERO);
                }
                continue;
            }
            for k in 0..nv {
                if !hv[vi(r, k)] {
                    continue;
                }
                let fk = fv[vi(r, k)];
                if fk.x.val() == 0.0 && fk.y.val() == 0.0 && fk.z.val() == 0.0 {
                    continue;
                }
                f += fk;
                m += (verts[vi(r, k)] - ps[r]).cross(fk);
            }
            let (f, m) = match &fr {
                Some(fm) => (fm.dir_back(f), fm.dir_back(m)),
                None => (f, m),
            };
            if rings_out {
                ring_force.push(f.val());
                ring_moment.push(m.val());
            }
            force += f;
            if f.val() == Vec3::ZERO && m.val() == Vec3::ZERO {
                continue;
            }
            let w = [f.x, f.y, f.z, m.x, m.y, m.z];
            let jac = &jac_of!(r);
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
        if load.val() > 0.0 {
            let centroid = first * (T::cst(1.0) / load);
            let centroid = fr.as_ref().map_or(centroid, |f| f.point_back_t(centroid));
            let nb = if force.val().norm() > 0.0 { force.normalized() } else { Vec3::new(T::zero(), T::zero(), T::cst(1.0)) };
            // Share of node b, linear along the chord (clamped).
            let ab = b.x - a.x;
            let w = (centroid - a.x).dot(ab) / ab.dot(ab);
            let w = if w.val() < 0.0 {
                T::zero()
            } else if w.val() > 1.0 {
                T::cst(1.0)
            } else {
                w
            };
            let va = a.v + a.w.cross(centroid - a.x);
            let vb = b.v + b.w.cross(centroid - b.x);
            let vc = va * (T::cst(1.0) - w) + vb * w;
            let br = &self.bristles[e];
            let z0b = Vec3::<T>::cst(br.z);
            let tang = |v: Vec3<T>| v - nb * nb.dot(v);
            z_trial = tang(z0b) + tang(vc) * T::cst(h);
            let (mus, muk) = pack.friction_with(self.base_share[e]);
            let mu = if br.sliding { muk } else { mus };
            let lim = mu * pack.z_ref;
            let zn = z_trial.norm();
            let z = if zn.val() > lim { z_trial * (T::cst(lim) / zn) } else { z_trial };
            friction = z * (-load / pack.z_ref);
            let (fa, fb) = (friction * (T::cst(1.0) - w), friction * w);
            out[0].f += fa;
            out[0].t += (centroid - a.x).cross(fa);
            out[1].f += fb;
            out[1].t += (centroid - b.x).cross(fb);
        }
        if let Some(col) = collect {
            // Every column swept this step keeps its swept depth (filtered
            // as the surface is), in contact now or not: the candidates
            // here, the rest through the patches that reach beyond them
            // (`imprint`). The lift of an edge along the ski is its start
            // vertex's (ring and vertex alone), shared by every column the
            // edge swept: taken once per edge.
            let mut lifts = Buf::filled(nr * nv, None::<f64>);
            for ((ii, jj), cd) in sw.iter() {
                let js = cd.ja;
                let b = if cd.is_line() {
                    let l = match lifts[vi(js, cd.ka)] {
                        Some(l) => l,
                        None => {
                            ensure!(js);
                            vert!(vi(js, cd.ka));
                            if creases_t[js].is_none() {
                                crease_verts!(js);
                                creases_t[js] = Some(creases[js].iter().map(|&(kk, _)| crease_geom(&verts, nv, js, kk)).collect());
                            }
                            let l = lift_at(&verts, creases_t[js].as_ref().unwrap(), js, cd.ka).val();
                            lifts[vi(js, cd.ka)] = Some(l);
                            l
                        }
                    };
                    cd.b - l
                } else {
                    cd.b
                };
                if series {
                    if let Some(f) = law.kel_sweeps(b, 0.0, cd.xe) {
                        col.raises.push((ii, jj, f));
                    }
                } else {
                    col.raises.push((ii, jj, plastic(pack, b)));
                }
            }
            col.max_sinkage = col.max_sinkage.max(max_sink);
            col.columns += ncols;
        }
        let front_mass = rho_star * c2 * front;
        let inertia = fr.as_ref().map_or(inertia, |f| f.dir_back(inertia));
        ElemEval { out, force, ring_force, ring_moment, load, wload, z_trial, friction, inertia, front_mass }
    }

    fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let ev = self.eval(i, ctx.snow, &s[0], &s[1], ctx.h, &self.sweeps[i], Some(&self.passes[i]), None);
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
    fn stage_tasks(&self, stage: Stage) -> usize {
        match stage {
            Stage::Eval => self.split_eval.len() * PIECES,
            Stage::Raise => self.split_raise.len() * PIECES,
            _ => self.elems.len(),
        }
    }
    fn stage_task(&self, stage: Stage, e: usize, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        match stage {
            Stage::Eval => return self.piece_task(self.split_eval[e / PIECES], e % PIECES, ctx, states),
            Stage::Raise => return self.raise_task(self.split_raise[e / PIECES], e % PIECES, ctx, states),
            Stage::Begin => self.begin_task(e, ctx, states),
            Stage::Commit => {
                let out = self.commit_task(e, ctx, states);
                *self.commit_out[e].lock().expect("commit") = Some(out);
            }
        }
        self.staged[stage as usize].store(true, Relaxed);
    }
    fn begin_step(&mut self, ctx: &EvalCtx, guess: &[BodyState<f64>]) {
        if !std::mem::take(self.staged[Stage::Begin as usize].get_mut()) {
            crate::world::par_map(self.elems.len(), |e| self.begin_task(e, ctx, guess));
        }
        // The new sweeps in; the old kept for their allocations.
        for (sw, buf) in self.sweeps.iter_mut().zip(self.sweep_buf.iter_mut()) {
            std::mem::swap(sw, buf.get_mut().expect("sweep"));
        }
        // Which elements run in pieces this step, from their last pass.
        self.split_eval.clear();
        self.split_raise.clear();
        for (e, p) in self.passes.iter_mut().enumerate() {
            let p = p.get_mut().expect("pass cache");
            let raise_cols = p.kraises.len() + p.braises.iter().map(|b| b.b.n() as usize).sum::<usize>();
            self.split[e] = u8::from(p.ncols >= SPLIT_COLS) | (u8::from(raise_cols >= SPLIT_RAISE_COLS) << 1);
            if self.split[e] & 1 != 0 {
                self.split_eval.push(e);
            }
            if self.split[e] & 2 != 0 {
                self.split_raise.push(e);
            }
        }
        for p in self.passes.iter_mut() {
            let p = p.get_mut().expect("pass cache");
            p.key = None;
            p.strides_set = false;
            p.generation += 1;
            if let Some(f) = p.frozen.take() {
                p.spare = Some(f);
            }
        }
        let snow = ctx.snow;
        assert!(snow.map.as_ref().is_none_or(|m| m.palette.iter().all(|p| p.series == snow.pack.series)), "the columns keep one kind of state: every snow of a world shares `series`");
        assert!(snow.state.is_some() || snow.grids.len() + 1 == snow.classes(), "a snow map is set with Snow::set_map, which gives each snow its grid");
        assert!(snow.state.is_none() || (snow.map.is_none() && snow.top_depth.is_none()), "state fields replace the snow map and the top-depth field (0030)");
        self.reload = (0..snow.grid_count() as u8).map(|k| snow.columns_of(k).reload_table(ctx.t, snow.grid_pack(k))).collect();
        self.decay = (0..snow.grid_count() as u8).map(|k| Self::kelvin_clock(ctx, k).1).collect();
        self.cells = (0..snow.grid_count() as u8).map(|k| snow.columns_of(k).cell()).collect();
        self.step_h = ctx.h;
        self.begun = true;
    }
    fn shift_origin(&mut self, s: &crate::system::Shift) {
        assert!(!self.begun, "ColumnContact::shift_origin within a step");
        let d = s.d;
        for v in self.start.iter_mut().flatten().flatten() {
            *v -= d;
        }
        for p in self.ring_last.iter_mut().flatten() {
            *p -= d;
        }
        for p in self.outline.iter_mut().chain(self.ahead.iter_mut().flatten()) {
            *p = [p[0] - d.x, p[1] - d.y];
        }
        // Each element's lists are in its snow's grid (0028).
        for (e, (raises, tiles, xs)) in self.pending.iter_mut().map(|m| m.get_mut().expect("raises")).enumerate() {
            let k = self.sweeps[e].snow as usize;
            let own;
            let s = if k == 0 {
                s
            } else {
                own = s.at_cell(self.cells[k]);
                &own
            };
            for r in raises.iter_mut() {
                (r.0, r.1) = (r.0 - s.cols.0, r.1 - s.cols.1);
            }
            for r in xs.iter_mut() {
                (r.0, r.1) = (r.0 - s.cols.0, r.1 - s.cols.1);
            }
            for t in tiles.iter_mut() {
                *t = (t.0 - s.tiles.0, t.1 - s.tiles.1);
            }
        }
        for r in self.reports.iter_mut() {
            r.centroid -= d;
        }
        // Rebuilt by the next `begin_step`; keyed on world poses.
        for sw in self.sweeps.iter_mut() {
            *sw = Sweep::default();
        }
        for p in self.passes.iter_mut() {
            p.get_mut().expect("pass cache").key = None;
        }
    }
    fn commit(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        // Without begin_step the commit would evaluate on the last step's
        // sweeps and frozen lists, recorded at another pose (this silently
        // broke the machining bench, 2026-12-09).
        assert!(self.begun, "ColumnContact::commit without begin_step");
        if !std::mem::take(self.staged[Stage::Commit as usize].get_mut()) {
            crate::world::par_map(self.elems.len(), |e| {
                let out = self.commit_task(e, ctx, states);
                *self.commit_out[e].lock().expect("commit") = Some(out);
            });
        }
        self.begun = false;
        let evs: Vec<CommitOut> = self.commit_out.iter_mut().map(|m| m.get_mut().expect("commit").take().expect("commit task")).collect();
        let max_sinkage = evs.iter().fold(0.0f64, |m, (_, c, ..)| m.max(c.max_sinkage));
        let mut columns = 0;
        (self.last_inertia, self.last_front_mass) = (Vec3::ZERO, 0.0);
        self.last_load = (0.0, 0.0);
        self.outline.clear();
        self.ahead.clear();
        for (e, (ev, col, poses, mut verts, outline, ahead)) in evs.into_iter().enumerate() {
            *self.pending[e].get_mut().expect("raises") = (col.raises, col.tiles, col.xs);
            columns += col.columns;
            self.last_inertia += ev.inertia;
            self.last_front_mass += ev.front_mass;
            if ev.load > 0.0 {
                // An element where its snow's top is 0 deep runs on the
                // base itself: all of its load on the base's friction.
                let on_base = self.sweeps[e].pack.as_ref().is_some_and(|p| p.top.is_none());
                self.last_load.0 += ev.load;
                self.last_load.1 += if on_base { ev.load } else { ev.wload };
            }
            let pack = elem_pack(ctx.snow, &self.sweeps[e]);
            let br = &mut self.bristles[e];
            if ev.load <= 0.0 {
                *br = Bristle::default();
                self.base_share[e] = 0.0;
            } else {
                let zn = ev.z_trial.norm();
                let (mus, muk) = pack.friction_with(self.base_share[e]);
                let (ls, lk) = (mus * pack.z_ref, muk * pack.z_ref);
                self.base_share[e] = if pack.top.is_some() { (ev.wload / ev.load).clamp(0.0, 1.0) } else { 0.0 };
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
            // Under state fields (0030): the next step's band is this step's
            // law's. Where that changes, the imprint carries what the element
            // can reach next step (its vertices now and moved on by this
            // step's motion, within the sweep's margin and the move again)
            // into the new band.
            let (next, mut bx) = if ctx.snow.state.is_some() { (ctx.snow.band_of(pack), Some([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY])) } else { (0, None) };
            let mut moved = 0.0f64;
            for ((r, ri), vs) in self.elems[e].rings.clone().enumerate().zip(verts.iter()) {
                if let Some(bx) = bx.as_mut() {
                    let d = self.ring_last[ri].map_or(Vec3::ZERO, |q| poses[r] - q);
                    moved = moved.max(d.x.abs().max(d.y.abs()));
                    for q in vs.iter().flat_map(|&q| [q, q + d]) {
                        *bx = [bx[0].min(q.x), bx[1].max(q.x), bx[2].min(q.y), bx[3].max(q.y)];
                    }
                }
            }
            if let Some(bx) = bx {
                let grow = SWEEP_MARGIN + moved + ctx.snow.max_cell();
                let (from, to) = (self.sweeps[e].snow, next);
                self.carries[e] = (from != to && bx[0] <= bx[1]).then_some((from, to, [bx[0] - grow, bx[1] + grow, bx[2] - grow, bx[3] + grow]));
                self.carried.0 += usize::from(self.carries[e].is_some());
                self.next_band[e] = to;
            }
            for ((r, ri), vs) in self.elems[e].rings.clone().enumerate().zip(verts.iter_mut()) {
                let p = poses[r];
                let f = ev.ring_force[r];
                self.reports[ri] = StationReport { load: f.norm(), force: f, friction: ev.friction * (f.norm() / ev.force.norm().max(1e-300)), centroid: p, max_sinkage, sliding };
                // The new vertices in, the old buffer out to be refilled.
                let new = std::mem::take(vs);
                *vs = self.start[ri].replace(new).unwrap_or_default();
                self.ring_last[ri] = Some(p);
            }
            *self.start_spare[e].get_mut().expect("start") = verts;
            self.outline.extend(outline);
            self.ahead.extend(ahead);
        }
        self.last_columns = columns;
        self.t = ctx.t;
    }
    /// Raises, swept patches, the outline and the regions ahead; the world
    /// then forgets and settles once for every ski ([`Snow::finish_step`]).
    /// With snow by location (0028), each element's into its snow's grid;
    /// every grid keeps the columns near the skis.
    fn imprint(&self, _states: &[BodyState<f64>], snow: &mut Snow) {
        use crate::stats::{self, phase};
        let classes = snow.grid_count() as u8;
        for k in 0..classes {
            let columns = snow.columns_of_mut(k);
            let mine = |e: usize| classes == 1 || self.sweeps[e].snow == k;
            let t0 = crate::stats::mark();
            columns.set_time(self.t);
            let lists: Vec<_> = self.pending.iter().enumerate().filter(|&(e, _)| mine(e)).map(|(_, m)| m.lock().expect("raises")).collect();
            columns.raise_lists(&lists.iter().map(|l| &**l).collect::<Vec<_>>());
            phase(stats::RAISE, t0);
            for (_, sw) in self.sweeps.iter().enumerate().filter(|&(e, _)| mine(e)) {
                for &p in &sw.patches {
                    columns.sweep(p);
                }
            }
            columns.keep(self.t, &self.outline, self.reach);
            columns.ahead(&self.ahead, SWEEP_MARGIN);
        }
        // Under state fields (0030): each element whose band changes carries
        // the memory it can reach next step from its old band's grid into the
        // new one, once every raise and patch of the step is in (read through
        // the old grid's pending patches with its own law).
        let Some(fields) = snow.state.as_ref() else { return };
        let (max, tau) = (fields.carry == crate::snow::state::Carry::Max, snow.pack.reload_tau);
        let Snow { columns, grids, terrain, relief, .. } = snow;
        let surface = |x: f64, y: f64| if relief.is_none() { terrain.height(x, y) } else { terrain.height(x, y) + relief.height(x, y) };
        for (e, c) in self.carries.iter().enumerate() {
            let Some((from, to, bx)) = *c else { continue };
            let law = self.sweeps[e].pack.as_ref().expect("an element's law under state fields").column_eval_at(0.0, self.step_h);
            let mem = |x: f64, y: f64, z: f64| law.swept_memory(surface(x, y) - z);
            let (src, dst): (&crate::snow::Columns, &mut crate::snow::Columns) = match (from, to) {
                (0, t) => (&*columns, &mut grids[t as usize - 1]),
                (f, 0) => (&grids[f as usize - 1], &mut *columns),
                (f, t) if f < t => {
                    let (lo, hi) = grids.split_at_mut(t as usize - 1);
                    (&lo[f as usize - 1], &mut hi[0])
                }
                (f, t) => {
                    let (lo, hi) = grids.split_at_mut(f as usize - 1);
                    (&hi[0], &mut lo[t as usize - 1])
                }
            };
            let n = dst.carry(src, bx, max, tau, &mem);
            self.carried.1.fetch_add(n, std::sync::atomic::Ordering::Relaxed);
        }
    }
    crate::forward_terms!();
}
