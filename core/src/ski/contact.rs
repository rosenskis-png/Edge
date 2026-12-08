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
//! Within a step the memory is the one committed at the step's start, plus
//! the floor the section's vertices swept since (`Bridge`, decision 0003,
//! 2026-12-07 b), and each sweeping vertex is resisted by the crush work it
//! does per unit sideways advance. That is the incremental (backward-Euler)
//! form of the plastic update: with memory frozen at the step start
//! instead, the sideways hold of a skidding edge falls by ≈ travel per step
//! × tan Ψ / depth. The bridges move with the trial pose, so this part is
//! not a gradient of a fixed work; its Jacobian is exact all the same.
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
use crate::snow::{Breakpoint, GridLine, Snow};
use crate::system::{EvalCtx, ForceSystem, TermBodies};

/// 3-point Gauss–Legendre on [−1, 1].
const GAUSS3: [(f64, f64); 3] = [(-0.774_596_669_241_483_4, 5.0 / 9.0), (0.0, 8.0 / 9.0), (0.774_596_669_241_483_4, 5.0 / 9.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSettings {
    /// Longest quadrature piece along a section face (m).
    pub max_piece: f64,
    /// Count the floor the section's vertices swept since the last commit
    /// in the force (`Bridge`). Off, memory is frozen at the step start and
    /// the sideways hold loses ≈ dy·tan Ψ/e per step (0003, 2026-12-07 b).
    pub step_sweep: bool,
}

impl Default for ContactSettings {
    fn default() -> Self {
        Self { max_piece: 0.01, step_sweep: true }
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
    /// Per station and section vertex, (dy/ds, dz/ds): how the vertex moves
    /// in the section frame along the ski (sidecut, thickness). With the
    /// station's tangent it gives the vertex's outline direction, along
    /// which the section is extruded over its slab and slid onto its
    /// reference line (see [`outline`]).
    flare: Vec<Vec<[f64; 2]>>,
    pub settings: ContactSettings,
    bristles: Vec<Bristle>,
    reports: Vec<StationReport>,
    /// Station position at the last commit, and at the one before: the
    /// imprint sweeps the section between them (facets, decision 0003).
    last_commit: Vec<Option<Vec3>>,
    sweep_from: Vec<Option<Vec3>>,
    /// Each station's last plan and the pose it was made at (exact bits).
    /// A plan depends only on the pose, the memory and the last commit, so
    /// within a step it is reused wherever the solver evaluates the same
    /// configuration again (the line search's accepted trial is the next
    /// Jacobian's point, and the commit re-evaluates the converged one).
    /// Cleared at commit and imprint, when the last commit and the memory
    /// change.
    plan_cache: std::sync::Mutex<Vec<Option<CachedPlan>>>,
}

/// A station pose as exact bits (position, then the frame row by row).
type PoseKey = [u64; 12];
/// A pose and the plan made there (`None`: no contact).
type CachedPlan = (PoseKey, Option<std::sync::Arc<Plan>>);

fn pose_key(p: Vec3, r: &Mat3) -> PoseKey {
    let mut k = [0u64; 12];
    k[0] = p.x.to_bits();
    k[1] = p.y.to_bits();
    k[2] = p.z.to_bits();
    for i in 0..3 {
        for j in 0..3 {
            k[3 + 3 * i + j] = r.m[i][j].to_bits();
        }
    }
    k
}

/// Longest station travel between commits treated as one continuous sweep
/// (m); anything longer is a reset and is not swept.
const MAX_SWEEP: f64 = 0.05;

/// Sideways travel of a vertex within a step over which its sweep
/// (`Bridge`: swept floor and crush-work flux) blends in (m): off below
/// SWEEP_RAMP, full above twice it, smoothstep between. Rate-independent
/// cutting resists sideways motion like dry friction (±D per unit advance,
/// set-valued at rest), and bridges appear and vanish as the travel
/// changes sign; at rest or nearly so that stalls Newton. Below the ramp
/// the memory is frozen within the step as before, whose error (≈ travel ×
/// tan Ψ / depth) is then negligible. A numerical regularisation like the
/// bristle's z_ref; assumption, ≪ any contact width.
const SWEEP_RAMP: f64 = 1e-5;

/// Blend weight of a sweep for sideways travel `du` (see [`SWEEP_RAMP`]).
fn sweep_weight<T: Real>(du: T) -> T {
    let x = du.val().abs() / SWEEP_RAMP - 1.0;
    if x <= 0.0 {
        T::zero()
    } else if x >= 1.0 {
        T::cst(1.0)
    } else {
        // smoothstep in |du|, differentiated through du.
        let t = du * (du.val().signum() / SWEEP_RAMP) - 1.0;
        t.sq() * (-t * 2.0 + 3.0)
    }
}

/// Face slope (rise per unit across travel, ahead of the motion) from which
/// crushing friction acts in full: tan 15°, the lowest edge angle Tada
/// (2014) measured. A flat face crushes nothing as it slides across, so
/// μ_c is off there; between the two it blends in (an assumption).
const CRUSH_SLOPE: f64 = 0.267_949_192_431_122_7;

/// C² gate 0 → 1 on the face slope s over [0, CRUSH_SLOPE].
fn slope_gate<T: Real>(s: T) -> T {
    let x = s.val() / CRUSH_SLOPE;
    if x <= 0.0 {
        T::zero()
    } else if x >= 1.0 {
        T::cst(1.0)
    } else {
        let t = s * (1.0 / CRUSH_SLOPE);
        t.sq() * t * (t * (t * 6.0 - 15.0) + 10.0)
    }
}

/// Blend-in of crushing friction over the same travel as [`sweep_weight`],
/// but C²: smootherstep 6t⁵ − 15t⁴ + 10t³.
fn crush_weight<T: Real>(du: T) -> T {
    let x = du.val().abs() / SWEEP_RAMP - 1.0;
    if x <= 0.0 {
        T::zero()
    } else if x >= 1.0 {
        T::cst(1.0)
    } else {
        let t = du * (du.val().signum() / SWEEP_RAMP) - 1.0;
        t.sq() * t * (t * (t * 6.0 - 15.0) + 10.0)
    }
}

/// Quadrature piece: face index and parameter range on it. An end on a
/// memory grid line moves with the face (∇δ_p jumps there).
#[derive(Clone, Copy, Debug)]
struct Piece {
    face: usize,
    s0: Breakpoint,
    s1: Breakpoint,
    /// For an end where a bridge meets the memory's plane: the bridge and
    /// that plane. The line moves with the bridge, so with the vertex.
    k0: Option<(usize, [f64; 3])>,
    k1: Option<(usize, [f64; 3])>,
    /// [`View::lookup`] at the piece's midpoint: the field is one plane
    /// (or bridge) across the piece, so it holds at every point of it.
    look: Look,
}

/// A memory plane and the bridge that sets δ_p there, if any.
type Look = ([f64; 3], Option<usize>);

/// Face parameter of a piece end, moving with the face and, for a bridge
/// kink, with the bridge's plane `tb` (see [`Sweep::planes`]).
fn end_param<T: Real>(bp: &Breakpoint, kink: Option<(usize, [f64; 3])>, tb: &[([T; 3], T)], a: Vec3<T>, b: Vec3<T>) -> T {
    match kink {
        Some((i, m)) => {
            let pl = tb[i].0;
            let (ca, cb) = (pl[1] - m[1], pl[2] - m[2]);
            let level = -pl[0] + m[0];
            let (pa, pb) = (a.x * ca + a.y * cb, b.x * ca + b.y * cb);
            (level - pa) / (pb - pa)
        }
        None => param(bp, a, b),
    }
}

fn fixed(t: f64) -> Breakpoint {
    Breakpoint::fixed(t)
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
    sweep: Sweep,
    /// Station position at the last commit, as of planning (`commit`
    /// records the new one before its report is evaluated).
    from: Option<Vec3>,
}

/// Across-ski frame of a station: u across the ski and w along it (both
/// horizontal).
struct Frame {
    xa: Vec3,
    al: f64,
    w0: f64,
}

impl Frame {
    fn new(p: Vec3, r: &Mat3) -> Option<Self> {
        let xa = r.col(0);
        let al = (xa.x * xa.x + xa.y * xa.y).sqrt();
        (al >= 1e-9).then(|| {
            let mut f = Self { xa, al, w0: 0.0 };
            f.w0 = f.along(p);
            f
        })
    }
    fn across(&self, q: Vec3) -> f64 {
        (-self.xa.y * q.x + self.xa.x * q.y) / self.al
    }
    fn along(&self, q: Vec3) -> f64 {
        (self.xa.x * q.x + self.xa.y * q.y) / self.al
    }
    /// Slides q along direction t (a vertex's outline, see [`outline`])
    /// onto the line w = w0.
    fn slide(&self, q: Vec3, t: Vec3) -> Vec3 {
        q + t * ((self.w0 - self.along(q)) / self.along(t))
    }
    /// Height plane z = c₀ + c_x·x + c_y·y through qa that rises by s per
    /// unit across the ski and contains direction t.
    fn plane_t(&self, qa: Vec3, s: f64, t: Vec3) -> [f64; 3] {
        let (ex, ey) = (-self.xa.y / self.al, self.xa.x / self.al);
        let det = ex * t.y - ey * t.x;
        let cx = (s * t.y - ey * t.z) / det;
        let cy = (ex * t.z - s * t.x) / det;
        [qa.z - cx * qa.x - cy * qa.y, cx, cy]
    }
}

/// Outline direction of a section vertex: how the ski surface through it
/// runs along the ski, per unit of chord, t = x̂ + R·(0, dy/ds, dz/ds). A
/// sidecut edge flares off the centreline by dy/ds; extruding or sliding
/// along x̂ instead puts a carving edge's trace off its own line by that
/// angle times the distance (0007).
fn outline<T: Real>(r: &Mat3<T>, fl: [f64; 2]) -> Vec3<T> {
    r.col(0) + r.mul_vec(Vec3::new(T::zero(), T::cst(fl[0]), T::cst(fl[1])))
}

/// Lower convex hull in (u, z) on w = w0 of the section's vertices at p
/// and, given `shift`, at p + shift (the straight sweep between them;
/// rotation ignored), each vertex slid along its outline. Each point: (u,
/// z, world point, 0 at p / 1 shifted, vertex index).
fn swept_hull(sec: &Section, fl: &[[f64; 2]], p: Vec3, r: &Mat3, fr: &Frame, shift: Option<Vec3>) -> Vec<(f64, f64, Vec3, u8, usize)> {
    let mut pts = Vec::new();
    let shifts: &[Vec3] = match shift {
        Some(d) => &[Vec3::zero(), d],
        None => &[Vec3::zero()],
    };
    for (tag, &dv) in shifts.iter().enumerate() {
        for (i, v) in sec.verts.iter().enumerate() {
            let q = fr.slide(SkiContact::world_vert(p, r, *v) + dv, outline(r, fl[i]));
            pts.push((fr.across(q), q.z, q, tag as u8, i));
        }
    }
    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut hull: Vec<(f64, f64, Vec3, u8, usize)> = Vec::new();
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
    hull
}

/// Floor swept by one vertex of the section between the last commit and
/// the current (trial) configuration: a plane of δ_p over the band of u
/// between where the vertex was (`u_fixed`) and where it is (`u_moving`).
/// The memory still holds the section's faces at the last commit, and the
/// column law the faces now; what neither holds is what the vertices
/// crushed in between: for a convex section in straight translation the
/// swept underside is exactly those three (decision 0003, 2026-12-07 b).
/// Counting it is the incremental (backward-Euler) form of the plastic
/// update: without it the trailing face crushes that strip again at virgin
/// pressure, a first-order error in the step.
///
/// The work dissipated crushing that strip, W_D = ds·∫ D du with D the
/// work a column took from its old δ_p to the strip's depth less what it
/// gives back elastically, belongs to the step's incremental potential too:
/// its gradient acts at the moving vertex (`evaluate`). As the vertex
/// advances, the strip takes over columns from under the faces, whose
/// crush work the column law then no longer counts; W_D keeps it. For a
/// straight cut this gives F_c = tan Ψ·N exactly, whatever the step.
#[derive(Clone, Copy, Debug)]
struct Bridge {
    plane: [f64; 3],
    u_fixed: f64,
    u_moving: f64,
    /// Section vertex at the fixed end (the section as it is, shifted back
    /// to the last commit's position), and δ_p per metre of depth past δ_e
    /// (see `facet_imprint`).
    vertex_fixed: usize,
    scale: f64,
    /// Section vertex that swept the strip.
    vertex: usize,
    /// β = (û·t)/(ŵ·t) of each end's vertex outline t: the band's ends are
    /// the lines through the vertices along their outlines, u − β(w − w0) =
    /// u_end, as the faces and the strip's plane are slid (so the moving
    /// end passes through the vertex and bounds its faces' pieces).
    beta_fixed: f64,
    beta_moving: f64,
    /// Whether the edge joins the last commit's section to the current one
    /// (a vertex sweeping its strip). Otherwise both ends are the last
    /// commit's: part of where the section was, kept as a floor so that
    /// the swept underside stays one continuous field when a current vertex
    /// leaves the hull ("moving" then names the end with the higher u).
    moving: bool,
}

impl Bridge {
    /// Whether the point at (u, w − w0) lies inside the band.
    fn inside(&self, u: f64, dw: f64) -> bool {
        let s = (self.u_moving - self.u_fixed).signum();
        s * (u - self.beta_fixed * dw - self.u_fixed) > 0.0 && s * (u - self.beta_moving * dw - self.u_moving) < 0.0
    }
    /// The band's fixed ends as lines in (x, y), given the sweep's (a, b)
    /// (u = a·x + b·y, w = b·x − a·y) and w0: one, or both for an edge of
    /// the last commit's section.
    fn fixed_lines(&self, a: f64, b: f64, w0: f64) -> impl Iterator<Item = GridLine> {
        let line = move |u: f64, k: f64| {
            let nrm = (1.0 + k * k).sqrt();
            GridLine { a: (a - k * b) / nrm, b: (b + k * a) / nrm, level: (u - k * w0) / nrm }
        };
        let other = (!self.moving).then(|| line(self.u_moving, self.beta_moving));
        std::iter::once(line(self.u_fixed, self.beta_fixed)).chain(other)
    }
}

/// A station's committed imprint (see `facet_imprint`): the swept lower
/// hull's edges as height planes, whose max is the hull's underside, and
/// its two ends as (u, β), the band they bound running along the end
/// vertices' outlines as for [`Bridge`]. The raster is raised from the
/// same planes as the facets, so the two agree on every node.
struct SweptImprint {
    planes: Vec<[f64; 3]>,
    /// Box of the swept slab, [x0, x1, y0, y1], and the shift to the
    /// sweep's other end (zero without a sweep).
    bbox: [f64; 4],
    shift: Vec3,
    ends: [(f64, f64); 2],
    a: f64,
    b: f64,
    w0: f64,
}

impl SweptImprint {
    /// Height of the imprint's underside at (x, y), if inside its band.
    fn z_at(&self, x: f64, y: f64) -> Option<f64> {
        let (u, dw) = (self.a * x + self.b * y, self.b * x - self.a * y - self.w0);
        let [(u0, k0), (u1, k1)] = self.ends;
        (u - k0 * dw >= u0 && u - k1 * dw <= u1).then(|| self.planes.iter().map(|z| z[0] + z[1] * x + z[2] * y).fold(f64::NEG_INFINITY, f64::max))
    }
}

/// A station's bridges and the across-ski coordinate u = a·x + b·y.
#[derive(Clone, Debug, Default)]
struct Sweep {
    bridges: Vec<Bridge>,
    a: f64,
    b: f64,
    /// Along-ski coordinate of the station, w0 (w = b·x − a·y).
    w0: f64,
    /// Terrain tangent plane at the station, h = hc + tx·x + ty·y, and δ_e.
    hc: f64,
    tx: f64,
    ty: f64,
    de: f64,
    /// Station position at the last commit.
    q0: Vec3,
    /// Blend weight of the edges of the last commit's section: that of the
    /// station's own travel across the ski (see [`sweep_weight`]).
    still_w: f64,
}

/// [`Frame`] over any [`Real`], from the station pose.
struct FrameT<T: Real> {
    xa: Vec3<T>,
    inv_al: T,
    w0: T,
}

impl<T: Real> FrameT<T> {
    fn new(p: Vec3<T>, r: &Mat3<T>) -> Self {
        let xa = r.col(0);
        let inv_al = T::cst(1.0) / (xa.x * xa.x + xa.y * xa.y).sqrt();
        let w0 = (xa.x * p.x + xa.y * p.y) * inv_al;
        Self { xa, inv_al, w0 }
    }
    fn across(&self, q: Vec3<T>) -> T {
        (-self.xa.y * q.x + self.xa.x * q.y) * self.inv_al
    }
    fn along(&self, q: Vec3<T>) -> T {
        (self.xa.x * q.x + self.xa.y * q.y) * self.inv_al
    }
    /// As [`Frame::slide`].
    fn slide(&self, q: Vec3<T>, t: Vec3<T>) -> Vec3<T> {
        q + t * ((self.w0 - self.along(q)) / self.along(t))
    }
    /// Unit vector, horizontal, across direction t: the gradient of u after
    /// sliding along t, û − (û·t / ŵ·t)·ŵ.
    fn normal_to(&self, t: Vec3<T>) -> Vec3<T> {
        let beta = self.across(t) / self.along(t);
        let (a, b) = (-self.xa.y * self.inv_al, self.xa.x * self.inv_al);
        let (wx, wy) = (self.xa.x * self.inv_al, self.xa.y * self.inv_al);
        Vec3::new(a - beta * wx, b - beta * wy, T::zero())
    }
}

impl Sweep {
    /// The bridges' δ_p planes with the moving end at the section's vertex
    /// as given (over any [`Real`]): the floor a vertex swept moves with it,
    /// so the Newton matrix sees the strip's true (small) stiffness rather
    /// than k_e against a floor held fixed.
    fn planes<T: Real>(&self, p: Vec3<T>, r: &Mat3<T>, fl: &[[f64; 2]], vert: impl Fn(usize) -> Vec3<T> + Copy) -> Vec<([T; 3], T)> {
        let fr = FrameT::new(p, r);
        let (a, b) = (-fr.xa.y * fr.inv_al, fr.xa.x * fr.inv_al);
        self.bridges
            .iter()
            .map(|br| {
                if !br.moving {
                    // Where the section was: fixed in the world.
                    return (br.plane.map(T::cst), T::cst(self.still_w));
                }
                let (qf, qm) = self.ends(&fr, br, p, r, fl, vert);
                let (uf, um) = (fr.across(qf), fr.across(qm));
                // The plane through q_f rising sl per unit u and containing
                // the ends' mean outline t, as c₀ + c_x·x + c_y·y.
                let sl = (qm.z - qf.z) / (um - uf);
                let t = (outline(r, fl[br.vertex_fixed]) + outline(r, fl[br.vertex])) * T::cst(0.5);
                let det = a * t.y - b * t.x;
                let cx = (sl * t.y - b * t.z) / det;
                let cy = (a * t.z - sl * t.x) / det;
                let c0 = qf.z - cx * qf.x - cy * qf.y;
                let k = br.scale;
                ([(-c0 + (self.hc - self.de)) * k, (-cx + self.tx) * k, (-cy + self.ty) * k], sweep_weight(um - uf))
            })
            .collect()
    }
    /// A bridge's fixed and moving ends on w = w0.
    fn ends<T: Real>(&self, fr: &FrameT<T>, br: &Bridge, p: Vec3<T>, r: &Mat3<T>, fl: &[[f64; 2]], vert: impl Fn(usize) -> Vec3<T>) -> (Vec3<T>, Vec3<T>) {
        let back = Vec3::<T>::cst(self.q0) - p;
        (fr.slide(vert(br.vertex_fixed) + back, outline(r, fl[br.vertex_fixed])), fr.slide(vert(br.vertex), outline(r, fl[br.vertex])))
    }
}

/// Plastic sinkage a station sees during a step: memory, raised by its
/// bridges. The bridges are taken as fixed under differentiation, and the
/// band of each ends at the vertex, which bounds the faces' pieces, so it
/// adds no boundary term.
struct View<'a> {
    mem: &'a crate::snow::Memory,
    sw: &'a Sweep,
}

impl View<'_> {
    /// The memory's plane at (xr, yr) and the index of the bridge that
    /// sets δ_p there, if any.
    fn lookup(&self, xr: f64, yr: f64) -> Look {
        let m = self.mem.plane_at(xr, yr);
        if self.sw.bridges.is_empty() {
            return (m, None);
        }
        let (a, b) = (self.sw.a, self.sw.b);
        let (u, dw) = (a * xr + b * yr, b * xr - a * yr - self.sw.w0);
        let mut best = (None, m[0] + m[1] * xr + m[2] * yr);
        for (i, br) in self.sw.bridges.iter().enumerate() {
            if br.inside(u, dw) {
                let v = br.plane[0] + br.plane[1] * xr + br.plane[2] * yr;
                if v > best.1 {
                    best = (Some(i), v);
                }
            }
        }
        (m, best.0)
    }
    /// The plane of δ_p in the piece around (xr, yr).
    fn plane(&self, xr: f64, yr: f64) -> [f64; 3] {
        self.plane_of(self.lookup(xr, yr))
    }
    fn plane_of(&self, look: Look) -> [f64; 3] {
        match look {
            (_, Some(i)) => self.sw.bridges[i].plane,
            (m, None) => m,
        }
    }
    fn at(&self, x: f64, y: f64) -> f64 {
        let p = self.plane(x, y);
        p[0] + p[1] * x + p[2] * y
    }
    /// δ_p and its gradient at (x, y) in the piece around (xr, yr), with the
    /// bridges' planes `tb` from [`Sweep::planes`].
    fn eval_t<T: Real>(&self, tb: &[([T; 3], T)], x: T, y: T, look: Look) -> (T, T, T) {
        let (pm, br) = look;
        let (m, gx, gy) = (x * pm[1] + y * pm[2] + pm[0], T::cst(pm[1]), T::cst(pm[2]));
        match br {
            // Blended in by the sweep's weight (continuous where the bridge
            // meets the memory, so the region test stays exact).
            Some(i) => {
                let (pl, w) = tb[i];
                let b = x * pl[1] + y * pl[2] + pl[0];
                (m + (b - m) * w, gx + (pl[1] - gx) * w, gy + (pl[2] - gy) * w)
            }
            None => (m, gx, gy),
        }
    }
    /// Memory breakpoints plus, for each bridge, its fixed band end and
    /// the lines where it meets the memory's plane (kinks of δ_p; moving
    /// with the segment like grid lines).
    /// Kinks are also listed in `kinks` as (t, bridge, memory plane).
    fn breakpoints(&self, xa: f64, ya: f64, xb: f64, yb: f64, out: &mut Vec<Breakpoint>, kinks: &mut Vec<(f64, usize, [f64; 3])>) {
        self.mem.breakpoints(xa, ya, xb, yb, out);
        kinks.clear();
        if self.sw.bridges.is_empty() {
            return;
        }
        let mut extra = Vec::new();
        let inside = |line: &GridLine, lo: f64, hi: f64| {
            let t = line.param(xa, ya, xb, yb);
            (t.is_finite() && t > lo.max(1e-12) && t < hi.min(1.0 - 1e-12)).then_some(t)
        };
        for br in &self.sw.bridges {
            for line in br.fixed_lines(self.sw.a, self.sw.b, self.sw.w0) {
                if let Some(t) = inside(&line, 0.0, 1.0) {
                    // The band's fixed end: δ_p may jump there.
                    extra.push(Breakpoint { t, line: Some(line), jump: true });
                }
            }
        }
        for w in out.windows(2) {
            let tm = 0.5 * (w[0].t + w[1].t);
            let m = self.mem.plane_at(xa + (xb - xa) * tm, ya + (yb - ya) * tm);
            for (i, br) in self.sw.bridges.iter().enumerate() {
                let (a, b) = (br.plane[1] - m[1], br.plane[2] - m[2]);
                let norm = (a * a + b * b).sqrt();
                if norm > 1e-12 {
                    let line = GridLine { a: a / norm, b: b / norm, level: (m[0] - br.plane[0]) / norm };
                    if let Some(t) = inside(&line, w[0].t, w[1].t) {
                        // δ_p is continuous here: no jump term, so no line.
                        extra.push(Breakpoint::fixed(t));
                        kinks.push((t, i, m));
                    }
                }
            }
        }
        out.extend(extra);
        out.sort_by(|p, q| p.t.total_cmp(&q.t));
        out.dedup_by(|p, q| (p.t - q.t).abs() < 1e-12);
    }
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
        let sections: Vec<Section> = model.stations.iter().map(|st| Section::new(st.half_width, st.thickness, &tune)).collect();
        let n = model.stations.len();
        // Central differences between neighbouring sections (one-sided at
        // the ends); zero where their vertex lists do not correspond.
        let flare = (0..n)
            .map(|k| {
                let (a, b) = (k.saturating_sub(1), (k + 1).min(n - 1));
                let (sa, sb) = (&sections[a], &sections[b]);
                if a == b || sa.len() != sb.len() || sections[k].len() != sa.len() {
                    return vec![[0.0; 2]; sections[k].len()];
                }
                let ds = model.stations[b].s - model.stations[a].s;
                sa.verts.iter().zip(&sb.verts).map(|(va, vb)| [(vb[0] - va[0]) / ds, (vb[1] - va[1]) / ds]).collect()
            })
            .collect();
        Self {
            name: format!("{} snow contact", model.profile.d.name),
            nodes: model.bodies.clone(),
            stations: model.stations.clone(),
            sections,
            flare,
            settings,
            bristles: vec![Bristle::default(); n],
            reports: vec![StationReport::default(); n],
            last_commit: vec![None; n],
            sweep_from: vec![None; n],
            plan_cache: std::sync::Mutex::new(vec![None; n]),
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

    fn commit_stations(&mut self, ctx: &EvalCtx, states: &[BodyState<f64>]) {
        let pack = &ctx.snow.pack;
        for k in 0..self.stations.len() {
            let (a, b) = self.node_states(k, states);
            let st = &self.stations[k];
            let (p, r) = st.pose(&a, &b);
            // Evaluated against the step's sweep, as in the solve, before
            // the position is recorded.
            let plan = self.plan_cached(k, ctx.snow, p, &r);
            self.sweep_from[k] = self.last_commit[k];
            self.last_commit[k] = Some(p);
            let Some(plan) = plan else {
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

    /// [`SkiContact::plan`] through the per-station cache (see `plan_cache`).
    fn plan_cached(&self, k: usize, snow: &Snow, p: Vec3, r: &Mat3) -> Option<std::sync::Arc<Plan>> {
        let key = pose_key(p, r);
        if let Some((kk, plan)) = &self.plan_cache.lock().expect("plan cache")[k]
            && *kk == key
        {
            return plan.clone();
        }
        let plan = self.plan(k, snow, p, r).map(std::sync::Arc::new);
        self.plan_cache.lock().expect("plan cache")[k] = Some((key, plan.clone()));
        plan
    }

    fn clear_plans(&self) {
        self.plan_cache.lock().expect("plan cache").iter_mut().for_each(|c| *c = None);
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
        let sweep = self.sweep(k, snow, p, r);
        let mem = View { mem: &snow.memory, sw: &sweep };
        let mut pieces = Vec::new();
        let mut ts = Vec::new();
        let mut kinks = Vec::new();
        let mut cuts = Vec::new();
        for j in (0..n).filter(|&j| lower[j]) {
            let (a, b) = (verts[j], verts[(j + 1) % n]);
            let d = b - a;
            let len = d.norm();
            let at = |s: f64| a + d * s;
            mem.breakpoints(a.x, a.y, b.x, b.y, &mut ts, &mut kinks);
            let kink = |t: f64| kinks.iter().find(|k| k.0 == t).map(|k| (k.1, k.2));
            // Subdivide to the longest allowed piece. Between breakpoints
            // δ_p is one plane (or bridge): looked up once, at the middle.
            let max_dt = self.settings.max_piece / len;
            cuts.clear();
            for w in ts.windows(2) {
                let m = ((w[1].t - w[0].t) / max_dt).ceil().max(1.0) as usize;
                let qw = at(0.5 * (w[0].t + w[1].t));
                let look = mem.lookup(qw.x, qw.y);
                cuts.push((w[0], look));
                for i in 1..m {
                    cuts.push((fixed(w[0].t + (w[1].t - w[0].t) * i as f64 / m as f64), look));
                }
            }
            cuts.push((fixed(1.0), ([0.0; 3], None)));
            for w in cuts.windows(2) {
                let ((b0, look), (b1, _)) = (w[0], w[1]);
                let (s0, s1) = (b0.t, b1.t);
                let pl = mem.plane_of(look);
                let dp_at = |q: Vec3| pl[0] + pl[1] * q.x + pl[2] * q.y;
                let g1 = |s: f64| {
                    let q = at(s);
                    depth(q) - dp_at(q)
                };
                // Elastic → virgin boundary δ = δ*(δ_p). (Not k_e(δ−δ_p) − p_v(δ):
                // on virgin snow that is identically zero along the elastic
                // ramp, hiding the kink at the crush onset δ_e.)
                let g2 = |s: f64| {
                    let q = at(s);
                    depth(q) - pack.crossing(dp_at(q).max(0.0))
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
                    if pack.pressure(dl, dp_at(q)) > 0.0 {
                        pieces.push(Piece { face: j, s0: v[0], s1: v[1], k0: kink(v[0].t), k1: kink(v[1].t), look });
                    }
                }
            }
        }
        Some(Plan { pieces, sweep, from: self.last_commit[k] })
    }

    /// The station's bridges (see [`Bridge`]) from its position at the
    /// last commit to (p, r).
    fn sweep(&self, k: usize, snow: &Snow, p: Vec3, r: &Mat3) -> Sweep {
        let none = Sweep::default();
        let Some(q0) = self.last_commit[k].filter(|_| self.settings.step_sweep) else { return none };
        let d = q0 - p;
        if d.norm() > MAX_SWEEP || d.norm() < 1e-12 {
            return none;
        }
        let Some(fr) = Frame::new(p, r) else { return none };
        let fl = &self.flare[k];
        let hull = swept_hull(&self.sections[k], fl, p, r, &fr, Some(d));
        let terrain = &snow.terrain;
        let de = snow.pack.elastic_limit();
        let h0 = terrain.height(p.x, p.y);
        let (tx, ty) = terrain.gradient(p.x, p.y);
        let mut bridges = Vec::new();
        for e in hull.windows(2) {
            let du = e[1].0 - e[0].0;
            // An edge of the current section is the faces themselves.
            if (e[0].3 == 0 && e[1].3 == 0) || du < 1e-12 {
                continue;
            }
            let dl = (terrain.height(e[0].2.x, e[0].2.y) - e[0].2.z).max(terrain.height(e[1].2.x, e[1].2.y) - e[1].2.z);
            if dl <= de {
                continue;
            }
            // δ_p = plastic_after(δ) as in `facet_imprint` (affine past δ_e).
            let scale = snow.pack.plastic_after(dl) / (dl - de);
            let z = fr.plane_t(e[0].2, (e[1].1 - e[0].1) / du, (outline(r, fl[e[0].4]) + outline(r, fl[e[1].4])) * 0.5);
            let plane = [scale * (h0 - tx * p.x - ty * p.y - z[0] - de), scale * (tx - z[1]), scale * (ty - z[2])];
            // Tag 1 is the last commit (fixed), tag 0 the current pose.
            let (f, m) = if e[0].3 == 1 && e[1].3 == 0 { (e[0], e[1]) } else if e[0].3 == 0 { (e[1], e[0]) } else { (e[0], e[1]) };
            let beta = |v: usize| {
                let t = outline(r, fl[v]);
                fr.across(t) / fr.along(t)
            };
            bridges.push(Bridge { plane, u_fixed: f.0, u_moving: m.0, vertex_fixed: f.4, scale, vertex: m.4, beta_fixed: beta(f.4), beta_moving: beta(m.4), moving: e[0].3 != e[1].3 });
        }
        let still_w = sweep_weight(fr.across(d));
        Sweep { bridges, a: -fr.xa.y / fr.al, b: fr.xa.x / fr.al, w0: fr.w0, still_w, hc: h0 - tx * p.x - ty * p.y, tx, ty, de, q0 }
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
        let mem = View { mem: &snow.memory, sw: &plan.sweep };
        let vert = |j: usize| p + r.mul_vec(Vec3::new(T::zero(), T::cst(sec.verts[j][0]), T::cst(sec.verts[j][1])));
        let fl = &self.flare[k];
        let tb = plan.sweep.planes(p, &r, fl, vert);
        let sw = &plan.sweep;
        let fr = FrameT::new(p, &r);
        // Crushing friction (μ_c, see [`Snowpack::mu_crush`]) resists the
        // station's travel since the last commit across each face's outline
        // (rotation within a step ignored, as in the sweep), ramped in as
        // the crush-work flux is. It depends on nothing else, so it stays
        // continuous where the sweep's bridges appear or vanish.
        let travel = plan.from.filter(|q0| (p.val() - *q0).norm() <= MAX_SWEEP).map(|q0| p - Vec3::cst(q0));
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
            let (s0, s1) = (end_param(&pc.s0, pc.k0, &tb, va, vb), end_param(&pc.s1, pc.k1, &tb, va, vb));
            // Crushing friction acts where the across travel crushes: the
            // face rises ahead of the motion, slope (n·ĉ)/(−n_z) > 0, with ĉ
            // across the face's outline.
            let c_hat = fr.normal_to((outline(&r, fl[j]) + outline(&r, fl[(j + 1) % n])) * T::cst(0.5));
            let kc = travel.map_or(T::zero(), |d| {
                let du = c_hat.dot(d);
                crush_weight(du) * (du.val().signum() * pack.mu_crush)
            });
            let gate = if kc.val() == 0.0 || foot.val() <= 1e-9 {
                T::zero()
            } else {
                slope_gate((nrm.x * c_hat.x + nrm.y * c_hat.y) / foot * kc.val().signum())
            };
            for (xi, wg) in GAUSS3 {
                let s = s0 + (s1 - s0) * (0.5 * (1.0 + xi));
                let q = va + (vb - va) * s;
                let dl = snow.terrain.height(q.x, q.y) - q.z;
                let (dp, gx, gy) = mem.eval_t(&tb, q.x, q.y, pc.look);
                let pr = pack.pressure(dl, dp);
                let psi = pack.energy(dl, dp);
                let psi_p = pack.energy_dp(dl, dp);
                let (tx, ty) = snow.terrain.gradient(q.x, q.y);
                max_sinkage = max_sinkage.max(dl.val());
                let w = (s1 - s0) * (ds * len * 0.5 * wg);
                // (p·g − ψ_p·G)·a·w
                let phi = Vec3::new(-pr * tx - psi_p * gx, -pr * ty - psi_p * gy, pr) * (foot * w);
                f += phi;
                m += (q - p).cross(phi) + nxz * (psi * w);
                // μ_c on this point's vertical load, weighted by how far
                // into the reload band toward crushing it is (0 at δ_p, 1
                // from δ* on): continuous, so the band's ends can stay fixed.
                // A face at yield but not rising ahead (a flat base sliding
                // over its own imprint) is gated off above.
                if gate.val() != 0.0 && pr.val() > 0.0 {
                    let band = pack.crossing_r(dp) - dp;
                    let chi = if band.val() <= 0.0 || dl.val() >= dp.val() + band.val() { T::cst(1.0) } else { (dl - dp) / band };
                    let fe = c_hat * (-(kc * gate * chi * phi.z));
                    f += fe;
                    m += (q - p).cross(fe);
                }
                // Face-normal pressure for friction: −n·φ, where it pushes.
                let pn = -nrm.dot(phi);
                if pn.val() > 0.0 {
                    load += pn;
                    first += q * pn;
                }
            }
            // Ends on lines move with the face. Where δ_p jumps across such
            // a line (a bridge's fixed end), moving it changes the work by ψ
            // there: −∂/∂x of ∫ψ over a moving range. Where δ_p is
            // continuous (every memory line) the two pieces' terms would
            // cancel; they are left out, as near a face parallel to the line
            // (dn → 0) their roundoff would not.
            for (end, s, sgn) in [(&pc.s0, s0, -1.0), (&pc.s1, s1, 1.0)] {
                let Some(l) = end.line.filter(|_| end.jump) else { continue };
                let q = va + (vb - va) * s;
                let dl = snow.terrain.height(q.x, q.y) - q.z;
                let dp = mem.eval_t(&tb, q.x, q.y, pc.look).0;
                let psi = pack.energy(dl, dp);
                let dn = (vb.x - va.x) * l.a + (vb.y - va.y) * l.b;
                let k = psi * foot * (ds * len * sgn) / dn;
                let fj = Vec3::new(k * l.a, k * l.b, T::zero());
                f += fj;
                m += (q - p).cross(fj);
            }
        }
        // Work dissipated in the swept strips (W_D, see [`Bridge`]): as the
        // vertex advances across the ski, each unit of advance crushes one
        // more column from its old δ_p to the vertex's depth, so
        // ∂W_D/∂u_m = ds·sgn(u_m − u_f)·D(u_m). The variational form also
        // has terms in the strip's depth, (z_m − z_f)·∫D_δσ in u and
        // −L·∫D_δσ in z: an O(step) support from crushing the whole strip
        // deeper along a straight-line path. A real cut at constant depth
        // has no such support, and without them the straight cut gives
        // F_c = tan Ψ·N, F_z = N exactly at any step, so they are left out.
        for br in sw.bridges.iter().filter(|br| br.moving) {
            let (qf, qm) = sw.ends(&fr, br, p, &r, fl, vert);
            let du = fr.across(qm) - fr.across(qf);
            let sg = sweep_weight(du) * du.val().signum();
            if sg.val() == 0.0 {
                continue;
            }
            let dm = snow.terrain.height(qm.x, qm.y) - qm.z;
            let qmv = qm.val();
            // Old δ_p under the vertex, moving with it (its slope is part of
            // the Newton matrix).
            let old = snow.memory.eval_in(qm.x, qm.y, qmv.x, qmv.y);
            // D: work from the old δ_p to the vertex's depth less the
            // elastic part given back; zero unless the column was crushed.
            if dm.val() <= pack.crossing(old.val().max(0.0)) {
                continue;
            }
            let d_end = pack.energy(dm, old) - pack.virgin(dm).sq() * (0.5 / pack.ke);
            let dw_du = d_end * sg * ds;
            // ∂u/∂x of the moving end slid along its outline.
            let fd = fr.normal_to(outline(&r, fl[br.vertex])) * (-dw_du);
            f += fd;
            m += (qm - p).cross(fd);
            // Its normal part on the leading face counts as friction load.
            let lead = [(br.vertex + n - 1) % n, br.vertex]
                .iter()
                .map(|&jf| {
                    let nrm = r.mul_vec(Vec3::new(T::zero(), T::cst(sec.normals[jf][0]), T::cst(sec.normals[jf][1])));
                    -nrm.dot(fd)
                })
                .fold(T::zero(), |a, b| if b.val() > a.val() { b } else { a });
            if lead.val() > 0.0 {
                load += lead;
                first += qm * lead;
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
        let Some(plan) = self.plan_cached(i, ctx.snow, p, &r) else { return };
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
                let dp = View { mem: &snow.memory, sw: &plan.sweep }.at(q.x, q.y);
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
        let (p, r) = st.pose(&a, &b);
        let half = 0.5 * st.tributary;
        let from = self.sweep_from[k];
        let (facets, imprint) = Self::facet_imprint(sec, &self.flare[k], from, p, &r, half, snow);
        // The raster is raised at the nodes under the same swept imprint as
        // the facets (one imprint, two representations that agree at every
        // node; decision 0003, 2026-12-08 c), over the slab at either end
        // of the sweep.
        let mut marks = Vec::new();
        if let Some(im) = &imprint {
            let c = snow.memory.cell();
            let [x0, x1, y0, y1] = im.bbox;
            let (i0, i1) = ((x0 / c).ceil() as i64, (x1 / c).floor() as i64);
            let (j0, j1) = ((y0 / c).ceil() as i64, (y1 / c).floor() as i64);
            for gi in i0..=i1 {
                for gj in j0..=j1 {
                    let (x, y) = (gi as f64 * c, gj as f64 * c);
                    let Some(z) = im.z_at(x, y) else { continue };
                    let q = Vec3::new(x, y, z);
                    let in_slab = |o: Vec3| r.tmul_vec(q - o).x.abs() <= half;
                    if !(in_slab(p) || in_slab(p + im.shift)) {
                        continue;
                    }
                    let dl = snow.terrain.height(x, y) - z;
                    if dl > 0.0 {
                        marks.push((gi, gj, snow.pack.plastic_after(dl)));
                    }
                }
            }
        }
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
    #[allow(clippy::too_many_arguments)]
    fn facet_imprint(sec: &Section, fl: &[[f64; 2]], from: Option<Vec3>, p: Vec3, r: &Mat3, half: f64, snow: &mut Snow) -> (Vec<((i64, i64), Vec<[f64; 3]>)>, Option<SweptImprint>) {
        let Some(fr) = Frame::new(p, r) else { return (Vec::new(), None) };
        let across = |q: Vec3| fr.across(q);
        let shift = from.filter(|q| (*q - p).norm() <= MAX_SWEEP).map(|q| q - p);
        let hull = swept_hull(sec, fl, p, r, &fr, shift);
        // Outline direction at each hull point (see [`outline`]), and how
        // far a plane's span across the ski drifts over the slab.
        let t_at = |h: &(f64, f64, Vec3, u8, usize)| outline(r, fl[h.4]);
        let drift = half * hull.iter().map(|h| (fr.across(t_at(h)) / fr.along(t_at(h))).abs()).fold(0.0, f64::max);
        // Each hull edge as a height plane z = c₀ + c_x·x + c_y·y, with its
        // span across the ski.
        let mut fp: Vec<(f64, f64, [f64; 3])> = Vec::new();
        for e in hull.windows(2) {
            let du = e[1].0 - e[0].0;
            if du < 1e-12 {
                continue;
            }
            fp.push((e[0].0, e[1].0, fr.plane_t(e[0].2, (e[1].1 - e[0].1) / du, (t_at(&e[0]) + t_at(&e[1])) * 0.5)));
        }
        if fp.is_empty() {
            return (Vec::new(), None);
        }
        let beta = |h: &(f64, f64, Vec3, u8, usize)| {
            let t = t_at(h);
            fr.across(t) / fr.along(t)
        };
        let (h0, h1) = (&hull[0], &hull[hull.len() - 1]);
        let mut bbox = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
        for h in &hull {
            for q in [h.2 + t_at(h) * half, h.2 - t_at(h) * half] {
                bbox = [bbox[0].min(q.x), bbox[1].max(q.x), bbox[2].min(q.y), bbox[3].max(q.y)];
            }
        }
        let imprint = SweptImprint {
            planes: fp.iter().map(|f| f.2).collect(),
            bbox,
            shift: shift.unwrap_or_else(Vec3::zero),
            ends: [(h0.0, beta(h0)), (h1.0, beta(h1))],
            a: -fr.xa.y / fr.al,
            b: fr.xa.x / fr.al,
            w0: fr.w0,
        };
        let terrain = &snow.terrain;
        let depth = |x: f64, y: f64| terrain.height(x, y) - fp.iter().map(|f| f.2[0] + f.2[1] * x + f.2[2] * y).fold(f64::NEG_INFINITY, f64::max);
        // Lines along the ski that trigger detail: interior hull vertices
        // below the surface, and crossings of the surface between vertices.
        let mut lines: Vec<(Vec3, Vec3)> = Vec::new();
        let dz: Vec<f64> = hull.iter().map(|h| terrain.height(h.2.x, h.2.y) - h.2.z).collect();
        for k in 0..hull.len() {
            if k > 0 && k + 1 < hull.len() && dz[k] > 0.0 {
                lines.push((hull[k].2, t_at(&hull[k])));
            }
            if k + 1 < hull.len() && (dz[k] > 0.0) != (dz[k + 1] > 0.0) {
                let t = dz[k] / (dz[k] - dz[k + 1]);
                lines.push((hull[k].2 + (hull[k + 1].2 - hull[k].2) * t, (t_at(&hull[k]) + t_at(&hull[k + 1])) * 0.5));
            }
        }
        let c = snow.memory.cell();
        let cell_of = |q: Vec3| ((q.x / c).floor() as i64, (q.y / c).floor() as i64);
        let steps = ((2.0 * half / (0.125 * c)).ceil() as usize).max(1);
        // Each line sample's cell and depth, kept as the deepest per cell.
        let mut deepest: std::collections::HashMap<(i64, i64), f64> = std::collections::HashMap::new();
        for &(q0, t) in &lines {
            for i in 0..=steps {
                let q = q0 + t * (-half + 2.0 * half * i as f64 / steps as f64);
                let d = depth(q.x, q.y);
                deepest.entry(cell_of(q)).and_modify(|m| *m = m.max(d)).or_insert(d);
            }
        }
        let mut cells: std::collections::BTreeSet<(i64, i64)> = deepest.keys().copied().collect();
        for &(ci, cj) in &cells {
            snow.memory.make_detailed(ci, cj);
        }
        // Every detailed cell under the sweep receives the facet.
        let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for h in &hull {
            for q in [h.2 + t_at(h) * half, h.2 - t_at(h) * half] {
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
            if let Some(&d) = deepest.get(&(ci, cj)) {
                dl = dl.max(d);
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
            let (u0, u1) = (u0 - drift, u1 + drift);
            let planes: Vec<[f64; 3]> = fp
                .iter()
                .filter(|(lo, hi, _)| *hi >= u0 && *lo <= u1)
                .map(|(_, _, z)| [scale * (h0 - tx * xc - ty * yc - z[0] - de), scale * (tx - z[1]), scale * (ty - z[2])])
                .collect();
            out.push(((ci, cj), planes));
        }
        (out, Some(imprint))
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
        self.commit_stations(ctx, states);
        // The last commit moved: every cached plan's sweep is stale.
        self.clear_plans();
    }

    fn imprint(&self, states: &[BodyState<f64>], snow: &mut Snow) {
        self.clear_plans();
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
