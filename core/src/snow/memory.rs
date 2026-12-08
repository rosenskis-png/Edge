//! Snow memory: the plastic sinkage δ_p(x, y) left by everything that has
//! compacted the snow, stored at the nodes of a fine square grid and
//! interpolated linearly on triangles (each cell split along its
//! (i,j)–(i+1,j+1) diagonal). The field is therefore continuous and exactly
//! linear along any straight segment between grid-line crossings, which is
//! what the contact integration needs.
//!
//! Tiles are allocated only where the snow has been compacted. A linear
//! interpolant misplaces any kink inside a cell: it under-remembers a
//! concave one (the groove a sharp edge cuts, far below the cell size on
//! hard snow) and over-remembers a convex one (the front where a ski base
//! leaves the surface). So a cell that a ski's imprint kinks in becomes
//! *detailed* (decision 0003): it keeps its own corner values, frozen when it
//! became detailed, plus *facets*, the exact imprints of the cross-sections
//! committed over it since. Its field is max(own corners' interpolant,
//! facets): piecewise linear with kinks on world-fixed lines.
//!
//! Neighbouring cells need not agree on their shared border (a facet's
//! groove sits above the neighbour's node chord; frozen corners lag the live
//! nodes). A jump there makes the contact work discontinuous in the ski's
//! pose wherever a face lies along the border, which Newton cannot solve.
//! So each cell's field also reaches into its neighbours as a *halo*: its
//! own field on the side (or corner) facing them, tapered by HALO_SLOPE per
//! metre of L∞ distance; a detailed cell gets the live raster's halo from
//! its plain neighbours likewise. The field is the max of a cell's own terms
//! and the halos reaching it: continuous everywhere, and equal to the cell's
//! own field except in a band of width (disagreement)/HALO_SLOPE along a
//! border where the neighbour's side is higher.

use crate::math::Real;
use std::collections::{BTreeMap, HashMap};
use std::hash::{BuildHasherDefault, Hasher};

/// Multiplicative hash for cell coordinates (FxHash's step): cheap, and
/// enough for grid keys.
#[derive(Default, Clone, Copy)]
struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(b as u64);
        }
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_i64(&mut self, v: i64) {
        self.write_u64(v as u64);
    }
}

type CellMap<V> = HashMap<(i64, i64), V, BuildHasherDefault<CellHasher>>;
/// A plane as a linear function of a segment's parameter t: (value at
/// t = 0, slope, the plane).
type Line1 = (f64, f64, [f64; 3]);
/// Lines and their groups, as in [`Terms`].
/// The detail of the 3×3 cells around one ([`Memory::around`]).
type Around<'a> = [Option<&'a Detail>; 9];

const TILE: i64 = 64;
/// Facets kept per cell. Assumption: enough for an edge, its bevel and a
/// few overlapping passes; the one adding least is dropped beyond it.
const FACETS_PER_CELL: usize = 4;
/// Sample rows (and columns) per cell for the facet coverage test.
const FACET_SAMPLES: usize = 9;
/// A facet no more than this above the rest of the field is dropped (m).
const FACET_TOL: f64 = 1e-9;
/// Taper of a cell's halo into its neighbours, dδ_p per unit L∞ distance
/// (decision 0003, 2026-12-07 e). Assumption: steep enough that the band it
/// smooths is narrow (1 µm per 50 µm of disagreement) and that a halo falls
/// below the field within one cell (disagreements under HALO_SLOPE·cell =
/// 0.1 m at 2 mm); it only rounds walls steeper than 88.9° at borders.
const HALO_SLOPE: f64 = 50.0;
/// A halo no more than this above a cell's own field over a breakpoint
/// interval (m) is left out there: roundoff where the two agree.
const HALO_TOL: f64 = 1e-12;
/// Slope difference below which two facets count as the same cross-section
/// in the same orientation, candidates for merging into one sweep.
const FACET_SLOPE_TOL: f64 = 1e-6;

#[derive(Clone, Debug)]
pub struct Memory {
    cell: f64,
    tiles: BTreeMap<(i64, i64), Vec<f32>>,
    detail: CellMap<Detail>,
}

/// A detailed cell: its own corner values (nodes (i, j), (i+1, j),
/// (i, j+1), (i+1, j+1)) and facets.
#[derive(Clone, Debug)]
struct Detail {
    corners: [f64; 4],
    facets: Vec<Facet>,
    /// An upper bound of its own field over the cell (for skipping halos).
    top: f64,
}

impl Detail {
    /// Sets `top`: the highest corner, or the highest facet bound (each
    /// facet lies under every one of its planes, whose max over the cell is
    /// at a corner).
    fn set_top(&mut self, i: i64, j: i64, c: f64) {
        let pts = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)].map(|(a, b)| (a as f64 * c, b as f64 * c));
        let corner_max = |p: &[f64; 3]| pts.iter().map(|&(x, y)| p[0] + p[1] * x + p[2] * y).fold(f64::NEG_INFINITY, f64::max);
        self.top = self.corners.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        for f in &self.facets {
            self.top = self.top.max(f.planes.iter().map(corner_max).fold(f64::INFINITY, f64::min));
        }
    }
}

/// Where the field's terms are wanted, for skipping halos that cannot win
/// there.
#[derive(Clone, Copy)]
enum Near {
    Point(f64, f64),
    Segment(f64, f64, f64, f64),
}

/// The plastic sinkage one committed ski cross-section left over one cell:
/// δ_p = min_j (c₀ + c_x·x + c_y·y), one plane per lower face, ordered
/// across the ski. A ski's underside is convex, so its imprint is concave
/// and a facet holds it exactly at any cell size.
#[derive(Clone, Debug)]
struct Facet {
    planes: Vec<[f64; 3]>,
}

impl Facet {
    /// If `other` is the same cross-section in the same orientation (planes
    /// differing only along one horizontal direction n and in offset), the
    /// concave envelope of the two, as a facet: the straight sweep from one
    /// to the other, which is their exact union when the sweeps are
    /// contiguous (the caller checks that).
    fn merged(&self, other: &Facet) -> Option<Facet> {
        let g0 = [self.planes[0][1], self.planes[0][2]];
        let gl = self.planes[self.planes.len() - 1];
        let (dx, dy) = (gl[1] - g0[0], gl[2] - g0[1]);
        let dn = (dx * dx + dy * dy).sqrt();
        if dn < FACET_SLOPE_TOL {
            return None;
        }
        let n = [dx / dn, dy / dn];
        // Each plane as φ(u) = c + s·u on u = n·x, after the common g0·x.
        let to_1d = |p: &[f64; 3]| -> Option<(f64, f64)> {
            let (ex, ey) = (p[1] - g0[0], p[2] - g0[1]);
            let s = ex * n[0] + ey * n[1];
            ((ex - s * n[0]).abs() + (ey - s * n[1]).abs() < FACET_SLOPE_TOL).then_some((p[0], s))
        };
        let a: Option<Vec<(f64, f64)>> = self.planes.iter().map(to_1d).collect();
        let b: Option<Vec<(f64, f64)>> = other.planes.iter().map(to_1d).collect();
        let (a, b) = (a?, b?);
        let smax = |v: &[(f64, f64)]| v.iter().map(|q| q.1).fold(f64::NEG_INFINITY, f64::max);
        let smin = |v: &[(f64, f64)]| v.iter().map(|q| q.1).fold(f64::INFINITY, f64::min);
        if (smax(&a) - smax(&b)).abs() > FACET_SLOPE_TOL || (smin(&a) - smin(&b)).abs() > FACET_SLOPE_TOL {
            return None;
        }
        // Vertices of each profile (min of lines, slopes descending), plus a
        // far point on each end ray; the envelope is their upper hull.
        let verts = |v: &[(f64, f64)]| -> Vec<(f64, f64)> {
            let mut l = v.to_vec();
            l.sort_by(|p, q| q.1.total_cmp(&p.1).then(p.0.total_cmp(&q.0)));
            let mut env: Vec<(f64, f64)> = Vec::new();
            for line in l {
                if let Some(last) = env.last()
                    && (last.1 - line.1).abs() < 1e-15
                {
                    continue; // parallel: the lower one (first, by sort) wins
                }
                while env.len() >= 2 {
                    let (p, q) = (env[env.len() - 2], env[env.len() - 1]);
                    // q is useless if p and line meet at or before p and q do.
                    let upq = (q.0 - p.0) / (p.1 - q.1);
                    let upl = (line.0 - p.0) / (p.1 - line.1);
                    if upl <= upq {
                        env.pop();
                    } else {
                        break;
                    }
                }
                env.push(line);
            }
            let far = 1.0;
            let mut out = Vec::new();
            let (f, l) = (env[0], env[env.len() - 1]);
            out.push((-far, f.0 - f.1 * far));
            for w in env.windows(2) {
                let u = (w[1].0 - w[0].0) / (w[0].1 - w[1].1);
                out.push((u, w[0].0 + w[0].1 * u));
            }
            out.push((far, l.0 + l.1 * far));
            out
        };
        let mut pts = verts(&a);
        pts.extend(verts(&b));
        pts.sort_by(|p, q| p.0.total_cmp(&q.0).then(q.1.total_cmp(&p.1)));
        let mut hull: Vec<(f64, f64)> = Vec::new();
        for pt in pts {
            while hull.len() >= 2 {
                let (o, q) = (hull[hull.len() - 2], hull[hull.len() - 1]);
                if (q.0 - o.0) * (pt.1 - o.1) - (q.1 - o.1) * (pt.0 - o.0) >= 0.0 {
                    hull.pop();
                } else {
                    break;
                }
            }
            hull.push(pt);
        }
        let planes: Vec<[f64; 3]> = hull
            .windows(2)
            .filter(|e| e[1].0 - e[0].0 > 1e-15)
            .map(|e| {
                let s = (e[1].1 - e[0].1) / (e[1].0 - e[0].0);
                [e[0].1 - s * e[0].0, g0[0] + s * n[0], g0[1] + s * n[1]]
            })
            .collect();
        (!planes.is_empty()).then_some(Facet { planes })
    }

    /// The active (lowest) plane at (x, y) and its value.
    fn active(&self, x: f64, y: f64) -> ([f64; 3], f64) {
        let mut best = (self.planes[0], f64::INFINITY);
        for p in &self.planes {
            let v = p[0] + p[1] * x + p[2] * y;
            if v < best.1 {
                best = (*p, v);
            }
        }
        best
    }
}

/// A line a·x + b·y = level: a memory grid line (x, y or x − y constant)
/// or a kink of a facet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridLine {
    pub a: f64,
    pub b: f64,
    pub level: f64,
}

impl GridLine {
    fn coord<T: Real>(&self, x: T, y: T) -> T {
        x * self.a + y * self.b
    }
    /// Parameter where the segment (xa, ya) → (xb, yb) crosses this line,
    /// over any [`Real`] (moves with the segment).
    pub fn param<T: Real>(&self, xa: T, ya: T, xb: T, yb: T) -> T {
        let a = self.coord(xa, ya);
        let b = self.coord(xb, yb);
        (T::cst(self.level) - a) / (b - a)
    }
}

/// A breakpoint along a segment: its parameter, the line it lies on
/// (`None` for the segment's ends), and whether δ_p may jump across it.
/// The memory's own field is continuous, so its breakpoints never jump.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Breakpoint {
    pub t: f64,
    pub line: Option<GridLine>,
    pub jump: bool,
}

impl Breakpoint {
    /// A breakpoint fixed in the segment's parameter (an end).
    pub fn fixed(t: f64) -> Self {
        Breakpoint { t, line: None, jump: false }
    }
    /// A breakpoint on a line across which δ_p is continuous.
    pub fn on(t: f64, line: GridLine) -> Self {
        Breakpoint { t, line: Some(line), jump: false }
    }
}

/// The field around one cell as groups of planes: a group's value is the
/// min of its planes, the field the max over groups (the first wins ties).
/// The cell's own groups come first.
#[derive(Default)]
struct Terms {
    planes: Vec<[f64; 3]>,
    groups: Vec<(usize, usize)>,
    own: usize,
}

impl Terms {
    fn clear(&mut self) {
        self.planes.clear();
        self.groups.clear();
        self.own = 0;
    }
    fn push(&mut self, planes: impl IntoIterator<Item = [f64; 3]>) {
        let s = self.planes.len();
        self.planes.extend(planes);
        if self.planes.len() > s {
            self.groups.push((s, self.planes.len()));
        }
    }
    /// A halo group: `planes` less HALO_SLOPE times the distance, which is
    /// `dist.0`, or the max of it and `dist.1`.
    fn push_halo(&mut self, planes: impl Iterator<Item = [f64; 3]>, dist: ([f64; 3], Option<[f64; 3]>)) {
        let k = HALO_SLOPE;
        let taper = |q: [f64; 3], e: [f64; 3]| [q[0] - k * e[0], q[1] - k * e[1], q[2] - k * e[2]];
        let s = self.planes.len();
        for q in planes {
            self.planes.push(taper(q, dist.0));
            if let Some(e) = dist.1 {
                self.planes.push(taper(q, e));
            }
        }
        self.groups.push((s, self.planes.len()));
    }
    /// The active plane at (x, y).
    fn active(&self, x: f64, y: f64) -> [f64; 3] {
        let mut best = ([0.0; 3], f64::NEG_INFINITY);
        for &(s, e) in &self.groups {
            let (mut p, mut v) = (self.planes[s], f64::INFINITY);
            for q in &self.planes[s..e] {
                let w = q[0] + q[1] * x + q[2] * y;
                if w < v {
                    (p, v) = (*q, w);
                }
            }
            if v > best.1 {
                best = (p, v);
            }
        }
        best.0
    }
}

thread_local! {
    static TERMS: std::cell::RefCell<Terms> = std::cell::RefCell::new(Terms::default());
}

impl Memory {
    pub fn new(cell: f64) -> Self {
        assert!(cell > 0.0);
        Self { cell, tiles: BTreeMap::new(), detail: CellMap::default() }
    }
    pub fn cell(&self) -> f64 {
        self.cell
    }
    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }
    /// Facets stored, over all cells.
    pub fn facet_count(&self) -> usize {
        self.detail.values().map(|d| d.facets.len()).sum()
    }
    pub fn clear(&mut self) {
        self.tiles.clear();
        self.detail.clear();
    }
    fn cell_of(&self, x: f64, y: f64) -> (i64, i64) {
        ((x / self.cell).floor() as i64, (y / self.cell).floor() as i64)
    }

    fn split(i: i64) -> (i64, usize) {
        (i.div_euclid(TILE), i.rem_euclid(TILE) as usize)
    }
    /// δ_p at grid node (i, j).
    pub fn node(&self, i: i64, j: i64) -> f64 {
        let (ti, li) = Self::split(i);
        let (tj, lj) = Self::split(j);
        self.tiles.get(&(ti, tj)).map_or(0.0, |t| t[lj * TILE as usize + li] as f64)
    }
    /// δ_p(i, j) ← max(δ_p(i, j), v). Plastic sinkage never decreases.
    pub fn raise(&mut self, i: i64, j: i64, v: f64) {
        if v <= 0.0 {
            return;
        }
        let (ti, li) = Self::split(i);
        let (tj, lj) = Self::split(j);
        let t = self.tiles.entry((ti, tj)).or_insert_with(|| vec![0.0; (TILE * TILE) as usize]);
        let k = lj * TILE as usize + li;
        let v = v as f32;
        if v > t[k] {
            t[k] = v;
        }
    }
    fn any_tile_in(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
        let c = self.cell;
        let (i0, i1) = (((x0.min(x1) / c).floor() as i64 - 1).div_euclid(TILE), ((x0.max(x1) / c).ceil() as i64 + 1).div_euclid(TILE));
        let (j0, j1) = (((y0.min(y1) / c).floor() as i64 - 1).div_euclid(TILE), ((y0.max(y1) / c).ceil() as i64 + 1).div_euclid(TILE));
        for ti in i0..=i1 {
            if self.tiles.range((ti, j0)..=(ti, j1)).next().is_some() {
                return true;
            }
        }
        !self.detailed_cells_in(x0, y0, x1, y1).is_empty()
    }
    /// Makes cell (i, j) detailed, freezing its corners at the current node
    /// values (call before raising the nodes for the commit that triggers
    /// it). No effect on a cell already detailed.
    pub fn make_detailed(&mut self, i: i64, j: i64) {
        if !self.detail.contains_key(&(i, j)) {
            let corners = [self.node(i, j), self.node(i + 1, j), self.node(i, j + 1), self.node(i + 1, j + 1)];
            let mut d = Detail { corners, facets: Vec::new(), top: 0.0 };
            d.set_top(i, j, self.cell);
            self.detail.insert((i, j), d);
        }
    }
    /// Detailed cells within the box spanned by two points (and one cell
    /// around it).
    pub fn detailed_cells_in(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<(i64, i64)> {
        if self.detail.is_empty() {
            return Vec::new();
        }
        let (i0, j0) = self.cell_of(x0.min(x1), y0.min(y1));
        let (i1, j1) = self.cell_of(x0.max(x1), y0.max(y1));
        let mut out = Vec::new();
        for i in i0 - 1..=i1 + 1 {
            out.extend((j0 - 1..=j1 + 1).filter(|&j| self.detail.contains_key(&(i, j))).map(|j| (i, j)));
        }
        out
    }

    /// δ_p at a point, on the plane of the field active at the reference
    /// point (xr, yr). The field is continuous, so the choice only matters
    /// for derivatives; pass a point strictly inside the piece (from
    /// [`Memory::breakpoints`]) being integrated so that derivatives follow
    /// that piece's plane.
    pub fn eval_in<T: Real>(&self, x: T, y: T, xr: f64, yr: f64) -> T {
        let (i, j) = self.cell_of(xr, yr);
        if let Some(p) = self.plane_near(i, j, xr, yr) {
            return x * p[1] + y * p[2] + p[0];
        }
        let c = self.cell;
        let fx = x / c - i as f64;
        let fy = y / c - j as f64;
        let v00 = self.node(i, j);
        let v11 = self.node(i + 1, j + 1);
        if (xr / c - i as f64) >= (yr / c - j as f64) {
            let v10 = self.node(i + 1, j);
            fx * (v10 - v00) + fy * (v11 - v10) + v00
        } else {
            let v01 = self.node(i, j + 1);
            fy * (v01 - v00) + fx * (v11 - v01) + v00
        }
    }

    /// δ_p at a point (f64).
    pub fn at(&self, x: f64, y: f64) -> f64 {
        self.eval_in(x, y, x, y)
    }

    /// The plane of the field active at (xr, yr): the highest of the cell's
    /// own terms (raster triangle, facets) and the halos reaching it.
    pub fn plane_at(&self, xr: f64, yr: f64) -> [f64; 3] {
        self.plane(xr, yr)
    }
    fn plane(&self, xr: f64, yr: f64) -> [f64; 3] {
        let (i, j) = self.cell_of(xr, yr);
        self.plane_near(i, j, xr, yr).unwrap_or_else(|| Self::tri_plane(self.cell, i, j, self.nodes(i, j), xr, yr))
    }
    /// As [`Memory::plane`] where a detailed cell is within one cell of
    /// (i, j), `None` where the field is the plain raster.
    fn plane_near(&self, i: i64, j: i64, xr: f64, yr: f64) -> Option<[f64; 3]> {
        if self.detail.is_empty() {
            return None;
        }
        let nb = self.around(i, j);
        if nb.iter().all(Option::is_none) {
            return None;
        }
        // The own field first: halos are needed only where one's bound
        // beats it (rare away from borders), as in `terms`.
        let c = self.cell;
        let val = |p: &[f64; 3]| p[0] + p[1] * xr + p[2] * yr;
        let live = || Self::tri_plane(c, i, j, self.nodes(i, j), xr, yr);
        let (mut best, mut v) = match nb[4] {
            Some(d) => {
                let p = Self::tri_plane(c, i, j, d.corners, xr, yr);
                (p, val(&p))
            }
            None => {
                let p = live();
                (p, val(&p))
            }
        };
        if let Some(d) = nb[4] {
            for f in &d.facets {
                let (p, w) = f.active(xr, yr);
                if w > v {
                    (best, v) = (p, w);
                }
            }
        }
        let (x0, y0) = (i as f64 * c, j as f64 * c);
        let (fx, fy) = (xr - x0, yr - y0);
        let mut live_v = None;
        let halo_may_win = nb.iter().enumerate().any(|(n, d)| {
            if n == 4 || (d.is_none() && nb[4].is_none()) {
                return false;
            }
            let (di, dj) = (n as i64 % 3 - 1, n as i64 / 3 - 1);
            let comp = |dk: i64, f: f64| match dk {
                -1 => f,
                1 => c - f,
                _ => 0.0,
            };
            let dist = comp(di, fx).max(comp(dj, fy));
            let top = match d {
                Some(d) => d.top,
                None => *live_v.get_or_insert_with(|| val(&live())),
            };
            top - HALO_SLOPE * dist > v
        });
        if !halo_may_win {
            return Some(best);
        }
        Some(TERMS.with(|t| {
            let mut t = t.borrow_mut();
            self.terms(i, j, &nb, xr, yr, Near::Point(xr, yr), &mut t);
            t.active(xr, yr)
        }))
    }
    fn nodes(&self, i: i64, j: i64) -> [f64; 4] {
        [self.node(i, j), self.node(i + 1, j), self.node(i, j + 1), self.node(i + 1, j + 1)]
    }
    /// The detail of the 3×3 cells around (i, j), at (di + 1) + 3·(dj + 1).
    fn around(&self, i: i64, j: i64) -> Around<'_> {
        let mut out = [None; 9];
        if !self.detail.is_empty() {
            for (n, o) in out.iter_mut().enumerate() {
                *o = self.detail.get(&(i + n as i64 % 3 - 1, j + n as i64 / 3 - 1));
            }
        }
        out
    }
    /// The field's groups for points of cell (i, j) on the same side of its
    /// diagonal as (xr, yr), given `nb` = [`Memory::around`]`(i, j)`.
    ///
    /// Own groups: the raster triangle (live nodes in a plain cell, frozen
    /// corners in a detailed one) and a detailed cell's facets. Then the
    /// halos: each detailed neighbour's own terms on its side or corner
    /// facing this cell (its planes with the clamped coordinate fixed), and
    /// in a detailed cell the live raster from each plain neighbour, less
    /// HALO_SLOPE times the L∞ distance from that neighbour. Each halo meets
    /// its source's own field on their shared border, so the max over all
    /// is continuous; one cell on it is HALO_SLOPE·cell below its source
    /// and is no longer included (assumed below the field by then).
    #[allow(clippy::too_many_arguments)]
    fn terms(&self, i: i64, j: i64, nb: &Around, xr: f64, yr: f64, near: Near, t: &mut Terms) {
        t.clear();
        let c = self.cell;
        let (x0, y0) = (i as f64 * c, j as f64 * c);
        let (x1, y1) = (x0 + c, y0 + c);
        let lower = (xr / c - i as f64) >= (yr / c - j as f64);
        let pts = match near {
            Near::Point(x, y) => [(x, y), (x, y)],
            Near::Segment(xa, ya, xb, yb) => [(xa, ya), (xb, yb)],
        };
        let needs_live = nb[4].is_none() || nb.iter().enumerate().any(|(n, d)| n != 4 && d.is_none());
        let live = if needs_live { Self::tri_plane(c, i, j, self.nodes(i, j), xr, yr) } else { [0.0; 3] };
        match nb[4] {
            Some(d) => {
                t.push([Self::tri_plane(c, i, j, d.corners, xr, yr)]);
                for f in &d.facets {
                    t.push(f.planes.iter().copied());
                }
            }
            None => t.push([live]),
        }
        t.own = t.groups.len();
        // The own field's least value over `near` (each own group is
        // concave, so least at an end): a halo whose bound is no higher
        // cannot win anywhere there.
        let val = |p: &[f64; 3], (x, y): (f64, f64)| p[0] + p[1] * x + p[2] * y;
        let floor = t.groups.iter().map(|&(s, e)| pts.iter().map(|&q| t.planes[s..e].iter().map(|p| val(p, q)).fold(f64::INFINITY, f64::min)).fold(f64::INFINITY, f64::min)).fold(f64::NEG_INFINITY, f64::max);
        let live_top = pts.iter().map(|&q| val(&live, q)).fold(f64::NEG_INFINITY, f64::max);
        for (n, d) in nb.iter().enumerate() {
            if n == 4 || (d.is_none() && nb[4].is_none()) {
                continue;
            }
            let (di, dj) = (n as i64 % 3 - 1, n as i64 / 3 - 1);
            // L∞ distance from the neighbour: one line, or the max of two.
            // Their kink is this cell's diagonal for the (−1, −1) and (1, 1)
            // neighbours (resolved by side) and its anti-diagonal otherwise
            // (kept: the halo is then the min over both).
            let ex = match di {
                -1 => Some([-x0, 1.0, 0.0]),
                1 => Some([x1, -1.0, 0.0]),
                _ => None,
            };
            let ey = match dj {
                -1 => Some([-y0, 0.0, 1.0]),
                1 => Some([y1, 0.0, -1.0]),
                _ => None,
            };
            // Least distance over `near`: each component is linear there.
            let lo = |e: Option<[f64; 3]>| e.map_or(0.0, |e| pts.iter().map(|&q| val(&e, q)).fold(f64::INFINITY, f64::min));
            let dist_lo = lo(ex).max(lo(ey));
            let top = d.map_or(live_top, |d| d.top);
            if top - HALO_SLOPE * dist_lo <= floor {
                continue;
            }
            let dist = match (ex, ey) {
                (Some(a), None) => (a, None),
                (None, Some(b)) => (b, None),
                (Some(a), Some(b)) if di == dj => (if (di == -1) == lower { a } else { b }, None),
                (Some(a), Some(b)) => (a, Some(b)),
                (None, None) => unreachable!("the cell itself is skipped"),
            };
            match d {
                Some(d) => {
                    let cx = match di {
                        -1 => Some(x0),
                        1 => Some(x1),
                        _ => None,
                    };
                    let cy = match dj {
                        -1 => Some(y0),
                        1 => Some(y1),
                        _ => None,
                    };
                    let clamp = |p: &[f64; 3]| {
                        let mut q = *p;
                        if let Some(v) = cx {
                            q[0] += p[1] * v;
                            q[1] = 0.0;
                        }
                        if let Some(v) = cy {
                            q[0] += p[2] * v;
                            q[2] = 0.0;
                        }
                        q
                    };
                    // The neighbour's triangle on that side: the one holding
                    // the side's midpoint (or the corner).
                    let (px, py) = (cx.unwrap_or(x0 + 0.5 * c), cy.unwrap_or(y0 + 0.5 * c));
                    let tri = Self::tri_plane(c, i + di, j + dj, d.corners, px, py);
                    t.push_halo(std::iter::once(clamp(&tri)), dist);
                    for f in &d.facets {
                        t.push_halo(f.planes.iter().map(clamp), dist);
                    }
                }
                None => t.push_halo(std::iter::once(live), dist),
            }
        }
    }

    /// Records the plastic profile one committed cross-section left over
    /// cell (i, j): `planes` as in [`Facet`]. A facet that nowhere rises
    /// more than FACET_TOL above max(raster, other facets) is dropped, and
    /// beyond FACETS_PER_CELL so is the one adding least. Coverage is tested
    /// on a sample grid and on each facet's kinks along its rows and
    /// columns, so narrow ridges are not missed. Dropping a facet that still
    /// adds something lowers the field slightly: a documented approximation.
    pub fn add_facet(&mut self, i: i64, j: i64, planes: Vec<[f64; 3]>) {
        if planes.is_empty() {
            return;
        }
        let c = self.cell;
        let n = FACET_SAMPLES;
        // Quick rejection: the new facet lies under one already held, over
        // the whole cell (each plane of that facet has a plane of the new one
        // below it at all four corners, so min of the new ≤ min of the old
        // everywhere). Re-imprints of an unchanged cross-section end here.
        if let Some(d) = self.detail.get(&(i, j)) {
            let corners = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)].map(|(a, b)| (a as f64 * c, b as f64 * c));
            let below = |q: &[f64; 3], p: &[f64; 3]| corners.iter().all(|&(x, y)| q[0] + q[1] * x + q[2] * y <= p[0] + p[1] * x + p[2] * y + FACET_TOL);
            if d.facets.iter().any(|f| f.planes.iter().all(|p| planes.iter().any(|q| below(q, p)))) {
                return;
            }
        }
        self.make_detailed(i, j);
        let mut det = self.detail.remove(&(i, j)).expect("detailed");
        let mut list = std::mem::take(&mut det.facets);
        let mut new = Facet { planes };
        // Merge into a facet it continues (one straight sweep), if the
        // envelope adds nothing beyond the two: contiguous passes only.
        if let Some(k) = (0..list.len()).rev().find_map(|k| {
            let m = list[k].merged(&new)?;
            self.envelope_exact(i, j, &m, &list[k], &new).then(|| {
                new = m;
                k
            })
        }) {
            list.remove(k);
        }
        list.push(new);
        let lines: Vec<f64> = (0..n).map(|k| (k as f64 + 0.5) / n as f64 * c).collect();
        let (x0, y0) = (i as f64 * c, j as f64 * c);
        let mut pts: Vec<(f64, f64)> = Vec::new();
        for &u in &lines {
            for &v in &lines {
                pts.push((x0 + u, y0 + v));
            }
        }
        for f in &list {
            for w in f.planes.windows(2) {
                let (a, b, l) = (w[0][1] - w[1][1], w[0][2] - w[1][2], w[1][0] - w[0][0]);
                for &u in &lines {
                    if b.abs() > 1e-12 {
                        let y = (l - a * (x0 + u)) / b;
                        if (y0..y0 + c).contains(&y) {
                            pts.push((x0 + u, y));
                        }
                    }
                    if a.abs() > 1e-12 {
                        let x = (l - b * (y0 + u)) / a;
                        if (x0..x0 + c).contains(&x) {
                            pts.push((x, y0 + u));
                        }
                    }
                }
            }
        }
        let corner_plane = |x: f64, y: f64| Self::tri_plane(c, i, j, det.corners, x, y);
        let raster: Vec<f64> = pts
            .iter()
            .map(|&(x, y)| {
                let p = corner_plane(x, y);
                p[0] + p[1] * x + p[2] * y
            })
            .collect();
        let mut vals: Vec<Vec<f64>> = list.iter().map(|f| pts.iter().map(|&(x, y)| f.active(x, y).1).collect()).collect();
        loop {
            let m = list.len();
            if m == 0 {
                break;
            }
            // Per sample, the highest and second-highest of the raster
            // (index m) and the facets: the rest's envelope without facet a
            // is the second where a is the highest.
            let mut excess = vec![f64::NEG_INFINITY; m];
            for s in 0..pts.len() {
                let (mut top, mut second, mut arg) = (raster[s], f64::NEG_INFINITY, m);
                for (b, vb) in vals.iter().enumerate() {
                    let v = vb[s];
                    if v > top {
                        (second, top, arg) = (top, v, b);
                    } else if v > second {
                        second = v;
                    }
                }
                for (a, e) in excess.iter_mut().enumerate() {
                    let other = if a == arg { second } else { top };
                    *e = e.max(vals[a][s] - other);
                }
            }
            let mut least = (0, f64::INFINITY);
            for (a, &e) in excess.iter().enumerate() {
                if e < least.1 {
                    least = (a, e);
                }
            }
            if least.1 <= FACET_TOL {
                list.remove(least.0);
                vals.remove(least.0);
            } else if m > FACETS_PER_CELL {
                // Bake it into the corners: kept at the nodes, smeared between.
                let f = list.remove(least.0);
                vals.remove(least.0);
                for (k, (di, dj)) in [(0, 0), (1, 0), (0, 1), (1, 1)].into_iter().enumerate() {
                    let (x, y) = ((i + di) as f64 * c, (j + dj) as f64 * c);
                    det.corners[k] = det.corners[k].max(f.active(x, y).1);
                }
            } else {
                break;
            }
        }
        det.facets = list;
        det.set_top(i, j, c);
        self.detail.insert((i, j), det);
    }

    /// Whether facet `m` equals max(a, b) over cell (i, j), to FACET_TOL, on
    /// a sample grid and along the kinks of all three.
    fn envelope_exact(&self, i: i64, j: i64, m: &Facet, a: &Facet, b: &Facet) -> bool {
        let c = self.cell;
        let n = FACET_SAMPLES;
        let lines: Vec<f64> = (0..n).map(|k| (k as f64 + 0.5) / n as f64 * c).collect();
        let (x0, y0) = (i as f64 * c, j as f64 * c);
        let ok = |x: f64, y: f64| m.active(x, y).1 <= a.active(x, y).1.max(b.active(x, y).1) + FACET_TOL;
        for &u in &lines {
            for &v in &lines {
                if !ok(x0 + u, y0 + v) {
                    return false;
                }
            }
        }
        for f in [m, a, b] {
            for w in f.planes.windows(2) {
                let (ka, kb, l) = (w[0][1] - w[1][1], w[0][2] - w[1][2], w[1][0] - w[0][0]);
                for &u in &lines {
                    if kb.abs() > 1e-12 {
                        let y = (l - ka * (x0 + u)) / kb;
                        if (y0..y0 + c).contains(&y) && !ok(x0 + u, y) {
                            return false;
                        }
                    }
                    if ka.abs() > 1e-12 {
                        let x = (l - kb * (y0 + u)) / ka;
                        if (x0..x0 + c).contains(&x) && !ok(x, y0 + u) {
                            return false;
                        }
                    }
                }
            }
        }
        true
    }

    /// Plane of the raster triangle containing (xr, yr): δ_p = v + gx·x + gy·y,
    /// from the cell's own corners if it is detailed, else from the nodes.
    /// Plane of the triangle of cell (i, j) containing (xr, yr), from its
    /// corner values [v00, v10, v01, v11]; the cell is split along its
    /// (i,j)–(i+1,j+1) diagonal.
    fn tri_plane(c: f64, i: i64, j: i64, v: [f64; 4], xr: f64, yr: f64) -> [f64; 3] {
        let [v00, v10, v01, v11] = v;
        let (gx, gy) = if (xr / c - i as f64) >= (yr / c - j as f64) { ((v10 - v00) / c, (v11 - v10) / c) } else { ((v11 - v01) / c, (v01 - v00) / c) };
        [v00 - gx * (i as f64 * c) - gy * (j as f64 * c), gx, gy]
    }

    /// Gradient (∂δ_p/∂x, ∂δ_p/∂y) on the triangle containing (xr, yr).
    pub fn gradient_at(&self, xr: f64, yr: f64) -> (f64, f64) {
        let pl = self.plane(xr, yr);
        (pl[1], pl[2])
    }

    /// Breakpoints 0 = t₀ < t₁ < … < t_n = 1 splitting the segment
    /// (xa, ya) → (xb, yb) into pieces on each of which δ_p is one plane:
    /// crossings of grid lines and cell diagonals, and where the active
    /// term changes within a cell, with neighbouring pieces on the same
    /// plane merged. Appends to `out` (cleared first).
    ///
    /// ∇δ_p jumps across a breakpoint, so integrals of quantities involving
    /// it change at second order as the segment moves over the grid: each
    /// interior breakpoint records the line it lies on, so callers can move
    /// it with the segment ([`GridLine::param`]).
    pub fn breakpoints(&self, xa: f64, ya: f64, xb: f64, yb: f64, out: &mut Vec<Breakpoint>) {
        self.breakpoints_with(xa, ya, xb, yb, true, out);
    }

    /// [`Memory::breakpoints`]; with `reject`, halos that cannot rise above
    /// a cell's own field over an interval are left out of it (an exact
    /// shortcut, up to HALO_TOL).
    fn breakpoints_with(&self, xa: f64, ya: f64, xb: f64, yb: f64, reject: bool, out: &mut Vec<Breakpoint>) {
        SCRATCH.with(|sc| self.breakpoints_in(xa, ya, xb, yb, reject, out, &mut sc.borrow_mut()));
    }

    #[allow(clippy::too_many_arguments)]
    fn breakpoints_in(&self, xa: f64, ya: f64, xb: f64, yb: f64, reject: bool, out: &mut Vec<Breakpoint>, sc: &mut Scratch) {
        out.clear();
        out.push(Breakpoint::fixed(0.0));
        if !self.any_tile_in(xa, ya, xb, yb) {
            out.push(Breakpoint::fixed(1.0));
            return;
        }
        let c = self.cell;
        let (dx, dy) = (xb - xa, yb - ya);
        let Scratch { ts, terms, lines, groups, own_ends, spare } = sc;
        ts.clear();
        ts.extend([Breakpoint::fixed(0.0), Breakpoint::fixed(1.0)]);
        for ((la, lb), (a, b)) in [((1.0, 0.0), (xa, xb)), ((0.0, 1.0), (ya, yb)), ((1.0, -1.0), (xa - ya, xb - yb))] {
            if (b - a).abs() < 1e-15 {
                continue;
            }
            let (lo, hi) = (a.min(b), a.max(b));
            for k in (lo / c).ceil() as i64..=(hi / c).floor() as i64 {
                let level = k as f64 * c;
                let t = (level - a) / (b - a);
                if t > 1e-12 && t < 1.0 - 1e-12 {
                    ts.push(Breakpoint::on(t, GridLine { a: la, b: lb, level }));
                }
            }
        }
        ts.sort_by(|p, q| p.t.total_cmp(&q.t));
        // Lines through one point (a grid vertex): keep one; the field is
        // continuous so any of them locates the kink to first order.
        ts.dedup_by(|p, q| (p.t - q.t).abs() < 1e-12);
        // Between consecutive grid crossings the segment stays on one
        // triangle of one cell. A plain cell away from detailed ones is one
        // plane there; otherwise the field is the max of the terms' groups
        // (each the min of its planes), whose kinks along the segment are
        // where two planes are equal. Only changes of the active plane are
        // kept.
        let same = |q: &[f64; 3], pl: &[f64; 3]| {
            let tol = 1e-12 * (1.0 + q[0].abs());
            (q[0] - pl[0]).abs() <= tol && (q[1] - pl[1]).abs() <= 1e-9 * (1.0 + q[1].abs()) && (q[2] - pl[2]).abs() <= 1e-9 * (1.0 + q[2].abs())
        };
        let mut prev: Option<[f64; 3]> = None;
        // `lines`: planes as linear functions of t along the segment (value
        // at t = 0, slope, plane), in `groups` as in `terms`.
        let mut near: Option<((i64, i64), Around)> = None;
        for w in ts.windows(2) {
            let (g0, g1) = (w[0].t, w[1].t);
            let tm = 0.5 * (g0 + g1);
            let (xm, ym) = (xa + dx * tm, ya + dy * tm);
            let cell = self.cell_of(xm, ym);
            let nb = match near {
                Some((k, nb)) if k == cell => nb,
                _ => {
                    let nb = self.around(cell.0, cell.1);
                    near = Some((cell, nb));
                    nb
                }
            };
            let single = |pl: [f64; 3], prev: &mut Option<[f64; 3]>, out: &mut Vec<Breakpoint>| {
                if prev.is_some_and(|q| !same(&q, &pl)) {
                    out.push(w[0]);
                }
                *prev = Some(pl);
            };
            if nb.iter().all(Option::is_none) {
                single(Self::tri_plane(c, cell.0, cell.1, self.nodes(cell.0, cell.1), xm, ym), &mut prev, out);
                continue;
            }
            let (xg0, yg0, xg1, yg1) = (xa + dx * g0, ya + dy * g0, xa + dx * g1, ya + dy * g1);
            self.terms(cell.0, cell.1, &nb, xm, ym, Near::Segment(xg0, yg0, xg1, yg1), terms);
            let to_1d = |p: [f64; 3]| (p[0] + p[1] * xa + p[2] * ya, p[1] * dx + p[2] * dy, p);
            let at = |ls: &[Line1], t: f64| ls.iter().map(|l| l.0 + l.1 * t).fold(f64::INFINITY, f64::min);
            lines.clear();
            groups.clear();
            own_ends.clear();
            for (gi, &(s, e)) in terms.groups.iter().enumerate() {
                let st = lines.len();
                lines.extend(terms.planes[s..e].iter().map(|&p| to_1d(p)));
                if gi < terms.own {
                    own_ends.push((at(&lines[st..], g0), at(&lines[st..], g1)));
                } else if reject {
                    // A halo none of whose planes rises above some own
                    // group's chord (which that concave group lies on or
                    // above) at either end stays below the field throughout.
                    let below = lines[st..].iter().any(|l| own_ends.iter().any(|&(v0, v1)| l.0 + l.1 * g0 <= v0 + HALO_TOL && l.0 + l.1 * g1 <= v1 + HALO_TOL));
                    if below {
                        lines.truncate(st);
                        continue;
                    }
                }
                groups.push((st, lines.len()));
            }
            prune(lines, groups, g0, g1, spare);
            if lines.len() == 1 {
                single(lines[0].2, &mut prev, out);
                continue;
            }
            // The envelope's active plane can change only where it crosses
            // another plane: walk from crossing to crossing of the active
            // one. At a crossing (and at g0) the plane active just after it
            // is the one [`Terms::active`] picks at any point before the
            // next crossing: within a group the lowest value, then the
            // lowest slope; across groups the highest, then the highest
            // slope (values equal to rounding count as ties).
            let tie = |v: f64| 1e-12 * (1.0 + v.abs());
            let pick = |t: f64| -> usize {
                let mut best: Option<(usize, f64, f64)> = None;
                for &(s, e) in groups.iter() {
                    let mut low: Option<(usize, f64, f64)> = None;
                    for (i, l) in lines.iter().enumerate().take(e).skip(s) {
                        let u = l.0 + l.1 * t;
                        if low.is_none_or(|(_, v, sl)| u < v - tie(v) || (u <= v + tie(v) && l.1 < sl)) {
                            low = Some((i, u, l.1));
                        }
                    }
                    let Some((k, v, sl)) = low else { continue };
                    if best.is_none_or(|(_, bv, bs)| v > bv + tie(bv) || (v >= bv - tie(bv) && sl > bs)) {
                        best = Some((k, v, sl));
                    }
                }
                best.map_or(0, |b| b.0)
            };
            let mut cur = pick(g0);
            if prev.is_some_and(|q| !same(&q, &lines[cur].2)) {
                out.push(w[0]);
            }
            prev = Some(lines[cur].2);
            let mut lo = g0;
            loop {
                // The first crossing of `cur` after lo, computed as for an
                // ordered pair (a < b) so its value does not depend on
                // which of the two is active.
                let mut next: Option<(f64, usize, usize)> = None;
                for j in 0..lines.len() {
                    if j == cur {
                        continue;
                    }
                    let (a, b) = (cur.min(j), cur.max(j));
                    let ds = lines[b].1 - lines[a].1;
                    if ds == 0.0 {
                        continue;
                    }
                    let t = (lines[a].0 - lines[b].0) / ds;
                    if t > lo + 1e-12 && t < g1 - 1e-12 && next.is_none_or(|n| t < n.0) {
                        let (p, q) = (lines[a].2, lines[b].2);
                        let (ga, gb) = (p[1] - q[1], p[2] - q[2]);
                        if ga * ga + gb * gb >= 1e-24 {
                            next = Some((t, a, b));
                        }
                    }
                }
                let Some((t, a, b)) = next else { break };
                let new = pick(t);
                let pl = lines[new].2;
                if prev.is_some_and(|q| !same(&q, &pl)) {
                    let (p, q) = (lines[a].2, lines[b].2);
                    let (ga, gb) = (p[1] - q[1], p[2] - q[2]);
                    let norm = (ga * ga + gb * gb).sqrt();
                    out.push(Breakpoint::on(t, GridLine { a: ga / norm, b: gb / norm, level: (q[0] - p[0]) / norm }));
                }
                prev = Some(pl);
                cur = new;
                lo = t;
            }
        }
        out.push(Breakpoint::fixed(1.0));
    }
}

/// Drops from `lines` (as (value at t = 0, slope, plane), grouped as in
/// [`Terms`]) what cannot be active anywhere inside (t0, t1): a line that
/// some other line of its group is at or below at both ends (at, and
/// earlier, where equal), and then a group one of whose lines is at or
/// below another group's chord at both ends (which that concave group lies
/// on or above), with the same tie rule. Exact: [`Terms::active`] picks the
/// same plane at every interior point.
fn prune(lines: &mut Vec<Line1>, groups: &mut Vec<(usize, usize)>, t0: f64, t1: f64, spare: &mut Spare) {
    let Spare { lines: kl, groups: kg, ends, group_ends } = spare;
    ends.clear();
    ends.extend(lines.iter().map(|l| (l.0 + l.1 * t0, l.0 + l.1 * t1)));
    kl.clear();
    kg.clear();
    group_ends.clear();
    for &(s, e) in groups.iter() {
        let st = kl.len();
        let mut gv = (f64::INFINITY, f64::INFINITY);
        for a in s..e {
            let (a0, a1) = ends[a];
            let beaten = (s..e).any(|b| {
                let (b0, b1) = ends[b];
                b != a && b0 <= a0 && b1 <= a1 && (b0 < a0 || b1 < a1 || b < a)
            });
            if !beaten {
                kl.push((lines[a], ends[a]));
                gv = (gv.0.min(a0), gv.1.min(a1));
            }
        }
        kg.push((st, kl.len()));
        group_ends.push(gv);
    }
    lines.clear();
    groups.clear();
    for (gi, &(s, e)) in kg.iter().enumerate() {
        let beaten = kl[s..e].iter().any(|&(_, (l0, l1))| group_ends.iter().enumerate().any(|(hi, &(h0, h1))| hi != gi && l0 <= h0 && l1 <= h1 && (l0 < h0 || l1 < h1 || hi < gi)));
        if !beaten {
            let st = lines.len();
            lines.extend(kl[s..e].iter().map(|k| k.0));
            groups.push((st, lines.len()));
        }
    }
}

/// Reused buffers of [`prune`].
#[derive(Default)]
struct Spare {
    lines: Vec<(Line1, (f64, f64))>,
    groups: Vec<(usize, usize)>,
    ends: Vec<(f64, f64)>,
    group_ends: Vec<(f64, f64)>,
}

/// Reused buffers of [`Memory::breakpoints`].
#[derive(Default)]
struct Scratch {
    ts: Vec<Breakpoint>,
    terms: Terms,
    lines: Vec<Line1>,
    groups: Vec<(usize, usize)>,
    own_ends: Vec<(f64, f64)>,
    spare: Spare,
}

thread_local! {
    static SCRATCH: std::cell::RefCell<Scratch> = std::cell::RefCell::new(Scratch::default());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    #[test]
    fn breakpoints_split_field_into_planes() {
        let mut m = Memory::new(0.002);
        for i in -5..20 {
            for j in -7..9 {
                m.raise(i, j, 1e-3 * (1.0 + 0.3 * ((i * 7 + j * 3).rem_euclid(5)) as f64));
            }
        }
        let mut bps = Vec::new();
        let (xa, ya, xb, yb) = (-0.0071, -0.009, 0.0333, 0.0123);
        m.breakpoints(xa, ya, xb, yb, &mut bps);
        let ts: Vec<f64> = bps.iter().map(|b| b.t).collect();
        // Grid lines reproduce their own parameters.
        for b in &bps[1..bps.len() - 1] {
            let l = b.line.expect("interior breakpoints lie on grid lines");
            assert!((l.param(xa, ya, xb, yb) - b.t).abs() < 1e-12);
        }
        assert!(ts.len() > 4);
        assert_eq!(ts[0], 0.0);
        assert_eq!(*ts.last().unwrap(), 1.0);
        let pt = |t: f64| (xa + (xb - xa) * t, ya + (yb - ya) * t);
        for w in ts.windows(2) {
            assert!(w[1] > w[0]);
            // Within a piece the field is linear along the segment, and the
            // reference-triangle evaluation agrees with point evaluation.
            let (xr, yr) = pt(0.5 * (w[0] + w[1]));
            let (x0, y0) = pt(w[0]);
            let (x1, y1) = pt(w[1]);
            let (v0, v1) = (m.eval_in(x0, y0, xr, yr), m.eval_in(x1, y1, xr, yr));
            for f in [0.2, 0.5, 0.9] {
                let (x, y) = pt(w[0] + (w[1] - w[0]) * f);
                assert!((m.at(x, y) - (v0 + (v1 - v0) * f)).abs() < 1e-9);
                assert!((m.eval_in(x, y, xr, yr) - m.at(x, y)).abs() < 1e-9);
            }
            // Continuity across the breakpoint.
            assert!((m.eval_in(x0, y0, xr, yr) - m.at(x0, y0)).abs() < 1e-9);
        }
        // Gradient by AD inside a piece matches finite differences.
        let (xr, yr) = pt(0.5 * (ts[1] + ts[2]));
        let g = m.eval_in(Dual::<2>::var(xr, 0), Dual::<2>::var(yr, 1), xr, yr);
        let e = 1e-7;
        let fx = (m.eval_in(xr + e, yr, xr, yr) - m.eval_in(xr - e, yr, xr, yr)) / (2.0 * e);
        assert!((g.d[0] - fx).abs() < 1e-6);
        // Virgin snow: one piece.
        m.breakpoints(10.0, 10.0, 10.1, 10.0, &mut bps);
        assert_eq!(bps.len(), 2);
        // A uniformly compacted patch is one plane: pieces merge.
        let mut u = Memory::new(0.002);
        for i in -50..50 {
            for j in -50..50 {
                u.raise(i, j, 2e-3);
            }
        }
        u.breakpoints(-0.03, -0.02, 0.04, 0.03, &mut bps);
        assert_eq!(bps.len(), 2);
    }

    #[test]
    fn breakpoints_match_the_unrejected_reference() {
        // Ski-like imprints: compacted raster plus several concave facets
        // per cell at assorted orientations, crossed by assorted segments.
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut m = Memory::new(0.002);
        for i in -6..6 {
            for j in -6..6 {
                m.raise(i, j, 1e-4 * rnd());
            }
        }
        for i in -4..4 {
            for j in -4..4 {
                for _ in 0..6 {
                    let th = rnd() * std::f64::consts::TAU;
                    let (nx, ny) = (th.cos(), th.sin());
                    let (x0, y0) = ((i as f64 + rnd()) * 0.002, (j as f64 + rnd()) * 0.002);
                    let depth = 1e-4 + 4e-4 * rnd();
                    let planes: Vec<[f64; 3]> = (0..3)
                        .map(|k| {
                            let s = [1.2, 0.1, -0.9][k] * (0.5 + rnd());
                            let off = depth - s * (nx * x0 + ny * y0) + [0.0, 2e-5, 0.0][k];
                            [off, s * nx, s * ny]
                        })
                        .collect();
                    m.add_facet(i, j, planes);
                }
            }
        }
        assert!(m.facet_count() > 64);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        let mut kinks = 0;
        for _ in 0..400 {
            let (xa, ya) = (-0.009 + 0.018 * rnd(), -0.009 + 0.018 * rnd());
            let th = rnd() * std::f64::consts::TAU;
            let l = 0.002 + 0.02 * rnd();
            let (xb, yb) = (xa + l * th.cos(), ya + l * th.sin());
            m.breakpoints(xa, ya, xb, yb, &mut a);
            m.breakpoints_with(xa, ya, xb, yb, false, &mut b);
            assert_eq!(a.len(), b.len(), "segment ({xa}, {ya}) → ({xb}, {yb})");
            // Each piece is one plane: the one the field has at its middle.
            let pt = |t: f64| (xa + (xb - xa) * t, ya + (yb - ya) * t);
            for w in a.windows(2) {
                let (xr, yr) = pt(0.5 * (w[0].t + w[1].t));
                for f in [0.05, 0.3, 0.7, 0.95] {
                    let (x, y) = pt(w[0].t + (w[1].t - w[0].t) * f);
                    assert!((m.at(x, y) - m.eval_in(x, y, xr, yr)).abs() < 1e-12, "piece {w:?} of ({xa}, {ya}) → ({xb}, {yb})");
                }
            }
            for (p, q) in a.iter().zip(&b) {
                assert!((p.t - q.t).abs() < 1e-9);
                if let Some(line) = p.line {
                    assert!((line.param(xa, ya, xb, yb) - p.t).abs() < 1e-9);
                }
            }
            kinks += a.len();
        }
        assert!(kinks > 4000);
    }

    /// A memory where neighbouring cells disagree on their borders: random
    /// raster, and concave facets that rise above it, at assorted
    /// orientations, in most cells of a patch.
    fn disagreeing_memory() -> Memory {
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut m = Memory::new(0.002);
        for i in -6..6 {
            for j in -6..6 {
                m.raise(i, j, 1e-4 * rnd());
            }
        }
        for i in -4..4 {
            for j in -4..4 {
                if rnd() < 0.25 {
                    continue;
                }
                for _ in 0..3 {
                    let th = rnd() * std::f64::consts::TAU;
                    let (nx, ny) = (th.cos(), th.sin());
                    let (x0, y0) = ((i as f64 + rnd()) * 0.002, (j as f64 + rnd()) * 0.002);
                    let depth = 1e-4 + 4e-4 * rnd();
                    let planes: Vec<[f64; 3]> = [1.5, 0.05, -1.1].iter().map(|&s0| {
                        let s = s0 * (0.5 + rnd());
                        [depth - s * (nx * x0 + ny * y0), s * nx, s * ny]
                    }).collect();
                    m.add_facet(i, j, planes);
                }
            }
        }
        m
    }

    #[test]
    fn the_field_is_continuous_across_cell_borders() {
        let m = disagreeing_memory();
        // The cells' own fields alone jump on their borders.
        let own = |x: f64, y: f64| {
            let (i, j) = m.cell_of(x, y);
            let nb = m.around(i, j);
            let mut t = Terms::default();
            m.terms(i, j, &nb, x, y, Near::Point(x, y), &mut t);
            t.groups.truncate(t.own);
            let p = t.active(x, y);
            p[0] + p[1] * x + p[2] * y
        };
        let (c, e) = (0.002, 1e-11);
        let (mut jump_own, mut jump) = (0.0f64, 0.0f64);
        for k in -6..=6 {
            for s in 0..400 {
                let along = -0.012 + 0.024 * (s as f64 + 0.37) / 400.0;
                let b = k as f64 * c;
                for (p, q) in [((b - e, along), (b + e, along)), ((along, b - e), (along, b + e))] {
                    jump_own = jump_own.max((own(p.0, p.1) - own(q.0, q.1)).abs());
                    jump = jump.max((m.at(p.0, p.1) - m.at(q.0, q.1)).abs());
                }
            }
        }
        assert!(jump_own > 1e-5, "the test memory should disagree on borders ({jump_own})");
        // Steepest slope HALO_SLOPE over 2e: anything more is a jump.
        assert!(jump < 2.0 * e * (HALO_SLOPE + 5.0), "jump {jump}");
    }

    #[test]
    fn facets_hold_a_groove_narrower_than_a_cell() {
        // A tent 0.3 mm deep along x = 1.0 mm, flanks at 45°, inside one
        // 2 mm cell whose nodes it never reaches.
        let mut m = Memory::new(0.002);
        let (e, x0) = (0.3e-3, 1.0e-3);
        let tent = vec![[e + x0, -1.0, 0.0], [e - x0, 1.0, 0.0]];
        m.add_facet(0, 0, tent.clone());
        assert_eq!(m.facet_count(), 1);
        assert!((m.at(x0, 0.5e-3) - e).abs() < 1e-15);
        assert!((m.at(x0 + 0.1e-3, 0.5e-3) - (e - 0.1e-3)).abs() < 1e-15);
        assert_eq!(m.at(x0 + 0.5e-3, 0.5e-3), 0.0); // raster beyond the flank
        // A segment across the cell is split at the ridge and where each
        // flank meets the raster, on lines that move with the segment.
        let mut bps = Vec::new();
        let (xa, ya, xb, yb) = (0.1e-3, 0.4e-3, 1.9e-3, 0.6e-3);
        m.breakpoints(xa, ya, xb, yb, &mut bps);
        assert_eq!(bps.len(), 5);
        let ridge = bps[2];
        let px = xa + (xb - xa) * ridge.t;
        assert!((px - x0).abs() < 1e-12);
        assert!((ridge.line.unwrap().param(xa, ya, xb, yb) - ridge.t).abs() < 1e-12);
        // A facet lying under it adds nothing and is dropped; one that rises
        // above it somewhere is kept.
        m.add_facet(0, 0, vec![[0.9 * e + x0, -1.0, 0.0], [0.9 * e - x0, 1.0, 0.0]]);
        assert_eq!(m.facet_count(), 1);
        m.add_facet(0, 0, vec![[e + 1.6e-3, -1.0, 0.0], [e - 1.6e-3, 1.0, 0.0]]);
        assert_eq!(m.facet_count(), 2);
    }
}
