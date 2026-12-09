//! Snow memory: the plastic sinkage δ_p(x, y) left by everything that has
//! compacted the snow (decision 0009).
//!
//! The field is continuous and piecewise linear, with its kinks on
//! world-fixed straight lines, which is what the contact integration needs.
//! Continuity holds by construction, because the field is stored on what
//! neighbouring cells share:
//!
//! - δ_p at the nodes of a square grid, and along each grid edge the 1-D
//!   piecewise-linear function δ_p takes on it: its kinks (position, value)
//!   between the nodes. A kink also keeps the direction of the kink line
//!   through it.
//! - A cell's interior is a function of its four edges alone. Kinks on
//!   different edges whose directions point at each other are joined into
//!   kink lines, which cut the cell into convex pieces. A planar piece is one
//!   plane; any other is fanned from its vertices' mean. Neighbouring cells
//!   read the same edge, so they agree on it (to the roundoff of a planar
//!   piece's fitted plane).
//! - An imprint updates the nodes and edges: δ_p ← max(δ_p, imprint) along
//!   each, an exact 1-D operation. The kinks it makes (the imprint's own kink
//!   lines, where it crosses older memory, the plastic front) appear wherever
//!   they cross an edge, without a rule for where to look.
//! - Beyond KINKS_PER_EDGE, the kink whose removal changes δ_p least is
//!   dropped. Both cells see the change, so the field stays continuous.
//!
//! A cell's interior is exact when the kink lines through it are straight
//! and do not meet inside it (a track's grooves, bevels, base and plastic
//! fronts). Where they cross or end inside one cell (tracks crossing within
//! a cell, a track's first imprint), the pieces are a continuous guess.

use crate::math::Real;
use std::collections::HashMap;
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

const TILE: i64 = 64;
/// Kinks kept per grid edge (decision 0009). Assumption: enough for a track
/// crossing an edge (edge, bevel, base, both plastic fronts) and a few older
/// ones; beyond it the kink whose removal changes δ_p least is dropped.
const KINKS_PER_EDGE: usize = 8;

/// A kink of δ_p along a grid edge: position s ∈ (0, 1) from the edge's
/// first node, value, and the unit direction of the kink line through it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Kink {
    s: f64,
    v: f64,
    d: [f64; 2],
}

/// A convex piece of a cell on which δ_p is one plane (vertices
/// counter-clockwise).
#[derive(Clone, Debug)]
struct Piece {
    poly: Vec<[f64; 2]>,
    plane: [f64; 3],
    /// [x0, x1, y0, y1] of `poly`.
    bbox: [f64; 4],
}

impl Piece {
    fn new(poly: Vec<[f64; 2]>, plane: [f64; 3]) -> Self {
        let bbox = poly.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, p| [b[0].min(p[0]), b[1].max(p[0]), b[2].min(p[1]), b[3].max(p[1])]);
        Piece { poly, plane, bbox }
    }
    /// Whether (x, y) is inside or on the border (by the sign of each edge's
    /// cross product).
    fn holds(&self, x: f64, y: f64) -> bool {
        let b = self.bbox;
        if x < b[0] || x > b[1] || y < b[2] || y > b[3] {
            return false;
        }
        let n = self.poly.len();
        (0..n).all(|k| {
            let (p, q) = (self.poly[k], self.poly[(k + 1) % n]);
            (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]) >= 0.0
        })
    }
}

/// A cell whose edges have kinks: its pieces, and the segments between
/// them (where breakpoints may lie), each with its line.
#[derive(Clone, Debug)]
struct Mesh {
    pieces: Vec<Piece>,
    lines: Vec<([f64; 2], [f64; 2], GridLine)>,
}

impl Mesh {
    /// The plane of the piece holding (x, y): the first that contains it,
    /// else (roundoff at a border) the one it lies least outside.
    fn locate(&self, x: f64, y: f64) -> [f64; 3] {
        if let Some(pc) = self.pieces.iter().find(|pc| pc.holds(x, y)) {
            return pc.plane;
        }
        let mut best = (f64::NEG_INFINITY, self.pieces[0].plane);
        for pc in &self.pieces {
            let n = pc.poly.len();
            let mut m = f64::INFINITY;
            for k in 0..n {
                let (p, q) = (pc.poly[k], pc.poly[(k + 1) % n]);
                let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
                m = m.min((dx * (y - p[1]) - dy * (x - p[0])) / (dx * dx + dy * dy).sqrt());
            }
            if m >= 0.0 {
                return pc.plane;
            }
            if m > best.0 {
                best = (m, pc.plane);
            }
        }
        best.1
    }
}

/// One region an imprint covers, for [`Memory::stamp`]: a body's underside,
/// as height planes z = c₀ + c_x·x + c_y·y whose max it is, over the
/// intersection of half-planes a·x + b·y ≤ level ((a, b) a unit vector).
#[derive(Clone, Debug)]
pub struct Part {
    pub planes: Vec<[f64; 3]>,
    pub region: Vec<GridLine>,
    /// A box holding the region: [x0, x1, y0, y1].
    pub bbox: [f64; 4],
    /// Direction of the region's ends, given to kinks where the imprint is
    /// tapered toward a node outside it.
    pub end_dir: [f64; 2],
}

impl Part {
    fn covers(&self, x: f64, y: f64) -> bool {
        self.region.iter().all(|l| l.a * x + l.b * y <= l.level)
    }
    fn z_at(&self, x: f64, y: f64) -> f64 {
        self.planes.iter().map(|p| p[0] + p[1] * x + p[2] * y).fold(f64::NEG_INFINITY, f64::max)
    }
}

/// Ground height and gradient at (x, y).
pub type Ground<'a> = &'a dyn Fn(f64, f64) -> (f64, f64, f64);
/// δ_p of a column pressed to depth d, continued below the crush onset
/// along its tangent there (so negative), and its slope dδ_p/dd.
pub type Sink<'a> = &'a dyn Fn(f64) -> (f64, f64);

/// What a stretch of an edge function is, for the direction of a kink at
/// its end: the old field, an imprint's plane (gradient of δ_p), or a taper
/// toward a region's end (direction of that end).
#[derive(Clone, Copy, Debug)]
enum Slope {
    Old,
    Plane([f64; 2]),
    End([f64; 2]),
}

/// A point of a piecewise-linear function along an edge, s ∈ [0, 1], and
/// what the stretch after it is.
#[derive(Clone, Copy, Debug)]
struct P {
    s: f64,
    v: f64,
    next: Slope,
}

/// Value of a piecewise-linear function at s, and the index of the point
/// starting its stretch there.
fn pl_eval(f: &[P], s: f64) -> (f64, usize) {
    let n = f.len();
    let k = f.partition_point(|p| p.s <= s).saturating_sub(1).min(n - 2);
    if s >= f[k + 1].s {
        return (f[k + 1].v, k);
    }
    let (a, b) = (f[k], f[k + 1]);
    (a.v + (b.v - a.v) * ((s - a.s) / (b.s - a.s)), k)
}

/// Upper (or lower) envelope of two piecewise-linear functions on [0, 1].
fn pl_envelope(a: &[P], b: &[P], upper: bool) -> Vec<P> {
    let mut ss: Vec<f64> = a.iter().chain(b).map(|p| p.s).collect();
    ss.sort_by(f64::total_cmp);
    ss.dedup();
    let first = |va: f64, vb: f64| if upper { va >= vb } else { va <= vb };
    let mut out: Vec<P> = Vec::with_capacity(ss.len() + 4);
    let mut prev: Option<(f64, f64, f64)> = None;
    let push = |out: &mut Vec<P>, s: f64, v: f64| out.push(P { s, v, next: Slope::Old });
    for &s in &ss {
        let (va, _) = pl_eval(a, s);
        let (vb, _) = pl_eval(b, s);
        if let Some((s0, va0, vb0)) = prev {
            let (d0, d1) = (va0 - vb0, va - vb);
            if (d0 > 0.0 && d1 < 0.0) || (d0 < 0.0 && d1 > 0.0) {
                let sx = s0 + (s - s0) * (d0 / (d0 - d1));
                if sx > s0 && sx < s {
                    push(&mut out, sx, pl_eval(a, sx).0);
                }
            }
        }
        push(&mut out, s, if first(va, vb) { va } else { vb });
        prev = Some((s, va, vb));
    }
    for k in 0..out.len() - 1 {
        let m = 0.5 * (out[k].s + out[k + 1].s);
        let (va, ka) = pl_eval(a, m);
        let (vb, kb) = pl_eval(b, m);
        out[k].next = if first(va, vb) { a[ka].next } else { b[kb].next };
    }
    out
}

/// Tolerance for a value lying on a chord: roundoff of heights.
fn straight_tol(v: f64) -> f64 {
    1e-13 + 1e-12 * v.abs()
}

/// Tolerance for a piece's vertices lying on one plane: the plane's
/// mismatch with the edges it spans, so the field's continuity to roundoff.
fn planar_tol(v: f64) -> f64 {
    1e-14 + 1e-13 * v.abs()
}

/// Drops points closer than roundoff to the previous one and interior
/// points where the function runs straight.
fn pl_simplify(f: &mut Vec<P>) {
    let n = f.len();
    let mut out: Vec<P> = Vec::with_capacity(n);
    for (k, &p) in f.iter().enumerate() {
        if out.last().is_some_and(|last| p.s - last.s < 1e-12) {
            if k + 1 == n && out.len() > 1 {
                out.pop();
            } else if k + 1 < n {
                continue;
            }
        }
        out.push(p);
        while out.len() >= 3 {
            let m = out.len();
            let (a, b, c) = (out[m - 3], out[m - 2], out[m - 1]);
            let chord = a.v + (c.v - a.v) * ((b.s - a.s) / (c.s - a.s));
            if (b.v - chord).abs() > straight_tol(b.v) {
                break;
            }
            out.remove(m - 2);
        }
    }
    *f = out;
}

/// How far point k lies off the chord of its neighbours.
fn off_chord(f: &[P], k: usize) -> f64 {
    let (a, b, c) = (f[k - 1], f[k], f[k + 1]);
    (b.v - (a.v + (c.v - a.v) * ((b.s - a.s) / (c.s - a.s)))).abs()
}

fn unit(x: f64, y: f64) -> Option<[f64; 2]> {
    let n = (x * x + y * y).sqrt();
    (n > 1e-300 && n.is_finite()).then(|| [x / n, y / n])
}

fn lerp(a: f64, b: f64, s: f64) -> f64 {
    a + (b - a) * s
}

/// Splits a convex polygon (x, y, value) by the line through p and q, or
/// `None` if it lies on one side. A crossing is interpolated from its
/// edge's endpoints in a fixed order, so the two faces on either side of
/// that edge get the same point.
#[allow(clippy::type_complexity)]
fn split(face: &[[f64; 3]], p: [f64; 2], q: [f64; 2], tol: f64) -> Option<(Vec<[f64; 3]>, Vec<[f64; 3]>)> {
    let n = unit(-(q[1] - p[1]), q[0] - p[0])?;
    let sd: Vec<f64> = face.iter().map(|v| n[0] * (v[0] - p[0]) + n[1] * (v[1] - p[1])).collect();
    if sd.iter().all(|&d| d >= -tol) || sd.iter().all(|&d| d <= tol) {
        return None;
    }
    let (mut l, mut r) = (Vec::new(), Vec::new());
    let m = face.len();
    for k in 0..m {
        let (v, d) = (face[k], sd[k]);
        let (w, e) = (face[(k + 1) % m], sd[(k + 1) % m]);
        if d >= -tol {
            l.push(v);
        }
        if d <= tol {
            r.push(v);
        }
        if (d > tol && e < -tol) || (d < -tol && e > tol) {
            let (a, da, b, db) = if (v[0], v[1]) <= (w[0], w[1]) { (v, d, w, e) } else { (w, e, v, d) };
            let t = da / (da - db);
            let x = [lerp(a[0], b[0], t), lerp(a[1], b[1], t), lerp(a[2], b[2], t)];
            l.push(x);
            r.push(x);
        }
    }
    Some((l, r))
}

/// Twice the signed area of a polygon.
fn area2(poly: &[[f64; 3]]) -> f64 {
    let n = poly.len();
    (0..n).map(|k| poly[k][0] * poly[(k + 1) % n][1] - poly[(k + 1) % n][0] * poly[k][1]).sum()
}

/// Least-squares plane through a polygon's vertices and the largest
/// residual, or `None` when the vertices are collinear.
fn fit(poly: &[[f64; 3]]) -> Option<([f64; 3], f64)> {
    let n = poly.len() as f64;
    let (mx, my, mv) = poly.iter().fold((0.0, 0.0, 0.0), |a, p| (a.0 + p[0] / n, a.1 + p[1] / n, a.2 + p[2] / n));
    let (mut sxx, mut sxy, mut syy, mut sxv, mut syv) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for p in poly {
        let (dx, dy, dv) = (p[0] - mx, p[1] - my, p[2] - mv);
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
        sxv += dx * dv;
        syv += dy * dv;
    }
    let det = sxx * syy - sxy * sxy;
    // (Also rejects NaN.)
    if det.is_nan() || det <= 1e-24 * (sxx + syy) * (sxx + syy) {
        return None;
    }
    let gx = (sxv * syy - syv * sxy) / det;
    let gy = (syv * sxx - sxv * sxy) / det;
    let plane = [mv - gx * mx - gy * my, gx, gy];
    let res = poly.iter().map(|p| (plane[0] + plane[1] * p[0] + plane[2] * p[1] - p[2]).abs()).fold(0.0, f64::max);
    Some((plane, res))
}

#[derive(Clone, Debug)]
pub struct Memory {
    cell: f64,
    tiles: CellMap<Vec<f64>>,
    /// Kinks on the two edges leaving node (i, j): towards (i+1, j) and
    /// towards (i, j+1).
    edges: CellMap<[Vec<Kink>; 2]>,
    /// Cells with a kink on an edge.
    meshes: CellMap<Mesh>,
}

/// A line a·x + b·y = level: a memory grid line (x, y or x − y constant),
/// a kink line of the field, or a side of an imprint's region.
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
    /// The line a·x + b·y = level scaled to a unit normal.
    pub fn unit(a: f64, b: f64, level: f64) -> Self {
        let n = (a * a + b * b).sqrt();
        GridLine { a: a / n, b: b / n, level: level / n }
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

/// Reused buffers of [`Memory::breakpoints`].
#[derive(Default)]
struct Scratch {
    ts: Vec<Breakpoint>,
    sub: Vec<Breakpoint>,
}

thread_local! {
    static SCRATCH: std::cell::RefCell<Scratch> = std::cell::RefCell::new(Scratch::default());
}

impl Memory {
    pub fn new(cell: f64) -> Self {
        Self { cell, tiles: CellMap::default(), edges: CellMap::default(), meshes: CellMap::default() }
    }
    pub fn cell(&self) -> f64 {
        self.cell
    }
    /// Tiles of nodes allocated (where the snow has been compacted).
    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }
    /// Kinks stored, over all edges.
    pub fn kink_count(&self) -> usize {
        self.edges.values().map(|e| e[0].len() + e[1].len()).sum()
    }
    /// Cells with pieces, their pieces and the lines between them.
    pub fn mesh_counts(&self) -> (usize, usize, usize) {
        self.meshes.values().fold((0, 0, 0), |a, m| (a.0 + 1, a.1 + m.pieces.len(), a.2 + m.lines.len()))
    }
    /// Nothing imprinted.
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty() && self.edges.is_empty() && self.meshes.is_empty()
    }
    pub fn clear(&mut self) {
        self.tiles.clear();
        self.edges.clear();
        self.meshes.clear();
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
        self.tiles.get(&(ti, tj)).map_or(0.0, |t| t[lj * TILE as usize + li])
    }
    fn set_node(&mut self, i: i64, j: i64, v: f64) {
        let (ti, li) = Self::split(i);
        let (tj, lj) = Self::split(j);
        let t = self.tiles.entry((ti, tj)).or_insert_with(|| vec![0.0; (TILE * TILE) as usize]);
        t[lj * TILE as usize + li] = v;
    }
    fn touch(&mut self, i: i64, j: i64) {
        let v = self.node(i, j);
        self.set_node(i, j, v);
    }
    /// δ_p(i, j) ← max(δ_p(i, j), v) at a node alone (the edges through it
    /// stay straight between their kinks). Plastic sinkage never decreases.
    pub fn raise(&mut self, i: i64, j: i64, v: f64) {
        if v <= self.node(i, j) {
            return;
        }
        self.set_node(i, j, v);
        for (ci, cj) in [(i - 1, j - 1), (i, j - 1), (i - 1, j), (i, j)] {
            self.rebuild(ci, cj);
        }
    }
    fn any_tile_in(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
        let c = self.cell;
        let (i0, i1) = (((x0.min(x1) / c).floor() as i64 - 1).div_euclid(TILE), ((x0.max(x1) / c).ceil() as i64 + 1).div_euclid(TILE));
        let (j0, j1) = (((y0.min(y1) / c).floor() as i64 - 1).div_euclid(TILE), ((y0.max(y1) / c).ceil() as i64 + 1).div_euclid(TILE));
        (i0..=i1).any(|ti| (j0..=j1).any(|tj| self.tiles.contains_key(&(ti, tj))))
    }
    /// Kinks on the edge leaving node (i, j) along axis 0 (x) or 1 (y).
    fn kinks(&self, i: i64, j: i64, axis: usize) -> &[Kink] {
        self.edges.get(&(i, j)).map_or(&[][..], |e| &e[axis][..])
    }

    /// δ_p at a point, on the plane of the field active at the reference
    /// point (xr, yr). The field is continuous, so the choice only matters
    /// for derivatives; pass a point strictly inside the piece (from
    /// [`Memory::breakpoints`]) being integrated so that derivatives follow
    /// that piece's plane.
    pub fn eval_in<T: Real>(&self, x: T, y: T, xr: f64, yr: f64) -> T {
        let p = self.plane(xr, yr);
        x * p[1] + y * p[2] + p[0]
    }
    /// δ_p at a point (f64).
    pub fn at(&self, x: f64, y: f64) -> f64 {
        self.eval_in(x, y, x, y)
    }
    /// The plane of the field at (xr, yr).
    pub fn plane_at(&self, xr: f64, yr: f64) -> [f64; 3] {
        self.plane(xr, yr)
    }
    fn plane(&self, xr: f64, yr: f64) -> [f64; 3] {
        let (i, j) = self.cell_of(xr, yr);
        if let Some(m) = (!self.meshes.is_empty()).then(|| self.meshes.get(&(i, j))).flatten() {
            return m.locate(xr, yr);
        }
        Self::tri_plane(self.cell, i, j, self.nodes(i, j), xr, yr)
    }
    fn nodes(&self, i: i64, j: i64) -> [f64; 4] {
        [self.node(i, j), self.node(i + 1, j), self.node(i, j + 1), self.node(i + 1, j + 1)]
    }
    /// Plane of a plain cell's triangle holding (xr, yr) (the cell split
    /// along its (i, j)–(i+1, j+1) diagonal).
    fn tri_plane(c: f64, i: i64, j: i64, v: [f64; 4], xr: f64, yr: f64) -> [f64; 3] {
        let [v00, v10, v01, v11] = v;
        let (gx, gy) = if (xr / c - i as f64) >= (yr / c - j as f64) { ((v10 - v00) / c, (v11 - v10) / c) } else { ((v11 - v01) / c, (v01 - v00) / c) };
        [v00 - gx * (i as f64 * c) - gy * (j as f64 * c), gx, gy]
    }
    /// Gradient (∂δ_p/∂x, ∂δ_p/∂y) of the piece holding (xr, yr).
    pub fn gradient_at(&self, xr: f64, yr: f64) -> (f64, f64) {
        let pl = self.plane(xr, yr);
        (pl[1], pl[2])
    }

    /// Rebuilds cell (i, j)'s pieces from its edges (none if they have no
    /// kinks: the plain two triangles).
    fn rebuild(&mut self, i: i64, j: i64) {
        match self.build_mesh(i, j) {
            Some(m) => {
                self.meshes.insert((i, j), m);
            }
            None => {
                self.meshes.remove(&(i, j));
            }
        }
    }

    /// The pieces of cell (i, j), from its corners and the kinks on its
    /// edges (see the module notes).
    fn build_mesh(&self, i: i64, j: i64) -> Option<Mesh> {
        let c = self.cell;
        let sides = [self.kinks(i, j, 0), self.kinks(i + 1, j, 1), self.kinks(i, j + 1, 0), self.kinks(i, j, 1)];
        if sides.iter().all(|k| k.is_empty()) {
            return None;
        }
        // Node coordinates as every cell computes them.
        let (x0, x1) = (i as f64 * c, (i + 1) as f64 * c);
        let (y0, y1) = (j as f64 * c, (j + 1) as f64 * c);
        // The boundary counter-clockwise: corner (i, j), bottom kinks, corner
        // (i+1, j), right, (i+1, j+1), top (reversed), (i, j+1), left
        // (reversed). Each vertex: (x, y, δ_p), side (4 for a corner), kink
        // direction.
        let mut verts: Vec<([f64; 3], usize, [f64; 2])> = Vec::new();
        verts.push(([x0, y0, self.node(i, j)], 4, [0.0; 2]));
        verts.extend(sides[0].iter().map(|k| ([lerp(x0, x1, k.s), y0, k.v], 0, k.d)));
        verts.push(([x1, y0, self.node(i + 1, j)], 4, [0.0; 2]));
        verts.extend(sides[1].iter().map(|k| ([x1, lerp(y0, y1, k.s), k.v], 1, k.d)));
        verts.push(([x1, y1, self.node(i + 1, j + 1)], 4, [0.0; 2]));
        verts.extend(sides[2].iter().rev().map(|k| ([lerp(x0, x1, k.s), y1, k.v], 2, k.d)));
        verts.push(([x0, y1, self.node(i, j + 1)], 4, [0.0; 2]));
        verts.extend(sides[3].iter().rev().map(|k| ([x0, lerp(y0, y1, k.s), k.v], 3, k.d)));
        // Join kinks whose directions point at each other: each kink's best
        // partner on another side, kept where the choice is mutual; or a
        // corner off its side, when that fits it best (a kink line through
        // a node).
        // The sides a corner lies on, by its place among the corners.
        let corner_sides = |k: usize| [0b1001, 0b0011, 0b0110, 0b1100][verts[..k].iter().filter(|v| v.1 == 4).count()];
        let kinks: Vec<usize> = (0..verts.len()).filter(|&k| verts[k].1 < 4).collect();
        let score = |a: usize, b: usize| {
            let (pa, pb) = (verts[a].0, verts[b].0);
            let Some(u) = unit(pb[0] - pa[0], pb[1] - pa[1]) else { return f64::INFINITY };
            let cross = |d: [f64; 2]| (u[0] * d[1] - u[1] * d[0]).abs();
            if verts[b].1 == 4 { 2.0 * cross(verts[a].2) } else { cross(verts[a].2) + cross(verts[b].2) }
        };
        let best: Vec<Option<usize>> = kinks
            .iter()
            .map(|&a| {
                let side = verts[a].1;
                let mut b: Option<(usize, f64)> = None;
                for k in 0..verts.len() {
                    let ok = if verts[k].1 == 4 { corner_sides(k) & (1 << side) == 0 } else { verts[k].1 != side };
                    if ok {
                        let s = score(a, k);
                        if b.is_none_or(|(_, bs)| s < bs) {
                            b = Some((k, s));
                        }
                    }
                }
                b.map(|b| b.0)
            })
            .collect();
        let slot = |v: usize| kinks.iter().position(|&k| k == v);
        let mut chords = Vec::new();
        for (n, &a) in kinks.iter().enumerate() {
            let Some(b) = best[n] else { continue };
            match slot(b) {
                None => chords.push((a, b)),
                Some(m) if a < b && best[m] == Some(a) => chords.push((a, b)),
                _ => {}
            }
        }
        // Cut the cell along the joined kink lines.
        let tol = 1e-12 * c;
        let mut faces: Vec<Vec<[f64; 3]>> = vec![verts.iter().map(|v| v.0).collect()];
        for &(a, b) in &chords {
            let (p, q) = ([verts[a].0[0], verts[a].0[1]], [verts[b].0[0], verts[b].0[1]]);
            let mut next = Vec::with_capacity(faces.len() + 1);
            for f in faces {
                match split(&f, p, q, tol) {
                    Some((l, r)) => {
                        next.push(l);
                        next.push(r);
                    }
                    None => next.push(f),
                }
            }
            faces = next;
        }
        // Planar pieces whole; others fanned from their vertices' mean.
        let mut pieces = Vec::new();
        let min_area = 1e-12 * c * c;
        for f in faces {
            if f.len() < 3 || area2(&f) <= min_area {
                continue;
            }
            let Some((plane, res)) = fit(&f) else { continue };
            let vmax = f.iter().map(|p| p[2].abs()).fold(0.0, f64::max);
            if res <= planar_tol(vmax) {
                pieces.push(Piece::new(f.iter().map(|p| [p[0], p[1]]).collect(), plane));
                continue;
            }
            let n = f.len() as f64;
            let m = f.iter().fold([0.0; 3], |a, p| [a[0] + p[0] / n, a[1] + p[1] / n, a[2] + p[2] / n]);
            for k in 0..f.len() {
                let tri = [m, f[k], f[(k + 1) % f.len()]];
                if area2(&tri) <= min_area {
                    continue;
                }
                if let Some((plane, _)) = fit(&tri) {
                    pieces.push(Piece::new(tri.iter().map(|p| [p[0], p[1]]).collect(), plane));
                }
            }
        }
        if pieces.is_empty() {
            return None;
        }
        // Segments between pieces (not on the cell's border).
        let on_border = |p: [f64; 2], q: [f64; 2]| [(0, x0), (0, x1), (1, y0), (1, y1)].iter().any(|&(k, b)| (p[k] - b).abs() <= tol && (q[k] - b).abs() <= tol);
        let mut lines: Vec<([f64; 2], [f64; 2], GridLine)> = Vec::new();
        for pc in &pieces {
            let n = pc.poly.len();
            for k in 0..n {
                let (p, q) = (pc.poly[k], pc.poly[(k + 1) % n]);
                if on_border(p, q) {
                    continue;
                }
                let (p, q) = if (p[0], p[1]) <= (q[0], q[1]) { (p, q) } else { (q, p) };
                if lines.iter().any(|l| l.0 == p && l.1 == q) {
                    continue;
                }
                let (a, b) = (-(q[1] - p[1]), q[0] - p[0]);
                lines.push((p, q, GridLine::unit(a, b, a * p[0] + b * p[1])));
            }
        }
        Some(Mesh { pieces, lines })
    }

    /// Breakpoints 0 = t₀ < t₁ < … < t_n = 1 splitting the segment
    /// (xa, ya) → (xb, yb) into pieces on each of which δ_p is one plane:
    /// crossings of grid lines, cell diagonals and the lines between a
    /// cell's pieces, kept where the plane changes. Appends to `out`
    /// (cleared first).
    ///
    /// ∇δ_p jumps across a breakpoint, so integrals of quantities involving
    /// it change at second order as the segment moves over the grid: each
    /// interior breakpoint records the line it lies on, so callers can move
    /// it with the segment ([`GridLine::param`]).
    pub fn breakpoints(&self, xa: f64, ya: f64, xb: f64, yb: f64, out: &mut Vec<Breakpoint>) {
        SCRATCH.with(|sc| {
            let sc = &mut *sc.borrow_mut();
            self.breakpoints_in(xa, ya, xb, yb, out, sc)
        });
    }

    fn breakpoints_in(&self, xa: f64, ya: f64, xb: f64, yb: f64, out: &mut Vec<Breakpoint>, sc: &mut Scratch) {
        out.clear();
        out.push(Breakpoint::fixed(0.0));
        if !self.any_tile_in(xa, ya, xb, yb) {
            out.push(Breakpoint::fixed(1.0));
            return;
        }
        let c = self.cell;
        let (dx, dy) = (xb - xa, yb - ya);
        let Scratch { ts, sub } = sc;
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
        let same = |q: &[f64; 3], pl: &[f64; 3]| {
            let tol = 1e-12 * (1.0 + q[0].abs());
            (q[0] - pl[0]).abs() <= tol && (q[1] - pl[1]).abs() <= 1e-9 * (1.0 + q[1].abs()) && (q[2] - pl[2]).abs() <= 1e-9 * (1.0 + q[2].abs())
        };
        let pt = |t: f64| (xa + dx * t, ya + dy * t);
        let mut prev: Option<[f64; 3]> = None;
        for w in ts.windows(2) {
            let (g0, g1) = (w[0].t, w[1].t);
            let (xm, ym) = pt(0.5 * (g0 + g1));
            let cell = self.cell_of(xm, ym);
            let mesh = if self.meshes.is_empty() { None } else { self.meshes.get(&cell) };
            let Some(mesh) = mesh else {
                let pl = Self::tri_plane(c, cell.0, cell.1, self.nodes(cell.0, cell.1), xm, ym);
                if prev.is_some_and(|q| !same(&q, &pl)) {
                    out.push(w[0]);
                }
                prev = Some(pl);
                continue;
            };
            // Between grid crossings the segment stays in one cell: split it
            // where it crosses the lines between the cell's pieces.
            sub.clear();
            sub.push(w[0]);
            for &(p, q, line) in &mesh.lines {
                let t = line.param(xa, ya, xb, yb);
                if !(t > g0 + 1e-12 && t < g1 - 1e-12) {
                    continue;
                }
                let (x, y) = pt(t);
                let (ex, ey) = (q[0] - p[0], q[1] - p[1]);
                let lam = ((x - p[0]) * ex + (y - p[1]) * ey) / (ex * ex + ey * ey);
                if (-1e-9..=1.0 + 1e-9).contains(&lam) {
                    sub.push(Breakpoint::on(t, line));
                }
            }
            sub.push(w[1]);
            sub.sort_by(|p, q| p.t.total_cmp(&q.t));
            sub.dedup_by(|p, q| (p.t - q.t).abs() < 1e-12);
            for sw in sub.windows(2) {
                let (x, y) = pt(0.5 * (sw[0].t + sw[1].t));
                let pl = mesh.locate(x, y);
                if prev.is_some_and(|q| !same(&q, &pl)) {
                    out.push(sw[0]);
                }
                prev = Some(pl);
            }
        }
        out.push(Breakpoint::fixed(1.0));
    }

    /// Imprints `parts`: δ_p ← max(δ_p, imprint) at the nodes and along the
    /// edges, where a part's imprint at a point is `sink` of the ground's
    /// height above its underside.
    ///
    /// A node takes the imprint of the parts whose region holds it. An edge
    /// takes, from each part whose region holds both its nodes, the imprint
    /// along it exactly; from a part holding one node, the imprint no higher
    /// than the chord between the edge's new node values. So a region's end
    /// tapers to the next node beyond it, within the cell it crosses, and
    /// parts meeting on an edge (neighbouring stations, a sweep's two ends)
    /// join along that chord without a dip.
    pub fn stamp(&mut self, parts: &[Part], ground: Ground, sink: Sink) {
        if parts.is_empty() {
            return;
        }
        let c = self.cell;
        let raw = |p: &Part, x: f64, y: f64| sink(ground(x, y).0 - p.z_at(x, y)).0;
        // Nodes: the parts holding each, and their new values.
        let mut cover: CellMap<Vec<u32>> = CellMap::default();
        let mut raised: CellMap<f64> = CellMap::default();
        for (pi, p) in parts.iter().enumerate() {
            let [x0, x1, y0, y1] = p.bbox;
            for gi in (x0 / c).ceil() as i64..=(x1 / c).floor() as i64 {
                for gj in (y0 / c).ceil() as i64..=(y1 / c).floor() as i64 {
                    let (x, y) = (gi as f64 * c, gj as f64 * c);
                    if !p.covers(x, y) {
                        continue;
                    }
                    cover.entry((gi, gj)).or_default().push(pi as u32);
                    let v = raw(p, x, y);
                    let cur = raised.get(&(gi, gj)).copied().unwrap_or_else(|| self.node(gi, gj));
                    if v > cur {
                        raised.insert((gi, gj), v);
                    }
                }
            }
        }
        // Edges with a held node.
        let mut edges: Vec<(i64, i64, usize)> = Vec::new();
        for &(i, j) in cover.keys() {
            edges.extend([(i, j, 0), (i - 1, j, 0), (i, j, 1), (i, j - 1, 1)]);
        }
        edges.sort_unstable();
        edges.dedup();
        let new_node = |i: i64, j: i64| raised.get(&(i, j)).copied().unwrap_or_else(|| self.node(i, j));
        let mut changed: Vec<((i64, i64, usize), Vec<Kink>)> = Vec::new();
        let none: Vec<u32> = Vec::new();
        for &(i, j, axis) in &edges {
            let (bi, bj) = if axis == 0 { (i + 1, j) } else { (i, j + 1) };
            let (ca, cb) = (cover.get(&(i, j)).unwrap_or(&none), cover.get(&(bi, bj)).unwrap_or(&none));
            let a = [i as f64 * c, j as f64 * c];
            let b = [bi as f64 * c, bj as f64 * c];
            let (na, nb) = (new_node(i, j), new_node(bi, bj));
            // The imprint along the edge, over the parts holding a node.
            let mut imp: Option<Vec<P>> = None;
            let mut ids: Vec<u32> = ca.iter().chain(cb).copied().collect();
            ids.sort_unstable();
            ids.dedup();
            for pi in ids {
                let p = &parts[pi as usize];
                let mut f = Self::part_along(p, a, b, ground, sink);
                if f.iter().all(|q| q.v <= 0.0) {
                    continue;
                }
                if !(ca.contains(&pi) && cb.contains(&pi)) {
                    let chord = [P { s: 0.0, v: na, next: Slope::End(p.end_dir) }, P { s: 1.0, v: nb, next: Slope::End(p.end_dir) }];
                    f = pl_envelope(&f, &chord, false);
                }
                imp = Some(match imp {
                    Some(g) => pl_envelope(&g, &f, true),
                    None => f,
                });
            }
            let Some(imp) = imp else { continue };
            let old_k = self.kinks(i, j, axis);
            let mut old: Vec<P> = Vec::with_capacity(old_k.len() + 2);
            old.push(P { s: 0.0, v: self.node(i, j), next: Slope::Old });
            old.extend(old_k.iter().map(|k| P { s: k.s, v: k.v, next: Slope::Old }));
            old.push(P { s: 1.0, v: self.node(bi, bj), next: Slope::Old });
            // Both are linear between their points, so the imprint rises
            // above the field somewhere only if it does at one of them.
            if imp.iter().all(|q| q.v <= pl_eval(&old, q.s).0) && old.iter().all(|q| pl_eval(&imp, q.s).0 <= q.v) {
                continue;
            }
            let mut g = pl_envelope(&old, &imp, true);
            pl_simplify(&mut g);
            let n = g.len();
            g[0].v = na;
            g[n - 1].v = nb;
            while g.len() > KINKS_PER_EDGE + 2 {
                let k = (1..g.len() - 1).min_by(|&p, &q| off_chord(&g, p).total_cmp(&off_chord(&g, q))).expect("interior kink");
                g.remove(k);
            }
            let kinks = self.directions(&g, old_k, a, b);
            if kinks != old_k {
                changed.push(((i, j, axis), kinks));
            }
        }
        // Write the edges and nodes, then rebuild the cells they bound.
        let mut cells: Vec<(i64, i64)> = Vec::new();
        for ((i, j, axis), kinks) in changed {
            let (bi, bj) = if axis == 0 { (i + 1, j) } else { (i, j + 1) };
            self.touch(i, j);
            self.touch(bi, bj);
            self.edges.entry((i, j)).or_default()[axis] = kinks;
            if axis == 0 {
                cells.extend([(i, j), (i, j - 1)]);
            } else {
                cells.extend([(i, j), (i - 1, j)]);
            }
        }
        for (&(i, j), &v) in &raised {
            self.set_node(i, j, v);
            cells.extend([(i - 1, j - 1), (i, j - 1), (i - 1, j), (i, j)]);
        }
        cells.sort_unstable();
        cells.dedup();
        for (i, j) in cells {
            let kinked = [self.kinks(i, j, 0), self.kinks(i + 1, j, 1), self.kinks(i, j + 1, 0), self.kinks(i, j, 1)].iter().any(|k| !k.is_empty());
            if kinked || self.meshes.contains_key(&(i, j)) {
                self.rebuild(i, j);
            }
        }
    }

    /// A part's imprint along the edge a → b (before the max with the
    /// field): the underside's planes switch at exact points, and δ_p is
    /// `sink` of the depth at each, linear in between (exact on planar
    /// ground with a linear crush law).
    fn part_along(p: &Part, a: [f64; 2], b: [f64; 2], ground: Ground, sink: Sink) -> Vec<P> {
        let zl: Vec<(f64, f64)> = p.planes.iter().map(|q| (q[0] + q[1] * a[0] + q[2] * a[1], q[0] + q[1] * b[0] + q[2] * b[1])).collect();
        let slope = |k: usize| zl[k].1 - zl[k].0;
        // Upper envelope of the planes along the edge.
        let mut cur = 0;
        for k in 1..zl.len() {
            let (v, w) = (zl[k].0, zl[cur].0);
            if v > w || (v == w && slope(k) > slope(cur)) {
                cur = k;
            }
        }
        let mut pts: Vec<(f64, usize)> = vec![(0.0, cur)];
        let mut s = 0.0;
        loop {
            let mut next: Option<(f64, usize)> = None;
            for k in 0..zl.len() {
                let ds = slope(k) - slope(cur);
                if k == cur || ds <= 0.0 {
                    continue;
                }
                let t = (zl[cur].0 - zl[k].0) / ds;
                if t > s && t < 1.0 && next.is_none_or(|(nt, nk)| t < nt || (t == nt && slope(k) > slope(nk))) {
                    next = Some((t, k));
                }
            }
            let Some((t, k)) = next else { break };
            pts.push((t, k));
            cur = k;
            s = t;
        }
        let at = |s: f64, k: usize| {
            let (x, y) = (lerp(a[0], b[0], s), lerp(a[1], b[1], s));
            let (h, hx, hy) = ground(x, y);
            let q = p.planes[k];
            let (v, dv) = sink(h - (q[0] + q[1] * x + q[2] * y));
            (v, [dv * (hx - q[1]), dv * (hy - q[2])])
        };
        let mut out: Vec<P> = pts
            .iter()
            .map(|&(s, k)| {
                let (v, g) = at(s, k);
                P { s, v, next: Slope::Plane(g) }
            })
            .collect();
        let (v, g) = at(1.0, cur);
        out.push(P { s: 1.0, v, next: Slope::Plane(g) });
        // The ends exactly as the nodes have them.
        let n = out.len();
        out[0].v = sink(ground(a[0], a[1]).0 - p.z_at(a[0], a[1])).0;
        out[n - 1].v = sink(ground(b[0], b[1]).0 - p.z_at(b[0], b[1])).0;
        out
    }

    /// The interior points of an edge function as kinks, each with the
    /// direction of its kink line: an old kink's own; a region end's; else
    /// across the difference of the two sides' gradients (the old field's
    /// from its piece there).
    fn directions(&self, g: &[P], old: &[Kink], a: [f64; 2], b: [f64; 2]) -> Vec<Kink> {
        let grad = |sl: Slope, s0: f64, s1: f64| -> Option<[f64; 2]> {
            match sl {
                Slope::Plane(g) => Some(g),
                Slope::Old => {
                    let s = 0.5 * (s0 + s1);
                    let p = self.plane(lerp(a[0], b[0], s), lerp(a[1], b[1], s));
                    Some([p[1], p[2]])
                }
                Slope::End(_) => None,
            }
        };
        // Fallback: a kink line square to the edge.
        let across = unit(-(b[1] - a[1]), b[0] - a[0]).unwrap_or([0.0, 1.0]);
        (1..g.len() - 1)
            .map(|k| {
                let (l, r) = (g[k - 1].next, g[k].next);
                let d = match (l, r) {
                    (Slope::End(d), _) | (_, Slope::End(d)) => Some(d),
                    (Slope::Old, Slope::Old) => old.iter().find(|o| (o.s - g[k].s).abs() < 1e-12).map(|o| o.d),
                    _ => None,
                };
                let d = d.or_else(|| {
                    let (gl, gr) = (grad(l, g[k - 1].s, g[k].s)?, grad(r, g[k].s, g[k + 1].s)?);
                    unit(-(gl[1] - gr[1]), gl[0] - gr[0])
                });
                Kink { s: g[k].s, v: g[k].v, d: d.unwrap_or(across) }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::det::{cos, sin, tan};
    use crate::math::Dual;

    /// Flat ground and δ_p equal to the depth: δ_p = −z.
    fn flat(_: f64, _: f64) -> (f64, f64, f64) {
        (0.0, 0.0, 0.0)
    }
    fn depth(d: f64) -> (f64, f64) {
        (d, 1.0)
    }
    fn square(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<GridLine> {
        vec![GridLine::unit(1.0, 0.0, x1), GridLine::unit(-1.0, 0.0, -x0), GridLine::unit(0.0, 1.0, y1), GridLine::unit(0.0, -1.0, -y0)]
    }
    /// A part whose δ_p is the min of `dp` (δ_p planes) over a box.
    fn part(dp: &[[f64; 3]], b: [f64; 4]) -> Part {
        Part { planes: dp.iter().map(|q| [-q[0], -q[1], -q[2]]).collect(), region: square(b[0], b[1], b[2], b[3]), bbox: b, end_dir: [0.0, 1.0] }
    }
    fn rng(mut seed: u64) -> impl FnMut() -> f64 {
        move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        }
    }
    /// Ski-like grooves: concave δ_p (three planes) at assorted
    /// orientations, positions and depths, over boxes, crossing.
    fn tracked_memory(seed: u64, n: usize) -> Memory {
        let mut rnd = rng(seed);
        let mut m = Memory::new(0.002);
        for _ in 0..n {
            let th = rnd() * std::f64::consts::TAU;
            let (nx, ny) = (cos(th), sin(th));
            let (x0, y0) = (-0.006 + 0.012 * rnd(), -0.006 + 0.012 * rnd());
            let dd = 1e-4 + 4e-4 * rnd();
            let planes: Vec<[f64; 3]> = [1.5, 0.05, -1.1]
                .iter()
                .map(|&s0| {
                    let s = s0 * (0.5 + rnd());
                    [dd - s * (nx * x0 + ny * y0), s * nx, s * ny]
                })
                .collect();
            let b = [-0.009 + 0.004 * rnd(), 0.005 + 0.004 * rnd(), -0.009 + 0.004 * rnd(), 0.005 + 0.004 * rnd()];
            m.stamp(&[part(&planes, b)], &flat, &depth);
        }
        m
    }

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
            let (xr, yr) = pt(0.5 * (w[0] + w[1]));
            let (x0, y0) = pt(w[0]);
            let (x1, y1) = pt(w[1]);
            let (v0, v1) = (m.eval_in(x0, y0, xr, yr), m.eval_in(x1, y1, xr, yr));
            for f in [0.2, 0.5, 0.9] {
                let (x, y) = pt(w[0] + (w[1] - w[0]) * f);
                assert!((m.at(x, y) - (v0 + (v1 - v0) * f)).abs() < 1e-9);
                assert!((m.eval_in(x, y, xr, yr) - m.at(x, y)).abs() < 1e-9);
            }
            assert!((m.eval_in(x0, y0, xr, yr) - m.at(x0, y0)).abs() < 1e-9);
        }
        let (xr, yr) = pt(0.5 * (ts[1] + ts[2]));
        let g = m.eval_in(Dual::<2>::var(xr, 0), Dual::<2>::var(yr, 1), xr, yr);
        let e = 1e-7;
        let fx = (m.eval_in(xr + e, yr, xr, yr) - m.eval_in(xr - e, yr, xr, yr)) / (2.0 * e);
        assert!((g.d[0] - fx).abs() < 1e-6);
        m.breakpoints(10.0, 10.0, 10.1, 10.0, &mut bps);
        assert_eq!(bps.len(), 2);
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
    fn pieces_between_breakpoints_are_planes() {
        let m = tracked_memory(0x2545_f491_4f6c_dd1d, 24);
        assert!(m.kink_count() > 100, "kinks {}", m.kink_count());
        let mut rnd = rng(7);
        let mut a = Vec::new();
        let mut kinks = 0;
        for _ in 0..400 {
            let (xa, ya) = (-0.009 + 0.018 * rnd(), -0.009 + 0.018 * rnd());
            let th = rnd() * std::f64::consts::TAU;
            let l = 0.002 + 0.02 * rnd();
            let (xb, yb) = (xa + l * cos(th), ya + l * sin(th));
            m.breakpoints(xa, ya, xb, yb, &mut a);
            let pt = |t: f64| (xa + (xb - xa) * t, ya + (yb - ya) * t);
            for w in a.windows(2) {
                let (xr, yr) = pt(0.5 * (w[0].t + w[1].t));
                for f in [0.05, 0.3, 0.7, 0.95] {
                    let (x, y) = pt(w[0].t + (w[1].t - w[0].t) * f);
                    assert!((m.at(x, y) - m.eval_in(x, y, xr, yr)).abs() < 1e-12, "piece {w:?} of ({xa}, {ya}) → ({xb}, {yb})");
                }
            }
            for p in &a[1..a.len() - 1] {
                let line = p.line.expect("on a line");
                assert!((line.param(xa, ya, xb, yb) - p.t).abs() < 1e-9);
            }
            kinks += a.len();
        }
        assert!(kinks > 3000, "{kinks}");
    }

    #[test]
    fn the_field_is_continuous_across_cell_borders() {
        let m = tracked_memory(0x9e37_79b9_7f4a_7c15, 40);
        // Each side's own piece, evaluated on the border.
        let (c, e) = (0.002, 1e-9);
        let mut jump = 0.0f64;
        let mut range = 0.0f64;
        for k in -6..=6 {
            for s in 0..400 {
                let along = -0.012 + 0.024 * (s as f64 + 0.37) / 400.0;
                let b = k as f64 * c;
                for ((x, y), (pa, pb)) in [((b, along), ((b - e, along), (b + e, along))), ((along, b), ((along, b - e), (along, b + e)))] {
                    let (va, vb) = (m.eval_in(x, y, pa.0, pa.1), m.eval_in(x, y, pb.0, pb.1));
                    jump = jump.max((va - vb).abs());
                    range = range.max(va.abs());
                }
            }
        }
        assert!(range > 1e-4, "the test memory should be compacted ({range})");
        // Roundoff of a planar piece's fitted plane (planar_tol) at most.
        assert!(jump < 1e-13, "jump {jump}");
    }

    #[test]
    fn a_groove_narrower_than_a_cell_is_exact() {
        // A tent 0.3 mm deep along x = 1.0 mm, flanks at 45°, inside one
        // 2 mm cell whose nodes it never reaches.
        let mut m = Memory::new(0.002);
        let (e, x0) = (0.3e-3, 1.0e-3);
        let tent = [[e + x0, -1.0, 0.0], [e - x0, 1.0, 0.0]];
        let bx = [-0.0101, 0.0101, -0.0101, 0.0101];
        m.stamp(&[part(&tent, bx)], &flat, &depth);
        for y in [0.1e-3, 0.5e-3, 1.9e-3, -3.3e-3] {
            assert!((m.at(x0, y) - e).abs() < 1e-15);
            assert!((m.at(x0 + 0.1e-3, y) - (e - 0.1e-3)).abs() < 1e-15);
            assert!((m.at(x0 - 0.25e-3, y) - (e - 0.25e-3)).abs() < 1e-15);
            assert_eq!(m.at(x0 + 0.5e-3, y), 0.0);
        }
        // A segment across the cell is split at the ridge and where each
        // flank meets the snow, on lines that move with the segment.
        let mut bps = Vec::new();
        let (xa, ya, xb, yb) = (0.1e-3, 0.4e-3, 1.9e-3, 0.6e-3);
        m.breakpoints(xa, ya, xb, yb, &mut bps);
        assert_eq!(bps.len(), 5, "{bps:?}");
        let ridge = bps[2];
        assert!((xa + (xb - xa) * ridge.t - x0).abs() < 1e-12);
        assert!((ridge.line.unwrap().param(xa, ya, xb, yb) - ridge.t).abs() < 1e-12);
        // A shallower copy adds nothing; a deeper, shifted one is kept.
        let n = m.kink_count();
        m.stamp(&[part(&[[0.9 * e + x0, -1.0, 0.0], [0.9 * e - x0, 1.0, 0.0]], bx)], &flat, &depth);
        assert_eq!(m.kink_count(), n);
        m.stamp(&[part(&[[e + 1.6e-3, -1.0, 0.0], [e - 1.6e-3, 1.0, 0.0]], bx)], &flat, &depth);
        assert!(m.kink_count() > n);
        assert!((m.at(1.3e-3, 0.7e-3) - (e - 0.3e-3)).abs() < 1e-15);
        assert!((m.at(1.6e-3, 0.7e-3) - e).abs() < 1e-15);
    }

    #[test]
    fn crossing_grooves_are_exact_away_from_the_crossing() {
        // The max of two V grooves crossing at 50°: their kink lines meet
        // inside cells (each ridge ends where the other groove is deeper).
        let mut m = Memory::new(0.002);
        let groove = |th: f64, e: f64, o: f64| {
            let (nx, ny) = (-sin(th), cos(th));
            [[e - 1.5 * o, 1.5 * nx, 1.5 * ny], [e + 1.5 * o, -1.5 * nx, -1.5 * ny]]
        };
        let (g1, g2) = (groove(0.2, 0.3e-3, 0.0), groove(1.07, 0.25e-3, 0.37e-3));
        let bx = [-0.0201, 0.0201, -0.0201, 0.0201];
        m.stamp(&[part(&g1, bx)], &flat, &depth);
        m.stamp(&[part(&g2, bx)], &flat, &depth);
        let exact = |x: f64, y: f64| {
            let v = |g: &[[f64; 3]; 2]| g.iter().map(|q| q[0] + q[1] * x + q[2] * y).fold(f64::INFINITY, f64::min);
            v(&g1).max(v(&g2)).max(0.0)
        };
        let mut rnd = rng(11);
        let (mut worst, mut n) = (0.0f64, 0);
        for _ in 0..20000 {
            let (x, y) = (-0.004 + 0.008 * rnd(), -0.004 + 0.008 * rnd());
            if exact(x, y) > 0.0 {
                n += 1;
                worst = worst.max((m.at(x, y) - exact(x, y)).abs());
            }
        }
        assert!(n > 1000);
        // Exact except within 4 mm (two cells) of where the ridges cross
        // (kink lines meeting inside a cell: a continuous guess there).
        let (n1, n2) = ([-sin(0.2f64), cos(0.2f64)], [-sin(1.07f64), cos(1.07f64)]);
        let det = n1[0] * n2[1] - n1[1] * n2[0];
        let xc = [(-0.37e-3 * n1[1]) / det, (0.37e-3 * n1[0]) / det];
        let near = |x: f64, y: f64| ((x - xc[0]).abs()).max((y - xc[1]).abs()) < 0.004;
        let mut rnd = rng(11);
        let mut far = 0.0f64;
        for _ in 0..20000 {
            let (x, y) = (-0.004 + 0.008 * rnd(), -0.004 + 0.008 * rnd());
            if exact(x, y) > 0.0 && !near(x, y) {
                far = far.max((m.at(x, y) - exact(x, y)).abs());
            }
        }
        assert!(far < 1e-15, "away from the crossing {far}");
        assert!(worst < 0.3e-3, "at the crossing {worst}");
    }

    #[test]
    fn an_oblique_groove_is_exact_and_ends_taper_within_a_cell() {
        // A V groove along a direction 0.3 rad off x, 0.2 mm deep, over a
        // box that ends mid-cell: exact inside, gone a cell beyond the end.
        let mut m = Memory::new(0.002);
        let (th, e) = (0.3f64, 0.2e-3);
        let (nx, ny) = (-sin(th), cos(th));
        let v = [[e, 2.0 * nx, 2.0 * ny], [e, -2.0 * nx, -2.0 * ny]];
        m.stamp(&[part(&v, [-0.0201, 0.0123, -0.01, 0.01])], &flat, &depth);
        let mut worst = 0.0f64;
        for k in 0..200 {
            let s = -0.018 + 0.028 * k as f64 / 200.0;
            for off in [0.0, 0.03e-3, -0.07e-3] {
                let (x, y) = (s * cos(th) + off * nx, s * sin(th) + off * ny);
                if x < 0.0101 && y.abs() < 0.008 {
                    let exact = (e - 2.0 * off.abs()).max(0.0);
                    worst = worst.max((m.at(x, y) - exact).abs());
                }
            }
        }
        assert!(worst < 1e-15, "worst {worst}");
        assert_eq!(m.at(0.0145, 0.0145 * tan(th)), 0.0);
    }
}
