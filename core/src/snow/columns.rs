//! Snow columns: the snow's short-term plastic memory as a fine grid of
//! vertical columns (decision 0010).
//!
//! Column (i, j) stands for the snow under the square of side `cell`
//! centred at ((i + ½)·cell, (j + ½)·cell) and holds its plastic sinkage
//! δ_p (m, 0 = undisturbed). Contact sums the column law over the columns a
//! body covers (`ski::columns`), so the field is read only at column
//! centres: no interpolation, no sub-cell geometry.
//!
//! The field is transient. It exists so that what one ski left is felt by
//! the same ski's tail and by the other ski. Each step every body in
//! contact registers its plan outline and a reach ([`Columns::keep`]); a
//! tile farther than the reach from the convex hull of this step's and the
//! previous step's outlines returns to undisturbed snow
//! ([`Columns::forget`]). For two skis the hull is about a ski length by the
//! stance. Seen from the skis, snow moves through it in a straight line
//! while they translate, so the hull alone keeps everything either ski can
//! meet again at any speed. The reach covers rotation and reversal: a ski
//! pivoting about its binding sweeps its ends on circles of that radius,
//! and a ski can slide back as far. The rule is in distance, not time, so
//! the memory held does not grow with speed. Long-term tracks are not
//! modelled (they belong to the terrain, at a coarser scale).

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Default column size (m): the grain scale of hard piste snow. A
/// resolution parameter (results must converge as it is halved), bounded
/// below by the grain size, where the column law stops being a continuum.
pub const COLUMN_CELL: f64 = 0.25e-3;
const TILE: i64 = 64;

#[derive(Default)]
pub struct TileHasher(u64);

impl Hasher for TileHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ b as u64).wrapping_mul(0x100_0000_01b3);
        }
    }
    fn write_i64(&mut self, v: i64) {
        self.0 = (self.0.rotate_left(29) ^ v as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
}

/// A hash map with a fixed hasher: its iteration order is the same on
/// every run and target.
pub type FixedMap<K, V> = HashMap<K, V, BuildHasherDefault<TileHasher>>;
type TileMap = FixedMap<(i64, i64), Tile>;

#[derive(Clone, Debug)]
struct Tile {
    dp: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct Columns {
    cell: f64,
    tiles: TileMap,
    /// This step's outline hull vertices (step time, points, largest reach).
    kept: (f64, Vec<[f64; 2]>, f64),
    /// The previous step's (points, largest reach).
    prev: (Vec<[f64; 2]>, f64),
}

fn split(i: i64) -> (i64, usize) {
    (i.div_euclid(TILE), i.rem_euclid(TILE) as usize)
}

impl Columns {
    pub fn new(cell: f64) -> Self {
        Self { cell, tiles: TileMap::default(), kept: (f64::NAN, Vec::new(), 0.0), prev: (Vec::new(), 0.0) }
    }
    pub fn cell(&self) -> f64 {
        self.cell
    }
    pub fn clear(&mut self) {
        self.tiles.clear();
    }
    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }
    /// Columns that hold a plastic sinkage.
    pub fn disturbed(&self) -> usize {
        self.tiles.values().map(|t| t.dp.iter().filter(|&&v| v > 0.0).count()).sum()
    }
    /// Centre of column (i, j).
    pub fn centre(&self, i: i64, j: i64) -> (f64, f64) {
        ((i as f64 + 0.5) * self.cell, (j as f64 + 0.5) * self.cell)
    }
    /// Column index range whose centres lie in [lo, hi] (may be empty).
    pub fn range(&self, lo: f64, hi: f64) -> (i64, i64) {
        // ⌈·⌉, ⌊·⌋ by truncation (no libm call without SSE4.1); exact
        // below 2⁵³, saturating beyond as `f64::ceil() as i64` does.
        let (a, b) = (lo / self.cell - 0.5, hi / self.cell - 0.5);
        let (ta, tb) = (a as i64, b as i64);
        (if (ta as f64) < a { ta.saturating_add(1) } else { ta }, if (tb as f64) > b { tb.saturating_sub(1) } else { tb })
    }
    pub fn get(&self, i: i64, j: i64) -> f64 {
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        self.tiles.get(&(ti, tj)).map_or(0.0, |t| t.dp[jj * TILE as usize + ii])
    }
    /// A reader that caches the last tile (lookups along a row stay in it).
    pub fn reader(&self) -> Reader<'_> {
        Reader { cols: self, key: (i64::MIN, i64::MIN), tile: None }
    }
    /// δ_p(i, j) ← max(δ_p, v).
    pub fn raise(&mut self, i: i64, j: i64, v: f64) {
        if v <= 0.0 {
            return;
        }
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        let tile = self.tiles.entry((ti, tj)).or_insert_with(|| Tile { dp: vec![0.0; (TILE * TILE) as usize] });
        let c = &mut tile.dp[jj * TILE as usize + ii];
        if v > *c {
            *c = v;
        }
    }
    /// Register a body's plan outline (any points; their hull is kept) and
    /// its reach (m) for the step ending at `t`. The first call at a new `t`
    /// moves the outlines held so far to the previous step's.
    pub fn keep(&mut self, t: f64, pts: &[[f64; 2]], reach: f64) {
        if self.kept.0 != t {
            self.prev = (hull(std::mem::take(&mut self.kept.1)), self.kept.2);
            self.kept = (t, Vec::new(), 0.0);
        }
        self.kept.1.extend(hull(pts.to_vec()));
        self.kept.2 = self.kept.2.max(reach);
    }
    /// Forget every tile wholly farther than the largest reach from the
    /// convex hull of this step's and the previous step's outlines. The
    /// previous step's covers the travel within a step at any speed.
    /// Nothing is forgotten before an outline is registered.
    pub fn forget(&mut self) {
        let h = hull(self.kept.1.iter().chain(&self.prev.0).copied().collect());
        if h.is_empty() {
            return;
        }
        let side = TILE as f64 * self.cell;
        // A tile whose centre is within half its diagonal of the hull may
        // overlap it; `outside` never exceeds the true distance.
        let reach = 0.5 * std::f64::consts::SQRT_2 * side + self.kept.2.max(self.prev.1);
        self.tiles.retain(|&(ti, tj), _| outside(&h, [(ti as f64 + 0.5) * side, (tj as f64 + 0.5) * side]) <= reach);
    }
}

pub struct Reader<'a> {
    cols: &'a Columns,
    key: (i64, i64),
    tile: Option<&'a Tile>,
}

/// Convex hull, counter-clockwise, without collinear points (Andrew's
/// monotone chain).
fn hull(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut h: Vec<[f64; 2]> = Vec::with_capacity(2 * p.len());
    for pass in 0..2 {
        let start = h.len();
        for k in 0..p.len() {
            let q = if pass == 0 { p[k] } else { p[p.len() - 1 - k] };
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// How far `q` lies outside the convex hull `h` (≤ 0 inside). For three or
/// more vertices, the largest signed distance past an edge line, which
/// never exceeds the true distance.
fn outside(h: &[[f64; 2]], q: [f64; 2]) -> f64 {
    let seg = |a: [f64; 2], b: [f64; 2]| {
        let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
        let l2 = ex * ex + ey * ey;
        let t = if l2 > 0.0 { (((q[0] - a[0]) * ex + (q[1] - a[1]) * ey) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let (dx, dy) = (q[0] - a[0] - t * ex, q[1] - a[1] - t * ey);
        (dx * dx + dy * dy).sqrt()
    };
    match h.len() {
        1 => seg(h[0], h[0]),
        2 => seg(h[0], h[1]),
        n => (0..n).fold(f64::NEG_INFINITY, |m, k| {
            let (a, b) = (h[k], h[(k + 1) % n]);
            let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
            m.max(((q[0] - a[0]) * ey - (q[1] - a[1]) * ex) / (ex * ex + ey * ey).sqrt())
        }),
    }
}

impl Reader<'_> {
    pub fn get(&mut self, i: i64, j: i64) -> f64 {
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        if (ti, tj) != self.key {
            self.key = (ti, tj);
            self.tile = self.cols.tiles.get(&(ti, tj));
        }
        self.tile.map_or(0.0, |t| t.dp[jj * TILE as usize + ii])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raise_takes_the_max_and_tiles_outside_the_outlines_are_forgotten() {
        let mut c = Columns::new(1e-3);
        c.raise(-1, 70, 2e-3);
        c.raise(-1, 70, 1e-3);
        assert_eq!(c.get(-1, 70), 2e-3);
        assert_eq!(c.reader().get(-1, 70), 2e-3);
        assert_eq!(c.get(0, 70), 0.0);
        c.raise(500, 0, 1e-3);
        c.forget();
        assert_eq!(c.get(500, 0), 1e-3, "nothing forgotten before an outline is registered");
        // A body over column (−1, 70); tile (7, 0) is 0.45 m away.
        let here = [[-0.01, 0.06], [0.01, 0.06], [0.0, 0.08], [0.0, 0.07]];
        c.keep(0.0, &here, 0.0);
        c.forget();
        assert_eq!(c.get(-1, 70), 2e-3, "under the outline");
        assert_eq!(c.get(500, 0), 0.0, "outside the hull");
        // The body moves on: the previous step's outline still holds it.
        let there = [[1.0, 1.0], [1.01, 1.0], [1.0, 1.01]];
        c.keep(0.001, &there, 0.0);
        c.forget();
        assert_eq!(c.get(-1, 70), 2e-3, "inside the previous step's outline");
        c.raise(400, 400, 1e-3);
        c.keep(0.002, &there, 0.6);
        c.forget();
        assert_eq!(c.get(400, 400), 1e-3, "within reach (0.6 m) of the hull");
        assert_eq!(c.get(-1, 70), 0.0, "left behind");
        // Two bodies: the snow between them is kept.
        c.raise(0, 0, 1e-3);
        c.keep(0.003, &[[-0.3, -0.01], [-0.3, 0.01]], 0.0);
        c.keep(0.003, &[[0.3, -0.01], [0.3, 0.01]], 0.0);
        c.forget();
        assert_eq!(c.get(0, 0), 1e-3, "between two outlines");
        assert_eq!(hull(vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.5, 0.5], [0.5, 0.0]]).len(), 4);
        let (a, b) = c.range(0.0, 2.0e-3);
        assert_eq!((a, b), (0, 1));
    }
}
