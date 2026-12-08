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
//! the same ski's tail and by the other ski moments later; tiles no ski has
//! touched for `forget_after` seconds return to undisturbed snow. Long-term
//! tracks are not modelled.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Default column size (m): the grain scale of hard piste snow. A
/// resolution parameter (results must converge as it is halved), bounded
/// below by the grain size, where the column law stops being a continuum.
pub const COLUMN_CELL: f64 = 0.25e-3;
/// Seconds after the last touch before a tile is forgotten.
pub const FORGET_AFTER: f64 = 2.0;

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
    touched: f64,
}

#[derive(Clone, Debug)]
pub struct Columns {
    cell: f64,
    pub forget_after: f64,
    tiles: TileMap,
}

fn split(i: i64) -> (i64, usize) {
    (i.div_euclid(TILE), i.rem_euclid(TILE) as usize)
}

impl Columns {
    pub fn new(cell: f64) -> Self {
        Self { cell, forget_after: FORGET_AFTER, tiles: TileMap::default() }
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
    /// δ_p(i, j) ← max(δ_p, v), at time `t`.
    pub fn raise(&mut self, i: i64, j: i64, v: f64, t: f64) {
        if v <= 0.0 {
            return;
        }
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        let tile = self.tiles.entry((ti, tj)).or_insert_with(|| Tile { dp: vec![0.0; (TILE * TILE) as usize], touched: t });
        let c = &mut tile.dp[jj * TILE as usize + ii];
        if v > *c {
            *c = v;
        }
        tile.touched = tile.touched.max(t);
    }
    /// Forget tiles untouched since `t − forget_after`.
    pub fn forget(&mut self, t: f64) {
        let keep = t - self.forget_after;
        self.tiles.retain(|_, tile| tile.touched >= keep);
    }
}

pub struct Reader<'a> {
    cols: &'a Columns,
    key: (i64, i64),
    tile: Option<&'a Tile>,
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
    fn raise_takes_the_max_and_tiles_expire() {
        let mut c = Columns::new(1e-3);
        c.raise(-1, 70, 2e-3, 0.0);
        c.raise(-1, 70, 1e-3, 0.5);
        assert_eq!(c.get(-1, 70), 2e-3);
        assert_eq!(c.reader().get(-1, 70), 2e-3);
        assert_eq!(c.get(0, 70), 0.0);
        c.raise(500, 0, 1e-3, 1.5);
        // A press that raises nothing still counts as a touch (t = 0.5).
        c.forget(2.4);
        assert_eq!(c.get(-1, 70), 2e-3, "touched 1.9 s ago");
        c.forget(2.6);
        assert_eq!(c.get(-1, 70), 0.0, "forgotten 2 s after the last touch");
        assert_eq!(c.get(500, 0), 1e-3);
        let (a, b) = c.range(0.0, 2.0e-3);
        assert_eq!((a, b), (0, 1));
    }
}
