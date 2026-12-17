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
//! the memory held does not grow with speed. Other skiers' old tracks
//! are not kept here: they are given as a function (`Relief::track`) and
//! read beside a column's own memory ([`Columns::reader_base`], 0025).
//!
//! Snow a ski swept through within a step is recorded as the swept patch
//! itself ([`Columns::sweep`]), not column by column. A patch is written
//! into its columns only when a body is about to stand near it
//! ([`Columns::settle`]); until then a read evaluates it at the column
//! ([`Reader`]), so the values are the same either way. A fast skid
//! leaves a strip ≈ v·h wide per step that nothing reads again before it
//! is forgotten, and its columns are never computed.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU32, AtomicU64};
use std::sync::atomic::Ordering::Relaxed;

/// Default column size (m): the grain scale of hard piste snow. A
/// resolution parameter (results must converge as it is halved), bounded
/// below by the grain size, where the column law stops being a continuum.
pub const COLUMN_CELL: f64 = 0.25e-3;
const TILE: i64 = 64;
/// The patch arena's least length before a compaction.
const COMPACT_MIN: usize = 4096;
/// Steps whose commit times are kept for column ages (decision 0019):
/// enough for 16 τ of Theile's delayed recovery at steps down to 0.1 ms.
pub const STAMP_RING: u32 = 4096;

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

/// A patch swept by a ski crease within a step: the bilinear surface
/// between the crease's ends at the step's start (a₀, b₀) and end (a₁, b₁),
/// as [a₀, b₀, a₁, b₁] in world coordinates (σ from a to b, τ from start
/// to end).
pub type Patch = [[f64; 3]; 4];

/// One body's raises (i, j, δ_p) and the tiles they reach (see
/// [`Columns::raise_lists`]).
pub type RaiseList = (Vec<(i64, i64, f64)>, Vec<(i64, i64)>, Vec<(i64, i64, f32)>);

/// The plastic sinkage a column keeps under a patch, from the column's
/// centre (x, y) and the patch's height z there.
pub type PatchMemory<'a> = &'a (dyn Fn(f64, f64, f64) -> f64 + Sync);

#[derive(Debug, Default)]
struct Tile {
    /// δ_p per column as its bits (a non-negative double's bits order as
    /// its value, so a raise is an integer max, safe from several threads);
    /// unset while every column is undisturbed.
    dp: OnceLock<Box<[AtomicU64]>>,
    /// Per column, the step stamp of the raise that set its δ_p (its last
    /// crush), for the reload's age (decision 0019); unset with `dp`.
    st: OnceLock<Box<[AtomicU32]>>,
    /// Per column, the Kelvin strain of Theile's series element (decision
    /// 0022) as f32 bits under the step stamp of its last write, packed
    /// stamp-high so that a write is an integer max (the newest step, then
    /// the larger strain: independent of the order). Unset until written.
    kx: OnceLock<Box<[AtomicU64]>>,
    /// Patches over the tile not yet written into `dp`, as indices into
    /// [`Columns`]' patch arena (a patch over several tiles is stored once),
    /// each with its plan bounds rounded outward to f32: a read skips the
    /// patches whose bounds miss it without going to the arena.
    swept: Vec<(u32, [f32; 4])>,
}

impl Clone for Tile {
    fn clone(&self) -> Self {
        let (dp, st, kx) = (OnceLock::new(), OnceLock::new(), OnceLock::new());
        if let Some(d) = self.dp.get() {
            let _ = dp.set(d.iter().map(|a| AtomicU64::new(a.load(Relaxed))).collect());
        }
        if let Some(d) = self.st.get() {
            let _ = st.set(d.iter().map(|a| AtomicU32::new(a.load(Relaxed))).collect());
        }
        if let Some(d) = self.kx.get() {
            let _ = kx.set(d.iter().map(|a| AtomicU64::new(a.load(Relaxed))).collect());
        }
        Self { dp, st, kx, swept: self.swept.clone() }
    }
}

impl Tile {
    fn at(&self, k: usize) -> f64 {
        self.dp.get().map_or(0.0, |d| f64::from_bits(d[k].load(Relaxed)))
    }
    /// δ_p and its stamp.
    fn at_st(&self, k: usize) -> (f64, u32) {
        match self.dp.get() {
            Some(d) => (f64::from_bits(d[k].load(Relaxed)), self.st.get().map_or(0, |s| s[k].load(Relaxed))),
            None => (0.0, 0),
        }
    }
    /// The Kelvin strain and the stamp of its write ((0, 0) if never).
    fn at_kx(&self, k: usize) -> (u32, f32) {
        self.kx.get().map_or((0, 0.0), |d| {
            let b = d[k].load(Relaxed);
            ((b >> 32) as u32, f32::from_bits(b as u32))
        })
    }
    /// Write column k's Kelvin strain x ≥ 0 at stamp s, from any thread.
    fn write_x(&self, k: usize, x: f32, s: u32) {
        let d = self.kx.get_or_init(|| std::iter::repeat_with(|| AtomicU64::new(0)).take((TILE * TILE) as usize).collect());
        d[k].fetch_max(((s as u64) << 32) | x.max(0.0).to_bits() as u64, Relaxed);
    }
    fn cells(&self) -> &[AtomicU64] {
        self.dp.get_or_init(|| std::iter::repeat_with(|| AtomicU64::new(0)).take((TILE * TILE) as usize).collect())
    }
    fn stamps(&self) -> &[AtomicU32] {
        self.st.get_or_init(|| std::iter::repeat_with(|| AtomicU32::new(0)).take((TILE * TILE) as usize).collect())
    }
    /// δ_p ← max(δ_p, v) for column k (a no-op for v ≤ 0), from any
    /// thread, stamped `s` where v sets it (the later stamp on a tie).
    /// Concurrent raises carry one step's stamp, so the result does not
    /// depend on their order.
    fn raise(&self, k: usize, v: f64, s: u32) {
        if v > 0.0 {
            let (b, c) = (v.to_bits(), &self.cells()[k]);
            // δ_p only grows, so a value below it now stays below: skip the
            // locked read-modify-write (most columns in contact do not raise).
            if b < c.load(Relaxed) {
                return;
            }
            let prev = c.fetch_max(b, Relaxed);
            if b > prev {
                self.stamps()[k].store(s, Relaxed);
            } else if b == prev {
                self.stamps()[k].fetch_max(s, Relaxed);
            }
        }
    }
    /// [`Tile::raise`] by a plain load and store, for a caller that is the
    /// tile's only writer and reader meanwhile (settle, one task per tile):
    /// no locked read-modify-write.
    fn raise_owned(&self, k: usize, v: f64, s: u32) {
        if v > 0.0 {
            let (c, t) = (&self.cells()[k], &self.stamps()[k]);
            let (b, cur) = (v.to_bits(), c.load(Relaxed));
            if b > cur {
                c.store(b, Relaxed);
                t.store(s, Relaxed);
            } else if b == cur && s > t.load(Relaxed) {
                t.store(s, Relaxed);
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Columns {
    cell: f64,
    tiles: TileMap,
    /// This step's outline hull vertices (step time, points, largest reach).
    kept: (f64, Vec<[f64; 2]>, f64),
    /// The previous step's (points, largest reach).
    prev: (Vec<[f64; 2]>, f64),
    /// Tiles that may hold patches not yet written (a superset: forgotten
    /// tiles are dropped at the next settle).
    pend: Vec<(i64, i64)>,
    /// This step's regions where bodies will stand next, and the largest
    /// margin, for [`Self::finish`].
    ahead: (Vec<Vec<[f64; 2]>>, f64),
    /// Every patch a tile's `swept` lists, with its plan bounds
    /// (`patch_bounds`), so that a read skips one in four compares, and
    /// its step stamp; and the length past which [`Self::compact`] drops
    /// those no tile lists.
    arena: Vec<(Patch, [f64; 4], u32)>,
    compact_at: usize,
    /// The stamp of the step being imprinted ([`Self::set_time`]), and the
    /// commit times of the last [`STAMP_RING`] steps by stamp.
    step: u32,
    times: Vec<f64>,
    /// Columns the origin has moved in all ([`Self::shift`]): column (i, j)
    /// is column (i, j) + this of the unmoved grid, for anything laid out
    /// on the grid itself (the coarse blocks' lattice).
    moved: (i64, i64),
}

/// The greatest f32 not above `v`, and the least not below it.
fn down32(v: f64) -> f32 {
    let f = v as f32;
    if f as f64 > v { f.next_down() } else { f }
}
fn up32(v: f64) -> f32 {
    let f = v as f32;
    if (f as f64) < v { f.next_up() } else { f }
}

fn split(i: i64) -> (i64, usize) {
    (i.div_euclid(TILE), i.rem_euclid(TILE) as usize)
}

/// The tile holding column (i, j) (for [`Columns::raise_lists`]).
pub fn tile_of(i: i64, j: i64) -> (i64, i64) {
    (split(i).0, split(j).0)
}

impl Columns {
    pub fn new(cell: f64) -> Self {
        Self { cell, tiles: TileMap::default(), kept: (f64::NAN, Vec::new(), 0.0), prev: (Vec::new(), 0.0), pend: Vec::new(), ahead: (Vec::new(), 0.0), arena: Vec::new(), compact_at: COMPACT_MIN, step: 0, times: vec![f64::NEG_INFINITY; STAMP_RING as usize], moved: (0, 0) }
    }
    /// Columns the origin has moved in all, in i and j.
    pub fn moved(&self) -> (i64, i64) {
        self.moved
    }
    /// Start imprinting the step committed at time `t`: the raises and
    /// patches that follow carry its stamp (decision 0019). Further calls
    /// at the same `t` (another ski's imprint) keep the stamp. Raises
    /// before any call carry stamp 0, which is undated (infinitely old).
    pub fn set_time(&mut self, t: f64) {
        if self.times[(self.step % STAMP_RING) as usize] != t {
            self.step = self.step.wrapping_add(1);
            self.times[(self.step % STAMP_RING) as usize] = t;
        }
    }
    /// The stamp of the step last imprinted.
    pub fn step(&self) -> u32 {
        self.step
    }
    /// The length of the last imprinted step (s; 0 before two steps).
    pub fn last_step(&self) -> f64 {
        let t = |s: u32| self.times[(s % STAMP_RING) as usize];
        let h = t(self.step) - t(self.step.wrapping_sub(1));
        if h.is_finite() && h > 0.0 { h } else { 0.0 }
    }
    /// The Kelvin strain's decay by age in steps for forces evaluated at
    /// time `t` (decision 0022): entry d is e^(−age/τ) for a strain written
    /// d steps before the last imprinted step; 0 past e^(−16), or where the
    /// clock ran backwards.
    pub fn decay_table(&self, t: f64, pack: &crate::snow::Snowpack) -> Decay {
        let mut f = Vec::new();
        for d in 0..STAMP_RING {
            let s = self.step.wrapping_sub(d);
            let age = t - self.times[(s % STAMP_RING) as usize];
            if !(0.0..=16.0 * pack.reload_tau).contains(&age) {
                break;
            }
            f.push(crate::math::det::exp(-age / pack.reload_tau));
        }
        Decay { step: self.step, f: f.into() }
    }
    /// Reload ratios by age in steps for forces evaluated at time `t`
    /// (decision 0019): entry d is [`crate::snow::Snowpack::reload_ratio`] of
    /// a column stamped d steps before the last imprinted step. The table
    /// ends where the ratio is within e^(−16) of 1 (or at the ring); older
    /// columns read 1. It also ends where the clock ran backwards (a bench
    /// that resets `t` after settling): those columns are undated.
    pub fn reload_table(&self, t: f64, pack: &crate::snow::Snowpack) -> Reload {
        let mut ratio = Vec::new();
        if pack.reload_instant != 1.0 {
            for d in 0..STAMP_RING {
                let s = self.step.wrapping_sub(d);
                let ts = self.times[(s % STAMP_RING) as usize];
                let age = t - ts;
                if !(0.0..=16.0 * pack.reload_tau).contains(&age) {
                    break;
                }
                ratio.push(pack.reload_ratio(age));
            }
        }
        Reload { step: self.step, ratio: ratio.into(), fresh: pack.reload_instant }
    }
    pub fn cell(&self) -> f64 {
        self.cell
    }
    /// This grid on `other`'s clock: its step stamp, commit times and moves
    /// (in this grid's columns), so that stamps compare across the grids of
    /// a world's cell bands (decision 0030).
    pub fn clocked_like(mut self, other: &Columns) -> Self {
        let r = (self.cell / other.cell).round() as i64;
        assert!(r >= 1 && other.moved.0 % r == 0 && other.moved.1 % r == 0, "a band grid is the world grid's cell times a power of two, on whole tiles");
        self.step = other.step;
        self.times = other.times.clone();
        self.moved = (other.moved.0 / r, other.moved.1 / r);
        self
    }
    /// Tiles that may hold patches not yet written (a superset, with
    /// repeats possible).
    pub fn pending_tiles(&self) -> &[(i64, i64)] {
        &self.pend
    }
    /// Carry the memory `src` (another band's grid on this grid's clock,
    /// decision 0030) holds over the plan box `bx` = [x₀, x₁, y₀, y₁] into
    /// this grid. Each column here takes it by a raise (δ_p only grows) and
    /// the Kelvin strain by the newer stamp:
    /// - from a finer grid, its columns in the cell: their mean, or with
    ///   `max` the deepest's (judgment call, 0030). δ_p takes the newest
    ///   stamp among them; the strain is each one's decayed to this step
    ///   (time constant `tau`), stamped with it, and no less than this
    ///   column's own, decayed;
    /// - from a coarser grid, the column over it, copied (δ_p, its stamp,
    ///   the strain and its stamp).
    ///
    /// `src` is read through its pending patches (`mem`). Returns the
    /// columns written here.
    pub fn carry(&mut self, src: &Columns, bx: [f64; 4], max: bool, tau: f64, mem: PatchMemory) -> usize {
        assert!(src.step == self.step && src.times == self.times, "band grids share one clock (Columns::clocked_like)");
        let ((i0, i1), (j0, j1)) = (self.range(bx[0], bx[1]), self.range(bx[2], bx[3]));
        if i0 > i1 || j0 > j1 {
            return 0;
        }
        for tj in split(j0).0..=split(j1).0 {
            for ti in split(i0).0..=split(i1).0 {
                self.tiles.entry((ti, tj)).or_default();
            }
        }
        let (step, now) = (self.step, self.times[(self.step % STAMP_RING) as usize]);
        // A strain stamped `ks`, decayed to this step: 0 where it was never
        // written, or past 16 τ or the ring.
        let decay = |ks: u32, x: f32| -> f64 {
            let d = step.wrapping_sub(ks);
            let age = now - self.times[(ks % STAMP_RING) as usize];
            if x <= 0.0 || d >= STAMP_RING || !(0.0..=16.0 * tau).contains(&age) { 0.0 } else { x as f64 * crate::math::det::exp(-age / tau) }
        };
        let mut reader = src.reader_with(mem);
        let fine = src.cell < self.cell;
        let q = if fine { (self.cell / src.cell).round() as i64 } else { (src.cell / self.cell).round() as i64 };
        let mut n = 0;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let ((ti, ii), (tj, jj)) = (split(i), split(j));
                let tile = &self.tiles[&(ti, tj)];
                let k = jj * TILE as usize + ii;
                if fine {
                    let (mut sum, mut top, mut st, mut xs, mut xtop) = (0.0, 0.0, 0u32, 0.0, 0.0f64);
                    for b in 0..q {
                        for a in 0..q {
                            let (v, vs, ks, x) = reader.get_kx(i * q + a, j * q + b);
                            let xd = decay(ks, x);
                            sum += v;
                            xs += xd;
                            if !max && v > 0.0 && step.wrapping_sub(vs) < step.wrapping_sub(st) {
                                st = vs;
                            }
                            if v > top {
                                top = v;
                                if max {
                                    st = vs;
                                }
                            }
                            xtop = xtop.max(xd);
                        }
                    }
                    let nq = (q * q) as f64;
                    let (v, x) = if max { (top, xtop) } else { (sum / nq, xs / nq) };
                    let (own_ks, own_x) = tile.at_kx(k);
                    let x = x.max(decay(own_ks, own_x));
                    if v > 0.0 || x > 0.0 {
                        tile.raise_owned(k, v, st);
                        if x > 0.0 {
                            tile.write_x(k, x as f32, step);
                        }
                        n += 1;
                    }
                } else {
                    let (v, vs, ks, x) = reader.get_kx(i.div_euclid(q), j.div_euclid(q));
                    if v > 0.0 || x > 0.0 {
                        tile.raise_owned(k, v, vs);
                        if x > 0.0 {
                            tile.write_x(k, x, ks);
                        }
                        n += 1;
                    }
                }
            }
        }
        n
    }
    /// Columns per tile side.
    pub fn tile_columns() -> i64 {
        TILE
    }
    /// The field in coordinates moved by −`s.d`, whose plan part is
    /// `s.tiles` whole tiles: tiles keep their columns under new keys.
    pub fn shift(&mut self, s: &crate::system::Shift) {
        let (d, (ti, tj)) = (s.d, s.tiles);
        debug_assert_eq!(s.cols, (ti * TILE, tj * TILE));
        self.moved = (self.moved.0 + s.cols.0, self.moved.1 + s.cols.1);
        let old = std::mem::take(&mut self.tiles);
        self.tiles.reserve(old.len());
        for (patch, b, _) in self.arena.iter_mut() {
            for c in patch.iter_mut() {
                *c = [c[0] - d.x, c[1] - d.y, c[2] - d.z];
            }
            *b = [b[0] - d.x, b[1] - d.x, b[2] - d.y, b[3] - d.y];
        }
        for ((p, q), mut t) in old {
            for (k, c) in t.swept.iter_mut() {
                let b = &self.arena[*k as usize].1;
                *c = [down32(b[0]), up32(b[1]), down32(b[2]), up32(b[3])];
            }
            self.tiles.insert((p - ti, q - tj), t);
        }
        for h in [&mut self.kept.1, &mut self.prev.0].into_iter().chain(self.ahead.0.iter_mut()) {
            for c in h.iter_mut() {
                *c = [c[0] - d.x, c[1] - d.y];
            }
        }
        for k in self.pend.iter_mut() {
            *k = (k.0 - ti, k.1 - tj);
        }
    }
    pub fn clear(&mut self) {
        self.tiles.clear();
        self.pend.clear();
        self.arena.clear();
        self.compact_at = COMPACT_MIN;
    }
    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }
    /// Columns that hold a plastic sinkage (patches not yet written
    /// excluded).
    pub fn disturbed(&self) -> usize {
        self.tiles.values().map(|t| t.dp.get().map_or(0, |d| d.iter().filter(|v| f64::from_bits(v.load(Relaxed)) > 0.0).count())).sum()
    }
    /// Patches recorded and not yet written (one per tile they overlap).
    pub fn unsettled(&self) -> usize {
        self.tiles.values().map(|t| t.swept.len()).sum()
    }
    /// Centre of column (i, j).
    pub fn centre(&self, i: i64, j: i64) -> (f64, f64) {
        ((i as f64 + 0.5) * self.cell, (j as f64 + 0.5) * self.cell)
    }
    /// Column index range whose centres lie in [lo, hi] (may be empty).
    pub fn range(&self, lo: f64, hi: f64) -> (i64, i64) {
        range(self.cell, lo, hi)
    }
    /// The stored δ_p (patches not yet written excluded: read through a
    /// [`Reader`] for those).
    pub fn get(&self, i: i64, j: i64) -> f64 {
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        self.tiles.get(&(ti, tj)).map_or(0.0, |t| t.at(jj * TILE as usize + ii))
    }
    /// A reader that caches the last tile (lookups along a row stay in it).
    /// Without `mem` it ignores patches not yet written.
    pub fn reader(&self) -> Reader<'_> {
        Reader { cols: self, key: (i64::MIN, i64::MIN), tile: None, mem: None, base: None, last: (0.0, 0.0) }
    }
    /// [`Self::reader_with`] that also reads old tracks' lasting memory
    /// through `base` (decision 0025).
    pub fn reader_base<'a>(&'a self, mem: PatchMemory<'a>, base: Option<OldTracks<'a>>) -> Reader<'a> {
        Reader { mem: Some(mem), base, ..self.reader() }
    }
    /// A reader that includes patches not yet written, through `mem`.
    pub fn reader_with<'a>(&'a self, mem: PatchMemory<'a>) -> Reader<'a> {
        Reader { mem: Some(mem), ..self.reader() }
    }
    /// δ_p(i, j) and the stamp of its last crush.
    pub fn get_st(&self, i: i64, j: i64) -> (f64, u32) {
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        self.tiles.get(&(ti, tj)).map_or((0.0, 0), |t| t.at_st(jj * TILE as usize + ii))
    }
    /// δ_p(i, j) ← max(δ_p, v), stamped with the current step.
    pub fn raise(&mut self, i: i64, j: i64, v: f64) {
        if v <= 0.0 {
            return;
        }
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        let s = self.step;
        self.tiles.entry((ti, tj)).or_default().raise(jj * TILE as usize + ii, v, s);
    }
    /// [`Columns::raise`] for every (i, j, v) of every list, the lists in
    /// parallel; `tiles` lists the tiles each list raises (any order,
    /// repeats allowed: [`tile_of`]). Those are made first, then each list
    /// raises its columns by an atomic max, so the result does not depend
    /// on the order.
    pub fn raise_lists(&mut self, lists: &[&RaiseList]) {
        for &k in lists.iter().flat_map(|l| &l.1) {
            self.tiles.entry(k).or_default();
        }
        let (tiles, s) = (&self.tiles, self.step);
        // In pieces of at most RAISE_PIECE entries, not one task per list:
        // a ski's busiest element raises most of its columns, and one task
        // for it would set the phase's time on any number of threads. Each
        // write is an atomic max, so the pieces' order does not matter.
        const RAISE_PIECE: usize = 4096;
        let pieces: Vec<(usize, bool, usize)> = lists
            .iter()
            .enumerate()
            .flat_map(|(l, list)| {
                let (a, b) = (list.0.len().div_ceil(RAISE_PIECE), list.2.len().div_ceil(RAISE_PIECE));
                (0..a).map(move |p| (l, false, p * RAISE_PIECE)).chain((0..b).map(move |p| (l, true, p * RAISE_PIECE)))
            })
            .collect();
        crate::world::par_map(pieces.len(), |p| {
            let (l, strains, start) = pieces[p];
            let mut cur: Option<((i64, i64), &Tile)> = None;
            let mut tile_at = |ti: i64, tj: i64| match cur {
                Some((k, t)) if k == (ti, tj) => t,
                _ => {
                    let t = &tiles[&(ti, tj)];
                    cur = Some(((ti, tj), t));
                    t
                }
            };
            if !strains {
                let list = &lists[l].0;
                for &(i, j, v) in &list[start..(start + RAISE_PIECE).min(list.len())] {
                    if v <= 0.0 {
                        continue;
                    }
                    let ((ti, ii), (tj, jj)) = (split(i), split(j));
                    tile_at(ti, tj).raise(jj * TILE as usize + ii, v, s);
                }
            } else {
                // The series element's strains (decision 0022): every column
                // in contact, crushed or not.
                let list = &lists[l].2;
                for &(i, j, x) in &list[start..(start + RAISE_PIECE).min(list.len())] {
                    let ((ti, ii), (tj, jj)) = (split(i), split(j));
                    tile_at(ti, tj).write_x(jj * TILE as usize + ii, x, s);
                }
            }
        });
    }
    /// Record a patch swept this step on every tile its plan bounds reach.
    pub fn sweep(&mut self, p: Patch) {
        let b = patch_bounds(&p);
        let ((i0, i1), (j0, j1)) = (self.range(b[0], b[1]), self.range(b[2], b[3]));
        if i0 > i1 || j0 > j1 {
            return;
        }
        let k = u32::try_from(self.arena.len()).expect("patch arena");
        self.arena.push((p, b, self.step));
        let b32 = [down32(b[0]), up32(b[1]), down32(b[2]), up32(b[3])];
        for tj in split(j0).0..=split(j1).0 {
            for ti in split(i0).0..=split(i1).0 {
                let t = self.tiles.entry((ti, tj)).or_default();
                if t.swept.is_empty() {
                    self.pend.push((ti, tj));
                }
                t.swept.push((k, b32));
            }
        }
    }
    /// Write into its columns each recorded patch that comes within
    /// `margin` of the convex hull of any of `regions` (where bodies will
    /// stand next). The others stay pending. Tiles are independent and
    /// processed in parallel; the result does not depend on the order (a
    /// write is a max).
    pub fn settle(&mut self, regions: &[Vec<[f64; 2]>], margin: f64, mem: PatchMemory) {
        self.settle_hulls(regions.iter().map(|r| hull(r.clone())).collect(), margin, mem);
    }
    /// [`Self::settle`] with each region a hull as [`hull`] gives it.
    fn settle_hulls(&mut self, regions: Vec<Vec<[f64; 2]>>, margin: f64, mem: PatchMemory) {
        if self.pend.is_empty() {
            // No tile lists a patch (`pend` holds every tile that does).
            self.arena.clear();
            return;
        }
        let (cell, side) = (self.cell, TILE as f64 * self.cell);
        let reach = 0.5 * std::f64::consts::SQRT_2 * side + margin;
        // Each region's hull, its bounds grown by the margin, and its edges'
        // outward normals and offsets.
        let hs: Vec<Region> = regions.into_iter().filter(|h| !h.is_empty()).map(|h| Region::new(h, margin)).collect();
        let nears: Vec<Near> = hs.iter().map(|r| Near::new(&r.h, reach)).collect();
        // Tiles that may hold a patch near a region; the rest stay pending.
        // The regions' joint bounds first: most pending tiles lie in the
        // tracks behind, outside them. In parallel chunks, joined in order.
        let d = side * 0.5 + margin;
        let ub = hs.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |u, r| [u[0].min(r.b[0] - d), u[1].max(r.b[1] + d), u[2].min(r.b[2] - d), u[3].max(r.b[3] + d)]);
        let pend = std::mem::take(&mut self.pend);
        let (tiles, arena) = (&self.tiles, &self.arena);
        const CHUNK: usize = 128;
        let parts = crate::world::par_map(pend.len().div_ceil(CHUNK), |k| {
            let (mut work, mut rest) = (Vec::new(), Vec::new());
            for &key in &pend[k * CHUNK..((k + 1) * CHUNK).min(pend.len())] {
                let Some(tile) = tiles.get(&key) else { continue };
                if tile.swept.is_empty() {
                    continue;
                }
                let c = [(key.0 as f64 + 0.5) * side, (key.1 as f64 + 0.5) * side];
                let near = !(c[0] < ub[0] || c[0] > ub[1] || c[1] < ub[2] || c[1] > ub[3])
                    && hs.iter().zip(&nears).any(|(r, near)| c[0] >= r.b[0] - d && c[0] <= r.b[1] + d && c[1] >= r.b[2] - d && c[1] <= r.b[3] + d && near.within(c));
                if near { work.push(key) } else { rest.push(key) }
            }
            (work, rest)
        });
        let (mut work, mut rest) = (Vec::new(), Vec::with_capacity(pend.len()));
        for (w, r) in parts {
            work.extend(w);
            rest.extend(r);
        }
        // Per tile: write the patches near a region (a raise is safe from
        // any thread) and list those kept pending.
        let out = crate::world::par_map(work.len(), |w| {
            let (ti, tj) = work[w];
            let tile = &tiles[&(ti, tj)];
            // Over the hull of the patch's corners, which holds its plan
            // (a bilinear patch lies in its corners' hull), grown past
            // round-off, by the reader's own test (`patch_at`), so that a
            // column reads the same before and after.
            let clamp = [ti * TILE, ti * TILE + TILE - 1, tj * TILE, tj * TILE + TILE - 1];
            let mut keep = Vec::new();
            for (n, &(k, _)) in tile.swept.iter().enumerate() {
                let (p, b, ps) = &arena[k as usize];
                let corners = p.map(|q| [q[0], q[1]]);
                // Only a patch that comes within the margin of a region
                // (bounds first); the rest stays pending (the reader
                // evaluates it).
                let pb = bounds(&corners);
                let mut ph = None;
                let close = hs.iter().any(|r| pb[0] <= r.b[1] && pb[1] >= r.b[0] && pb[2] <= r.b[3] && pb[3] >= r.b[2] && r.near(ph.get_or_insert_with(|| Region::new(hull(corners.to_vec()), margin)), margin));
                if !close {
                    keep.push(n);
                    continue;
                }
                let tol = 1e-6 * cell + corners.iter().fold(0.0_f64, |m, q| m.max(q[0].abs()).max(q[1].abs())) * 1e-12;
                // The patch's plan map once; the bounds test as the
                // reader's (`patch_in`), so a column reads the same.
                let inv = patch_bilinear(p);
                hull_cells_tol(&corners, cell, Some(clamp), tol, |i, j| {
                    let (x, y) = ((i as f64 + 0.5) * cell, (j as f64 + 0.5) * cell);
                    if x < b[0] || x > b[1] || y < b[2] || y > b[3] {
                        return;
                    }
                    if let Some(v) = patch_inv(p, &inv, x, y, mem) {
                        tile.raise_owned(split(j).1 * TILE as usize + split(i).1, v, *ps);
                    }
                });
            }
            keep
        });
        for (key, keep) in work.into_iter().zip(out) {
            let tile = self.tiles.get_mut(&key).expect("tile");
            if keep.len() < tile.swept.len() {
                // In place (keep is increasing), so the tile keeps the
                // allocation for the next step's patches.
                let (mut n, mut k) = (0, 0);
                tile.swept.retain(|_| {
                    let r = keep.get(k) == Some(&n);
                    k += r as usize;
                    n += 1;
                    r
                });
            }
            if !tile.swept.is_empty() {
                rest.push(key);
            }
        }
        self.pend = rest;
        if self.arena.len() > self.compact_at {
            self.compact();
        }
    }
    /// Drop the arena's patches no tile lists, keeping the others' order
    /// (so each tile lists the same patches in the same order), and set the
    /// next compaction at twice what is kept.
    fn compact(&mut self) {
        let mut map = vec![u32::MAX; self.arena.len()];
        let mut kept = Vec::new();
        for t in self.tiles.values() {
            for &(k, _) in &t.swept {
                map[k as usize] = 0;
            }
        }
        for (k, m) in map.iter_mut().enumerate() {
            if *m == 0 {
                *m = kept.len() as u32;
                kept.push(self.arena[k]);
            }
        }
        for t in self.tiles.values_mut() {
            for (k, _) in t.swept.iter_mut() {
                *k = map[*k as usize];
            }
        }
        self.arena = kept;
        self.compact_at = (2 * self.arena.len()).max(COMPACT_MIN);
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
    /// Register regions where a body will stand next, each a convex hull
    /// as [`hull`] gives it, with the margin within which a patch is
    /// written into its columns at [`Self::finish`].
    pub fn ahead(&mut self, regions: &[Vec<[f64; 2]>], margin: f64) {
        self.ahead.0.extend(regions.iter().cloned());
        self.ahead.1 = self.ahead.1.max(margin);
    }
    /// After every body's marks for the step: [`Self::forget`], then
    /// [`Self::settle`] near every registered region, once for all bodies
    /// (a write is a max and a pending patch reads as written, so one
    /// pass serves them all).
    pub fn finish(&mut self, mem: PatchMemory) {
        use crate::stats::{self, phase};
        let t0 = stats::mark();
        self.forget();
        phase(stats::FORGET, t0);
        let t0 = stats::mark();
        let (regions, margin) = std::mem::take(&mut self.ahead);
        self.settle_hulls(regions, margin, mem);
        phase(stats::SETTLE, t0);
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
        let near = Near::new(&h, reach);
        // Tested in parallel chunks; the few beyond are removed.
        const CHUNK: usize = 256;
        let keys: Vec<(i64, i64)> = self.tiles.keys().copied().collect();
        let gone = crate::world::par_map(keys.len().div_ceil(CHUNK), |c| {
            keys[c * CHUNK..((c + 1) * CHUNK).min(keys.len())].iter().copied().filter(|&(ti, tj)| !near.within([(ti as f64 + 0.5) * side, (tj as f64 + 0.5) * side])).collect::<Vec<_>>()
        });
        for k in gone.iter().flatten() {
            self.tiles.remove(k);
        }
    }
}

pub struct Reader<'a> {
    cols: &'a Columns,
    key: (i64, i64),
    tile: Option<&'a Tile>,
    mem: Option<PatchMemory<'a>>,
    /// The memory old tracks left at a column's centre (decision 0025),
    /// lasting: a read takes the larger of it and the column's own, as
    /// stamped long ago (aged).
    base: Option<OldTracks<'a>>,
    /// The last pressed depth read and the memory it leaves: within a
    /// track of even depth every column presses alike, so the sweep law
    /// runs once.
    last: (f64, f64),
}

/// Old tracks (decision 0025): the depth they pressed the snow to at a
/// column's centre (x, y), and the memory a sweep to depth b leaves.
#[derive(Clone, Copy)]
pub struct OldTracks<'a> {
    pub pressed: &'a (dyn Fn(f64, f64) -> f64 + Sync),
    pub memory: &'a (dyn Fn(f64) -> f64 + Sync),
}

/// Column index range whose centres lie in [lo, hi] (may be empty).
fn range(cell: f64, lo: f64, hi: f64) -> (i64, i64) {
    index_range(lo / cell - 0.5, hi / cell - 0.5)
}

/// [`range`] given 1/cell: no division, for a raster's rows. It may differ
/// from [`range`] only for a centre within roundoff of `lo` or `hi`.
pub fn range_inv(inv_cell: f64, lo: f64, hi: f64) -> (i64, i64) {
    index_range(lo * inv_cell - 0.5, hi * inv_cell - 0.5)
}

/// (⌈a⌉, ⌊b⌋).
#[inline]
fn index_range(a: f64, b: f64) -> (i64, i64) {
    // ⌈·⌉, ⌊·⌋ by truncation (no libm call without SSE4.1); exact
    // below 2⁵³, saturating beyond as `f64::ceil() as i64` does.
    let (ta, tb) = (a as i64, b as i64);
    (if (ta as f64) < a { ta.saturating_add(1) } else { ta }, if (tb as f64) > b { tb.saturating_sub(1) } else { tb })
}

/// The columns whose centres lie in the convex hull of `pts`, scanned in
/// lines across the hull's shorter extent, within `clamp` (i₀, i₁, j₀, j₁)
/// if given.
pub fn hull_cells(pts: &[[f64; 2]], cell: f64, clamp: Option<[i64; 4]>, f: impl FnMut(i64, i64)) {
    hull_cells_tol(pts, cell, clamp, 0.0, f);
}

/// [`hull_cells`] with the hull grown by `tol` (m) in each axis' span, so
/// that a centre on its boundary is kept despite round-off.
pub fn hull_cells_tol(pts: &[[f64; 2]], cell: f64, clamp: Option<[i64; 4]>, tol: f64, mut f: impl FnMut(i64, i64)) {
    hull_spans(pts, cell, clamp, tol, |o, line, s0, s1| {
        for s in s0..=s1 {
            if o == 0 { f(line, s) } else { f(s, line) }
        }
    });
}

/// [`hull_cells_tol`]'s cells as spans, in its order: `f(o, line, s0, s1)`
/// for each line, with the cells (line, s) for o = 0 and (s, line) for
/// o = 1, s from s0 to s1.
pub fn hull_spans(pts: &[[f64; 2]], cell: f64, clamp: Option<[i64; 4]>, tol: f64, mut f: impl FnMut(usize, i64, i64, i64)) {
    let b = bounds(pts);
    let lo = |a: usize| b[2 * a];
    let hi = |a: usize| b[2 * a + 1];
    let o = if hi(0) - lo(0) <= hi(1) - lo(1) { 0 } else { 1 };
    let w_ = 1 - o;
    let cl = clamp.unwrap_or([i64::MIN, i64::MAX, i64::MIN, i64::MAX]);
    let (lmin, lmax, smin, smax) = if o == 0 { (cl[0], cl[1], cl[2], cl[3]) } else { (cl[2], cl[3], cl[0], cl[1]) };
    let (r0, r1) = range(cell, lo(o) - tol, hi(o) + tol);
    for line in r0.max(lmin)..=r1.min(lmax) {
        // A line just outside the hull (within `tol`) takes the span at its
        // extreme.
        let w = ((line as f64 + 0.5) * cell).clamp(lo(o), hi(o));
        let (mut vlo, mut vhi) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in 0..pts.len() {
            for q in p + 1..pts.len() {
                let (a, b) = (pts[p], pts[q]);
                let (da, db) = (a[o] - w, b[o] - w);
                if da * db > 0.0 {
                    continue;
                }
                if da == db {
                    vlo = vlo.min(a[w_].min(b[w_]));
                    vhi = vhi.max(a[w_].max(b[w_]));
                } else {
                    let v = a[w_] + (b[w_] - a[w_]) * da / (da - db);
                    vlo = vlo.min(v);
                    vhi = vhi.max(v);
                }
            }
        }
        if vlo > vhi {
            continue;
        }
        let (s0, s1) = range(cell, vlo - tol, vhi + tol);
        let (s0, s1) = (s0.max(smin), s1.min(smax));
        if s0 <= s1 {
            f(o, line, s0, s1);
        }
    }
}

/// What patch `p` leaves in the column centred at (x, y), if it lies under
/// it.
pub fn patch_at(p: &Patch, x: f64, y: f64, mem: PatchMemory) -> Option<f64> {
    patch_in(p, &patch_bounds(p), x, y, mem)
}

/// A patch's plan bounds [x lo, x hi, y lo, y hi] over its corners.
fn patch_bounds(p: &Patch) -> [f64; 4] {
    let (xlo, xhi) = (p.iter().fold(f64::INFINITY, |m, q| m.min(q[0])), p.iter().fold(f64::NEG_INFINITY, |m, q| m.max(q[0])));
    let (ylo, yhi) = (p.iter().fold(f64::INFINITY, |m, q| m.min(q[1])), p.iter().fold(f64::NEG_INFINITY, |m, q| m.max(q[1])));
    [xlo, xhi, ylo, yhi]
}

/// [`patch_at`] with the patch's bounds `b` given.
#[inline]
fn patch_in(p: &Patch, b: &[f64; 4], x: f64, y: f64, mem: PatchMemory) -> Option<f64> {
    if x < b[0] || x > b[1] || y < b[2] || y > b[3] {
        return None;
    }
    patch_inv(p, &patch_bilinear(p), x, y, mem)
}

/// The plan map of patch `p`, for [`patch_inv`].
#[inline]
fn patch_bilinear(p: &Patch) -> Bilinear {
    let pl = |q: [f64; 3]| [q[0], q[1]];
    Bilinear::new(pl(p[0]), pl(p[1]), pl(p[2]), pl(p[3]))
}

/// [`patch_in`] past its bounds test, with the plan map `inv` of `p`.
#[inline]
fn patch_inv(p: &Patch, inv: &Bilinear, x: f64, y: f64, mem: PatchMemory) -> Option<f64> {
    let (s, t) = inv.invert(x, y)?;
    let z = (1.0 - s) * (1.0 - t) * p[0][2] + s * (1.0 - t) * p[1][2] + (1.0 - s) * t * p[2][2] + s * t * p[3][2];
    Some(mem(x, y, z))
}

/// Invert the bilinear plan map of a patch with corners (σ, τ) = (0,0) a,
/// (1,0) b, (0,1) c, (1,1) d at plan point (x, y), in coordinates relative
/// to a (a difference of nearby coordinates is exact: the roundoff then
/// scales with the patch, not with its distance from the origin). With
/// b, c, w = d − b − c relative to a and q the point, q = σb + τ(c + σw)
/// gives, crossed with c + σw, (b×w)σ² + (b×c − q×w)σ − q×c = 0: σ is
/// its root continuous with the parallelogram's (b×w → 0), in the stable
/// form 2C/(−B ∓ √(B² − 4AC)), else the other, and τ follows by projection
/// on c + σw. Closed form: no iteration count to vary with the patch.
/// `None` unless (σ, τ) maps to the point (within 10⁻¹⁰ m) inside the unit
/// square.
pub fn invert_bilinear(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2], x: f64, y: f64) -> Option<(f64, f64)> {
    Bilinear::new(a, b, c, d).invert(x, y)
}

/// [`invert_bilinear`] with the point-independent part done once, for
/// many points of one patch: the same operations in the same order, so
/// the same result bit for bit.
#[derive(Clone, Copy, Debug)]
pub struct Bilinear {
    a: [f64; 2],
    b: [f64; 2],
    c: [f64; 2],
    w: [f64; 2],
    ka: f64,
    bc: f64,
}

impl Bilinear {
    #[inline]
    pub fn new(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> Self {
        let (b, c, d) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]], [d[0] - a[0], d[1] - a[1]]);
        let w = [d[0] - b[0] - c[0], d[1] - b[1] - c[1]];
        Self { a, b, c, w, ka: cross2(b, w), bc: cross2(b, c) }
    }
    #[inline]
    pub fn invert(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        let Self { a, b, c, w, ka, bc } = *self;
        let q = [x - a[0], y - a[1]];
        let (kb, kc) = (bc - cross2(q, w), -cross2(q, c));
        let disc = kb * kb - 4.0 * ka * kc;
        if disc < 0.0 {
            return None;
        }
        let den = kb + if kb < 0.0 { -disc.sqrt() } else { disc.sqrt() };
        let eps = 1e-12;
        let solve = |s: f64| {
            let e = [c[0] + s * w[0], c[1] + s * w[1]];
            let ee = e[0] * e[0] + e[1] * e[1];
            if ee <= 0.0 {
                return None;
            }
            let r = [q[0] - s * b[0], q[1] - s * b[1]];
            let t = (r[0] * e[0] + r[1] * e[1]) / ee;
            let (rx, ry) = (r[0] - t * e[0], r[1] - t * e[1]);
            // To the point within 10⁻¹⁰ m.
            let on = rx * rx + ry * ry <= 1e-20;
            (on && s >= -eps && s <= 1.0 + eps && t >= -eps && t <= 1.0 + eps).then_some((s.clamp(0.0, 1.0), t.clamp(0.0, 1.0)))
        };
        let first = if den != 0.0 { solve(-2.0 * kc / den) } else { None };
        first.or_else(|| if ka != 0.0 { solve(-den / (2.0 * ka)) } else { None })
    }
}

#[inline]
fn cross2(u: [f64; 2], v: [f64; 2]) -> f64 {
    u[0] * v[1] - u[1] * v[0]
}

/// Convex hull, counter-clockwise, without collinear points (Andrew's
/// monotone chain).
pub fn hull(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    let mut h = Vec::new();
    hull_into(&mut p, &mut h);
    h
}

/// [`hull`] of `p` (sorted and deduplicated in place) into `h`.
pub fn hull_into(p: &mut Vec<[f64; 2]>, h: &mut Vec<[f64; 2]>) {
    h.clear();
    // Unstable: points equal under total_cmp are the same bits.
    p.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        h.extend_from_slice(p);
        return;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    h.reserve(2 * p.len());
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
}

/// How far `q` lies outside the convex hull `h` (≤ 0 inside). For three or
/// more vertices, the largest signed distance past an edge line, which
/// never exceeds the true distance.
/// Whether convex hulls `a` and `b` (counter-clockwise, as [`hull`] gives
/// them) may lie within `margin` of each other: no edge normal of either
/// (nor, for a segment, its direction) separates them by more. Errs toward
/// true near corners.
fn near(a: &[[f64; 2]], b: &[[f64; 2]], margin: f64) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    if a.len() == 1 && b.len() == 1 {
        let (dx, dy) = (a[0][0] - b[0][0], a[0][1] - b[0][1]);
        return dx * dx + dy * dy <= margin * margin;
    }
    let separated = |ax: [f64; 2]| {
        let proj = |h: &[[f64; 2]]| h.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), q| {
            let d = q[0] * ax[0] + q[1] * ax[1];
            (lo.min(d), hi.max(d))
        });
        let ((alo, ahi), (blo, bhi)) = (proj(a), proj(b));
        ahi + margin < blo || bhi + margin < alo
    };
    for h in [a, b] {
        let n = h.len();
        if n < 2 {
            continue;
        }
        for k in 0..n {
            let (p, q) = (h[k], h[(k + 1) % n]);
            let (ex, ey) = (q[0] - p[0], q[1] - p[1]);
            let l = (ex * ex + ey * ey).sqrt();
            if l == 0.0 {
                continue;
            }
            if separated([ey / l, -ex / l]) || (n == 2 && separated([ex / l, ey / l])) {
                return false;
            }
        }
    }
    true
}

/// A convex hull with its bounds grown by a margin and, from three
/// vertices, its edges' unit outward normals and offsets (n·q ≤ offset
/// inside), for repeated proximity tests.
struct Region {
    h: Vec<[f64; 2]>,
    b: [f64; 4],
    n: Vec<[f64; 3]>,
}

impl Region {
    fn new(h: Vec<[f64; 2]>, margin: f64) -> Self {
        let b = bounds(&h);
        let k = h.len();
        let n = if k >= 3 {
            (0..k)
                .filter_map(|i| {
                    let (a, c) = (h[i], h[(i + 1) % k]);
                    let (ex, ey) = (c[0] - a[0], c[1] - a[1]);
                    let l = (ex * ex + ey * ey).sqrt();
                    (l > 0.0).then(|| {
                        let (nx, ny) = (ey / l, -ex / l);
                        [nx, ny, nx * a[0] + ny * a[1]]
                    })
                })
                .collect()
        } else {
            Vec::new()
        };
        Self { b: [b[0] - margin, b[1] + margin, b[2] - margin, b[3] + margin], h, n }
    }
    /// [`near`] (the same separating axes), from the normals held.
    fn near(&self, o: &Region, margin: f64) -> bool {
        if self.n.is_empty() || o.n.is_empty() {
            return near(&self.h, &o.h, margin);
        }
        // An edge of one hull whose outward side holds all of the other,
        // farther than the margin, separates them.
        let apart = |a: &Region, c: &Region| a.n.iter().any(|e| c.h.iter().all(|q| e[0] * q[0] + e[1] * q[1] > e[2] + margin));
        !apart(self, o) && !apart(o, self)
    }
}

/// `outside(h, q) <= reach`, decided from unit edge normals computed once
/// (a multiply-add per edge), and by [`outside`] itself where the two could
/// round differently: the same answer, cheaper.
struct Near<'a> {
    h: &'a [[f64; 2]],
    reach: f64,
    /// Per edge: its start and unit outward normal.
    edges: Vec<[f64; 4]>,
    /// Bound on the normals' rounding error per metre of offset.
    rel: f64,
    /// A point c and max over edge starts e of |e − c|₁: |q − e|₁ never
    /// exceeds |q − c|₁ + this, a bound on the offsets that costs no loop.
    centre: [f64; 2],
    spread: f64,
}

impl<'a> Near<'a> {
    fn new(h: &'a [[f64; 2]], reach: f64) -> Self {
        let n = h.len();
        let edges = if n >= 3 {
            (0..n)
                .map(|k| {
                    let (a, b) = (h[k], h[(k + 1) % n]);
                    let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
                    let l = (ex * ex + ey * ey).sqrt();
                    [a[0], a[1], ey / l, -ex / l]
                })
                .collect()
        } else {
            Vec::new()
        };
        let centre = if n > 0 { [h.iter().map(|p| p[0]).sum::<f64>() / n as f64, h.iter().map(|p| p[1]).sum::<f64>() / n as f64] } else { [0.0, 0.0] };
        let spread = h.iter().fold(0.0_f64, |m, p| m.max((p[0] - centre[0]).abs() + (p[1] - centre[1]).abs()));
        Self { h, reach, edges, rel: 1e-12, centre, spread }
    }
    fn within(&self, q: [f64; 2]) -> bool {
        if self.edges.is_empty() {
            return outside(self.h, q) <= self.reach;
        }
        // Each edge's offset here and in `outside` differ by a few
        // roundings of |dx| + |dy| (at most |q − c|₁ + spread, with margin
        // for the rounding of that sum); well clear of the reach either way.
        let l1 = (q[0] - self.centre[0]).abs() + (q[1] - self.centre[1]).abs() + self.spread;
        let band = 1e-12 + self.rel * (l1 * (1.0 + 1e-9));
        let (lo, hi) = (self.reach - band, self.reach + band);
        // The largest offset past an edge line m: within if m < lo, not if
        // m > hi (any one edge decides), else as `outside` says.
        let mut clear = true;
        for e in &self.edges {
            let o = (q[0] - e[0]) * e[2] + (q[1] - e[1]) * e[3];
            if o > hi {
                return false;
            }
            clear &= o < lo;
        }
        clear || outside(self.h, q) <= self.reach
    }
}

/// Plan bounds [x₀, x₁, y₀, y₁] of `pts`.
fn bounds(pts: &[[f64; 2]]) -> [f64; 4] {
    pts.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, q| [b[0].min(q[0]), b[1].max(q[0]), b[2].min(q[1]), b[3].max(q[1])])
}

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
        self.get_st(i, j).0
    }
    /// [`Self::get_st`] with the column's Kelvin strain and its stamp
    /// (decision 0022): (δ_p, stamp of δ_p, stamp of x, x).
    #[inline]
    pub fn get_kx(&mut self, i: i64, j: i64) -> (f64, u32, u32, f32) {
        let (v, st) = self.get_st(i, j);
        let (_, ii) = split(i);
        let (_, jj) = split(j);
        let (ks, x) = self.tile.map_or((0, 0.0), |t| t.at_kx(jj * TILE as usize + ii));
        (v, st, ks, x)
    }
    /// δ_p(i, j) with the stamp of the source that sets it (its own column
    /// or a pending patch; the later stamp on a tie, as a write would).
    #[inline]
    pub fn get_st(&mut self, i: i64, j: i64) -> (f64, u32) {
        let own = self.own_st(i, j);
        match self.base {
            None => own,
            Some(b) => self.based(i, j, own, b),
        }
    }
    #[inline]
    fn own_st(&mut self, i: i64, j: i64) -> (f64, u32) {
        let ((ti, ii), (tj, jj)) = (split(i), split(j));
        if (ti, tj) != self.key {
            self.enter(ti, tj);
        }
        let Some(t) = self.tile else { return (0.0, 0) };
        let (v, st) = t.at_st(jj * TILE as usize + ii);
        match (t.swept.is_empty(), self.mem) {
            (false, Some(mem)) => self.patched(t, i, j, (v, st), mem),
            _ => (v, st),
        }
    }
    /// The larger of a column's own memory and the old tracks' at its
    /// centre, the latter stamped a ring before the newest step: older than
    /// any table, so its reload is aged and its Kelvin strain relaxed.
    #[inline(never)]
    fn based(&mut self, i: i64, j: i64, (v, st): (f64, u32), base: OldTracks) -> (f64, u32) {
        let (x, y) = self.cols.centre(i, j);
        let b = (base.pressed)(x, y);
        if b <= 0.0 {
            return (v, st);
        }
        if b.to_bits() != self.last.0.to_bits() {
            self.last = (b, (base.memory)(b));
        }
        let w = self.last.1;
        if w > v { (w, self.cols.step.wrapping_sub(STAMP_RING + 1)) } else { (v, st) }
    }
    /// Tile (ti, tj) as the current one: out of line, as reads move to
    /// another tile once in TILE columns along a row at most.
    #[inline(never)]
    fn enter(&mut self, ti: i64, tj: i64) {
        self.key = (ti, tj);
        self.tile = self.cols.tiles.get(&(ti, tj));
    }
    /// [`Self::get_st`] through the tile's pending patches: kept out of
    /// line, so that the common read (no patch pending) inlines.
    #[inline(never)]
    fn patched(&self, t: &Tile, i: i64, j: i64, (mut v, mut st): (f64, u32), mem: PatchMemory) -> (f64, u32) {
        let (x, y) = self.cols.centre(i, j);
        // Rounding x and y to f32 keeps them within bounds rounded
        // outward that hold them.
        let (x32, y32) = (x as f32, y as f32);
        for &(k, c) in &t.swept {
            if x32 < c[0] || x32 > c[1] || y32 < c[2] || y32 > c[3] {
                continue;
            }
            let (p, b, ps) = &self.cols.arena[k as usize];
            if let Some(w) = patch_in(p, b, x, y, mem)
                && w > 0.0
                && (w > v || (w == v && *ps > st))
            {
                (v, st) = (w, *ps);
            }
        }
        (v, st)
    }
}

/// The series element's strain decay by stamp for one step's evaluation
/// ([`Columns::decay_table`]).
#[derive(Clone, Debug, Default)]
pub struct Decay {
    step: u32,
    f: std::sync::Arc<[f64]>,
}

impl Decay {
    /// e^(−age/τ) for a strain stamped `stamp` (0 past the table).
    #[inline]
    pub fn of(&self, stamp: u32) -> f64 {
        self.f.get(self.step.wrapping_sub(stamp) as usize).copied().unwrap_or(0.0)
    }
}

/// Column reload stiffness by age for one step's evaluation (decision
/// 0019, [`Columns::reload_table`]): k_e times [`Self::of`] a column's
/// stamp, or times `fresh` for a column swept this step.
#[derive(Clone, Debug, Default)]
pub struct Reload {
    step: u32,
    ratio: std::sync::Arc<[f64]>,
    /// The ratio at age 0 (the snow's `reload_instant`).
    pub fresh: f64,
}

impl Reload {
    /// The ratio for a column stamped `stamp` (1 past the table).
    #[inline]
    pub fn of(&self, stamp: u32) -> f64 {
        self.ratio.get(self.step.wrapping_sub(stamp) as usize).copied().unwrap_or(1.0)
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

    /// Carrying memory between bands (0030): fine to coarse takes the mean
    /// (or the max) of the fine columns in a cell, coarse to fine copies;
    /// a carry only raises, and the strain goes with its stamp.
    #[test]
    fn carry_between_bands() {
        let mut fine = Columns::new(0.5e-3);
        fine.set_time(0.001);
        let mut coarse = Columns::new(2e-3).clocked_like(&fine);
        // A 1 mm track (2 fine columns wide, 1 mm deep) along y at x 0–1 mm.
        for j in 0..8 {
            for i in 0..2 {
                fine.raise(i, j, 1e-3);
            }
        }
        let k = 3 * TILE as usize + 1;
        fine.tiles[&(0, 0)].write_x(k, 2e-4, fine.step);
        let mem = |_x: f64, _y: f64, _z: f64| 0.0;
        let n = coarse.carry(&fine, [0.0, 3.9e-3, 0.0, 3.9e-3], false, 0.021, &mem);
        assert_eq!(n, 2);
        assert_eq!(coarse.get(0, 0), 0.5e-3, "half of the cell's fine columns at 1 mm");
        assert_eq!(coarse.get(1, 0), 0.0);
        assert_eq!(coarse.get_st(0, 0).1, fine.step);
        let (ks, x) = coarse.tiles[&(0, 0)].at_kx(0);
        assert_eq!((ks, x), (fine.step, 2e-4f32 / 16.0), "the strain's mean, at this step");
        let mut cmax = Columns::new(2e-3).clocked_like(&fine);
        cmax.carry(&fine, [0.0, 3.9e-3, 0.0, 3.9e-3], true, 0.021, &mem);
        assert_eq!(cmax.get(0, 0), 1e-3, "the deepest fine column");
        // Coarse to fine copies, and only raises.
        let mut back = Columns::new(0.5e-3).clocked_like(&fine);
        back.raise(3, 3, 0.7e-3);
        back.carry(&coarse, [0.0, 3.9e-3, 0.0, 3.9e-3], false, 0.021, &mem);
        assert_eq!((back.get(0, 0), back.get(3, 3), back.get(3, 2), back.get(4, 0)), (0.5e-3, 0.7e-3, 0.5e-3, 0.0));
        assert_eq!(back.tiles[&(0, 0)].at_kx(2), (fine.step, 2e-4f32 / 16.0));
    }

    #[test]
    fn a_swept_patch_reads_the_same_before_and_after_it_is_written() {
        let mut c = Columns::new(1e-3);
        // A skewed patch sinking from 2 to 3 mm below z = 0, crossing a
        // tile boundary (x = 64 mm).
        let p: Patch = [[60e-3, 0.0, -2e-3], [64e-3, 1e-3, -2e-3], [61e-3, 10e-3, -3e-3], [66e-3, 11e-3, -3e-3]];
        c.sweep(p);
        let mem = |_x: f64, _y: f64, z: f64| -z;
        let cells: Vec<(i64, i64)> = (58..68).flat_map(|i| (-2..14).map(move |j| (i, j))).collect();
        let read = |c: &Columns| -> Vec<f64> {
            let mut r = c.reader_with(&mem);
            cells.iter().map(|&(i, j)| r.get(i, j)).collect()
        };
        let before = read(&c);
        assert!(before.iter().filter(|&&v| v > 0.0).count() > 20, "the patch covers columns");
        assert!(cells.iter().all(|&(i, j)| c.get(i, j) == 0.0), "nothing written yet");
        // A region far away writes nothing.
        c.settle(&[vec![[1.0, 1.0], [1.1, 1.0], [1.0, 1.1]]], 0.0, &mem);
        assert_eq!(c.unsettled(), 2);
        c.settle(&[vec![[60e-3, 0.0], [66e-3, 0.0], [66e-3, 11e-3]]], 0.0, &mem);
        assert_eq!(c.unsettled(), 0);
        assert_eq!(read(&c), before);
        assert!(cells.iter().zip(&before).all(|(&(i, j), &v)| c.get(i, j) == v), "written as read");
    }
}
