//! Snow memory: two fields stored at the nodes of a fine square grid and
//! interpolated linearly on triangles (each cell split along its
//! (i,j)–(i+1,j+1) diagonal), so both are continuous and exactly linear
//! along any straight segment between grid-line crossings, which is what the
//! contact integration needs.
//!
//! - **Removed depth r(x, y):** snow sheared off and carried away (decision
//!   0003). The column below is virgin snow whose surface is z₀ − r.
//! - **Compaction c(x, y):** plastic sinkage below that surface left by
//!   everything that has compacted it (δ_p of decision 0002, now measured
//!   from z₀ − r).
//!
//! Removal to a level below the current surface (z₀ − r − c) takes away
//! the compacted snow with it: r ← level, c ← 0. Removal above the current
//! surface changes nothing. Both fields only ever lower the surface.
//!
//! Tiles are allocated only where the snow has been compacted. The grid
//! smears features narrower than a cell; on hard snow and ice the
//! micro-groove a sharp edge cuts is below the cell size and is not retained
//! (documented limitation, docs/decisions/0002-snow-contact.md).

use crate::math::Real;
use std::collections::BTreeMap;

const TILE: i64 = 64;

#[derive(Clone, Copy)]
enum Field {
    Compaction = 0,
    Removed = 1,
}

#[derive(Clone, Debug)]
pub struct Memory {
    cell: f64,
    /// Per node: [compaction c, removed depth r].
    tiles: BTreeMap<(i64, i64), Vec<[f32; 2]>>,
}

/// A grid line: x = level (family 0), y = level (1) or x − y = level (2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridLine {
    pub family: u8,
    pub level: f64,
}

impl GridLine {
    fn coord<T: Real>(&self, x: T, y: T) -> T {
        match self.family {
            0 => x,
            1 => y,
            _ => x - y,
        }
    }
    /// Parameter where the segment (xa, ya) → (xb, yb) crosses this line,
    /// over any [`Real`] (moves with the segment).
    pub fn param<T: Real>(&self, xa: T, ya: T, xb: T, yb: T) -> T {
        let a = self.coord(xa, ya);
        let b = self.coord(xb, yb);
        (T::cst(self.level) - a) / (b - a)
    }
}

/// A breakpoint along a segment: its parameter, and the grid line it lies
/// on (`None` for the segment's ends).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Breakpoint {
    pub t: f64,
    pub line: Option<GridLine>,
}

impl Memory {
    pub fn new(cell: f64) -> Self {
        assert!(cell > 0.0);
        Self { cell, tiles: BTreeMap::new() }
    }
    pub fn cell(&self) -> f64 {
        self.cell
    }
    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }
    pub fn clear(&mut self) {
        self.tiles.clear();
    }

    fn split(i: i64) -> (i64, usize) {
        (i.div_euclid(TILE), i.rem_euclid(TILE) as usize)
    }
    fn field(&self, f: Field, i: i64, j: i64) -> f64 {
        let (ti, li) = Self::split(i);
        let (tj, lj) = Self::split(j);
        self.tiles.get(&(ti, tj)).map_or(0.0, |t| t[lj * TILE as usize + li][f as usize] as f64)
    }
    fn slot(&mut self, i: i64, j: i64) -> &mut [f32; 2] {
        let (ti, li) = Self::split(i);
        let (tj, lj) = Self::split(j);
        let t = self.tiles.entry((ti, tj)).or_insert_with(|| vec![[0.0; 2]; (TILE * TILE) as usize]);
        &mut t[lj * TILE as usize + li]
    }
    /// Compaction c at grid node (i, j).
    pub fn node(&self, i: i64, j: i64) -> f64 {
        self.field(Field::Compaction, i, j)
    }
    /// Removed depth r at grid node (i, j).
    pub fn node_removed(&self, i: i64, j: i64) -> f64 {
        self.field(Field::Removed, i, j)
    }
    /// c(i, j) ← max(c(i, j), v). Compaction never decreases (except by
    /// removal).
    pub fn raise(&mut self, i: i64, j: i64, v: f64) {
        if v <= 0.0 {
            return;
        }
        let n = self.slot(i, j);
        let v = v as f32;
        if v > n[0] {
            n[0] = v;
        }
    }
    /// Remove the snow above `level` (depth below the undisturbed surface)
    /// at node (i, j): if the level is below the current surface r + c, the
    /// node becomes virgin snow at that level (r ← level, c ← 0).
    pub fn remove_to(&mut self, i: i64, j: i64, level: f64) {
        if level <= 0.0 {
            return;
        }
        let n = self.slot(i, j);
        let level = level as f32;
        if level > n[0] + n[1] {
            *n = [0.0, level];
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
        false
    }

    fn eval_field_in<T: Real>(&self, f: Field, x: T, y: T, xr: f64, yr: f64) -> T {
        let c = self.cell;
        let (i, j) = ((xr / c).floor() as i64, (yr / c).floor() as i64);
        let fx = x / c - i as f64;
        let fy = y / c - j as f64;
        let v00 = self.field(f, i, j);
        let v11 = self.field(f, i + 1, j + 1);
        if (xr / c - i as f64) >= (yr / c - j as f64) {
            let v10 = self.field(f, i + 1, j);
            fx * (v10 - v00) + fy * (v11 - v10) + v00
        } else {
            let v01 = self.field(f, i, j + 1);
            fy * (v01 - v00) + fx * (v11 - v01) + v00
        }
    }

    /// Compaction c at a point, by linear interpolation on the triangle
    /// containing the reference point (xr, yr). The field is continuous, so
    /// the choice only matters for derivatives; pass a point strictly inside
    /// the piece (from [`Memory::breakpoints`]) being integrated so that
    /// derivatives follow that piece's plane.
    pub fn eval_in<T: Real>(&self, x: T, y: T, xr: f64, yr: f64) -> T {
        self.eval_field_in(Field::Compaction, x, y, xr, yr)
    }
    /// Removed depth r at a point (as [`Memory::eval_in`]).
    pub fn eval_removed_in<T: Real>(&self, x: T, y: T, xr: f64, yr: f64) -> T {
        self.eval_field_in(Field::Removed, x, y, xr, yr)
    }

    /// Compaction c at a point (f64).
    pub fn at(&self, x: f64, y: f64) -> f64 {
        self.eval_in(x, y, x, y)
    }
    /// Removed depth r at a point (f64).
    pub fn removed_at(&self, x: f64, y: f64) -> f64 {
        self.eval_removed_in(x, y, x, y)
    }

    /// Plane of field `f` on the triangle containing (xr, yr):
    /// value = v + gx·x + gy·y.
    fn plane(&self, f: Field, xr: f64, yr: f64) -> [f64; 3] {
        let c = self.cell;
        let (i, j) = ((xr / c).floor() as i64, (yr / c).floor() as i64);
        let v00 = self.field(f, i, j);
        let v11 = self.field(f, i + 1, j + 1);
        let (gx, gy) = if (xr / c - i as f64) >= (yr / c - j as f64) {
            let v10 = self.field(f, i + 1, j);
            ((v10 - v00) / c, (v11 - v10) / c)
        } else {
            let v01 = self.field(f, i, j + 1);
            ((v11 - v01) / c, (v01 - v00) / c)
        };
        [v00 - gx * (i as f64 * c) - gy * (j as f64 * c), gx, gy]
    }

    /// Gradient (∂c/∂x, ∂c/∂y) on the triangle containing (xr, yr).
    pub fn gradient_at(&self, xr: f64, yr: f64) -> (f64, f64) {
        let pl = self.plane(Field::Compaction, xr, yr);
        (pl[1], pl[2])
    }
    /// Gradient (∂r/∂x, ∂r/∂y) on the triangle containing (xr, yr).
    pub fn removed_gradient_at(&self, xr: f64, yr: f64) -> (f64, f64) {
        let pl = self.plane(Field::Removed, xr, yr);
        (pl[1], pl[2])
    }

    /// Breakpoints 0 = t₀ < t₁ < … < t_n = 1 splitting the segment
    /// (xa, ya) → (xb, yb) into pieces on each of which both fields are one
    /// plane:
    /// crossings of grid lines and cell diagonals, with neighbouring pieces
    /// on the same plane merged. Appends to `out` (cleared first).
    ///
    /// ∇δ_p jumps across a breakpoint, so integrals of quantities involving
    /// it change at second order as the segment moves over the grid: each
    /// interior breakpoint records the grid line it lies on, so callers can
    /// move it with the segment ([`GridLine::param`]).
    pub fn breakpoints(&self, xa: f64, ya: f64, xb: f64, yb: f64, out: &mut Vec<Breakpoint>) {
        out.clear();
        out.push(Breakpoint { t: 0.0, line: None });
        if !self.any_tile_in(xa, ya, xb, yb) {
            out.push(Breakpoint { t: 1.0, line: None });
            return;
        }
        let c = self.cell;
        let mut ts = vec![Breakpoint { t: 0.0, line: None }, Breakpoint { t: 1.0, line: None }];
        for (family, (a, b)) in [(xa, xb), (ya, yb), (xa - ya, xb - yb)].into_iter().enumerate() {
            if (b - a).abs() < 1e-15 {
                continue;
            }
            let (lo, hi) = (a.min(b), a.max(b));
            for k in (lo / c).ceil() as i64..=(hi / c).floor() as i64 {
                let level = k as f64 * c;
                let t = (level - a) / (b - a);
                if t > 1e-12 && t < 1.0 - 1e-12 {
                    ts.push(Breakpoint { t, line: Some(GridLine { family: family as u8, level }) });
                }
            }
        }
        ts.sort_by(|p, q| p.t.total_cmp(&q.t));
        // Lines through one point (a grid vertex): keep one; the field is
        // continuous so any of them locates the kink to first order.
        ts.dedup_by(|p, q| (p.t - q.t).abs() < 1e-12);
        let mut prev: Option<[[f64; 3]; 2]> = None;
        let same_plane = |q: &[f64; 3], pl: &[f64; 3]| {
            let tol = 1e-12 * (1.0 + q[0].abs());
            (q[0] - pl[0]).abs() <= tol && (q[1] - pl[1]).abs() <= 1e-9 * (1.0 + q[1].abs()) && (q[2] - pl[2]).abs() <= 1e-9 * (1.0 + q[2].abs())
        };
        for w in ts.windows(2) {
            let tm = 0.5 * (w[0].t + w[1].t);
            let (xm, ym) = (xa + (xb - xa) * tm, ya + (yb - ya) * tm);
            let pl = [self.plane(Field::Compaction, xm, ym), self.plane(Field::Removed, xm, ym)];
            if let Some(q) = prev {
                if same_plane(&q[0], &pl[0]) && same_plane(&q[1], &pl[1]) {
                    continue;
                }
                out.push(w[0]);
            }
            prev = Some(pl);
        }
        out.push(Breakpoint { t: 1.0, line: None });
    }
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
        // A removal step in the patch splits it again.
        u.remove_to(5, 3, 5e-3);
        u.breakpoints(-0.03, 0.006, 0.04, 0.006, &mut bps);
        assert!(bps.len() > 2);
    }

    #[test]
    fn removal_takes_compacted_snow_with_it() {
        let mut m = Memory::new(0.002);
        m.raise(0, 0, 1e-3);
        // Above the current surface (r + c = 1 mm): nothing to remove.
        m.remove_to(0, 0, 0.5e-3);
        assert_eq!((m.node(0, 0), m.node_removed(0, 0)), (1e-3f32 as f64, 0.0));
        // Below it: virgin snow at the new level.
        m.remove_to(0, 0, 2e-3);
        assert_eq!((m.node(0, 0), m.node_removed(0, 0)), (0.0, 2e-3f32 as f64));
        // Compaction is then measured from the removed surface.
        m.raise(0, 0, 0.3e-3);
        m.remove_to(0, 0, 2.2e-3);
        assert_eq!(m.node_removed(0, 0), 2e-3f32 as f64);
    }
}
