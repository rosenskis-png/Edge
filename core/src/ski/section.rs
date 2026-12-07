//! The ski's cross-section as the snow sees it: a convex polygon in the
//! station frame (y to the ski's left, z out of the topsheet, base centre at
//! the origin). Flat base, base bevel near each edge, the steel edge corner
//! rounded with its tune radius (as a polyline fine enough that its sagitta
//! is far below any penetration that matters), side faces leaning in by the
//! side bevel, top.

use super::design::EdgeTune;
use crate::math::det;

/// Segments per rounded corner. Turning ≈ 90° over 8 segments gives a
/// sagitta of r·(1 − cos 5.6°) ≈ 0.005·r.
const CORNER_SEGMENTS: usize = 8;

#[derive(Clone, Debug)]
pub struct Section {
    /// Vertices (y, z), counter-clockwise seen from +x.
    pub verts: Vec<[f64; 2]>,
    /// Outward unit normal of edge k (verts[k] → verts[k+1]).
    pub normals: Vec<[f64; 2]>,
}

impl Section {
    pub fn new(half_width: f64, thickness: f64, tune: &EdgeTune) -> Self {
        let hw = half_width;
        let (cb, sb) = (det::cos(tune.base_bevel), det::sin(tune.base_bevel));
        let (cs, ss) = (det::cos(tune.side_bevel), det::sin(tune.side_bevel));
        // Build the y > 0 side and mirror. Sharp corner at y = hw on the
        // bevel line.
        let bevel_start = [hw - tune.base_bevel_width, 0.0];
        let corner = [hw, tune.base_bevel_width * sb / cb];
        let ub = [cb, sb];
        let us = [-ss, cs];
        // Turning angle at the corner and the tangent length of the fillet.
        let turn = det::atan2(ub[0] * us[1] - ub[1] * us[0], ub[0] * us[0] + ub[1] * us[1]);
        let r = tune.radius;
        let dt = r * det::tan(0.5 * turn);
        let bevel_len = tune.base_bevel_width / cb;
        let side_len = (thickness - corner[1]) / cs;
        let room = if tune.base_bevel_width > 0.0 { bevel_len } else { hw };
        assert!(dt < room && dt < side_len, "edge radius too large for the section");
        let t1 = [corner[0] - ub[0] * dt, corner[1] - ub[1] * dt];
        let centre = [t1[0] - sb * r, t1[1] + cb * r];
        let a0 = det::atan2(t1[1] - centre[1], t1[0] - centre[0]);
        let mut left = Vec::new(); // y > 0 side, base toward top
        if tune.base_bevel_width > 0.0 {
            left.push(bevel_start);
        }
        for k in 0..=CORNER_SEGMENTS {
            let a = a0 + turn * k as f64 / CORNER_SEGMENTS as f64;
            left.push([centre[0] + r * det::cos(a), centre[1] + r * det::sin(a)]);
        }
        let top = [corner[0] + us[0] * side_len, thickness];
        left.push(top);
        // Counter-clockwise in the (y, z) plane: this side bottom → top, then
        // the mirror image top → bottom; the closing edge is the flat base.
        let mut verts = left.clone();
        verts.extend(left.iter().rev().map(|p| [-p[0], p[1]]));
        let n = verts.len();
        let mut normals = Vec::with_capacity(n);
        let c = {
            let (mut cy, mut cz) = (0.0, 0.0);
            for v in &verts {
                cy += v[0];
                cz += v[1];
            }
            [cy / n as f64, cz / n as f64]
        };
        for k in 0..n {
            let (a, b) = (verts[k], verts[(k + 1) % n]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
            assert!(l > 0.0, "degenerate section edge");
            let mut nn = [d[1] / l, -d[0] / l];
            let m = [0.5 * (a[0] + b[0]) - c[0], 0.5 * (a[1] + b[1]) - c[1]];
            if nn[0] * m[0] + nn[1] * m[1] < 0.0 {
                nn = [-nn[0], -nn[1]];
            }
            normals.push(nn);
        }
        Self { verts, normals }
    }

    pub fn len(&self) -> usize {
        self.verts.len()
    }
    pub fn is_empty(&self) -> bool {
        self.verts.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn section_is_convex_and_closed() {
        for tune in [EdgeTune::SHARP, EdgeTune::NORMAL, EdgeTune::DULL, EdgeTune { radius: 0.05e-3, base_bevel: 0.0, base_bevel_width: 0.0, side_bevel: 0.0 }] {
            let s = Section::new(0.04, 0.012, &tune);
            let n = s.len();
            // Convex, counter-clockwise: every turn is left.
            for k in 0..n {
                let (a, b, c) = (s.verts[k], s.verts[(k + 1) % n], s.verts[(k + 2) % n]);
                let cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
                assert!(cross > -1e-18, "non-convex at {k}: {cross}");
            }
            // Base is the lowest point, at z = 0, and the section spans the
            // full width at the edge corner.
            let zmin = s.verts.iter().map(|v| v[1]).fold(f64::INFINITY, f64::min);
            assert!(zmin.abs() < 1e-12);
            let ymax = s.verts.iter().map(|v| v[0]).fold(f64::NEG_INFINITY, f64::max);
            assert!(ymax <= 0.04 && ymax > 0.04 - tune.radius, "edge at {ymax}");
            // Symmetric.
            let ymin = s.verts.iter().map(|v| v[0]).fold(f64::INFINITY, f64::min);
            assert!((ymax + ymin).abs() < 1e-15);
        }
    }
}
