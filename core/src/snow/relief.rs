//! Surface relief (decision 0025): the snow's own surface above or below
//! the terrain, at scales the terrain does not carry. Groomer corduroy,
//! ruts and frozen tracks are millimetres to centimetres; the terrain is
//! the mountain's shape, metres and more.
//!
//! The two are kept apart because they play different parts. The terrain
//! sets the columns' axis (decision 0024: along its normal), the plan
//! cell (`Snowpack::plan_cell` at its steepest) and its curvature bound.
//! Relief sets only where each column's snow begins. A ridge 5 mm high on
//! a 25 mm pitch has flanks at about 45°, so as terrain it would tilt the
//! elements' frames by up to 45° depending on where each element's centre
//! fell, and set the world's cell from a slope nothing skis down. Under a
//! base that spans the ridges, compaction follows the base (Federolf et al.
//! 2006: it follows the plate, not the vertical), which is the terrain's
//! normal there, not the ridge flank's.
//!
//! The height r(x, y) is measured along the terrain's normal from the
//! terrain's surface, at the column's anchor (its plan centre). The snow
//! in it is the pack's own: relief changes the surface, not the material.
//! That fits relief that has set or refrozen with the snow under it
//! (set or frozen corduroy, frozen ruts). Loose snow standing on the
//! surface (the berms of fresh tracks, crud, chunks) is not this; it needs
//! snow that moves (HANDOFF, displaced snow).
//!
//! The profile is a smoothstep, s(w) = w²(3 − 2w): C¹ at crests and
//! valleys, within 0.6 % of a cosine, without a transcendental function
//! per column.

use crate::math::{Vec3, det};

/// The smoothstep profile on w ∈ [0, 1].
#[inline]
fn step(w: f64) -> f64 {
    w * w * (3.0 - 2.0 * w)
}

/// A relief feature, or a sum of them. Build with the constructors.
#[derive(Clone, Debug, PartialEq, Default)]
pub enum Relief {
    #[default]
    None,
    /// Parallel ridges (groomer corduroy): height h from valley to crest,
    /// pitch λ, ridges along direction (−c_y, c_x); zero mean, so the
    /// terrain stays the mean surface. Crests at u = (k + ½)·λ, u the
    /// distance from (o_x, o_y) along (c_x, c_y).
    Ridges { ox: f64, oy: f64, cx: f64, cy: f64, pitch: f64, inv_pitch: f64, height: f64 },
    /// One straight groove (height < 0) or ridge (height > 0) along
    /// direction (−c_y, c_x) through (o_x, o_y): height·s(1 − |v|/w) for
    /// |v| < w, v the distance across it, w its half-width; zero beyond.
    Line { ox: f64, oy: f64, cx: f64, cy: f64, half_width: f64, inv_half: f64, height: f64 },
    /// An old track (stage 2): a straight band from (a_x, a_y), length
    /// `len` along (−c_y, c_x), half-width w, where an earlier ski pressed
    /// the snow to depth max(0, depth + tilt·v) below its surface, v the
    /// offset across the band (an edged ski's bed slopes: tilt ≈ tan θ).
    /// It adds no height: the bed lies lower because its columns keep the
    /// memory of that press ([`Relief::pressed`]), as the snow's law says.
    Track { ax: f64, ay: f64, cx: f64, cy: f64, len: f64, half_width: f64, depth: f64, tilt: f64 },
    /// The sum of its parts (heights add; old tracks' presses take the
    /// deepest).
    Sum(Vec<Relief>),
}

impl Relief {
    /// Corduroy: ridges running along plan direction `along` (rad from +x),
    /// `pitch` apart, `height` from valley to crest, a crest through `at`.
    pub fn ridges(at: [f64; 2], along: f64, pitch: f64, height: f64) -> Self {
        assert!(pitch > 0.0 && height >= 0.0, "ridges need a positive pitch and a height ≥ 0");
        let (s, c) = (det::sin(along), det::cos(along));
        // Across the ridges: the along direction turned by +90°. A crest
        // through `at`: the origin half a pitch before it.
        let (cx, cy) = (-s, c);
        Relief::Ridges { ox: at[0] - 0.5 * pitch * cx, oy: at[1] - 0.5 * pitch * cy, cx, cy, pitch, inv_pitch: 1.0 / pitch, height }
    }
    /// A groove (`height` < 0) or ridge (`height` > 0) `width` wide along
    /// plan direction `along` (rad from +x), centred on `at`.
    pub fn line(at: [f64; 2], along: f64, width: f64, height: f64) -> Self {
        assert!(width > 0.0, "a line feature needs a width");
        let (s, c) = (det::sin(along), det::cos(along));
        Relief::Line { ox: at[0], oy: at[1], cx: -s, cy: c, half_width: 0.5 * width, inv_half: 2.0 / width, height }
    }
    /// An old track from `a` to `b` (plan), `width` wide, pressed `depth`
    /// below the surface on its centre line, deeper by `tilt` per metre
    /// across towards its left (seen from `a` to `b`).
    pub fn track(a: [f64; 2], b: [f64; 2], width: f64, depth: f64, tilt: f64) -> Self {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dy * dy).sqrt();
        assert!(len > 0.0 && width > 0.0 && depth >= 0.0, "a track needs a length, a width and a depth ≥ 0");
        Relief::Track { ax: a[0], ay: a[1], cx: -dy / len, cy: dx / len, len, half_width: 0.5 * width, depth, tilt }
    }
    pub fn is_none(&self) -> bool {
        matches!(self, Relief::None)
    }
    /// Whether any part is an old track (its memory is read per column).
    pub fn has_tracks(&self) -> bool {
        match self {
            Relief::Track { .. } => true,
            Relief::Sum(parts) => parts.iter().any(|p| p.has_tracks()),
            _ => false,
        }
    }
    /// How deep below the surface old tracks pressed the snow at plan
    /// point (x, y): the deepest of them, 0 outside every track. The
    /// memory a column keeps from it is the law's own
    /// (`ColumnEval::swept_memory`), aged.
    #[inline]
    pub fn pressed(&self, x: f64, y: f64) -> f64 {
        match self {
            &Relief::Track { ax, ay, cx, cy, len, half_width, depth, tilt } => {
                let (rx, ry) = (x - ax, y - ay);
                let v = rx * cx + ry * cy;
                let u = rx * cy - ry * cx;
                if v.abs() > half_width || u < 0.0 || u > len { 0.0 } else { (depth + tilt * v).max(0.0) }
            }
            Relief::Sum(parts) => parts.iter().fold(0.0, |m, p| m.max(p.pressed(x, y))),
            _ => 0.0,
        }
    }
    /// The height at plan point (x, y) (m, along the terrain's normal).
    #[inline]
    pub fn height(&self, x: f64, y: f64) -> f64 {
        match self {
            Relief::None => 0.0,
            &Relief::Ridges { ox, oy, cx, cy, inv_pitch, height, .. } => {
                let t = ((x - ox) * cx + (y - oy) * cy) * inv_pitch;
                let t = t - t.floor();
                let w = 1.0 - (2.0 * t - 1.0).abs();
                height * (step(w) - 0.5)
            }
            &Relief::Line { ox, oy, cx, cy, half_width, inv_half, height } => {
                let v = ((x - ox) * cx + (y - oy) * cy).abs();
                if v >= half_width { 0.0 } else { height * step(1.0 - v * inv_half) }
            }
            Relief::Track { .. } => 0.0,
            Relief::Sum(parts) => parts.iter().map(|p| p.height(x, y)).sum(),
        }
    }
    /// Bounds (lo, hi) on the height anywhere.
    pub fn bounds(&self) -> (f64, f64) {
        match self {
            Relief::None => (0.0, 0.0),
            &Relief::Ridges { height, .. } => (-0.5 * height, 0.5 * height),
            &Relief::Line { height, .. } => (height.min(0.0), height.max(0.0)),
            Relief::Track { .. } => (0.0, 0.0),
            Relief::Sum(parts) => parts.iter().fold((0.0, 0.0), |(lo, hi), p| {
                let (a, b) = p.bounds();
                (lo + a, hi + b)
            }),
        }
    }
    /// Bounds (lo, hi) on the height over the plan box [x0, x1] × [y0, y1]:
    /// exact for one feature (its extremes over the box), a sum's the sum
    /// of its parts'. For the coarse blocks' test, a few evaluations in
    /// place of one per column.
    pub fn range_box(&self, x0: f64, x1: f64, y0: f64, y1: f64) -> (f64, f64) {
        // The range of the linear form (x − o_x)·c_x + (y − o_y)·c_y.
        let lin = |ox: f64, oy: f64, cx: f64, cy: f64| {
            let (a, b) = ((x0 - ox) * cx, (x1 - ox) * cx);
            let (c, d) = ((y0 - oy) * cy, (y1 - oy) * cy);
            (a.min(b) + c.min(d), a.max(b) + c.max(d))
        };
        match self {
            Relief::None => (0.0, 0.0),
            &Relief::Ridges { ox, oy, cx, cy, inv_pitch, height, .. } => {
                let (u0, u1) = lin(ox, oy, cx, cy);
                let (t0, t1) = (u0 * inv_pitch, u1 * inv_pitch);
                if t1 - t0 >= 1.0 {
                    return (-0.5 * height, 0.5 * height);
                }
                let at = |t: f64| {
                    let t = t - t.floor();
                    height * (step(1.0 - (2.0 * t - 1.0).abs()) - 0.5)
                };
                let (a, b) = (at(t0), at(t1));
                // A crest at t = k + ½, a valley at t = k, inside [t0, t1].
                let hi = if (t0 - 0.5).floor() != (t1 - 0.5).floor() { 0.5 * height } else { a.max(b) };
                let lo = if t0.floor() != t1.floor() { -0.5 * height } else { a.min(b) };
                (lo, hi)
            }
            &Relief::Line { ox, oy, cx, cy, half_width, inv_half, height } => {
                let (v0, v1) = lin(ox, oy, cx, cy);
                let near = if v0 <= 0.0 && v1 >= 0.0 { 0.0 } else { v0.abs().min(v1.abs()) };
                let far = v0.abs().max(v1.abs());
                let f = |v: f64| if v >= half_width { 0.0 } else { height * step(1.0 - v * inv_half) };
                let (a, b) = (f(near), f(far));
                (a.min(b), a.max(b))
            }
            Relief::Track { .. } => (0.0, 0.0),
            Relief::Sum(parts) => parts.iter().fold((0.0, 0.0), |(lo, hi), p| {
                let (a, b) = p.range_box(x0, x1, y0, y1);
                (lo + a, hi + b)
            }),
        }
    }
    /// A bound on |∇r| anywhere (the smoothstep's slope is at most 3/2).
    pub fn grade_bound(&self) -> f64 {
        match self {
            Relief::None => 0.0,
            &Relief::Ridges { height, inv_pitch, .. } => 3.0 * height * inv_pitch,
            &Relief::Line { height, inv_half, .. } => 1.5 * height.abs() * inv_half,
            Relief::Track { .. } => 0.0,
            Relief::Sum(parts) => parts.iter().map(|p| p.grade_bound()).sum(),
        }
    }
    /// The same relief in coordinates moved by −`d` (the world's origin
    /// moved to `d`), as [`crate::snow::Terrain::shift`].
    pub fn shift(&mut self, d: Vec3) {
        match self {
            Relief::None => {}
            Relief::Ridges { ox, oy, cx, cy, pitch, .. } => {
                // Keep the origin within a pitch of the world's, so that
                // the phase stays exact far from the start.
                let (nx, ny) = (*ox - d.x, *oy - d.y);
                let u = (nx * *cx + ny * *cy) / *pitch;
                let k = u.floor();
                *ox = nx - k * *pitch * *cx;
                *oy = ny - k * *pitch * *cy;
            }
            Relief::Line { ox, oy, .. } => {
                *ox -= d.x;
                *oy -= d.y;
            }
            Relief::Track { ax, ay, .. } => {
                *ax -= d.x;
                *ay -= d.y;
            }
            Relief::Sum(parts) => parts.iter_mut().for_each(|p| p.shift(d)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ridges: crest h/2 through `at`, valleys −h/2 half a pitch away,
    /// zero mean, the profile within its bounds and grade bound, and the
    /// same surface after the origin moves.
    #[test]
    fn ridges_shape_and_shift() {
        let (h, p) = (5e-3, 25e-3);
        let r = Relief::ridges([0.3, -0.2], 0.4, p, h);
        let (s, c) = (det::sin(0.4), det::cos(0.4));
        let at = |u: f64, a: f64| (0.3 - s * u + c * a, -0.2 + c * u + s * a);
        let (x, y) = at(0.0, 0.17);
        assert!((r.height(x, y) - 0.5 * h).abs() < 1e-12);
        let (x, y) = at(0.5 * p, -1.3);
        assert!((r.height(x, y) + 0.5 * h).abs() < 1e-12);
        let n = 1000;
        let (mut sum, mut gmax) = (0.0, 0.0f64);
        for k in 0..n {
            let u = (k as f64 + 0.5) / n as f64 * p;
            let (x, y) = at(u, 0.0);
            let v = r.height(x, y);
            assert!(v >= -0.5 * h - 1e-15 && v <= 0.5 * h + 1e-15);
            sum += v;
            let e = 1e-7;
            let (x2, y2) = at(u + e, 0.0);
            gmax = gmax.max((r.height(x2, y2) - v).abs() / e);
        }
        assert!((sum / n as f64).abs() < 1e-9 * h, "mean {}", sum / n as f64);
        assert!(gmax <= r.grade_bound() * (1.0 + 1e-6) && gmax > 0.9 * r.grade_bound(), "grade {gmax} bound {}", r.grade_bound());
        let mut m = r.clone();
        let d = Vec3::new(1234.5, -987.25, 3.0);
        m.shift(d);
        for (x, y) in [(0.1, 0.2), (-3.0, 7.5), (0.0123, 0.0)] {
            assert!((m.height(x - d.x, y - d.y) - r.height(x, y)).abs() < 1e-12);
        }
    }

    /// `range_box` holds every sampled height in the box and is reached.
    #[test]
    fn range_box_bounds() {
        let feats = [Relief::ridges([0.01, 0.0], 0.3, 0.025, 5e-3), Relief::line([0.0, 0.02], -0.7, 0.03, -2e-3), Relief::line([0.0, 0.0], 1.0, 0.07, 3e-3)];
        let mut seed = 12345u64;
        let mut rnd = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        for f in &feats {
            for _ in 0..400 {
                let (x0, y0) = (rnd() * 0.1 - 0.05, rnd() * 0.1 - 0.05);
                let (w, h) = (rnd() * 0.02, rnd() * 0.02);
                let (lo, hi) = f.range_box(x0, x0 + w, y0, y0 + h);
                let (mut slo, mut shi) = (f64::INFINITY, f64::NEG_INFINITY);
                for i in 0..=40 {
                    for j in 0..=40 {
                        let v = f.height(x0 + w * i as f64 / 40.0, y0 + h * j as f64 / 40.0);
                        slo = slo.min(v);
                        shi = shi.max(v);
                    }
                }
                assert!(slo >= lo - 1e-15 && shi <= hi + 1e-15, "{f:?}: sampled [{slo}, {shi}] outside [{lo}, {hi}]");
                // Tight to within the sampling (40 steps of the box).
                let g = f.grade_bound() * (w + h) / 40.0;
                assert!(slo <= lo + g + 1e-12 && shi >= hi - g - 1e-12, "{f:?}: [{lo}, {hi}] loose against [{slo}, {shi}]");
            }
        }
    }

    /// An old track: its press inside the band (with its tilt), none
    /// beyond its width or its ends, no height; a sum keeps the deepest.
    #[test]
    fn track_press() {
        let t = Relief::track([0.0, 0.0], [2.0, 0.0], 0.08, 1e-3, 0.02);
        assert_eq!(t.height(1.0, 0.0), 0.0);
        assert!((t.pressed(1.0, 0.0) - 1e-3).abs() < 1e-15);
        // Left of the direction of travel (+y here) is deeper.
        assert!((t.pressed(1.0, 0.03) - (1e-3 + 0.02 * 0.03)).abs() < 1e-15);
        assert_eq!(t.pressed(1.0, 0.041), 0.0);
        assert_eq!(t.pressed(-0.01, 0.0), 0.0);
        assert_eq!(t.pressed(2.01, 0.0), 0.0);
        let s = Relief::Sum(vec![t.clone(), Relief::track([1.0, -1.0], [1.0, 1.0], 0.07, 2e-3, 0.0)]);
        assert!((s.pressed(1.0, 0.0) - 2e-3).abs() < 1e-15);
        assert!(s.has_tracks() && !Relief::ridges([0.0, 0.0], 0.0, 0.025, 1e-3).has_tracks());
        let mut m = t.clone();
        m.shift(Vec3::new(5.0, -3.0, 0.0));
        assert!((m.pressed(1.0 - 5.0, 0.03 + 3.0) - t.pressed(1.0, 0.03)).abs() < 1e-15);
    }

    /// A groove: its depth on the centre line, zero beyond its width, and
    /// a sum adds its parts and their bounds.
    #[test]
    fn line_and_sum() {
        let g = Relief::line([1.0, 0.0], 0.0, 0.07, -2e-3);
        assert!((g.height(0.3, 0.0) + 2e-3).abs() < 1e-15);
        assert_eq!(g.height(0.3, 0.035), 0.0);
        assert!(g.height(0.3, 0.02) < 0.0 && g.height(0.3, 0.02) > -2e-3);
        assert_eq!(g.bounds(), (-2e-3, 0.0));
        let s = Relief::Sum(vec![g.clone(), Relief::ridges([0.0, 0.0], 0.0, 0.025, 4e-3)]);
        assert_eq!(s.bounds(), (-4e-3, 2e-3));
        assert!((s.height(0.3, 0.01) - g.height(0.3, 0.01) - Relief::ridges([0.0, 0.0], 0.0, 0.025, 4e-3).height(0.3, 0.01)).abs() < 1e-15);
    }
}
