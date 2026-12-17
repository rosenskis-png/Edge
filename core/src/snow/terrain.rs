//! The undisturbed snow surface z₀(x, y). Static geometry: the only thing
//! that changes it is the snow memory.

use std::sync::Arc;

use crate::math::{Real, Vec3, det};

/// Heights on a regular grid, read as a uniform bicubic B-spline: the
/// surface is C² (curvature continuous, so the contact sees no force jumps
/// from the terrain's shape) and passes near, not through, the control
/// heights. A generated mountain, not measured data (decision 0013).
#[derive(Clone, PartialEq)]
pub struct HeightField {
    /// Control points along x and along y.
    pub nx: usize,
    pub ny: usize,
    /// Grid spacing (m). Read it, don't set it: [`HeightField::new`] keeps
    /// its reciprocal for the lookups.
    pub spacing: f64,
    /// Control heights (m), row-major: `z[j * nx + i]` at
    /// (i·spacing, j·spacing) from the field's origin.
    pub z: Vec<f64>,
    curvature: f64,
    /// Bound on |∇z| ([`HeightField::grade_bound`]).
    grade: f64,
    /// 1/spacing, kept for the lookups.
    inv: f64,
}

impl core::fmt::Debug for HeightField {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "HeightField {}×{} at {} m", self.nx, self.ny, self.spacing)
    }
}

/// Uniform cubic B-spline basis at t ∈ [0, 1]: values, first and second
/// derivatives.
fn basis<T: Real>(t: T) -> [T; 4] {
    let s = T::cst(1.0) - t;
    let t2 = t * t;
    let t3 = t2 * t;
    let k = 1.0 / 6.0;
    [s * s * s * k, (t3 * 3.0 - t2 * 6.0 + 4.0) * k, (t3 * -3.0 + t2 * 3.0 + t * 3.0 + 1.0) * k, t3 * k]
}
fn basis_d<T: Real>(t: T) -> [T; 4] {
    let s = T::cst(1.0) - t;
    let t2 = t * t;
    [-(s * s) * 0.5, (t2 * 3.0 - t * 4.0) * 0.5, (t2 * -3.0 + t * 2.0 + 1.0) * 0.5, t2 * 0.5]
}

impl HeightField {
    /// A field over `nx`×`ny` control heights `z` (row-major, x fastest)
    /// at `spacing` (m). At least 4 points each way.
    pub fn new(nx: usize, ny: usize, spacing: f64, z: Vec<f64>) -> Self {
        assert!(nx >= 4 && ny >= 4 && z.len() == nx * ny && spacing > 0.0);
        // |z_uu| along any direction ≤ max(|z_xx|, |z_yy|) + |z_xy|; each
        // is a convex combination of the control points' second (mixed)
        // differences over spacing².
        let at = |i: usize, j: usize| z[j * nx + i];
        let (mut a, mut b) = (0.0_f64, 0.0_f64);
        for j in 0..ny {
            for i in 0..nx {
                if i > 0 && i + 1 < nx {
                    a = a.max((at(i - 1, j) - 2.0 * at(i, j) + at(i + 1, j)).abs());
                }
                if j > 0 && j + 1 < ny {
                    a = a.max((at(i, j - 1) - 2.0 * at(i, j) + at(i, j + 1)).abs());
                }
                if i + 1 < nx && j + 1 < ny {
                    b = b.max((at(i + 1, j + 1) - at(i + 1, j) - at(i, j + 1) + at(i, j)).abs());
                }
            }
        }
        let curvature = (a + b) / (spacing * spacing);
        // z_x and z_y are each a convex combination of the control
        // points' differences along x (y) over the spacing.
        let (mut gx, mut gy) = (0.0_f64, 0.0_f64);
        for j in 0..ny {
            for i in 0..nx {
                if i + 1 < nx {
                    gx = gx.max((at(i + 1, j) - at(i, j)).abs());
                }
                if j + 1 < ny {
                    gy = gy.max((at(i, j + 1) - at(i, j)).abs());
                }
            }
        }
        let grade = (gx * gx + gy * gy).sqrt() / spacing;
        Self { nx, ny, spacing, z, curvature, grade, inv: 1.0 / spacing }
    }
    /// The span (m) the surface covers along x and y from the field's
    /// origin: the B-spline is defined one spacing in from each edge.
    /// Outside it the surface continues flat from the nearest edge point.
    pub fn extent(&self) -> ([f64; 2], [f64; 2]) {
        let d = self.spacing;
        ([d, (self.nx - 2) as f64 * d], [d, (self.ny - 2) as f64 * d])
    }
    /// Cell and local coordinate along one axis (u in control spacings),
    /// and whether u lies inside the span.
    fn cell<T: Real>(u: T, n: usize) -> (usize, T, bool) {
        let hi = (n - 3) as f64;
        let uv = u.val().clamp(1.0, hi + 1.0);
        // uv ≥ 1: truncation is the floor, without libm's software floor.
        let i = (uv as usize).min(n - 3);
        if uv != u.val() {
            // Outside: flat from the edge (the coordinate's derivative
            // dropped, so the height stops depending on it).
            return (i, T::cst(uv - i as f64), false);
        }
        (i, u - i as f64, true)
    }
    /// Height at (x, y) in the field's own coordinates.
    pub fn height<T: Real>(&self, x: T, y: T) -> T {
        let inv = self.inv;
        let (i, tx, _) = Self::cell(x * inv, self.nx);
        let (j, ty, _) = Self::cell(y * inv, self.ny);
        let (bx, by) = (basis(tx), basis(ty));
        let mut z = T::zero();
        for (b, wy) in by.iter().enumerate() {
            let row = (j - 1 + b) * self.nx + i - 1;
            let p = &self.z[row..row + 4];
            let r = bx[0] * p[0] + bx[1] * p[1] + bx[2] * p[2] + bx[3] * p[3];
            z += r * *wy;
        }
        z
    }
    /// [`Self::height`] as c₀ + Σ w·(c − c₀), c₀ the first of the 16
    /// control values it weighs: the same B-spline (the weights sum to one),
    /// and exactly c₀ where all 16 are equal, so that a state field reads
    /// the same bits wherever it is flat (decision 0030: a law is kept by
    /// exact state). f64 only.
    pub fn height_flat(&self, x: f64, y: f64) -> f64 {
        let inv = self.inv;
        let (i, tx, _) = Self::cell(x * inv, self.nx);
        let (j, ty, _) = Self::cell(y * inv, self.ny);
        let (bx, by) = (basis(tx), basis(ty));
        let c0 = self.z[(j - 1) * self.nx + i - 1];
        let mut z = 0.0;
        for (b, wy) in by.iter().enumerate() {
            let row = (j - 1 + b) * self.nx + i - 1;
            let p = &self.z[row..row + 4];
            let r = bx[0] * (p[0] - c0) + bx[1] * (p[1] - c0) + bx[2] * (p[2] - c0) + bx[3] * (p[3] - c0);
            z += r * *wy;
        }
        c0 + z
    }
    /// Gradient (∂z/∂x, ∂z/∂y) at (x, y) in the field's own coordinates.
    pub fn gradient<T: Real>(&self, x: T, y: T) -> (T, T) {
        let inv = self.inv;
        let (i, tx, in_x) = Self::cell(x * inv, self.nx);
        let (j, ty, in_y) = Self::cell(y * inv, self.ny);
        let (bx, by, dx, dy) = (basis(tx), basis(ty), basis_d(tx), basis_d(ty));
        let (mut gx, mut gy) = (T::zero(), T::zero());
        for b in 0..4 {
            let row = (j - 1 + b) * self.nx + i - 1;
            let p = &self.z[row..row + 4];
            let r = bx[0] * p[0] + bx[1] * p[1] + bx[2] * p[2] + bx[3] * p[3];
            let rd = dx[0] * p[0] + dx[1] * p[1] + dx[2] * p[2] + dx[3] * p[3];
            gx += rd * by[b];
            gy += r * dy[b];
        }
        (if in_x { gx * inv } else { T::zero() }, if in_y { gy * inv } else { T::zero() })
    }
    /// Height and gradient at (x, y) in the field's own coordinates, from
    /// one cell lookup: the values of [`Self::height`] and
    /// [`Self::gradient`], bit for bit.
    pub fn height_gradient(&self, x: f64, y: f64) -> (f64, f64, f64) {
        let inv = self.inv;
        let (i, tx, in_x) = Self::cell(x * inv, self.nx);
        let (j, ty, in_y) = Self::cell(y * inv, self.ny);
        let (bx, by, dx, dy) = (basis(tx), basis(ty), basis_d(tx), basis_d(ty));
        let (mut z, mut gx, mut gy) = (0.0, 0.0, 0.0);
        for b in 0..4 {
            let row = (j - 1 + b) * self.nx + i - 1;
            let p = &self.z[row..row + 4];
            let r = bx[0] * p[0] + bx[1] * p[1] + bx[2] * p[2] + bx[3] * p[3];
            let rd = dx[0] * p[0] + dx[1] * p[1] + dx[2] * p[2] + dx[3] * p[3];
            z += r * by[b];
            gx += rd * by[b];
            gy += r * dy[b];
        }
        (z, if in_x { gx * inv } else { 0.0 }, if in_y { gy * inv } else { 0.0 })
    }
    /// Bound on |∂²z/∂u²| along any horizontal direction (1/m).
    pub fn curvature_bound(&self) -> f64 {
        self.curvature
    }
    /// Bound on the gradient |∇z| anywhere on the surface.
    pub fn grade_bound(&self) -> f64 {
        self.grade
    }
}

/// One sinusoidal undulation added to a plane: amplitude · sin(k·(x,y) + phase).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wave {
    pub amplitude: f64,
    /// Wave vector (rad/m).
    pub kx: f64,
    pub ky: f64,
    pub phase: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Terrain {
    /// No snow anywhere (contact disabled).
    None,
    /// A plane through `origin` with fall line along −x tilted down by
    /// `slope` (rad), plus optional undulations for uneven snow. `grade`
    /// is tan(slope), kept so the hot paths need not recompute it: build
    /// with [`Terrain::slope`].
    Slope { origin: Vec3, slope: f64, grade: f64, waves: Vec<Wave> },
    /// A [`HeightField`] whose own origin lies at `origin` (its heights
    /// raised by `origin.z`). Shared, so cloning the snow stays cheap.
    Field { origin: Vec3, field: Arc<HeightField> },
}

impl Terrain {
    pub fn flat(z: f64) -> Self {
        Self::slope(Vec3::new(0.0, 0.0, z), 0.0, Vec::new())
    }
    pub fn slope(origin: Vec3, slope: f64, waves: Vec<Wave>) -> Self {
        Terrain::Slope { origin, slope, grade: det::tan(slope), waves }
    }
    /// A height field placed with its own origin at `origin`.
    pub fn field(origin: Vec3, field: Arc<HeightField>) -> Self {
        Terrain::Field { origin, field }
    }
    /// The same surface in coordinates moved by −`d` (the world's origin
    /// moved to `d`).
    pub fn shift(&mut self, d: Vec3) {
        match self {
            Terrain::Slope { origin, waves, .. } => {
                *origin -= d;
                for w in waves.iter_mut() {
                    w.phase = (w.phase + w.kx * d.x + w.ky * d.y).rem_euclid(core::f64::consts::TAU);
                }
            }
            Terrain::Field { origin, .. } => *origin -= d,
            Terrain::None => {}
        }
    }
    /// Whether the surface is a plane (the contact then finds the wetted
    /// part of each face exactly).
    pub fn is_affine(&self) -> bool {
        matches!(self, Terrain::Slope { waves, .. } if waves.is_empty())
    }
    pub fn is_none(&self) -> bool {
        matches!(self, Terrain::None)
    }
    /// Surface height at (x, y). `-∞` where there is no snow. Inlined: the
    /// contact asks it once per column, and on a plane it is a few flops.
    #[inline(always)]
    pub fn height<T: Real>(&self, x: T, y: T) -> T {
        match self {
            Terrain::None => T::cst(f64::NEG_INFINITY),
            Terrain::Slope { origin, grade, waves, .. } => {
                let mut z = T::cst(origin.z) + (x - origin.x) * *grade;
                for w in waves {
                    z += (x * w.kx + y * w.ky + w.phase).sin() * w.amplitude;
                }
                z
            }
            Terrain::Field { origin, field } => field.height(x - origin.x, y - origin.y) + origin.z,
        }
    }
    /// Height and gradient at (x, y) together: [`Self::height`] and
    /// [`Self::gradient`]'s values, bit for bit, for one evaluation's cost.
    pub fn height_gradient(&self, x: f64, y: f64) -> (f64, f64, f64) {
        match self {
            Terrain::None => (f64::NEG_INFINITY, 0.0, 0.0),
            Terrain::Slope { origin, grade, waves, .. } => {
                let mut z = origin.z + (x - origin.x) * *grade;
                let (mut gx, mut gy) = (*grade, 0.0);
                for w in waves {
                    let (sa, ca) = det::sincos(x * w.kx + y * w.ky + w.phase);
                    z += sa * w.amplitude;
                    let c = ca * w.amplitude;
                    gx += c * w.kx;
                    gy += c * w.ky;
                }
                (z, gx, gy)
            }
            Terrain::Field { origin, field } => {
                let (z, gx, gy) = field.height_gradient(x - origin.x, y - origin.y);
                (z + origin.z, gx, gy)
            }
        }
    }
    /// Surface gradient (∂z₀/∂x, ∂z₀/∂y) at (x, y).
    pub fn gradient<T: Real>(&self, x: T, y: T) -> (T, T) {
        match self {
            Terrain::None => (T::zero(), T::zero()),
            Terrain::Slope { grade, waves, .. } => {
                let mut gx = T::cst(*grade);
                let mut gy = T::zero();
                for w in waves {
                    let c = (x * w.kx + y * w.ky + w.phase).cos() * w.amplitude;
                    gx += c * w.kx;
                    gy += c * w.ky;
                }
                (gx, gy)
            }
            Terrain::Field { origin, field } => field.gradient(x - origin.x, y - origin.y),
        }
    }
    /// Bound on |∂²z₀/∂u²| along any horizontal direction u: a straight
    /// segment of horizontal length L departs from the surface's chord by at
    /// most bound·L²/8.
    pub fn curvature_bound(&self) -> f64 {
        match self {
            Terrain::None => 0.0,
            Terrain::Slope { waves, .. } => waves.iter().map(|w| w.amplitude.abs() * (w.kx * w.kx + w.ky * w.ky)).sum(),
            Terrain::Field { field, .. } => field.curvature_bound(),
        }
    }
    /// Bound on the steepest slope anywhere (rad): atan of a bound on
    /// |∇z₀| (decision 0024, stage 4: the plan cell a world needs,
    /// [`crate::snow::Snowpack::plan_cell`]).
    pub fn max_slope(&self) -> f64 {
        let g = match self {
            Terrain::None => 0.0,
            Terrain::Slope { grade, waves, .. } => grade.abs() + waves.iter().map(|w| w.amplitude.abs() * (w.kx * w.kx + w.ky * w.ky).sqrt()).sum::<f64>(),
            Terrain::Field { field, .. } => field.grade_bound(),
        };
        det::atan(g)
    }
    /// Upward unit normal at (x, y).
    pub fn normal(&self, x: f64, y: f64) -> Vec3 {
        match self {
            Terrain::None => Vec3::Z,
            Terrain::Slope { grade, waves, .. } => {
                let mut gx = *grade;
                let mut gy = 0.0;
                for w in waves {
                    let c = det::cos(x * w.kx + y * w.ky + w.phase) * w.amplitude;
                    gx += c * w.kx;
                    gy += c * w.ky;
                }
                Vec3::new(-gx, -gy, 1.0).normalized()
            }
            Terrain::Field { .. } => {
                let (gx, gy) = self.gradient(x, y);
                Vec3::new(-gx, -gy, 1.0).normalized()
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    fn bumpy() -> HeightField {
        let (nx, ny, d) = (12, 9, 1.5);
        let z = (0..nx * ny).map(|k| {
            let (i, j) = ((k % nx) as f64, (k / nx) as f64);
            0.3 * i - 0.1 * j + 0.2 * det::sin(1.3 * i + 0.7 * j)
        });
        HeightField::new(nx, ny, d, z.collect())
    }

    /// A B-spline reproduces a plane exactly, inside its span.
    #[test]
    fn field_reproduces_a_plane() {
        let (nx, ny, d) = (10, 8, 2.0);
        let z = (0..nx * ny).map(|k| 1.0 + 0.25 * (k % nx) as f64 * d - 0.5 * (k / nx) as f64 * d).collect();
        let t = Terrain::field(Vec3::new(3.0, -1.0, 0.5), Arc::new(HeightField::new(nx, ny, d, z)));
        for &(x, y) in &[(6.0, 2.0), (9.3, 5.7), (17.9, 10.1)] {
            let want = 1.5 + 0.25 * (x - 3.0) - 0.5 * (y + 1.0);
            assert!((t.height(x, y) - want).abs() < 1e-12, "{x} {y}");
            let (gx, gy) = t.gradient(x, y);
            assert!((gx - 0.25).abs() < 1e-12 && (gy + 0.5).abs() < 1e-12);
        }
        assert!(t.curvature_bound() < 1e-12);
    }

    /// Gradient and dual derivatives against central differences; the
    /// curvature bound holds at sampled points.
    #[test]
    fn field_derivatives() {
        let t = Terrain::field(Vec3::ZERO, Arc::new(bumpy()));
        let e = 1e-6;
        for k in 0..40 {
            let (x, y) = (2.0 + 0.3 * k as f64, 2.0 + 0.2 * k as f64);
            let fx = (t.height(x + e, y) - t.height(x - e, y)) / (2.0 * e);
            let fy = (t.height(x, y + e) - t.height(x, y - e)) / (2.0 * e);
            let (gx, gy) = t.gradient(x, y);
            assert!((fx - gx).abs() < 1e-6 && (fy - gy).abs() < 1e-6, "{k}: {fx} {gx} {fy} {gy}");
            let h = t.height(Dual::<2>::var(x, 0), Dual::<2>::var(y, 1));
            assert!((h.d[0] - gx).abs() < 1e-12 && (h.d[1] - gy).abs() < 1e-12);
            let fxx = (t.height(x + 1e-3, y) - 2.0 * t.height(x, y) + t.height(x - 1e-3, y)) / 1e-6;
            assert!(fxx.abs() <= t.curvature_bound());
        }
        // Outside the span the surface continues flat from the edge.
        let (xs, _) = bumpy().extent();
        let y = 5.0;
        assert!((t.height(xs[1] + 3.0, y) - t.height(xs[1], y)).abs() < 1e-12);
        assert_eq!(t.gradient(xs[1] + 3.0, y).0, 0.0);
    }

    #[test]
    fn height_gradient_is_both() {
        let field = Terrain::field(Vec3::new(-1.0, 2.0, 0.5), std::sync::Arc::new(bumpy()));
        let waves = Terrain::slope(Vec3::new(0.3, 0.0, 1.0), 0.4, vec![Wave { amplitude: 0.2, kx: 1.1, ky: 0.6, phase: 0.3 }, Wave { amplitude: 0.05, kx: -2.0, ky: 3.0, phase: 0.0 }]);
        for t in [&field, &waves] {
            // A spread of points, the waves' phases from tiny to large.
            let pts = (0..400).map(|k| (-60.0 + 0.37 * k as f64, -0.3 + 0.0011 * (k * k % 97) as f64)).chain([(2.3, 5.1), (0.0, 3.0), (7.7, 9.9), (-4.0, 1.0), (-0.3 / 1.1, 0.0)]);
            for (x, y) in pts {
                let (z, gx, gy) = t.height_gradient(x, y);
                let (hx, hy): (f64, f64) = t.gradient(x, y);
                assert_eq!((z.to_bits(), gx.to_bits(), gy.to_bits()), (t.height(x, y).to_bits(), hx.to_bits(), hy.to_bits()));
            }
        }
    }

    #[test]
    fn max_slope_bounds_the_gradient_everywhere() {
        let plane = Terrain::slope(Vec3::ZERO, 0.6, vec![]);
        assert!((plane.max_slope() - 0.6).abs() < 1e-12);
        let field = Terrain::field(Vec3::new(-1.0, 2.0, 0.5), std::sync::Arc::new(bumpy()));
        let waves = Terrain::slope(Vec3::new(0.3, 0.0, 1.0), 0.4, vec![Wave { amplitude: 0.2, kx: 1.1, ky: 0.6, phase: 0.3 }, Wave { amplitude: 0.05, kx: -2.0, ky: 3.0, phase: 0.0 }]);
        for t in [&field, &waves] {
            let bound = det::tan(t.max_slope());
            let mut seen = 0.0_f64;
            for k in 0..4000 {
                let (x, y) = (-2.0 + 0.0047 * k as f64, 1.0 + 0.0031 * (k * k % 997) as f64);
                let (gx, gy): (f64, f64) = t.gradient(x, y);
                seen = seen.max((gx * gx + gy * gy).sqrt());
            }
            assert!(seen <= bound + 1e-12 && seen > 0.5 * bound, "seen {seen}, bound {bound}");
        }
    }
}
