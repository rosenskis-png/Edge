//! Rotations: unit quaternions for state, 3×3 matrices (generic scalar) for
//! force evaluation, exp/log maps between rotation vectors and rotations.

use super::det;
use super::real::Real;
use super::vec3::Vec3;

/// Unit quaternion (w, x, y, z), body → world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Hamilton product: (a * b) rotates by b, then by a.
impl core::ops::Mul for Quat {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
}

impl Quat {
    pub const IDENTITY: Self = Self { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };

    pub fn conj(self) -> Self {
        Self { w: self.w, x: -self.x, y: -self.y, z: -self.z }
    }
    pub fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        Self { w: self.w / n, x: self.x / n, y: self.y / n, z: self.z / n }
    }
    /// Rotation by rotation vector `r` (axis · angle).
    pub fn exp(r: Vec3) -> Self {
        let th2 = r.norm2();
        let th = th2.sqrt();
        let (s, c) = if th < 1e-6 {
            // sin(th/2)/th ≈ 1/2 − th²/48
            (0.5 - th2 / 48.0, 1.0 - th2 / 8.0)
        } else {
            (det::sin(0.5 * th) / th, det::cos(0.5 * th))
        };
        Self { w: c, x: r.x * s, y: r.y * s, z: r.z * s }.normalized()
    }
    /// Rotation vector of this rotation (angle in [0, π]).
    pub fn log(self) -> Vec3 {
        let q = if self.w < 0.0 { Self { w: -self.w, x: -self.x, y: -self.y, z: -self.z } } else { self };
        let v = Vec3::new(q.x, q.y, q.z);
        let s = v.norm();
        if s < 1e-9 {
            return v * 2.0;
        }
        let th = 2.0 * det::atan2(s, q.w);
        v * (th / s)
    }
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = Vec3::new(self.x, self.y, self.z);
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }
    pub fn to_mat(self) -> Mat3 {
        let Self { w, x, y, z } = self;
        Mat3 {
            m: [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
            ],
        }
    }
    /// Rotation taking body axes to the given orthonormal world columns.
    pub fn from_mat(m: &Mat3<f64>) -> Self {
        let a = &m.m;
        let tr = a[0][0] + a[1][1] + a[2][2];
        let q = if tr > 0.0 {
            let s = (tr + 1.0).sqrt() * 2.0;
            Self { w: 0.25 * s, x: (a[2][1] - a[1][2]) / s, y: (a[0][2] - a[2][0]) / s, z: (a[1][0] - a[0][1]) / s }
        } else if a[0][0] > a[1][1] && a[0][0] > a[2][2] {
            let s = (1.0 + a[0][0] - a[1][1] - a[2][2]).sqrt() * 2.0;
            Self { w: (a[2][1] - a[1][2]) / s, x: 0.25 * s, y: (a[0][1] + a[1][0]) / s, z: (a[0][2] + a[2][0]) / s }
        } else if a[1][1] > a[2][2] {
            let s = (1.0 + a[1][1] - a[0][0] - a[2][2]).sqrt() * 2.0;
            Self { w: (a[0][2] - a[2][0]) / s, x: (a[0][1] + a[1][0]) / s, y: 0.25 * s, z: (a[1][2] + a[2][1]) / s }
        } else {
            let s = (1.0 + a[2][2] - a[0][0] - a[1][1]).sqrt() * 2.0;
            Self { w: (a[1][0] - a[0][1]) / s, x: (a[0][2] + a[2][0]) / s, y: (a[1][2] + a[2][1]) / s, z: 0.25 * s }
        };
        q.normalized()
    }
}

/// Row-major 3×3 matrix over any [`Real`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3<T = f64> {
    pub m: [[T; 3]; 3],
}

impl<T: Real> Mat3<T> {
    pub fn identity() -> Self {
        let o = T::cst(1.0);
        let z = T::zero();
        Self { m: [[o, z, z], [z, o, z], [z, z, o]] }
    }
    pub fn zero() -> Self {
        let z = T::zero();
        Self { m: [[z; 3]; 3] }
    }
    pub fn cst(a: &Mat3<f64>) -> Self {
        let mut r = Self::zero();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] = T::cst(a.m[i][j]);
            }
        }
        r
    }
    /// The value part.
    pub fn val(&self) -> Mat3<f64> {
        let mut r = Mat3::<f64>::zero();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] = self.m[i][j].val();
            }
        }
        r
    }
    pub fn from_cols(c0: Vec3<T>, c1: Vec3<T>, c2: Vec3<T>) -> Self {
        Self { m: [[c0.x, c1.x, c2.x], [c0.y, c1.y, c2.y], [c0.z, c1.z, c2.z]] }
    }
    pub fn col(&self, j: usize) -> Vec3<T> {
        Vec3::new(self.m[0][j], self.m[1][j], self.m[2][j])
    }
    pub fn mul_vec(&self, v: Vec3<T>) -> Vec3<T> {
        Vec3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }
    /// Mᵀ v
    pub fn tmul_vec(&self, v: Vec3<T>) -> Vec3<T> {
        Vec3::new(
            self.m[0][0] * v.x + self.m[1][0] * v.y + self.m[2][0] * v.z,
            self.m[0][1] * v.x + self.m[1][1] * v.y + self.m[2][1] * v.z,
            self.m[0][2] * v.x + self.m[1][2] * v.y + self.m[2][2] * v.z,
        )
    }
    /// M·C for a constant C: the products skip C's zero derivatives.
    pub fn mul_cst(&self, o: &Mat3<f64>) -> Self {
        let mut r = Self::zero();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] = self.m[i][0] * o.m[0][j] + self.m[i][1] * o.m[1][j] + self.m[i][2] * o.m[2][j];
            }
        }
        r
    }
    /// M·v for a constant v.
    pub fn mul_vec_cst(&self, v: Vec3<f64>) -> Vec3<T> {
        Vec3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }
    pub fn mul(&self, o: &Self) -> Self {
        let mut r = Self::zero();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] = self.m[i][0] * o.m[0][j] + self.m[i][1] * o.m[1][j] + self.m[i][2] * o.m[2][j];
            }
        }
        r
    }
    pub fn transpose(&self) -> Self {
        let mut r = Self::zero();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] = self.m[j][i];
            }
        }
        r
    }
    /// Rotation vector of a rotation matrix (valid for angles < π; joint
    /// rotations in this simulation are far below that). Differentiable
    /// through angle zero.
    pub fn log_rot(&self) -> Vec3<T> {
        let a = &self.m;
        // v = vee(R − Rᵀ)/2 = sin(θ)·axis
        let v = Vec3::new(a[2][1] - a[1][2], a[0][2] - a[2][0], a[1][0] - a[0][1]) * T::cst(0.5);
        let s2 = v.norm2(); // sin²θ
        let c = (a[0][0] + a[1][1] + a[2][2] - 1.0) * T::cst(0.5); // cosθ
        // θ/sinθ, smooth at θ = 0
        let f = if s2.val() < 1e-6 {
            T::cst(1.0) + s2 / 6.0 + s2 * s2 * (3.0 / 40.0)
        } else {
            let s = s2.sqrt();
            s.atan2(c) / s
        };
        v * f
    }
}

impl Mat3<f64> {
    /// R = exp([r]×)
    pub fn exp_rot(r: Vec3) -> Self {
        Quat::exp(r).to_mat()
    }
    pub fn diag(d: Vec3) -> Self {
        Self { m: [[d.x, 0.0, 0.0], [0.0, d.y, 0.0], [0.0, 0.0, d.z]] }
    }
}

/// R = exp([r]×) over any [`Real`] (Rodrigues), smooth through r = 0.
pub fn exp_rot<T: Real>(r: Vec3<T>) -> Mat3<T> {
    let th2 = r.norm2();
    let (a, b) = if th2.val() < 1e-8 {
        // sinθ/θ and (1 − cosθ)/θ² by series
        (T::cst(1.0) - th2 / 6.0 + th2 * th2 / 120.0, T::cst(0.5) - th2 / 24.0 + th2 * th2 / 720.0)
    } else {
        let th = th2.sqrt();
        (th.sin() / th, (T::cst(1.0) - th.cos()) / th2)
    };
    let k = skew(r);
    let k2 = k.mul(&k);
    let mut out = Mat3::identity();
    for i in 0..3 {
        for j in 0..3 {
            out.m[i][j] += a * k.m[i][j] + b * k2.m[i][j];
        }
    }
    out
}

/// The left Jacobian of SO(3): exp(φ + δ) = exp([J_l(φ)·δ]×)·exp(φ) +
/// O(δ²). J_l = I + (1 − cosθ)/θ²·[φ]× + (θ − sinθ)/θ³·[φ]×², by series
/// for small θ.
pub fn jl(phi: Vec3) -> Mat3 {
    let th2 = phi.norm2();
    let (a, b) = if th2 < 1e-4 {
        (0.5 - th2 / 24.0 + th2 * th2 / 720.0, 1.0 / 6.0 - th2 / 120.0 + th2 * th2 / 5040.0)
    } else {
        let th = th2.sqrt();
        let s = det::sin(0.5 * th);
        (2.0 * s * s / th2, (th - det::sin(th)) / (th2 * th))
    };
    let k = skew(phi);
    let k2 = k.mul(&k);
    let mut out = Mat3::identity();
    for i in 0..3 {
        for j in 0..3 {
            out.m[i][j] += a * k.m[i][j] + b * k2.m[i][j];
        }
    }
    out
}

/// Inverse of the left Jacobian of SO(3): for φ = log(R),
/// log(exp([ε]×)·R) = φ + J_l⁻¹(φ)·ε + O(ε²).
pub fn jl_inv<T: Real>(phi: Vec3<T>) -> Mat3<T> {
    let th2 = phi.norm2();
    // c = 1/θ² − (1 + cosθ) / (2θ sinθ)
    let c = if th2.val() < 1e-2 {
        T::cst(1.0 / 12.0) + th2 / 720.0 + th2 * th2 / 30240.0
    } else {
        let th = th2.sqrt();
        T::cst(1.0) / th2 - (T::cst(1.0) + th.cos()) / (th * th.sin() * 2.0)
    };
    let k = skew(phi);
    let k2 = k.mul(&k);
    let mut out = Mat3::identity();
    for i in 0..3 {
        for j in 0..3 {
            out.m[i][j] += k.m[i][j] * (-0.5) + c * k2.m[i][j];
        }
    }
    out
}

/// [v]× applied as a matrix: skew(v)·u = v × u.
pub fn skew<T: Real>(v: Vec3<T>) -> Mat3<T> {
    let z = T::zero();
    Mat3 { m: [[z, -v.z, v.y], [v.z, z, -v.x], [-v.y, v.x, z]] }
}

/// First-order perturbation of a rotation: (I + [δθ]×)·R. Exact for the
/// first derivative at δθ = 0, which is all forward-mode AD evaluates.
pub fn perturb_rot<T: Real>(r: &Mat3<f64>, dtheta: Vec3<T>) -> Mat3<T> {
    let rt = Mat3::<T>::cst(r);
    let mut out = rt;
    let s = skew(dtheta).mul(&rt);
    for i in 0..3 {
        for j in 0..3 {
            out.m[i][j] += s.m[i][j];
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exp_log_roundtrip() {
        let r = Vec3::new(0.3, -0.7, 0.2);
        let q = Quat::exp(r);
        let back = q.log();
        assert!((back - r).norm() < 1e-12);
        let m = q.to_mat();
        let lr = m.log_rot();
        assert!((lr - r).norm() < 1e-12);
        let q2 = Quat::from_mat(&m);
        assert!((q2.log() - r).norm() < 1e-12);
        let v = Vec3::new(1.0, 2.0, 3.0);
        assert!((q.rotate(v) - m.mul_vec(v)).norm() < 1e-12);
        let mg = exp_rot(r);
        for i in 0..3 {
            for j in 0..3 {
                assert!((mg.m[i][j] - m.m[i][j]).abs() < 1e-14);
            }
        }
    }

    #[test]
    fn jl_inv_matches_perturbation() {
        for &phi in &[Vec3::new(0.02, -0.03, 0.01), Vec3::new(0.4, 0.9, -0.3)] {
            let r = Mat3::exp_rot(phi);
            let eps = Vec3::new(1e-6, -2e-6, 1.5e-6);
            let lhs = Mat3::exp_rot(eps).mul(&r).log_rot() - phi;
            let rhs = jl_inv(phi).mul_vec(eps);
            assert!((lhs - rhs).norm() < 1e-11, "{lhs:?} vs {rhs:?}");
        }
    }
}
