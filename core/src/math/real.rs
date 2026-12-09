//! Scalar abstraction for forward-mode automatic differentiation.
//!
//! Force laws (snow contact, elastic joints) are written once, generic over
//! [`Real`]. Evaluated with `f64` they give forces; evaluated with
//! [`Dual<N>`] seeded on the N configuration perturbations they also give the
//! exact Jacobian the implicit solver needs. No hand-derived tangents to drift
//! out of sync with the force law.

use super::det;
use core::fmt::Debug;
use core::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

pub trait Real:
    'static
    + Copy
    + Debug
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
    + Add<f64, Output = Self>
    + Sub<f64, Output = Self>
    + Mul<f64, Output = Self>
    + Div<f64, Output = Self>
{
    /// A constant (zero derivative).
    fn cst(x: f64) -> Self;
    /// The value part.
    fn val(self) -> f64;
    fn sqrt(self) -> Self;
    fn sin(self) -> Self;
    fn cos(self) -> Self;
    fn atan2(self, x: Self) -> Self;
    fn acos(self) -> Self;

    #[inline]
    fn zero() -> Self {
        Self::cst(0.0)
    }
    #[inline]
    fn abs(self) -> Self {
        if self.val() < 0.0 { -self } else { self }
    }
    /// Maximum by value (the derivative follows the selected branch).
    #[inline]
    fn max_r(self, o: Self) -> Self {
        if self.val() >= o.val() { self } else { o }
    }
    /// Minimum by value (the derivative follows the selected branch).
    #[inline]
    fn min_r(self, o: Self) -> Self {
        if self.val() <= o.val() { self } else { o }
    }
    #[inline]
    fn sq(self) -> Self {
        self * self
    }
}

impl Real for f64 {
    #[inline]
    fn cst(x: f64) -> Self {
        x
    }
    #[inline]
    fn val(self) -> f64 {
        self
    }
    #[inline]
    fn sqrt(self) -> Self {
        f64::sqrt(self)
    }
    #[inline]
    fn sin(self) -> Self {
        det::sin(self)
    }
    #[inline]
    fn cos(self) -> Self {
        det::cos(self)
    }
    #[inline]
    fn atan2(self, x: Self) -> Self {
        det::atan2(self, x)
    }
    #[inline]
    fn acos(self) -> Self {
        det::acos(self)
    }
}

/// Forward-mode dual number with `N` derivative directions.
#[derive(Clone, Copy, Debug)]
pub struct Dual<const N: usize> {
    pub v: f64,
    pub d: [f64; N],
}

impl<const N: usize> Dual<N> {
    #[inline]
    pub fn new(v: f64, d: [f64; N]) -> Self {
        Self { v, d }
    }
    /// The variable with index `i` (derivative 1 in direction i).
    #[inline]
    pub fn var(v: f64, i: usize) -> Self {
        let mut d = [0.0; N];
        d[i] = 1.0;
        Self { v, d }
    }
    #[inline]
    fn chain(self, v: f64, dv: f64) -> Self {
        let mut d = self.d;
        for x in d.iter_mut() {
            *x *= dv;
        }
        Self { v, d }
    }
}

impl<const N: usize> Add for Dual<N> {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self {
        let mut d = self.d;
        for i in 0..N {
            d[i] += o.d[i];
        }
        Self { v: self.v + o.v, d }
    }
}
impl<const N: usize> Sub for Dual<N> {
    type Output = Self;
    #[inline]
    fn sub(self, o: Self) -> Self {
        let mut d = self.d;
        for i in 0..N {
            d[i] -= o.d[i];
        }
        Self { v: self.v - o.v, d }
    }
}
impl<const N: usize> Mul for Dual<N> {
    type Output = Self;
    #[inline]
    fn mul(self, o: Self) -> Self {
        let mut d = [0.0; N];
        for i in 0..N {
            d[i] = self.d[i] * o.v + self.v * o.d[i];
        }
        Self { v: self.v * o.v, d }
    }
}
impl<const N: usize> Div for Dual<N> {
    type Output = Self;
    #[inline]
    fn div(self, o: Self) -> Self {
        let inv = 1.0 / o.v;
        let v = self.v * inv;
        let mut d = [0.0; N];
        for i in 0..N {
            d[i] = (self.d[i] - v * o.d[i]) * inv;
        }
        Self { v, d }
    }
}
impl<const N: usize> Neg for Dual<N> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        let mut d = self.d;
        for x in d.iter_mut() {
            *x = -*x;
        }
        Self { v: -self.v, d }
    }
}
impl<const N: usize> Add<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn add(self, o: f64) -> Self {
        Self { v: self.v + o, d: self.d }
    }
}
impl<const N: usize> Sub<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn sub(self, o: f64) -> Self {
        Self { v: self.v - o, d: self.d }
    }
}
impl<const N: usize> Mul<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn mul(self, o: f64) -> Self {
        let mut d = self.d;
        for x in d.iter_mut() {
            *x *= o;
        }
        Self { v: self.v * o, d }
    }
}
impl<const N: usize> Div<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn div(self, o: f64) -> Self {
        self * (1.0 / o)
    }
}
impl<const N: usize> AddAssign for Dual<N> {
    #[inline]
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl<const N: usize> SubAssign for Dual<N> {
    #[inline]
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}
impl<const N: usize> MulAssign for Dual<N> {
    #[inline]
    fn mul_assign(&mut self, o: Self) {
        *self = *self * o;
    }
}
impl<const N: usize> DivAssign for Dual<N> {
    #[inline]
    fn div_assign(&mut self, o: Self) {
        *self = *self / o;
    }
}

impl<const N: usize> Real for Dual<N> {
    #[inline]
    fn cst(x: f64) -> Self {
        Self { v: x, d: [0.0; N] }
    }
    #[inline]
    fn val(self) -> f64 {
        self.v
    }
    #[inline]
    fn sqrt(self) -> Self {
        let s = f64::sqrt(self.v);
        // d sqrt = 1/(2 sqrt); at exactly zero the derivative is undefined —
        // callers must not take sqrt of a quantity that is zero with nonzero
        // derivative (use squared norms instead).
        let dv = if s > 0.0 { 0.5 / s } else { 0.0 };
        self.chain(s, dv)
    }
    #[inline]
    fn sin(self) -> Self {
        self.chain(det::sin(self.v), det::cos(self.v))
    }
    #[inline]
    fn cos(self) -> Self {
        self.chain(det::cos(self.v), -det::sin(self.v))
    }
    #[inline]
    fn atan2(self, x: Self) -> Self {
        let v = det::atan2(self.v, x.v);
        let r2 = self.v * self.v + x.v * x.v;
        let mut d = [0.0; N];
        if r2 > 0.0 {
            for i in 0..N {
                d[i] = (x.v * self.d[i] - self.v * x.d[i]) / r2;
            }
        }
        Self { v, d }
    }
    #[inline]
    fn acos(self) -> Self {
        let v = det::acos(self.v);
        let s = 1.0 - self.v * self.v;
        let dv = if s > 0.0 { -1.0 / f64::sqrt(s) } else { 0.0 };
        self.chain(v, dv)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fd<F: Fn(f64) -> f64>(f: F, x: f64) -> f64 {
        let h = 1e-6;
        (f(x + h) - f(x - h)) / (2.0 * h)
    }

    #[test]
    fn dual_matches_finite_differences() {
        let g = |x: Dual<1>| (x.sin() * x + x.sqrt() / (x + 2.0)).atan2(x.cos() + 3.0);
        let gf = |x: f64| det::atan2(det::sin(x) * x + x.sqrt() / (x + 2.0), det::cos(x) + 3.0);
        for &x in &[0.3, 1.1, 2.7] {
            let ad = g(Dual::var(x, 0)).d[0];
            let num = fd(gf, x);
            assert!((ad - num).abs() < 1e-7, "x={x} ad={ad} fd={num}");
        }
    }
}
