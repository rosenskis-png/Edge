//! Deterministic transcendental functions.
//!
//! Native and wasm32 builds must produce bit-identical results. The platform
//! math library differs between targets in the last bits for sin/cos/exp/etc.,
//! so every transcendental call in the core goes through these wrappers, which
//! use the pure-Rust `libm` crate on all targets. `sqrt` is IEEE-754 correctly
//! rounded everywhere and may be used directly. Clippy enforces this policy
//! (see `clippy.toml`).

#[inline]
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}
#[inline]
pub fn cos(x: f64) -> f64 {
    libm::cos(x)
}
/// sin and cos of one argument, from one argument reduction: [`sin`] and
/// [`cos`]'s values bit for bit (the same kernels).
#[inline]
pub fn sincos(x: f64) -> (f64, f64) {
    libm::sincos(x)
}
#[inline]
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}
#[inline]
pub fn asin(x: f64) -> f64 {
    libm::asin(x)
}
#[inline]
pub fn acos(x: f64) -> f64 {
    libm::acos(x)
}
#[inline]
pub fn atan(x: f64) -> f64 {
    libm::atan(x)
}
#[inline]
pub fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}
#[inline]
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}
#[inline]
pub fn ln(x: f64) -> f64 {
    libm::log(x)
}
#[inline]
pub fn pow(x: f64, y: f64) -> f64 {
    libm::pow(x, y)
}
#[inline]
pub fn cbrt(x: f64) -> f64 {
    libm::cbrt(x)
}
#[inline]
pub fn tanh(x: f64) -> f64 {
    libm::tanh(x)
}
