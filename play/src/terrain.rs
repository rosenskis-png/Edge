//! Generated runs (decision 0013, "World"): a seeded height field down a
//! long trail. Shape, not snow: every part of it is the same snow.
//!
//! The run goes down +x. Its height is the sum of
//! - a fall-line profile whose pitch changes every 80–220 m between
//!   gentle and steep (at most 24°), with a gentle start and a flat
//!   runout;
//! - a trail that meanders, with a slow side tilt across it and banks
//!   that rise beyond its edges, so the run keeps you in;
//! - rollers across the trail (some only part of the way across), big
//!   enough to leave the snow at speed;
//! - knolls, scattered round mounds;
//! - small undulation, metres long and centimetres high.
//!
//! Each feature is C² (polynomial bumps (1 − u²)³, sines, a softplus
//! bank), so the surface's curvature, and the contact's load, never jump.
//! Deterministic from the seed (libm math), so a replay rebuilds the same
//! run on any machine.

use edge_core::math::det;
use edge_core::snow::HeightField;

/// Control point spacing (m).
pub const SPACING: f64 = 1.0;
/// The field's size (m): along the run, and across it.
pub const LENGTH: f64 = 1600.0;
pub const WIDTH: f64 = 200.0;
/// Where the run starts, along x (m).
pub const START_X: f64 = 40.0;

/// Splitmix64: a small deterministic generator.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed ^ 0x9e37_79b9_7f4a_7c15)
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    /// Uniform in [a, b).
    pub fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next_u64() >> 11) as f64 / (1u64 << 53) as f64)
    }
}

/// (1 − u²)³ for |u| < 1, else 0: a C² bump of height 1 and half-width 1.
fn bump(u: f64) -> f64 {
    if u.abs() >= 1.0 {
        0.0
    } else {
        let a = 1.0 - u * u;
        a * a * a
    }
}

/// Smooth step from 0 (u ≤ 0) to 1 (u ≥ 1), C².
fn smoothstep(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * u * (u * (u * 6.0 - 15.0) + 10.0)
}

/// ½(u + √(u² + r²)) − ½r: ≈ max(u, 0), rounded over r, C^∞.
fn ramp(u: f64, r: f64) -> f64 {
    0.5 * (u + (u * u + r * r).sqrt()) - 0.5 * r
}

struct Roller {
    x: f64,
    half: f64,
    height: f64,
    /// Lateral window: centre offset from the trail centre and half-width.
    y: f64,
    span: f64,
}

struct Knoll {
    x: f64,
    y: f64,
    radius: f64,
    height: f64,
}

/// What the generator made, for the session and the renderer.
pub struct Run {
    pub field: HeightField,
    /// The trail centre (m, y) at each control column along x.
    pub centre: Vec<f64>,
    /// Trail half-width (m) at each control column.
    pub half_width: Vec<f64>,
    /// Where the rollers are (x, m), for the camera to look over.
    pub rollers: Vec<f64>,
}

/// The run for `seed`. Field coordinates: x from 0 down the run, y from
/// −WIDTH/2 to +WIDTH/2 (the field's own origin sits at (0, −WIDTH/2)).
pub fn generate(seed: u64) -> Run {
    let mut rng = Rng::new(seed);
    let nx = (LENGTH / SPACING) as usize + 1;
    let ny = (WIDTH / SPACING) as usize + 1;
    let x_of = |i: usize| i as f64 * SPACING;
    // Pitch profile: segments of steady pitch, blended over 25–40 m.
    let mut knots = vec![(0.0, 9f64.to_radians()), (START_X + 30.0, 13f64.to_radians())];
    let mut x = START_X + 60.0;
    let runout = LENGTH - 160.0;
    while x < runout {
        let deg = match rng.range(0.0, 1.0) {
            u if u < 0.2 => rng.range(7.0, 11.0),
            u if u < 0.55 => rng.range(12.0, 17.0),
            u if u < 0.85 => rng.range(17.0, 22.0),
            _ => rng.range(21.0, 24.0),
        };
        knots.push((x, deg.to_radians()));
        x += rng.range(80.0, 220.0);
    }
    knots.push((runout, 4f64.to_radians()));
    let pitch = |x: f64| {
        let n = knots.len();
        if x >= knots[n - 1].0 {
            return knots[n - 1].1;
        }
        let k = knots.iter().rposition(|kn| kn.0 <= x).unwrap_or(0);
        let ((x0, p0), (x1, p1)) = (knots[k], knots[k + 1]);
        let blend = 35f64.min(0.6 * (x1 - x0));
        if x >= x1 - blend { p0 + (p1 - p0) * smoothstep((x - (x1 - blend)) / blend) } else { p0 }
    };
    // Base height: −∫ tan(pitch) dx, by the trapezoid rule on a fine grid.
    let sub = 8;
    let mut base = vec![0.0; nx];
    let mut z = 0.0;
    let dx = SPACING / sub as f64;
    for i in 1..nx {
        for k in 0..sub {
            let xa = x_of(i - 1) + k as f64 * dx;
            z -= 0.5 * dx * (det::tan(pitch(xa)) + det::tan(pitch(xa + dx)));
        }
        base[i] = z;
    }
    // Meander, width and side tilt: sums of slow sines.
    let mut sines = |n: usize, lmin: f64, lmax: f64, amp: f64| -> Vec<(f64, f64, f64)> { (0..n).map(|_| (core::f64::consts::TAU / rng.range(lmin, lmax), rng.range(0.0, core::f64::consts::TAU), amp * rng.range(0.5, 1.0))).collect() };
    let meander = sines(2, 400.0, 800.0, 12.0);
    let width = sines(2, 150.0, 400.0, 6.0);
    let tilt = sines(2, 180.0, 500.0, 0.07);
    let wobble = sines(5, 10.0, 30.0, 0.035);
    let wobble_dir: Vec<f64> = wobble.iter().map(|_| rng.range(-1.2, 1.2)).collect();
    let sum = |s: &[(f64, f64, f64)], x: f64| s.iter().map(|&(k, p, a)| a * det::sin(k * x + p)).sum::<f64>();
    // Fade the meander and tilt in after the start, so the start is clean.
    let fade = |x: f64| smoothstep((x - START_X) / 120.0);
    let centre: Vec<f64> = (0..nx).map(|i| fade(x_of(i)) * sum(&meander, x_of(i))).collect();
    let half_width: Vec<f64> = (0..nx).map(|i| 32.0 + sum(&width, x_of(i))).collect();
    // Rollers and knolls, after the start and before the runout.
    let mut rollers = Vec::new();
    let mut x = START_X + rng.range(90.0, 140.0);
    while x < runout - 60.0 {
        let full = rng.range(0.0, 1.0) < 0.6;
        // Faces at most 0.13 (7.4°) steeper than the pitch they sit on.
        let height = rng.range(0.4, 1.2);
        let half = (13.0 * height).max(6.0);
        let (y, span) = if full { (0.0, 200.0) } else { (rng.range(-18.0, 18.0), rng.range(10.0, 22.0)) };
        rollers.push(Roller { x, half, height, y, span });
        // Sometimes a second roller close behind: a pair to link.
        x += if rng.range(0.0, 1.0) < 0.3 { 2.2 * half + rng.range(6.0, 14.0) } else { rng.range(60.0, 160.0) };
    }
    let mut knolls = Vec::new();
    for _ in 0..(LENGTH / 18.0) as usize {
        let x = rng.range(START_X + 80.0, runout - 30.0);
        let height = rng.range(0.2, 0.8);
        knolls.push(Knoll { x, y: rng.range(-40.0, 40.0), radius: (13.0 * height).max(rng.range(5.0, 12.0)), height });
    }
    let mut zs = vec![0.0; nx * ny];
    let r_bank = 8.0;
    let bank = det::tan(24f64.to_radians());
    for j in 0..ny {
        let y = j as f64 * SPACING - 0.5 * WIDTH;
        for i in 0..nx {
            let x = x_of(i);
            let (c, hw) = (centre[i], half_width[i]);
            let d = y - c;
            let mut z = base[i] + fade(x) * sum(&tilt, x) * d;
            z += bank * (ramp(d - hw, r_bank) + ramp(-d - hw, r_bank));
            for r in &rollers {
                let u = (x - r.x) / r.half;
                if u.abs() < 1.0 {
                    let lat = if r.span >= 100.0 { 1.0 } else { bump((d - r.y) / r.span) };
                    z += r.height * bump(u) * lat;
                }
            }
            for k in &knolls {
                let (u, v) = ((x - k.x) / k.radius, (y - centre[i] - k.y) / k.radius);
                let q = u * u + v * v;
                if q < 1.0 {
                    z += k.height * bump(q.sqrt());
                }
            }
            for (w, &a) in wobble.iter().zip(&wobble_dir) {
                let (ca, sa) = (det::cos(a), det::sin(a));
                z += fade(x) * w.2 * det::sin(w.0 * (x * ca + y * sa) + w.1);
            }
            zs[j * nx + i] = z;
        }
    }
    let field = HeightField::new(nx, ny, SPACING, zs);
    Run { field, centre, half_width, rollers: rollers.iter().map(|r| r.x).collect() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runs_are_skiable_and_repeatable() {
        let a = generate(7);
        let b = generate(7);
        assert!(a.field.z == b.field.z);
        let f = &a.field;
        // Steepest slope on the trail at most 30°, and the surface curves
        // gently enough for the contact (κ ≤ 0.35 /m).
        let mut steepest = 0.0f64;
        for i in (60..f.nx - 60).step_by(3) {
            let x = i as f64 * SPACING;
            for dy in [-0.6, 0.0, 0.6].map(|f| f * a.half_width[i]) {
                let y = a.centre[i] + dy + 0.5 * WIDTH;
                let (gx, gy) = f.gradient(x, y);
                steepest = steepest.max((gx * gx + gy * gy).sqrt());
            }
        }
        assert!(steepest < det::tan(30f64.to_radians()), "steepest {}", det::atan(steepest).to_degrees());
        assert!(f.curvature_bound() < 0.35, "curvature {}", f.curvature_bound());
        assert!(!a.rollers.is_empty());
    }
}
