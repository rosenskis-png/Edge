//! Generated mountains (decision 0013, "World"; this branch: big-mountain
//! free skiing). A seeded height field down an open face. Shape, not snow:
//! every part of it is the same snow.
//!
//! The face goes down +x. Its height is the sum of
//! - a fall-line profile: pitches of 26–44° for 60–220 m, broken by
//!   benches of 12–20°, after a 20° start, ending in a runout;
//! - bowls and ridges across the face, a few hundred metres wide;
//! - spines and gullies running down the fall line, tens of metres apart;
//! - rock bands: steps of 5–14 m across part of the face, steep (50–60°)
//!   but rounded, so the contact's curvature bound stays small;
//! - couloirs: narrow channels several metres deep between their walls;
//! - pillows, round mounds of a metre or so;
//! - small undulation, metres long and centimetres high.
//!
//! Each feature is C² (polynomial bumps (1 − u²)³, smoothsteps, sines), so
//! the surface's curvature, and the contact's load, never jump.
//! Deterministic from the seed (libm math), so a replay rebuilds the same
//! mountain on any machine.

use edge_core::math::det;
use edge_core::snow::HeightField;

/// Control point spacing (m).
pub const SPACING: f64 = 2.0;
/// The field's size (m): along the face, and across it.
pub const LENGTH: f64 = 2400.0;
pub const WIDTH: f64 = 600.0;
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

/// What the generator made, for the session and the renderer.
pub struct Run {
    pub field: HeightField,
    /// The start line's y (m) at each control column along x: where the
    /// skier starts, and the middle of the face for the camera.
    pub centre: Vec<f64>,
    /// Half-width (m) of the open face at each control column.
    pub half_width: Vec<f64>,
    /// Where the rock bands are (x, m), for the camera to look over.
    pub rollers: Vec<f64>,
}

struct Band {
    x: f64,
    drop: f64,
    len: f64,
    y: f64,
    span: f64,
    wiggle: (f64, f64, f64),
}

struct Couloir {
    x0: f64,
    x1: f64,
    y: f64,
    depth: f64,
    half: f64,
    bend: (f64, f64, f64),
}

struct Mound {
    x: f64,
    y: f64,
    radius: f64,
    height: f64,
}

/// The mountain for `seed`. Field coordinates: x from 0 down the face, y
/// from −WIDTH/2 to +WIDTH/2 (the field's own origin sits at (0, −WIDTH/2)).
pub fn generate(seed: u64) -> Run {
    let mut rng = Rng::new(seed);
    let nx = (LENGTH / SPACING) as usize + 1;
    let ny = (WIDTH / SPACING) as usize + 1;
    let x_of = |i: usize| i as f64 * SPACING;
    // Pitch profile: segments of steady pitch, blended over up to 30 m.
    let mut knots = vec![(0.0, 8f64.to_radians()), (START_X + 30.0, 12f64.to_radians())];
    let mut x = START_X + 90.0;
    let runout = LENGTH - 200.0;
    // First pitches to find your feet on: blue, then red.
    knots.push((x, rng.range(15.0, 18.0).to_radians()));
    x += rng.range(150.0, 220.0);
    knots.push((x, rng.range(21.0, 25.0).to_radians()));
    x += rng.range(120.0, 200.0);
    while x < runout {
        let (deg, len) = match rng.range(0.0, 1.0) {
            u if u < 0.2 => (rng.range(12.0, 20.0), rng.range(40.0, 90.0)),
            u if u < 0.55 => (rng.range(26.0, 33.0), rng.range(80.0, 220.0)),
            u if u < 0.88 => (rng.range(33.0, 39.0), rng.range(70.0, 180.0)),
            _ => (rng.range(39.0, 44.0), rng.range(50.0, 120.0)),
        };
        knots.push((x, deg.to_radians()));
        x += len;
    }
    knots.push((runout, 8f64.to_radians()));
    let pitch = |x: f64| {
        let n = knots.len();
        if x >= knots[n - 1].0 {
            return knots[n - 1].1;
        }
        let k = knots.iter().rposition(|kn| kn.0 <= x).unwrap_or(0);
        let ((x0, p0), (x1, p1)) = (knots[k], knots[k + 1]);
        let blend = 30f64.min(0.5 * (x1 - x0));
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
    let tau = core::f64::consts::TAU;
    let mut sines = |n: usize, lmin: f64, lmax: f64, amp: f64| -> Vec<(f64, f64, f64)> { (0..n).map(|_| (tau / rng.range(lmin, lmax), rng.range(0.0, tau), amp * rng.range(0.5, 1.0))).collect() };
    // Bowls and ridges: slope amplitude (amp·k) at most ~0.35 across.
    let bowls = sines(3, 180.0, 360.0, 12.0);
    let bowl_drift = sines(3, 300.0, 700.0, 40.0);
    // Spines and gullies: λ 24–60 m, side slopes up to ~0.45.
    let spines = sines(3, 32.0, 70.0, 1.8);
    let spine_drift = sines(3, 120.0, 300.0, 10.0);
    let spine_env = sines(3, 150.0, 400.0, 1.0);
    let wobble = sines(5, 8.0, 24.0, 0.03);
    let wobble_dir: Vec<f64> = wobble.iter().map(|_| rng.range(-1.2, 1.2)).collect();
    let sum = |s: &[(f64, f64, f64)], x: f64| s.iter().map(|&(k, p, a)| a * det::sin(k * x + p)).sum::<f64>();
    // Everything fades in after the start, so the start is clean.
    let fade = |x: f64| smoothstep((x - START_X - 40.0) / 250.0);
    let centre = vec![0.0; nx];
    let half_width = vec![0.5 * WIDTH - 40.0; nx];
    // Rock bands: a drop over a length that keeps κ ≈ 5.8·drop/len² ≤ 0.45.
    let mut bands = Vec::new();
    let mut x = START_X + rng.range(400.0, 480.0);
    while x < runout - 80.0 {
        let drop = rng.range(5.0, 14.0);
        let len = (5.8 * drop / 0.38).sqrt();
        let (y, span) = if rng.range(0.0, 1.0) < 0.35 { (rng.range(-60.0, 60.0), 600.0) } else { (rng.range(-200.0, 200.0), rng.range(50.0, 160.0)) };
        bands.push(Band { x, drop, len, y, span, wiggle: (tau / rng.range(100.0, 220.0), rng.range(0.0, tau), rng.range(3.0, 7.0)) });
        x += rng.range(90.0, 260.0);
    }
    // Couloirs: channels 6–11 m deep, 12–20 m half-width, 80–260 m long.
    let mut couloirs = Vec::new();
    for _ in 0..(LENGTH / 220.0) as usize {
        let x0 = rng.range(START_X + 420.0, runout - 120.0);
        let half = rng.range(12.0, 20.0);
        couloirs.push(Couloir { x0, x1: x0 + rng.range(80.0, 260.0), y: rng.range(-220.0, 220.0), depth: rng.range(0.4, 0.6) * half, half, bend: (tau / rng.range(80.0, 200.0), rng.range(0.0, tau), rng.range(3.0, 10.0)) });
    }
    // Pillows: mounds 0.4–1.6 m, faces gentle enough to ride over.
    let mut mounds = Vec::new();
    for _ in 0..(LENGTH * WIDTH / 900.0) as usize {
        let height = rng.range(0.4, 1.6);
        mounds.push(Mound { x: rng.range(START_X + 80.0, runout), y: rng.range(-0.5 * WIDTH, 0.5 * WIDTH), radius: (6.0 * height).max(rng.range(4.0, 9.0)), height });
    }
    let mut zs = vec![0.0; nx * ny];
    for j in 0..ny {
        let y = j as f64 * SPACING - 0.5 * WIDTH;
        for i in 0..nx {
            let x = x_of(i);
            let f = fade(x);
            let mut z = base[i];
            z += f * bowls.iter().zip(&bowl_drift).map(|(&(k, p, a), _)| a * det::sin(k * (y - sum(&bowl_drift, x)) + p)).sum::<f64>();
            let env = (0.5 + 0.5 * sum(&spine_env, x) / 1.5).clamp(0.0, 1.0);
            z += f * env * sum(&spines, y - sum(&spine_drift, x));
            for b in &bands {
                let xb = b.x + b.wiggle.2 * det::sin(b.wiggle.0 * y + b.wiggle.1);
                let u = (x - xb) / b.len + 0.5;
                if u > 0.0 {
                    let lat = if b.span >= 500.0 { 1.0 } else { smoothstep((b.span - (y - b.y).abs()) / 40.0 + 0.5) };
                    z -= b.drop * smoothstep(u) * lat;
                }
            }
            for c in &couloirs {
                if x > c.x0 - c.half && x < c.x1 + c.half {
                    let along = smoothstep((x - c.x0 + c.half) / (2.0 * c.half)) * smoothstep((c.x1 + c.half - x) / (2.0 * c.half));
                    let yc = c.y + c.bend.2 * det::sin(c.bend.0 * x + c.bend.1);
                    let d = (y - yc) / c.half;
                    // The channel, with rock walls standing above it.
                    z += c.depth * along * (0.5 * bump(d / 2.2) - bump(d));
                }
            }
            for m in &mounds {
                let (u, v) = ((x - m.x) / m.radius, (y - m.y) / m.radius);
                let q = u * u + v * v;
                if q < 1.0 {
                    z += m.height * bump(q.sqrt());
                }
            }
            for (w, &a) in wobble.iter().zip(&wobble_dir) {
                let (ca, sa) = (det::cos(a), det::sin(a));
                z += f * w.2 * det::sin(w.0 * (x * ca + y * sa) + w.1);
            }
            zs[j * nx + i] = z;
        }
    }
    let field = HeightField::new(nx, ny, SPACING, zs);
    Run { field, centre, half_width, rollers: bands.iter().map(|b| b.x).collect() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mountains_are_steep_and_repeatable() {
        let a = generate(7);
        let b = generate(7);
        assert!(a.field.z == b.field.z);
        let f = &a.field;
        let (mut steep, mut n) = (0usize, 0usize);
        let mut steepest = 0.0f64;
        for i in (60..f.nx - 120).step_by(5) {
            for j in (10..f.ny - 10).step_by(5) {
                let (gx, gy) = f.gradient(i as f64 * SPACING, j as f64 * SPACING);
                let g = (gx * gx + gy * gy).sqrt();
                steepest = steepest.max(g);
                steep += (g > det::tan(30f64.to_radians())) as usize;
                n += 1;
            }
        }
        let share = steep as f64 / n as f64;
        eprintln!("steepest {:.1}°, share over 30° {:.2}, curvature bound {:.3}", det::atan(steepest).to_degrees(), share, f.curvature_bound());
        assert!(share > 0.25, "share {share}");
        assert!(f.curvature_bound() < 0.75, "curvature {}", f.curvature_bound());
        assert!(!a.rollers.is_empty());
    }
}
