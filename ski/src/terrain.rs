//! One area of the mountain (0018): a height field with its runs, trees and
//! signs. Downhill is +x. Generated from a seed; a game's geometry, not
//! measured terrain.

use edge_core::math::det;
use edge_core::snow::HeightField;

/// A small deterministic generator (xorshift64*).
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }
    pub fn next(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
}

fn smoothstep(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * u * (u * (u * 6.0 - 15.0) + 10.0)
}

fn bump(u: f64) -> f64 {
    if u.abs() >= 1.0 { 0.0 } else { (1.0 - u * u).powi(2) }
}

/// A run: a centre line y(x) and a half width (m), and its rating from the
/// steepest 20 m along it (0018: green ≤ 14°, blue ≤ 25°, black ≤ 35°).
#[derive(Clone, Debug)]
pub struct Run {
    pub name: &'static str,
    pub centre: Vec<f64>,
    pub half: f64,
    pub x0: f64,
    pub x1: f64,
    pub rating: u8,
}

pub struct Area {
    pub name: &'static str,
    pub seed: u64,
    pub field: HeightField,
    pub runs: Vec<Run>,
    /// Trees: x, y, height (m).
    pub trees: Vec<[f64; 3]>,
    /// Start: x, y, heading (rad from +x).
    pub start: (f64, f64, f64),
}

impl Area {
    pub fn height(&self, x: f64, y: f64) -> f64 {
        self.field.height(x, y)
    }
    pub fn slope_deg(&self, x: f64, y: f64) -> f64 {
        let (gx, gy) = self.field.gradient(x, y);
        det::atan((gx * gx + gy * gy).sqrt()).to_degrees()
    }
}

/// The meadow (lift A, 0018): greens and blues winding through trees and
/// crossing, on soft groomed snow. About 1.2 km down and 0.4 km across.
pub fn meadow(seed: u64) -> Area {
    let mut rng = Rng::new(seed);
    let (len, wid, sp) = (1200.0, 420.0, 1.0);
    let (nx, ny) = ((len / sp) as usize + 1, (wid / sp) as usize + 1);
    // The fall line's pitch along x: a gentle top, a blue middle with two
    // steeper rolls, and a run-out.
    let knots = [(0.0, 6.0), (60.0, 11.0), (200.0, 15.0), (330.0, 19.0), (420.0, 13.0), (560.0, 21.0), (680.0, 16.0), (820.0, 12.0), (960.0, 18.0), (1080.0, 10.0), (1200.0, 3.0)];
    let pitch = |x: f64| {
        let k = knots.iter().position(|&(kx, _)| kx > x).unwrap_or(knots.len() - 1).max(1);
        let (x0, p0) = knots[k - 1];
        let (x1, p1) = knots[k];
        let u = smoothstep((x - x0) / (x1 - x0).max(1e-9));
        (p0 + (p1 - p0) * u).to_radians()
    };
    let mut drop = vec![0.0; nx];
    for i in 1..nx {
        let x = (i as f64 - 0.5) * sp;
        drop[i] = drop[i - 1] + det::tan(pitch(x)) * sp;
    }
    // Long, low waves across the whole area, and a fall line that wanders
    // sideways so the runs have a cross-slope to play with.
    let waves: Vec<(f64, f64, f64, f64)> = (0..6).map(|_| (rng.range(80.0, 260.0), rng.range(0.0, std::f64::consts::TAU), rng.range(-0.6, 0.6), rng.range(0.4, 1.4))).collect();
    // Runs: two blues and a green, winding and crossing.
    let mk = |rng: &mut Rng, y0: f64, amp: f64, wl: f64| -> Vec<f64> {
        let ph = rng.range(0.0, std::f64::consts::TAU);
        (0..nx).map(|i| y0 + amp * det::sin(i as f64 * sp * std::f64::consts::TAU / wl + ph)).collect()
    };
    let mut runs = vec![
        Run { name: "Bluebird", centre: mk(&mut rng, 0.5 * wid, 90.0, 520.0), half: 22.0, x0: 20.0, x1: 1180.0, rating: 0 },
        Run { name: "Larch Lane", centre: mk(&mut rng, 0.5 * wid, 120.0, 380.0), half: 16.0, x0: 20.0, x1: 1180.0, rating: 0 },
        Run { name: "Meadowsweet", centre: mk(&mut rng, 0.5 * wid, 60.0, 700.0), half: 28.0, x0: 20.0, x1: 1180.0, rating: 0 },
    ];
    // Rollers on Bluebird: smooth humps whose back sides are the landings.
    let mut rollers = Vec::new();
    let mut x = 470.0;
    while x < 640.0 {
        rollers.push((x, runs[0].centre[x as usize], rng.range(0.6, 1.2)));
        x += rng.range(28.0, 40.0);
    }
    let mut z = vec![0.0; nx * ny];
    for j in 0..ny {
        let y = j as f64 * sp;
        for i in 0..nx {
            let x = i as f64 * sp;
            let mut h = -drop[i];
            for &(wl, ph, dir, a) in &waves {
                h += a * smoothstep((x - 30.0) / 80.0) * det::sin((x * det::cos(dir) + y * det::sin(dir)) * std::f64::consts::TAU / wl + ph);
            }
            for &(rx, ry, rh) in &rollers {
                h += rh * bump((x - rx) / 10.0) * bump((y - ry) / 26.0);
            }
            // Walls at the sides hold the skier in.
            let e = y.min(wid - y);
            h += 25.0 * smoothstep((24.0 - e) / 20.0);
            z[j * nx + i] = h;
        }
    }
    let field = HeightField::new(nx, ny, sp, z);
    // Trees off the runs, and none on the walls' tops.
    let mut trees = Vec::new();
    let near = |runs: &[Run], x: f64, y: f64| -> f64 {
        let i = ((x / sp) as usize).min(nx - 1);
        runs.iter().map(|r| (y - r.centre[i]).abs() - r.half).fold(f64::INFINITY, f64::min)
    };
    for _ in 0..9000 {
        let (x, y) = (rng.range(10.0, len - 10.0), rng.range(26.0, wid - 26.0));
        let d = near(&runs, x, y);
        if d > 2.0 && rng.next() < smoothstep((d - 2.0) / 10.0) {
            trees.push([x, y, rng.range(7.0, 17.0)]);
        }
    }
    // Ratings from the steepest 20 m along each run's centre.
    for r in &mut runs {
        let mut worst: f64 = 0.0;
        let mut x = r.x0;
        while x + 20.0 < r.x1 {
            let (i0, i1) = (x as usize, (x + 20.0) as usize);
            let dz = field.height(x, r.centre[i0]) - field.height(x + 20.0, r.centre[i1]);
            let dy = r.centre[i1] - r.centre[i0];
            worst = worst.max(det::atan(dz / (400.0 + dy * dy).sqrt()).to_degrees());
            x += 5.0;
        }
        r.rating = if worst <= 14.0 { 0 } else if worst <= 25.0 { 1 } else if worst <= 35.0 { 2 } else { 3 };
    }
    let y0 = runs[2].centre[25];
    Area { name: "Meadow", seed, field, runs, trees, start: (25.0, y0, 0.0) }
}
