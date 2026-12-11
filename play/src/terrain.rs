//! Generated mountains (decision 0013, "World"; flight build: a peak with
//! the run starting at its summit, open in every direction). Shape, not snow:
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
/// The field's size (m): square, the summit at its centre. (LENGTH is x,
/// WIDTH is y.)
pub const LENGTH: f64 = 1300.0;
pub const WIDTH: f64 = 1300.0;
/// Where the run starts: the summit (field x, y; m).
pub const START: (f64, f64) = (0.5 * LENGTH, 0.5 * WIDTH);
/// The start's x (m), as the rest of the branch reads it.
pub const START_X: f64 = START.0;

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
pub(crate) fn bump(u: f64) -> f64 {
    if u.abs() >= 1.0 {
        0.0
    } else {
        let a = 1.0 - u * u;
        a * a * a
    }
}

/// Smooth step from 0 (u ≤ 0) to 1 (u ≥ 1), C².
pub(crate) fn smoothstep(u: f64) -> f64 {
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
    /// Where the run starts (field x, y; m) and its heading (rad from +x).
    pub start: (f64, f64),
    pub heading: f64,
    /// What each control point is: 0 snow, 1 rock, 2 a cornice or crevasse
    /// face (white, but deadly). Touching anything but snow ends the run.
    pub mask: Vec<u8>,
    /// Cornice lips, for the renderer: (x, y, downhill dx, dy, length, height).
    pub cornices: Vec<[f64; 6]>,
    /// Trees (field x, y, height m): the renderer draws them and the
    /// session counts hitting a trunk as a fall.
    pub trees: Vec<[f64; 3]>,
    /// Where the rock bands are (x, m), for the camera to look over.
    pub rollers: Vec<f64>,
    /// Race gates (x, y of the turning pole, y of the outer pole, colour
    /// 0 red / 1 blue): pass between the poles as x is crossed.
    pub gates: Vec<[f64; 4]>,
    /// Things for the renderer and the client's timing (kind, x, y, three
    /// parameters): see `events.rs`.
    pub decor: Vec<[f64; 6]>,
    /// The snow this level is skied on (index into `session::SNOWS`), if
    /// it sets one (a race is on hard snow).
    pub snow: Option<u32>,
    /// The skis this level is skied on (`mossner_ski`), if it sets them (a
    /// giant slalom on GS skis: at race speed a carver's ~16 m sidecut
    /// carves tighter than any lean balances, above √(g·R_sc) ≈ 12.5 m/s).
    pub ski: Option<&'static str>,
}

/// The mountain for `seed` (flight build): a peak at the field's centre,
/// falling away on every side, so a run can start at the summit and go in
/// any direction. Field coordinates: x and y from 0 to the field's size;
/// polar (r, θ) about the summit.
fn peak(seed: u64) -> Run {
    let mut rng = Rng::new(seed);
    let nx = (LENGTH / SPACING) as usize + 1;
    let ny = (WIDTH / SPACING) as usize + 1;
    let (cx, cy) = START;
    let r_max = 0.5 * LENGTH.min(WIDTH);
    // Radial pitch profile: a rounded summit, a blue shoulder, a red
    // pitch, then random pitches of 18–42° and benches, a runout, and a
    // lip at the field's edge that turns the skier back.
    let mut knots = vec![(0.0, 0.0), (14.0, 7f64.to_radians()), (40.0, rng.range(13.0, 16.0).to_radians()), (110.0, rng.range(20.0, 25.0).to_radians())];
    let mut r = rng.range(180.0, 230.0);
    let runout = r_max - 110.0;
    while r < runout {
        let (deg, len) = match rng.range(0.0, 1.0) {
            u if u < 0.2 => (rng.range(12.0, 18.0), rng.range(30.0, 60.0)),
            u if u < 0.6 => (rng.range(25.0, 33.0), rng.range(50.0, 110.0)),
            u if u < 0.9 => (rng.range(33.0, 38.0), rng.range(40.0, 90.0)),
            _ => (rng.range(38.0, 42.0), rng.range(30.0, 60.0)),
        };
        knots.push((r, deg.to_radians()));
        r += len;
    }
    knots.push((runout, 9f64.to_radians()));
    knots.push((r_max - 60.0, 2f64.to_radians()));
    knots.push((r_max - 30.0, -18f64.to_radians()));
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
    // B(r) = ∫ tan(pitch) dr on a 0.25 m grid, out past the corners.
    let dr = 0.25;
    let nr = ((r_max * 1.5) / dr) as usize + 2;
    let mut drop = vec![0.0; nr];
    for k in 1..nr {
        let ra = (k - 1) as f64 * dr;
        drop[k] = drop[k - 1] + 0.5 * dr * (det::tan(pitch(ra)) + det::tan(pitch(ra + dr)));
    }
    let drop_at = |r: f64| {
        let u = r / dr;
        let k = (u as usize).min(nr - 2);
        let f = u - k as f64;
        drop[k] * (1.0 - f) + drop[k + 1] * f
    };
    let tau = core::f64::consts::TAU;
    // Aspect: some sides steeper than others (±20%), smooth in θ.
    let aspect: Vec<(f64, f64)> = (1..=3).map(|_| (rng.range(0.0, tau), rng.range(0.03, 0.08))).collect();
    // Big ridges and bowls running down from the summit: harmonics in θ
    // whose height grows with r (side slopes ≤ ~0.35).
    let ridges: Vec<(f64, f64, f64)> = [3.0, 4.0, 5.0, 7.0].iter().map(|&n| (n, rng.range(0.0, tau), rng.range(0.012, 0.022))).collect();
    let mut sines = |n: usize, lmin: f64, lmax: f64, amp: f64| -> Vec<(f64, f64, f64, f64)> { (0..n).map(|_| (tau / rng.range(lmin, lmax), rng.range(0.0, tau), amp * rng.range(0.5, 1.0), rng.range(0.0, tau))).collect() };
    // Spines and gullies (λ 32–70 m), rolls (λ 120–300 m), and small
    // undulation, each a plane wave in a random direction.
    let spines = sines(4, 32.0, 70.0, 1.4);
    let rolls = sines(3, 120.0, 300.0, 4.0);
    let wobble = sines(5, 8.0, 24.0, 0.03);
    let env = sines(2, 150.0, 400.0, 1.0);
    let wave = |s: &[(f64, f64, f64, f64)], x: f64, y: f64| s.iter().map(|&(k, p, a, d)| a * det::sin(k * (x * det::cos(d) + y * det::sin(d)) + p)).sum::<f64>();
    // Everything fades in below the summit, so the top is clean.
    let fade = |r: f64| smoothstep((r - 30.0) / 150.0);
    // Rock bands: arcs of cliff at a radius, a drop over a length that
    // keeps κ ≈ 5.8·drop/len² ≤ 0.45.
    struct Arc {
        r: f64,
        drop: f64,
        len: f64,
        th: f64,
        cos_half: f64,
        wiggle: (f64, f64, f64),
    }
    let mut arcs = Vec::new();
    for _ in 0..10 {
        let drop = rng.range(5.0, 14.0);
        arcs.push(Arc { r: rng.range(150.0, runout - 40.0), drop, len: (5.8 * drop / 0.38).sqrt(), th: rng.range(0.0, tau), cos_half: det::cos(rng.range(0.15, 0.6)), wiggle: (rng.range(4.0, 9.0), rng.range(0.0, tau), rng.range(2.0, 6.0)) });
    }
    // Couloirs: radial channels 6–11 m deep, 12–20 m half-width.
    struct Chute {
        r0: f64,
        r1: f64,
        th: f64,
        depth: f64,
        half: f64,
    }
    let mut chutes = Vec::new();
    for _ in 0..7 {
        let r0 = rng.range(120.0, runout - 150.0);
        let half = rng.range(12.0, 20.0);
        chutes.push(Chute { r0, r1: r0 + rng.range(80.0, 200.0), th: rng.range(0.0, tau), depth: rng.range(0.4, 0.6) * half, half });
    }
    // Pillows: mounds 0.4–1.6 m.
    let mut mounds = Vec::new();
    for _ in 0..1500 {
        let height = rng.range(0.4, 1.6);
        let (rr, th) = (rng.range(70.0, runout), rng.range(0.0, tau));
        mounds.push((cx + rr * det::cos(th), cy + rr * det::sin(th), (6.0 * height).max(rng.range(4.0, 9.0)), height));
    }
    let mut zs = vec![0.0; nx * ny];
    for j in 0..ny {
        let y = j as f64 * SPACING;
        for i in 0..nx {
            let x = i as f64 * SPACING;
            let (dx, dy) = (x - cx, y - cy);
            let r = (dx * dx + dy * dy).sqrt();
            let th = det::atan2(dy, dx);
            let f = fade(r);
            let asp = 1.0 + aspect.iter().enumerate().map(|(n, &(p, a))| a * det::cos((n + 1) as f64 * th + p)).sum::<f64>();
            let mut z = -drop_at(r) * asp;
            // Ridges: amplitude ∝ r, held near the edge (no wall of ridges).
            let rr = r.min(r_max - 80.0);
            z += f * rr * ridges.iter().map(|&(n, p, a)| a * det::sin(n * th + p)).sum::<f64>();
            z += f * wave(&rolls, x, y);
            let e = (0.5 + 0.5 * wave(&env, x, y) / 1.5).clamp(0.0, 1.0);
            z += f * e * wave(&spines, x, y);
            for a in &arcs {
                let c = det::cos(th - a.th);
                if c > a.cos_half - 0.2 {
                    let lat = smoothstep((c - a.cos_half) / 0.2 + 0.5);
                    let rb = a.r + a.wiggle.2 * det::sin(a.wiggle.0 * th + a.wiggle.1);
                    let u = (r - rb) / a.len + 0.5;
                    if u > 0.0 {
                        z -= a.drop * smoothstep(u) * lat;
                    }
                }
            }
            for ch in &chutes {
                let c = det::cos(th - ch.th);
                if c > 0.0 && r > ch.r0 - ch.half && r < ch.r1 + ch.half {
                    let along = smoothstep((r - ch.r0 + ch.half) / (2.0 * ch.half)) * smoothstep((ch.r1 + ch.half - r) / (2.0 * ch.half));
                    let d = r * det::sin(th - ch.th) / ch.half;
                    z += ch.depth * along * (0.5 * bump(d / 2.2) - bump(d));
                }
            }
            for &(mx, my, rad, h) in &mounds {
                let (u, v) = ((x - mx) / rad, (y - my) / rad);
                let q = u * u + v * v;
                if q < 1.0 {
                    z += h * bump(q.sqrt());
                }
            }
            z += f * wave(&wobble, x, y);
            zs[j * nx + i] = z;
        }
    }
    let field = HeightField::new(nx, ny, SPACING, zs);
    // Trees on the lower slopes, below 130 m under the summit, on ≤ 34°.
    let mut trees = Vec::new();
    let mut tr = Rng::new(seed ^ 0x7aee);
    for _ in 0..9000 {
        let (x, y) = (tr.range(5.0, LENGTH - 5.0), tr.range(5.0, WIDTH - 5.0));
        let (gx, gy) = field.gradient(x, y);
        if field.height(x, y) < -130.0 - 25.0 * tr.range(0.0, 1.0) && gx * gx + gy * gy < 0.45 {
            trees.push([x, y, tr.range(6.0, 15.0)]);
        }
    }
    let mask = slope_mask(&field, 52.0);
    Run { field, centre: vec![0.0; nx], half_width: vec![r_max; nx], start: START, heading: 0.0, mask, cornices: Vec::new(), trees, rollers: arcs.iter().map(|a| a.r).collect(), gates: Vec::new(), decor: Vec::new(), snow: None, ski: None }
}


/// The levels: (name, one line on its vibe).
pub const LEVELS: [(&str, &str); 10] = [
    ("Open peak", "a big peak, open on every side: go where you like"),
    ("Summit block", "three lines off a rock summit: the ramp, the needle, the minefield"),
    ("Tree run", "steep glades, a gully, pillow drops: trees close in"),
    ("Cliff bands", "three bands of rock, 4 to 30 m: pick your drop"),
    ("Couloirs", "four chutes off one ridge: the funnel, the dogleg, the slot, the hourglass"),
    ("Ridge line", "a knife ridge: cornices on one side, rock on the other"),
    ("Spine wall", "55° spines and runnels above a bergschrund"),
    ("Hanging face", "a 52° face over a 55 m cliff: find the way off"),
    ("Giant slalom", "a winter-games GS: 40-odd gates on hard snow, against the clock"),
    ("Jump park", "two lines of table jumps, 9 to 26 m, and a 34 m big air"),
];

/// Rock (code 1) wherever the surface is steeper than `deg`.
pub(crate) fn slope_mask(f: &HeightField, deg: f64) -> Vec<u8> {
    let t = det::tan(deg.to_radians());
    let mut m = vec![0u8; f.nx * f.ny];
    for j in 0..f.ny {
        for i in 0..f.nx {
            let (gx, gy) = f.gradient(i as f64 * f.spacing, j as f64 * f.spacing);
            if gx * gx + gy * gy > t * t {
                m[j * f.nx + i] = 1;
            }
        }
    }
    m
}

/// The mountain for `seed` and level `level` (index into [`LEVELS`]).
pub fn generate(seed: u64, level: u32) -> Run {
    match level {
        2 => themed(seed, 2),
        1 | 3..=7 => crate::levels::generate(seed, level),
        8 => crate::events::giant_slalom(seed),
        9 => crate::events::jump_park(seed),
        _ => peak(seed),
    }
}

/// Pitch profile from knots (x, pitch rad), blended over up to 30 m, and
/// its drop ∫ tan(pitch) dx on a 0.25 m grid out to `len`.
pub(crate) fn profile(knots: &[(f64, f64)], len: f64) -> impl Fn(f64) -> f64 + use<> {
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
    let dr = 0.25;
    let nr = (len / dr) as usize + 2;
    let mut drop = vec![0.0; nr];
    for k in 1..nr {
        let a = (k - 1) as f64 * dr;
        drop[k] = drop[k - 1] + 0.5 * dr * (det::tan(pitch(a)) + det::tan(pitch(a + dr)));
    }
    move |x: f64| {
        let u = (x / dr).max(0.0);
        let k = (u as usize).min(nr - 2);
        let f = u - k as f64;
        drop[k] * (1.0 - f) + drop[k + 1] * f
    }
}

pub(crate) fn deg(d: f64) -> f64 {
    d.to_radians()
}

/// A themed level down +x: a run of `L` by `W` m between rising sides.
fn themed(seed: u64, level: u32) -> Run {
    let mut rng = Rng::new(seed.wrapping_mul(31).wrapping_add(level as u64));
    let tau = core::f64::consts::TAU;
    let (len, wid) = match level {
        2 => (900.0, 360.0),
        4 => (800.0, 300.0),
        5 => (900.0, 420.0),
        _ => (850.0, 380.0),
    };
    let nx = (len / SPACING) as usize + 1;
    let ny = (wid / SPACING) as usize + 1;
    let yc0 = 0.5 * wid;
    let mut j = |a: f64, b: f64| rng.range(a, b);
    // Pitch knots along the run.
    let knots: Vec<(f64, f64)> = match level {
        1 => vec![(0.0, deg(3.0)), (22.0, deg(18.0)), (55.0, deg(j(35.0, 39.0))), (230.0, deg(j(36.0, 40.0))), (330.0, deg(30.0)), (560.0, deg(j(24.0, 28.0))), (720.0, deg(10.0)), (800.0, deg(2.0))],
        2 => vec![(0.0, deg(5.0)), (30.0, deg(22.0)), (110.0, deg(j(29.0, 32.0))), (300.0, deg(j(33.0, 36.0))), (480.0, deg(j(26.0, 30.0))), (640.0, deg(j(31.0, 35.0))), (800.0, deg(10.0)), (860.0, deg(2.0))],
        3 => vec![(0.0, deg(5.0)), (30.0, deg(24.0)), (100.0, deg(j(31.0, 34.0))), (400.0, deg(j(34.0, 37.0))), (650.0, deg(j(30.0, 33.0))), (760.0, deg(10.0)), (820.0, deg(2.0))],
        4 => vec![(0.0, deg(4.0)), (25.0, deg(22.0)), (80.0, deg(32.0)), (130.0, deg(j(44.0, 47.0))), (430.0, deg(j(40.0, 44.0))), (500.0, deg(30.0)), (640.0, deg(20.0)), (740.0, deg(4.0))],
        _ => vec![(0.0, deg(4.0)), (25.0, deg(20.0)), (90.0, deg(j(26.0, 29.0))), (400.0, deg(j(28.0, 31.0))), (650.0, deg(j(22.0, 26.0))), (800.0, deg(8.0)), (870.0, deg(2.0))],
    };
    let drop = profile(&knots, len + 10.0);
    // The run's line wanders a little across the field.
    let wander: Vec<(f64, f64, f64)> = (0..2).map(|_| (tau / j(250.0, 500.0), j(0.0, tau), j(8.0, 22.0))).collect();
    let yc = |x: f64| yc0 + smoothstep((x - 60.0) / 150.0) * wander.iter().map(|&(k, p, a)| a * det::sin(k * x + p)).sum::<f64>();
    let mut sines = |n: usize, lmin: f64, lmax: f64, amp: f64| -> Vec<(f64, f64, f64, f64)> { (0..n).map(|_| (tau / j(lmin, lmax), j(0.0, tau), amp * j(0.5, 1.0), j(-1.4, 1.4))).collect() };
    let (sp_amp, roll_amp) = match level {
        1 => (1.4, 2.5),
        2 => (0.9, 3.0),
        3 => (1.2, 2.0),
        4 => (0.6, 1.0),
        _ => (0.8, 2.0),
    };
    let spines = sines(4, 30.0, 70.0, sp_amp);
    let rolls = sines(3, 110.0, 280.0, roll_amp);
    let wobble = sines(5, 8.0, 24.0, 0.03);
    let wave = |s: &[(f64, f64, f64, f64)], x: f64, y: f64| s.iter().map(|&(k, p, a, d)| a * det::sin(k * (x * det::cos(d) + y * det::sin(d)) + p)).sum::<f64>();
    let fade = |x: f64| smoothstep((x - 30.0) / 120.0);
    // Rock bands across the run: (x, drop, len, y, half-span, wiggle).
    let n_bands = match level {
        3 => 9,
        1 => 3,
        5 => 0,
        4 => 0,
        _ => 2,
    };
    let mut bands = Vec::new();
    let mut bx = 120.0 + j(0.0, 60.0);
    for _ in 0..n_bands {
        let d = if level == 3 { j(5.0, 14.0) } else { j(3.0, 7.0) };
        let span = if level == 3 && j(0.0, 1.0) < 0.4 { 1e3 } else { j(40.0, 130.0) };
        bands.push((bx, d, (5.8 * d / 0.38).sqrt(), j(-100.0, 100.0), span, (tau / j(80.0, 200.0), j(0.0, tau), j(2.0, 6.0))));
        bx += if level == 3 { j(55.0, 90.0) } else { j(120.0, 220.0) };
        if bx > len - 150.0 {
            break;
        }
    }
    // Mounds: pillows, or rock knobs on the rocky summit, or gendarmes on
    // the ridge's crest: (x, y, radius, height).
    let mut mounds = Vec::new();
    let (n_m, hmin, hmax, x0m, x1m) = match level {
        1 => (90, 1.5, 4.0, 35.0, 340.0),
        5 => (14, 1.5, 3.5, 60.0, 700.0),
        4 => (40, 0.4, 1.2, 480.0, 700.0),
        _ => (160, 0.4, 1.6, 80.0, len - 120.0),
    };
    for _ in 0..n_m {
        let h = j(hmin, hmax);
        let x = j(x0m, x1m);
        let y = if level == 5 { yc(x) + j(-3.0, 3.0) } else { yc(x) + j(-0.5, 0.5) * (wid - 80.0) };
        mounds.push((x, y, (6.0 * h).max(j(4.0, 9.0)), h));
    }
    // The ridge's cross profile: slope against distance s from the crest,
    // a rounded crest (κ 0.28 /m), 50° faces to 35 m, easing below.
    let ridge = {
        let ds = 0.25;
        let n = (wid / ds) as usize + 2;
        let face = det::tan(deg(50.0));
        let slope = |s: f64| {
            if s < face / 0.28 {
                0.28 * s
            } else if s < 35.0 {
                face
            } else if s < 70.0 {
                face + (0.62 - face) * smoothstep((s - 35.0) / 35.0)
            } else {
                0.62 + (0.2 - 0.62) * smoothstep((s - 70.0) / 70.0)
            }
        };
        let mut g = vec![0.0; n];
        for k in 1..n {
            let a = (k - 1) as f64 * ds;
            g[k] = g[k - 1] + 0.5 * ds * (slope(a) + slope(a + ds));
        }
        move |s: f64| {
            let u = (s / ds).max(0.0);
            let k = (u as usize).min(n - 2);
            let f = u - k as f64;
            g[k] * (1.0 - f) + g[k + 1] * f
        }
    };
    // The chute: half-width along x (narrows), walls 14 m high over 15 m.
    let chute_half = |x: f64| 14.0 + 5.0 * det::sin(x / 37.0) + 3.0 * det::sin(x / 13.0 + 1.0);
    let (c0, c1) = (95.0, 470.0);
    let mut zs = vec![0.0; nx * ny];
    for jj in 0..ny {
        let y = jj as f64 * SPACING;
        for i in 0..nx {
            let x = i as f64 * SPACING;
            let f = fade(x);
            let dy = y - yc(x);
            let mut z = -drop(x);
            // Sides rise at the field's edges, holding the skier in.
            let edge = (y.min(wid - y) - 40.0).max(-40.0);
            z += 25.0 * smoothstep(-edge / 40.0);
            if level == 5 {
                z -= smoothstep((x - 15.0) / 60.0) * ridge(dy.abs());
            }
            if level == 4 {
                let along = smoothstep((x - c0 + 30.0) / 60.0) * smoothstep((c1 + 30.0 - x) / 60.0);
                let h = chute_half(x);
                z += along * 14.0 * smoothstep((dy.abs() - h) / 15.0);
                    }
            z += f * wave(&rolls, x, y);
            z += f * wave(&spines, x, y);
            for &(xb0, d, l, yb, span, w) in &bands {
                let xb = xb0 + w.2 * det::sin(w.0 * y + w.1);
                let u = (x - xb) / l + 0.5;
                if u > 0.0 {
                    let lat = if span > 500.0 { 1.0 } else { smoothstep((span - (dy - yb).abs()) / 40.0 + 0.5) };
                    z -= d * smoothstep(u) * lat;
                }
            }
            for &(mx, my, r, h) in &mounds {
                let (u, v) = ((x - mx) / r, (y - my) / r);
                let q = u * u + v * v;
                if q < 1.0 {
                    z += h * bump(q.sqrt());
                }
            }
            z += f * wave(&wobble, x, y);
            zs[jj * nx + i] = z;
        }
    }
    let field = HeightField::new(nx, ny, SPACING, zs);
    // Trees: dense glades on the tree run (gaps where a slow wave is low),
    // a scatter low down elsewhere; never on ≥ 38°, the start, or a chute.
    let mut trees = Vec::new();
    let mut tr = Rng::new(seed ^ 0x7ee5 ^ level as u64);
    let glade: Vec<(f64, f64, f64, f64)> = (0..3).map(|_| (tau / tr.range(60.0, 160.0), tr.range(0.0, tau), 1.0, tr.range(-1.4, 1.4))).collect();
    let tries = if level == 2 { 14000 } else { 3500 };
    for _ in 0..tries {
        let (x, y) = (tr.range(60.0, len - 20.0), tr.range(10.0, wid - 10.0));
        let (gx, gy) = field.gradient(x, y);
        if gx * gx + gy * gy > det::tan(deg(38.0)) * det::tan(deg(38.0)) {
            continue;
        }
        let ok = match level {
            2 => x > 70.0 && wave(&glade, x, y) > -0.6 + 0.9 * tr.range(0.0, 1.0),
            4 => x > c1 + 60.0 && tr.range(0.0, 1.0) < 0.6,
            _ => x > 0.62 * len && tr.range(0.0, 1.0) < 0.5,
        };
        if ok {
            trees.push([x, y, tr.range(6.0, 16.0)]);
        }
    }
    let centre: Vec<f64> = (0..nx).map(|i| yc(i as f64 * SPACING) - yc0).collect();
    let mask = slope_mask(&field, 52.0);
    Run { field, centre, half_width: vec![0.5 * wid - 40.0; nx], start: (12.0, yc(12.0)), heading: 0.0, mask, cornices: Vec::new(), trees, rollers: bands.iter().map(|b| b.0).collect(), gates: Vec::new(), decor: Vec::new(), snow: None, ski: None }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mountains_are_steep_and_repeatable() {
        let a = generate(7, 0);
        let b = generate(7, 0);
        assert!(a.field.z == b.field.z);
        let f = &a.field;
        let (mut steep, mut n) = (0usize, 0usize);
        let mut steepest = 0.0f64;
        for i in (10..f.nx - 10).step_by(5) {
            for j in (10..f.ny - 10).step_by(5) {
                let (dx, dy) = (i as f64 * SPACING - START.0, j as f64 * SPACING - START.1);
                if !(150.0..520.0).contains(&(dx * dx + dy * dy).sqrt()) {
                    continue;
                }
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

    #[test]
    fn levels_build_within_the_curvature_bound() {
        for l in 1..LEVELS.len() as u32 {
            let t0 = std::time::Instant::now();
            let r = generate(3, l);
            let f = &r.field;
            let mut steepest = 0.0f64;
            for i in (5..f.nx - 5).step_by(3) {
                for j in (25..f.ny - 25).step_by(3) {
                    let (gx, gy) = f.gradient(i as f64 * SPACING, j as f64 * SPACING);
                    steepest = steepest.max((gx * gx + gy * gy).sqrt());
                }
            }
            let rock = r.mask.iter().filter(|&&c| c != 0).count() as f64 / r.mask.len() as f64;
            eprintln!("{}: {:.0}x{:.0} m at {} m, steepest {:.1}°, snow curvature bound {:.3}, rock {:.0}%, trees {}, cornices {}, {:.2} s", LEVELS[l as usize].0, (f.nx - 1) as f64 * f.spacing, (f.ny - 1) as f64 * f.spacing, f.spacing, det::atan(steepest).to_degrees(), f.curvature_bound(), rock * 100.0, r.trees.len(), r.cornices.len(), t0.elapsed().as_secs_f64());
            assert!(f.curvature_bound() < 1.6, "{} curvature {}", l, f.curvature_bound());
            let (sx, sy) = r.start;
            assert!(r.mask[(sy / f.spacing).round() as usize * f.nx + (sx / f.spacing).round() as usize] == 0, "{} starts on rock", l);
        }
    }
}
