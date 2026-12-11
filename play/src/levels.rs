//! Flight build: authored levels (docs/functional-branch.md, "fourth
//! pass"). Each level is a designed set of lines down a face, not noise:
//! chutes cut through rock, cliff bands of chosen heights, cornices,
//! crevasses, rock islands. The seed varies details, not structure.
//!
//! Rock is its own material here: the mask marks rock (1) and cornice or
//! crevasse faces (2), and the session ends the run when the skier touches
//! either. That is what lets these faces be sharp: the field's curvature
//! bound (the contact's culling margin) is taken over snow only, where the
//! skis ride. Grid 1 m.

use edge_core::math::det;
use edge_core::snow::HeightField;

use crate::terrain::{Rng, Run, bump, deg, profile, smoothstep};

pub const SNOW: u8 = 0;
pub const ROCK: u8 = 1;
pub const DROP: u8 = 2;
const SP: f64 = 1.0;
const TAU: f64 = core::f64::consts::TAU;

pub(crate) type Waves = Vec<(f64, f64, f64, f64)>;

pub(crate) fn waves(rng: &mut Rng, n: usize, lmin: f64, lmax: f64, amp: f64) -> Waves {
    (0..n).map(|_| (TAU / rng.range(lmin, lmax), rng.range(0.0, TAU), amp * rng.range(0.5, 1.0), rng.range(0.0, TAU))).collect()
}

pub(crate) fn wave(w: &Waves, x: f64, y: f64) -> f64 {
    w.iter().map(|&(k, p, a, d)| a * det::sin(k * (x * det::cos(d) + y * det::sin(d)) + p)).sum()
}

/// Sharp step from 0 to 1 across u = 0, over width `w` (m).
pub(crate) fn step(u: f64, w: f64) -> f64 {
    smoothstep(u / w + 0.5)
}

/// A line through the terrain (a chute, a ramp, a ledge): a polyline with
/// a half-width at each point.
struct Line {
    p: Vec<(f64, f64)>,
    h: Vec<f64>,
}

impl Line {
    fn new(p: &[(f64, f64)], h: &[f64]) -> Self {
        Self { p: p.to_vec(), h: h.to_vec() }
    }
    /// (distance outside its edge, negative inside; distance along it from
    /// its start, m).
    fn at(&self, x: f64, y: f64) -> (f64, f64) {
        let (mut best, mut along, mut half, mut acc) = (f64::INFINITY, 0.0, 0.0, 0.0);
        for k in 0..self.p.len() - 1 {
            let ((ax, ay), (bx, by)) = (self.p[k], self.p[k + 1]);
            let (dx, dy) = (bx - ax, by - ay);
            let l2 = dx * dx + dy * dy;
            let l = l2.sqrt();
            let t = (((x - ax) * dx + (y - ay) * dy) / l2).clamp(0.0, 1.0);
            let (qx, qy) = (ax + t * dx - x, ay + t * dy - y);
            let d = (qx * qx + qy * qy).sqrt();
            if d < best {
                (best, along, half) = (d, acc + t * l, self.h[k] + (self.h[k + 1] - self.h[k]) * t);
            }
            acc += l;
        }
        (best - half, along)
    }
}

/// The nearest line's (distance outside, along, index) among `ls`.
fn nearest(ls: &[Line], x: f64, y: f64) -> (f64, f64, usize) {
    let mut b = (f64::INFINITY, 0.0, 0);
    for (k, l) in ls.iter().enumerate() {
        let (d, a) = l.at(x, y);
        if d < b.0 {
            b = (d, a, k);
        }
    }
    b
}

/// Wall factor: 0 inside a line, rising from its edge to 1 over 1.6 m
/// (all of the rise is outside the snow).
fn wall(d: f64) -> f64 {
    step(d - 0.8, 1.6)
}

/// A drop along a line at distance `a0` along it, of height `h`, that the
/// floor below recovers from over `rec` m.
fn drop_at(a: f64, a0: f64, h: f64, rec: f64) -> f64 {
    h * (step(a - a0, 1.2) - smoothstep((a - a0 - 6.0) / rec))
}

pub(crate) struct Grid {
    len: f64,
    wid: f64,
    sp: f64,
    nx: usize,
    ny: usize,
    z: Vec<f64>,
    m: Vec<u8>,
}

/// Evaluates `f` (height, code) at every control point.
pub(crate) fn grid(len: f64, wid: f64, sp: f64, f: &dyn Fn(f64, f64) -> (f64, u8)) -> Grid {
    let nx = (len / sp) as usize + 1;
    let ny = (wid / sp) as usize + 1;
    let mut z = vec![0.0; nx * ny];
    let mut m = vec![SNOW; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let (zz, c) = f(i as f64 * sp, j as f64 * sp);
            z[j * nx + i] = zz;
            m[j * nx + i] = c;
        }
    }
    Grid { len, wid, sp, nx, ny, z, m }
}

/// Marks as rock what is steeper than `rock_deg`, roughens rock (fading
/// in over 1–4 m from snow, so snow stays smooth), and builds the field
/// with its curvature bound taken over snow only.
pub(crate) fn finish(mut g: Grid, rng: &mut Rng, rock_deg: f64, jag_amp: f64) -> (HeightField, Vec<u8>) {
    let (nx, ny, sp) = (g.nx, g.ny, g.sp);
    let t = det::tan(deg(rock_deg));
    let zc = g.z.clone();
    let at = |i: usize, j: usize| zc[j.min(ny - 1) * nx + i.min(nx - 1)];
    // Two masks. `g.m` (central slope) keeps lips and the feet of walls
    // out of the snow the curvature bound is taken over; `out` (steep on
    // both sides, minmod) is what kills, so a lip or a wall's foot can be
    // skied and only the face itself is rock.
    let mut out = g.m.clone();
    let mm = |a: f64, b: f64| if a * b <= 0.0 { 0.0 } else if a.abs() < b.abs() { a } else { b };
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            let k = j * nx + i;
            let gx = (at(i + 1, j) - at(i - 1, j)) / (2.0 * sp);
            let gy = (at(i, j + 1) - at(i, j - 1)) / (2.0 * sp);
            if g.m[k] == SNOW && gx * gx + gy * gy > t * t {
                g.m[k] = ROCK;
            }
            let gx = mm(at(i + 1, j) - at(i, j), at(i, j) - at(i - 1, j)) / sp;
            let gy = mm(at(i, j + 1) - at(i, j), at(i, j) - at(i, j - 1)) / sp;
            if out[k] == SNOW && gx * gx + gy * gy > t * t {
                out[k] = ROCK;
            }
        }
    }
    // Distance (nodes) from snow, two-pass chamfer.
    let mut dist: Vec<f32> = g.m.iter().map(|&c| if c == SNOW { 0.0 } else { 1e6 }).collect();
    let r2 = core::f32::consts::SQRT_2;
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            let mut d = dist[k];
            if i > 0 {
                d = d.min(dist[k - 1] + 1.0);
            }
            if j > 0 {
                d = d.min(dist[k - nx] + 1.0);
                if i > 0 {
                    d = d.min(dist[k - nx - 1] + r2);
                }
                if i + 1 < nx {
                    d = d.min(dist[k - nx + 1] + r2);
                }
            }
            dist[k] = d;
        }
    }
    for j in (0..ny).rev() {
        for i in (0..nx).rev() {
            let k = j * nx + i;
            let mut d = dist[k];
            if i + 1 < nx {
                d = d.min(dist[k + 1] + 1.0);
            }
            if j + 1 < ny {
                d = d.min(dist[k + nx] + 1.0);
                if i + 1 < nx {
                    d = d.min(dist[k + nx + 1] + r2);
                }
                if i > 0 {
                    d = d.min(dist[k + nx - 1] + r2);
                }
            }
            dist[k] = d;
        }
    }
    let jag = waves(rng, 7, 2.5, 11.0, 1.0);
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            if g.m[k] == ROCK && out[k] == ROCK {
                // Play notes: rough rock at lips launched skiers at a
                // touch. Faded in over 2–6 m and at 0.4 of the amplitude.
                let f = ((dist[k] as f64 - 2.0) / 4.0).clamp(0.0, 1.0);
                g.z[k] += 0.4 * jag_amp * f * wave(&jag, i as f64 * sp, j as f64 * sp);
            }
        }
    }
    // The bound, over control points whose 3×3 neighbourhood is all snow.
    let z = &g.z;
    let atz = |i: usize, j: usize| z[j * nx + i];
    let (mut a, mut b) = (0.0f64, 0.0f64);
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            let snow = (j - 1..=j + 1).all(|jj| (i - 1..=i + 1).all(|ii| g.m[jj * nx + ii] == SNOW));
            if !snow {
                continue;
            }
            let la = (atz(i - 1, j) - 2.0 * atz(i, j) + atz(i + 1, j)).abs().max((atz(i, j - 1) - 2.0 * atz(i, j) + atz(i, j + 1)).abs());
            if la > a && std::env::var("LEVDBG").is_ok() && la > 0.4 {
                eprintln!("  second difference {la:.2} at ({i}, {j})");
            }
            a = a.max(la);
            b = b.max((atz(i + 1, j + 1) - atz(i + 1, j) - atz(i, j + 1) + atz(i, j)).abs());
        }
    }
    let bound = ((a + b) / (sp * sp)).max(0.05);
    let _ = (g.len, g.wid);
    (HeightField::new(nx, ny, sp, g.z).with_curvature_bound(bound), out)
}

/// Trees on snow, gentler than `max_deg`, where `ok` says.
pub(crate) fn plant(f: &HeightField, m: &[u8], rng: &mut Rng, tries: usize, max_deg: f64, ok: &dyn Fn(f64, f64, f64) -> bool) -> Vec<[f64; 3]> {
    let t = det::tan(deg(max_deg));
    let (len, wid) = ((f.nx - 1) as f64 * f.spacing, (f.ny - 1) as f64 * f.spacing);
    let mut out = Vec::new();
    for _ in 0..tries {
        let (x, y, u) = (rng.range(5.0, len - 5.0), rng.range(5.0, wid - 5.0), rng.range(0.0, 1.0));
        let k = (y / f.spacing).round() as usize * f.nx + (x / f.spacing).round() as usize;
        if m[k] != SNOW {
            continue;
        }
        let (gx, gy) = f.gradient(x, y);
        if gx * gx + gy * gy > t * t || !ok(x, y, u) {
            continue;
        }
        out.push([x, y, rng.range(6.0, 16.0)]);
    }
    out
}

pub(crate) fn run(f: HeightField, m: Vec<u8>, start: (f64, f64), heading: f64, trees: Vec<[f64; 3]>, cornices: Vec<[f64; 6]>) -> Run {
    let nx = f.nx;
    let half = 0.5 * (f.ny - 1) as f64 * f.spacing;
    Run { field: f, centre: vec![0.0; nx], half_width: vec![half; nx], start, heading, mask: m, cornices, trees, rollers: Vec::new(), gates: Vec::new(), decor: Vec::new(), snow: None, ski: None }
}

/// Rock walls at the field's sides (y), holding the skier in.
fn sides(y: f64, wid: f64) -> (f64, bool) {
    let e = y.min(wid - y);
    (22.0 * smoothstep((10.0 - e) / 8.0), e < 10.5)
}

pub fn generate(seed: u64, level: u32) -> Run {
    let mut rng = Rng::new(seed.wrapping_mul(0x9e37).wrapping_add(level as u64 * 7919));
    match level {
        1 => summit(&mut rng),
        3 => cliffs(&mut rng),
        4 => couloirs(&mut rng),
        5 => ridge(&mut rng),
        6 => spines(&mut rng),
        _ => hanging(&mut rng),
    }
}

/// Four chutes off one ridge. Traverse the crest (+y) and look into each:
/// the Funnel (22–36 m wide, roll-in), the Dogleg (11–14 m, 2.5 m cornice,
/// a rock pillar at the bend), the Slot (4–6 m, 4.5 m cornice), the
/// Hourglass (choke 3.6 m, then a 5 m rock step to air). Below the rock
/// band, an apron that ends in a 22 m cliff on its right: exit left.
fn couloirs(rng: &mut Rng) -> Run {
    let (len, wid, xe) = (700.0, 440.0, 45.0);
    let xb = xe + 215.0;
    let j = rng.range(-4.0, 4.0);
    let base = profile(&[(0.0, deg(1.0)), (xe - 8.0, deg(3.0)), (xe, deg(50.0)), (xe + 40.0, deg(47.0)), (xe + 190.0, deg(44.0)), (xe + 225.0, deg(33.0)), (xe + 330.0, deg(28.0)), (xe + 440.0, deg(12.0)), (len, deg(3.0))], len + 10.0);
    let chutes = [
        Line::new(&[(xe - 6.0, 75.0), (xe + 60.0, 78.0 + j), (xe + 140.0, 70.0), (xb + 10.0, 74.0)], &[13.0, 11.0, 14.0, 18.0]),
        Line::new(&[(xe - 6.0, 165.0), (xe + 50.0, 165.0), (xe + 95.0, 190.0 + j), (xe + 150.0, 195.0), (xb + 10.0, 198.0)], &[6.0, 5.5, 6.5, 7.0, 9.0]),
        Line::new(&[(xe - 6.0, 255.0), (xe + 80.0, 253.0 + 0.5 * j), (xe + 160.0, 257.0), (xb + 10.0, 256.0)], &[2.6, 2.2, 2.8, 4.0]),
        Line::new(&[(xe - 6.0, 345.0), (xe + 40.0, 343.0), (xe + 70.0, 344.0), (xe + 100.0, 346.0), (xe + 150.0, 345.0), (xb + 10.0, 347.0)], &[7.0, 4.5, 1.8, 6.0, 8.0, 10.0]),
    ];
    let cornice = [0.0, 2.5, 4.5, 1.5];
    let pillar = (xe + 88.0, 186.0 + j);
    let xcl = xb + 120.0;
    let rolls = waves(rng, 3, 90.0, 220.0, 1.2);
    let f = |x: f64, y: f64| -> (f64, u8) {
        let mut z = -base(x) - 0.05 * y + smoothstep((x - xb) / 60.0) * wave(&rolls, x, y);
        let mut c = SNOW;
        let (d, a, k) = nearest(&chutes, x, y);
        let w = wall(d);
        // The rock band: buttresses between the chutes, proud of the floor.
        if x > xe - 0.5 && x < xb + 5.0 {
            let hr = 16.0 * smoothstep((x - xe) / 30.0) * (1.0 - smoothstep((x - (xb - 50.0)) / 50.0)) + 1.5 * (1.0 - smoothstep((x - xb + 20.0) / 20.0));
            let hr = if k == 2 { hr * 1.5 } else { hr };
            let inc = smoothstep((x - xe) / 8.0) * (1.0 - smoothstep((x - xb + 14.0) / 14.0));
            z += hr * w - inc * (1.0 - w);
            if d > 0.0 && x < xb - 5.0 {
                c = ROCK;
            }
        }
        if d < 1.0 {
            z -= drop_at(a, 6.0, cornice[k], 30.0);
            if cornice[k] > 0.0 && (a - 6.0).abs() < 0.8 && d < 0.0 {
                c = DROP;
            }
            if k == 3 {
                z -= drop_at(a, 125.0, 5.0, 60.0);
                if (a - 125.0).abs() < 0.8 && d < 0.0 {
                    c = ROCK;
                }
            }
        }
        let pr = (sq(x - pillar.0) + sq(y - pillar.1)).sqrt();
        z += 6.0 * bump(pr / 3.6);
        if pr < 2.4 {
            c = ROCK;
        }
        // The exit cliff, right of y 185; a rock rib 168–187; the ramp left.
        let xc = xcl + 6.0 * det::sin(y / 40.0);
        let hc = 22.0 * smoothstep((y - 172.0) / 12.0);
        z -= hc * (step(x - xc, 1.4) - smoothstep((x - xc - 10.0) / 110.0));
        if hc > 2.0 && (x - xc).abs() < 1.3 {
            c = ROCK;
        }
        if (166.0..190.0).contains(&y) && x > xc - 6.0 && x < xc + 125.0 {
            z += 2.5 * bump((y - 178.0) / 12.0);
            c = ROCK;
        }
        let (sz, sr) = sides(y, wid);
        z += sz;
        if sr {
            c = ROCK;
        }
        (z, c)
    };
    let g = grid(len, wid, SP, &f);
    let (field, m) = finish(g, rng, 62.0, 1.2);
    let trees = plant(&field, &m, rng, 3000, 36.0, &|x, y, u| x > xcl + 40.0 && (y < 160.0 || u < 0.3));
    let mut corn = Vec::new();
    let mut y = 2.0;
    while y < wid - 2.0 {
        let (d, _, k) = nearest(&chutes, xe, y);
        if !(d < 0.0 && k == 0) {
            let h = if d < 0.0 { cornice[k] } else { 1.8 };
            if h > 0.0 {
                corn.push([xe - 0.3, y + 2.0, 1.0, 0.0, 4.0, h]);
            }
        }
        y += 4.0;
    }
    run(field, m, (15.0, 22.0), core::f64::consts::FRAC_PI_2, trees, corn)
}

/// Three cliff bands across a 36–38° face. Each band is split by rock
/// ribs into drops of chosen heights (a sneak ramp, 4, 7, 12, 18, 30 m),
/// each with a lip; the landings flatten below the big ones.
/// A cliff band: its x, its segments (y from, y to, height), its lip bump.
type Band = (f64, Vec<(f64, f64, f64)>, (f64, f64));

fn cliffs(rng: &mut Rng) -> Run {
    let (len, wid) = (760.0, 420.0);
    let base = profile(&[(0.0, deg(3.0)), (20.0, deg(20.0)), (70.0, deg(36.0)), (260.0, deg(38.0)), (470.0, deg(36.0)), (640.0, deg(30.0)), (700.0, deg(10.0)), (len, deg(2.0))], len + 10.0);
    // Bands: (x, segments (y0, y1, height)).
    let mut bands: Vec<Band> = Vec::new();
    for &bx in &[150.0, 330.0, 510.0] {
        let mut hs = [0.0, 4.0, 7.0, 12.0, 18.0, 30.0];
        for i in (1..hs.len()).rev() {
            let k = (rng.range(0.0, (i + 1) as f64) as usize).min(i);
            hs.swap(i, k);
        }
        let mut segs = Vec::new();
        let mut y = 10.0;
        for (n, &h) in hs.iter().enumerate() {
            let w = if h == 0.0 { 16.0 } else { rng.range(45.0, 70.0) };
            let y1 = if n + 1 == hs.len() { wid - 10.0 } else { (y + w).min(wid - 10.0) };
            segs.push((y, y1, h));
            y = y1;
        }
        bands.push((bx + rng.range(-10.0, 10.0), segs, (TAU / rng.range(60.0, 140.0), rng.range(0.0, TAU))));
    }
    let mut blocks = Vec::new();
    for _ in 0..28 {
        let x = rng.range(60.0, 600.0);
        if bands.iter().any(|b| (x - b.0).abs() < 25.0) {
            continue;
        }
        blocks.push((x, rng.range(20.0, wid - 20.0), rng.range(1.4, 3.0), rng.range(1.5, 3.5)));
    }
    let rolls = waves(rng, 3, 90.0, 220.0, 1.0);
    let f = |x: f64, y: f64| -> (f64, u8) {
        let mut z = -base(x) + smoothstep((x - 40.0) / 80.0) * wave(&rolls, x, y);
        let mut c = SNOW;
        for (bx, segs, (k, p)) in &bands {
            let xb = bx + 5.0 * det::sin(k * y + p);
            // Height here, changing across a boundary within its rib, and
            // the nearest rib with the larger height beside it.
            let mut h = segs[0].2;
            let (mut rib, mut hrib) = (f64::INFINITY, 0.0f64);
            for w in segs.windows(2) {
                let yb = w[0].1;
                h += (w[1].2 - w[0].2) * smoothstep((y - yb) / 5.0 + 0.5);
                if (y - yb).abs() < rib {
                    rib = (y - yb).abs();
                    hrib = w[0].2.max(w[1].2);
                }
            }
            if x > xb - 25.0 && x < xb + 260.0 {
                // A lip before the edge, then the drop, recovering below.
                z += 0.8 * bump((x - xb + 6.0) / 6.0);
                z -= h * (step(x - xb, 1.3) - smoothstep((x - xb - 15.0) / (60.0 + 3.0 * h)));
                if h > 1.5 && (x - xb).abs() < 1.1 {
                    c = ROCK;
                }
                if rib < 3.4 && x > xb - 6.0 && x < xb + 20.0 + 75.0 + 3.0 * hrib {
                    z += 2.5 * bump(rib / 3.4);
                    c = ROCK;
                }
            }
        }
        for &(bx, by, r, h) in &blocks {
            let q = (sq(x - bx) + sq(y - by)).sqrt();
            z += h * bump(q / (r * 1.5));
            if q < r {
                c = ROCK;
            }
        }
        let (sz, sr) = sides(y, wid);
        z += sz;
        if sr {
            c = ROCK;
        }
        (z, c)
    };
    let g = grid(len, wid, SP, &f);
    let (field, m) = finish(g, rng, 60.0, 1.0);
    let trees = plant(&field, &m, rng, 3000, 34.0, &|x, _, u| x > 590.0 && u < 0.6);
    run(field, m, (10.0, 0.5 * wid), 0.0, trees, Vec::new())
}

/// A 52° open face over a convex rollover that hides a 55 m cliff. The
/// ways off: an 11 m air at the far left, the Keyhole (a 6 m chute
/// through the cliff), or the Ledge, a 7 m traverse out right above the
/// drop. Fall on the face and nothing stops you.
fn hanging(rng: &mut Rng) -> Run {
    let (len, wid) = (720.0, 420.0);
    let xc0 = 305.0;
    let base = profile(&[(0.0, deg(3.0)), (18.0, deg(25.0)), (55.0, deg(50.0)), (200.0, deg(53.0)), (255.0, deg(48.0)), (285.0, deg(30.0)), (300.0, deg(26.0)), (320.0, deg(30.0)), (420.0, deg(32.0)), (560.0, deg(20.0)), (640.0, deg(6.0)), (len, deg(2.0))], len + 10.0);
    let ways = [
        Line::new(&[(xc0 - 30.0, 285.0), (xc0 + 10.0, 315.0), (xc0 + 50.0, 340.0), (xc0 + 95.0, 352.0)], &[3.5, 3.5, 3.5, 6.0]),
        Line::new(&[(xc0 - 30.0, 200.0), (xc0 + 20.0, 202.0), (xc0 + 45.0, 212.0), (xc0 + 90.0, 214.0)], &[3.5, 3.0, 3.0, 6.0]),
    ];
    let mut blocks = Vec::new();
    for _ in 0..9 {
        blocks.push((rng.range(70.0, 240.0), rng.range(40.0, wid - 40.0), rng.range(1.5, 3.5), rng.range(2.0, 4.0)));
    }
    let wig = (TAU / rng.range(70.0, 130.0), rng.range(0.0, TAU));
    let rolls = waves(rng, 3, 80.0, 200.0, 0.8);
    let f = |x: f64, y: f64| -> (f64, u8) {
        let mut z = -base(x) + smoothstep((x - 30.0) / 60.0) * wave(&rolls, x, y);
        let mut c = SNOW;
        // The cliff: 11 m at y 40–85, 55 m from 95 to 370; a rib between.
        let xc = xc0 + 6.0 * det::sin(wig.0 * y + wig.1);
        let h = 11.0 * smoothstep((y - 36.0) / 6.0) * (1.0 - smoothstep((y - 84.0) / 6.0)) + 55.0 * smoothstep((y - 92.0) / 6.0) * (1.0 - smoothstep((y - 368.0) / 6.0));
        let (d, _, _) = nearest(&ways, x, y);
        let g = 1.0 - wall(d);
        let gradual = smoothstep((x - (xc - 20.0)) / 100.0);
        z -= h * ((1.0 - g) * step(x - xc, 1.4) + g * gradual) - h * smoothstep((x - xc - 25.0) / 180.0);
        if h > 2.0 && g < 0.5 && (x - xc).abs() < 1.3 {
            c = ROCK;
        }
        // The ways' edges, where they stand above the drop or sink below
        // the rollover, are rock.
        if h > 2.0 && d > 0.0 && d < 2.6 && x > xc - 21.0 && x < xc + 82.0 {
            c = ROCK;
        }
        if (82.0..98.0).contains(&y) && x > xc - 8.0 && x < xc + 210.0 {
            z += 3.0 * bump((y - 90.0) / 8.0);
            c = ROCK;
        }
        // Beyond the face's ends, rock.
        if !(43.0..=366.0).contains(&y) && x > xc - 15.0 && x < xc + 210.0 {
            c = ROCK;
        }
        for &(bx, by, r, hh) in &blocks {
            let q = (sq(x - bx) + sq(y - by)).sqrt();
            z += hh * bump(q / (r * 1.5));
            if q < r {
                c = ROCK;
            }
        }
        let (sz, sr) = sides(y, wid);
        z += sz;
        if sr {
            c = ROCK;
        }
        (z, c)
    };
    let g = grid(len, wid, SP, &f);
    let (field, m) = finish(g, rng, 60.0, 1.2);
    let trees = plant(&field, &m, rng, 3000, 34.0, &|x, _, u| x > 470.0 && u < 0.6);
    run(field, m, (10.0, 120.0), 0.0, trees, Vec::new())
}

/// Spines: a 52–55° wall of knife-crested spines and runnels below a
/// corniced summit crest (three gaps to roll in), ending at a bergschrund
/// crossed only on three snow bridges.
fn spines(rng: &mut Rng) -> Run {
    let (len, wid) = (640.0, 400.0);
    let xe = 30.0;
    let base = profile(&[(0.0, deg(2.0)), (xe - 6.0, deg(5.0)), (xe + 2.0, deg(52.0)), (250.0, deg(55.0)), (300.0, deg(48.0)), (330.0, deg(35.0)), (420.0, deg(28.0)), (540.0, deg(10.0)), (len, deg(2.0))], len + 10.0);
    let lam = rng.range(15.0, 18.0);
    let ph = rng.range(0.0, 1.0);
    let gaps: Vec<f64> = (0..3).map(|k| 60.0 + k as f64 * 120.0 + rng.range(-20.0, 20.0)).collect();
    let bridges: Vec<f64> = (0..3).map(|k| 70.0 + k as f64 * 115.0 + rng.range(-20.0, 20.0)).collect();
    let hc_of = |y: f64| -> f64 {
        let g = gaps.iter().map(|&gy| 1.0 - smoothstep(((y - gy).abs() - 5.0) / 10.0)).fold(0.0, f64::max);
        (3.5 + 2.0 * det::sin(y / 23.0)) * (1.0 - g)
    };
    let f = |x: f64, y: f64| -> (f64, u8) {
        let mut z = -base(x) - 0.04 * y;
        let mut c = SNOW;
        // The cornice along the crest.
        let hc = hc_of(y);
        z -= hc * (step(x - xe, 1.2) - smoothstep((x - xe - 6.0) / 30.0));
        if hc > 1.0 && (x - xe).abs() < 0.8 {
            c = DROP;
        }
        // Spines: crests every λ (±15%), runnels between.
        let v = y + 4.0 * det::sin(x / 50.0) + 2.0 * det::sin(x / 23.0);
        let phi = v / lam + 0.15 * det::sin(v / 60.0) + ph;
        let u = phi - phi.floor() - 0.5;
        let r = det::pow((det::cos(TAU * u) + 1.0) * 0.5, 0.8);
        let a = 4.2 * smoothstep((x - xe - 6.0) / 25.0) * (1.0 - smoothstep((x - 262.0) / 40.0));
        z += a * r;
        // The bergschrund: a slot 12 m deep, bridged in three places.
        let xb = 300.0 + 5.0 * det::sin(y / 37.0);
        let br = bridges.iter().map(|&by| 1.0 - smoothstep(((y - by).abs() - 4.0) / 3.0)).fold(0.0, f64::max);
        z -= 12.0 * bump((x - xb) / 2.6) * (1.0 - br);
        if (x - xb).abs() < 1.6 && br < 0.5 {
            c = DROP;
        }
        let (sz, sr) = sides(y, wid);
        z += sz;
        if sr {
            c = ROCK;
        }
        (z, c)
    };
    let g = grid(len, wid, SP, &f);
    let (field, m) = finish(g, rng, 66.0, 1.0);
    let trees = plant(&field, &m, rng, 3000, 34.0, &|x, _, u| x > 440.0 && u < 0.6);
    let mut corn = Vec::new();
    let mut y = 2.0;
    while y < wid - 2.0 {
        let h = hc_of(y + 2.0);
        if h > 1.0 {
            corn.push([xe - 0.3, y + 2.0, 1.0, 0.0, 4.0, h]);
        }
        y += 4.0;
    }
    run(field, m, (12.0, 24.0), core::f64::consts::FRAC_PI_2, trees, corn)
}

/// A knife ridge: cornices on the lee side (+y) over a 50° bowl, gaps to
/// roll in; rock on the windward side (55°) with two chutes and a ramp cut
/// through it; two gendarmes on the crest to get round.
fn ridge(rng: &mut Rng) -> Run {
    let (len, wid) = (820.0, 420.0);
    let phase = rng.range(0.0, TAU);
    let yc = move |x: f64| 210.0 + 30.0 * det::sin(x / 180.0 + phase) * smoothstep((x - 10.0) / 60.0);
    let base = profile(&[(0.0, deg(2.0)), (20.0, deg(16.0)), (60.0, deg(25.0)), (300.0, deg(28.0)), (520.0, deg(24.0)), (700.0, deg(10.0)), (len, deg(2.0))], len + 10.0);
    // Cross profiles: slope against distance from the crest, each side.
    let side = |slopes: &[(f64, f64)]| {
        let ds = 0.25;
        let n = (300.0 / ds) as usize;
        let sl = |s: f64| {
            let k = slopes.iter().rposition(|p| p.0 <= s).unwrap_or(0);
            if k + 1 >= slopes.len() {
                return slopes[k].1;
            }
            let ((s0, a0), (s1, a1)) = (slopes[k], slopes[k + 1]);
            a0 + (a1 - a0) * smoothstep((s - s0) / (s1 - s0))
        };
        let mut g = vec![0.0; n + 1];
        for k in 1..=n {
            let a = (k - 1) as f64 * ds;
            g[k] = g[k - 1] + 0.5 * ds * (sl(a) + sl(a + ds));
        }
        move |s: f64| {
            let u = (s / ds).clamp(0.0, n as f64 - 1.0);
            let k = u as usize;
            g[k] + (g[k + 1] - g[k]) * (u - k as f64)
        }
    };
    let lee = side(&[(0.0, 0.0), (2.5, 0.3), (5.0, 1.19), (55.0, 1.19), (95.0, 0.62), (170.0, 0.25), (300.0, 0.1)]);
    let win = side(&[(0.0, 0.0), (5.7, 1.43), (60.0, 1.43), (90.0, 0.6), (160.0, 0.25), (300.0, 0.1)]);
    let gend = [200.0 + rng.range(-20.0, 20.0), 400.0 + rng.range(-20.0, 20.0)];
    // Cornice heights along the crest: runs of 30–80 m, gaps to roll in,
    // none beside a gendarme.
    let mut runs: Vec<(f64, f64)> = Vec::new();
    let mut x = 30.0;
    while x < len {
        let l = rng.range(30.0, 80.0);
        let h = [0.0, 2.0, 3.5, 5.0, 7.0][(rng.range(0.0, 5.0) as usize).min(4)];
        runs.push((x, h));
        x += l;
    }
    let hc_of = move |x: f64| -> f64 {
        let near = gend.iter().map(|g| smoothstep(((x - g).abs() - 15.0) / 8.0)).fold(1.0, f64::min) * smoothstep((x - 30.0) / 8.0);
        let k = runs.iter().rposition(|r| r.0 <= x).unwrap_or(0);
        let h0 = runs[k].1;
        let h1 = runs.get(k + 1).map_or(h0, |r| r.1);
        let x1 = runs.get(k + 1).map_or(f64::INFINITY, |r| r.0);
        near * (h0 + (h1 - h0) * smoothstep((x - (x1 - 6.0)) / 6.0))
    };
    let chutes: Vec<Line> = [(130.0, 10.0), (260.0, 3.5), (470.0, 2.8)]
        .iter()
        .map(|&(xk, hw)| {
            let y0 = yc(xk);
            Line::new(&[(xk, y0 - 3.0), (xk + 8.0, y0 - 35.0), (xk + 15.0, y0 - 75.0)], &[hw, hw, hw + 2.0])
        })
        .collect();
    let f = |x: f64, y: f64| -> (f64, u8) {
        let s = y - yc(x);
        let mut z = -base(x) - if s > 0.0 { lee(s) } else { win(-s) };
        let mut c = SNOW;
        if s > 0.0 {
            let hc = hc_of(x);
            z -= hc * step(s - 2.5, 1.2) * (1.0 - smoothstep((s - 8.0) / 40.0));
            if hc > 1.0 && (1.9..3.1).contains(&s) {
                c = DROP;
            }
        } else if s < -4.0 && s > -62.0 && x > 40.0 {
            let (d, _, _) = nearest(&chutes, x, y);
            let w = wall(d);
            let fade = smoothstep((-s - 4.0) / 6.0) * (1.0 - smoothstep((-s - 54.0) / 7.0)) * smoothstep((x - 40.0) / 10.0);
            z += fade * (3.0 * w - 1.0 * (1.0 - w));
            if d > 0.0 {
                c = ROCK;
            }
        }
        for &gx in &gend {
            let q = (sq(x - gx) + sq(s - 0.5)).sqrt();
            z += 5.0 * bump(q / 4.5);
            if q < 3.2 {
                c = ROCK;
            }
        }
        let (sz, sr) = sides(y, wid);
        z += sz;
        if sr {
            c = ROCK;
        }
        (z, c)
    };
    let g = grid(len, wid, SP, &f);
    let (field, m) = finish(g, rng, 62.0, 1.0);
    let trees = plant(&field, &m, rng, 3500, 34.0, &|x, y, u| (y - yc(x)).abs() > 110.0 && (x > 450.0 || u < 0.3));
    let mut corn = Vec::new();
    let mut x = 30.0;
    while x < len - 4.0 {
        let h = hc_of(x + 2.0);
        if h > 1.0 {
            let (y0, y1) = (yc(x), yc(x + 4.0));
            let (dx, dy) = (4.0, y1 - y0);
            let l = (dx * dx + dy * dy).sqrt();
            corn.push([x + 2.0, 0.5 * (y0 + y1) + 2.2, -dy / l, dx / l, 4.0, h]);
        }
        x += 4.0;
    }
    let heading = det::atan2(yc(9.0) - yc(7.0), 2.0);
    run(field, m, (8.0, yc(8.0)), heading, trees, corn)
}

/// A rock summit block: a small snow top and three lines off it through
/// rock. The Ramp, a 10–14 m shelf traversing out right; the Needle, a
/// 3.4–5 m slot with a 3 m cornice and a 4 m step; the Minefield, a wide
/// 46° face studded with rock.
fn summit(rng: &mut Rng) -> Run {
    let (len, wid) = (680.0, 400.0);
    let base = profile(&[(0.0, deg(2.0)), (16.0, deg(4.0)), (24.0, deg(46.0)), (200.0, deg(45.0)), (235.0, deg(34.0)), (400.0, deg(30.0)), (560.0, deg(12.0)), (len, deg(2.0))], len + 10.0);
    let lines = [
        Line::new(&[(18.0, 240.0), (60.0, 290.0), (110.0, 330.0), (160.0, 350.0), (215.0, 355.0), (240.0, 350.0)], &[6.0, 5.0, 5.0, 6.0, 7.0, 9.0]),
        Line::new(&[(18.0, 196.0), (80.0, 197.0), (150.0, 193.0), (232.0, 196.0)], &[2.5, 2.0, 1.7, 3.0]),
        Line::new(&[(18.0, 160.0), (60.0, 140.0), (130.0, 120.0), (232.0, 110.0)], &[9.0, 12.0, 14.0, 16.0]),
    ];
    let mut blocks = Vec::new();
    while blocks.len() < 18 {
        let a = rng.range(30.0, 210.0);
        let (bx, by) = (18.0 + (232.0 - 18.0) * a / 214.0, 160.0 - 50.0 * a / 214.0 + rng.range(-12.0, 12.0));
        blocks.push((bx, by, rng.range(1.3, 2.8), rng.range(2.0, 4.0)));
    }
    let f = |x: f64, y: f64| -> (f64, u8) {
        let mut z = -base(x);
        let mut c = SNOW;
        let (d, a, k) = nearest(&lines, x, y);
        let w = wall(d);
        let top = x < 22.0;
        if top {
            // The summit's snow top, y 150–250; rock round it.
            let e = (y - 200.0).abs() - 50.0;
            z += 6.0 * step(e, 3.0);
            if e > -1.7 {
                c = ROCK;
            }
        } else if x < 228.0 {
            let hr = (4.0 + 3.0 * smoothstep((x - 24.0) / 20.0)) * (1.0 - smoothstep((x - 205.0) / 22.0));
            let inc = smoothstep((x - 22.0) / 8.0) * (1.0 - smoothstep((x - 205.0) / 20.0));
            z += hr * w - inc * (1.0 - w);
            if d > 0.0 {
                c = ROCK;
            }
        }
        if !top && d < 1.0 && k == 1 {
            z -= drop_at(a, 6.0, 3.0, 30.0);
            z -= drop_at(a, 110.0, 4.0, 50.0);
            if d < 0.0 && ((a - 6.0).abs() < 0.8 || (a - 110.0).abs() < 0.8) {
                c = if a < 50.0 { DROP } else { ROCK };
            }
        }
        if k == 2 && d < 0.0 {
            for &(bx, by, r, h) in &blocks {
                let q = (sq(x - bx) + sq(y - by)).sqrt();
                z += h * bump(q / (r * 1.5));
                if q < r {
                    c = ROCK;
                }
            }
        }
        let (sz, sr) = sides(y, wid);
        z += sz;
        if sr {
            c = ROCK;
        }
        (z, c)
    };
    let g = grid(len, wid, SP, &f);
    let (field, m) = finish(g, rng, 62.0, 1.3);
    let trees = plant(&field, &m, rng, 3000, 34.0, &|x, _, u| x > 420.0 && u < 0.6);
    let corn = vec![[22.0, 196.0, 1.0, 0.0, 5.0, 3.0]];
    run(field, m, (8.0, 200.0), 0.0, trees, corn)
}

fn sq(v: f64) -> f64 {
    v * v
}
