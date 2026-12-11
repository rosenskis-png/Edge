//! Flight build: event venues (docs/functional-branch.md, "fifth pass"),
//! winter-games style: a giant slalom and a jump park. The physics sees
//! only snow; gates, nets, stands and timing lines are for the client.
//!
//! Decor records are `[kind, x, y, a, b, c]` (field m, headings rad):
//! 1 start house, heading a · 2 finish arch, width a · 3 net from (x, y)
//! to (a, b), colour c (0 red, 1 blue) · 4 stand facing a, length b ·
//! 5 speed sign: takeoff speed a (km/h) for the deck b (m) · 6 banner
//! facing a, length b, colour c · 7 scoreboard facing a · 8 paint line
//! across the line at x (a lip 0 or knuckle 1: b), half-width a ·
//! 9 timing line at x from y a to b, kind c (0 start, 1 finish, 2 split) ·
//! 10 judges' tower facing a · 11 flag.

use edge_core::math::det;

use crate::levels::{SNOW, finish, grid, plant, run};
use crate::terrain::{Rng, Run, deg, profile, smoothstep};

const TAU: f64 = core::f64::consts::TAU;
const PI: f64 = core::f64::consts::PI;

/// Linear interpolation through knots (x, value), held past the ends.
fn lin(k: &[(f64, f64)], x: f64) -> f64 {
    if x <= k[0].0 {
        return k[0].1;
    }
    for w in k.windows(2) {
        if x <= w[1].0 {
            let u = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-9);
            return w[0].1 + (w[1].1 - w[0].1) * u;
        }
    }
    k[k.len() - 1].1
}

/// A giant slalom down a 1.2 km piste through forest: 40-odd gates on
/// hard snow, rolls, a 32° wall, side-hills; start house, nets, finish
/// arch and stands. Grid 2 m (the piste is smooth).
pub fn giant_slalom(seed: u64) -> Run {
    let mut rng = Rng::new(seed.wrapping_mul(0x51ed).wrapping_add(88));
    let rng = &mut rng;
    let (len, wid, sp, half) = (1320.0, 300.0, 2.0, 30.0);
    let base = profile(&[(0.0, deg(2.0)), (22.0, deg(3.0)), (42.0, deg(24.0)), (150.0, deg(25.0)), (230.0, deg(30.0)), (285.0, deg(21.0)), (310.0, deg(13.0)), (345.0, deg(24.0)), (450.0, deg(27.0)), (530.0, deg(32.0)), (610.0, deg(29.0)), (650.0, deg(19.0)), (720.0, deg(17.0)), (810.0, deg(24.0)), (910.0, deg(26.0)), (990.0, deg(20.0)), (1060.0, deg(22.0)), (1130.0, deg(15.0)), (1180.0, deg(8.0)), (1215.0, deg(2.0)), (1250.0, deg(-5.0)), (len, deg(-3.0))], len + 10.0);
    let (p1, p2, p3) = (rng.range(0.0, TAU), rng.range(0.0, TAU), rng.range(0.0, TAU));
    let yc = move |x: f64| 0.5 * wid + 22.0 * det::sin(x / 210.0 + p1) + 8.0 * det::sin(x / 83.0 + p2);
    let f = |x: f64, y: f64| -> (f64, u8) {
        let c = yc(x);
        let e = (y - c).abs() - half;
        // The piste, tilted a little in places (a side-hill).
        let tilt = 0.06 * det::sin(x / 260.0 + p3) * smoothstep((x - 60.0) / 60.0) * (1.0 - smoothstep((x - 1120.0) / 60.0));
        let mut z = -base(x) + tilt * (y - c).clamp(-half - 10.0, half + 10.0);
        // Banks up into the forest, and the field's edges.
        z += 4.0 * smoothstep(e / 18.0) + 0.12 * (e - 10.0).max(0.0);
        let edge = y.min(wid - y);
        z += 25.0 * smoothstep((25.0 - edge) / 25.0);
        (z, SNOW)
    };
    let g = grid(len, wid, sp, &f);
    let (field, m) = finish(g, rng, 60.0, 0.0);
    let trees = plant(&field, &m, rng, 7000, 35.0, &|x, y, _| (y - yc(x)).abs() > half + 6.0 && x > 15.0 && x < 1240.0);
    // Gates, alternating, 24–29 m apart (a delay now and then, 32–36 m
    // with more offset); the turning pole 3.5–6.5 m off the line, the
    // outer 6.5 m further out.
    let mut gates = Vec::new();
    let (mut x, mut s, mut k) = (46.0, 1.0, 0);
    while x < 1165.0 {
        let delay = rng.range(0.0, 1.0) < 0.12;
        let off = if delay { rng.range(7.0, 9.0) } else { rng.range(3.5, 6.5) };
        let yi = yc(x) + s * off;
        gates.push([x, yi, yi + s * 6.5, f64::from(k % 2)]);
        x += if delay { rng.range(32.0, 36.0) } else { rng.range(24.0, 29.0) };
        s = -s;
        k += 1;
    }
    let (xs, xf) = (18.0, 1180.0);
    let mut decor = vec![[1.0, 12.0, yc(12.0), 0.0, 0.0, 0.0], [2.0, xf, yc(xf), 2.0 * half + 4.0, 0.0, 0.0], [9.0, xs, yc(xs) - half, yc(xs) + half, 0.0, 0.0], [9.0, xf, yc(xf) - half, yc(xf) + half, 1.0, 0.0]];
    for q in [gates.len() / 3, 2 * gates.len() / 3] {
        let gx = gates[q][0] + 1.0;
        decor.push([9.0, gx, yc(gx) - half, yc(gx) + half, 2.0, 0.0]);
    }
    let mut x = xs;
    while x < xf + 20.0 {
        for side in [-1.0, 1.0] {
            let o = side * (half + 1.5);
            decor.push([3.0, x, yc(x) + o, x + 20.0, yc(x + 20.0) + o, f64::from(((x / 20.0) as i32) % 2)]);
        }
        x += 20.0;
    }
    let xa = 1228.0;
    decor.push([4.0, xa, yc(xa) + half + 14.0, -0.5 * PI, 56.0, 0.0]);
    decor.push([4.0, xa, yc(xa) - half - 14.0, 0.5 * PI, 56.0, 0.0]);
    decor.push([7.0, 1262.0, yc(1262.0) + 18.0, PI, 0.0, 0.0]);
    for k in 0..6 {
        let fx = xf + 6.0 + 5.0 * f64::from(k);
        decor.push([11.0, fx, yc(fx) + half + 4.0, 0.0, 0.0, 0.0]);
        decor.push([11.0, fx, yc(fx) - half - 4.0, 0.0, 0.0, 0.0]);
    }
    let start = (10.0, yc(10.0));
    let heading = det::atan2(yc(16.0) - yc(10.0), 6.0);
    let mut r = run(field, m, start, heading, trees, Vec::new());
    r.gates = gates;
    r.decor = decor;
    r.snow = Some(4);
    r.ski = Some("gs");
    r
}

/// One table jump on a base of pitch `th` (rad, + downhill): a kicker of
/// transition radius `rt` up to the lip angle `al` (rad, up), a 3 m lip
/// round to the deck pitch `de`, a deck of `d` m, a knuckle of radius
/// `rk` down to the landing pitch `be`, a landing long enough to bring
/// the line back to the base, and an outrun transition of radius `ro`.
struct Jump {
    knots: Vec<(f64, f64)>,
    lip: f64,
    knuckle: f64,
    landing: (f64, f64),
}

#[allow(clippy::too_many_arguments)]
fn jump(x0: f64, th: f64, al: f64, de: f64, d: f64, be: f64, rt: f64, rk: f64, ro: f64) -> Jump {
    // Height gained over the base along a linear pitch ramp p → q of length l.
    let gain = |p: f64, q: f64, l: f64| {
        let n = 400;
        (0..n).map(|i| det::tan(th) - det::tan(p + (q - p) * (f64::from(i) + 0.5) / f64::from(n))).sum::<f64>() * l / f64::from(n)
    };
    let lt = rt * (th + al);
    let (x1, x2) = (x0 + lt, x0 + lt + 3.0);
    let x3 = x2 + d;
    let x4 = x3 + rk * (be - de);
    let lo = ro * (be - th);
    let h = gain(th, -al, lt) + gain(-al, de, 3.0) + gain(de, de, d) + gain(de, be, x4 - x3) + gain(be, th, lo);
    let ll = h / (det::tan(be) - det::tan(th));
    assert!(ll > 5.0, "jump at {x0}: landing {ll:.1} m");
    let (x5, x6) = (x4 + ll, x4 + ll + lo);
    Jump { knots: vec![(x0, th), (x1, -al), (x2, de), (x3, de), (x4, be), (x5, be), (x6, th)], lip: x1, knuckle: x3, landing: (x4, x5) }
}

/// A line's height above the base (m), on a 0.1 m grid along x.
struct Feature {
    y: f64,
    half: f64,
    h: Vec<f64>,
}

impl Feature {
    fn new(base: &[(f64, f64)], jumps: &[Jump], y: f64, half: f64, len: f64) -> Self {
        let n = (len / 0.1) as usize + 2;
        let mut h = vec![0.0; n];
        for i in 1..n {
            let x = (i as f64 - 0.5) * 0.1;
            let p = jumps.iter().find(|j| x >= j.knots[0].0 && x <= j.knots[6].0).map_or(lin(base, x), |j| lin(&j.knots, x));
            h[i] = h[i - 1] + (det::tan(lin(base, x)) - det::tan(p)) * 0.1;
        }
        Self { y, half, h }
    }
    fn at(&self, x: f64) -> f64 {
        let u = (x / 0.1).clamp(0.0, (self.h.len() - 2) as f64);
        let i = u as usize;
        self.h[i] + (self.h[i + 1] - self.h[i]) * (u - i as f64)
    }
    /// Lateral weight: 1 on the line, to 0 over 12 m off its edge.
    fn w(&self, y: f64) -> f64 {
        1.0 - smoothstep(((y - self.y).abs() - self.half) / 12.0)
    }
}

/// The takeoff speed (m/s) that lands a skier leaving the lip of `j` (on
/// the line `z`) a third of the way down its landing: a point mass with
/// the upright skier's air drag (0.25 kg/m over ~80 kg), by bisection.
fn sweet(j: &Jump, z: &dyn Fn(f64) -> f64) -> f64 {
    let x0 = j.lip + 0.5;
    let al = -lin(&j.knots, j.lip);
    let target = j.landing.0 + (j.landing.1 - j.landing.0) / 3.0;
    let land = |v: f64| {
        let (mut x, mut h, mut vx, mut vz) = (x0, z(x0) + 0.05, v * det::cos(al), v * det::sin(al));
        for _ in 0..4000 {
            let s = (vx * vx + vz * vz).sqrt();
            vx -= 0.0032 * s * vx * 0.005;
            vz -= (9.81 + 0.0032 * s * vz) * 0.005;
            x += vx * 0.005;
            h += vz * 0.005;
            if h < z(x) {
                return x;
            }
        }
        x
    };
    let (mut a, mut b) = (4.0, 45.0);
    for _ in 0..40 {
        let m = 0.5 * (a + b);
        if land(m) < target { a = m } else { b = m }
    }
    0.5 * (a + b)
}

/// A jump park: two lines of table jumps on an 11° slope (a medium line
/// of 9, 12 and 15 m decks; a competition line of 18, 22 and 26 m), then
/// a 25° inrun to a 34 m big air, a stadium in the outrun. Grid 1 m.
pub fn jump_park(seed: u64) -> Run {
    let mut rng = Rng::new(seed.wrapping_mul(0x7a3d).wrapping_add(99));
    let rng = &mut rng;
    let (len, wid) = (1260.0, 230.0);
    let d = deg;
    let base = [(0.0, d(2.0)), (20.0, d(2.0)), (40.0, d(16.0)), (120.0, d(16.0)), (150.0, d(11.0)), (860.0, d(11.0)), (890.0, d(25.0)), (960.0, d(25.0)), (985.0, d(12.0)), (1130.0, d(12.0)), (1160.0, d(3.0)), (1185.0, d(0.0)), (1210.0, d(-6.0)), (len, d(-4.0))];
    let th = d(11.0);
    let medium: Vec<Jump> = [(195.0, 18.0, 9.0), (355.0, 20.0, 12.0), (515.0, 22.0, 15.0)].iter().map(|&(x0, a, dk)| jump(x0, th, d(a), 0.0, dk, d(30.0), 16.0, 9.0, 26.0)).collect();
    let comp: Vec<Jump> = [(200.0, 24.0, 18.0), (390.0, 26.0, 22.0), (600.0, 28.0, 26.0)].iter().map(|&(x0, a, dk)| jump(x0, th, d(a), 0.0, dk, d(33.0), 18.0, 10.0, 30.0)).collect();
    let big = vec![jump(990.0, d(12.0), d(30.0), 0.0, 34.0, d(35.0), 22.0, 12.0, 35.0)];
    let lines = [Feature::new(&base, &medium, 70.0, 12.0, len), Feature::new(&base, &comp, 150.0, 15.0, len), Feature::new(&base, &big, 110.0, 20.0, len)];
    // The base's height, on the same grid.
    let nb = (len / 0.1) as usize + 2;
    let mut zb = vec![0.0; nb];
    for i in 1..nb {
        zb[i] = zb[i - 1] - det::tan(lin(&base, (i as f64 - 0.5) * 0.1)) * 0.1;
    }
    let zbase = |x: f64| {
        let u = (x / 0.1).clamp(0.0, (nb - 2) as f64);
        let i = u as usize;
        zb[i] + (zb[i + 1] - zb[i]) * (u - i as f64)
    };
    let f = |x: f64, y: f64| -> (f64, u8) {
        let mut z = zbase(x);
        for l in &lines {
            z += l.w(y) * l.at(x);
        }
        let edge = y.min(wid - y);
        z += 30.0 * smoothstep((30.0 - edge) / 30.0);
        (z, SNOW)
    };
    let g = grid(len, wid, 1.0, &f);
    let (field, m) = finish(g, rng, 70.0, 0.0);
    let trees = plant(&field, &m, rng, 3000, 30.0, &|x, y, _| (!(42.0..=188.0).contains(&y) || ((96.0..=124.0).contains(&y) && x > 160.0 && x < 860.0)) && x > 30.0 && x < 1140.0);
    let mut decor = vec![[1.0, 14.0, 110.0, 0.0, 0.0, 0.0]];
    for (l, js) in [(&lines[0], &medium), (&lines[1], &comp), (&lines[2], &big)] {
        let zl = |x: f64| zbase(x) + l.at(x);
        for j in js.iter() {
            let v = sweet(j, &zl);
            let deck = j.knuckle - (j.lip + 3.0);
            decor.push([5.0, j.knots[0].0 - 22.0, l.y + l.half + 5.0, (v * 3.6).round(), deck.round(), 0.0]);
            decor.push([8.0, j.lip + 1.0, l.y, l.half, 0.0, 0.0]);
            decor.push([8.0, j.knuckle + 1.5, l.y, l.half, 1.0, 0.0]);
            for side in [-1.0, 1.0] {
                decor.push([6.0, 0.5 * (j.lip + j.knuckle), l.y + side * (l.half + 9.0), -side * 0.5 * PI, deck.max(10.0), f64::from(u8::from(side > 0.0))]);
            }
        }
    }
    decor.push([4.0, 1172.0, 110.0 + 48.0, -0.5 * PI, 64.0, 0.0]);
    decor.push([4.0, 1172.0, 110.0 - 48.0, 0.5 * PI, 64.0, 0.0]);
    decor.push([4.0, 1250.0, 110.0, PI, 80.0, 0.0]);
    decor.push([7.0, 1150.0, 110.0 + 70.0, -0.5 * PI, 0.0, 0.0]);
    decor.push([10.0, 1080.0, 110.0 - 44.0, 0.5 * PI, 0.0, 0.0]);
    for k in 0..8 {
        let fx = 1140.0 + 10.0 * f64::from(k);
        decor.push([11.0, fx, 110.0 + 34.0, 0.0, 0.0, 0.0]);
        decor.push([11.0, fx, 110.0 - 34.0, 0.0, 0.0, 0.0]);
    }
    let mut r = run(field, m, (12.0, 110.0), 0.0, trees, Vec::new());
    r.decor = decor;
    r.snow = Some(4);
    r
}

#[cfg(test)]
mod tests {
    #[test]
    fn venues() {
        let g = super::giant_slalom(1);
        println!("GS: {} gates, {} decor, bound {:.3}", g.gates.len(), g.decor.len(), g.field.curvature_bound());
        let p = super::jump_park(1);
        let signs: Vec<String> = p.decor.iter().filter(|d| d[0] == 5.0).map(|d| format!("{} m deck: {} km/h", d[4], d[3])).collect();
        println!("Park: bound {:.3}; {}", p.field.curvature_bound(), signs.join(", "));
        assert!(g.gates.len() > 35 && signs.len() == 7);
    }
}
