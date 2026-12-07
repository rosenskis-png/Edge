//! Flowing snow layer (sluff) on an inclined chute: verification against an
//! exact solution, true static rest, and the slope regimes a friction law
//! produces (docs/decisions/0004-local-snow-transport.md).
//!
//! 1. Dam break on an incline. With basal Coulomb friction and u > 0 the
//!    equations in the frame accelerating at A = g(sin ζ − μ cos ζ) are the
//!    frictionless shallow-water equations, so the exact solution is Ritter's
//!    dam break translated by ½At² (cf. Mangeney et al. 2000):
//!    h = (2c₀ − ξ/t)²/(9g_z), u = At + ⅔(c₀ + ξ/t), ξ = x − ½At², c₀ = √(g_z h₀).
//!    Error and front position over resolution and step.
//! 2. Rest: a block below its friction angle slumps and stops exactly.
//!    Time to rest and deposit extent over resolution.
//! 3. Regimes: a finite release in a 10 m chute at 25°–50°. Rognon et al.
//!    measured stopped, steady-uniform and accelerating regimes in a 10 m
//!    natural-snow chute over 30°–45°. A constant-μ Coulomb law has no
//!    steady band: below atan μ it stops, above it accelerates. Printed as
//!    evidence for the rheology decision, not a pass/fail gate yet.
//!
//! Usage: sluff_chute [dambreak|rest|regimes]   (default: all)

use edge_core::math::det;
use edge_core::snow::{Edge, Edges, FlowLayer};

const G: f64 = 9.81;
const MU: f64 = 0.45; // inside the measured 0.22–0.55 (Platzer et al. 2007)

fn main() {
    let which = std::env::args().nth(1).unwrap_or_default();
    if which.is_empty() || which == "dambreak" {
        dambreak();
    }
    if which.is_empty() || which == "rest" {
        rest();
    }
    if which.is_empty() || which == "regimes" {
        regimes();
    }
}

/// Fixed step count to reach `t` at Courant number ≈ `cfl` for speed `s`.
fn steps_for(t: f64, dx: f64, s: f64, cfl: f64) -> usize {
    (t * s / (cfl * dx)).ceil() as usize
}

fn dambreak() {
    let (zeta, h0, t_end) = (38f64.to_radians(), 0.1, 1.0);
    let (x0, x1) = (-2.5, 4.5);
    let gz = G * det::cos(zeta);
    let a = G * (det::sin(zeta) - MU * det::cos(zeta));
    let c0 = (gz * h0).sqrt();
    let exact = |x: f64, t: f64| {
        let xi = x - 0.5 * a * t * t;
        if xi < -c0 * t {
            h0
        } else if xi <= 2.0 * c0 * t {
            (2.0 * c0 - xi / t) * (2.0 * c0 - xi / t) / (9.0 * gz)
        } else {
            0.0
        }
    };
    // Front: where the depth falls to 10 % of h₀. Thinner thresholds sit in
    // the tip, where a first-order scheme's diffusion is largest; they
    // converge too, more slowly.
    let front_exact = 0.5 * a * t_end * t_end + (2.0 - (9.0 * 0.1f64).sqrt()) * c0 * t_end;
    // The upslope wall sends a rarefaction down the reservoir; compare only
    // downslope of where it can have reached.
    let x_cmp = x0 + c0 * t_end + 0.5 * a * t_end * t_end + 0.1;
    let smax = a * t_end + 3.0 * c0;
    println!("Dam break on {:.0}°, μ = {MU}, h₀ = {h0} m, t = {t_end} s: exact front {front_exact:.3} m", zeta.to_degrees());
    println!("  dx (cm)  CFL    L1 err/L1    front (m)  front err (cm)  limited   (front: 10 % of h₀)");
    let mut prev: Option<f64> = None;
    for (dx, cfl) in [(0.04, 0.4), (0.02, 0.4), (0.01, 0.4), (0.005, 0.4), (0.01, 0.2), (0.01, 0.1)] {
        let nx = ((x1 - x0) / dx).round() as usize;
        let mut f = FlowLayer::new(nx, 1, dx, zeta, MU, G, Edges::CHUTE);
        for i in 0..nx {
            if x0 + (i as f64 + 0.5) * dx < 0.0 {
                f.set_h(i, 0, h0);
            }
        }
        let n = steps_for(t_end, dx, smax, cfl);
        let dt = t_end / n as f64;
        let mut limited = 0;
        for _ in 0..n {
            limited += f.step(dt).limited;
        }
        let (mut err, mut norm, mut front) = (0.0, 0.0, x0);
        for i in 0..nx {
            let x = x0 + (i as f64 + 0.5) * dx;
            let h = f.h(i, 0);
            if x >= x_cmp {
                let he = exact(x, t_end);
                err += (h - he).abs() * dx;
                norm += he * dx;
            }
            if h >= 0.1 * h0 {
                front = x + 0.5 * dx;
            }
        }
        let rel = err / norm;
        let rate = match prev {
            Some(p) if cfl == 0.4 => format!("  rate {:.2}", det::ln(p / rel) / det::ln(2.0)),
            _ => String::new(),
        };
        if cfl == 0.4 {
            prev = Some(rel);
        }
        println!(
            "  {:6.1}  {cfl:4.2}   {rel:9.5}   {front:9.3}   {:8.2}        {limited}{rate}",
            dx * 100.0,
            (front - front_exact) * 100.0
        );
    }
}

fn rest() {
    let zeta = 20f64.to_radians();
    println!(
        "\nRest: 0.4 m × 0.2 m × 5 cm block on {:.0}° (friction angle {:.1}°), closed box",
        zeta.to_degrees(),
        det::atan(MU).to_degrees()
    );
    println!("  dx (cm)  rest at (s)  centroid travel (m)  lateral std (m)     volume err   (block: std 0.0577)");
    for dx in [0.04, 0.02, 0.01, 0.005] {
        let (nx, ny) = ((1.6 / dx) as usize, (0.6 / dx) as usize);
        let mut f = FlowLayer::new(nx, ny, dx, zeta, MU, G, Edges { down: Edge::Wall, ..Edges::CHUTE });
        let (bx0, bx1, by0, by1) = (0.4, 0.8, 0.2, 0.4);
        for j in 0..ny {
            for i in 0..nx {
                let (x, y) = ((i as f64 + 0.5) * dx, (j as f64 + 0.5) * dx);
                if (bx0..bx1).contains(&x) && (by0..by1).contains(&y) {
                    f.set_h(i, j, 0.05);
                }
            }
        }
        let v0 = f.volume();
        let dt = 0.25 * dx; // Courant ≤ 0.25 for |u| + c below 1 m/s
        loop {
            f.step(dt);
            if f.at_rest() || f.time() > 30.0 {
                break;
            }
        }
        // Integral measures: centroid travel downslope and lateral standard
        // deviation of the deposit (robust to the thin toe).
        let (mut m, mut mx, mut my, mut myy) = (0.0, 0.0, 0.0, 0.0);
        for j in 0..ny {
            for i in 0..nx {
                let (x, y, h) = ((i as f64 + 0.5) * dx, (j as f64 + 0.5) * dx, f.h(i, j));
                m += h;
                mx += h * x;
                my += h * y;
                myy += h * y * y;
            }
        }
        let (cx, cy) = (mx / m, my / m);
        let sy = (myy / m - cy * cy).sqrt();
        let rest_at = if f.at_rest() { format!("{:8.3}", f.time()) } else { "   never".into() };
        println!(
            "  {:6.2}  {rest_at}     {:8.4}             {:8.4}             {:.1e}",
            dx * 100.0,
            cx - 0.5 * (bx0 + bx1),
            sy,
            (f.volume() - v0).abs() / v0
        );
    }
}

fn regimes() {
    println!("\nRegimes: 1 m × 10 cm release at the top of a 10 m chute, constant μ = {MU} (friction angle {:.1}°)", det::atan(MU).to_degrees());
    println!("  slope   front speed at 5 m / 9 m (m/s)   outcome");
    let dx = 0.02;
    let nx = (10.0 / dx) as usize;
    for deg in [20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0] {
        let mut f = FlowLayer::new(nx, 1, dx, f64::to_radians(deg), MU, G, Edges::CHUTE);
        for i in 0..(1.0 / dx) as usize {
            f.set_h(i, 0, 0.1);
        }
        let (mut t5, mut t5b, mut t9, mut t9b) = (None, None, None, None);
        let front = |f: &FlowLayer| (0..nx).rev().find(|&i| f.h(i, 0) >= 1e-3).map_or(0.0, |i| (i as f64 + 1.0) * dx);
        loop {
            let dt = f.stable_dt(0.3).min(2e-3);
            f.step(dt);
            let x = front(&f);
            let t = f.time();
            if t5.is_none() && x >= 4.5 {
                t5 = Some(t);
            }
            if t5b.is_none() && x >= 5.5 {
                t5b = Some(t);
            }
            if t9.is_none() && x >= 8.5 {
                t9 = Some(t);
            }
            if t9b.is_none() && x >= 9.5 {
                t9b = Some(t);
            }
            if t >= 20.0 || f.at_rest() || t9b.is_some() {
                break;
            }
        }
        let sp = |a: Option<f64>, b: Option<f64>| match (a, b) {
            (Some(a), Some(b)) => format!("{:5.2}", 1.0 / (b - a)),
            _ => "  -  ".into(),
        };
        let outcome = if f.at_rest() {
            format!("stopped, front at {:.2} m", front(&f))
        } else if t9b.is_some() {
            "reached the end".to_string()
        } else {
            "still moving at 20 s".to_string()
        };
        println!("  {deg:4.0}°   {}  /  {}                     {outcome}", sp(t5, t5b), sp(t9, t9b));
    }
}
