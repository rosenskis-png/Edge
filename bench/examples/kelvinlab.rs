//! Theile's series element on one column (decision 0022, `snow::kelvin`):
//! what it changes against the age-free law, before it enters the contact.
//!
//! RATE: a fresh column pushed down at constant speed v. The depth at
//!   which the stress reaches each of two reference stresses, against the
//!   quasi-static virgin curve's depth: the delayed strain that has not yet
//!   developed moves the virgin curve up by up to p/K₂ (fast loading).
//! FREQ: the loss tangent of a column cycled on its reload line: the series
//!   element's, 1/K* = 1/K₁ + 1/(K₂ + iωc), and the step's integration of
//!   it at the step sizes `STEPS_H` (the age-free law has none).
//! HOLD: a column loaded to p at speed v (crushing), then held at p:
//!   the creep that follows, and its time scale.
//!
//! Usage: kelvinlab. Env: MODE (rate, freq, hold; all), SPEEDS (m/s;
//! 0.001,0.01,0.04,0.1,1,5), STEPS_H (ms; 0.25,1,2).

use edge_core::math::det;
use edge_core::snow::Snowpack;
use edge_core::snow::kelvin::KelvinState;

fn list(var: &str, scale: f64, default: &[f64]) -> Vec<f64> {
    std::env::var(var).ok().map(|s| s.split(',').map(|x| x.parse::<f64>().unwrap() * scale).collect()).unwrap_or(default.iter().map(|x| x * scale).collect())
}

/// The quasi-static depth at stress p: δ_v(p), by bisection.
fn depth_qs(pack: &Snowpack, p: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..200 {
        let m = 0.5 * (lo + hi);
        if pack.virgin_f64(m) < p { lo = m } else { hi = m }
    }
    hi
}

/// Push a fresh column at speed v; the depth where the stress first
/// reaches p (linear between steps), and the state there.
fn push(pack: &Snowpack, v: f64, p_ref: f64) -> (f64, KelvinState) {
    let dq = depth_qs(pack, p_ref);
    // Two hundred steps to the quasi-static depth, and no step past τ/20.
    let h = (dq / v / 200.0).min(pack.reload_tau / 20.0);
    let k = pack.kelvin_step(h);
    let mut s = KelvinState::default();
    let (mut d0, mut p0) = (0.0, 0.0);
    for n in 1.. {
        let d = v * h * n as f64;
        let (p, _) = k.pressure(d, s);
        if p >= p_ref {
            return (d0 + (d - d0) * (p_ref - p0) / (p - p0), s);
        }
        s = k.commit(d, s);
        (d0, p0) = (d, p);
    }
    unreachable!()
}

fn main() {
    let mode = std::env::var("MODE").unwrap_or_default();
    let all = mode.is_empty() || mode == "all";
    let speeds = list("SPEEDS", 1.0, &[0.001, 0.01, 0.04, 0.1, 1.0, 5.0]);
    let snows: Vec<(Snowpack, [f64; 2])> = vec![
        (Snowpack::soft_piste(), [0.1e6, 0.5e6]),
        (Snowpack::mossner("Stuben", 0.67e9), [0.1e6, 1e6]),
        (Snowpack::groomed(), [0.1e6, 1e6]),
        (Snowpack::hard_piste(), [0.3e6, 3e6]),
        (Snowpack::federolf_soft(), [0.1e6, 0.5e6]),
        (Snowpack::federolf_average(), [0.3e6, 1e6]),
        (Snowpack::federolf_hard(), [0.5e6, 2e6]),
        (Snowpack::new_snow_10(), [3e3, 30e3]),
    ];
    let (r, tau) = (snows[0].0.reload_instant, snows[0].0.reload_tau);
    println!("series element: K₁ = {r}·k_e, K₂ = k_e·{r}/{}, τ = {} ms (every snow; one snow measured, Theile et al. 2009)", r - 1.0, tau * 1e3);
    if all || mode == "rate" {
        println!("\nRATE  fresh column pushed at v: depth (mm) where the stress reaches p, against the quasi-static depth");
        for (pack, prefs) in &snows {
            for &p_ref in prefs {
                let dq = depth_qs(pack, p_ref);
                let k2 = pack.ke * r / (r - 1.0);
                let mut line = format!("  {:28} p {:7.1} kPa  quasi-static {:7.4}", pack.name, p_ref * 1e-3, dq * 1e3);
                for &v in &speeds {
                    let (d, _) = push(pack, v, p_ref);
                    line += &format!("  {}: {:7.4} ({:+5.1} %)", v, d * 1e3, (d / dq - 1.0) * 100.0);
                }
                line += &format!("  [p/K₂ {:.4} mm]", p_ref / k2 * 1e3);
                println!("{line}");
            }
        }
    }
    if all || mode == "freq" {
        println!("\nFREQ  loss tangent of a column cycled on its reload line (relaxed at 50 µm past a 5 mm memory, ±1 µm)");
        let pack = Snowpack::groomed();
        let (ke, k1, k2) = (pack.ke, r * pack.ke, pack.ke * r / (r - 1.0));
        let steps = list("STEPS_H", 1e-3, &[0.25, 1.0, 2.0]);
        for f in [2.0, 5.0, 12.5, 25.0, 50.0, 100.0] {
            let w = 2.0 * std::f64::consts::PI * f;
            let (a2, b2) = (k2, w * tau * k2);
            let m2 = a2 * a2 + b2 * b2;
            let (re, im) = (1.0 / k1 + a2 / m2, -b2 / m2);
            let (kr, ki) = (re / (re * re + im * im), -im / (re * re + im * im));
            let mut line = format!("  {f:6.1} Hz  element: tan δ {:6.3}, |K*|/k_e {:6.2}", ki / kr, (kr * kr + ki * ki).sqrt() / ke);
            for &h in &steps {
                let n = (1.0 / (f * h)).round().max(1.0) as usize;
                let h = 1.0 / (f * n as f64);
                let k = pack.kelvin_step(h);
                let (e0, amp) = (50e-6, 1e-6);
                let mut s = KelvinState { dp: 5e-3, x: ke * e0 / k2 };
                let (mut ps, mut pc) = (0.0, 0.0);
                let cycles = 8 + (2.0 * tau * f).ceil() as usize;
                for i in 0..(cycles * n) {
                    let t = (i + 1) as f64 * h;
                    let d = 5e-3 + e0 + amp * det::sin(w * t);
                    let (p, _) = k.pressure(d, s);
                    if i >= (cycles - 2) * n {
                        ps += p * det::sin(w * t);
                        pc += p * det::cos(w * t);
                    }
                    s = k.commit(d, s);
                }
                line += &format!("  h {:.2} ms ({n:4}/cycle): {:6.3}", h * 1e3, pc / ps);
            }
            println!("{line}");
        }
    }
    if all || mode == "hold" {
        println!("\nHOLD  loaded to p at v, then held at p: creep (µm) after 5, 21, 100 ms, and the total (p/K₂ less the strain that had developed)");
        for (pack, prefs) in &snows {
            let p = prefs[1];
            let k2 = pack.ke * r / (r - 1.0);
            for &v in &[0.01, 1.0] {
                let (d0, s0) = push(pack, v, p);
                // Held at p: reload from the crushed state, δ = onset + p/k_eff.
                let h = 0.05e-3;
                let k = pack.kelvin_step(h);
                let mut s = k.commit(d0, s0);
                let mut out = Vec::new();
                for n in 1..=2000 {
                    let d = k.onset(s) + p / k.keff;
                    s = k.commit(d, s);
                    let t = n as f64 * h;
                    if [5e-3, 21e-3, 100e-3].iter().any(|&m| (t - m).abs() < 0.5 * h) {
                        out.push(d - d0);
                    }
                }
                println!("  {:28} p {:7.1} kPa  v {v:5.2} m/s: creep {:7.2} {:7.2} {:7.2}  (p/K₂ {:6.2}, sinkage {:7.3} mm)", pack.name, p * 1e-3, out[0] * 1e6, out[1] * 1e6, out[2] * 1e6, p / k2 * 1e6, d0 * 1e3);
            }
        }
    }
}
