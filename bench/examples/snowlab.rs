//! Snow lab (0006 P6): ski-less indentation checks of candidate column laws
//! against published plate, piston and edge-tool data. Analytic and instant.
//!
//! Laws (pressure on a column compressed by δ along its axis):
//!   L0  linear columns          p = H·δ
//!   L5  crush front             p = k·δ up to σ_b, then σ_b (plateau);
//!                               crushed density from the Abele & Gow 1976 envelope
//! Column axis, for a tool that moves along a fixed direction:
//!   vertical      columns are plumb (current game code)
//!   along motion  columns follow the tool's motion
//!
//! Usage: snowlab

use edge_core::math::det;

/// Abele & Gow 1976 (CRREL 76-21) yield envelope, fast uniaxial compaction:
/// σ_y = 0.05 MPa · exp(K_AG (ρ − 500)). Returns MPa.
const K_AG: f64 = 0.0154; // m³/kg
fn sigma_y(rho: f64) -> f64 {
    0.05 * det::exp(K_AG * (rho - 500.0))
}
/// Density a layer is crushed to under pressure p (MPa).
fn crushed_density(p: f64) -> f64 {
    500.0 + det::ln(p / 0.05) / K_AG
}

#[derive(Clone, Copy)]
enum Law {
    Linear { h: f64 },                 // MPa/mm
    Crush { k: f64, sigma_b: f64 },    // MPa/mm, MPa
}

impl Law {
    /// Column work per area, ψ(δ) = ∫p dδ  (MPa·mm).
    fn psi(self, d: f64) -> f64 {
        match self {
            Law::Linear { h } => 0.5 * h * d * d,
            Law::Crush { k, sigma_b } => {
                let de = sigma_b / k;
                if d <= de { 0.5 * k * d * d } else { sigma_b * (d - 0.5 * de) }
            }
        }
    }
}

/// Inclined plate (Federolf device): plate inclined θ to the surface, pushed d
/// along its normal, trace depth D = d·cos θ. Mean pressure F/A on the plate
/// with A = b·d/tan θ (Federolf's definition). Derivation in 0006 P6:
///   vertical columns:     p̄ = cos²θ · ψ(D)/D
///   along-motion columns: p̄ = ψ(d)/d
fn plate_mean(law: Law, theta: f64, depth: f64, along_motion: bool) -> f64 {
    let c = det::cos(theta);
    if along_motion {
        let d = depth / c;
        law.psi(d) / d
    } else {
        c * c * law.psi(depth) / depth
    }
}

/// Least-squares line p = A·D + B over D in [3, 30] mm (Federolf's fit range).
fn fit_line(f: impl Fn(f64) -> f64) -> (f64, f64) {
    let n = 28;
    let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
    for i in 0..n {
        let x = 3.0 + 27.0 * i as f64 / (n - 1) as f64;
        let y = f(x);
        sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    let nf = n as f64;
    let a = (nf * sxy - sx * sy) / (nf * sxx - sx * sx);
    (a, (sy - a * sx) / nf)
}

fn main() {
    let deg = std::f64::consts::PI / 180.0;

    println!("== 1. Federolf 2005 piston (1 cm², vertical, sintered lab snow ρ0 = 505)");
    println!("   measured: ramp 2.35 MPa/mm to ≈0.7 mm, then p = 1.6 MPa + 0.052 MPa/mm·D");
    let (k, sigma_b, a) = (2.35, 1.6, 0.052);
    let tau = a * 100.0 / 40.0; // perimeter shear: A = τ·perimeter/area per mm
    println!("   L5 fit (3 numbers from one curve, not a test): k = {k}, σ_b = {sigma_b} MPa, perimeter τ = {tau:.3} MPa");
    println!("   ramp ends at σ_b/k = {:.2} mm (measured ≈ 0.7)", sigma_b / k);

    println!("\n== 2. Crushed density (prediction, nothing fitted)");
    println!("   Federolf: sample ρ0 = 450 compacted to 710 (0.5 mm under piston), 690 (4.1 mm)");
    let b450 = 0.0006 * det::exp(0.0158 * 450.0);
    println!("   onset σ_b(450) from Federolf's lab fit B = 0.0006·e^(0.0158ρ): {b450:.3} MPa");
    println!("   L5 crushed density from Abele & Gow envelope: {:.0} kg/m³", crushed_density(b450));
    println!("   A&G envelope at ρ0 = 450: σ_y = {:.3} MPa (broken snow; sintering lifts onset ≈ {:.0}×)",
        sigma_y(450.0), b450 / sigma_y(450.0));

    println!("\n== 3. Inclined plate vs edging angle (Federolf 2006: A ∝ 1/cos θ for θ < 40°, B per snow, angle-free)");
    println!("   fitted p̄ = A·D + B over D = 3–30 mm; A in MPa/mm, B in MPa");
    let laws = [
        ("L0  H = 0.05 MPa/mm", Law::Linear { h: 0.05 }),
        ("L5  k = 2.35, σ_b = 0.3", Law::Crush { k: 2.35, sigma_b: 0.3 }),
    ];
    for (name, law) in laws {
        for along in [false, true] {
            print!("   {name:<24} {:<13}", if along { "along motion" } else { "vertical" });
            let mut a20 = 0.0;
            for th in [20.0, 30.0, 40.0] {
                let (a, b) = fit_line(|d| plate_mean(law, th * deg, d, along));
                if th == 20.0 { a20 = a; }
                let ratio = if a20.abs() > 1e-12 { a / a20 } else { 0.0 };
                print!("  {th:>2}°: A {a:.4} B {b:.3} (A/A20 {ratio:.2})");
            }
            println!();
        }
    }
    let r = |t: f64| det::cos(20.0 * deg) / det::cos(t * deg);
    println!("   Federolf A/A20 for 1/cos θ: 30° {:.2}, 40° {:.2}", r(30.0), r(40.0));

    println!("\n== 4. Edged tool, vertical push (Mössner 2013 device): effective H_V = F/V vs edge depth e");
    println!("   L5 gives H_V = k while k·e < σ_b, then 2σ_b/e: falls with depth (F ∝ contact area)");
    for (k, sb) in [(1.0, 0.3), (1.0, 1.0), (2.35, 1.6)] {
        let law = Law::Crush { k, sigma_b: sb };
        print!("   k = {k:<4} σ_b = {sb:<4}:");
        for e in [0.25, 0.5, 1.0, 2.0, 4.0] {
            print!("  e={e}: {:.2}", 2.0 * law.psi(e) / (e * e));
        }
        println!("  (N/mm³)");
    }

    println!("\n== 5. Sledge afterbody (Mössner 2014): load F/L ≈ 0.8 N/mm at 35°, depth ≈ 3 mm, fitted H = 0.745 (GS) / 0.110 (CA)");
    let th = 35.0 * deg;
    for (name, h, s) in [("GS", 0.745, 0.126), ("CA", 0.110, 0.060)] {
        // F/L = ψ(ε)/tan θ  →  solve ε
        let solve = |law: Law| {
            let (mut lo, mut hi) = (0.0, 100.0);
            for _ in 0..60 {
                let m = 0.5 * (lo + hi);
                if law.psi(m) / det::tan(th) > 0.8 { hi = m } else { lo = m }
            }
            0.5 * (lo + hi)
        };
        let e0 = solve(Law::Linear { h });
        let e5 = solve(Law::Crush { k: h, sigma_b: s });
        println!("   {name}: L0 ε = {e0:.2} mm;  L5 with σ_b = their S ({s}) ε = {e5:.2} mm  → σ_b ≠ S_f unless ε ≫ measured");
    }

    println!("\n== 6. Snow cutting (Tada & Hirano 2002): ρ 383, vane shear 24.9 kPa, 0.065 m/s, depths 2–6 mm");
    println!("   measured: forces linear in depth and width; regressions (kPa per depth·width) below");
    println!("   crush plateau: work per swept volume = σ_b, so P_H = σ_b for any α, γ; with face friction tan φ the");
    println!("   reaction tilts from the face normal: P_V = P_H·cot(α+φ)/sin γ, P_T = P_H·cot γ (no friction along the edge)");
    let sa = |a: f64| det::sin(a * deg);
    let ta = |a: f64| det::tan(a * deg);
    let ph = |g: f64, a: f64| det::exp(5.212) * det::pow(sa(g), -0.2371) * det::pow(sa(a), 0.2366) * det::pow(ta(a), -0.01530);
    let pv = |g: f64, a: f64| det::exp(20.84) * det::pow(sa(g), -0.8833) * det::pow(a, -3.993) * det::pow(sa(a), 3.180);
    let pt = |g: f64, a: f64| det::exp(5.118) * det::pow(ta(g), -0.6279) * det::pow(ta(a), 0.1610);
    for g in [90.0, 45.0, 30.0] {
        for a in [15.0, 30.0, 45.0] {
            let (h, v, t) = (ph(g, a), pv(g, a), pt(g, a));
            // friction angle implied by the measured V/H at this (α, γ)
            let phi = det::atan(1.0 / (v * sa(g) / h)) / deg - a;
            let tpred = h / ta(g);
            print!("   γ {g:>2}° α {a:>2}°: P_H {h:>4.0}  P_V {v:>4.0} (face normal, no friction: {:>4.0}; implied φ {phi:>4.1}°)", h / ta(a) / sa(g));
            if g < 90.0 { print!("  P_T {t:>4.0} (pred {tpred:>4.0})"); }
            println!();
        }
    }
    println!("   crushed density at σ_b ≈ 0.16 MPa: {:.0} kg/m³; σ_b / A&G envelope(383) = {:.0}×; σ_b / vane shear = {:.1}",
        crushed_density(0.16), 0.16 / sigma_y(383.0), 0.16 / 0.0249);
}
