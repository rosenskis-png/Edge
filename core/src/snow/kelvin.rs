//! Theile's series element on a column, with the plastic memory in series
//! (decision 0022). Not yet in the contact: the law, its step and its
//! checks, ahead of replacing the age rule (decision 0019).
//!
//! A column's sinkage is δ = δ_p + p/K₁ + x: the plastic memory δ_p, an
//! instantaneous spring K₁ and a Kelvin element (K₂ ∥ c, τ = c/K₂) whose
//! strain x creeps toward p/K₂. Over a long hold the elastic part is p/k_e,
//! 1/k_e = 1/K₁ + 1/K₂: the snow's reload stiffness. In 0019's ratio form
//! K₁ = r·k_e, K₂ = k_e·r/(r − 1) (r = `reload_instant`, τ = `reload_tau`).
//!
//! **Yield is indexed by plastic sinkage.** The quasi-static virgin curve
//! p_v(δ) has its elastic part relaxed, so a column at plastic sinkage δ_pl
//! yields at the stress p_y with δ_v(p_y) − p_y/k_e = δ_pl: the crossing
//! of [`Snowpack::crossing`], p_y(δ_p) = p_v(δ*(δ_p)). A reload never
//! crushes below the last crushing stress (shakedown), at any rate.
//!
//! **The step.** Over a step h with the stress held at its end value, the
//! Kelvin strain moves exactly as x₁ = x₀·E + p·(1 − E)/K₂, E = e^(−h/τ).
//! - Reload (memory fixed): p = k_eff·(δ − δ_p − E·x₀), with
//!   1/k_eff = 1/K₁ + (1 − E)/K₂: K₁ for h ≪ τ, k_e for h ≫ τ. Contact
//!   starts where the free surface stands after the step's recovery.
//! - Crush (p ≥ p_y): δ = δ_v(p) − E·(p/K₂ − x₀). The virgin curve, moved
//!   up by the delayed strain that has not yet developed. It meets the
//!   reload line at p_y exactly (1/k_e − E/K₂ = 1/k_eff).
//! - After a crush to p, δ_p = δ_v(p) − p/k_e whatever the rate: the
//!   plastic sinkage is rate-independent, and the column then yields at p.
//!
//! At E = 0 every branch is the age-free law of [`Snowpack::pressure`].

use super::Snowpack;
use crate::math::det;

/// One step's constants of the series element on a snowpack.
#[derive(Clone, Copy, Debug)]
pub struct KelvinStep<'a> {
    pack: &'a Snowpack,
    /// K₁ (Pa/m).
    pub k1: f64,
    /// 1/K₂ (m/Pa); 0 without a delayed branch (r = 1).
    pub c2: f64,
    /// E = e^(−h/τ).
    pub decay: f64,
    /// k_eff (Pa/m): the reload line's slope over the step.
    pub keff: f64,
}

/// A column's state: plastic memory δ_p and Kelvin strain x (m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct KelvinState {
    pub dp: f64,
    pub x: f64,
}

impl Snowpack {
    /// The series element's constants for a step of `h` seconds.
    pub fn kelvin_step(&self, h: f64) -> KelvinStep<'_> {
        let r = self.reload_instant;
        assert!(r >= 1.0 && h >= 0.0);
        let k1 = r * self.ke;
        let c2 = if r > 1.0 { (r - 1.0) / (r * self.ke) } else { 0.0 };
        let decay = if c2 > 0.0 { det::exp(-h / self.reload_tau) } else { 0.0 };
        let keff = k1 / (1.0 + k1 * (1.0 - decay) * c2);
        KelvinStep { pack: self, k1, c2, decay, keff }
    }
}

impl KelvinStep<'_> {
    /// The yield stress p_y(δ_p) of a column with plastic memory δ_p.
    pub fn yield_stress(&self, dp: f64) -> f64 {
        self.pack.virgin_f64(self.pack.crossing(dp))
    }
    /// Where contact starts: the free surface after the step's recovery.
    pub fn onset(&self, s: KelvinState) -> f64 {
        s.dp + self.decay * s.x
    }
    /// The stress at sinkage δ at the end of the step, and dp/dδ.
    pub fn pressure(&self, delta: f64, s: KelvinState) -> (f64, f64) {
        let a = self.onset(s);
        if delta <= a {
            return (0.0, 0.0);
        }
        let py = self.yield_stress(s.dp);
        let pr = self.keff * (delta - a);
        if pr <= py {
            return (pr, self.keff);
        }
        self.crush(delta, s.x, py)
    }
    /// The crush branch: p with δ = δ_v(p) − E·(p/K₂ − x₀), from p_y up.
    fn crush(&self, delta: f64, x0: f64, py: f64) -> (f64, f64) {
        let pack = self.pack;
        let c = self.decay * self.c2;
        let de = pack.elastic_limit();
        // In σ = p − σ_b, past the elastic limit (p_y ≥ σ_b):
        // sinkage(σ) − c·σ = δ − δ_e − E·x₀ + c·σ_b. Concave and increasing
        // (sinkage' ≥ 1/sup p_col' > 1/k_e > c), so Newton from p_y rises
        // monotonically to the root.
        let target = delta - de - self.decay * x0 + c * pack.onset;
        let col = &pack.column;
        if let Some(h) = col.linear_hardness() {
            let k = 1.0 / (1.0 / h - c);
            return (pack.onset + k * target, k);
        }
        let mut s = (py - pack.onset).max(0.0);
        for _ in 0..100 {
            let (d, dd) = col.sinkage(s);
            let next = s - (d - c * s - target) / (dd - c);
            if next <= s * (1.0 + 4.0 * f64::EPSILON) {
                return (pack.onset + s, 1.0 / (dd - c));
            }
            s = next;
        }
        let dd = col.sinkage(s).1;
        (pack.onset + s, 1.0 / (dd - c))
    }
    /// The state at the end of a step that ends at sinkage δ.
    pub fn commit(&self, delta: f64, s: KelvinState) -> KelvinState {
        let a = self.onset(s);
        let x_free = self.decay * s.x;
        if delta <= a {
            return KelvinState { dp: s.dp, x: x_free };
        }
        let (p, _) = self.pressure(delta, s);
        if p <= self.yield_stress(s.dp) {
            // Memory held: the strain past it is p/K₁ + x.
            return KelvinState { dp: s.dp, x: delta - s.dp - p / self.k1 };
        }
        let x = x_free + p * (1.0 - self.decay) * self.c2;
        KelvinState { dp: (delta - p / self.k1 - x).max(s.dp), x }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packs() -> Vec<Snowpack> {
        vec![Snowpack::groomed(), Snowpack::federolf_average(), Snowpack::federolf_soft(), Snowpack::new_snow_10()]
    }

    /// Without a delayed branch, or over a step much longer than τ, the
    /// law is the age-free column law (0010).
    #[test]
    fn reduces_to_the_age_free_law() {
        for mut pack in packs() {
            for (r, h) in [(1.0, 2e-3), (30.0, 1e3)] {
                pack.reload_instant = r;
                let k = pack.kelvin_step(h);
                let d0 = 1e-3 + pack.elastic_limit();
                for &dp in &[0.0, 0.3e-3, 2e-3] {
                    for i in 0..400 {
                        let d = dp + i as f64 * 0.02 * d0;
                        let s = KelvinState { dp, x: if r == 1.0 { 0.0 } else { 1e-4 } };
                        let (p, _) = k.pressure(d, s);
                        let q = pack.pressure(d, dp);
                        assert!((p - q).abs() <= 1e-9 * q.max(1.0), "{} r {r}: δ {d} δp {dp}: {p} vs {q}", pack.name);
                        let c = k.commit(d, s);
                        let want = pack.plastic_after(d).max(dp);
                        assert!((c.dp - want).abs() <= 1e-12 + 1e-9 * want, "{} r {r}: δp' {} vs {want}", pack.name, c.dp);
                    }
                }
            }
        }
    }

    /// The branches meet at the yield stress; the slope by differences;
    /// and a crush leaves δ_p = δ_v(p) − p/k_e at any rate, so the column
    /// then yields at the stress it was crushed to.
    #[test]
    fn continuous_with_rate_independent_memory() {
        for pack in packs() {
            for h in [0.25e-3, 2e-3, 20e-3] {
                let k = pack.kelvin_step(h);
                for &dp in &[0.0, 0.3e-3, 2e-3] {
                    for &x in &[0.0, 1e-5] {
                        let s = KelvinState { dp, x };
                        let py = k.yield_stress(dp);
                        let dy = k.onset(s) + py / k.keff;
                        if py > 0.0 {
                            let (lo, hi) = (k.pressure(dy * (1.0 - 1e-12), s).0, k.pressure(dy * (1.0 + 1e-12), s).0);
                            assert!((hi - lo).abs() <= 1e-6 * py, "{} h {h}: {lo} | {hi} at p_y {py}", pack.name);
                        }
                        for i in 1..60 {
                            let d = k.onset(s) + (i as f64 + 0.37) * 0.05 * (dy - k.onset(s)).max(0.2e-3);
                            let (p, kp) = k.pressure(d, s);
                            let e = 1e-7 * d;
                            let fd = (k.pressure(d + e, s).0 - k.pressure(d - e, s).0) / (2.0 * e);
                            assert!((kp - fd).abs() <= 1e-5 * kp.max(1.0), "{} slope at {d}: {kp} vs {fd}", pack.name);
                            let c = k.commit(d, s);
                            if p > py {
                                let qs = pack.virgin_f64(pack.crossing(c.dp));
                                assert!((qs - p).abs() <= 1e-7 * p, "{} h {h}: crushed to {p}, yields at {qs}", pack.name);
                            }
                            assert!(c.dp >= dp && c.x >= 0.0);
                            // The stress the state holds is the one the law gave.
                            if p > 0.0 {
                                assert!(((d - c.dp - c.x) * k.k1 - p).abs() <= 1e-6 * p, "{} h {h}: state stress", pack.name);
                            }
                        }
                    }
                }
            }
        }
    }

    /// The column contact's form ([`crate::snow::ColumnEval`] with the
    /// series element): sharp, it is this law; rounded, within k_eff·ε/4
    /// of it, with its slope by differences; and its commit is this one's.
    #[test]
    fn column_eval_is_this_law() {
        for pack in packs() {
            for h in [0.5e-3, 2e-3] {
                let k = pack.kelvin_step(h);
                let sharp = pack.column_eval_kelvin(0.0, h);
                let eps = 1e-5;
                let law = pack.column_eval_kelvin(eps, h);
                for &dp in &[0.0, 0.3e-3, 2e-3, 20e-3] {
                    let c = law.cross(dp);
                    for &x in &[0.0, 2e-5] {
                        let s = KelvinState { dp, x };
                        let xe = k.decay * x;
                        let (a, ds) = law.kel_corners(dp, xe, &c);
                        let span = (ds - a).max(0.2e-3);
                        for i in -20..400 {
                            let d = a + (i as f64 + 0.37) * 0.01 * span;
                            let (p, _, _) = sharp.kel_pressure_at(d, dp, xe, &c);
                            let (q, _) = k.pressure(d, s);
                            assert!((p - q).abs() <= 1e-9 * q.max(1.0), "{} h {h} δp {dp} x {x}: δ {d}: {p} vs {q}", pack.name);
                            let (cd, cx) = sharp.kel_commit(d, dp, xe, &c);
                            let w = k.commit(d, s);
                            assert!((cd - w.dp).abs() <= 1e-12 + 1e-9 * w.dp && (cx - w.x).abs() <= 1e-15 + 1e-9 * w.x, "{} commit at {d}: ({cd}, {cx}) vs {w:?}", pack.name);
                            let (pr, kp, _) = law.kel_pressure_at(d, dp, xe, &c);
                            assert!(pr >= 0.0 && (pr - q).abs() <= 0.25 * k.keff * eps * (1.0 + 1e-9), "{} rounded at {d}: {pr} vs {q}", pack.name);
                            let e = 1e-3 * eps;
                            let fd = (law.kel_pressure_at(d + e, dp, xe, &c).0 - law.kel_pressure_at(d - e, dp, xe, &c).0) / (2.0 * e);
                            assert!((kp - fd).abs() <= 1e-4 * k.keff, "{} slope at {d}: {kp} vs {fd}", pack.name);
                        }
                    }
                }
            }
        }
    }

    /// Cycled on its reload line, the column's loss tangent converges to
    /// the series element's, 1/K* = 1/K₁ + 1/(K₂ + iωc).
    #[test]
    fn loss_tangent_is_the_series_elements() {
        let pack = Snowpack::groomed();
        let (r, ke, tau) = (pack.reload_instant, pack.ke, pack.reload_tau);
        let (k1, k2) = (r * ke, ke * r / (r - 1.0));
        for f in [5.0, 25.0, 100.0] {
            let w = 2.0 * std::f64::consts::PI * f;
            // 1/K* = 1/K₁ + 1/(K₂ + iωc), c = τ·K₂; tan δ = Im K*/Re K*.
            let (a2, b2) = (k2, w * tau * k2);
            let m2 = a2 * a2 + b2 * b2;
            let (re, im) = (1.0 / k1 + a2 / m2, -b2 / m2);
            let want = -im / re;
            let n = 8000;
            let h = 1.0 / (f * n as f64);
            let k = pack.kelvin_step(h);
            // A memory deep enough that the cycle stays on the reload line,
            // started relaxed at the mean strain.
            let (e0, amp) = (50e-6, 1e-6);
            let mut s = KelvinState { dp: 5e-3, x: ke * e0 / k2 };
            let (mut ps, mut pc) = (0.0, 0.0);
            for i in 0..(6 * n) {
                let t = (i + 1) as f64 * h;
                let d = 5e-3 + e0 + amp * det::sin(w * t);
                let (p, _) = k.pressure(d, s);
                assert!(p > 0.0 && p < k.yield_stress(s.dp), "{f} Hz: p {p}");
                if i >= 5 * n {
                    ps += p * det::sin(w * t);
                    pc += p * det::cos(w * t);
                }
                s = k.commit(d, s);
            }
            // p = p̄ + amp·(K'·sin ωt + K''·cos ωt).
            let tan = pc / ps;
            assert!((tan - want).abs() <= 2e-3 * want, "{f} Hz: tan δ {tan} vs {want}");
        }
    }
}
