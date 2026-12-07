//! Layered vertical-column compaction law.
//!
//! Each column of snow responds to vertical stress σ by compacting. Virgin
//! loading follows the sum of the layers' sinkages:
//!
//!   δ(σ) = Σᵢ Dᵢ·(1 − exp(−σ / (Hᵢ Dᵢ)))      (Dᵢ finite)
//!        + Σⱼ σ / Hⱼ                            (Dⱼ = ∞)
//!
//! where Hᵢ is the layer's hardness (stress per sinkage, Pa/m) and Dᵢ its
//! compaction capacity (m). At small sinkage each layer is linear,
//! σ = H δ — the law measured for compacted piste snow by Mössner et al.
//! (2013, J. Glaciol. 59(218), "p = H_V ε, F_n = H_V V") — and a finite layer
//! stiffens as it approaches full compaction. A soft layer over a hard one
//! compacts first, then the load passes to the layer below.
//!
//! The virgin pressure p_col(δ) is the inverse, found by safeguarded Newton
//! iteration. Unloading and reloading below the previous maximum are elastic
//! with stiffness k_e (see [`Snowpack::ke`]).

use crate::math::{Real, det};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    /// Hardness H (Pa/m): stress per unit sinkage at small sinkage.
    pub hardness: f64,
    /// Compaction capacity D (m): the most this layer can compact.
    /// `f64::INFINITY` for a layer that stays linear (thick or rigid base).
    pub capacity: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ColumnLaw {
    pub layers: Vec<Layer>,
}

impl ColumnLaw {
    pub fn new(layers: Vec<Layer>) -> Self {
        assert!(!layers.is_empty(), "a snowpack needs at least one layer");
        assert!(layers.iter().any(|l| l.capacity.is_infinite()), "the bottom of the column must stay finite-stiff (one layer with infinite capacity)");
        assert!(layers.iter().all(|l| l.hardness > 0.0 && l.capacity > 0.0));
        Self { layers }
    }

    /// Sinkage under virgin stress σ ≥ 0, and dδ/dσ.
    pub fn sinkage(&self, sigma: f64) -> (f64, f64) {
        let mut d = 0.0;
        let mut dd = 0.0;
        for l in &self.layers {
            if l.capacity.is_infinite() {
                d += sigma / l.hardness;
                dd += 1.0 / l.hardness;
            } else {
                let e = det::exp(-sigma / (l.hardness * l.capacity));
                d += l.capacity * (1.0 - e);
                dd += e / l.hardness;
            }
        }
        (d, dd)
    }

    /// Small-sinkage stiffness of the whole column: 1 / Σ(1/Hᵢ).
    pub fn initial_hardness(&self) -> f64 {
        1.0 / self.layers.iter().map(|l| 1.0 / l.hardness).sum::<f64>()
    }

    /// Supremum of the virgin tangent stiffness dp/dδ: the series hardness
    /// of the layers that never saturate (dδ/dσ ≥ Σ_{D=∞} 1/H).
    pub fn max_slope(&self) -> f64 {
        1.0 / self.layers.iter().filter(|l| l.capacity.is_infinite()).map(|l| 1.0 / l.hardness).sum::<f64>()
    }

    /// ∫₀^σ δ(σ') dσ'.
    fn complementary(&self, sigma: f64) -> f64 {
        let mut c = 0.0;
        for l in &self.layers {
            if l.capacity.is_infinite() {
                c += 0.5 * sigma * sigma / l.hardness;
            } else {
                let hd = l.hardness * l.capacity;
                c += l.capacity * (sigma - hd * (1.0 - det::exp(-sigma / hd)));
            }
        }
        c
    }

    /// Work of virgin compaction to sinkage δ per unit area,
    /// Ψ(δ) = ∫₀^δ p dδ' = σδ − ∫₀^σ δ dσ' (σ = p(δ)), and its value as any
    /// [`Real`] (dΨ/dδ = p).
    pub fn energy_f64(&self, delta: f64) -> f64 {
        if delta <= 0.0 {
            return 0.0;
        }
        let s = self.pressure_f64(delta);
        s * delta - self.complementary(s)
    }
    pub fn energy<T: Real>(&self, delta: T) -> T {
        let dv = delta.val();
        if dv <= 0.0 {
            return T::zero();
        }
        (delta - dv) * self.pressure_f64(dv) + self.energy_f64(dv)
    }

    /// Virgin pressure at sinkage δ ≥ 0 (f64).
    pub fn pressure_f64(&self, delta: f64) -> f64 {
        if delta <= 0.0 {
            return 0.0;
        }
        // δ(σ) is increasing and concave; bracket and Newton.
        let mut lo = 0.0;
        let mut hi = delta * self.layers.iter().map(|l| l.hardness).fold(0.0, f64::max).max(1.0);
        // Grow `hi` until it brackets (saturating layers can need more).
        while self.sinkage(hi).0 < delta {
            lo = hi;
            hi *= 4.0;
        }
        let mut s = delta * self.initial_hardness();
        if !(s > lo && s < hi) {
            s = 0.5 * (lo + hi);
        }
        for _ in 0..100 {
            let (d, dd) = self.sinkage(s);
            let f = d - delta;
            if f > 0.0 {
                hi = s;
            } else {
                lo = s;
            }
            let mut next = s - f / dd;
            if !(next > lo && next < hi) {
                next = 0.5 * (lo + hi);
            }
            if (next - s).abs() <= 1e-14 * s.max(1.0) {
                return next;
            }
            s = next;
        }
        s
    }

    /// Virgin pressure at sinkage δ over any [`Real`]: the value by Newton
    /// iteration, the derivative by the implicit-function rule
    /// dp/dδ = 1 / (dδ/dσ).
    pub fn pressure<T: Real>(&self, delta: T) -> T {
        let dv = delta.val();
        if dv <= 0.0 {
            return T::zero();
        }
        let p = self.pressure_f64(dv);
        let (_, dd) = self.sinkage(p);
        (delta - dv) * (1.0 / dd) + p
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    #[test]
    fn linear_layer_is_mossner_law() {
        let c = ColumnLaw::new(vec![Layer { hardness: 1.0e9, capacity: f64::INFINITY }]);
        assert!((c.pressure_f64(1.5e-3) - 1.5e6).abs() < 1e-6);
    }

    #[test]
    fn soft_over_hard_compacts_soft_first() {
        // 5 cm of soft snow able to compact 3 cm, over groomed.
        let c = ColumnLaw::new(vec![Layer { hardness: 4.0e7, capacity: 0.03 }, Layer { hardness: 1.0e9, capacity: f64::INFINITY }]);
        for &d in &[1e-4, 1e-3, 1e-2, 2.9e-2, 3.5e-2] {
            let p = c.pressure_f64(d);
            assert!((c.sinkage(p).0 - d).abs() < 1e-12, "inverse at {d}");
        }
        // Small sinkage: series stiffness ≈ soft layer.
        assert!((c.pressure_f64(1e-5) / 1e-5 - c.initial_hardness()).abs() / c.initial_hardness() < 1e-3);
        // Past the soft layer's capacity the hard layer carries the load.
        assert!(c.pressure_f64(0.035) > 1.0e6);
        // Derivative by AD matches finite differences.
        let d = 0.02;
        let ad = c.pressure(Dual::<1>::var(d, 0)).d[0];
        let fd = (c.pressure_f64(d + 1e-9) - c.pressure_f64(d - 1e-9)) / 2e-9;
        assert!((ad - fd).abs() < 1e-5 * fd.abs());
        // Energy: dΨ/dδ = p.
        for &d in &[1e-4, 0.02, 0.034] {
            let e = 1e-8;
            let fd = (c.energy_f64(d + e) - c.energy_f64(d - e)) / (2.0 * e);
            assert!((fd - c.pressure_f64(d)).abs() < 1e-5 * c.pressure_f64(d), "dΨ/dδ at {d}");
        }
        assert!((c.max_slope() - 1.0e9).abs() < 1e-6);
    }
}
