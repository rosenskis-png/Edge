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
//! The virgin pressure p_col(δ) is the inverse: closed form for a linear
//! column, safeguarded Newton iteration otherwise. Unloading and reloading below the previous maximum are elastic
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

/// [`ColumnLaw`]'s inversion table: decades of σ from 1 Pa, and points per decade.
const TABLE_DECADES: usize = 9;
const TABLE_PER_DECADE: usize = 16;

#[derive(Clone, Debug, PartialEq)]
pub struct ColumnLaw {
    layers: Vec<Layer>,
    /// [`ColumnLaw::linear_hardness`], kept: the pressure asks it per call.
    linear: Option<f64>,
    /// A nonlinear law's (δ(σ), σ) at σ = 10^(k/16) Pa, 1 Pa to 1 GPa:
    /// each inversion starts inside its bracket, so Newton takes a few
    /// steps where a cold start took tens (numerical only: the same root).
    table: Vec<(f64, f64)>,
}

impl ColumnLaw {
    pub fn new(layers: Vec<Layer>) -> Self {
        assert!(!layers.is_empty(), "a snowpack needs at least one layer");
        assert!(layers.iter().any(|l| l.capacity.is_infinite()), "the bottom of the column must stay finite-stiff (one layer with infinite capacity)");
        assert!(layers.iter().all(|l| l.hardness > 0.0 && l.capacity > 0.0));
        let mut law = Self { layers, linear: None, table: Vec::new() };
        law.linear = law.layers.iter().all(|l| l.capacity.is_infinite()).then(|| law.max_slope());
        if law.linear.is_none() {
            law.table = (0..=TABLE_DECADES * TABLE_PER_DECADE).map(|k| det::exp(k as f64 * (std::f64::consts::LN_10 / TABLE_PER_DECADE as f64))).map(|s| (law.sinkage(s).0, s)).collect();
        }
        law
    }

    pub fn layers(&self) -> &[Layer] {
        &self.layers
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

    /// Sinkage δ* ≥ δ_p where elastic reload from δ_p (stiffness k_e) meets
    /// the virgin curve: k_e(δ* − δ_p) = p_col(δ*).
    ///
    /// Solved in σ, where δ(σ) is explicit (no nested inversion of p_col):
    /// h(σ) = k_e·δ(σ) − σ − k_e·δ_p is increasing (k_e > sup p_col') and
    /// concave, so Newton from σ = 0 rises monotonically to the root. For a
    /// linear column, δ* = k_e·δ_p / (k_e − H) in closed form.
    pub fn crossing(&self, ke: f64, dp: f64) -> f64 {
        if dp <= 0.0 {
            return 0.0;
        }
        if let Some(h) = self.linear_hardness() {
            return ke * dp / (ke - h);
        }
        // From the table's last σ below the root (h is increasing, so the
        // start stays below it and Newton still rises monotonically).
        let k = self.table.partition_point(|&(d, s)| ke * d - s - ke * dp < 0.0);
        let mut s = if k == 0 { 0.0 } else { self.table[k - 1].1 };
        for _ in 0..100 {
            let (d, dd) = self.sinkage(s);
            let next = s - (ke * d - s - ke * dp) / (ke * dd - 1.0);
            // Monotone from below: stop when the rise reaches round-off.
            if next <= s * (1.0 + 4.0 * f64::EPSILON) {
                return d;
            }
            s = next;
        }
        self.sinkage(s).0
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

    /// The column's hardness if it is linear (no finite-capacity layer):
    /// then p_col(δ) = H·δ exactly.
    pub fn linear_hardness(&self) -> Option<f64> {
        self.linear
    }

    /// Virgin pressure at sinkage δ ≥ 0 (f64).
    pub fn pressure_f64(&self, delta: f64) -> f64 {
        if delta <= 0.0 {
            return 0.0;
        }
        if let Some(h) = self.linear_hardness() {
            return h * delta;
        }
        // δ(σ) is increasing and concave; bracket and Newton. The table
        // brackets δ where it reaches.
        let k = self.table.partition_point(|&(d, _)| d < delta);
        let (mut lo, mut hi) = if k > 0 && k < self.table.len() {
            (self.table[k - 1].1, self.table[k].1)
        } else {
            (0.0, delta * self.layers.iter().map(|l| l.hardness).fold(0.0, f64::max).max(1.0))
        };
        if k == self.table.len() && k > 0 {
            lo = self.table[k - 1].1;
            hi = hi.max(lo * 2.0);
        }
        // Grow `hi` until it brackets (saturating layers can need more).
        while self.sinkage(hi).0 < delta {
            lo = hi;
            hi *= 4.0;
        }
        let mut s = if k > 0 && k < self.table.len() {
            // Linear in δ across the bracket.
            let ((d0, s0), (d1, s1)) = (self.table[k - 1], self.table[k]);
            s0 + (s1 - s0) * (delta - d0) / (d1 - d0)
        } else {
            delta * self.initial_hardness()
        };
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
        // Elastic reload meets the virgin curve at the crossing.
        let ke = 1.0e10;
        for &dp in &[1e-5, 1e-3, 0.025, 0.04] {
            let d = c.crossing(ke, dp);
            let r = ke * (d - dp) - c.pressure_f64(d);
            assert!(r.abs() < 1e-9 * c.pressure_f64(d), "crossing at δp = {dp}: residual {r}");
        }
        let lin = ColumnLaw::new(vec![Layer { hardness: 1.0e9, capacity: f64::INFINITY }]);
        let d = lin.crossing(ke, 1e-3);
        assert!((ke * (d - 1e-3) - lin.pressure_f64(d)).abs() < 1e-6);
    }
}
