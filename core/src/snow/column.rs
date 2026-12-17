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
//! A column may also hold one [`Envelope`]: loose snow compacted to the
//! density a measured envelope gives at the stress, in series with the
//! layers.
//!
//! The virgin pressure p_col(δ) is the inverse: closed form for a linear
//! column, safeguarded Newton iteration otherwise. Unloading and reloading below the previous maximum are elastic
//! with stiffness k_e (see [`Snowpack::ke`]).

use std::sync::Arc;

use crate::math::{Real, det};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    /// Hardness H (Pa/m): stress per unit sinkage at small sinkage.
    pub hardness: f64,
    /// Compaction capacity D (m): the most this layer can compact.
    /// `f64::INFINITY` for a layer that stays linear (thick or rigid base).
    pub capacity: f64,
}

/// Loose snow of density ρ₀ and depth D compacted in confined compression to
/// the density ρ_f(σ) = ρ_r + ln(σ/σ_r)/k (Abele & Gow's envelope, decision
/// 0021): it sinks D·(1 − ρ₀/ρ_f) at stress σ_y + σ', where σ_y = σ_r·e^(k(ρ₀ − ρ_r))
/// is the stress at which ρ_f = ρ₀ and σ' the stress the column law sees.
/// ρ_f stops at the density of ice ([`RHO_ICE`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Envelope {
    /// D (m).
    pub depth: f64,
    /// ρ₀ (kg/m³).
    pub density: f64,
    /// σ_r (Pa), k (m³/kg), ρ_r (kg/m³).
    pub sigma_ref: f64,
    pub rate: f64,
    pub rho_ref: f64,
}

/// Density of ice (kg/m³): the most any snow compacts to.
pub const RHO_ICE: f64 = 917.0;

impl Envelope {
    /// σ_y: the stress at which the envelope reaches ρ₀.
    pub fn onset(&self) -> f64 {
        self.sigma_ref * det::exp(self.rate * (self.density - self.rho_ref))
    }
    /// The stress (past onset) at which ρ_f reaches ice.
    fn full(&self, onset: f64) -> f64 {
        onset * (det::exp(self.rate * (RHO_ICE - self.density)) - 1.0)
    }
}

/// 8-point Gauss–Legendre nodes and weights on [−1, 1] (positive half).
const GL8: [(f64, f64); 4] = [(0.1834346424956498, 0.362683783378362), (0.525532409916329, 0.3137066458778873), (0.7966664774136267, 0.2223810344533745), (0.9602898564975363, 0.1012285362903763)];

/// [`ColumnLaw`]'s inversion table: decades of σ from 1 Pa, and points per decade.
const TABLE_DECADES: usize = 9;
const TABLE_PER_DECADE: usize = 16;

#[derive(Clone, Debug, PartialEq)]
pub struct ColumnLaw {
    layers: Arc<[Layer]>,
    /// The envelope term, with its σ_y and the stress at which it reaches ice.
    envelope: Option<(Envelope, f64, f64)>,
    /// The envelope's depth over its own D (decision 0028, two layers: a top
    /// layer whose depth varies by location): 1 as built.
    scale: f64,
    /// [`ColumnLaw::linear_hardness`], kept: the pressure asks it per call.
    linear: Option<f64>,
    /// Every layer is linear (infinite capacity): the layers' sinkage is
    /// Σ σ/Hᵢ, worked out at each lookup rather than kept in the table, so
    /// that the table is the envelope's alone (decision 0030).
    lin_layers: bool,
    /// A nonlinear law's layers' and (unscaled) envelope's sinkage and σ,
    /// (δ_l, δ_e, σ), at σ = 10^(k/16) Pa, 1 Pa to 1 GPa; δ(σ) = δ_l +
    /// scale·δ_e. Each inversion starts inside its bracket, so Newton takes
    /// a few steps where a cold start took tens (numerical only: the same
    /// root). Shared by every scale of the law, and where its layers are
    /// all linear (δ_l kept as 0) by every such set of layers
    /// ([`Self::with_layers`]).
    table: Arc<[(f64, f64, f64)]>,
}

impl ColumnLaw {
    pub fn new(layers: Vec<Layer>) -> Self {
        Self::build(layers, None)
    }
    /// Layers in series with loose snow compacting to an envelope.
    pub fn with_envelope(layers: Vec<Layer>, envelope: Envelope) -> Self {
        let e = envelope;
        assert!(e.depth > 0.0 && e.density > 0.0 && e.density < RHO_ICE && e.sigma_ref > 0.0 && e.rate > 0.0);
        Self::build(layers, Some(e))
    }
    fn build(layers: Vec<Layer>, envelope: Option<Envelope>) -> Self {
        assert!(!layers.is_empty(), "a snowpack needs at least one layer");
        assert!(layers.iter().any(|l| l.capacity.is_infinite()), "the bottom of the column must stay finite-stiff (one layer with infinite capacity)");
        assert!(layers.iter().all(|l| l.hardness > 0.0 && l.capacity > 0.0));
        let envelope = envelope.map(|e| {
            let onset = e.onset();
            (e, onset, e.full(onset))
        });
        let lin_layers = layers.iter().all(|l| l.capacity.is_infinite());
        let mut law = Self { layers: layers.into(), envelope, scale: 1.0, linear: None, lin_layers, table: Arc::new([]) };
        law.linear = (law.envelope.is_none() && lin_layers).then(|| law.max_slope());
        if law.linear.is_none() {
            law.table = (0..=TABLE_DECADES * TABLE_PER_DECADE).map(|k| det::exp(k as f64 * (std::f64::consts::LN_10 / TABLE_PER_DECADE as f64))).map(|s| {
                let (dl, de) = law.parts(s);
                (if lin_layers { 0.0 } else { dl }, de, s)
            }).collect();
        }
        law
    }
    /// The same envelope over other layers that never saturate (decision
    /// 0030: a top over a base whose hardness changed). A law whose layers
    /// are all linear keeps only the envelope in its table, so the table is
    /// shared: the law is the one built over `layers`, bit for bit, without
    /// its 145 exp and ln.
    pub fn with_layers(&self, layers: Vec<Layer>) -> Self {
        assert!(self.envelope.is_some() && self.lin_layers, "only an envelope over linear layers takes new layers");
        assert!(!layers.is_empty() && layers.iter().all(|l| l.capacity.is_infinite() && l.hardness > 0.0), "linear layers only");
        Self { layers: layers.into(), ..self.clone() }
    }
    /// The linear layers' sinkage at σ, Σ σ/Hᵢ in order (as [`Self::parts`]).
    #[inline]
    fn lin_sinkage(&self, sigma: f64) -> f64 {
        let mut d = 0.0;
        for l in self.layers.iter() {
            d += sigma / l.hardness;
        }
        d
    }
    /// The same law with its envelope `scale` times as deep (decision
    /// 0028, two layers). Scale 1 is the law as built, bit for bit.
    pub fn scaled(&self, scale: f64) -> Self {
        assert!(scale >= 0.0 && self.envelope.is_some(), "only an envelope scales");
        Self { scale, ..self.clone() }
    }
    pub fn scale(&self) -> f64 {
        self.scale
    }
    /// The envelope's thickness left over a column compacted at virgin
    /// stress σ past its onset: D·ρ₀/ρ_f(σ), D the scaled depth (0 without
    /// an envelope).
    pub fn remaining(&self, sigma: f64) -> f64 {
        self.envelope.map_or(0.0, |(e, onset, full)| {
            let s = sigma.clamp(0.0, full);
            self.scale * (e.depth * e.density / (e.density + det::ln(1.0 + s / onset) / e.rate))
        })
    }
    /// Table entry k's sinkage at this scale.
    #[inline]
    fn td(&self, k: usize) -> (f64, f64) {
        let (dl, de, s) = self.table[k];
        let dl = if self.lin_layers { self.lin_sinkage(s) } else { dl };
        (dl + self.scale * de, s)
    }
    /// The first table entry k at which `pred` (of δ and σ) fails, as
    /// `partition_point` (the predicate holds on a prefix).
    #[inline]
    fn tpart(&self, pred: impl Fn(f64, f64) -> bool) -> usize {
        self.table.partition_point(|&(dl, de, s)| pred((if self.lin_layers { self.lin_sinkage(s) } else { dl }) + self.scale * de, s))
    }
    /// The layers' sinkage and the unscaled envelope's at virgin stress σ.
    fn parts(&self, sigma: f64) -> (f64, f64) {
        let mut d = 0.0;
        for l in self.layers.iter() {
            if l.capacity.is_infinite() {
                d += sigma / l.hardness;
            } else {
                let e = det::exp(-sigma / (l.hardness * l.capacity));
                d += l.capacity * (1.0 - e);
            }
        }
        let de = self.envelope.map_or(0.0, |(e, onset, full)| {
            let s = sigma.clamp(0.0, full);
            let rho = e.density + det::ln(1.0 + s / onset) / e.rate;
            e.depth * (1.0 - e.density / rho)
        });
        (d, de)
    }

    pub fn layers(&self) -> &[Layer] {
        &self.layers
    }
    pub fn envelope(&self) -> Option<Envelope> {
        self.envelope.map(|e| e.0)
    }

    /// Sinkage under virgin stress σ ≥ 0, and dδ/dσ.
    pub fn sinkage(&self, sigma: f64) -> (f64, f64) {
        let mut d = 0.0;
        let mut dd = 0.0;
        for l in self.layers.iter() {
            if l.capacity.is_infinite() {
                d += sigma / l.hardness;
                dd += 1.0 / l.hardness;
            } else {
                let e = det::exp(-sigma / (l.hardness * l.capacity));
                d += l.capacity * (1.0 - e);
                dd += e / l.hardness;
            }
        }
        if let Some((e, onset, full)) = self.envelope {
            // ρ_f = ρ₀ + ln(σ/σ_y)/k; dδ/dσ = D·ρ₀/(ρ_f²·k·σ).
            let s = sigma.clamp(0.0, full);
            let rho = e.density + det::ln(1.0 + s / onset) / e.rate;
            d += self.scale * (e.depth * (1.0 - e.density / rho));
            if sigma < full {
                dd += self.scale * (e.depth * e.density / (rho * rho * e.rate * (onset + s)));
            }
        }
        (d, dd)
    }

    /// Small-sinkage stiffness of the whole column: 1 / Σ(1/Hᵢ), with the
    /// envelope's D/(k·ρ₀·σ_y) in series.
    pub fn initial_hardness(&self) -> f64 {
        let env = self.envelope.map_or(0.0, |(e, onset, _)| self.scale * (e.depth / (e.rate * e.density * onset)));
        1.0 / (self.layers.iter().map(|l| 1.0 / l.hardness).sum::<f64>() + env)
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
        self.crossing_state(ke, dp).0
    }
    /// [`Self::crossing`] with the virgin stress there and the law's slope:
    /// (δ*, σ* = p_col(δ*), dδ/dσ at σ*). The solve is in σ, so σ* and the
    /// slope come with δ*.
    pub fn crossing_state(&self, ke: f64, dp: f64) -> (f64, f64, f64) {
        if dp <= 0.0 {
            return (0.0, 0.0, self.sinkage(0.0).1);
        }
        if let Some(h) = self.linear_hardness() {
            let d = ke * dp / (ke - h);
            return (d, h * d, 1.0 / h);
        }
        // From the table's last σ below the root (h is increasing, so the
        // start stays below it and Newton still rises monotonically).
        let k = self.tpart(|d, s| ke * d - s - ke * dp < 0.0);
        let mut s = if k == 0 { 0.0 } else { self.table[k - 1].2 };
        for _ in 0..100 {
            let (d, dd) = self.sinkage(s);
            let next = s - (ke * d - s - ke * dp) / (ke * dd - 1.0);
            // Monotone from below: stop when the rise reaches round-off.
            if next <= s * (1.0 + 4.0 * f64::EPSILON) {
                return (d, s, dd);
            }
            s = next;
        }
        let (d, dd) = self.sinkage(s);
        (d, s, dd)
    }

    /// Virgin pressure at sinkage δ, from a stress `s0` near it (a column's
    /// crossing σ*), with dδ/dσ there: (p_col(δ), dδ/dσ). The same root as
    /// [`Self::pressure_f64`]. δ(σ) is concave, so Newton from below the
    /// root rises monotonically to it; a start above it lands below in one
    /// step. The table's bracket replaces `s0` when it is closer.
    pub fn pressure_from(&self, delta: f64, s0: f64) -> (f64, f64) {
        if delta <= 0.0 {
            return (0.0, self.sinkage(0.0).1);
        }
        if let Some(h) = self.linear_hardness() {
            return (h * delta, 1.0 / h);
        }
        let mut s = s0.max(0.0);
        let (d, dd) = self.sinkage(s);
        if d > delta {
            s = (s - (d - delta) / dd).max(0.0);
        }
        let k = self.tpart(|d, _| d < delta);
        if k > 0 {
            s = s.max(self.table[k - 1].2);
        }
        for _ in 0..100 {
            let (d, dd) = self.sinkage(s);
            let next = s - (d - delta) / dd;
            if next <= s * (1.0 + 4.0 * f64::EPSILON) {
                return (s, dd);
            }
            s = next;
        }
        (s, self.sinkage(s).1)
    }

    /// The stress σ with δ(σ) − c·σ = `target`, from a stress `s0` at or
    /// below the root, and dδ/dσ there (decision 0022's crush branch; c
    /// below every slope dδ/dσ, so the left side is concave and increasing
    /// and Newton rises monotonically).
    pub fn pressure_shifted(&self, target: f64, c: f64, s0: f64) -> (f64, f64) {
        if let Some(h) = self.linear_hardness() {
            return (target / (1.0 / h - c), 1.0 / h);
        }
        let mut s = s0.max(0.0);
        let k = self.tpart(|d, sg| d - c * sg < target);
        if k > 0 {
            s = s.max(self.table[k - 1].2);
        }
        for _ in 0..100 {
            let (d, dd) = self.sinkage(s);
            let next = s - (d - c * s - target) / (dd - c);
            if next <= s * (1.0 + 4.0 * f64::EPSILON) {
                return (s, dd);
            }
            s = next;
        }
        (s, self.sinkage(s).1)
    }

    /// ∫₀^σ δ(σ') dσ'.
    fn complementary(&self, sigma: f64) -> f64 {
        let mut c = 0.0;
        for l in self.layers.iter() {
            if l.capacity.is_infinite() {
                c += 0.5 * sigma * sigma / l.hardness;
            } else {
                let hd = l.hardness * l.capacity;
                c += l.capacity * (sigma - hd * (1.0 - det::exp(-sigma / hd)));
            }
        }
        if let Some((e, onset, full)) = self.envelope {
            // In t = ln(1 + σ/σ_y): ∫ D·(1 − ρ₀/ρ_f) dσ = D·σ_y·∫ e^t·t/(a + t) dt,
            // a = k·ρ₀. The integrand is positive (no cancellation); its pole
            // at t = −a sits at least three panel half-widths away, so 8-point
            // Gauss–Legendre on panels of width min(1, a) is exact to round-off.
            let s = sigma.clamp(0.0, full);
            let t1 = det::ln(1.0 + s / onset);
            let a = e.rate * e.density;
            let n = (t1 / a.min(1.0)).ceil().max(1.0);
            let h = t1 / n;
            let mut sum = 0.0;
            for k in 0..n as usize {
                let m = (k as f64 + 0.5) * h;
                for &(x, w) in &GL8 {
                    for t in [m - 0.5 * h * x, m + 0.5 * h * x] {
                        sum += w * det::exp(t) * t / (a + t);
                    }
                }
            }
            c += self.scale * (e.depth * onset * 0.5 * h * sum);
            // Past ice the strain stays at 1 − ρ₀/ρ_ice.
            if sigma > full {
                c += self.scale * (e.depth * (1.0 - e.density / RHO_ICE) * (sigma - full));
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
        let k = self.tpart(|d, _| d < delta);
        let (mut lo, mut hi) = if k > 0 && k < self.table.len() {
            (self.table[k - 1].2, self.table[k].2)
        } else {
            (0.0, delta * self.layers.iter().map(|l| l.hardness).fold(0.0, f64::max).max(1.0))
        };
        if k == self.table.len() && k > 0 {
            lo = self.table[k - 1].2;
            hi = hi.max(lo * 2.0);
        }
        // Grow `hi` until it brackets (saturating layers can need more).
        while self.sinkage(hi).0 < delta {
            lo = hi;
            hi *= 4.0;
        }
        let mut s = if k > 0 && k < self.table.len() {
            // Linear in δ across the bracket.
            let ((d0, s0), (d1, s1)) = (self.td(k - 1), self.td(k));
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

    /// A top whose depth varies (0028, two layers): scale 1 is the law as built
    /// bit for bit; a scaled law is the law built at the scaled depth (to
    /// round-off), its table shared.
    #[test]
    fn scaled_envelope_is_the_law_at_that_depth() {
        let env = |d: f64| Envelope { depth: d, density: 100.0, sigma_ref: 0.05e6, rate: 0.0154, rho_ref: 500.0 };
        let base = vec![Layer { hardness: 90.0e9, capacity: f64::INFINITY }];
        let built = ColumnLaw::with_envelope(base.clone(), env(0.10));
        let one = built.scaled(1.0);
        let ke = 9.0e11;
        for &d in &[1e-5, 1e-3, 0.02, 0.05, 0.0905] {
            assert_eq!(one.pressure_f64(d).to_bits(), built.pressure_f64(d).to_bits());
            assert_eq!(one.crossing_state(ke, d).1.to_bits(), built.crossing_state(ke, d).1.to_bits());
        }
        for &(depth, scale) in &[(0.03, 0.3), (0.005, 0.05), (0.2, 2.0)] {
            let s = built.scaled(scale);
            let own = ColumnLaw::with_envelope(base.clone(), env(depth));
            for &sg in &[10.0, 1e3, 1e5, 1e7] {
                let (a, b) = (s.sinkage(sg), own.sinkage(sg));
                assert!((a.0 - b.0).abs() <= 1e-12 * b.0.max(1e-9) && (a.1 - b.1).abs() <= 1e-12 * b.1, "sinkage at σ {sg}, D {depth}");
                assert!((s.remaining(sg) - own.remaining(sg)).abs() < 1e-15);
            }
            for &d in &[1e-4, 0.5 * depth, 0.9 * depth] {
                let (p, q) = (s.pressure_f64(d), own.pressure_f64(d));
                assert!((p - q).abs() <= 1e-9 * q, "pressure at δ {d}, D {depth}: {p} vs {q}");
                let (c, o) = (s.crossing_state(ke, d), own.crossing_state(ke, d));
                assert!((c.0 - o.0).abs() <= 1e-9 * o.0, "crossing at δp {d}");
            }
        }
        // The top's thickness left: D·ρ₀/ρ_f, from D to D·ρ₀/ρ_ice.
        let s = built.scaled(0.1);
        assert!((s.remaining(0.0) - 0.01).abs() < 1e-15);
        assert!((s.remaining(1e12) - 0.01 * 100.0 / RHO_ICE).abs() < 1e-15);
        // Scale 0: the base alone.
        let z = built.scaled(0.0);
        assert!((z.pressure_f64(1e-6) - 90.0e9 * 1e-6).abs() < 1e-3);
    }

    /// An envelope over linear layers keeps only the envelope in its table
    /// (0030): over other linear layers it is the law built over them, bit
    /// for bit, its table shared.
    #[test]
    fn new_layers_share_the_envelope_table() {
        let env = Envelope { depth: 0.10, density: 150.0, sigma_ref: 0.05e6, rate: 0.0154, rho_ref: 500.0 };
        let a = ColumnLaw::with_envelope(vec![Layer { hardness: 0.67e9, capacity: f64::INFINITY }], env);
        for h in [0.04e9, 2.0e9, 90.0e9] {
            let lay = vec![Layer { hardness: h, capacity: f64::INFINITY }];
            let own = ColumnLaw::with_envelope(lay.clone(), env);
            let moved = a.with_layers(lay);
            assert_eq!(moved, own);
            assert!(Arc::ptr_eq(&moved.table, &a.table));
            for &d in &[1e-6, 1e-4, 0.01, 0.05] {
                assert_eq!(moved.scaled(0.3).pressure_f64(d).to_bits(), own.scaled(0.3).pressure_f64(d).to_bits());
                assert_eq!(moved.crossing_state(10.0 * h, d).1.to_bits(), own.crossing_state(10.0 * h, d).1.to_bits());
            }
        }
    }
}
