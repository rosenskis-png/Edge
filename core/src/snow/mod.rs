//! Snow: the undisturbed surface ([`Terrain`]), the material ([`Snowpack`])
//! and everything the snow remembers ([`Memory`]).
//!
//! Material law, per column of snow under a point of the ski (vertical
//! column model; see docs/decisions/0002-snow-contact.md):
//!
//! - δ is the sinkage below the undisturbed surface z₀ (m), δ_p the
//!   plastic sinkage already left there.
//! - Virgin loading (crush front, docs/decisions/0006 P6 "L5"): elastic up
//!   to the crush onset σ_b, i.e. p_v = k_e·δ for δ ≤ δ_e = σ_b/k_e; beyond
//!   it the bonds break and a crush front advances at σ_b plus the
//!   post-crush hardening of the column law ([`ColumnLaw`]):
//!   p_v(δ) = σ_b + p_col(δ − δ_e). With σ_b = 0 this is the plain column
//!   law. Sources: Abele & Gow 1976, Federolf 2005/2006, Fukue 1977,
//!   Tada & Hirano 2002 (0006).
//! - Unloading and reloading below the previous maximum are elastic with
//!   stiffness k_e: p = k_e (δ − δ_p) for δ ≥ δ_p, zero above.
//! - Together p(δ, δ_p) = max(0, min(k_e (δ − δ_p), p_v(δ))), and after a
//!   load the plastic sinkage becomes max(δ_p, δ − p_v(δ)/k_e). That
//!   update is a max, so the order in which contacts write it does not
//!   matter. It requires k_e > sup p_col', asserted in [`Snowpack::new`].

pub mod column;
pub mod columns;
pub mod crust;
pub mod flow;
pub mod memory;
pub mod terrain;

pub use column::{ColumnLaw, Layer};
pub use columns::{COLUMN_CELL, Columns};
pub use crust::{Beam, Crust, Plate, PlateSolve};
pub use flow::{Edge, Edges, FlowLayer, StepReport};
pub use memory::{Breakpoint, GridLine, Memory, Part};
pub use terrain::{Terrain, Wave};

use crate::math::Real;

/// Snow material: compaction, elastic rebound and friction.
#[derive(Clone, Debug, PartialEq)]
pub struct Snowpack {
    pub name: &'static str,
    /// Post-crush hardening (the whole virgin law when `onset` = 0).
    pub column: ColumnLaw,
    /// Crush onset σ_b (Pa): stress at which the bonds of fresh snow break
    /// and a crush front starts (0006 P6).
    pub onset: f64,
    /// Elastic unload/reload stiffness k_e (Pa/m). Provisional
    /// (docs/constants.md).
    pub ke: f64,
    /// Ski base–snow friction coefficients. μ_k from measured ranges; μ_s
    /// provisional (docs/constants.md).
    pub mu_static: f64,
    pub mu_kinetic: f64,
    /// Pre-sliding (bristle) displacement scale z_ref (m): friction
    /// stiffness is k = N / z_ref, so breakaway takes μ_s·z_ref of tangential
    /// displacement. Provisional.
    pub z_ref: f64,
    /// Crushing friction μ_c: horizontal resistance to across-edge travel
    /// per unit vertical load on snow being crushed, on top of the face's
    /// normal and friction forces. Tada (2014) and Tada & Kobayashi (2005):
    /// F_c/F_V = tan α + 0.19 in both snows tested, the same at attack
    /// angles 15–90° where face sliding is mostly along the edge, so it is
    /// not face friction (docs/decisions/0003, 2026-12-07 (d)).
    pub mu_crush: f64,
}

impl Snowpack {
    pub fn new(name: &'static str, column: ColumnLaw, ke: f64, mu_static: f64, mu_kinetic: f64, z_ref: f64) -> Self {
        assert!(ke > column.max_slope(), "elastic reload stiffness must exceed the virgin stiffness (k_e > sup p_col')");
        assert!(mu_static >= mu_kinetic && mu_kinetic >= 0.0 && z_ref > 0.0);
        Self { name, column, onset: 0.0, ke, mu_static, mu_kinetic, z_ref, mu_crush: MU_CRUSH }
    }

    /// Crush-front snow (0006 P6, L5): elastic k_e up to the onset σ_b,
    /// then σ_b plus linear hardening h (Pa/m).
    pub fn crush(name: &'static str, onset: f64, hardening: f64, ke: f64) -> Self {
        assert!(onset >= 0.0);
        let column = ColumnLaw::new(vec![Layer { hardness: hardening, capacity: f64::INFINITY }]);
        Self { onset, ..Self::new(name, column, ke, MU_STATIC, MU_KINETIC, Z_REF) }
    }

    /// Federolf (2005, Table 4; 2006) piste states from inclined-plate
    /// tests on Davos pistes (≈ 250 tests): mean pressure A·D + B. Read under
    /// L5 with columns along the plate's motion (p̄ = σ_b + h·d/2):
    /// σ_b = B, h = 2A (θ ≤ 40°). The column's reload stiffness is the
    /// near-surface one, [`KE_SURFACE`]. Federolf's plate unloading
    /// C = 0.15–1.15 GPa/m is mostly bulk compliance over a ≈ 0.1 m plate
    /// (≈ E/a), which under a ski is a smooth settlement of tens of µm
    /// and is not modelled (docs/decisions/0003, 2026-12-07).
    pub fn federolf_soft() -> Self {
        Self::crush("Soft piste (Federolf)", 0.0, 0.01e9, KE_SURFACE)
    }
    pub fn federolf_average() -> Self {
        Self::crush("Average piste (Federolf)", 0.2e6, 0.05e9, KE_SURFACE)
    }
    pub fn federolf_hard() -> Self {
        Self::crush("Hard piste (Federolf)", 0.4e6, 0.08e9, KE_SURFACE)
    }
    /// The same states with Federolf's plate unloading C as k_e: the
    /// plate-scale reading, kept for the machining comparison.
    pub fn federolf_plate(state: usize) -> Self {
        let (b, h, c) = [(0.0, 0.01e9, 0.15e9), (0.2e6, 0.05e9, 0.50e9), (0.4e6, 0.08e9, 1.15e9)][state];
        Self::crush("Federolf, plate-scale k_e = C", b, h, c)
    }

    /// Elastic limit δ_e = σ_b / k_e.
    pub fn elastic_limit(&self) -> f64 {
        self.onset / self.ke
    }

    /// Virgin pressure p_v(δ) (f64).
    pub fn virgin_f64(&self, delta: f64) -> f64 {
        let de = self.elastic_limit();
        if delta <= 0.0 {
            0.0
        } else if delta <= de {
            self.ke * delta
        } else {
            self.onset + self.column.pressure_f64(delta - de)
        }
    }
    /// Virgin pressure over any [`Real`].
    pub fn virgin<T: Real>(&self, delta: T) -> T {
        let de = self.elastic_limit();
        let v = delta.val();
        if v <= 0.0 {
            T::zero()
        } else if v <= de {
            delta * self.ke
        } else {
            self.column.pressure(delta - de) + self.onset
        }
    }
    /// Virgin work Ψ_v(δ) = ∫₀^δ p_v (f64).
    fn virgin_energy_f64(&self, delta: f64) -> f64 {
        let de = self.elastic_limit();
        if delta <= 0.0 {
            0.0
        } else if delta <= de {
            0.5 * self.ke * delta * delta
        } else {
            0.5 * self.onset * de + self.onset * (delta - de) + self.column.energy_f64(delta - de)
        }
    }
    fn virgin_energy<T: Real>(&self, delta: T) -> T {
        let de = self.elastic_limit();
        let v = delta.val();
        if v <= 0.0 {
            T::zero()
        } else if v <= de {
            delta.sq() * (0.5 * self.ke)
        } else {
            self.column.energy(delta - de) + (delta - de) * self.onset + 0.5 * self.onset * de
        }
    }

    /// Single-layer snow following Mössner et al. (2013)'s p = H_V·δ, with the
    /// provisional elastic and friction constants.
    pub fn mossner(name: &'static str, hv: f64) -> Self {
        let column = ColumnLaw::new(vec![Layer { hardness: hv, capacity: f64::INFINITY }]);
        Self::new(name, column, KE_FACTOR * hv, MU_STATIC, MU_KINETIC, Z_REF)
    }

    /// Prepared piste across the range Mössner et al. (2013) measured with
    /// the same instrument, H_V = 0.04 … 90 N/mm³ (points chosen in it; see
    /// docs/constants.md).
    pub fn soft_piste() -> Self {
        Self::mossner("Soft piste", 0.2e9)
    }
    pub fn groomed() -> Self {
        Self::mossner("Groomed", 1.0e9)
    }
    pub fn hard_piste() -> Self {
        Self::mossner("Hard piste", 10.0e9)
    }
    pub fn glacier() -> Self {
        Self::mossner("Late-summer glacier", 90.0e9)
    }

    /// Pressure at sinkage δ over plastic sinkage δ_p.
    pub fn pressure<T: Real>(&self, delta: T, dp: T) -> T {
        if delta.val() <= dp.val() {
            return T::zero();
        }
        let el = (delta - dp) * self.ke;
        let vir = self.virgin(delta);
        el.min_r(vir)
    }

    /// δ* over any [`Real`]: dδ*/dδ_p = k_e / (k_e − p_col'(δ* − δ_e)).
    pub fn crossing_r<T: Real>(&self, dp: T) -> T {
        let v = dp.val();
        let de = self.elastic_limit();
        if v <= 0.0 {
            return dp * (self.ke / (self.ke - self.column.initial_hardness())) + de;
        }
        let ds = self.crossing(v);
        let slope = self.column.pressure(crate::math::Dual::<1>::var(ds - de, 0)).d[0];
        (dp - v) * (self.ke / (self.ke - slope)) + ds
    }

    /// Sinkage δ* > δ_p where the reload line meets the virgin curve. Past
    /// the elastic limit, with u = δ − δ_e and σ_b = k_e·δ_e, the condition
    /// k_e(δ − δ_p) = σ_b + p_col(u) is k_e(u − δ_p) = p_col(u): the plain
    /// column crossing, shifted by δ_e.
    pub fn crossing(&self, dp: f64) -> f64 {
        self.elastic_limit() + self.column.crossing(self.ke, dp)
    }

    /// Stored-plus-dissipated work per unit area to push a column from δ_p
    /// to δ along the current load path, ψ(δ, δ_p) = ∫_{δ_p}^{δ} p dδ'.
    /// ∂ψ/∂δ = p. The crossing δ* may be held constant under
    /// differentiation: ∂ψ/∂δ* = k_e(δ*−δ_p) − p_col(δ*) = 0.
    pub fn energy<T: Real>(&self, delta: T, dp: T) -> T {
        if delta.val() <= dp.val() {
            return T::zero();
        }
        let ds = self.crossing(dp.val());
        if delta.val() <= ds {
            (delta - dp).sq() * (0.5 * self.ke)
        } else {
            (dp - ds).sq() * (0.5 * self.ke) + self.virgin_energy(delta) - self.virgin_energy_f64(ds)
        }
    }

    /// ∂ψ/∂δ_p = −k_e·(min(δ, δ*) − δ_p) for δ > δ_p, else 0 (with
    /// δ*(δ_p) differentiated exactly, for the Jacobian).
    pub fn energy_dp<T: Real>(&self, delta: T, dp: T) -> T {
        if delta.val() <= dp.val() {
            return T::zero();
        }
        let ds = self.crossing_r(dp);
        -(delta.min_r(ds) - dp) * self.ke
    }

    /// Plastic sinkage left after loading to δ: δ − p_v(δ)/k_e (a lower
    /// bound; memory keeps the max). Zero inside the elastic limit.
    pub fn plastic_after(&self, delta: f64) -> f64 {
        if delta <= 0.0 {
            return 0.0;
        }
        (delta - self.virgin_f64(delta) / self.ke).max(0.0)
    }

    /// [`Snowpack::plastic_after`] continued below the crush onset δ_e
    /// along its tangent there (negative), and its slope dδ_p/dδ: the
    /// memory finds where an imprint starts crushing by where this crosses
    /// the old δ_p (decision 0009).
    pub fn plastic_raw(&self, delta: f64) -> (f64, f64) {
        let de = self.elastic_limit();
        if delta > de {
            let dp = self.column.pressure(crate::math::Dual::<1>::var(delta - de, 0)).d[0];
            (self.plastic_after(delta), 1.0 - dp / self.ke)
        } else {
            let slope = 1.0 - self.column.initial_hardness() / self.ke;
            ((delta - de) * slope, slope)
        }
    }
}

/// Provisional constants (docs/constants.md): no source yet.
pub const KE_FACTOR: f64 = 10.0;
/// Near-surface reload stiffness per unit area (Pa/m): Theile et al. 2009,
/// hard sintered snow ρ ≈ 500 under a UHMWPE sheet on a 5 mm sample, so
/// bulk compliance is excluded (0.5 µm of 22 µm). Recoverable ≈ 20 µm at
/// 150 kPa (secant 7.5·10⁹) and Kelvin fit ≈ 1.3·10¹⁰ per area; 1·10¹⁰
/// between them. That recovery is delayed (τ ≈ 21 ms), so under a passing
/// edge (≪ τ) the snow is stiffer still; at δ_e = σ_b/k_e ≈ 20 µm the
/// difference no longer shows in the sideways hold (`machining crush`).
/// One snow measured: how it varies with state is unsourced.
pub const KE_SURFACE: f64 = 1.0e10;
pub const MU_STATIC: f64 = 0.12;
pub const MU_KINETIC: f64 = 0.04;
pub const Z_REF: f64 = 0.2e-3;
/// Crushing friction μ_c (Tada 2014; see [`Snowpack::mu_crush`]): the
/// measured excess 0.19 less the face friction μ_k already in the model.
pub const MU_CRUSH: f64 = 0.15;
/// Memory grid cell (m).
pub const MEMORY_CELL: f64 = 0.002;

/// All the snow in the world.
#[derive(Clone, Debug)]
pub struct Snow {
    pub terrain: Terrain,
    pub pack: Snowpack,
    pub memory: Memory,
    /// Short-term plastic memory as columns (decision 0010).
    pub columns: Columns,
}

impl Snow {
    /// No snow: contact is disabled.
    pub fn none() -> Self {
        Self { terrain: Terrain::None, pack: Snowpack::groomed(), memory: Memory::new(MEMORY_CELL), columns: Columns::new(COLUMN_CELL) }
    }
    pub fn new(terrain: Terrain, pack: Snowpack) -> Self {
        Self { terrain, pack, memory: Memory::new(MEMORY_CELL), columns: Columns::new(COLUMN_CELL) }
    }
    /// Current surface height: undisturbed surface minus plastic sinkage.
    pub fn surface(&self, x: f64, y: f64) -> f64 {
        self.terrain.height(x, y) - self.memory.at(x, y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    #[test]
    fn load_path_and_energy() {
        let col = ColumnLaw::new(vec![Layer { hardness: 4.0e7, capacity: 0.03 }, Layer { hardness: 1.0e9, capacity: f64::INFINITY }]);
        let sp = Snowpack::new("test", col, 1.0e10, 0.12, 0.04, 2e-4);
        // Virgin: on the column curve.
        assert_eq!(sp.pressure(0.01, 0.0), sp.column.pressure_f64(0.01));
        // Load to 2 cm, unload: plastic sinkage, then elastic reload meets
        // the virgin curve exactly at the previous maximum.
        let dmax = 0.02;
        let dp = sp.plastic_after(dmax);
        assert!(dp > 0.0 && dp < dmax);
        assert!((sp.crossing(dp) - dmax).abs() < 1e-12);
        assert_eq!(sp.pressure(dp * 0.999, dp), 0.0);
        let mid = 0.5 * (dp + dmax);
        assert!((sp.pressure(mid, dp) - sp.ke * (mid - dp)).abs() < 1e-6);
        assert!((sp.pressure(0.025, dp) - sp.column.pressure_f64(0.025)).abs() < 1e-6);
        // ∂ψ/∂δ = p and ∂ψ/∂δ_p on all three branches.
        for &d in &[mid, 0.025] {
            let e = sp.energy(Dual::<2>::var(d, 0), Dual::<2>::var(dp, 1));
            let h = 1e-9;
            let fd_d = (sp.energy(d + h, dp) - sp.energy(d - h, dp)) / (2.0 * h);
            let fd_p = (sp.energy(d, dp + h) - sp.energy(d, dp - h)) / (2.0 * h);
            assert!((e.d[0] - sp.pressure(d, dp)).abs() < 1e-6 * sp.pressure(d, dp));
            assert!((e.d[0] - fd_d).abs() < 1e-4 * fd_d.abs(), "dψ/dδ at {d}");
            assert!((e.d[1] - fd_p).abs() < 1e-4 * fd_p.abs(), "dψ/dδp at {d}: {} vs {fd_p}", e.d[1]);
            assert!((sp.energy_dp(d, dp) - fd_p).abs() < 1e-4 * fd_p.abs());
            // ∂²ψ/∂δ_p² by AD of energy_dp against finite differences.
            let ad = sp.energy_dp(Dual::<1>::cst(d), Dual::<1>::var(dp, 0)).d[0];
            let fd2 = (sp.energy_dp(d, dp + h) - sp.energy_dp(d, dp - h)) / (2.0 * h);
            assert!((ad - fd2).abs() < 1e-4 * fd2.abs(), "d²ψ/dδp² at {d}: {ad} vs {fd2}");
        }
    }

    #[test]
    fn crush_front_load_path_and_energy() {
        let sp = Snowpack::federolf_plate(1);
        let de = sp.elastic_limit();
        assert!((de - 0.4e-3).abs() < 1e-12);
        // Inside the elastic limit nothing is left behind.
        assert_eq!(sp.plastic_after(0.5 * de), 0.0);
        assert!((sp.pressure(0.5 * de, 0.0) - sp.ke * 0.5 * de).abs() < 1e-6);
        // Past it: plateau plus hardening; crush work ≈ σ_b per volume.
        let d = 5e-3;
        assert!((sp.pressure(d, 0.0) - (sp.onset + 0.05e9 * (d - de))).abs() < 1e-3);
        let w = sp.energy(d, 0.0);
        assert!((w - (0.5 * sp.onset * de + sp.onset * (d - de) + 0.5 * 0.05e9 * (d - de) * (d - de))).abs() < 1e-6);
        // Unload from d, reload meets the virgin curve at d.
        let dp = sp.plastic_after(d);
        assert!(dp > 0.0 && dp < d);
        assert!((sp.crossing(dp) - d).abs() < 1e-12);
        assert!((sp.crossing(0.0) - de).abs() < 1e-15);
        // Derivatives on the elastic and virgin branches.
        for &x in &[0.5 * (dp + d), 6e-3] {
            let e = sp.energy(Dual::<2>::var(x, 0), Dual::<2>::var(dp, 1));
            let h = 1e-9;
            let fd_d = (sp.energy(x + h, dp) - sp.energy(x - h, dp)) / (2.0 * h);
            let fd_p = (sp.energy(x, dp + h) - sp.energy(x, dp - h)) / (2.0 * h);
            assert!((e.d[0] - sp.pressure(x, dp)).abs() < 1e-6 * sp.pressure(x, dp));
            assert!((e.d[0] - fd_d).abs() < 1e-4 * fd_d.abs(), "dψ/dδ at {x}");
            assert!((e.d[1] - fd_p).abs() < 1e-4 * fd_p.abs(), "dψ/dδp at {x}: {} vs {fd_p}", e.d[1]);
            let ad = sp.energy_dp(Dual::<1>::cst(x), Dual::<1>::var(dp, 0)).d[0];
            let fd2 = (sp.energy_dp(x, dp + h) - sp.energy_dp(x, dp - h)) / (2.0 * h);
            assert!((ad - fd2).abs() < 1e-4 * fd2.abs().max(1.0), "d²ψ/dδp² at {x}: {ad} vs {fd2}");
        }
        // Virgin snow (δ_p = 0) across the elastic limit: dψ/dδ = p.
        for &x in &[0.5 * de, 2.0 * de] {
            let e = sp.energy(Dual::<1>::var(x, 0), Dual::<1>::cst(0.0));
            assert!((e.d[0] - sp.virgin_f64(x)).abs() < 1e-6 * sp.virgin_f64(x));
        }
    }
}
