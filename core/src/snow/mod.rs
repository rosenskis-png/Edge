//! Snow: the undisturbed surface ([`Terrain`]), the material ([`Snowpack`])
//! and everything the snow remembers ([`Memory`]).
//!
//! Material law, per column of snow under a point of the ski (vertical
//! column model; see docs/decisions/0002-snow-contact.md):
//!
//! - δ is the sinkage below the undisturbed surface z₀ (m), δ_p the
//!   plastic sinkage already left there.
//! - Virgin loading follows the column law p_col(δ) ([`ColumnLaw`]).
//! - Unloading and reloading below the previous maximum are elastic with
//!   stiffness k_e: p = k_e (δ − δ_p) for δ ≥ δ_p, zero above.
//! - Together p(δ, δ_p) = max(0, min(k_e (δ − δ_p), p_col(δ))), and after a
//!   load the plastic sinkage becomes max(δ_p, δ − p_col(δ)/k_e). That
//!   update is a max, so the order in which contacts write it does not
//!   matter. It requires k_e > sup p_col', asserted in [`Snowpack::new`].
//! - Snow sheared off sideways is removed (decision 0003): the column is
//!   then virgin snow whose undisturbed surface is z₀ − r. The law above
//!   applies with δ and δ_p measured from that surface ([`Memory`]).
//! - Sideways failure is not part of the column law. It is a separate
//!   elastoplastic shear element per contact station, with yield
//!   [`Snowpack::lateral_yield`] (core/src/ski/contact.rs).

pub mod column;
pub mod memory;
pub mod terrain;

pub use column::{ColumnLaw, Layer};
pub use memory::{Breakpoint, GridLine, Memory};
pub use terrain::{Terrain, Wave};

use crate::math::Real;

/// Snow material: compaction, elastic rebound and friction.
#[derive(Clone, Debug, PartialEq)]
pub struct Snowpack {
    pub name: &'static str,
    pub column: ColumnLaw,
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
    /// Lateral failure stress S_f = F_t/(L·e) (Pa): the sideways force per
    /// unit length of contact and unit depth at which the snow ahead of an
    /// advancing face shears off (Mössner et al. 2013; decision 0003). An
    /// independent input: it is not predicted by H_V.
    pub s_f: f64,
    /// Pre-failure stiffness of the shear element per unit length of
    /// contact (Pa), the snow's shear modulus. Provisional.
    pub g_shear: f64,
}

impl Snowpack {
    #[allow(clippy::too_many_arguments)]
    pub fn new(name: &'static str, column: ColumnLaw, ke: f64, mu_static: f64, mu_kinetic: f64, z_ref: f64, s_f: f64, g_shear: f64) -> Self {
        assert!(ke > column.max_slope(), "elastic reload stiffness must exceed the virgin stiffness (k_e > sup p_col')");
        assert!(mu_static >= mu_kinetic && mu_kinetic >= 0.0 && z_ref > 0.0);
        assert!(s_f > 0.0 && g_shear > 0.0);
        Self { name, column, ke, mu_static, mu_kinetic, z_ref, s_f, g_shear }
    }

    /// Single-layer snow following Mössner et al. (2013)'s p = H_V·δ, with
    /// lateral failure stress S_f and the provisional elastic, shear and
    /// friction constants.
    pub fn mossner(name: &'static str, hv: f64, s_f: f64) -> Self {
        let column = ColumnLaw::new(vec![Layer { hardness: hv, capacity: f64::INFINITY }]);
        Self::new(name, column, KE_FACTOR * hv, MU_STATIC, MU_KINETIC, Z_REF, s_f, G_SHEAR)
    }

    /// Prepared piste across the range Mössner et al. (2013) measured with
    /// the same instrument: H_V = 0.04 … 90 N/mm³ and S_f = 0.04 … 0.40
    /// N/mm². Points chosen in both ranges; H_V and S_f are uncorrelated in
    /// the data, so the pairing is a choice (docs/constants.md).
    pub fn soft_piste() -> Self {
        Self::mossner("Soft piste", 0.2e9, 0.06e6)
    }
    pub fn groomed() -> Self {
        Self::mossner("Groomed", 1.0e9, 0.12e6)
    }
    pub fn hard_piste() -> Self {
        Self::mossner("Hard piste", 10.0e9, 0.2e6)
    }
    pub fn glacier() -> Self {
        Self::mossner("Late-summer glacier", 90.0e9, 0.3e6)
    }

    /// Work per unit area dissipated by compacting a virgin column to depth
    /// e and releasing it: the cost of plowing sideways at depth e, per unit
    /// area swept.
    pub fn plow_work<T: Real>(&self, e: T) -> T {
        if e.val() <= 0.0 {
            return T::zero();
        }
        self.column.energy(e) - self.column.pressure(e).sq() * (0.5 / self.ke)
    }

    /// Yield of the shear element per unit length of contact at advancing
    /// depth e: the cheaper of shearing the snow off (S_f·e) and plowing it
    /// (compaction work per unit area swept). Returns the value and whether
    /// shear governs.
    pub fn lateral_yield<T: Real>(&self, e: T) -> (T, bool) {
        let shear = e * self.s_f;
        let plow = self.plow_work(e);
        if shear.val() <= plow.val() { (shear, true) } else { (plow, false) }
    }

    /// Pressure at sinkage δ over plastic sinkage δ_p.
    pub fn pressure<T: Real>(&self, delta: T, dp: T) -> T {
        if delta.val() <= dp.val() {
            return T::zero();
        }
        let el = (delta - dp) * self.ke;
        let vir = self.column.pressure(delta);
        el.min_r(vir)
    }

    /// δ* over any [`Real`]: dδ*/dδ_p = k_e / (k_e − p_col'(δ*)).
    pub fn crossing_r<T: Real>(&self, dp: T) -> T {
        let v = dp.val();
        if v <= 0.0 {
            return dp * (self.ke / (self.ke - self.column.initial_hardness()));
        }
        let ds = self.crossing(v);
        let slope = self.column.pressure(crate::math::Dual::<1>::var(ds, 0)).d[0];
        (dp - v) * (self.ke / (self.ke - slope)) + ds
    }

    /// Sinkage δ* > δ_p where the reload line meets the virgin curve.
    pub fn crossing(&self, dp: f64) -> f64 {
        self.column.crossing(self.ke, dp)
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
            (dp - ds).sq() * (0.5 * self.ke) + self.column.energy(delta) - self.column.energy_f64(ds)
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

    /// Plastic sinkage left after loading to δ: δ − p_col(δ)/k_e (a lower
    /// bound; memory keeps the max).
    pub fn plastic_after(&self, delta: f64) -> f64 {
        if delta <= 0.0 {
            return 0.0;
        }
        delta - self.column.pressure_f64(delta) / self.ke
    }
}

/// Provisional constants (docs/constants.md): no source yet.
pub const KE_FACTOR: f64 = 10.0;
pub const MU_STATIC: f64 = 0.12;
pub const MU_KINETIC: f64 = 0.04;
pub const Z_REF: f64 = 0.2e-3;
/// Pre-failure lateral stiffness of snow per unit contact length (Pa):
/// estimate of the shear modulus of dense snow (docs/constants.md).
pub const G_SHEAR: f64 = 1.0e8;
/// Memory grid cell (m).
pub const MEMORY_CELL: f64 = 0.002;

/// All the snow in the world.
#[derive(Clone, Debug)]
pub struct Snow {
    pub terrain: Terrain,
    pub pack: Snowpack,
    pub memory: Memory,
}

impl Snow {
    /// No snow: contact is disabled.
    pub fn none() -> Self {
        Self { terrain: Terrain::None, pack: Snowpack::groomed(), memory: Memory::new(MEMORY_CELL) }
    }
    pub fn new(terrain: Terrain, pack: Snowpack) -> Self {
        Self { terrain, pack, memory: Memory::new(MEMORY_CELL) }
    }
    /// No snow memory, with memory cells of size `cell`.
    pub fn with_cell(mut self, cell: f64) -> Self {
        self.memory = Memory::new(cell);
        self
    }
    /// Current surface height: undisturbed surface minus removed depth and
    /// compaction.
    pub fn surface(&self, x: f64, y: f64) -> f64 {
        self.terrain.height(x, y) - self.memory.removed_at(x, y) - self.memory.at(x, y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    #[test]
    fn load_path_and_energy() {
        let col = ColumnLaw::new(vec![Layer { hardness: 4.0e7, capacity: 0.03 }, Layer { hardness: 1.0e9, capacity: f64::INFINITY }]);
        let sp = Snowpack::new("test", col, 1.0e10, 0.12, 0.04, 2e-4, 0.1e6, 1e8);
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
}
