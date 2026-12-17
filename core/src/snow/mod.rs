//! Snow: the undisturbed surface ([`Terrain`]), the material ([`Snowpack`])
//! and what the snow remembers ([`Columns`]).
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
pub mod cover;
pub mod crust;
pub mod flow;
pub mod kelvin;
pub mod relief;
pub mod state;
pub mod terrain;

pub use column::{ColumnLaw, Envelope, Layer};
pub use columns::{COLUMN_CELL, Columns};
pub use crust::{Beam, Crust, Plate, PlateSolve};
pub use flow::{Edge, Edges, FlowLayer, StepReport};
pub use relief::Relief;
pub use terrain::{HeightField, Terrain, Wave};

use crate::math::{Real, det};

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
    /// Reload stiffness of a freshly crushed column over k_e (decision
    /// 0019): Theile et al. 2009's instantaneous recovery over the
    /// long-time one. 1 is the age-free law of 0010.
    pub reload_instant: f64,
    /// Time constant of the delayed recovery (s), Theile et al. 2009.
    pub reload_tau: f64,
    /// Theile's series element per column in place of the age rule
    /// (decision 0022): the same r and τ as a Kelvin strain each column
    /// carries. On by default (0022, 2026-12-15); off, the age rule.
    pub series: bool,
    /// Density ρ₀ of the undisturbed snow (kg/m³), and the density ρ₁
    /// the crush front leaves behind it (decision 0021). Together they set
    /// the momentum of the snow the ski brings up to speed
    /// ([`Snowpack::front_density`]). ρ₀ = 0: no inertia.
    pub density: f64,
    pub crushed_density: f64,
    /// A top layer of loose snow over a base (decision 0028, two layers):
    /// [`Snowpack::with_top`]. None: one snow, as before.
    pub top: Option<std::sync::Arc<Top>>,
}

/// The base under a top layer of loose snow, and the top's depth as built
/// (decision 0028, two layers). The top's envelope may be scaled to the depth
/// a location holds ([`Snowpack::at_depth`]); the friction goes over to the
/// base's as the compacted top thins under a column
/// ([`Snowpack::base_weight`]).
#[derive(Clone, Debug, PartialEq)]
pub struct Top {
    pub base: Snowpack,
    pub depth: f64,
}

impl Snowpack {
    pub fn new(name: &'static str, column: ColumnLaw, ke: f64, mu_static: f64, mu_kinetic: f64, z_ref: f64) -> Self {
        assert!(ke > column.max_slope(), "elastic reload stiffness must exceed the virgin stiffness (k_e > sup p_col')");
        assert!(mu_static >= mu_kinetic && mu_kinetic >= 0.0 && z_ref > 0.0);
        Self { name, column, onset: 0.0, ke, mu_static, mu_kinetic, z_ref, mu_crush: MU_CRUSH, reload_instant: KE_INSTANT_RATIO, reload_tau: RELOAD_TAU, series: true, density: PISTE_DENSITY, crushed_density: PISTE_CRUSHED, top: None }
    }

    /// Loose snow of density ρ₀ (kg/m³), `depth` (m) deep as built, over
    /// `base` (decision 0028, two layers): the base's layers in series with
    /// the top's envelope ([`Self::new_snow_on`]'s law), with the friction
    /// of the top (`mu_static`, `mu_kinetic`) going over to the base's
    /// where a column's compacted top thins to a film
    /// ([`Self::base_weight`]). Everything else is the base's: the reload
    /// k_e (so the law turns into the base's as the top's depth goes to
    /// zero), the bristle, the crushing friction and Theile's element.
    /// The top's inertia (its ρ₀ and the ρ₁ of [`NEW_SNOW_PRESSURE`]) is
    /// the whole column's. The base is a layered law without an onset or
    /// an envelope of its own (Mössner's snows).
    pub fn with_top(name: &'static str, base: &Snowpack, density: f64, depth: f64, mu_static: f64, mu_kinetic: f64) -> Self {
        assert!(base.onset == 0.0 && base.column.envelope().is_none() && base.top.is_none(), "a top goes over a layered base without an onset or an envelope");
        assert!(density > 0.0 && density < AG_RHO && depth > 0.0 && mu_static >= mu_kinetic && mu_kinetic >= 0.0);
        let envelope = Envelope { depth, density, sigma_ref: AG_SIGMA, rate: AG_RATE, rho_ref: AG_RHO };
        let column = ColumnLaw::with_envelope(base.column.layers().to_vec(), envelope);
        let rho1 = Self::new_snow_crushed(density);
        let top = Some(std::sync::Arc::new(Top { base: base.clone(), depth }));
        Self { name, column, onset: envelope.onset(), mu_static, mu_kinetic, top, ..base.clone() }.with_density(density, rho1)
    }
    /// The same top over another base (decision 0030: a state whose base's
    /// H_V changed under the same top): [`Self::with_top`] over `base` at
    /// this top's density, depth as built, scale and friction, with the
    /// envelope's table shared ([`ColumnLaw::with_layers`]). Equal to that
    /// `with_top` in every field.
    pub fn with_top_on(&self, base: &Snowpack) -> Snowpack {
        let t = self.top.as_ref().expect("a pack with a top");
        assert!(base.onset == 0.0 && base.column.envelope().is_none() && base.top.is_none(), "a top goes over a layered base without an onset or an envelope");
        let column = self.column.with_layers(base.column.layers().to_vec());
        let top = Some(std::sync::Arc::new(Top { base: base.clone(), depth: t.depth }));
        Self { name: self.name, column, onset: self.onset, mu_static: self.mu_static, mu_kinetic: self.mu_kinetic, top, density: self.density, crushed_density: self.crushed_density, ..base.clone() }
    }
    /// A pack with a top ([`Self::with_top`]) at a location where the top
    /// is `d` (m) deep: its envelope scaled to d, the base itself where
    /// there is none (d ≤ 0). A pack without a top is returned as it is.
    pub fn at_depth(&self, d: f64) -> Snowpack {
        match &self.top {
            None => self.clone(),
            Some(t) if d <= 0.0 => t.base.clone(),
            Some(t) => Self { column: self.column.scaled(d / t.depth), ..self.clone() },
        }
    }
    /// The weight of the base's friction under a column whose top was
    /// compacted at virgin stress σ (Pa, past the onset): 2^(−t/t_f), t the
    /// top's thickness left ([`ColumnLaw::remaining`]) and t_f
    /// [`crate::obstacle::GROUND_FILM`], the film over which the ground's
    /// friction takes over in 0028 (judgment call). 0 without a top.
    #[inline]
    pub fn base_weight(&self, sigma: f64) -> f64 {
        if self.top.is_none() {
            return 0.0;
        }
        det::exp(-self.column.remaining(sigma) * std::f64::consts::LN_2 / crate::obstacle::GROUND_FILM)
    }
    /// (μ_s, μ_k) with the base's taking a share `b` (0 … 1) under a top:
    /// μ + (μ_base − μ)·b. Without a top, the pack's own, whatever `b`.
    #[inline]
    pub fn friction_with(&self, b: f64) -> (f64, f64) {
        match &self.top {
            None => (self.mu_static, self.mu_kinetic),
            Some(t) => (self.mu_static + (t.base.mu_static - self.mu_static) * b, self.mu_kinetic + (t.base.mu_kinetic - self.mu_kinetic) * b),
        }
    }

    /// The density (kg/m³) a crush front leaves loose snow of density ρ₀
    /// at: Abele & Gow's envelope at [`NEW_SNOW_PRESSURE`], at least ρ₀
    /// (0021).
    pub fn new_snow_crushed(density: f64) -> f64 {
        (AG_RHO + det::ln(NEW_SNOW_PRESSURE / AG_SIGMA) / AG_RATE).max(density)
    }
    /// The same snow with undisturbed density ρ₀ and crushed density ρ₁
    /// (kg/m³; ρ₀ = 0 turns its inertia off).
    pub fn with_density(self, density: f64, crushed_density: f64) -> Self {
        assert!(density == 0.0 || (density > 0.0 && crushed_density > density), "the crush front must densify the snow (0 < ρ₀ < ρ₁)");
        Self { density, crushed_density, ..self }
    }

    /// Mass the crush front takes up per unit of sinkage and area
    /// (kg/m³), ρ* = ρ₀·ρ₁/(ρ₁ − ρ₀) (decision 0021). A front advancing
    /// into snow at rest is mass conservation ρ₀·U = ρ₁·(U − v): behind
    /// it the snow moves with the face at v, and it runs ahead at
    /// U = v·ρ₁/(ρ₁ − ρ₀). The momentum it gives the snow per unit area
    /// and time is ρ₀·U·v = ρ*·v² (Brown 1980's jump relations, with the
    /// quasi-static crush stress carried by the column law: the
    /// locking-material reading of Hanagud 1967 and of crushable foams,
    /// σ = σ_y + ρ₀v²/ε_D with ε_D = 1 − ρ₀/ρ₁). 0 without a density.
    pub fn front_density(&self) -> f64 {
        if self.density <= 0.0 || self.crushed_density <= self.density {
            return 0.0;
        }
        self.density * self.crushed_density / (self.crushed_density - self.density)
    }

    /// Reload stiffness of a column crushed `age` (s) ago, over k_e
    /// (decision 0019). The recoverable sinkage is an instantaneous part
    /// (stiffness r·k_e) in series with a delayed part that comes back as
    /// 1 − e^(−age/τ) and totals k_e's at long ages (Theile et al. 2009):
    /// 1 / (1/r + (1 − e^(−age/τ))·(1 − 1/r)). r at age 0, → 1 as age → ∞.
    pub fn reload_ratio(&self, age: f64) -> f64 {
        let r = self.reload_instant;
        if r == 1.0 || age == f64::INFINITY {
            return 1.0;
        }
        let e = crate::math::det::exp(-age.max(0.0) / self.reload_tau);
        1.0 / (1.0 / r + (1.0 - e) * (1.0 - 1.0 / r))
    }

    /// Crush-front snow (0006 P6, L5): elastic k_e up to the onset σ_b,
    /// then σ_b plus linear hardening h (Pa/m).
    pub fn crush(name: &'static str, onset: f64, hardening: f64, ke: f64) -> Self {
        assert!(onset >= 0.0);
        let column = ColumnLaw::new(vec![Layer { hardness: hardening, capacity: f64::INFINITY }]);
        // A crush snow of no stated density has no inertia: its onset
        // alone does not say what it is (decision 0021).
        Self { onset, density: 0.0, crushed_density: 0.0, ..Self::new(name, column, ke, MU_STATIC, MU_KINETIC, Z_REF) }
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
        Self::crush("Soft piste (Federolf)", 0.0, 0.01e9, KE_SURFACE).with_density(PISTE_DENSITY, PISTE_CRUSHED)
    }
    pub fn federolf_average() -> Self {
        Self::crush("Average piste (Federolf)", 0.2e6, 0.05e9, KE_SURFACE).with_density(PISTE_DENSITY, PISTE_CRUSHED)
    }
    pub fn federolf_hard() -> Self {
        Self::crush("Hard piste (Federolf)", 0.4e6, 0.08e9, KE_SURFACE).with_density(PISTE_DENSITY, PISTE_CRUSHED)
    }
    /// The same states with Federolf's plate unloading C as k_e: the
    /// plate-scale reading, kept for the machining comparison.
    pub fn federolf_plate(state: usize) -> Self {
        let (b, h, c) = [(0.0, 0.01e9, 0.15e9), (0.2e6, 0.05e9, 0.50e9), (0.4e6, 0.08e9, 1.15e9)][state];
        Self::crush("Federolf, plate-scale k_e = C", b, h, c).with_density(PISTE_DENSITY, PISTE_CRUSHED)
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

    /// Loose new snow of density ρ₀ (kg/m³) and depth D (m) over a
    /// groomed base (decision 0021). Confined uniaxial compaction to the
    /// density Abele & Gow (1976)'s envelope gives at the stress,
    /// ρ_f(σ) = 500 + ln(σ/50 kPa)/0.0154 [`AG_RHO`, `AG_SIGMA`, `AG_RATE`]:
    /// a column sinks D·(1 − ρ₀/ρ_f(σ)) from the onset σ_b where ρ_f = ρ₀
    /// (CRREL's shallow-snow sinkage, Richmond et al. 1995), in closed
    /// form ([`Envelope`]). The base below is one linear layer in series,
    /// Federolf's average piste hardening ([`NEW_SNOW_BASE`]); its own
    /// onset is not represented. Shallow snow only: the columns have
    /// vertical walls, so a pressure bulb that spreads in deep snow
    /// (depth ≳ the ski's width) is not modelled. The front leaves ρ₁ =
    /// ρ_f at [`NEW_SNOW_PRESSURE`].
    pub fn new_snow(name: &'static str, density: f64, depth: f64) -> Self {
        Self::new_snow_on(name, density, depth, NEW_SNOW_BASE)
    }
    /// [`Self::new_snow`] over a base of hardening `base` (Pa/m): two
    /// layers, the loose snow's envelope over the old snow or ice (0029).
    /// The friction stays the snow's; the base's own friction, once the
    /// ski presses through, is not represented.
    pub fn new_snow_on(name: &'static str, density: f64, depth: f64, base: f64) -> Self {
        assert!(density > 0.0 && density < AG_RHO && depth > 0.0 && base > 0.0);
        let envelope = Envelope { depth, density, sigma_ref: AG_SIGMA, rate: AG_RATE, rho_ref: AG_RHO };
        let column = ColumnLaw::with_envelope(vec![Layer { hardness: base, capacity: f64::INFINITY }], envelope);
        let rho1 = Self::new_snow_crushed(density);
        // The reload must be stiffer than every virgin slope (`new`): the
        // compacted snow's own, or over a base stiffer than that, the
        // base's (KE_FACTOR, as Mössner's snows). Over ice the real reload
        // is the compacted layer's, far softer; the law's form cannot hold
        // a reload softer than the loading under it (0029).
        let slope = column.max_slope();
        let ke = if slope < NEW_SNOW_KE { NEW_SNOW_KE } else { KE_FACTOR * slope };
        Self { onset: envelope.onset(), ..Self::new(name, column, ke, MU_STATIC, MU_KINETIC, Z_REF) }.with_density(density, rho1)
    }
    /// New snow of density ρ₀ (kg/m³), `depth` (m) deep as built, as a top
    /// over `base` ([`Self::with_top`], 0028, two layers): its kinetic friction
    /// [`NEW_SNOW_MU_KINETIC`], going over to the base's where the ski
    /// presses its top thin; μ_s is [`MU_STATIC`], as every snow's.
    pub fn new_snow_over(name: &'static str, base: &Snowpack, density: f64, depth: f64) -> Self {
        Self::with_top(name, base, density, depth, MU_STATIC, NEW_SNOW_MU_KINETIC)
    }
    /// 10 cm of new snow at 100 kg/m³ on a groomed base: [`Self::new_snow`].
    pub fn new_snow_10() -> Self {
        Self::new_snow("New snow 10 cm, 100 kg/m³", 100.0, 0.10)
    }
    /// 10 cm of new snow at 100 kg/m³ on ice: Mössner's hardest snow,
    /// the late-summer glacier (90 N/mm³), as the base (0029).
    pub fn new_snow_10_on_ice() -> Self {
        Self::new_snow_on("New snow 10 cm on ice", 100.0, 0.10, 90.0e9)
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
        let (u, _, dd) = self.column.crossing_state(self.ke, v);
        (dp - v) * (self.ke / (self.ke - 1.0 / dd)) + (de + u)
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

    /// The column cell (m) to resolve this snow's contact with at play:
    /// a sixteenth of the depth the virgin curve needs to reach 1 MPa, held
    /// to 0.5–2 mm. Calibrated on the perf suite (0010, "A cell per snow"):
    /// a snow that lets the ski sink centimetres resolves at 1–2 mm as at
    /// 0.25 mm, while on stiff snow a coarser cell costs Newton iterations
    /// (ice is not converged even at 0.5 mm). Numerical, not a property.
    pub fn column_cell(&self) -> f64 {
        self.depth_at_1mpa().map_or(CELL_MAX, |d| (d / 16.0).clamp(CELL_MIN, CELL_MAX))
    }

    /// The plan cell (m) for terrain up to `slope` (rad) steep:
    /// [`Self::column_cell`]·cos α (decision 0024, stage 4). The grid is
    /// laid out in plan, so on a slope α its columns lie c/cos α apart in
    /// the snow along the fall line, which is across the edge on a
    /// traverse; at c·cos α they lie the snow's cell apart there and
    /// finer across it. One grid serves a world, so the world's steepest
    /// snow sets it: [`super::Terrain::max_slope`], or the steepest slope
    /// the world holds snow on where its terrain is steeper (rock).
    pub fn plan_cell(&self, slope: f64) -> f64 {
        self.column_cell() * det::cos(slope)
    }

    /// The largest step (s) that resolves an edge of corner radius
    /// `edge_radius` (m) at `edge_angle` (rad) in this snow's contact near
    /// the grip limit: `STEP_AT_100UM`·√(L/0.1 mm), held to at most
    /// `STEP_MAX`. L is the contact's width across the base wall: the
    /// larger of the depth the virgin curve needs to reach 1 MPa and the
    /// edge radius, times cot θ above 45°. Calibrated on overloaded carves
    /// (0010, "A step per snow"): a longer step on hard snow or ice turns
    /// a gradual wash-out into a spin-out. The square root is the solver's
    /// prediction error (≈ a·h²) against that width. Above `STEP_KNEE`
    /// it is also held to `STEP_MAX`·tan(`STEP_KNEE`)/tan θ (decision
    /// 0020; 1.4 ms at 45°, 0.65 ms at 65°): on a steep edge a longer step
    /// sets the held skid's load bouncing and loses grip (half of it at
    /// 65° and 2 ms). Numerical, not a property.
    pub fn step_limit(&self, edge_radius: f64, edge_angle: f64) -> f64 {
        let edge = (det::tan(STEP_KNEE) / det::tan(edge_angle.abs().max(1e-3))).min(1.0);
        (STEP_AT_100UM * (self.contact_width(edge_radius, edge_angle) / 1e-4).sqrt()).min(STEP_MAX * edge)
    }

    /// The width (m) across the base wall of an edge of corner radius
    /// `edge_radius` at `edge_angle` (rad) near the grip limit: the larger
    /// of the depth the virgin curve needs to reach 1 MPa and the radius,
    /// times cot θ above 45° (∞ for a snow that never reaches 1 MPa).
    pub fn contact_width(&self, edge_radius: f64, edge_angle: f64) -> f64 {
        let cot = (1.0 / det::tan(edge_angle.abs().max(1e-3))).min(1.0);
        self.depth_at_1mpa().map_or(f64::INFINITY, |d| d.max(edge_radius) * cot)
    }

    /// The depth (m) at which the virgin curve reaches stress `p` (Pa), in
    /// closed form: the column law's sinkage is explicit in the stress.
    /// [`Self::depth_at_1mpa`] finds the same depth by bisection; this is
    /// the cheap form, for a law built per element (decision 0030).
    pub fn depth_to(&self, p: f64) -> f64 {
        if p <= self.onset { p / self.ke } else { self.elastic_limit() + self.column.sinkage(p - self.onset).0 }
    }
    /// [`Self::column_cell`] from [`Self::depth_to`] (decision 0030's band
    /// rule): a sixteenth of the depth to 1 MPa, held to 0.5–2 mm.
    pub fn column_cell_closed(&self) -> f64 {
        (self.depth_to(1e6) / 16.0).clamp(CELL_MIN, CELL_MAX)
    }

    /// Depth (m) at which the virgin curve reaches 1 MPa; `None` if it does
    /// not within 1 m.
    fn depth_at_1mpa(&self) -> Option<f64> {
        const P: f64 = 1e6;
        let (mut lo, mut hi) = (0.0, 1.0);
        if self.virgin_f64(hi) < P {
            return None;
        }
        for _ in 0..64 {
            let m = 0.5 * (lo + hi);
            if self.virgin_f64(m) < P { lo = m } else { hi = m }
        }
        Some(hi)
    }

    /// The column law as the column contact evaluates it, with its kinks
    /// rounded over ±`eps` (m): see [`ColumnEval`].
    pub fn column_eval(&self, eps: f64) -> ColumnEval<'_> {
        let lin = self.column.linear_hardness();
        let ratio = lin.map_or(0.0, |h| self.ke / (self.ke - h));
        ColumnEval { pack: self, ke: self.ke, de: self.elastic_limit(), onset: self.onset, lin, ratio, eps, kfresh: self.ke * self.reload_instant, kel: None }
    }
    /// [`Self::column_eval`] with Theile's series element per column over
    /// a step of `h` seconds (decision 0022).
    pub fn column_eval_kelvin(&self, eps: f64, h: f64) -> ColumnEval<'_> {
        let k = self.kelvin_step(h);
        let base = self.column_eval(eps);
        let shift = k.decay * k.c2;
        let kel = Kel { decay: k.decay, shift, keff: k.keff, k1: k.k1, c2: k.c2, reach: base.onset / k.keff, slin: base.lin.map_or(0.0, |h| 1.0 / (1.0 / h - shift)) };
        ColumnEval { kel: Some(kel), ..base }
    }
    /// The contact's column law for a step of `h` seconds: the series
    /// element's where [`Self::series`] is on, else the age rule's.
    pub fn column_eval_at(&self, eps: f64, h: f64) -> ColumnEval<'_> {
        if self.series { self.column_eval_kelvin(eps, h) } else { self.column_eval(eps) }
    }
}

/// max(0, u) with its corner rounded over |u| < ε by (u + ε)²/(4ε): C¹,
/// equal to max(0, u) outside the band and above it by at most ε/4 inside.
/// Value and slope. ε = 0 is the plain ramp.
#[inline]
pub fn ramp(u: f64, eps: f64) -> (f64, f64) {
    if u <= -eps {
        (0.0, 0.0)
    } else if u >= eps {
        (u, 1.0)
    } else {
        let w = u + eps;
        (w * w / (4.0 * eps), w / (2.0 * eps))
    }
}

/// [`ramp`] over any [`Real`].
#[inline]
pub fn ramp_r<T: Real>(u: T, eps: f64) -> T {
    let v = u.val();
    if v <= -eps {
        T::zero()
    } else if v >= eps {
        u
    } else {
        (u + eps).sq() * (0.25 / eps)
    }
}

/// The column law p(δ, δ_p) of [`Snowpack::pressure`] as the column
/// contact evaluates it (decision 0010): f64 with its slope, the linear
/// column law's constants hoisted, and its two corners rounded over ±ε:
/// contact onset at δ_p (slope 0 → k_e) and the reload line meeting the
/// virgin curve at δ* (k_e → p_v'). Each corner becomes the C¹ blend of
/// [`ramp`], so Newton meets no slope jump; p moves by at most k_e·ε/4,
/// only within ε of a corner (ε = 1 µm against sinkages of 0.1–5 mm).
/// ε = 0 is the sharp law.
#[derive(Clone, Copy, Debug)]
pub struct ColumnEval<'a> {
    pack: &'a Snowpack,
    pub ke: f64,
    de: f64,
    onset: f64,
    lin: Option<f64>,
    ratio: f64,
    pub eps: f64,
    /// The reload stiffness of a column crushed this step (age 0).
    pub kfresh: f64,
    /// Theile's series element per column in place of the age rule
    /// (decision 0022), with this step's constants.
    pub kel: Option<Kel>,
}

/// A column's crossing ([`ColumnEval::cross`]): δ*, the virgin stress
/// past onset there, σ*, and dδ/dσ at σ*. σ_b + σ* is the column's yield
/// stress p_y(δ_p) (decision 0022).
#[derive(Clone, Copy, Debug)]
pub struct Cross {
    pub ds: f64,
    pub sig: f64,
    dd: f64,
}

/// [`ColumnEval`]'s constants for Theile's series element over one step
/// (decision 0022, [`kelvin::KelvinStep`]).
#[derive(Clone, Copy, Debug)]
pub struct Kel {
    /// E = e^(−h/τ).
    pub decay: f64,
    /// E/K₂: the crush curve's shift per unit stress.
    shift: f64,
    /// The reload line's slope over the step, and K₁.
    pub keff: f64,
    pub k1: f64,
    /// 1/K₂.
    c2: f64,
    /// σ_b/k_eff: the least depth past contact onset of the yield corner.
    reach: f64,
    /// A linear law's crush slope, 1/(1/H − E/K₂) (0 otherwise).
    slin: f64,
}

impl ColumnEval<'_> {
    /// Whether the snow has a top over a base (0028, two layers).
    #[inline]
    pub fn has_top(&self) -> bool {
        self.pack.top.is_some()
    }
    /// The base's share of a column's friction under a top at pressure p,
    /// from its crossing c: its top compacted at the larger of its virgin
    /// stress now and at its memory ([`Snowpack::base_weight`]).
    #[inline]
    pub fn base_weight(&self, p: f64, c: &Cross) -> f64 {
        self.pack.base_weight((p - self.onset).max(c.sig))
    }
    /// Virgin pressure p_v(δ) and its slope, for δ at or past the
    /// crossing `c` (a nonlinear law's solve starts at σ*).
    #[inline]
    fn virgin(&self, delta: f64, c: &Cross) -> (f64, f64) {
        if delta <= 0.0 {
            (0.0, 0.0)
        } else if delta <= self.de {
            (self.ke * delta, self.ke)
        } else if let Some(h) = self.lin {
            (self.onset + h * (delta - self.de), h)
        } else {
            let (p, dd) = self.pack.column.pressure_from(delta - self.de, c.sig);
            (self.onset + p, 1.0 / dd)
        }
    }
    /// Whether the column law is linear (every solve in closed form).
    #[inline]
    pub fn is_linear(&self) -> bool {
        self.lin.is_some()
    }
    /// The crossing of a column with memory δ_p.
    #[inline]
    pub fn cross(&self, dp: f64) -> Cross {
        match self.lin {
            Some(h) => {
                let ds = self.crossing(dp);
                Cross { ds, sig: h * (ds - self.de), dd: 1.0 / h }
            }
            None => {
                let (u, sig, dd) = self.pack.column.crossing_state(self.ke, dp);
                Cross { ds: self.de + u, sig, dd }
            }
        }
    }
    /// δ* ([`Snowpack::crossing`]).
    #[inline]
    pub fn crossing(&self, dp: f64) -> f64 {
        match self.lin {
            Some(_) => self.de + if dp > 0.0 { self.ratio * dp } else { 0.0 },
            None => self.pack.crossing(dp),
        }
    }
    /// The virgin slope just past δ*.
    #[inline]
    fn slope_past(&self, c: &Cross) -> f64 {
        match self.lin {
            Some(h) => h,
            None => 1.0 / c.dd,
        }
    }
    /// Whether the reload line (stiffness `kr` ≥ k_e, through the crossing
    /// of a memory δ_p > 0) is the smaller branch at δ ≤ δ*, so the
    /// virgin curve need not be solved: past δ_e the virgin curve is convex
    /// (δ(σ) is concave) with slope below k_e, so it lies above that line
    /// before δ*; inside δ_e it is k_e·δ, which the line, steeper, stays
    /// under. A linear law keeps its min (closed form, and its arithmetic).
    #[inline]
    fn on_reload(&self, delta: f64, dp: f64, kr: f64, c: &Cross) -> bool {
        self.lin.is_none() && dp > 0.0 && kr >= self.ke && delta <= c.ds
    }
    /// The aged law's onset (decision 0019): the reload line of stiffness
    /// `kr` through (δ*, p_v(δ*)) starts at δ_pe = δ* − (δ* − δ_p)·k_e/kr
    /// (δ_p itself at kr = k_e, or for an undisturbed column). With δ*'s
    /// slope `dsd` in δ_p: (δ_pe, ∂δ_pe/∂δ_p, ∂δ_pe/∂kr).
    #[inline]
    fn onset_k(&self, dp: f64, ds: f64, dsd: f64, kr: f64) -> (f64, f64, f64) {
        if dp <= 0.0 || kr == self.ke {
            return (dp, 1.0, 0.0);
        }
        let rho = self.ke / kr;
        (ds - (ds - dp) * rho, dsd * (1.0 - rho) + rho, (ds - dp) * rho / kr)
    }
    /// p(δ, δ_p), ∂p/∂δ and δ*. Zero for δ ≤ δ_p − ε.
    #[inline]
    pub fn pressure(&self, delta: f64, dp: f64) -> (f64, f64, f64) {
        self.pressure_k(delta, dp, self.ke)
    }
    /// [`Self::pressure`] with the column's reload stiffness `kr` (its
    /// age's, [`Snowpack::reload_ratio`]): the reload line pivots about
    /// (δ*, p_v(δ*)), so δ* and the virgin branch do not change.
    #[inline]
    pub fn pressure_k(&self, delta: f64, dp: f64, kr: f64) -> (f64, f64, f64) {
        self.pressure_k_at(delta, dp, kr, &self.cross(dp))
    }
    /// [`Self::pressure_k`] at the column's known crossing `c` = [`Self::cross`]`(dp)`.
    #[inline]
    pub fn pressure_k_at(&self, delta: f64, dp: f64, kr: f64, c: &Cross) -> (f64, f64, f64) {
        let ds = c.ds;
        let (dpe, _, _) = self.onset_k(dp, ds, 0.0, kr);
        let x = delta - dpe;
        if x <= -self.eps {
            return (0.0, 0.0, ds);
        }
        let (mut p, mut k) = if x <= 0.0 {
            (0.0, 0.0)
        } else if self.on_reload(delta, dp, kr, c) {
            (kr * x, kr)
        } else {
            let e = kr * x;
            let (v, hv) = self.virgin(delta, c);
            if e <= v { (e, kr) } else { (v, hv) }
        };
        if self.eps > 0.0 {
            if x.abs() < self.eps {
                let (r, s) = ramp(x, self.eps);
                p += kr * (r - x.max(0.0));
                k += kr * (s - if x > 0.0 { 1.0 } else { 0.0 });
            }
            let u = delta - ds;
            if u.abs() < self.eps {
                let dh = self.slope_past(c) - kr;
                let (r, s) = ramp(u, self.eps);
                p += dh * (r - u.max(0.0));
                k += dh * (s - if u > 0.0 { 1.0 } else { 0.0 });
            }
        }
        (p, k, ds)
    }
    /// dδ*/dδ_p ([`Self::crossing`]).
    #[inline]
    pub fn crossing_slope(&self, dp: f64) -> f64 {
        self.crossing_slope_at(dp, &self.cross(dp))
    }
    /// [`Self::crossing_slope`] at a known crossing: k_e/(k_e − p_col'(δ*)).
    #[inline]
    fn crossing_slope_at(&self, dp: f64, c: &Cross) -> f64 {
        match self.lin {
            Some(_) => if dp > 0.0 { self.ratio } else { 0.0 },
            None => self.ke / (self.ke - 1.0 / c.dd),
        }
    }
    /// [`Self::pressure`] with its slope in δ_p too: (p, ∂p/∂δ, ∂p/∂δ_p,
    /// δ*, dδ*/dδ_p), for a memory that moves with the state (a swept
    /// column's F(b)). The crossing corner's blend height is held at its
    /// value (exact for a linear column law).
    #[inline]
    pub fn pressure_dp(&self, delta: f64, dp: f64) -> (f64, f64, f64, f64, f64) {
        let (p, k, q, ds, dsd, _) = self.pressure_dp_k(delta, dp, self.ke);
        (p, k, q, ds, dsd)
    }
    /// [`Self::pressure_dp`] at reload stiffness `kr`, with ∂p/∂kr last.
    #[inline]
    pub fn pressure_dp_k(&self, delta: f64, dp: f64, kr: f64) -> (f64, f64, f64, f64, f64, f64) {
        let c = self.cross(dp);
        let ds = c.ds;
        let dsd = self.crossing_slope_at(dp, &c);
        let (dpe, g, dpe_k) = self.onset_k(dp, ds, dsd, kr);
        let x = delta - dpe;
        if x <= -self.eps {
            return (0.0, 0.0, 0.0, ds, dsd, 0.0);
        }
        // On the reload line p = p_v(δ*) − kr·(δ* − δ): ∂p/∂kr = δ − δ*.
        let (mut p, mut k, mut q, mut pk) = if x <= 0.0 {
            (0.0, 0.0, 0.0, 0.0)
        } else if self.on_reload(delta, dp, kr, &c) {
            (kr * x, kr, -kr * g, x - kr * dpe_k)
        } else {
            let e = kr * x;
            let (v, hv) = self.virgin(delta, &c);
            if e <= v { (e, kr, -kr * g, x - kr * dpe_k) } else { (v, hv, 0.0, 0.0) }
        };
        if self.eps > 0.0 {
            if x.abs() < self.eps {
                let (r, s) = ramp(x, self.eps);
                let ds_ = s - if x > 0.0 { 1.0 } else { 0.0 };
                p += kr * (r - x.max(0.0));
                k += kr * ds_;
                q -= kr * ds_ * g;
                pk += (r - x.max(0.0)) - kr * ds_ * dpe_k;
            }
            let u = delta - ds;
            if u.abs() < self.eps {
                let dh = self.slope_past(&c) - kr;
                let (r, s) = ramp(u, self.eps);
                let du = s - if u > 0.0 { 1.0 } else { 0.0 };
                p += dh * (r - u.max(0.0));
                k += dh * du;
                q -= dh * du * dsd;
                pk -= r - u.max(0.0);
            }
        }
        (p, k, q, ds, dsd, pk)
    }
    /// [`Self::crush_weight`] with its slope in δ_p too: (χ, ∂χ/∂δ,
    /// ∂χ/∂δ_p), given δ* and dδ*/dδ_p.
    #[inline]
    pub fn crush_weight_dp(&self, delta: f64, dp: f64, ds: f64, dsd: f64) -> (f64, f64, f64) {
        let (c, dc, dcm, _) = self.crush_weight_dp_k(delta, dp, ds, dsd, self.ke);
        (c, dc, dcm)
    }
    /// [`Self::crush_weight_dp`] at reload stiffness `kr` (the band runs
    /// from the aged onset to δ*), with ∂χ/∂kr last.
    #[inline]
    pub fn crush_weight_dp_k(&self, delta: f64, dp: f64, ds: f64, dsd: f64, kr: f64) -> (f64, f64, f64, f64) {
        let (a, g, a_k) = self.onset_k(dp, ds, dsd, kr);
        let x = delta - a;
        let band = ds - a;
        if band <= 1e-3 * self.eps {
            if self.eps > 0.0 {
                let (_, s) = ramp(x, self.eps);
                let ds_ = if x.abs() < self.eps { 0.5 / self.eps } else { 0.0 };
                return (s, ds_, -ds_ * g, -ds_ * a_k);
            }
            return (1.0, 0.0, 0.0, 0.0);
        }
        let (r1, s1) = ramp(x, self.eps);
        let (r2, s2) = ramp(x - band, self.eps);
        let c = (r1 - r2) / band;
        // χ = (ramp(δ − a) − ramp(δ − δ*))/(δ* − a): ∂χ/∂a = (c − s1)/band,
        // ∂χ/∂δ* = (s2 − c)/band.
        if a_k == 0.0 {
            // The age-free law, in 0010's arithmetic.
            return (c, (s1 - s2) / band, (s2 * dsd - s1) / band - c * (dsd - 1.0) / band, 0.0);
        }
        let (ca, cs) = ((c - s1) / band, (s2 - c) / band);
        (c, (s1 - s2) / band, ca * g + cs * dsd, ca * a_k)
    }
    /// Crush-front weight χ(δ) (0 at δ_p rising to 1 at δ*: the share of
    /// the column's pressure that is crushing new snow) and its slope, with
    /// the same rounded corners.
    #[inline]
    pub fn crush_weight(&self, delta: f64, dp: f64, ds: f64) -> (f64, f64) {
        self.crush_weight_k(delta, dp, ds, self.ke)
    }
    /// [`Self::crush_weight`] at reload stiffness `kr`.
    #[inline]
    pub fn crush_weight_k(&self, delta: f64, dp: f64, ds: f64, kr: f64) -> (f64, f64) {
        let (a, _, _) = self.onset_k(dp, ds, 0.0, kr);
        self.crush_weight_band(delta, a, ds)
    }
    /// The crush weight over the band from contact onset `a` to the yield
    /// corner `ds`: (ramp(δ − a) − ramp(δ − ds))/(ds − a), and its slope.
    #[inline]
    pub fn crush_weight_band(&self, delta: f64, a: f64, ds: f64) -> (f64, f64) {
        let x = delta - a;
        let band = ds - a;
        if band <= 1e-3 * self.eps {
            if self.eps > 0.0 {
                let (_, s) = ramp(x, self.eps);
                let ds_ = if x.abs() < self.eps { 0.5 / self.eps } else { 0.0 };
                return (s, ds_);
            }
            return (1.0, 0.0);
        }
        let (r1, s1) = ramp(x, self.eps);
        let (r2, s2) = ramp(x - band, self.eps);
        ((r1 - r2) / band, (s1 - s2) / band)
    }
    /// Whether the reload from a swept depth b at stiffness `kr`,
    /// max(0, p_v(b) − kr(b − δ)) with its onset rounded, is zero at f64
    /// values (the aged law at memory F(b) = b − p_v(b)/k_e).
    #[inline]
    pub fn reload_zero_k(&self, delta: f64, b: f64, kr: f64) -> bool {
        self.pack.virgin_f64(b) - (b - delta) * kr <= -kr * self.eps
    }
}

impl ColumnEval<'_> {
    /// The series element's constants (decision 0022); panics without them.
    #[inline]
    fn kel(&self) -> Kel {
        self.kel.expect("ColumnEval without the series element")
    }
    /// The yield stress p_y(δ_p) at a known crossing.
    #[inline]
    pub fn yield_at(&self, c: &Cross) -> f64 {
        self.onset + c.sig
    }
    /// The series element's corners for a column with memory δ_p and
    /// Kelvin strain `xe` = E·x₀ (its strain at the step's start, decayed
    /// to the step's end as if free: the law uses x₀ only so): contact
    /// onset a = δ_p + E·x₀ and the yield corner a + p_y/k_eff.
    #[inline]
    pub fn kel_corners(&self, dp: f64, xe: f64, c: &Cross) -> (f64, f64) {
        let a = dp + xe;
        (a, a + self.yield_at(c) / self.kel().keff)
    }
    /// The crush branch at δ: δ = δ_v(p) − E·(p/K₂ − x₀), and dp/dδ. From
    /// σ* up (δ at or past the yield corner).
    #[inline]
    fn kel_crush(&self, delta: f64, xe: f64, s0: f64) -> (f64, f64) {
        let k = self.kel();
        let target = delta - self.de - xe + k.shift * self.onset;
        match self.lin {
            Some(_) => {
                let s = k.slin;
                (self.onset + s * target, s)
            }
            None => {
                let (sg, dd) = self.pack.column.pressure_shifted(target, k.shift, s0);
                (self.onset + sg, 1.0 / (dd - k.shift))
            }
        }
    }
    /// The crush branch's slope at the yield corner.
    #[inline]
    fn kel_slope_past(&self, c: &Cross) -> f64 {
        1.0 / (c.dd - self.kel().shift)
    }
    /// p(δ; δ_p, x₀) under the series element, ∂p/∂δ and the yield corner,
    /// with the two corners rounded over ±ε as [`Self::pressure_k`] does.
    #[inline]
    pub fn kel_pressure_at(&self, delta: f64, dp: f64, xe: f64, c: &Cross) -> (f64, f64, f64) {
        let k = self.kel();
        let (a, ds) = self.kel_corners(dp, xe, c);
        let x = delta - a;
        if x <= -self.eps {
            return (0.0, 0.0, ds);
        }
        let (mut p, mut kp) = if x <= 0.0 {
            (0.0, 0.0)
        } else if delta <= ds {
            (k.keff * x, k.keff)
        } else {
            // Past the corner the crush branch is the smaller (the line is
            // steeper than any crush slope); the min guards round-off.
            let e = k.keff * x;
            let (v, hv) = self.kel_crush(delta, xe, c.sig);
            if e <= v { (e, k.keff) } else { (v, hv) }
        };
        if self.eps > 0.0 {
            if x.abs() < self.eps {
                let (r, s) = ramp(x, self.eps);
                p += k.keff * (r - x.max(0.0));
                kp += k.keff * (s - if x > 0.0 { 1.0 } else { 0.0 });
            }
            let u = delta - ds;
            if u.abs() < self.eps {
                let dh = self.kel_slope_past(c) - k.keff;
                let (r, s) = ramp(u, self.eps);
                p += dh * (r - u.max(0.0));
                kp += dh * (s - if u > 0.0 { 1.0 } else { 0.0 });
            }
        }
        (p, kp, ds)
    }
    /// The state a step that ends at δ leaves (sharp law): (δ_p', x').
    /// Crushed past p_y, δ_p' = δ_v(p) − p/k_e (rate-independent); else
    /// the memory holds and the strain past it is p/K₁ + x'.
    pub fn kel_commit(&self, delta: f64, dp: f64, xe: f64, c: &Cross) -> (f64, f64) {
        let k = self.kel();
        let (a, ds) = self.kel_corners(dp, xe, c);
        if delta <= a {
            return (dp, xe);
        }
        if delta <= ds {
            let p = k.keff * (delta - a);
            return (dp, delta - dp - p / k.k1);
        }
        let (p, _) = self.kel_crush(delta, xe, c.sig);
        let x = xe + p * (1.0 - k.decay) * k.c2;
        ((delta - p / k.k1 - x).max(dp), x)
    }
    /// Whether the law is the series element's.
    #[inline]
    pub fn is_series(&self) -> bool {
        self.kel.is_some()
    }
    /// A column swept to depth b this step on the series element's crush
    /// branch (from Kelvin strain `xe`, the solve warm from stress past
    /// onset `s0`): the memory it leaves, F_k(b) = δ_v(p_b) − p_b/k_e =
    /// b − E·x₀ − p_b/k_eff, its slope dF_k/db = 1 − (dp_b/db)/k_eff, and
    /// the crossing of that memory (δ*(F_k) = δ_v(p_b), its yield p_b).
    /// At memory F_k and strain `xe` the law's yield corner is at b
    /// (decision 0022). Meaningful for b at or past the column's own yield
    /// corner.
    #[inline]
    pub fn kel_swept(&self, b: f64, xe: f64, s0: f64) -> (f64, f64, Cross) {
        let k = self.kel();
        let (p, kp) = self.kel_crush(b, xe, s0);
        let f = b - xe - p / k.keff;
        let dd = 1.0 / kp + k.shift;
        (f, 1.0 - kp / k.keff, Cross { ds: b + k.shift * p - xe, sig: p - self.onset, dd })
    }
    /// The memory F_k(b) a sweep to depth b leaves a column with memory
    /// δ_p and Kelvin strain `xe` ([`Self::kel_swept`]), where it is deeper
    /// than δ_p and than 0. A sweep short of m + E·x₀ + σ_b/k_eff (the yield
    /// corner's least depth, p_y ≥ σ_b) leaves none, without a solve.
    #[inline]
    pub fn kel_sweeps(&self, b: f64, dp: f64, xe: f64) -> Option<f64> {
        if b <= dp + xe + self.kel().reach {
            return None;
        }
        let f = self.kel_swept(b, xe, 0.0).0;
        (f > dp && f > 0.0).then_some(f)
    }
    /// The memory a lazily written patch at depth b leaves ([`super::columns`]):
    /// the age rule's b − p_v(b)/k_e, or under the series element F_k(b)
    /// from a relaxed column (x₀ = 0); never negative.
    #[inline]
    pub fn swept_memory(&self, b: f64) -> f64 {
        match self.kel {
            None => self.pack.plastic_after(b),
            Some(k) => {
                if b <= k.reach {
                    return 0.0;
                }
                self.kel_swept(b, 0.0, 0.0).0.max(0.0)
            }
        }
    }
    /// [`Self::kel_pressure_at`] with its slope in the memory M too, for a
    /// memory that moves with the state (a swept column's F_k(b)): (p,
    /// ∂p/∂δ, ∂p/∂M, yield corner, its slope in M). Onset a = M + E·x₀
    /// moves one for one; the corner a + p_y(M)/k_eff with p_y' =
    /// 1/(dδ_v/dσ − 1/k_e) at δ*; the crush branch does not depend on M.
    /// The yield corner's blend height is held at its value.
    #[inline]
    pub fn kel_pressure_dp(&self, delta: f64, m: f64, xe: f64, c: &Cross) -> (f64, f64, f64, f64, f64) {
        let k = self.kel();
        let (a, ds) = self.kel_corners(m, xe, c);
        let dsd = 1.0 + 1.0 / ((c.dd - 1.0 / self.ke) * k.keff);
        let x = delta - a;
        if x <= -self.eps {
            return (0.0, 0.0, 0.0, ds, dsd);
        }
        let (mut p, mut kp, mut q) = if x <= 0.0 {
            (0.0, 0.0, 0.0)
        } else if delta <= ds {
            (k.keff * x, k.keff, -k.keff)
        } else {
            let e = k.keff * x;
            let (v, hv) = self.kel_crush(delta, xe, c.sig);
            if e <= v { (e, k.keff, -k.keff) } else { (v, hv, 0.0) }
        };
        if self.eps > 0.0 {
            if x.abs() < self.eps {
                let (r, s) = ramp(x, self.eps);
                let du = s - if x > 0.0 { 1.0 } else { 0.0 };
                p += k.keff * (r - x.max(0.0));
                kp += k.keff * du;
                q -= k.keff * du;
            }
            let u = delta - ds;
            if u.abs() < self.eps {
                let dh = self.kel_slope_past(c) - k.keff;
                let (r, s) = ramp(u, self.eps);
                let du = s - if u > 0.0 { 1.0 } else { 0.0 };
                p += dh * (r - u.max(0.0));
                kp += dh * du;
                q -= dh * du * dsd;
            }
        }
        (p, kp, q, ds, dsd)
    }
    /// [`Self::crush_weight_band`] with its slope in the memory M: onset
    /// a = M + E·x₀ (da/dM = 1) and corner `ds` with slope `dsd`.
    #[inline]
    pub fn crush_weight_band_dp(&self, delta: f64, a: f64, ds: f64, dsd: f64) -> (f64, f64, f64) {
        let x = delta - a;
        let band = ds - a;
        if band <= 1e-3 * self.eps {
            if self.eps > 0.0 {
                let (_, s) = ramp(x, self.eps);
                let ds_ = if x.abs() < self.eps { 0.5 / self.eps } else { 0.0 };
                return (s, ds_, -ds_);
            }
            return (1.0, 0.0, 0.0);
        }
        let (r1, s1) = ramp(x, self.eps);
        let (r2, s2) = ramp(x - band, self.eps);
        let c = (r1 - r2) / band;
        (c, (s1 - s2) / band, (c - s1) / band + (s2 - c) / band * dsd)
    }
}

/// Bounds of [`Snowpack::column_cell`] (m): numerical (0010).
const CELL_MIN: f64 = 0.5e-3;
const CELL_MAX: f64 = 2e-3;
/// [`Snowpack::step_limit`] (s): the step at a contact depth of 0.1 mm,
/// and the longest step it gives. Numerical (0010).
pub const STEP_AT_100UM: f64 = 1.25e-3;
pub const STEP_MAX: f64 = 2e-3;
/// The edge angle (rad) above which [`Snowpack::step_limit`] shortens the
/// step as 1/tan θ (decision 0020): held skids on Stuben at 45–65° then
/// keep their grip within 5 % of 0.25–0.5 ms runs. Numerical.
pub const STEP_KNEE: f64 = 35.0 * std::f64::consts::PI / 180.0;

/// Provisional constants (docs/constants.md): no source yet.
pub const KE_FACTOR: f64 = 10.0;
/// Near-surface reload stiffness per unit area (Pa/m): Theile et al. 2009,
/// hard sintered snow ρ ≈ 500 under a UHMWPE sheet on a 5 mm sample, so
/// bulk compliance is excluded (0.5 µm of 22 µm). Recoverable ≈ 20 µm at
/// 150 kPa (secant 7.5·10⁹) and Kelvin fit ≈ 1.3·10¹⁰ per area; 1·10¹⁰
/// between them. That recovery is delayed (τ ≈ 21 ms), so under a passing
/// edge (≪ τ) the snow is stiffer still: [`KE_INSTANT_RATIO`] and
/// [`RELOAD_TAU`] model that by column age (decision 0019).
/// One snow measured: how it varies with state is unsourced.
pub const KE_SURFACE: f64 = 1.0e10;
/// Instantaneous over long-time reload stiffness (decision 0019): Theile
/// et al. 2009's matrix recovery, ≈ 0.5 µm at 150 kPa (≈ 3·10¹¹ Pa/m),
/// over [`KE_SURFACE`]. One snow measured; the ratio is applied to every
/// snow's k_e (variation with state unsourced).
pub const KE_INSTANT_RATIO: f64 = 30.0;
/// Delayed recovery time constant (s): Theile et al. 2009, Kelvin fit per
/// surface grain, K₂ = 26.2 N/mm and c_v = 550 kg/s (τ = c/K ≈ 21 ms).
pub const RELOAD_TAU: f64 = 21e-3;
/// Undisturbed and crushed density of prepared piste snow (kg/m³),
/// decision 0021: Federolf (2005) crushed a sintered piste sample of
/// ρ₀ = 450 under a 1 cm² piston to a bulb of 690–710 (0006 P6; L5
/// predicts 674 from Abele & Gow 1976's envelope with nothing fitted).
/// The one measured pair, used for every prepared-piste preset: Mössner
/// et al. 2013 measured their pistes at 420–740 and found H_V unrelated
/// to density, so no preset's own density is known. ρ* = 1260 kg/m³.
pub const PISTE_DENSITY: f64 = 450.0;
pub const PISTE_CRUSHED: f64 = 700.0;
/// Abele & Gow (1976)'s compaction envelope, σ_y(ρ) = AG_SIGMA ·
/// e^(AG_RATE·(ρ − AG_RHO)): the stress (Pa) at which snow of density ρ
/// yields in confined compression, so the density a stress compacts snow
/// to (0006 P6).
pub const AG_SIGMA: f64 = 0.05e6;
pub const AG_RATE: f64 = 0.0154;
pub const AG_RHO: f64 = 500.0;
/// [`Snowpack::new_snow`]: the stress (Pa) that sets the crushed density
/// ρ₁: a skier's weight on two skis' bases, ≈ 750 N over 2 × 1.6 × 0.08 m².
/// ρ₁ is ±15 % of it over 1–10 kPa.
pub const NEW_SNOW_PRESSURE: f64 = 3e3;
/// [`Snowpack::new_snow`]'s groomed base: Federolf's average piste
/// hardening (Pa/m), without its onset.
pub const NEW_SNOW_BASE: f64 = 0.05e9;
/// [`Snowpack::new_snow`]'s reload stiffness (Pa/m). Provisional: a
/// column of snow compacted to ≈ 280 kg/m³ (E ≈ 10 MPa) about 3.6 cm
/// thick (10 cm at 100 kg/m³) is ≈ 3·10⁸; the modulus of compacted new
/// snow is unsourced here.
pub const NEW_SNOW_KE: f64 = 3e8;
pub const MU_STATIC: f64 = 0.12;
pub const MU_KINETIC: f64 = 0.04;
/// A top of new snow's kinetic friction ([`Snowpack::new_snow_over`],
/// 0028, two layers; judgment call): Wolfsperger, Meyer & Gilgien (2021)
/// Table 5, skis on groomed new dry snow at −1…0 °C, 0.060 ± 0.008 (0.079
/// in falling snow at −7 °C), against 0.042–0.059 on groomed winter snow
/// and 0.026–0.037 on dry spring snow.
pub const NEW_SNOW_MU_KINETIC: f64 = 0.06;
pub const Z_REF: f64 = 0.2e-3;
/// Crushing friction μ_c (Tada 2014; see [`Snowpack::mu_crush`]): the
/// measured excess 0.19 less the face friction μ_k already in the model.
pub const MU_CRUSH: f64 = 0.15;

/// All the snow in the world.
#[derive(Clone, Debug)]
pub struct Snow {
    pub terrain: Terrain,
    /// The surface's relief over the terrain, in the pack's own snow
    /// (decision 0025): corduroy, ruts, frozen tracks.
    pub relief: Relief,
    pub pack: Snowpack,
    /// Short-term plastic memory as columns (decision 0010).
    pub columns: Columns,
    /// Rocks and trees, rigid, in and on the snow (decision 0027).
    pub obstacles: crate::obstacle::Obstacles,
    /// How deep the snow is over the ground (decision 0028); none: deep
    /// everywhere, as before.
    pub cover: Option<cover::Cover>,
    /// Which snow lies where (decision 0028, stage 2); none: the world's
    /// one snowpack everywhere, as before. Set with [`Snow::set_map`].
    pub map: Option<cover::SnowMap>,
    /// The column grids of the map's palette, one per entry (class k ≥ 1
    /// in `grids[k − 1]`), each at its snow's cell ([`Snow::set_map`]).
    pub grids: Vec<Columns>,
    /// How deep the top layer lies where a snow has one (decision 0028,
    /// two layers; [`Snowpack::with_top`]); none: each such snow at its own
    /// depth as built.
    pub top_depth: Option<cover::Cover>,
    /// The snow's state by place (decision 0030): each ski element takes
    /// the law of the state at its centre, and the grids are by cell band
    /// (`grids[b − 1]` at the world grid's cell times 2^b). None: the world's
    /// snowpack, its map or its top-depth field, as before. Set with
    /// [`Snow::set_state`].
    pub state: Option<state::StateFields>,
    /// Under state fields, cos of the steepest slope the world holds snow
    /// on (the bands' plan cells, [`Snowpack::plan_cell`]).
    pub state_cos: f64,
}

impl Snow {
    /// No snow: contact is disabled.
    pub fn none() -> Self {
        Self { terrain: Terrain::None, relief: Relief::None, pack: Snowpack::groomed(), columns: Columns::new(COLUMN_CELL), obstacles: Default::default(), cover: None, map: None, grids: Vec::new(), top_depth: None, state: None, state_cos: 1.0 }
    }
    /// Columns at the reference cell [`COLUMN_CELL`] (0.25 mm). At play,
    /// set the cell from the snow: `columns = Columns::new(pack.column_cell())`.
    pub fn new(terrain: Terrain, pack: Snowpack) -> Self {
        Self { terrain, relief: Relief::None, pack, columns: Columns::new(COLUMN_CELL), obstacles: Default::default(), cover: None, map: None, grids: Vec::new(), top_depth: None, state: None, state_cos: 1.0 }
    }
    /// The undisturbed surface's height at plan point (x, y), terrain and
    /// relief, for vertical columns (along the normal in the snow's frame,
    /// the relief is added along the axis instead).
    #[inline]
    pub fn surface(&self, x: f64, y: f64) -> f64 {
        if self.relief.is_none() { self.terrain.height(x, y) } else { self.terrain.height(x, y) + self.relief.height(x, y) }
    }
    /// The world's origin moved ([`crate::system::Shift`]): the terrain, the
    /// relief and the columns move with it.
    pub fn shift_origin(&mut self, s: &crate::system::Shift) {
        self.terrain.shift(s.d);
        self.relief.shift(s.d);
        self.columns.shift(s);
        self.obstacles.shift(s.d);
        if let Some(c) = &mut self.cover {
            c.shift(s.d);
        }
        if let Some(m) = &mut self.map {
            m.shift(s.d);
        }
        if let Some(c) = &mut self.top_depth {
            c.shift(s.d);
        }
        if let Some(f) = &mut self.state {
            f.shift(s.d);
        }
        for g in self.grids.iter_mut() {
            let sk = s.at_cell(g.cell());
            g.shift(&sk);
        }
    }
    /// Put snow by location on the world (0028 stage 2): the map, and a
    /// column grid per palette snow at its own cell for terrain up to
    /// `slope` steep ([`Snowpack::plan_cell`]), rounded down to the world
    /// grid's cell times a power of two, so that a recentring
    /// ([`crate::world::World::shift_origin`]) moves every grid by whole
    /// tiles. Set the world's grid first.
    pub fn set_map(&mut self, map: cover::SnowMap, slope: f64) {
        let c0 = self.columns.cell();
        self.grids = map.palette.iter().map(|p| {
            let want = p.plan_cell(slope);
            let mut c = c0;
            while c * 2.0 <= want * (1.0 + 1e-9) && c < 1.0 {
                c *= 2.0;
            }
            while c > want * (1.0 + 1e-9) && c > 1e-6 {
                c *= 0.5;
            }
            Columns::new(c)
        }).collect();
        self.map = Some(map);
    }
    /// Put a snow state by place on the world (decision 0030): the fields,
    /// and a column grid per cell band above the world grid's cell, at twice
    /// it, four times it, … up to the coarsest cell a snow takes on terrain
    /// up to `slope` steep (2 mm·cos α, [`Snowpack::plan_cell`]). Each
    /// element reads and writes the grid of its law's band
    /// ([`Self::band_of`]). Set the world's grid first, at the hardest
    /// state's cell. Replaces a snow map and a top-depth field.
    pub fn set_state(&mut self, fields: state::StateFields, slope: f64) {
        assert!(self.map.is_none() && self.top_depth.is_none(), "state fields replace the snow map and the top-depth field (0030)");
        let c0 = self.columns.cell();
        let cos = det::cos(slope);
        let top = CELL_MAX * cos;
        self.grids.clear();
        let mut c = c0 * 2.0;
        while fields.bands && c <= top * (1.0 + 1e-9) {
            // On the world grid's clock (stamps are compared across bands).
            self.grids.push(Columns::new(c).clocked_like(&self.columns));
            c *= 2.0;
        }
        self.state = Some(fields);
        self.state_cos = cos;
    }
    /// Under state fields (0030), the band of a law: the coarsest grid
    /// whose cell is at or below the law's plan cell (its closed-form
    /// [`Snowpack::column_cell_closed`] times cos α), else the world's own.
    pub fn band_of(&self, pack: &Snowpack) -> u8 {
        let want = pack.column_cell_closed() * self.state_cos * (1.0 + 1e-9);
        self.grids.iter().take_while(|g| g.cell() <= want).count() as u8
    }
    /// How many column grids the world holds: its own and the palette's or
    /// the bands' (0028, 0030).
    #[inline]
    pub fn grid_count(&self) -> usize {
        1 + self.grids.len()
    }
    /// The snowpack whose reload and series element grid k's tables take:
    /// class k's (0028), or under state fields every band's, the world's own
    /// (every state's law takes them from it, [`state::base`]).
    #[inline]
    pub fn grid_pack(&self, k: u8) -> &Snowpack {
        if self.state.is_some() { &self.pack } else { self.pack_of(k) }
    }
    /// The column grid of class k: the world's own for 0.
    #[inline]
    pub fn columns_of(&self, k: u8) -> &Columns {
        if k == 0 { &self.columns } else { &self.grids[k as usize - 1] }
    }
    #[inline]
    pub fn columns_of_mut(&mut self, k: u8) -> &mut Columns {
        if k == 0 { &mut self.columns } else { &mut self.grids[k as usize - 1] }
    }
    /// The coarsest grid's cell: a recentring moves by whole tiles of it.
    pub fn max_cell(&self) -> f64 {
        self.grids.iter().fold(self.columns.cell(), |m, g| m.max(g.cell()))
    }
    /// The snow's class at plan point (x, y) (0028): 0, the world's own
    /// snowpack, without a map.
    #[inline]
    pub fn class_at(&self, x: f64, y: f64) -> u8 {
        self.map.as_ref().map_or(0, |m| m.class_at(x, y))
    }
    /// The snowpack of class k: the world's own for 0, else the map's.
    #[inline]
    pub fn pack_of(&self, k: u8) -> &Snowpack {
        if k == 0 { &self.pack } else { &self.map.as_ref().expect("a class without a snow map").palette[k as usize - 1] }
    }
    /// The snowpack of class k at plan point (x, y) where it differs from
    /// [`Self::pack_of`]: a snow with a top, at the depth the top-depth
    /// field gives there ([`Snowpack::at_depth`], 0028, two layers).
    #[inline]
    pub fn pack_at(&self, k: u8, x: f64, y: f64) -> Option<Snowpack> {
        match (&self.top_depth, self.pack_of(k)) {
            (Some(f), p) if p.top.is_some() => Some(p.at_depth(f.depth(x, y))),
            _ => None,
        }
    }
    /// How many snowpacks the world holds: its own and the map's palette.
    pub fn classes(&self) -> usize {
        1 + self.map.as_ref().map_or(0, |m| m.palette.len())
    }
    /// After every system's imprint for the step: the columns' once-per-step
    /// work ([`Columns::finish`]), each patch written with the plastic
    /// sinkage the snow keeps under it.
    pub fn finish_step(&mut self) {
        if self.state.is_some() {
            return self.finish_step_state();
        }
        let Snow { columns, terrain, relief, pack, map, grids, top_depth, .. } = self;
        let depth = |x: f64, y: f64, z: f64| if relief.is_none() { terrain.height(x, y) } else { terrain.height(x, y) + relief.height(x, y) } - z;
        // A snow with a top under a top-depth field (0028, two layers) keeps the
        // sinkage of its law at each column's own depth.
        let memory = |p: &Snowpack, h: f64, x: f64, y: f64, b: f64| match top_depth.as_ref().filter(|_| p.top.is_some()) {
            Some(f) => p.at_depth(f.depth(x, y)).column_eval_at(0.0, h).swept_memory(b),
            None => p.column_eval_at(0.0, h).swept_memory(b),
        };
        let h = columns.last_step();
        if pack.top.is_some() && top_depth.is_some() {
            columns.finish(&|x: f64, y: f64, z: f64| memory(pack, h, x, y, depth(x, y, z)));
        } else {
            let law = pack.column_eval_at(0.0, h);
            columns.finish(&|x: f64, y: f64, z: f64| law.swept_memory(depth(x, y, z)));
        }
        // Each palette grid keeps the sinkage of its own snow.
        if let Some(m) = map {
            for (p, g) in m.palette.iter().zip(grids.iter_mut()) {
                let h = g.last_step();
                if p.top.is_some() && top_depth.is_some() {
                    g.finish(&|x: f64, y: f64, z: f64| memory(p, h, x, y, depth(x, y, z)));
                } else {
                    let law = p.column_eval_at(0.0, h);
                    g.finish(&|x: f64, y: f64, z: f64| law.swept_memory(depth(x, y, z)));
                }
            }
        }
    }
}

impl Snow {
    /// [`Self::finish_step`] under state fields (0030): a lazily written
    /// patch leaves the memory of the law at the centre of its column's tile
    /// (64 columns, 3–13 cm; judgment call, numerical: the scale over which
    /// an element takes one law), each tile's law built once per call.
    fn finish_step_state(&mut self) {
        let Snow { columns, terrain, relief, pack, grids, state, .. } = self;
        let fields = state.as_ref().expect("state fields");
        let surface = |x: f64, y: f64| if relief.is_none() { terrain.height(x, y) } else { terrain.height(x, y) + relief.height(x, y) };
        for g in std::iter::once(columns).chain(grids.iter_mut()) {
            let h = g.last_step();
            let cell = g.cell();
            let side = cell * Columns::tile_columns() as f64;
            // The laws of the tiles that hold pending patches, by exact
            // state (one where the fields are flat).
            let mut laws: Vec<(state::State, Snowpack)> = Vec::new();
            let mut by_state: columns::FixedMap<[u64; 5], usize> = Default::default();
            let mut tiles: columns::FixedMap<(i64, i64), usize> = Default::default();
            for &t in g.pending_tiles() {
                let st = fields.at((t.0 as f64 + 0.5) * side, (t.1 as f64 + 0.5) * side);
                let k = *by_state.entry(st.bits()).or_insert_with(|| {
                    let near = laws.last().map(|(s, p)| (s, p));
                    let law = state::law(&st, pack, near);
                    laws.push((st, law));
                    laws.len() - 1
                });
                tiles.insert(t, k);
            }
            let evals: Vec<ColumnEval> = laws.iter().map(|(_, p)| p.column_eval_at(0.0, h)).collect();
            let fallback = pack.column_eval_at(0.0, h);
            g.finish(&|x: f64, y: f64, z: f64| {
                let key = (((x / cell).floor() as i64).div_euclid(Columns::tile_columns()), ((y / cell).floor() as i64).div_euclid(Columns::tile_columns()));
                tiles.get(&key).map_or(&fallback, |&k| &evals[k]).swept_memory(surface(x, y) - z)
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Dual;

    /// A top over a base (0028, two layers): none deep is the base itself;
    /// the friction goes over to the base's as the compacted top thins,
    /// and a snow without a top keeps its own whatever the share.
    #[test]
    fn top_over_base() {
        let ice = Snowpack::glacier();
        let top = Snowpack::new_snow_over("top", &ice, 100.0, 0.10);
        assert_eq!(top.at_depth(0.0), ice);
        assert_eq!(top.at_depth(0.10).column.scale(), 1.0);
        assert_eq!(top.ke, ice.ke);
        // The cell and step of a top as built are its own; where it thins
        // they go to the base's (the world sets them from its thinnest).
        assert!(top.column_cell() > ice.column_cell());
        assert_eq!(top.at_depth(0.0).column_cell(), ice.column_cell());
        assert_eq!(top.friction_with(0.0), (MU_STATIC, NEW_SNOW_MU_KINETIC));
        assert_eq!(top.friction_with(1.0), (ice.mu_static, ice.mu_kinetic));
        assert_eq!(ice.friction_with(0.7), (ice.mu_static, ice.mu_kinetic));
        assert_eq!(ice.base_weight(1e6), 0.0);
        // 10 cm compacts to ≥ 1.09 cm: the ski stays on snow. 2 mm to
        // ≥ 0.22 mm: on the base, through a film.
        let deep = top.at_depth(0.10);
        assert!(deep.base_weight(1e9) < 0.025 && deep.base_weight(0.0) < 1e-10);
        let dust = top.at_depth(0.002);
        assert!(dust.base_weight(1e6) > 0.9 && dust.base_weight(0.0) < 0.51);
        // More stress, a thinner top: more of the base.
        let cm = top.at_depth(0.01);
        assert!(cm.base_weight(1e3) < cm.base_weight(1e4) && cm.base_weight(1e4) < cm.base_weight(1e6));
    }

    /// Continuous snow (0030): a grid per band at the world grid's cell times
    /// 2 and 4 (to 2 mm), and each law in the band its plan cell reaches;
    /// the closed-form cell is the bisection's.
    #[test]
    fn state_bands() {
        let stuben = Snowpack::mossner("Stuben", 0.670e9);
        let mut snow = Snow::new(Terrain::flat(0.0), stuben.clone());
        snow.columns = Columns::new(stuben.plan_cell(0.0));
        let s = |d: f64| state::State { hv: 0.670e9, depth: d, density: 100.0, mu_base: 0.04, mu_top: 0.06 };
        snow.set_state(state::StateFields::uniform(s(0.0)), 0.0);
        assert_eq!(snow.grids.iter().map(|g| g.cell()).collect::<Vec<_>>(), vec![1e-3, 2e-3]);
        let band = |d: f64| snow.band_of(&state::law(&s(d), &stuben, None));
        assert_eq!((band(0.0), band(0.01), band(0.03), band(0.10)), (0, 0, 1, 2));
        for d in [0.0, 0.005, 0.02, 0.05, 0.10] {
            let p = state::law(&s(d), &stuben, None);
            assert!((p.column_cell_closed() - p.column_cell()).abs() < 1e-15, "the cell at D = {d}");
        }
        // The reload switch (0030): new_snow_on jumps tenfold where the base's
        // slope passes 3·10⁸ Pa/m; a state's law takes the base's 10·H_V.
        let lo = Snowpack::new_snow_on("x", 100.0, 0.1, 0.99 * NEW_SNOW_KE);
        let hi = Snowpack::new_snow_on("x", 100.0, 0.1, 1.01 * NEW_SNOW_KE);
        assert!(hi.ke / lo.ke > 9.0);
        let k = |hv: f64| state::law(&state::State { hv, ..s(0.05) }, &stuben, None).ke;
        assert!((k(1.01 * NEW_SNOW_KE) / k(0.99 * NEW_SNOW_KE) - 1.01 / 0.99).abs() < 1e-12);
    }

    /// Snow by location (0028): each palette snow gets a grid at the world
    /// grid's cell times a power of two, at or below its own; a recentring
    /// moves each grid by whole tiles of its own.
    #[test]
    fn map_grids() {
        let mut snow = Snow::new(Terrain::flat(0.0), Snowpack::mossner("Stuben", 0.670e9));
        snow.columns = Columns::new(0.5e-3);
        let pal = vec![Snowpack::new_snow_10(), Snowpack::groomed(), Snowpack::mossner("Stuben", 0.670e9)];
        let want: Vec<f64> = pal.iter().map(|p| p.plan_cell(0.0)).collect();
        snow.set_map(cover::SnowMap::new([0.0, 0.0], 1.0, 2, 1, vec![0, 1], pal), 0.0);
        for (g, w) in snow.grids.iter().zip(&want) {
            let r = g.cell() / 0.5e-3;
            assert!(r >= 1.0 && r.fract() == 0.0 && (r as u64).is_power_of_two() && g.cell() <= w * (1.0 + 1e-9) && 2.0 * g.cell() > *w, "{} for {w}", g.cell());
        }
        assert_eq!(snow.max_cell(), 2e-3);
        assert_eq!((snow.class_at(0.2, 0.0), snow.class_at(0.8, 0.0)), (0, 1));
        assert_eq!(snow.pack_of(1).name, Snowpack::new_snow_10().name);
        let n = Columns::tile_columns();
        let s = crate::system::Shift { d: crate::math::Vec3::new((4 * n) as f64 * 0.5e-3, -((8 * n) as f64) * 0.5e-3, 0.25), cols: (4 * n, -8 * n), tiles: (4, -8) };
        let s2 = s.at_cell(2e-3);
        assert_eq!((s2.cols, s2.tiles), ((n, -2 * n), (1, -2)));
        snow.shift_origin(&s);
        assert_eq!((snow.class_at(0.2 - s.d.x, -s.d.y), snow.class_at(0.8 - s.d.x, -s.d.y)), (0, 1));
    }

    /// New snow sinks as Abele & Gow's envelope compacts it, D·(1 −
    /// ρ₀/ρ_f(σ)), plus the elastic ramp and the base's σ'/H_b in series;
    /// its work is the integral of its pressure.
    #[test]
    fn new_snow_follows_the_envelope() {
        for (rho0, d) in [(100.0, 0.1), (70.0, 0.2), (150.0, 0.1), (40.0, 0.3)] {
            let p = Snowpack::new_snow("t", rho0, d);
            let de = p.elastic_limit();
            for sig in [3e2, 1e3, 3e3, 1e4, 3e4, 1e6, 1e8] {
                let rho_f = (AG_RHO + det::ln(sig / AG_SIGMA) / AG_RATE).min(column::RHO_ICE);
                let want = d * (1.0 - rho0 / rho_f) + de + (sig - p.onset) / NEW_SNOW_BASE;
                // The virgin curve's inverse, by bisection.
                let (mut lo, mut hi) = (0.0, d * 10.0 + sig / NEW_SNOW_BASE);
                for _ in 0..200 {
                    let m = 0.5 * (lo + hi);
                    if p.virgin_f64(m) < sig { lo = m } else { hi = m }
                }
                assert!((hi - want).abs() < 1e-12 * want, "ρ₀ {rho0} σ {sig}: sinks {hi} against {want}");
                // dΨ/dδ = p across the envelope and past ice.
                let e = 1e-7 * want;
                let fd = (p.virgin_energy_f64(want + e) - p.virgin_energy_f64(want - e)) / (2.0 * e);
                assert!((fd - sig).abs() < 1e-6 * sig, "ρ₀ {rho0} σ {sig}: dΨ/dδ {fd}");
            }
            assert!(p.front_density() > rho0);
        }
    }

    /// The step rule's values on the presets (0010, "A step per snow").
    #[test]
    fn step_limit_by_snow() {
        let r = 0.05e-3; // EdgeTune::NORMAL
        let e = 35f64.to_radians();
        let ms = |s: Snowpack, r: f64| s.step_limit(r, e) * 1e3;
        for s in [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::mossner("Stuben", 0.67e9), Snowpack::federolf_soft(), Snowpack::federolf_average()] {
            assert_eq!(ms(s, r), 2.0);
        }
        assert!((ms(Snowpack::hard_piste(), r) - 1.25).abs() < 1e-6);
        assert!((ms(Snowpack::glacier(), r) - 1.25 * 0.5f64.sqrt()).abs() < 1e-6);
        // A sharp edge on ice: the snow's own depth, 1/90 mm, sets L.
        assert!((ms(Snowpack::glacier(), 5e-6) - 1.25 / 3.0).abs() < 1e-6);
        // At 50° the base wall is cot 50° as wide (the steep-edge limit
        // below binds from 52° on hard piste).
        let c50 = 1.0 / det::tan(50f64.to_radians());
        assert!((Snowpack::hard_piste().step_limit(r, 50f64.to_radians()) * 1e3 - 1.25 * c50.sqrt()).abs() < 1e-6);
        let c65 = 1.0 / det::tan(65f64.to_radians());
        // And no longer than 2 ms·tan 35°/tan θ (0020): Stuben at 65°.
        assert!((Snowpack::mossner("Stuben", 0.67e9).step_limit(r, 65f64.to_radians()) * 1e3 - 2.0 * det::tan(STEP_KNEE) * c65).abs() < 1e-6);
        let fh = ms(Snowpack::federolf_hard(), r);
        assert!(fh > 1.0 && fh <= 2.0, "federolf hard {fh}");
    }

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

    #[test]
    fn column_eval_rounds_corners() {
        for sp in [Snowpack::federolf_average(), Snowpack::mossner("m", 0.67e9), Snowpack::federolf_soft(), Snowpack::new_snow_10()] {
            let sharp = sp.column_eval(0.0);
            let eps = 1e-5;
            let law = sp.column_eval(eps);
            for &dp in &[0.0, 0.4e-3, 2e-3, 20e-3] {
                let ds = sp.crossing(dp);
                assert!((sharp.crossing(dp) - ds).abs() < 1e-15);
                // Sharp: the plain law, everywhere.
                for i in -20..200 {
                    let d = dp + i as f64 * 0.05e-3;
                    let (p, _, _) = sharp.pressure(d, dp);
                    let q = sp.pressure(d, dp);
                    assert!((p - q).abs() <= 1e-9 * q.abs().max(1.0), "sharp {d} {dp}: {p} vs {q}");
                }
                // Rounded: within k_e·ε/4 of the sharp law, equal outside
                // the bands, slope by finite differences, slope continuous.
                let mut last = None;
                for i in -300..3000 {
                    let d = dp - 3.0 * eps + (i as f64 + 0.37) * 0.01 * eps;
                    let (p, k, _) = law.pressure(d, dp);
                    let q = sp.pressure(d, dp);
                    assert!(p >= 0.0 && (p - q).abs() <= 0.25 * sp.ke * eps * (1.0 + 1e-9), "{d}: {p} vs {q}");
                    if (d - dp).abs() > eps && (d - ds).abs() > eps {
                        assert!((p - q).abs() <= 1e-9 * q.abs().max(1.0));
                    }
                    let h = 1e-5 * eps;
                    let fd = (law.pressure(d + h, dp).0 - law.pressure(d - h, dp).0) / (2.0 * h);
                    assert!((k - fd).abs() <= 1e-3 * sp.ke, "slope at {d}: {k} vs {fd}");
                    if let Some(kl) = last {
                        assert!(f64::abs(k - kl) <= 0.02 * sp.ke, "slope jump at {d}");
                    }
                    last = Some(k);
                    let (c, dc) = law.crush_weight(d, dp, ds);
                    assert!((0.0..=1.0 + 1e-12).contains(&c));
                    let fdc = (law.crush_weight(d + h, dp, ds).0 - law.crush_weight(d - h, dp, ds).0) / (2.0 * h);
                    assert!((dc - fdc).abs() <= 1e-3 * (1.0 / eps), "χ slope at {d}");
                }
            }
        }
    }

    #[test]
    fn aged_law_slopes() {
        // Decision 0019: the reload line of stiffness kr pivots about
        // (δ*, p_v(δ*)); its slopes in δ, δ_p and kr by finite differences.
        for sp in [Snowpack::federolf_average(), Snowpack::mossner("m", 0.67e9), Snowpack::new_snow_10()] {
            let eps = 1e-5;
            let law = sp.column_eval(eps);
            for &dp in &[0.4e-3, 2e-3, 20e-3] {
                let ds = law.crossing(dp);
                for &r in &[1.5, 8.0, 30.0] {
                    let kr = sp.ke * r;
                    let pv = sp.virgin_f64(ds);
                    let dpe = ds - pv / kr;
                    let span = |a: f64, b: f64, n: usize| (0..n).map(move |i| a + (b - a) * (i as f64 + 0.37) / n as f64);
                    let pts: Vec<f64> = span(dpe - 3.0 * eps, ds + 3.0 * eps, 3000).chain(span(dpe - 2.0 * eps, dpe + 2.0 * eps, 400)).chain(span(ds - 2.0 * eps, ds + 2.0 * eps, 400)).collect();
                    for d in pts {
                        let (p, k, q, ds_, _, pk) = law.pressure_dp_k(d, dp, kr);
                        assert_eq!(ds_, ds);
                        assert!(p >= 0.0);
                        let (pp, kk, _) = law.pressure_k(d, dp, kr);
                        assert_eq!((p, k), (pp, kk));
                        let h = 1e-6 * eps;
                        let fd = (law.pressure_k(d + h, dp, kr).0 - law.pressure_k(d - h, dp, kr).0) / (2.0 * h);
                        assert!((k - fd).abs() <= 1e-3 * kr, "slope at {d}: {k} vs {fd}");
                        let hm = 1e-7 * eps;
                        let fq = (law.pressure_k(d, dp + hm, kr).0 - law.pressure_k(d, dp - hm, kr).0) / (2.0 * hm);
                        assert!((q - fq).abs() <= 1e-3 * kr * law.crossing_slope(dp).max(1.0), "δ_p slope at {d} (r {r}): {q} vs {fq}");
                        let hk = 1e-7 * kr;
                        let fk = (law.pressure_k(d, dp, kr + hk).0 - law.pressure_k(d, dp, kr - hk).0) / (2.0 * hk);
                        assert!((pk - fk).abs() <= 1e-6 + 1e-4 * fk.abs(), "kr slope at {d} (r {r}): {pk} vs {fk}");
                        let (c, dc, dcm, dck) = law.crush_weight_dp_k(d, dp, ds, law.crossing_slope(dp), kr);
                        assert_eq!((c, dc), law.crush_weight_k(d, dp, ds, kr));
                        let cw = |dd: f64, m: f64, k_: f64| law.crush_weight_k(dd, m, law.crossing(m), k_).0;
                        let fdc = (cw(d + h, dp, kr) - cw(d - h, dp, kr)) / (2.0 * h);
                        assert!((dc - fdc).abs() <= 1e-3 / eps, "χ slope at {d}");
                        let fcm = (cw(d, dp + hm, kr) - cw(d, dp - hm, kr)) / (2.0 * hm);
                        assert!((dcm - fcm).abs() <= 1e-3 / eps, "χ δ_p slope at {d} (r {r}): {dcm} vs {fcm}");
                        let fck = (cw(d, dp, kr + hk) - cw(d, dp, kr - hk)) / (2.0 * hk);
                        assert!((dck - fck).abs() <= 1e-9 + 1e-4 * fck.abs(), "χ kr slope at {d} (r {r}): {dck} vs {fck}");
                    }
                    // The line meets the virgin curve at δ* for every kr.
                    let (p, _, _) = law.pressure_k(ds + 2.0 * eps, dp, kr);
                    assert!((p - sp.virgin_f64(ds + 2.0 * eps)).abs() <= 1e-9 * p);
                }
            }
        }
    }
}
