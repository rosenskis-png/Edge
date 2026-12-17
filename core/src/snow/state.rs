//! Continuous snow (decision 0030, stage A): a snow state by place, set by
//! sliders, instead of a palette of presets.
//!
//! **The state.** Each place has the base's firmness H_V (Mössner et al.
//! 2013's one linear layer, p = H_V·δ, over their measured 0.04–90 N/mm³),
//! a top of new snow of depth D and density ρ₀ over it (Abele & Gow's
//! envelope, 0021, as [`Snowpack::with_top`] stacks it, 0028), and the
//! kinetic friction of each layer. Every preset the model uses for piste
//! and new snow is a point of this family.
//!
//! **By place.** Each variable is a smooth field over the map
//! ([`Field`]): a bicubic B-spline of control values, as the cover's depth
//! (0028). The firmness field holds log₁₀ of H_V in N/mm³, so a slider
//! moves it on a log scale. A ski element samples the fields at its centre
//! at the step's guess and takes one law for the step ([`law`]), as it
//! took one class in 0028.
//!
//! **The law of a state** ([`law`]): the base is `Snowpack::mossner(H_V)`
//! with its μ_k, and where D > 0 the top is `with_top` over it at ρ₀ and the
//! top's μ_k, built at [`TOP_BUILT`] deep and scaled to D
//! (`ColumnLaw::scaled`). Everything the state does not set is the world's
//! own snowpack's: μ_s, the bristle, the crushing friction and Theile's
//! reload and series element. A law is a pure function of the state: an
//! element whose state is the same bits as last step's keeps its law, and
//! one whose base or depth changed but not its top's density shares the
//! top's inversion table ([`Snowpack::with_top_on`]).
//!
//! **Grids by band.** The column cell follows the law
//! (`Snowpack::plan_cell`: 0.5–2 mm, powers of two apart), so the world
//! keeps a grid per cell band, not per class (`Snow::set_state`). An
//! element that changes band carries the memory it reaches into its new
//! band first ([`Carry`]; `Columns::carry`).
use std::sync::Arc;

use super::Snowpack;
use super::terrain::HeightField;
use crate::math::{Vec3, det};

/// A smooth field over the map: a bicubic B-spline of control values
/// (flat from the edge outside the grid), as the cover's depth (0028).
#[derive(Clone, Debug)]
pub struct Field {
    /// Where the field's own (0, 0) lies in world plan coordinates.
    pub origin: [f64; 2],
    pub values: Arc<HeightField>,
}

impl Field {
    pub fn new(origin: [f64; 2], values: Arc<HeightField>) -> Self {
        Self { origin, values }
    }
    /// The same value everywhere.
    pub fn uniform(v: f64) -> Self {
        Self::new([-1.0e6, -1.0e6], Arc::new(HeightField::new(4, 4, 1.0e6, vec![v; 16])))
    }
    /// The value at plan point (x, y): the B-spline, exactly a control value
    /// where every control value it weighs is that one
    /// ([`HeightField::height_flat`]).
    #[inline]
    pub fn at(&self, x: f64, y: f64) -> f64 {
        self.values.height_flat(x - self.origin[0], y - self.origin[1])
    }
    /// The least and greatest control values.
    pub fn bounds(&self) -> (f64, f64) {
        self.values.z.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| (lo.min(v), hi.max(v)))
    }
    /// The least and greatest control values that weigh on any point within
    /// `r` (m) of (x, y): the field lies between them there (a B-spline is a
    /// convex combination of its control values).
    pub fn bounds_near(&self, x: f64, y: f64, r: f64) -> (f64, f64) {
        let f = &self.values;
        let s = f.spacing;
        let span = |u: f64, n: usize| {
            let lo = ((u - r) / s).floor() - 2.0;
            let hi = ((u + r) / s).floor() + 2.0;
            (lo.clamp(0.0, (n - 1) as f64) as usize, hi.clamp(0.0, (n - 1) as f64) as usize)
        };
        let (i0, i1) = span(x - self.origin[0], f.nx);
        let (j0, j1) = span(y - self.origin[1], f.ny);
        let mut b = (f64::INFINITY, f64::NEG_INFINITY);
        for j in j0..=j1 {
            for &v in &f.z[j * f.nx + i0..=j * f.nx + i1] {
                b = (b.0.min(v), b.1.max(v));
            }
        }
        b
    }
    /// The world's origin moved to d: every position becomes x − d.
    pub fn shift(&mut self, d: Vec3) {
        self.origin = [self.origin[0] - d.x, self.origin[1] - d.y];
    }
}

/// A place's snow state (0030).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    /// The base's H_V (Pa/m).
    pub hv: f64,
    /// The top's depth D (m; 0: the base itself) and density ρ₀ (kg/m³).
    pub depth: f64,
    pub density: f64,
    /// The base's and the top's kinetic friction.
    pub mu_base: f64,
    pub mu_top: f64,
}

impl State {
    /// The state's bits, a key for a law kept by exact state.
    #[inline]
    pub fn bits(&self) -> [u64; 5] {
        [self.hv.to_bits(), self.depth.to_bits(), self.density.to_bits(), self.mu_base.to_bits(), self.mu_top.to_bits()]
    }
    /// The same state bit for bit (a law is kept by exact state).
    #[inline]
    pub fn same(&self, o: &State) -> bool {
        self.bits() == o.bits()
    }
}

/// Mössner et al. (2013)'s measured range of H_V (Pa/m): the firmness
/// slider's ends.
pub const HV_MIN: f64 = 0.04e9;
pub const HV_MAX: f64 = 90.0e9;
/// The depth (m) a top's law is built at before it is scaled to a place's
/// depth (`ColumnLaw::scaled`). Numerical: the scaled law is the law built
/// at that depth to round-off (0028, two layers).
pub const TOP_BUILT: f64 = 0.10;

/// How an element that moves to a coarser band carries the memory of the
/// fine columns in each coarse cell (0030; judgment call, measured).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Carry {
    /// The mean of the fine columns (δ_p, and the Kelvin strain decayed to
    /// the step): the coarse cell holds the compaction the fine ones did.
    Mean,
    /// The deepest fine column's: a track's floor kept, its walls widened.
    Max,
}

/// The state fields of a world (0030): each a [`Field`].
#[derive(Clone, Debug)]
pub struct StateFields {
    /// log₁₀ of the base's H_V in N/mm³: −1.40 … 1.95 over Mössner's range.
    pub firmness: Field,
    /// The top's depth D (m), ≥ 0.
    pub depth: Field,
    /// The top's density ρ₀ (kg/m³), 0 < ρ₀ < [`density_max`] (≈ 317).
    pub density: Field,
    /// The base's and the top's μ_k.
    pub mu_base: Field,
    pub mu_top: Field,
    /// Fine to coarse ([`Carry`]).
    pub carry: Carry,
    /// Grids by band (0030); false: every element on the world's own grid
    /// (one fine grid, to compare).
    pub bands: bool,
}

/// The densest top a state may hold (kg/m³): the density the crush front
/// leaves at the skier's pressure, ρ_f(`NEW_SNOW_PRESSURE`) ≈ 317 (0021).
/// Denser snow is not crushed by that pressure, so the front's density ρ₁
/// would not exceed ρ₀ and its momentum ρ₀ρ₁/(ρ₁ − ρ₀) is undefined (it
/// grows without bound as ρ₀ nears this). The user's slider reaches toward
/// 500 kg/m³ (0030): open.
pub fn density_max() -> f64 {
    Snowpack::new_snow_crushed(0.0)
}

/// log₁₀ of H_V (Pa/m) in N/mm³: the firmness field's value.
pub fn firmness_of(hv: f64) -> f64 {
    det::ln(hv / 1.0e9) / std::f64::consts::LN_10
}

impl StateFields {
    /// Fields with their control values in range: H_V in Mössner's, D ≥ 0,
    /// 0 < ρ₀ < [`density_max`], 0 ≤ μ_k ≤ 1.
    pub fn new(firmness: Field, depth: Field, density: Field, mu_base: Field, mu_top: Field) -> Self {
        let (f0, f1) = firmness.bounds();
        assert!(f0 >= firmness_of(HV_MIN) - 1e-12 && f1 <= firmness_of(HV_MAX) + 1e-12, "firmness within Mössner et al. 2013's H_V = 0.04–90 N/mm³");
        assert!(depth.bounds().0 >= 0.0, "a top's depth is never negative");
        let (r0, r1) = density.bounds();
        assert!(r0 > 0.0 && r1 < density_max(), "a top's density below the crush front's ρ₁ at the skier's pressure, ≈ 317 kg/m³ (0021, 0030)");
        for m in [&mu_base, &mu_top] {
            let (a, b) = m.bounds();
            assert!(a >= 0.0 && b <= 1.0, "a kinetic friction in 0 … 1");
        }
        Self { firmness, depth, density, mu_base, mu_top, carry: Carry::Mean, bands: true }
    }
    /// One state everywhere.
    pub fn uniform(s: State) -> Self {
        Self::new(Field::uniform(firmness_of(s.hv)), Field::uniform(s.depth), Field::uniform(s.density), Field::uniform(s.mu_base), Field::uniform(s.mu_top))
    }
    /// The state at plan point (x, y).
    #[inline]
    pub fn at(&self, x: f64, y: f64) -> State {
        State { hv: 1.0e9 * det::exp(self.firmness.at(x, y) * std::f64::consts::LN_10), depth: self.depth.at(x, y).max(0.0), density: self.density.at(x, y), mu_base: self.mu_base.at(x, y), mu_top: self.mu_top.at(x, y) }
    }
    /// The hardest state any point within `r` (m) of (x, y) can hold (∞:
    /// the whole field): the greatest H_V, the least depth and the greatest
    /// density among the control values that reach there. Each makes the
    /// contact narrower, so its law bounds the step (0030; with D = 0 it is
    /// the base itself).
    pub fn hardest_near(&self, x: f64, y: f64, r: f64) -> State {
        let b = |f: &Field| if r.is_finite() { f.bounds_near(x, y, r) } else { f.bounds() };
        let (_, fh) = b(&self.firmness);
        let (d0, _) = b(&self.depth);
        let (_, rh) = b(&self.density);
        let (mb, _) = b(&self.mu_base);
        let (mt, _) = b(&self.mu_top);
        State { hv: 1.0e9 * det::exp(fh * std::f64::consts::LN_10), depth: d0.max(0.0), density: rh, mu_base: mb, mu_top: mt }
    }
    /// The longest step (s) that resolves the hardest state within `r` (m)
    /// of (x, y) ([`Self::hardest_near`], its law's
    /// [`Snowpack::step_limit`] for an edge of radius `edge_radius` at
    /// `edge_angle`): the step a world takes there, with r the farthest a ski
    /// element's centre can move in the step plus half its length (0030; the
    /// bench, with one step per run, takes r = ∞). Every state within r has
    /// a step limit at least this long.
    pub fn step_limit_near(&self, x: f64, y: f64, r: f64, template: &Snowpack, edge_radius: f64, edge_angle: f64) -> f64 {
        law(&self.hardest_near(x, y, r), template, None).step_limit(edge_radius, edge_angle)
    }
    /// The world's origin moved to d.
    pub fn shift(&mut self, d: Vec3) {
        for f in [&mut self.firmness, &mut self.depth, &mut self.density, &mut self.mu_base, &mut self.mu_top] {
            f.shift(d);
        }
    }
}

/// The name every state's law carries.
pub const NAME: &str = "Snow state (0030)";

/// The base of a state: Mössner's linear layer H_V with μ_k `mu_base`, and
/// the template's μ_s (at least μ_k), bristle, crushing friction, reload
/// and series element.
pub fn base(s: &State, template: &Snowpack) -> Snowpack {
    let mut b = Snowpack::mossner(NAME, s.hv);
    b.mu_static = template.mu_static.max(s.mu_base);
    b.mu_kinetic = s.mu_base;
    b.z_ref = template.z_ref;
    b.mu_crush = template.mu_crush;
    b.reload_instant = template.reload_instant;
    b.reload_tau = template.reload_tau;
    b.series = template.series;
    b
}

/// The law of state `s` (0030): its base ([`base`]), under a top of new
/// snow D deep at ρ₀ with the top's μ_k where D > 0 (`Snowpack::with_top`,
/// built at [`TOP_BUILT`] and scaled to D). A pure function of the state;
/// `near` (a state and its law, as last step's) saves work only: its law
/// is returned for the same state bit for bit, and its top's table is
/// shared for the same density.
pub fn law(s: &State, template: &Snowpack, near: Option<(&State, &Snowpack)>) -> Snowpack {
    if let Some((ns, np)) = near
        && ns.same(s)
    {
        return np.clone();
    }
    let b = base(s, template);
    if s.depth <= 0.0 {
        return b;
    }
    let mus = template.mu_static.max(s.mu_top).max(s.mu_base);
    let top = match near {
        Some((ns, np)) if np.top.is_some() && ns.density.to_bits() == s.density.to_bits() => {
            let mut t = np.with_top_on(&b);
            (t.mu_static, t.mu_kinetic) = (mus, s.mu_top);
            t
        }
        _ => Snowpack::with_top(NAME, &b, s.density, TOP_BUILT, mus, s.mu_top),
    };
    top.at_depth(s.depth)
}

/// The densities ρ₀, ρ₁ and kinetic friction of a state's snow over the
/// ground (0028 stage 1): the top's where D > 0, as [`law`] builds it, else
/// the base's ([`super::cover::densities`]).
pub fn ground(s: &State, template: &Snowpack) -> (f64, f64, f64) {
    if s.depth > 0.0 {
        (s.density, Snowpack::new_snow_crushed(s.density), s.mu_top)
    } else {
        let b = base(s, template);
        let (r0, r1) = super::cover::densities(&b);
        (r0, r1, b.mu_kinetic)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn st(hv: f64, depth: f64, density: f64) -> State {
        State { hv, depth, density, mu_base: 0.04, mu_top: 0.06 }
    }

    /// A law is a pure function of the state: built cold or from a
    /// neighbour's (same density: the table shared; same state: kept), it is
    /// the same law in every field.
    #[test]
    fn law_is_a_function_of_the_state() {
        let t = Snowpack::mossner("Stuben", 0.670e9);
        let a = st(0.670e9, 0.05, 120.0);
        let la = law(&a, &t, None);
        for b in [st(2.0e9, 0.05, 120.0), st(0.670e9, 0.02, 120.0), st(0.1e9, 0.08, 120.0), st(5.0e9, 0.03, 200.0)] {
            let cold = law(&b, &t, None);
            let warm = law(&b, &t, Some((&a, &la)));
            assert_eq!(cold, warm, "{b:?}");
        }
        assert_eq!(law(&a, &t, Some((&a, &la))), la);
        // D = 0 is the base itself; a state at TOP_BUILT is the preset.
        assert_eq!(law(&st(0.670e9, 0.0, 120.0), &t, Some((&a, &la))).top, None);
        let preset = Snowpack::new_snow_over("x", &base(&a, &t), 100.0, TOP_BUILT);
        let mine = law(&st(0.670e9, TOP_BUILT, 100.0), &t, None);
        assert_eq!((mine.column.clone(), mine.ke, mine.onset, mine.density, mine.crushed_density, mine.mu_kinetic), (preset.column.clone(), preset.ke, preset.onset, preset.density, preset.crushed_density, preset.mu_kinetic));
    }

    /// The fields: exact where flat, smooth between, and the hardest state
    /// near a point bounds every state there.
    #[test]
    fn fields_read_exact_where_flat() {
        let f = Field::uniform(0.0731);
        assert_eq!(f.at(3.7, -12.1).to_bits(), 0.0731f64.to_bits());
        // A ramp in x over 4 m on a 1 m grid.
        let (nx, ny) = (20, 6);
        let z: Vec<f64> = (0..nx * ny).map(|k| if k % nx < 8 { 0.0 } else if k % nx < 12 { 0.025 * (k % nx - 7) as f64 } else { 0.10 }).collect();
        let d = Field::new([0.0, 0.0], Arc::new(HeightField::new(nx, ny, 1.0, z)));
        assert_eq!(d.at(4.0, 2.5), 0.0, "zero where every control value is");
        assert_eq!(d.at(15.5, 2.5), 0.10);
        let mut prev = 0.0;
        for k in 0..200 {
            let v = d.at(4.0 + 0.05 * k as f64, 2.5);
            assert!(v >= prev - 1e-15 && v <= 0.10 + 1e-15);
            prev = v;
        }
        let rho = Field::uniform(100.0);
        let fields = StateFields::new(Field::uniform(firmness_of(0.67e9)), d, rho, Field::uniform(0.04), Field::uniform(0.06));
        let h = fields.hardest_near(10.0, 2.5, 0.5);
        for k in 0..20 {
            let s = fields.at(9.5 + 0.05 * k as f64, 2.5);
            assert!(s.depth >= h.depth && s.hv <= h.hv * (1.0 + 1e-12));
        }
        assert_eq!(fields.hardest_near(0.0, 0.0, f64::INFINITY).depth, 0.0);
        // The step near a point is no longer than any state there allows.
        let t = Snowpack::mossner("Stuben", 0.670e9);
        let (er, ea) = (20e-6, 35f64.to_radians());
        let h = fields.step_limit_near(10.0, 2.5, 0.5, &t, er, ea);
        for k in 0..20 {
            let s = fields.at(9.5 + 0.05 * k as f64, 2.5);
            assert!(law(&s, &t, None).step_limit(er, ea) >= h * (1.0 - 1e-12));
        }
        assert!(fields.step_limit_near(15.5, 2.5, 0.2, &t, er, ea) >= fields.step_limit_near(0.0, 0.0, f64::INFINITY, &t, er, ea), "deep new snow alone allows no shorter a step than the whole field");
    }
}
