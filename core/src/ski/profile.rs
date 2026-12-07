//! Continuous properties derived from a [`SkiDesign`]: outline, unloaded
//! base profile, thickness, section stiffnesses and mass per length, as
//! functions of the chord coordinate `s` ∈ [0, L] measured from the tail end
//! along the line through the two contact points.
//!
//! Geometry is C¹ everywhere (edge line and base profile have no kinks):
//! a kink in the edge line is a real geometric feature the snow would feel,
//! so the profile may not invent one.
//!
//! The physics reads only these derived fields through the discretized model.
//! The sidecut radius is computed for display and for the Howe comparison;
//! nothing in the physics uses it.

use super::design::SkiDesign;
use crate::math::det;

/// Young's modulus of edge steel (Pa).
pub const E_STEEL: f64 = 200.0e9;
/// Density of edge steel (kg/m³).
pub const RHO_STEEL: f64 = 7850.0;
/// Timoshenko shear correction factor for a rectangular section.
pub const KAPPA_SHEAR: f64 = 5.0 / 6.0;

#[derive(Clone, Debug)]
pub struct SkiProfile {
    pub d: SkiDesign,
}

/// Section stiffness and mass properties at one station.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionProps {
    pub half_width: f64,
    pub thickness: f64,
    /// Axial stiffness EA (N).
    pub ea: f64,
    /// Edgewise (in-plane) shear stiffness κGA (N).
    pub ga_edge: f64,
    /// Flapwise (through-core) shear stiffness κGA (N).
    pub ga_flap: f64,
    /// Torsional stiffness GJ (N·m²).
    pub gj: f64,
    /// Flapwise bending stiffness EI (N·m²).
    pub ei_flap: f64,
    /// Edgewise bending stiffness EI (N·m²).
    pub ei_edge: f64,
}

/// Mass per unit length (kg/m) by component, with where each sits in the
/// section (offsets from the neutral axis, along the section normal).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionMass {
    pub width: f64,
    pub thickness: f64,
    /// Structural laminate, spread over the w × t rectangle.
    pub laminate: f64,
    /// Both steel edges together; each sits at (±w/2, −t/2).
    pub steel: f64,
    /// Base material, spread across the width at −t/2.
    pub base: f64,
    /// Plate, spread across the width at +t/2 (zero off the plate).
    pub plate: f64,
}

impl SectionMass {
    pub fn total(&self) -> f64 {
        self.laminate + self.steel + self.base + self.plate
    }
    /// Mass moment of inertia per length about the ski axis (torsion).
    pub fn polar(&self) -> f64 {
        let (w, t) = (self.width, self.thickness);
        self.laminate * (w * w + t * t) / 12.0
            + self.steel * (0.25 * w * w + 0.25 * t * t)
            + (self.base + self.plate) * (w * w / 12.0 + 0.25 * t * t)
    }
}

/// Reference angular frequencies (rad/s) of the first free-free mode of each
/// deformation family, by Rayleigh quotient on the continuous profile. Used
/// to place each family's damping at the design loss factor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RefOmegas {
    pub flap: f64,
    pub edge: f64,
    pub torsion: f64,
    pub axial: f64,
}

impl SkiProfile {
    pub fn new(d: SkiDesign) -> Self {
        assert!(
            d.edge_base_mass >= 2.0 * RHO_STEEL * d.steel_edge_area - 1e-12,
            "edge_base_mass must include the steel edges"
        );
        Self { d }
    }

    pub fn length(&self) -> f64 {
        self.d.length
    }
    /// Chord coordinate of the boot centre.
    pub fn s_mount(&self) -> f64 {
        0.5 * self.d.length + self.d.mount
    }
    fn stations(&self) -> (f64, f64, f64) {
        let l = self.d.length;
        (self.d.tail_at * l, self.d.waist_at * l, self.d.tip_at * l)
    }

    /// Full width of the outline at `s` (m).
    ///
    /// Waist → widest point: a parabola from the waist (zero slope there),
    /// then over the transition a cubic that meets the widest point with zero
    /// slope; curvature is continuous where they join. Beyond the widest
    /// points the outline rounds off to the ends.
    pub fn width(&self, s: f64) -> f64 {
        let d = &self.d;
        let l = d.length;
        let (st, sw, sp) = self.stations();
        let half_pi = 0.5 * core::f64::consts::PI;
        if s < st {
            d.tail_width * (0.6 + 0.4 * det::sin(half_pi * s / st))
        } else if s > sp {
            d.tip_width * (0.5 + 0.5 * det::cos(half_pi * (s - sp) / (l - sp)))
        } else if s <= sw {
            sidecut(sw - s, sw - st, d.waist_width, d.tail_width, d.sidecut_transition)
        } else {
            sidecut(s - sw, sp - sw, d.waist_width, d.tip_width, d.sidecut_transition)
        }
    }

    /// Chord coordinates of the tail and tip contact points.
    pub fn contact_points(&self) -> (f64, f64) {
        let (st, _, sp) = self.stations();
        (st + self.d.tail_rocker.0, sp - self.d.tip_rocker.0)
    }

    /// Unloaded height of the base above the line through the two contact
    /// points (m). Camber between them (sin² shape: zero slope at the contact
    /// points), rocker rising quadratically from the contact points to the
    /// widest points, then shovel/kick.
    pub fn base_height(&self, s: f64) -> f64 {
        let d = &self.d;
        let l = d.length;
        let (st, _, sp) = self.stations();
        let (s_tc, s_pc) = self.contact_points();
        if s >= s_tc && s <= s_pc {
            let span = s_pc - s_tc;
            if span <= 0.0 {
                return 0.0;
            }
            let sn = det::sin(core::f64::consts::PI * (s - s_tc) / span);
            d.camber * sn * sn
        } else if s > s_pc {
            let (rl, rh) = d.tip_rocker;
            if s <= sp && rl > 0.0 {
                let u = (s - s_pc) / rl;
                rh * u * u
            } else {
                let slope = if rl > 0.0 { 2.0 * rh / rl } else { 0.0 };
                let u = s - sp;
                let span = (l - sp).max(1e-9);
                rh + slope * u + d.shovel * (u / span) * (u / span)
            }
        } else {
            let (rl, rh) = d.tail_rocker;
            if s >= st && rl > 0.0 {
                let u = (s_tc - s) / rl;
                rh * u * u
            } else {
                let slope = if rl > 0.0 { 2.0 * rh / rl } else { 0.0 };
                let u = st - s;
                let span = st.max(1e-9);
                rh + slope * u + d.kick * (u / span) * (u / span)
            }
        }
    }

    /// Section thickness at `s` (m).
    pub fn thickness(&self, s: f64) -> f64 {
        let d = &self.d;
        let l = d.length;
        let sm = self.s_mount();
        let [t0, tc, t1] = d.thickness;
        if s < sm {
            let u = ((sm - s) / sm).clamp(0.0, 1.0);
            t0 + (tc - t0) * (1.0 - det::pow(u, 2.2))
        } else {
            let u = ((s - sm) / (l - sm)).clamp(0.0, 1.0);
            t1 + (tc - t1) * (1.0 - det::pow(u, 2.2))
        }
    }

    /// Height of the neutral axis (mid-thickness) above the contact line.
    pub fn neutral_height(&self, s: f64) -> f64 {
        self.base_height(s) + 0.5 * self.thickness(s)
    }
    /// Slope of the neutral axis d(neutral_height)/ds.
    pub fn neutral_slope(&self, s: f64) -> f64 {
        let h = 1e-6;
        let l = self.d.length;
        let a = (s - h).max(0.0);
        let b = (s + h).min(l);
        (self.neutral_height(b) - self.neutral_height(a)) / (b - a)
    }

    pub fn on_plate(&self, s: f64) -> bool {
        let p = &self.d.plate;
        p.length > 0.0 && (s - self.s_mount()).abs() <= 0.5 * p.length
    }
    /// Chord coordinates where section properties jump (plate ends) or kink
    /// (measured stiffness table points).
    pub fn breakpoints(&self) -> Vec<f64> {
        let p = &self.d.plate;
        let mut b = Vec::new();
        if p.length > 0.0 {
            let sm = self.s_mount();
            b.extend([sm - 0.5 * p.length, sm + 0.5 * p.length]);
        }
        // Kinks of a measured stiffness table.
        if let Some(t) = self.d.measured_stiffness {
            b.extend(t.iter().map(|r| r.0));
            b.sort_by(f64::total_cmp);
        }
        b
    }

    pub fn section(&self, s: f64) -> SectionProps {
        let d = &self.d;
        let w = self.width(s);
        let t = self.thickness(s);
        let plate_ei = if self.on_plate(s) { d.plate.ei_add } else { 0.0 };
        // Steel edges sit at ±w/2: they dominate edgewise stiffness. Flapwise,
        // e_flex is an effective modulus of the whole section (edges included).
        let half = 0.5 * w;
        let ei_edge = d.e_flex * t * w * w * w / 12.0 + 2.0 * E_STEEL * d.steel_edge_area * half * half;
        let (ei_flap, gj) = match d.measured_stiffness {
            Some(table) => (interp_table(table, s, |r| r.1), interp_table(table, s, |r| r.2)),
            None => (
                d.e_flex * w * t * t * t / 12.0 + plate_ei,
                // Thin rectangular section torsion constant (Roark): J ≈ w t³/3 (1 − 0.63 t/w).
                d.g_torsion * w * t * t * t / 3.0 * (1.0 - 0.63 * t / w),
            ),
        };
        let ea = d.e_flex * w * t + 2.0 * E_STEEL * d.steel_edge_area;
        let ga_flap = KAPPA_SHEAR * d.g_core * w * t;
        let ga_edge = KAPPA_SHEAR * d.g_torsion * w * t;
        SectionProps { half_width: half, thickness: t, ea, ga_edge, ga_flap, gj, ei_flap, ei_edge }
    }

    pub fn section_mass(&self, s: f64) -> SectionMass {
        let d = &self.d;
        let w = self.width(s);
        let t = self.thickness(s);
        let steel = 2.0 * RHO_STEEL * d.steel_edge_area;
        let plate = if self.on_plate(s) { d.plate.mass / d.plate.length } else { 0.0 };
        SectionMass { width: w, thickness: t, laminate: d.section_density * w * t, steel, base: d.edge_base_mass - steel, plate }
    }

    /// ∫ f(s) ds over [a, b] along the chord: composite 4-point Gauss with
    /// panels ≤ 5 mm, split at section breakpoints. Deterministic.
    pub fn integrate(&self, a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
        let mut cuts = vec![a];
        for p in self.breakpoints() {
            if p > a && p < b {
                cuts.push(p);
            }
        }
        cuts.push(b);
        let mut sum = 0.0;
        for win in cuts.windows(2) {
            let (lo, hi) = (win[0], win[1]);
            let n = ((hi - lo) / 0.005).ceil().max(1.0) as usize;
            let hstep = (hi - lo) / n as f64;
            for k in 0..n {
                let c = lo + (k as f64 + 0.5) * hstep;
                for (x, wq) in GAUSS4 {
                    sum += wq * 0.5 * hstep * f(c + 0.5 * hstep * x);
                }
            }
        }
        sum
    }

    /// Arc-length factor ds_arc/ds of the neutral axis.
    pub fn arc_factor(&self, s: f64) -> f64 {
        let m = self.neutral_slope(s);
        (1.0 + m * m).sqrt()
    }

    pub fn reference_omegas(&self) -> RefOmegas {
        let l = self.d.length;
        // First free-free bending mode of a uniform beam: βL = 4.730040745.
        let beta = 4.730040745 / l;
        let sigma = 0.982_502_215;
        let shape = |s: f64| {
            let x = beta * s;
            let (ch, sh) = (0.5 * (det::exp(x) + det::exp(-x)), 0.5 * (det::exp(x) - det::exp(-x)));
            let phi = ch + det::cos(x) - sigma * (sh + det::sin(x));
            let phi2 = beta * beta * (ch - det::cos(x) - sigma * (sh - det::sin(x)));
            (phi, phi2)
        };
        let mass = |s: f64| self.section_mass(s).total() * self.arc_factor(s);
        let bend = |ei: &dyn Fn(f64) -> f64| {
            let num = self.integrate(0.0, l, |s| {
                let (_, p2) = shape(s);
                ei(s) * p2 * p2
            });
            let den = self.integrate(0.0, l, |s| {
                let (p, _) = shape(s);
                mass(s) * p * p
            });
            (num / den).sqrt()
        };
        let flap = bend(&|s| self.section(s).ei_flap);
        let edge = bend(&|s| self.section(s).ei_edge);
        // First free-free torsion / axial mode: cos(πs/L).
        let k = core::f64::consts::PI / l;
        let cos_mode = |stiff: &dyn Fn(f64) -> f64, inertia: &dyn Fn(f64) -> f64| {
            let num = self.integrate(0.0, l, |s| {
                let d = k * det::sin(k * s);
                stiff(s) * d * d
            });
            let den = self.integrate(0.0, l, |s| {
                let c = det::cos(k * s);
                inertia(s) * c * c
            });
            (num / den).sqrt()
        };
        let torsion = cos_mode(&|s| self.section(s).gj, &|s| self.section_mass(s).polar() * self.arc_factor(s));
        let axial = cos_mode(&|s| self.section(s).ea, &mass);
        RefOmegas { flap, edge, torsion, axial }
    }

    /// Sidecut radius (m) of the circle through the edge at the tail widest
    /// point, the waist and the tip widest point — the usual manufacturer
    /// definition. Display and Howe comparison only.
    pub fn sidecut_radius(&self) -> f64 {
        let (st, sw, sp) = self.stations();
        let pts = [(st, 0.5 * self.width(st)), (sw, 0.5 * self.width(sw)), (sp, 0.5 * self.width(sp))];
        let dist = |a: (f64, f64), b: (f64, f64)| ((a.0 - b.0) * (a.0 - b.0) + (a.1 - b.1) * (a.1 - b.1)).sqrt();
        let (a, b, c) = (dist(pts[0], pts[1]), dist(pts[1], pts[2]), dist(pts[0], pts[2]));
        let area2 = ((pts[1].0 - pts[0].0) * (pts[2].1 - pts[0].1) - (pts[2].0 - pts[0].0) * (pts[1].1 - pts[0].1)).abs();
        if area2 < 1e-12 { f64::INFINITY } else { a * b * c / (2.0 * area2) }
    }
}

/// 4-point Gauss–Legendre nodes and weights on [−1, 1].
const GAUSS4: [(f64, f64); 4] = [
    (-0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
    (-0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
];

/// Width at distance `x` from the waist on a side whose widest point is at
/// distance `span` with width `wide`. Parabola W = waist + a·x² up to the
/// transition start D = (1 − f)·span, then a cubic Hermite to (span, wide)
/// with zero end slope; `a` makes curvature continuous at D.
fn sidecut(x: f64, span: f64, waist: f64, wide: f64, f: f64) -> f64 {
    let dw = wide - waist;
    if span <= 0.0 || dw == 0.0 {
        return waist + dw * if x >= span { 1.0 } else { 0.0 };
    }
    let lam = (f.clamp(0.0, 1.0) * span).max(1e-9);
    let dd = span - lam;
    let a = 3.0 * dw / ((3.0 * dd + lam) * (dd + lam));
    if x <= dd {
        waist + a * x * x
    } else {
        let p0 = waist + a * dd * dd;
        let m0 = 2.0 * a * dd;
        let u = (x - dd) / lam;
        let (u2, u3) = (u * u, u * u * u);
        let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        let h10 = u3 - 2.0 * u2 + u;
        let h01 = -2.0 * u3 + 3.0 * u2;
        h00 * p0 + h10 * lam * m0 + h01 * wide
    }
}

/// Linear interpolation in a table ascending in its first entry, held
/// constant beyond the ends.
fn interp_table(table: &[(f64, f64, f64)], s: f64, f: impl Fn(&(f64, f64, f64)) -> f64) -> f64 {
    let (first, last) = (&table[0], &table[table.len() - 1]);
    if s <= first.0 {
        return f(first);
    }
    if s >= last.0 {
        return f(last);
    }
    let i = table.partition_point(|r| r.0 <= s);
    let (a, b) = (&table[i - 1], &table[i]);
    f(a) + (f(b) - f(a)) * (s - a.0) / (b.0 - a.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ski::design::presets;

    /// Edge line and base profile are C¹: no slope jumps anywhere. A kink
    /// shows as a slope jump between neighbouring cells that does not shrink
    /// when the cells are halved; on a smooth curve it halves.
    #[test]
    fn geometry_is_smooth() {
        for d in presets() {
            let p = SkiProfile::new(d.clone());
            let l = p.length();
            let worst = |f: &dyn Fn(f64) -> f64, n: usize| -> f64 {
                let h = l / n as f64;
                let slope = |s: f64| (f(s + 1e-8) - f(s - 1e-8)) / 2e-8;
                (1..n).map(|i| i as f64 * h).map(|s| (slope(s + 0.5 * h) - slope(s - 0.5 * h)).abs()).fold(0.0, f64::max)
            };
            for (what, f) in [("outline", &(|x| p.width(x)) as &dyn Fn(f64) -> f64), ("base", &|x| p.base_height(x))] {
                let (a, b) = (worst(f, 4000), worst(f, 8000));
                assert!(b < 0.6 * a + 1e-6, "{}: {what} has a kink (slope jump {a} → {b} on refinement)", d.name);
            }
            let (st, sw, sp) = (d.tail_at * l, d.waist_at * l, d.tip_at * l);
            assert!((p.width(st) - d.tail_width).abs() < 1e-12);
            assert!((p.width(sw) - d.waist_width).abs() < 1e-12);
            assert!((p.width(sp) - d.tip_width).abs() < 1e-12);
        }
    }

    /// Derived properties land in the ranges published for real skis.
    #[test]
    fn derived_properties_are_plausible() {
        for d in presets() {
            let p = SkiProfile::new(d.clone());
            let l = p.length();
            let mass = p.integrate(0.0, l, |s| p.section_mass(s).total() * p.arc_factor(s)) + d.binding_mass;
            let r = p.sidecut_radius();
            let om = p.reference_omegas();
            let f_flap = om.flap / (2.0 * core::f64::consts::PI);
            let f_tor = om.torsion / (2.0 * core::f64::consts::PI);
            let ei_mid = p.section(p.s_mount()).ei_flap;
            // Ski + binding (+ plate) ≈ 2.4–3.8 kg per ski.
            assert!((2.2..4.0).contains(&mass), "{}: mass {mass}", d.name);
            // Underfoot EI ≈ 150–450 N·m² (measured flex distributions).
            assert!((120.0..500.0).contains(&ei_mid), "{}: EI underfoot {ei_mid}", d.name);
            // First free-free bending ≈ 15–40 Hz; first torsion ≈ 60–200 Hz.
            assert!((12.0..45.0).contains(&f_flap), "{}: first bending {f_flap} Hz", d.name);
            assert!((50.0..250.0).contains(&f_tor), "{}: first torsion {f_tor} Hz", d.name);
            assert!(r > 8.0, "{}: sidecut radius {r}", d.name);
        }
    }
}

