//! A ski described only by its construction. Nothing downstream knows which
//! ski it is: stiffness, mass and the sidecut radius are derived (see
//! [`super::profile`]). Parameter provenance and ranges: `docs/constants.md`.

/// Edge finish. Geometry the snow contact sees directly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeTune {
    /// Radius of the steel edge corner (m). Sharp ≈ 0.015 mm, dull ≈ 0.2 mm.
    pub radius: f64,
    /// Base bevel (rad): the base is ground up by this angle near each edge.
    pub base_bevel: f64,
    /// Width over which the base bevel is ground (m).
    pub base_bevel_width: f64,
    /// Side bevel (rad): side face leans in by this angle from perpendicular
    /// to the base (a "88°" edge has 2° side bevel).
    pub side_bevel: f64,
}

impl EdgeTune {
    pub const SHARP: Self = Self { radius: 0.015e-3, base_bevel: 0.5f64 * core::f64::consts::PI / 180.0, base_bevel_width: 3.0e-3, side_bevel: 3.0 * core::f64::consts::PI / 180.0 };
    pub const NORMAL: Self = Self { radius: 0.05e-3, base_bevel: 0.75 * core::f64::consts::PI / 180.0, base_bevel_width: 3.0e-3, side_bevel: 2.0 * core::f64::consts::PI / 180.0 };
    pub const DULL: Self = Self { radius: 0.2e-3, base_bevel: 1.0 * core::f64::consts::PI / 180.0, base_bevel_width: 3.0e-3, side_bevel: 1.0 * core::f64::consts::PI / 180.0 };
}

/// Race plate / binding interface stiffening underfoot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plate {
    /// Length of the plate centred on the mount (m). 0 = none.
    pub length: f64,
    /// Bending stiffness the plate adds where present (N·m²).
    pub ei_add: f64,
    /// Plate mass (kg), spread over its length.
    pub mass: f64,
}

impl Plate {
    pub const NONE: Self = Self { length: 0.0, ei_add: 0.0, mass: 0.0 };
}

/// Construction parameters only.
#[derive(Clone, Debug, PartialEq)]
pub struct SkiDesign {
    pub name: &'static str,
    /// Chord length tail end → tip end (m).
    pub length: f64,
    /// Full width (m) and position (fraction of length from the tail end) of
    /// the widest tail point, the waist and the widest tip point.
    pub tail_width: f64,
    pub tail_at: f64,
    pub waist_width: f64,
    pub waist_at: f64,
    pub tip_width: f64,
    pub tip_at: f64,
    /// Length of the transition into each widest point, as a fraction of
    /// the waist-to-widest-point distance: over it the edge line turns from
    /// the sidecut arc to parallel with the ski axis. Shapes how the shovel
    /// and tail engage.
    pub sidecut_transition: f64,
    /// Section thickness (m) at the tail end, under the mount, at the tip end.
    pub thickness: [f64; 3],
    /// Effective flexural modulus of the whole section for flapwise bending (Pa).
    pub e_flex: f64,
    /// Effective shear modulus of the laminate in torsion (Pa).
    pub g_torsion: f64,
    /// Transverse shear modulus of the core (Pa), for shear flexibility.
    pub g_core: f64,
    /// Camber height between contact points (m).
    pub camber: f64,
    /// Tip / tail rocker: (length from the contact point inward, height) (m).
    pub tip_rocker: (f64, f64),
    pub tail_rocker: (f64, f64),
    /// Shovel / kick rise beyond the contact points (m).
    pub shovel: f64,
    pub kick: f64,
    /// Boot centre relative to the chord centre (m, + toward the tip).
    pub mount: f64,
    /// Boot sole above the topsheet: binding + plate (m).
    pub stand_height: f64,
    pub plate: Plate,
    /// Binding mass (kg), carried by the binding bridge.
    pub binding_mass: f64,
    pub edge: EdgeTune,
    /// Laminate loss factor η (dimensionless): damp ≈ 0.05, lively ≈ 0.015.
    pub loss_factor: f64,
    /// Mean density of the structural section (kg/m³).
    pub section_density: f64,
    /// Steel edges + base: mass per length (kg/m) and steel area per edge (m²).
    pub edge_base_mass: f64,
    pub steel_edge_area: f64,
    /// Measured stiffness distribution, when the ski's has been measured:
    /// (s from the tail end (m), flapwise EI (N·m²), GJ (N·m²)), ascending in
    /// s, interpolated linearly and held constant beyond the ends. It
    /// replaces the flapwise EI (plate included) and GJ derived from the
    /// laminate; edgewise stiffness, mass and geometry stay derived.
    pub measured_stiffness: Option<&'static [(f64, f64, f64)]>,
}

/// Defaults every preset starts from (a mid-size all-mountain ski); for
/// skis described outside the preset list.
pub fn base(name: &'static str) -> SkiDesign {
    SkiDesign {
        name,
        length: 1.75,
        tail_width: 0.11,
        tail_at: 0.045,
        waist_width: 0.08,
        waist_at: 0.5,
        tip_width: 0.12,
        tip_at: 0.93,
        sidecut_transition: 0.3,
        thickness: [0.006, 0.016, 0.005],
        e_flex: 9.0e9,
        g_torsion: 1.3e9,
        g_core: 80.0e6,
        camber: 0.004,
        tip_rocker: (0.0, 0.0),
        tail_rocker: (0.0, 0.0),
        shovel: 0.05,
        kick: 0.015,
        mount: -0.07,
        stand_height: 0.035,
        plate: Plate::NONE,
        binding_mass: 1.1,
        edge: EdgeTune::NORMAL,
        loss_factor: 0.03,
        section_density: 800.0,
        edge_base_mass: 0.15,
        steel_edge_area: 4.0e-6,
        measured_stiffness: None,
    }
}

/// Construction presets. Every one runs through identical physics.
pub fn presets() -> Vec<SkiDesign> {
    vec![
        SkiDesign {
            length: 1.65, tail_width: 0.100, tail_at: 0.045, waist_width: 0.066, waist_at: 0.50, tip_width: 0.121, tip_at: 0.93,
            thickness: [0.0065, 0.0175, 0.0055], e_flex: 10.5e9, g_torsion: 1.6e9, camber: 0.006, shovel: 0.045, kick: 0.012,
            mount: -0.06, stand_height: 0.052, plate: Plate { length: 0.40, ei_add: 80.0, mass: 0.6 }, binding_mass: 1.4,
            edge: EdgeTune::SHARP, loss_factor: 0.035, ..base("Slalom race")
        },
        SkiDesign {
            length: 1.88, tail_width: 0.081, tail_at: 0.04, waist_width: 0.065, waist_at: 0.50, tip_width: 0.096, tip_at: 0.935,
            thickness: [0.0065, 0.019, 0.0055], e_flex: 10.5e9, g_torsion: 1.6e9, camber: 0.007, shovel: 0.05, kick: 0.012,
            mount: -0.07, stand_height: 0.052, plate: Plate { length: 0.40, ei_add: 90.0, mass: 0.6 }, binding_mass: 1.4,
            edge: EdgeTune::SHARP, loss_factor: 0.04, ..base("GS race")
        },
        SkiDesign {
            length: 1.77, tail_width: 0.114, tail_at: 0.045, waist_width: 0.086, waist_at: 0.50, tip_width: 0.132, tip_at: 0.925,
            thickness: [0.006, 0.016, 0.005], e_flex: 9.0e9, g_torsion: 1.3e9, camber: 0.004, tip_rocker: (0.20, 0.006), tail_rocker: (0.08, 0.002),
            shovel: 0.055, kick: 0.02, mount: -0.075, stand_height: 0.035, ..base("All-mountain")
        },
        SkiDesign {
            length: 1.86, tail_width: 0.124, tail_at: 0.05, waist_width: 0.106, waist_at: 0.52, tip_width: 0.140, tip_at: 0.92,
            thickness: [0.006, 0.016, 0.006], e_flex: 8.0e9, g_torsion: 1.1e9, camber: 0.003, tip_rocker: (0.30, 0.012), tail_rocker: (0.18, 0.006),
            shovel: 0.06, kick: 0.04, mount: -0.05, stand_height: 0.03, loss_factor: 0.025, ..base("Freeride")
        },
        SkiDesign {
            length: 2.00, tail_width: 0.072, tail_at: 0.04, waist_width: 0.066, waist_at: 0.50, tip_width: 0.078, tip_at: 0.935,
            thickness: [0.0065, 0.019, 0.006], e_flex: 9.0e9, g_torsion: 1.2e9, camber: 0.009, shovel: 0.06, kick: 0.012,
            mount: -0.10, stand_height: 0.025, edge: EdgeTune::NORMAL, ..base("'85 straight")
        },
        SkiDesign {
            length: 1.74, tail_width: 0.120, tail_at: 0.07, waist_width: 0.088, waist_at: 0.50, tip_width: 0.128, tip_at: 0.93,
            thickness: [0.006, 0.015, 0.006], e_flex: 8.0e9, g_torsion: 1.1e9, camber: 0.003, tip_rocker: (0.18, 0.008), tail_rocker: (0.18, 0.008),
            shovel: 0.055, kick: 0.05, mount: -0.02, stand_height: 0.03, loss_factor: 0.025, ..base("Twin tip")
        },
    ]
}

/// Find a preset by (case-insensitive) name prefix.
pub fn preset(name: &str) -> Option<SkiDesign> {
    let n = name.to_ascii_lowercase();
    presets().into_iter().find(|d| d.name.to_ascii_lowercase().starts_with(&n))
}

/// A uniform prismatic beam (no sidecut, camber, rocker or plate) for
/// validating the discretization against closed-form beam theory.
pub fn uniform_test_beam(length: f64, width: f64, thickness: f64) -> SkiDesign {
    SkiDesign {
        name: "Uniform test beam",
        length,
        tail_width: width,
        tail_at: 0.0,
        waist_width: width,
        waist_at: 0.5,
        tip_width: width,
        tip_at: 1.0,
        thickness: [thickness; 3],
        camber: 0.0,
        shovel: 0.0,
        kick: 0.0,
        mount: 0.0,
        plate: Plate::NONE,
        loss_factor: 0.0,
        steel_edge_area: 0.0,
        edge_base_mass: 0.0,
        edge: EdgeTune { radius: 0.05e-3, base_bevel: 0.0, base_bevel_width: 0.0, side_bevel: 0.0 },
        ..base("Uniform test beam")
    }
}
