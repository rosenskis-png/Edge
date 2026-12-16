//! The snow cover over the ground (decision 0028): how deep the snow is.
//!
//! The terrain ([`super::Terrain`]) is the snow's surface, as everywhere
//! else in the model: frames, cells and curvature come from it. The cover
//! says how much snow lies under that surface: its thickness D(x, y) along
//! the surface normal, down to the ground (rock or soil). The ground is
//! implied: the surface less D along the normal. A generator that makes a
//! ground and a depth (or a snow-cover model, 0028 stage 3) composes the
//! terrain as their sum and gives the depth here.
//!
//! **What the depth does (stage 1).** The column law is unchanged: it
//! models snow as deep. Under a ski the crush front runs down from the
//! surface, crushing snow of density ρ₀ to ρ₁ (0021); it reaches the
//! ground when the ski has sunk D·(1 − ρ₀/ρ₁). Below that the crushed
//! layer, D·ρ₀/ρ₁ thick, lies on rock, and compacting it further needs
//! stresses far above a ski's (Abele & Gow's envelope rises e-fold per
//! 65 kg/m³). So the ground acts as rigid at the depth where the front
//! meets it: [`Cover::stop`]. The obstacle contact
//! ([`crate::obstacle::ObstacleContact`]) holds the ski there with the
//! rigid law of 0027, and its friction goes from the snow's to the rock's
//! as that crushed layer thins (judgment call, 0028).
//!
//! What this leaves out: the column's own stiffening as its crushed layer
//! nears the ground (a finite layer would need a reload stiffness that
//! grows with the crush, which one k_e per law cannot give), and a law
//! whose own depth differs from the cover's (new snow's envelope keeps the
//! preset's depth). Both are named in 0028.
use std::sync::Arc;

use super::terrain::HeightField;
use crate::math::{Real, Vec3};

/// The snow's thickness over the ground, along the surface normal.
#[derive(Clone, Debug)]
pub struct Cover {
    /// Where the field's own (0, 0) lies in world plan coordinates.
    pub origin: [f64; 2],
    /// Thickness D (m) as a bicubic B-spline of non-negative control
    /// values (so D ≥ 0 everywhere; flat from the edge outside the field).
    pub depth: Arc<HeightField>,
}

impl Cover {
    pub fn new(origin: [f64; 2], depth: Arc<HeightField>) -> Self {
        assert!(depth.z.iter().all(|&d| d >= 0.0), "snow depth is never negative");
        Self { origin, depth }
    }
    /// The same depth D (m) everywhere.
    pub fn uniform(d: f64) -> Self {
        Self::new([-1.0e6, -1.0e6], Arc::new(HeightField::new(4, 4, 1.0e6, vec![d; 16])))
    }
    /// Thickness D (m) at plan point (x, y).
    #[inline]
    pub fn depth<T: Real>(&self, x: T, y: T) -> T {
        self.depth.height(x - self.origin[0], y - self.origin[1])
    }
    /// ∂D/∂x, ∂D/∂y at (x, y).
    #[inline]
    pub fn gradient<T: Real>(&self, x: T, y: T) -> (T, T) {
        self.depth.gradient(x - self.origin[0], y - self.origin[1])
    }
    /// How far below the surface (along the normal) a ski meets the ground
    /// as rigid, in snow of density ρ₀ that its crush front takes to ρ₁:
    /// D·(1 − ρ₀/ρ₁), the sinkage at which the front reaches the ground.
    /// Also the crushed layer left between ski and ground there,
    /// D·ρ₀/ρ₁ ([`Cover::residual`]).
    #[inline]
    pub fn stop<T: Real>(d: T, rho0: f64, rho1: f64) -> T {
        d * (1.0 - rho0 / rho1)
    }
    #[inline]
    pub fn residual(d: f64, rho0: f64, rho1: f64) -> f64 {
        d * rho0 / rho1
    }
    /// The world's origin moved to d: every position becomes x − d.
    pub fn shift(&mut self, d: Vec3) {
        self.origin = [self.origin[0] - d.x, self.origin[1] - d.y];
    }
}

/// Which snow lies where (decision 0028, stage 2): a class per node of a
/// plan grid, read at the nearest node (the edge's class beyond the grid).
/// Class 0 is the world's own snowpack ([`super::Snow::pack`]); class
/// k ≥ 1 is `palette[k − 1]`. A ski element takes one class per step, from
/// its centre at the step's guess, so a boundary is sharp to within an
/// element's length.
#[derive(Clone, Debug)]
pub struct SnowMap {
    /// World plan position of node (0, 0).
    pub origin: [f64; 2],
    pub spacing: f64,
    pub nx: usize,
    pub ny: usize,
    /// Row-major classes, x fastest.
    pub class: Arc<Vec<u8>>,
    pub palette: Vec<super::Snowpack>,
}

impl SnowMap {
    pub fn new(origin: [f64; 2], spacing: f64, nx: usize, ny: usize, class: Vec<u8>, palette: Vec<super::Snowpack>) -> Self {
        assert!(spacing > 0.0 && nx > 0 && ny > 0 && class.len() == nx * ny, "a class per node");
        assert!(palette.len() < 255 && class.iter().all(|&k| (k as usize) <= palette.len()), "every class names the world's snow (0) or a palette entry");
        Self { origin, spacing, nx, ny, class: Arc::new(class), palette }
    }
    /// The class at plan point (x, y): the nearest node's.
    #[inline]
    pub fn class_at(&self, x: f64, y: f64) -> u8 {
        let i = ((x - self.origin[0]) / self.spacing + 0.5).floor().clamp(0.0, (self.nx - 1) as f64) as usize;
        let j = ((y - self.origin[1]) / self.spacing + 0.5).floor().clamp(0.0, (self.ny - 1) as f64) as usize;
        self.class[j * self.nx + i]
    }
    /// The world's origin moved to d: every position becomes x − d.
    pub fn shift(&mut self, d: Vec3) {
        self.origin = [self.origin[0] - d.x, self.origin[1] - d.y];
    }
}

/// The densities that set where a ski meets the ground, from a snowpack:
/// its ρ₀ and crushed ρ₁, or the piste's (450 → 700 kg/m³, 0021) for a
/// snowpack whose inertia is off (ρ₀ = 0).
pub fn densities(pack: &super::Snowpack) -> (f64, f64) {
    if pack.density > 0.0 { (pack.density, pack.crushed_density) } else { (super::PISTE_DENSITY, super::PISTE_CRUSHED) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn depth_reads_and_shifts() {
        let c = Cover::uniform(0.25);
        assert!((c.depth(3.0, -7.0) - 0.25).abs() < 1e-12);
        let mut f = Cover::new([10.0, 20.0], Arc::new(HeightField::new(6, 6, 1.0, (0..36).map(|k| 0.1 * (k % 6) as f64).collect())));
        let d0 = f.depth(12.5, 22.5);
        f.shift(Vec3::new(5.0, -3.0, 0.0));
        assert!((f.depth(7.5, 25.5) - d0).abs() < 1e-12, "the field moves with the world");
        assert!(Cover::stop(0.1, 450.0, 700.0) > 0.035 && Cover::stop(0.1, 450.0, 700.0) < 0.036);
    }

    #[test]
    fn map_reads_nearest_and_shifts() {
        let pal = vec![super::super::Snowpack::new_snow_10()];
        let mut m = SnowMap::new([0.0, 0.0], 5.0, 3, 2, vec![0, 1, 0, 1, 1, 0], pal);
        assert_eq!((m.class_at(2.4, 0.0), m.class_at(2.6, 0.0), m.class_at(7.4, 1.0), m.class_at(7.6, 1.0)), (0, 1, 1, 0));
        assert_eq!((m.class_at(-50.0, 2.6), m.class_at(50.0, 50.0)), (1, 0), "the edge's class beyond the grid");
        m.shift(Vec3::new(5.0, 0.0, 0.0));
        assert_eq!((m.class_at(-2.6, 0.0), m.class_at(-2.4, 0.0)), (0, 1));
        assert_eq!(m.class_at(0.1, 0.0), 1);
    }
}
