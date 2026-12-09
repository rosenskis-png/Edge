//! The undisturbed snow surface z₀(x, y). Static geometry: the only thing
//! that changes it is the snow memory.

use crate::math::{Real, Vec3, det};

/// One sinusoidal undulation added to a plane: amplitude · sin(k·(x,y) + phase).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wave {
    pub amplitude: f64,
    /// Wave vector (rad/m).
    pub kx: f64,
    pub ky: f64,
    pub phase: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Terrain {
    /// No snow anywhere (contact disabled).
    None,
    /// A plane through `origin` with fall line along −x tilted down by
    /// `slope` (rad), plus optional undulations for uneven snow. `grade`
    /// is tan(slope), kept so the hot paths need not recompute it: build
    /// with [`Terrain::slope`].
    Slope { origin: Vec3, slope: f64, grade: f64, waves: Vec<Wave> },
}

impl Terrain {
    pub fn flat(z: f64) -> Self {
        Self::slope(Vec3::new(0.0, 0.0, z), 0.0, Vec::new())
    }
    pub fn slope(origin: Vec3, slope: f64, waves: Vec<Wave>) -> Self {
        Terrain::Slope { origin, slope, grade: det::tan(slope), waves }
    }
    /// The same surface in coordinates moved by −`d` (the world's origin
    /// moved to `d`).
    pub fn shift(&mut self, d: Vec3) {
        if let Terrain::Slope { origin, waves, .. } = self {
            *origin = *origin - d;
            for w in waves.iter_mut() {
                w.phase = (w.phase + w.kx * d.x + w.ky * d.y).rem_euclid(core::f64::consts::TAU);
            }
        }
    }
    pub fn is_none(&self) -> bool {
        matches!(self, Terrain::None)
    }
    /// Surface height at (x, y). `-∞` where there is no snow.
    pub fn height<T: Real>(&self, x: T, y: T) -> T {
        match self {
            Terrain::None => T::cst(f64::NEG_INFINITY),
            Terrain::Slope { origin, grade, waves, .. } => {
                let mut z = T::cst(origin.z) + (x - origin.x) * *grade;
                for w in waves {
                    z += (x * w.kx + y * w.ky + w.phase).sin() * w.amplitude;
                }
                z
            }
        }
    }
    /// Surface gradient (∂z₀/∂x, ∂z₀/∂y) at (x, y).
    pub fn gradient<T: Real>(&self, x: T, y: T) -> (T, T) {
        match self {
            Terrain::None => (T::zero(), T::zero()),
            Terrain::Slope { grade, waves, .. } => {
                let mut gx = T::cst(*grade);
                let mut gy = T::zero();
                for w in waves {
                    let c = (x * w.kx + y * w.ky + w.phase).cos() * w.amplitude;
                    gx += c * w.kx;
                    gy += c * w.ky;
                }
                (gx, gy)
            }
        }
    }
    /// Bound on |∂²z₀/∂u²| along any horizontal direction u: a straight
    /// segment of horizontal length L departs from the surface's chord by at
    /// most bound·L²/8.
    pub fn curvature_bound(&self) -> f64 {
        match self {
            Terrain::None => 0.0,
            Terrain::Slope { waves, .. } => waves.iter().map(|w| w.amplitude.abs() * (w.kx * w.kx + w.ky * w.ky)).sum(),
        }
    }
    /// Upward unit normal at (x, y).
    pub fn normal(&self, x: f64, y: f64) -> Vec3 {
        match self {
            Terrain::None => Vec3::Z,
            Terrain::Slope { grade, waves, .. } => {
                let mut gx = *grade;
                let mut gy = 0.0;
                for w in waves {
                    let c = det::cos(x * w.kx + y * w.ky + w.phase) * w.amplitude;
                    gx += c * w.kx;
                    gy += c * w.ky;
                }
                Vec3::new(-gx, -gy, 1.0).normalized()
            }
        }
    }
}
