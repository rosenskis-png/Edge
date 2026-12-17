// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
//! Immutable resort package and read-only query ABI.
pub mod abi;
mod features;
mod load;
pub mod palette;
mod slope;
use edge_core::{
    math::Vec3,
    snow::{
        Columns, HeightField, Relief, Snow, Snowpack, Terrain,
        cover::{Cover, SnowMap},
    },
};
pub use features::{EdgeObstacle, EdgeRelief};
use features::{Grid, Index};
use std::sync::Arc;

pub struct World {
    pub schema: u32,
    pub hash: [u8; 32],
    pub surface: Arc<HeightField>,
    pub origin: [f64; 2],
    pub cover: Cover,
    pub map: SnowMap,
    grid: Grid,
    package_zero: bool,
    global_slope: std::sync::OnceLock<f64>,
    objects: Index<EdgeObstacle>,
    features: Index<EdgeRelief>,
}
pub struct Region {
    pub plan_slope: f64,
    pub snow: Snow,
    pub obstacle_ids: Vec<u64>,
}
impl World {
    pub fn sample(&self, x: f64, y: f64) -> (f64, f64, f64) {
        self.surface
            .height_gradient(x - self.origin[0], y - self.origin[1])
    }
    pub fn obstacles_near(&self, p: [f64; 2], r: f64) -> impl Iterator<Item = &EdgeObstacle> {
        self.objects
            .candidates(self.grid, p, r)
            .filter(move |o| o.overlaps(p, r))
    }
    pub fn relief_near(&self, p: [f64; 2], r: f64) -> impl Iterator<Item = &EdgeRelief> {
        self.features
            .candidates(self.grid, p, r)
            .filter(move |o| o.overlaps(p, r, self.grid))
    }
    /// Keeps the core obstacle index aligned with the stable replay ID.
    /// Reject unsupported semantics rather than substituting a contact law.
    pub fn try_region(&self, p: [f64; 2], radius: f64, pack: Snowpack) -> Result<Region, String> {
        self.region(p, radius, pack, false)
    }
    /// One value per immutable package, shared by all starts and resets.
    pub fn package_slope(&self) -> f64 {
        *self.global_slope.get_or_init(|| {
            let g = self.grid;
            let w = (g.nx - 1) as f64 * g.step;
            let h = (g.ny - 1) as f64 * g.step;
            // This enclosing disk contains every authored patch. Only the
            // slope scan is global. It never materializes a global object list.
            // interim, unsourced (physics, 2026-12-17)
            self.plan_slope([g.origin[0] + w * 0.5, g.origin[1] + h * 0.5], w + h)
                .min(std::f64::consts::FRAC_PI_4)
        })
    }
    pub fn persistent_region(
        &self,
        p: [f64; 2],
        radius: f64,
        pack: Snowpack,
    ) -> Result<Region, String> {
        self.region(p, radius, pack, true)
    }
    fn region(
        &self,
        p: [f64; 2],
        radius: f64,
        pack: Snowpack,
        persistent: bool,
    ) -> Result<Region, String> {
        if !radius.is_finite() || radius < 0. || !p.iter().all(|x| x.is_finite()) {
            return Err("invalid region".into());
        }
        let terrain = Terrain::field(
            Vec3::new(self.origin[0], self.origin[1], 0.),
            self.surface.clone(),
        );
        let slope = if persistent {
            self.package_slope()
        } else {
            self.plan_slope(p, radius)
        };
        let pack = if self.package_zero {
            palette::stuben()
        } else {
            pack
        };
        let mut snow = Snow::new(terrain, pack);
        snow.columns = Columns::new(snow.pack.plan_cell(slope));
        snow.cover = Some(self.cover.clone());
        snow.set_map(self.map.clone(), slope);
        let mut ids = vec![];
        for a in self.obstacles_near(p, radius) {
            snow.obstacles.push(a.obstacle()?);
            ids.push(a.id)
        }
        let mut relief = vec![];
        for a in self.relief_near(p, radius) {
            if a.kind == 1 {
                continue;
            }
            relief.push(a.relief());
        }
        snow.relief = match relief.len() {
            0 => Relief::None,
            1 => relief.pop().unwrap(),
            _ => Relief::Sum(relief),
        };
        Ok(Region {
            plan_slope: slope,
            snow,
            obstacle_ids: ids,
        })
    }
}
#[cfg(test)]
mod tests;
