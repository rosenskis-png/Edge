//! Immutable resort package and read-only query ABI.
pub mod abi;
mod features;
mod load;
pub mod palette;
use edge_core::{
    math::Vec3,
    snow::{
        HeightField, Relief, Snow, Snowpack, Terrain,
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
    objects: Index<EdgeObstacle>,
    features: Index<EdgeRelief>,
}
pub struct Region {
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
        if !radius.is_finite() || radius < 0. || !p.iter().all(|x| x.is_finite()) {
            return Err("invalid region".into());
        }
        let terrain = Terrain::field(
            Vec3::new(self.origin[0], self.origin[1], 0.),
            self.surface.clone(),
        );
        let slope = terrain.max_slope();
        let mut snow = Snow::new(terrain, pack);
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
                let k = self.grid.knot(a.id);
                if (0..2).any(|i| (p[i] - k[i]).abs() + radius > self.grid.step * 0.5) {
                    return Err(
                        "core needs finite ridge patches for a region crossing a groom knot".into(),
                    );
                }
            }
            relief.push(a.relief());
        }
        snow.relief = match relief.len() {
            0 => Relief::None,
            1 => relief.pop().unwrap(),
            _ => Relief::Sum(relief),
        };
        Ok(Region {
            snow,
            obstacle_ids: ids,
        })
    }
    /// For prevalidated regions only. Solver callers should use try_region to retain IDs.
    /// Panics for unsupported material/relief semantics or invalid queries.
    pub fn snow_region(&self, center: [f64; 2], radius: f64, pack: Snowpack) -> Snow {
        self.try_region(center, radius, pack)
            .expect("region requires physics review")
            .snow
    }
}
#[cfg(test)]
mod tests;
