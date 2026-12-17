// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
use super::*;
use edge_core::snow::Relief;
use edge_world::{EdgeObstacle, World as Package};
use std::{collections::BTreeSet, sync::Arc};
pub(crate) enum Scene {
    Mountain(Arc<Package>),
    Band(Vec<EdgeObstacle>, bool),
}
impl Runtime {
    pub fn start(package: Arc<Package>, config: Config, start: Start) -> Result<Self, String> {
        let region =
            package.persistent_region([start.x, start.y], 60., edge_world::palette::stuben())?;
        let mut sim = Self::spawn(region.snow, region.obstacle_ids, config, start, 0.)?;
        sim.track_ids = package
            .relief_near([start.x, start.y], 60.)
            .filter(|t| t.kind == 2)
            .map(|t| t.id)
            .collect();
        sim.scene = Some(Scene::Mountain(package));
        Ok(sim)
    }
    /// Test corridor, trunk pairs on 2 m centres with clear skiing between.
    pub fn tree_band(&mut self, all: bool) -> Result<(), String> {
        let mut rows = Vec::new();
        for x in -70..101 {
            for y in [-6., -3., 3., 6.] {
                let x = x as f64 * 2.;
                rows.push(EdgeObstacle {
                    id: rows.len() as u64 + 1,
                    kind: 1,
                    material: 2,
                    flags: 1,
                    v: [x, y, -0.2, x, y, 10., 0., 0.22, 1.],
                    ..Default::default()
                });
            }
        }
        self.scene = Some(Scene::Band(rows, all));
        self.stream()
    }
    pub(crate) fn stream(&mut self) -> Result<(), String> {
        let Some(src) = &self.scene else {
            return Ok(());
        };
        // The report only identifies the dominant object per term. Freeze
        // all membership while any object carries load, including ties.
        if self
            .w
            .system::<ObstacleContact>(self.obs)
            .reports()
            .iter()
            .any(|r| r.obstacle.is_some() || r.normal > r.ground)
        {
            return Ok(());
        }
        let p = self.position();
        let xy = [p.x, p.y];
        let d = self.w.origin;
        let old: BTreeSet<_> = self.ids.iter().copied().collect();
        let mut rows: Vec<&EdgeObstacle> = vec![];
        match src {
            Scene::Mountain(package) => {
                rows.extend(
                    package
                        .obstacles_near(xy, 120.)
                        .filter(|q| old.contains(&q.id) || q.overlaps(xy, 60.)),
                );
                let mut tracks = vec![];
                let prev: BTreeSet<_> = self.track_ids.iter().copied().collect();
                let inner: BTreeSet<_> = package
                    .relief_near(xy, 60.)
                    .filter(|t| t.kind == 2)
                    .map(|t| t.id)
                    .collect();
                for t in package
                    .relief_near(xy, 120.)
                    .filter(|t| t.kind == 2 && (prev.contains(&t.id) || inner.contains(&t.id)))
                {
                    tracks.push(t);
                }
                if !tracks
                    .iter()
                    .map(|t| t.id)
                    .eq(self.track_ids.iter().copied())
                {
                    self.track_ids = tracks.iter().map(|t| t.id).collect();
                    let mut rel = Relief::Sum(tracks.iter().map(|t| t.relief()).collect());
                    rel.shift(d);
                    self.w.snow.relief = if tracks.is_empty() { Relief::None } else { rel };
                }
            }
            Scene::Band(b, all) => {
                rows.extend(b.iter().filter(|q| {
                    *all || q.overlaps(xy, if old.contains(&q.id) { 120. } else { 60. })
                }))
            }
        }
        if !rows.iter().map(|q| q.id).eq(self.ids.iter().copied()) {
            let mut obs = edge_core::obstacle::Obstacles::default();
            for q in &rows {
                obs.push(q.obstacle()?)
            }
            obs.shift(d);
            self.ids = rows.iter().map(|q| q.id).collect();
            self.w.snow.obstacles = obs;
        }
        Ok(())
    }
}
// A track has compact support and contributes zero relief height. Keep the
// complete 60/120 m roster between steps. Give Newton only those presses
// intersecting the swept ski envelope. Work in local coordinates, including
// after a shift. Non-track relief always takes the full path.
impl Runtime {
    pub(crate) fn narrow_tracks(&mut self) -> Option<(Relief, Vec3)> {
        let Relief::Sum(rows) = &self.w.snow.relief else {
            return None;
        };
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let h = self.w.h();
        for b in &self.w.bodies {
            // Extra two metres beyond each node, much more than a ski
            // element, its section, the swept imprint and a column block.
            let q = b.x + b.v * h;
            for (i, (a, z)) in [(b.x.x, q.x), (b.x.y, q.y)].into_iter().enumerate() {
                lo[i] = lo[i].min(a.min(z) - 2.);
                hi[i] = hi[i].max(a.max(z) + 2.);
            }
        }
        let mut local = Vec::new();
        for r in rows {
            let &Relief::Track {
                ax,
                ay,
                cx,
                cy,
                len,
                half_width,
                ..
            } = r
            else {
                return None;
            };
            let (bx, by) = (ax + cy * len, ay - cx * len);
            if ax.min(bx) <= hi[0] + half_width
                && ax.max(bx) >= lo[0] - half_width
                && ay.min(by) <= hi[1] + half_width
                && ay.max(by) >= lo[1] - half_width
            {
                local.push(r.clone());
            }
        }
        if local.len() == rows.len() {
            return None;
        }
        let view = match local.len() {
            0 => Relief::None,
            1 => local.pop().unwrap(),
            _ => Relief::Sum(local),
        };
        Some((
            std::mem::replace(&mut self.w.snow.relief, view),
            self.w.origin,
        ))
    }
    pub(crate) fn restore_tracks(&mut self, old: Option<(Relief, Vec3)>) {
        if let Some((mut all, origin)) = old {
            if self.w.origin != origin {
                all.shift(self.w.origin - origin);
            }
            self.w.snow.relief = all;
        }
    }
}
