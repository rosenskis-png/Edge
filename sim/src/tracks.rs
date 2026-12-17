// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
//! Presentation-only 2 cm samples of committed normal sinkage in absolute ENU.
use crate::Runtime;
use std::collections::{BTreeMap, BTreeSet};
const N: i64 = 16;
const CELL: f64 = 0.02;
const SPAN: f64 = N as f64 * CELL;
type Key = (i64, i64);
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Tile {
    pub east: i64,
    pub north: i64,
    pub depth: [f32; 256],
}
#[derive(Default)]
pub struct Tracks {
    seen: BTreeMap<Key, Tile>,
    changed: BTreeSet<Key>,
    last: Option<[f64; 2]>,
}
impl Tracks {
    pub fn update(&mut self, r: &Runtime, force: bool) {
        let centre = r.position();
        if !force
            && self
                .last
                .is_some_and(|[x, y]| (x - centre.x).abs().max((y - centre.y).abs()) < 0.25)
        {
            return;
        }
        self.last = Some([centre.x, centre.y]);
        let i = (centre.x / SPAN).floor() as i64;
        let j = (centre.y / SPAN).floor() as i64;
        let origin = r.w.origin;
        let snow = &r.w.snow;
        let mut tiles = vec![];
        for y in j - 4..=j + 4 {
            for x in i - 4..=i + 4 {
                tiles.push(Tile {
                    east: x,
                    north: y,
                    depth: [0.; 256],
                });
            }
        }
        for k in 0..snow.classes() {
            let grid = snow.columns_of(k as u8);
            if grid.tile_count() == 0 {
                continue;
            }
            let law = snow.pack_of(k as u8).column_eval_at(0., grid.last_step());
            let memory = |x: f64, y: f64, z: f64| law.swept_memory(snow.surface(x, y) - z);
            let mut reader = grid.reader_with(&memory);
            for tile in &mut tiles {
                for b in 0..N {
                    let y = ((tile.north * N + b) as f64 + 0.5) * CELL - origin.y;
                    let iy = (y / grid.cell()).floor() as i64;
                    for a in 0..N {
                        let x = ((tile.east * N + a) as f64 + 0.5) * CELL - origin.x;
                        if snow.class_at(x, y) as usize != k {
                            continue;
                        }
                        let ix = (x / grid.cell()).floor() as i64;
                        tile.depth[(b * N + a) as usize] = reader.get(ix, iy) as f32;
                    }
                }
            }
        }
        for mut tile in tiles {
            let key = (tile.east, tile.north);
            // Do not erase the last committed view of a retired core tile.
            if let Some(old) = self.seen.get(&key) {
                for (v, prev) in tile.depth.iter_mut().zip(old.depth) {
                    if *v == 0. {
                        *v = prev
                    }
                }
                if tile.depth == old.depth {
                    continue;
                }
            } else if tile.depth.iter().all(|v| *v == 0.) {
                continue;
            }
            self.seen.insert(key, tile);
            self.changed.insert(key);
        }
        self.seen.retain(|&(a, b), _| {
            self.changed.contains(&(a, b)) || ((a - i).abs() <= 6 && (b - j).abs() <= 6)
        });
    }
    pub fn count(&self) -> usize {
        self.changed.len()
    }
    pub fn drain(&mut self) -> impl Iterator<Item = Tile> + '_ {
        std::mem::take(&mut self.changed)
            .into_iter()
            .map(|k| self.seen[&k])
    }
}
