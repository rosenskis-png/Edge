use edge_core::{
    math::{Mat3, Vec3, det},
    obstacle::{Obstacle, Shape},
    snow::Relief,
};
use std::collections::{HashMap, HashSet};
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EdgeObstacle {
    pub id: u64,
    pub kind: u32,
    pub material: u32,
    pub flags: u32,
    pub variant: u32,
    pub v: [f64; 9],
}
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EdgeRelief {
    pub kind: u32,
    pub id: u32,
    pub v: [f64; 7],
}
fn vec(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}
fn rectangle(x: f64, y: f64, a: f64, b: f64) -> f64 {
    libm::hypot((x.abs() - a).max(0.), (y.abs() - b).max(0.))
}
fn segment(x: f64, y: f64, a: f64, b: f64) -> f64 {
    let d = a * a + b * b;
    let t = if d == 0. {
        0.
    } else {
        ((a * x + b * y) / d).clamp(0., 1.)
    };
    libm::hypot(x - t * a, y - t * b)
}
impl EdgeObstacle {
    pub fn overlaps(&self, p: [f64; 2], radius: f64) -> bool {
        let [x, y, _, a, b, _, yaw, r, _] = self.v;
        let (u, v) = (p[0] - x, p[1] - y);
        if self.flags & 1 != 0 {
            return segment(u, v, a - x, b - y) <= radius + r;
        }
        let (s, c) = det::sincos(yaw);
        rectangle(c * u + s * v, c * v - s * u, a - r, b - r) <= radius + r
    }
    pub fn obstacle(&self) -> Result<Obstacle, String> {
        let [x, y, z, a, b, h, yaw, r, _] = self.v;
        let foot = vec(x, y, z);
        let tip = vec(a, b, h);
        let capsule = self.flags & 1 != 0;
        let shape = if capsule {
            Shape::Capsule { a: foot, b: tip, r }
        } else {
            let (s, c) = det::sincos(yaw);
            Shape::RoundedBox {
                c: foot,
                rot: Mat3::from_cols(vec(c, s, 0.), vec(-s, c, 0.), vec(0., 0., 1.)),
                half: vec(a - r, b - r, h - r),
                r,
            }
        };
        // PHYSICS REVIEW
        Ok(match (self.material, capsule) {
            (1, _) => Obstacle::rock(shape),
            (2, true) => Obstacle::tree(foot, h - z, r),
            (3, true) => Obstacle::rail(foot, tip, r),
            (3, false) => Obstacle::steel(shape),
            (4, _) => Obstacle::park_box(shape),
            // The building signs in the current package are wall-mounted boxes.
            // judgment call (physics, 2026-12-17): a building or sign is a crash; its friction is not read
            (5, false) => Obstacle::rock(shape),
            // judgment call (physics, 2026-12-17): a building or sign is a crash; its friction is not read
            (5, true) if self.kind == 6 && x == a && y == b && h > z => {
                Obstacle::tree(foot, h - z, r)
            }
            _ => return Err("unsupported material/shape".into()),
        })
    }
}
impl EdgeRelief {
    pub fn relief(&self) -> Relief {
        let [x, y, a, b, w, h, t] = self.v;
        if self.kind == 1 {
            Relief::ridges([x, y], a, w, h)
        } else {
            Relief::track([x, y], [a, b], w, h, t)
        }
    }
    pub(crate) fn overlaps(&self, p: [f64; 2], radius: f64, grid: Grid) -> bool {
        let [x, y, a, b, w, _, _] = self.v;
        if self.kind == 1 {
            let at = grid.knot(self.id);
            rectangle(p[0] - at[0], p[1] - at[1], grid.step / 2., grid.step / 2.) <= radius
        } else {
            segment(p[0] - x, p[1] - y, a - x, b - y) <= radius + w / 2.
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Grid {
    pub origin: [f64; 2],
    pub nx: usize,
    pub ny: usize,
    pub step: f64,
    pub tiles: [usize; 2],
}
impl Grid {
    pub(crate) fn knot(self, id: u32) -> [f64; 2] {
        [
            self.origin[0] + self.step * (id as usize % self.nx) as f64,
            self.origin[1] + self.step * (id as usize / self.nx) as f64,
        ]
    }
    fn cell(self, x: f64, i: usize) -> usize {
        (((x - self.origin[i]) / 256.) as usize).min(self.tiles[i] - 1)
    }
    fn tile(self, p: [f64; 2]) -> usize {
        self.cell(p[0], 0) + self.tiles[0] * self.cell(p[1], 1)
    }
}
pub(crate) struct Index<T> {
    pub bins: Vec<Vec<T>>,
    pub reach: f64,
    pub count: usize,
}
impl<T> Index<T> {
    fn new(n: usize) -> Self {
        Self {
            bins: (0..n).map(|_| Vec::new()).collect(),
            reach: 0.,
            count: 0,
        }
    }
    fn insert(&mut self, k: usize, r: f64, v: T) {
        self.bins[k].push(v);
        self.count += 1;
        self.reach = self.reach.max(r);
    }
    pub fn candidates(&self, g: Grid, [x, y]: [f64; 2], radius: f64) -> impl Iterator<Item = &T> {
        let d = radius + self.reach;
        (g.cell(y - d, 1)..=g.cell(y + d, 1)).flat_map(move |j| {
            (g.cell(x - d, 0)..=g.cell(x + d, 0))
                .flat_map(move |i| self.bins[i + j * g.tiles[0]].iter())
        })
    }
}
fn word(raw: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(raw[4 * i..4 * i + 4].try_into().unwrap())
}
fn doubles<const N: usize>(raw: &[u8]) -> [f64; N] {
    std::array::from_fn(|k| f64::from_le_bytes(raw[k * 8..k * 8 + 8].try_into().unwrap()))
}
fn batches(
    raw: &[u8],
    n: usize,
    width: usize,
    mut parse: impl FnMut(usize, &[u8]) -> Result<(), String>,
) -> Result<(), String> {
    let off = 4 * (n + 1);
    if raw.len() < off || word(raw, 0) != 0 || off + width * word(raw, n) as usize != raw.len() {
        return Err("invalid prefix/size".into());
    }
    for k in 0..n {
        let (l, r) = (word(raw, k) as usize, word(raw, k + 1) as usize);
        if l > r || r > word(raw, n) as usize {
            return Err(format!("bad tile offsets {k}"));
        }
        for (j, v) in raw[off + l * width..off + r * width]
            .chunks_exact(width)
            .enumerate()
        {
            parse(k, v).map_err(|e| format!("record {} {e}", l + j))?
        }
    }
    Ok(())
}
pub(crate) fn obstacles(raw: &[u8], g: Grid, version: u32) -> Result<Index<EdgeObstacle>, String> {
    let n = g.tiles[0] * g.tiles[1];
    let mut index = Index::new(n);
    let mut seen = HashSet::new();
    batches(raw, n, if version == 1 { 88 } else { 104 }, |k, row| {
        let kind = word(row, 0);
        let flags = word(row, 1);
        let variant = word(row, 3);
        let v = doubles(&row[16..]);
        let [x, y, z, a, b, c, _, r, _] = v;
        if !v.iter().all(|x| x.is_finite()) {
            return Err("non-finite position or parameters".into());
        }
        if !(1..=6).contains(&kind) || k != g.tile([x, y]) {
            return Err("unknown kind or wrong anchor tile".into());
        }
        let (id, material) = if version == 2 {
            if word(row, 25) != 0 {
                return Err("reserved bits".into());
            }
            (
                u64::from_le_bytes(row[88..96].try_into().unwrap()),
                word(row, 24),
            )
        } else {
            // v1 had no IDs. Legacy on-disk centre and kind, independent of row order.
            let mut h = 14695981039346656037u64;
            for w in [
                kind,
                (x * 1000.).round() as i32 as u32,
                (y * 1000.).round() as i32 as u32,
                (flags >> 2) & 1,
            ] {
                for u in w.to_le_bytes() {
                    h = (h ^ u as u64).wrapping_mul(1099511628211)
                }
            }
            (
                h,
                match kind {
                    1 => 2,
                    2 => 1,
                    3 | 4 => 3,
                    6 if variant != 100 => 4,
                    _ => 5,
                },
            )
        };
        if id == 0 || !seen.insert(id) {
            return Err("zero or duplicate stable ID".into());
        }
        if !(1..=5).contains(&material) {
            return Err("unknown material".into());
        }
        let cap = flags & 1 != 0;
        if r <= 0.
            || if cap {
                (a == x && b == y && c == z) || (material == 2 && (a != x || b != y || c <= z))
            } else {
                a <= r || b <= r || c <= r || material == 2
            }
        {
            return Err("non-positive size or invalid shape".into());
        }
        let reach = if cap {
            libm::hypot(a - x, b - y) + r
        } else {
            libm::hypot(a, b)
        };
        if !reach.is_finite() {
            return Err("non-finite reach".into());
        }
        index.insert(
            k,
            reach,
            EdgeObstacle {
                id,
                kind,
                material,
                flags,
                variant,
                v,
            },
        );
        Ok(())
    })?;
    Ok(index)
}
pub(crate) fn relief(raw: &[u8], g: Grid) -> Result<Index<EdgeRelief>, String> {
    let n = g.tiles[0] * g.tiles[1];
    let mut index = Index::new(n);
    let mut seen = HashMap::new();
    batches(raw, n, 64, |_, row| {
        let kind = word(row, 0);
        let id = word(row, 1);
        let v = doubles(&row[8..]);
        let [x, y, a, b, w, h, _] = v;
        if !v.iter().all(|x| x.is_finite()) || w <= 0. || h < 0. || !(1..=2).contains(&kind) {
            return Err("invalid relief values".into());
        }
        if let Some(old) = seen.insert((kind, id), v) {
            if old != v {
                return Err("conflicting duplicated feature".into());
            }
            return Ok(());
        }
        let (p, reach) = if kind == 1 {
            if id as usize >= g.nx * g.ny {
                return Err("invalid ridge knot".into());
            }
            (g.knot(id), g.step)
        } else {
            let len = libm::hypot(a - x, b - y);
            if len == 0. || !len.is_finite() {
                return Err("bad track length".into());
            }
            ([x, y], len + w / 2.)
        };
        index.insert(g.tile(p), reach, EdgeRelief { kind, id, v });
        Ok(())
    })?;
    Ok(index)
}
