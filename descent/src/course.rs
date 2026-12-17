//! Course adapter for a height field in metres. No contact model changes.
//! The input is an immutable scene export. Geometry and game rules live here.
use crate::{
    Run, SIZE,
    single::{Config, Single, Yaw},
};
use edge_core::{
    math::Vec3,
    snow::{HeightField, Terrain},
};
use std::sync::Arc;

#[derive(Debug, Clone, Copy)]
struct Obstacle {
    kind: u32,
    x: f64,
    s: f64,
    z: f64,
    dx: f64,
    ds: f64,
    radius: f64,
    height: f64,
}
fn distance2(x: f64, y: f64, dx: f64, dy: f64) -> f64 {
    let t = ((x * dx + y * dy) / (dx * dx + dy * dy).max(1e-16)).clamp(0., 1.);
    (x - dx * t).powi(2) + (y - dy * t).powi(2)
}
impl Obstacle {
    // The trunk, snag or log is a capsule in plan view. Check the swept
    // segments, including end caps, and reject buried objects above/below.
    fn hits(self, a: (f64, f64), b: (f64, f64), r: f64) -> bool {
        let (x, y) = (self.x - self.dx - a.0, self.s - self.ds - a.1);
        let (u, v) = (2. * self.dx, 2. * self.ds);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let limit = (self.radius + r).powi(2);
        if distance2(x, y, dx, dy) <= limit
            || distance2(x + u, y + v, dx, dy) <= limit
            || distance2(-x, -y, u, v) <= limit
            || distance2(dx - x, dy - y, u, v) <= limit
        {
            return true;
        }
        let cross = dx * v - dy * u;
        cross.abs() > 1e-12
            && (0.0..=1.).contains(&((x * v - y * u) / cross))
            && (0.0..=1.).contains(&((x * dy - y * dx) / cross))
    }
}

pub(crate) struct Course {
    surface: Terrain,
    guide: Vec<f64>,
    obstacles: Vec<Obstacle>,
    origin: f64,
    reach: f64,
    spacing: f64,
    x0: f64,
    s0: f64,
    finish: f64,
    speed: f64,
    yaw: f64,
}

impl Course {
    pub fn read(buf: &[u8]) -> Option<Self> {
        if buf.len() < 88 || &buf[..8] != b"EDGEMTN2" {
            return None;
        }
        let word = |k| u32::from_le_bytes(buf[k..k + 4].try_into().unwrap()) as usize;
        let float = |k| f32::from_le_bytes(buf[k..k + 4].try_into().unwrap()) as f64;
        let real = |k| f64::from_le_bytes(buf[k..k + 8].try_into().unwrap());
        let (nx, ny, count) = (word(8), word(12), word(16));
        if !(4..=8192).contains(&nx)
            || !(4..=8192).contains(&ny)
            || count > 100_000
            || 88 + 36 * count + 4 * (nx + nx * ny) != buf.len()
        {
            return None;
        }
        let [spacing, origin, east, s0, x0, finish, speed, yaw] =
            [24, 32, 40, 48, 56, 64, 72, 80].map(real);
        if ![spacing, origin, east, s0, x0, finish, speed, yaw]
            .iter()
            .all(|v| v.is_finite())
            || !(0.03..=5.).contains(&spacing)
            || !(0.1..=45.).contains(&speed)
            || origin + 2. * spacing > s0
            || s0 >= finish
            || finish > origin + (nx - 2) as f64 * spacing
            || x0 > east - 2. * spacing
            || x0 < east - (ny - 2) as f64 * spacing
        {
            return None;
        }
        let mut obstacles = Vec::with_capacity(count);
        for i in 0..count {
            let k = 88 + i * 36;
            let kind = word(k) as u32;
            let values = [4, 8, 12, 16, 20, 24, 28, 32].map(|p| float(k + p));
            let [x, s, z, rot, scale, half, radius, height] = values;
            if !matches!(kind,0..=2|5..=8)
                || !values.iter().all(|v| v.is_finite())
                || !(0.001..=20.).contains(&scale)
                || !(0.0..=50.).contains(&half)
                || !(0.001..=20.).contains(&radius)
                || !(0.001..=80.).contains(&height)
            {
                return None;
            }
            obstacles.push(Obstacle {
                kind,
                x,
                s,
                z,
                dx: rot.cos() * half,
                ds: rot.sin() * half,
                radius,
                height,
            });
        }
        obstacles.sort_by(|a, b| a.s.total_cmp(&b.s));
        let offset = 88 + 36 * count;
        let guide: Vec<_> = (0..nx).map(|i| float(offset + 4 * i)).collect();
        let heights: Vec<_> = (0..nx * ny).map(|i| float(offset + 4 * (nx + i))).collect();
        if !heights
            .iter()
            .chain(&guide)
            .all(|v| v.is_finite() && v.abs() < 1e5)
        {
            return None;
        }
        let surface = Terrain::field(
            Vec3::new(origin - s0, x0 - east, 0.),
            Arc::new(HeightField::new(nx, ny, spacing, heights)),
        );
        let reach = obstacles
            .iter()
            .map(|o| o.radius + o.ds.abs())
            .fold(0_f64, f64::max);
        Some(Self {
            reach,
            surface,
            guide,
            obstacles,
            origin,
            spacing,
            x0,
            s0,
            finish,
            speed,
            yaw,
        })
    }
    pub fn start(&self) -> Result<Run, String> {
        let sim = Single::on_terrain(
            Config {
                race_ski: false,
                slope: 0.,
                speed: self.speed,
                traverse: self.yaw.to_radians(),
                yaw: Yaw::Player,
                spring: 45.,
                ..Config::default()
            },
            self.surface.clone(),
        )?;
        Ok(Run {
            sim,
            assist: true,
            frame: [0.; SIZE],
        })
    }
    pub fn pos(&self, f: &[f64; SIZE]) -> (f64, f64) {
        (self.x0 - f[12], self.s0 + f[11])
    }
    fn ground(&self, x: f64, s: f64) -> f64 {
        self.surface.height(s - self.s0, self.x0 - x)
    }
    pub fn steer(&self, f: &[f64; SIZE], edge: &mut f64, pivot: &mut f64) {
        if f[0] == 0. {
            return;
        }
        let (x, s) = self.pos(f);
        let p = ((s + 5.5 - self.origin) / self.spacing).clamp(0., (self.guide.len() - 1) as f64);
        let i = (p as usize).min(self.guide.len() - 2);
        let path = self.guide[i] + (p - i as f64) * (self.guide[i + 1] - self.guide[i]);
        let angle = (((x - path) / 5.5).atan().to_degrees() - f[9] + 180.).rem_euclid(360.) - 180.;
        let weight = 1. - edge.abs().max(pivot.abs());
        *edge = (*edge + weight * (0.04 * angle).clamp(-1., 1.)).clamp(-1., 1.);
        *pivot = (*pivot + weight * (0.01 * angle).clamp(-1., 1.)).clamp(-1., 1.);
    }
    fn contact(&self, prev: (f64, f64), f: &[f64; SIZE]) -> u32 {
        let (x, s) = self.pos(f);
        let dir = (f[9] + f[10]).to_radians();
        let (sin, cos) = dir.sin_cos();
        let (dx, ds) = (-sin, cos);
        let middle = f[39 + 7 * 4];
        let reach = self.reach + 1.3;
        let k = self
            .obstacles
            .partition_point(|v| v.s < prev.1.min(s) - reach);
        for object in &self.obstacles[k..] {
            if object.s > prev.1.max(s) + reach {
                break;
            }
            if (object.x - x).abs() > 1.3 + object.radius + object.dx.abs() + (prev.0 - x).abs() {
                continue;
            }
            if object.z + object.height < middle - 0.035 || object.z > middle + 1.75 {
                continue;
            }
            let mut contact = object.hits(prev, (x, s), 0.265);
            // Narrow tests along the two ski bases. Retain space between the tips.
            if !contact {
                for d in [-0.163, 0.163] {
                    let u = x + d * ds;
                    let v = s - d * dx;
                    if object.hits(
                        (u - dx * 0.74, v - ds * 0.74),
                        (u + dx * 0.93, v + ds * 0.93),
                        0.056,
                    ) {
                        contact = true;
                        break;
                    }
                }
            }
            if contact {
                return match object.kind {
                    0 => 5,
                    1 | 2 => 6,
                    _ => 7,
                };
            }
        }
        0
    }
    pub fn telemetry(&self, prev: (f64, f64), f: &[f64; SIZE], out: &mut [f64]) {
        let (x, s) = self.pos(f);
        let impact = self.contact(prev, f);
        let status = if impact != 0 {
            impact
        } else if f[27] != 0. {
            3
        } else if s >= self.finish {
            1
        } else if f[8] < 0.60 {
            4
        } else {
            0
        };
        out[..6].copy_from_slice(&[x, s, self.s0, self.finish, status as f64, self.ground(x, s)]);
        let dir = (f[9] + f[10]).to_radians();
        let (sn, cs) = dir.sin_cos();
        for (i, d) in [-0.163, 0.163].iter().enumerate() {
            let h = |a: f64| self.ground(x + d * cs - a * sn, s + d * sn + a * cs);
            out[6 + i * 2] = 0.42 * h(0.) + 0.29 * (h(-0.51) + h(0.51));
            out[7 + i * 2] = ((h(0.67) - h(-0.67)) / 1.34).atan().to_degrees();
        }
        out[10] = ((out[8] - out[6]) / 0.326).atan().to_degrees();
        // Additional height over the terrain during unloads. Avoid double-counting
        // the centimetres of camber in the centre of the ski.
        out[11] = (f[39 + 7 * 4] - out[5] - 0.024).max(0.);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn capsule_handles_caps_crossing_and_a_clear_near_miss() {
        let p = Obstacle {
            kind: 0,
            x: 0.,
            s: 0.,
            z: 0.,
            dx: 0.,
            ds: 0.,
            radius: 0.15,
            height: 10.,
        };
        assert!(p.hits((-2., 0.), (2., 0.), 0.25));
        assert!(p.hits((0.39, 0.), (0.39, 0.), 0.25));
        assert!(!p.hits((-0.41, -1.), (-0.41, 1.), 0.25));
        let log = Obstacle { dx: 1.2, ..p };
        assert!(log.hits((0., -1.), (0., 1.), 0.05));
        assert!(log.hits((1.3, -1.), (1.3, 1.), 0.05));
        assert!(!log.hits((1.42, -1.), (1.42, 1.), 0.05));
    }
    #[test]
    fn incomplete_file_is_rejected() {
        assert!(Course::read(b"EDGEMTN2").is_none());
        let mut buf = [0_u8; 88];
        buf[..8].copy_from_slice(b"EDGEMTN2");
        assert!(Course::read(&buf).is_none());
    }
}
