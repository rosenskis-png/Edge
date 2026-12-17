//! The snow's frame under a ski (decision 0024): a uniform slope's own, or
//! on curved terrain an element's. The column contact computes there, with
//! the snow level (on a plane) or nearly so, and its columns vertical.

use crate::math::{Mat3, Real, Vec3};
use crate::snow::terrain::Terrain;

/// The depth [`Frame::plan_depth`] gives a point it cannot place (0029):
/// 1 m above the surface, out of every contact's reach.
pub const NO_DEPTH: f64 = -1.0;

/// A rotation R taking the terrain's unit normal n to z, about a point o
/// of the surface. A column keeps its place on the world's plan grid
/// (anchor s = (x, y, z₀(x, y))), and its axis is n: in the frame the
/// anchors lie on z = 0 and the axes are vertical, so a face that faces
/// the snow along n is a graph over the frame's plane however steep the
/// slope, and the contact's passes run there as on flat snow.
///
/// On a plane the anchors' frame positions are an affine map of their plan
/// positions, (x', y') = A·(x − o_x, y − o_y), and the anchor under a frame
/// point q (where its axis meets the surface) is P(q) = o_xy + A⁻¹·q_xy:
/// the faces are rasterized on the plan grid through P.
///
/// On curved terrain (stage 3) each element takes the frame of the normal
/// under its centre at the step's guess ([`Frame::at`]): an anchor's frame
/// position R·(s − o) then has a height z' over the frame's plane, and a
/// point's depth along n and its anchor come from a Newton solve on the
/// terrain ([`Frame::plan_depth`]).
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// World to frame, and its transpose.
    r: Mat3,
    rt: Mat3,
    o: Vec3,
    a: [[f64; 2]; 2],
    ai: [[f64; 2]; 2],
    /// n_z: a column's cross-section across its axis, its anchor's share of
    /// the surface, is c²/n_z.
    pub nz: f64,
    /// The axis n, in the world.
    n: Vec3,
    /// A uniform slope's frame (the anchor map is affine, the surface is
    /// z' = 0); otherwise an element's on curved terrain.
    pub affine: bool,
}

impl Frame {
    /// The frame of a sloping plane; `None` on level ground (the contact
    /// then computes in world coordinates, bit for bit as before) and on
    /// curved terrain (0024 stage 3).
    pub fn of(terrain: &Terrain) -> Option<Frame> {
        let Terrain::Slope { origin, .. } = terrain else {
            return None;
        };
        if !terrain.is_affine() {
            return None;
        }
        let (gx, gy): (f64, f64) = terrain.gradient(origin.x, origin.y);
        Self::build(gx, gy, *origin, true)
    }
    /// An element's frame on curved terrain: the normal under plan point
    /// (x, y), about the surface point there; `None` where the surface is
    /// level (the world's frame). On a uniform slope [`Frame::of`] is the
    /// one used (its closed forms); this one computes as on curved terrain.
    pub fn at(terrain: &Terrain, x: f64, y: f64) -> Option<Frame> {
        let (gx, gy): (f64, f64) = terrain.gradient(x, y);
        Self::build(gx, gy, Vec3::new(x, y, terrain.height(x, y)), false)
    }
    fn build(gx: f64, gy: f64, origin: Vec3, affine: bool) -> Option<Frame> {
        if gx == 0.0 && gy == 0.0 {
            return None;
        }
        let origin = &origin;
        let n = Vec3::new(-gx, -gy, 1.0);
        let n = n * (1.0 / n.norm());
        // R·n = z (Rodrigues): R = I + [v]× + [v]×²/(1 + c), v = n × z,
        // c = n·z. No angle is formed.
        let v = Vec3::new(n.y, -n.x, 0.0);
        let k = 1.0 / (1.0 + n.z);
        let vx = Mat3::from_cols(Vec3::new(0.0, v.z, -v.y), Vec3::new(-v.z, 0.0, v.x), Vec3::new(v.y, -v.x, 0.0));
        let vx2 = vx.mul(&vx);
        let mut r = Mat3::identity();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] += vx.m[i][j] + vx2.m[i][j] * k;
            }
        }
        let a: [[f64; 2]; 2] = [[r.m[0][0] + r.m[0][2] * gx, r.m[0][1] + r.m[0][2] * gy], [r.m[1][0] + r.m[1][2] * gx, r.m[1][1] + r.m[1][2] * gy]];
        let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
        let ai = [[a[1][1] / det, -a[0][1] / det], [-a[1][0] / det, a[0][0] / det]];
        Some(Frame { r, rt: r.transpose(), o: *origin, a, ai, nz: n.z, n, affine })
    }
    /// A world point in the frame.
    #[inline]
    pub fn point(&self, p: Vec3) -> Vec3 {
        self.r.mul_vec(p - self.o)
    }
    /// A world direction (or rotation's columns) in the frame.
    #[inline]
    pub fn dir<T: Real>(&self, v: Vec3<T>) -> Vec3<T> {
        Mat3::<T>::cst(&self.r).mul_vec(v)
    }
    /// A frame direction in the world.
    #[inline]
    pub fn dir_back<T: Real>(&self, v: Vec3<T>) -> Vec3<T> {
        Mat3::<T>::cst(&self.rt).mul_vec(v)
    }
    /// A frame point in the world.
    #[inline]
    pub fn point_back(&self, p: Vec3) -> Vec3 {
        self.rt.mul_vec(p) + self.o
    }
    /// A frame point in the world, over T.
    #[inline]
    pub fn point_back_t<T: Real>(&self, p: Vec3<T>) -> Vec3<T> {
        Mat3::<T>::cst(&self.rt).mul_vec(p) + Vec3::cst(self.o)
    }
    /// A world rotation in the frame (R·r).
    #[inline]
    pub fn rot(&self, m: &Mat3) -> Mat3 {
        self.r.mul(m)
    }
    /// The frame position (x', y') of the anchor of plan point (x, y); its
    /// height there is 0.
    #[inline]
    pub fn anchor(&self, x: f64, y: f64) -> (f64, f64) {
        let (dx, dy) = (x - self.o.x, y - self.o.y);
        (self.a[0][0] * dx + self.a[0][1] * dy, self.a[1][0] * dx + self.a[1][1] * dy)
    }
    /// The plan point of the anchor whose axis passes through frame point q
    /// (a uniform slope's frame).
    #[inline]
    pub fn plan(&self, q: Vec3) -> [f64; 2] {
        [self.o.x + self.ai[0][0] * q.x + self.ai[0][1] * q.y, self.o.y + self.ai[1][0] * q.x + self.ai[1][1] * q.y]
    }
    /// The frame position of the anchor of plan point (x, y), the surface
    /// there at height `z0`: its height z' is 0 on a uniform slope.
    #[inline]
    pub fn anchor3(&self, x: f64, y: f64, z0: f64) -> Vec3 {
        self.r.mul_vec(Vec3::new(x, y, z0) - self.o)
    }
    /// Column (x, y)'s position in the frame: its anchor on the surface,
    /// at z' = 0 on a uniform slope ([`Frame::anchor`]), else at its height
    /// over the frame's plane ([`Frame::anchor3`]).
    #[inline]
    pub fn column(&self, x: f64, y: f64, terrain: &Terrain) -> (f64, f64, f64) {
        if self.affine {
            let (ax, ay) = self.anchor(x, y);
            (ax, ay, 0.0)
        } else {
            let q = self.anchor3(x, y, terrain.height(x, y));
            (q.x, q.y, q.z)
        }
    }
    /// The plan point of the anchor whose axis passes through frame point
    /// q, and q's depth below it along the axis (+ below the surface). On a
    /// uniform slope P(q) and −q_z; on curved terrain, Newton along n from
    /// the world point to the surface, its first step from q itself (a
    /// plane's answer). It stops after a correction under 1 nm: the error
    /// left is then about κ·dt²/2, below 10⁻¹⁸ m on the suite's sharpest
    /// crest. At most 16 iterations, deterministic either way.
    pub fn plan_depth(&self, q: Vec3, terrain: &Terrain) -> ([f64; 2], f64) {
        self.plan_depth_from(q, terrain, 0.0)
    }
    /// [`Self::plan_depth`] from the estimate `t0` of the depth (a nearby
    /// point's, carried along: one evaluation then usually confirms it).
    pub fn plan_depth_from(&self, q: Vec3, terrain: &Terrain, t0: f64) -> ([f64; 2], f64) {
        if self.affine {
            return (self.plan(q), -q.z);
        }
        let w = self.point_back(q);
        let n = self.n;
        let mut t = t0;
        let mut last = f64::INFINITY;
        for _ in 0..16 {
            let (px, py) = (w.x + t * n.x, w.y + t * n.y);
            let (h, gx, gy) = terrain.height_gradient(px, py);
            let g = h - (w.z + t * n.z);
            let dg = gx * n.x + gy * n.y - n.z;
            if dg == 0.0 || !dg.is_finite() {
                break;
            }
            let dt = -g / dg;
            t += dt;
            last = dt.abs();
            if last <= 1e-9 {
                break;
            }
        }
        // No answer (the last correction still over 10 µm: the axis grazes
        // or misses the surface, a frame far from the surface's own normal
        // past a lip, 0029: there it fires only on points in the air): the
        // point reads as far above the snow, out of contact, never as deep
        // in it.
        if last > 1e-5 || !t.is_finite() {
            return ([w.x, w.y], NO_DEPTH);
        }
        ([w.x + t * n.x, w.y + t * n.y], t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::det;

    #[test]
    fn slope_frame() {
        let al = 0.6;
        let t = Terrain::slope(Vec3::new(1.0, 2.0, 3.0), al, vec![]);
        let f = Frame::of(&t).expect("frame");
        // The normal goes to z, a surface point to z = 0, and P inverts
        // the anchor map.
        let n = Vec3::new(-det::sin(al), 0.0, det::cos(al));
        let z = f.dir(n);
        assert!((z - Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-15);
        let (x, y) = (4.0, -1.5);
        let s = Vec3::new(x, y, t.height(x, y));
        let sf = f.point(s);
        assert!(sf.z.abs() < 1e-14);
        let (ax, ay) = f.anchor(x, y);
        assert!((ax - sf.x).abs() < 1e-14 && (ay - sf.y).abs() < 1e-14);
        let p = f.plan(sf + Vec3::new(0.0, 0.0, 0.3));
        assert!((p[0] - x).abs() < 1e-14 && (p[1] - y).abs() < 1e-14);
        assert!((f.nz - det::cos(al)).abs() < 1e-15);
        assert!(Frame::of(&Terrain::slope(Vec3::ZERO, 0.0, vec![])).is_none());
        // The slope's plan_depth is the closed form.
        let (pp, d) = f.plan_depth(sf + Vec3::new(0.0, 0.0, -0.01), &t);
        assert!((pp[0] - x).abs() < 1e-14 && (d - 0.01).abs() < 1e-15);
    }

    #[test]
    fn curved_frame() {
        use crate::snow::terrain::Wave;
        let t = Terrain::slope(Vec3::ZERO, 0.4, vec![Wave { amplitude: 0.3, kx: 1.1, ky: 0.7, phase: 0.2 }]);
        let (x, y) = (0.8, -0.3);
        let f = Frame::at(&t, x, y).expect("frame");
        assert!(!f.affine);
        // The normal goes to z, the origin is on the surface.
        assert!((f.dir(t.normal(x, y)) - Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-14);
        assert!(f.anchor3(x, y, t.height(x, y)).norm() < 1e-14);
        // A point 5 mm below the surface along n, beside the origin: its
        // depth and anchor back.
        let (xs, ys) = (0.85, -0.27);
        let s = Vec3::new(xs, ys, t.height(xs, ys));
        let n = f.dir_back(Vec3::new(0.0, 0.0, 1.0));
        let (pp, d) = f.plan_depth(f.point(s - n * 0.005), &t);
        assert!((d - 0.005).abs() < 1e-12, "depth {d}");
        assert!((pp[0] - xs).abs() < 1e-12 && (pp[1] - ys).abs() < 1e-12);
        assert!(Frame::at(&Terrain::flat(0.2), x, y).is_none());
    }
}
