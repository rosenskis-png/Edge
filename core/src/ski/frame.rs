//! The snow's frame under a ski on a uniform slope (decision 0024): the
//! column contact computes there, with the snow level and its columns
//! vertical.

use crate::math::{Mat3, Real, Vec3};
use crate::snow::terrain::Terrain;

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
        if gx == 0.0 && gy == 0.0 {
            return None;
        }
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
        Some(Frame { r, rt: r.transpose(), o: *origin, a, ai, nz: n.z })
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
    /// The plan point of the anchor whose axis passes through frame point q.
    #[inline]
    pub fn plan(&self, q: Vec3) -> [f64; 2] {
        [self.o.x + self.ai[0][0] * q.x + self.ai[0][1] * q.y, self.o.y + self.ai[1][0] * q.x + self.ai[1][1] * q.y]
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
    }
}
