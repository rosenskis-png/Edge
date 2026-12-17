//! Regional plan-cell slope. The terrain evaluator stays in core.
use crate::World;
use edge_core::math::det;
use std::f64::consts::FRAC_PI_3;

// Convert values at thirds of an interval to cubic Bernstein ordinates.
// The two components of a bicubic patch's gradient are at most cubic on
// either axis. Their control vectors bound the norm by convexity.
fn bez([a, b, c, d]: [f64; 4]) -> [f64; 4] {
    [
        a,
        (-5. * a + 18. * b - 9. * c + 2. * d) / 6.,
        (2. * a - 9. * b + 18. * c - 5. * d) / 6.,
        d,
    ]
}
struct Search<'a> {
    w: &'a World,
    p: [f64; 2],
    r2: f64,
    best: f64,
}
impl Search<'_> {
    fn patch(&mut self, x: f64, y: f64, s: f64, depth: u32) {
        let near_x = self.p[0].clamp(x, x + s) - self.p[0];
        let near_y = self.p[1].clamp(y, y + s) - self.p[1];
        if near_x * near_x + near_y * near_y >= self.r2 || self.best >= 3. {
            return;
        }
        let mut a = [[[0.; 4]; 4]; 2];
        for j in 0..4 {
            let v = y + s * j as f64 / 3.;
            for i in 0..4 {
                let u = x + s * i as f64 / 3.;
                let (_, gx, gy) = self.w.sample(u, v);
                let dx = u - self.p[0];
                let dy = v - self.p[1];
                if dx * dx + dy * dy <= self.r2 {
                    // Positive inside this cell. At a cover-zero edge the
                    // same limiting grade is approached from covered points.
                    self.best = self.best.max(gx * gx + gy * gy);
                    if self.best >= 3. {
                        return;
                    }
                }
                a[0][j][i] = gx;
                a[1][j][i] = gy;
            }
        }
        for component in &mut a {
            for row in component.iter_mut() {
                *row = bez(*row)
            }
            for i in 0..4 {
                let col = bez(std::array::from_fn(|j| component[j][i]));
                for j in 0..4 {
                    component[j][i] = col[j];
                }
            }
        }
        let mut upper = 0_f64;
        for j in 0..4 {
            for i in 0..4 {
                let (u, v) = (a[0][j][i], a[1][j][i]);
                upper = upper.max(u * u + v * v);
            }
        }
        if upper <= self.best + 1e-12 {
            return;
        }
        // Bound the remaining disk-edge uncertainty to a sub-mm patch.
        if depth == 14 {
            self.best = self.best.max(upper);
            return;
        }
        for u in [0., s / 2.] {
            for v in [0., s / 2.] {
                self.patch(x + u, y + v, s / 2., depth + 1)
            }
        }
    }
}
impl World {
    pub(crate) fn plan_slope(&self, p: [f64; 2], radius: f64) -> f64 {
        let g = self.grid;
        let r = radius + self.objects.reach;
        let mut q = Search {
            w: self,
            p,
            r2: r * r,
            best: 0.,
        };
        if self.cover.depth(p[0], p[1]) > 0. {
            let (_, x, y) = self.sample(p[0], p[1]);
            q.best = x * x + y * y;
        }
        let range = |axis: usize, n: usize| {
            let at = |x: f64| (((x - g.origin[axis]) / g.step) as usize).min(n - 2);
            at(p[axis] - r)..=at(p[axis] + r)
        };
        let d = &self.cover.depth;
        for j in range(1, g.ny) {
            for i in range(0, g.nx) {
                // Nonnegative controls mean either the entire open patch
                // has positive cover, or every one of these 16 controls is zero.
                if !(j..j + 4).any(|y| d.z[y * d.nx + i..y * d.nx + i + 4].iter().any(|z| *z > 0.))
                {
                    continue;
                }
                q.patch(
                    g.origin[0] + i as f64 * g.step,
                    g.origin[1] + j as f64 * g.step,
                    g.step,
                    0,
                );
                if q.best >= 3. {
                    return FRAC_PI_3;
                }
            }
        }
        det::atan(libm::sqrt(q.best)).min(FRAC_PI_3)
    }
}
