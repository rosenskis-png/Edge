//! Dense 6×6 blocks for the block-sparse solver (one block per body:
//! 3 translational + 3 rotational degrees of freedom).

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat6 {
    pub m: [[f64; 6]; 6],
}

pub type Vec6 = [f64; 6];

impl Default for Mat6 {
    fn default() -> Self {
        Self::ZERO
    }
}

impl Mat6 {
    pub const ZERO: Self = Self { m: [[0.0; 6]; 6] };

    pub fn identity() -> Self {
        let mut r = Self::ZERO;
        for i in 0..6 {
            r.m[i][i] = 1.0;
        }
        r
    }
    pub fn add_assign(&mut self, o: &Self) {
        for i in 0..6 {
            for j in 0..6 {
                self.m[i][j] += o.m[i][j];
            }
        }
    }
    pub fn scaled(&self, s: f64) -> Self {
        let mut r = *self;
        for row in r.m.iter_mut() {
            for x in row.iter_mut() {
                *x *= s;
            }
        }
        r
    }
    pub fn mul(&self, o: &Self) -> Self {
        let mut r = Self::ZERO;
        for i in 0..6 {
            for k in 0..6 {
                let a = self.m[i][k];
                if a == 0.0 {
                    continue;
                }
                for j in 0..6 {
                    r.m[i][j] += a * o.m[k][j];
                }
            }
        }
        r
    }
    /// [`Self::mul`] without its skip of zero entries: the same result (a
    /// skipped term only adds a zero to a sum that starts at +0), faster on
    /// dense blocks.
    pub fn mul_dense(&self, o: &Self) -> Self {
        let mut r = Self::ZERO;
        for i in 0..6 {
            for k in 0..6 {
                let a = self.m[i][k];
                for j in 0..6 {
                    r.m[i][j] += a * o.m[k][j];
                }
            }
        }
        r
    }
    pub fn mul_vec(&self, v: &Vec6) -> Vec6 {
        let mut r = [0.0; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..6 {
                s += self.m[i][j] * v[j];
            }
            r[i] = s;
        }
        r
    }
}

/// LU factorization with partial pivoting of a 6×6 block.
#[derive(Clone, Copy, Debug)]
pub struct Lu6 {
    lu: [[f64; 6]; 6],
    piv: [usize; 6],
}

impl Lu6 {
    /// Returns `None` if the block is numerically singular.
    pub fn factor(a: &Mat6) -> Option<Self> {
        let mut lu = a.m;
        let mut piv = [0, 1, 2, 3, 4, 5];
        // The largest |entry|, as six independent column maxima (max is
        // exact, so the order does not change the result; one 36-long chain
        // of maxima was a third of this function's time).
        let mut cm = [0.0f64; 6];
        for row in &lu {
            for c in 0..6 {
                cm[c] = cm[c].max(row[c].abs());
            }
        }
        let scale = cm.iter().fold(0.0f64, |m, &x| m.max(x));
        if scale == 0.0 {
            return None;
        }
        for k in 0..6 {
            let mut p = k;
            let mut best = lu[k][k].abs();
            for i in (k + 1)..6 {
                if lu[i][k].abs() > best {
                    best = lu[i][k].abs();
                    p = i;
                }
            }
            if best <= 1e-14 * scale {
                return None;
            }
            if p != k {
                lu.swap(p, k);
                piv.swap(p, k);
            }
            let inv = 1.0 / lu[k][k];
            for i in (k + 1)..6 {
                let f = lu[i][k] * inv;
                lu[i][k] = f;
                if f != 0.0 {
                    for j in (k + 1)..6 {
                        lu[i][j] -= f * lu[k][j];
                    }
                }
            }
        }
        Some(Self { lu, piv })
    }
    pub fn solve_vec(&self, b: &Vec6) -> Vec6 {
        let mut x = [0.0; 6];
        for i in 0..6 {
            x[i] = b[self.piv[i]];
        }
        for i in 0..6 {
            for j in 0..i {
                x[i] -= self.lu[i][j] * x[j];
            }
        }
        for i in (0..6).rev() {
            for j in (i + 1)..6 {
                x[i] -= self.lu[i][j] * x[j];
            }
            x[i] /= self.lu[i][i];
        }
        x
    }
    /// A⁻¹·B for a block B: [`Self::solve_vec`] on every column at once,
    /// row by row (each entry sees the same operations in the same order).
    pub fn solve_mat(&self, b: &Mat6) -> Mat6 {
        let mut x = [[0.0; 6]; 6];
        for i in 0..6 {
            x[i] = b.m[self.piv[i]];
        }
        for i in 0..6 {
            for j in 0..i {
                let (l, xj) = (self.lu[i][j], x[j]);
                for c in 0..6 {
                    x[i][c] -= l * xj[c];
                }
            }
        }
        for i in (0..6).rev() {
            for j in (i + 1)..6 {
                let (u, xj) = (self.lu[i][j], x[j]);
                for c in 0..6 {
                    x[i][c] -= u * xj[c];
                }
            }
            let d = self.lu[i][i];
            for c in 0..6 {
                x[i][c] /= d;
            }
        }
        Mat6 { m: x }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lu_solves() {
        let mut a = Mat6::ZERO;
        for i in 0..6 {
            for j in 0..6 {
                a.m[i][j] = ((i * 7 + j * 3) % 5) as f64 + if i == j { 6.0 } else { 0.0 };
            }
        }
        let b = [1.0, -2.0, 3.0, 0.5, 4.0, -1.0];
        let x = Lu6::factor(&a).unwrap().solve_vec(&b);
        let r = a.mul_vec(&x);
        for i in 0..6 {
            assert!((r[i] - b[i]).abs() < 1e-12);
        }
    }
}
