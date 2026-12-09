//! Block-sparse LU with 6×6 blocks (one block row per dynamic body).
//!
//! The sparsity pattern comes from which bodies share force terms. The
//! elimination order is minimum degree with lowest-index tie-breaking,
//! computed once per topology, so factorization is deterministic. Pivoting
//! happens only inside diagonal blocks: the step matrix is mass plus
//! stiffness/damping, which is block-diagonally dominant in practice; a
//! numerically singular diagonal block is reported, never patched.

use crate::math::{Lu6, Mat6, Vec6};
use std::collections::BTreeSet;

#[derive(Clone, Debug)]
pub struct Pattern {
    n: usize,
    /// Variable at each elimination position, and the inverse.
    order: Vec<usize>,
    pos: Vec<usize>,
    /// For each position: sorted positions > it that it couples to after fill.
    upper: Vec<Vec<usize>>,
    /// For each row position: sorted (col position, block index).
    rows: Vec<Vec<(usize, usize)>>,
    nblocks: usize,
    /// Block indices for [`BlockMatrix::factor`] and [`BlockMatrix::solve`],
    /// per position k: the diagonal block; (k, j) and (j, k) for each j in
    /// `upper[k]`; and (i, j) for each pair of them, row-major.
    diag_idx: Vec<usize>,
    right: Vec<Vec<usize>>,
    below: Vec<Vec<usize>>,
    pairs: Vec<Vec<usize>>,
}

impl Pattern {
    /// `edges`: pairs of variables that share at least one term.
    pub fn new(n: usize, edges: &[(usize, usize)]) -> Self {
        let mut adj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
        for &(a, b) in edges {
            if a != b {
                adj[a].insert(b);
                adj[b].insert(a);
            }
        }
        // Minimum-degree elimination on the (filling) graph.
        let mut g = adj.clone();
        let mut done = vec![false; n];
        let mut order = Vec::with_capacity(n);
        for _ in 0..n {
            let v = (0..n).filter(|&v| !done[v]).min_by_key(|&v| (g[v].len(), v)).expect("variables remain");
            done[v] = true;
            order.push(v);
            let nb: Vec<usize> = g[v].iter().copied().collect();
            for &a in &nb {
                g[a].remove(&v);
                for &b in &nb {
                    if a != b {
                        g[a].insert(b);
                    }
                }
            }
            g[v].clear();
        }
        let mut pos = vec![0; n];
        for (k, &v) in order.iter().enumerate() {
            pos[v] = k;
        }
        // Symbolic factorization in positions.
        let mut padj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
        for v in 0..n {
            for &u in &adj[v] {
                padj[pos[v]].insert(pos[u]);
            }
        }
        let mut upper: Vec<Vec<usize>> = vec![Vec::new(); n];
        for k in 0..n {
            let up: Vec<usize> = padj[k].iter().copied().filter(|&j| j > k).collect();
            for &a in &up {
                for &b in &up {
                    if a != b {
                        padj[a].insert(b);
                    }
                }
            }
            upper[k] = up;
        }
        let mut rows: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
        let mut nblocks = 0;
        for (k, row) in rows.iter_mut().enumerate() {
            let mut cols: Vec<usize> = padj[k].iter().copied().collect();
            cols.push(k);
            cols.sort_unstable();
            cols.dedup();
            for c in cols {
                row.push((c, nblocks));
                nblocks += 1;
            }
        }
        let mut p = Self { n, order, pos, upper, rows, nblocks, diag_idx: Vec::new(), right: Vec::new(), below: Vec::new(), pairs: Vec::new() };
        for k in 0..n {
            p.diag_idx.push(p.idx_pos(k, k));
            p.right.push(p.upper[k].iter().map(|&j| p.idx_pos(k, j)).collect());
            p.below.push(p.upper[k].iter().map(|&i| p.idx_pos(i, k)).collect());
            p.pairs.push(p.upper[k].iter().flat_map(|&i| p.upper[k].iter().map(move |&j| (i, j))).map(|(i, j)| p.idx_pos(i, j)).collect());
        }
        p
    }

    pub fn n(&self) -> usize {
        self.n
    }
    pub fn nblocks(&self) -> usize {
        self.nblocks
    }
    /// Number of filled off-diagonal blocks (for diagnostics).
    pub fn fill(&self) -> usize {
        self.nblocks - self.n
    }
    fn idx_pos(&self, r: usize, c: usize) -> usize {
        let row = &self.rows[r];
        match row.binary_search_by_key(&c, |&(col, _)| col) {
            Ok(i) => row[i].1,
            Err(_) => panic!("block ({r},{c}) not in pattern"),
        }
    }
    /// Block index for variables (i, j).
    pub fn idx(&self, i: usize, j: usize) -> usize {
        self.idx_pos(self.pos[i], self.pos[j])
    }
    /// Block index for variables (i, j) if the block is in the pattern.
    pub fn try_idx(&self, i: usize, j: usize) -> Option<usize> {
        let row = &self.rows[self.pos[i]];
        row.binary_search_by_key(&self.pos[j], |&(col, _)| col).ok().map(|k| row[k].1)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Singular {
    /// Variable whose (Schur-complemented) diagonal block was singular.
    pub var: usize,
}

/// Matrix values over a [`Pattern`], factorized in place.
#[derive(Clone, Debug)]
pub struct BlockMatrix {
    pub blocks: Vec<Mat6>,
    diag: Vec<Option<Lu6>>,
}

impl BlockMatrix {
    pub fn new(p: &Pattern) -> Self {
        Self { blocks: vec![Mat6::ZERO; p.nblocks], diag: vec![None; p.n] }
    }
    pub fn clear(&mut self) {
        for b in self.blocks.iter_mut() {
            *b = Mat6::ZERO;
        }
    }
    pub fn add(&mut self, p: &Pattern, i: usize, j: usize, m: &Mat6) {
        let k = p.idx(i, j);
        self.blocks[k].add_assign(m);
    }
    pub fn get(&self, p: &Pattern, i: usize, j: usize) -> &Mat6 {
        &self.blocks[p.idx(i, j)]
    }

    /// Factorize in place. Afterwards the matrix holds LU factors.
    pub fn factor(&mut self, p: &Pattern) -> Result<(), Singular> {
        for k in 0..p.n {
            let lu = Lu6::factor(&self.blocks[p.diag_idx[k]]).ok_or(Singular { var: p.order[k] })?;
            for &ij in &p.right[k] {
                self.blocks[ij] = lu.solve_mat(&self.blocks[ij]);
            }
            let m = p.upper[k].len();
            for (a, &ik) in p.below[k].iter().enumerate() {
                let lik = self.blocks[ik];
                for (b, &kj) in p.right[k].iter().enumerate() {
                    let upd = lik.mul_dense(&self.blocks[kj]);
                    let blk = &mut self.blocks[p.pairs[k][a * m + b]];
                    for r in 0..6 {
                        for c in 0..6 {
                            blk.m[r][c] -= upd.m[r][c];
                        }
                    }
                }
            }
            self.diag[k] = Some(lu);
        }
        Ok(())
    }

    /// Solve with the factors; `rhs` is indexed by variable and is
    /// overwritten with the solution.
    pub fn solve(&self, p: &Pattern, rhs: &mut [Vec6]) {
        let n = p.n;
        let mut b: Vec<Vec6> = (0..n).map(|k| rhs[p.order[k]]).collect();
        let mut z = vec![[0.0; 6]; n];
        for k in 0..n {
            z[k] = self.diag[k].as_ref().expect("factorized").solve_vec(&b[k]);
            for (&i, &ik) in p.upper[k].iter().zip(&p.below[k]) {
                let lik = &self.blocks[ik];
                let d = lik.mul_vec(&z[k]);
                for r in 0..6 {
                    b[i][r] -= d[r];
                }
            }
        }
        let mut x = vec![[0.0; 6]; n];
        for k in (0..n).rev() {
            let mut xk = z[k];
            for (&j, &kj) in p.upper[k].iter().zip(&p.right[k]) {
                let d = self.blocks[kj].mul_vec(&x[j]);
                for r in 0..6 {
                    xk[r] -= d[r];
                }
            }
            x[k] = xk;
        }
        for k in 0..n {
            rhs[p.order[k]] = x[k];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A chain with a loop (like a binding on a ski) solved against a dense
    /// reference.
    #[test]
    fn solves_chain_with_loop() {
        let n = 9;
        let mut edges: Vec<(usize, usize)> = (0..n - 1).map(|i| (i, i + 1)).collect();
        edges.push((8, 3));
        edges.push((8, 6));
        let p = Pattern::new(n, &edges);
        let mut m = BlockMatrix::new(&p);
        let mut dense = vec![vec![0.0; 6 * n]; 6 * n];
        let val = |i: usize, j: usize, r: usize, c: usize| -> f64 {
            let h = (i * 31 + j * 17 + r * 7 + c * 3) % 11;
            h as f64 * 0.1 - 0.5 + if i == j && r == c { 8.0 } else { 0.0 }
        };
        let mut put = |i: usize, j: usize| {
            let mut b = Mat6::ZERO;
            for r in 0..6 {
                for c in 0..6 {
                    b.m[r][c] = val(i, j, r, c);
                    dense[6 * i + r][6 * j + c] = b.m[r][c];
                }
            }
            m.add(&p, i, j, &b);
        };
        for i in 0..n {
            put(i, i);
        }
        for &(a, b) in &edges {
            put(a, b);
            put(b, a);
        }
        let mut rhs: Vec<Vec6> = (0..n).map(|i| [1.0 + i as f64, -2.0, 0.5, 3.0, -1.0, i as f64 * 0.3]).collect();
        let b0 = rhs.clone();
        m.factor(&p).unwrap();
        m.solve(&p, &mut rhs);
        for i in 0..n {
            for r in 0..6 {
                let mut s = 0.0;
                for j in 0..n {
                    for c in 0..6 {
                        s += dense[6 * i + r][6 * j + c] * rhs[j][c];
                    }
                }
                assert!((s - b0[i][r]).abs() < 1e-10, "row {i},{r}: {s} vs {}", b0[i][r]);
            }
        }
    }
}
