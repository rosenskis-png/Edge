//! Timing of the block-sparse LU (`solver::sparse`) on a two-ski-like
//! pattern: a root body and two chains, 79 bodies. Prints ns per factor
//! and per solve. Bench-only; not a gate.

use edge_core::math::Mat6;
use edge_core::solver::sparse::{BlockMatrix, Pattern};
use std::time::Instant;

fn main() {
    let n = 79;
    let mut edges = Vec::new();
    for c in 0..2 {
        let first = 1 + c * 39;
        edges.push((0, first));
        for i in first..first + 38 {
            edges.push((i, i + 1));
        }
        // A binding: the chain's middle body also couples to the root.
        edges.push((0, first + 19));
    }
    let p = Pattern::new(n, &edges);
    let mut seed = 12345u64;
    let mut rnd = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
    };
    let mut m = BlockMatrix::new(&p);
    for v in 0..n {
        let mut d = Mat6::ZERO;
        for r in 0..6 {
            for c in 0..6 {
                d.m[r][c] = rnd() + if r == c { 20.0 } else { 0.0 };
            }
        }
        m.add(&p, v, v, &d);
    }
    for &(a, b) in &edges {
        for (i, j) in [(a, b), (b, a)] {
            let mut o = Mat6::ZERO;
            for r in 0..6 {
                for c in 0..6 {
                    o.m[r][c] = rnd();
                }
            }
            m.add(&p, i, j, &o);
        }
    }
    let reps = std::env::var("REPS").ok().and_then(|s| s.parse().ok()).unwrap_or(20000usize);
    let mut f = m.clone();
    let mut check = 0.0;
    let t = Instant::now();
    for _ in 0..reps {
        f.clone_from(&m);
        f.factor(&p).expect("nonsingular");
        check += f.blocks[0].m[0][0];
    }
    let tf = t.elapsed().as_nanos() as f64 / reps as f64;
    let t = Instant::now();
    for _ in 0..reps {
        f.clone_from(&m);
        check += f.blocks[1].m[0][0];
    }
    let tc = t.elapsed().as_nanos() as f64 / reps as f64;
    f.factor(&p).expect("nonsingular");
    let mut rhs = vec![[0.0; 6]; n];
    let t = Instant::now();
    for k in 0..reps {
        for (v, r) in rhs.iter_mut().enumerate() {
            *r = [(v + k) as f64; 6];
        }
        f.solve(&p, &mut rhs);
        check += rhs[0][0];
    }
    let ts = t.elapsed().as_nanos() as f64 / reps as f64;
    let mut h = 0u64;
    for b in &f.blocks {
        for x in b.m.iter().flatten() {
            h = h.rotate_left(7) ^ x.to_bits();
        }
    }
    // Kernels alone, on the diagonal blocks of the unfactored matrix.
    use edge_core::math::Lu6;
    let diags: Vec<Mat6> = (0..n).map(|v| *m.get(&p, v, v)).collect();
    let t = Instant::now();
    for _ in 0..reps / 10 {
        for d in &diags {
            check += Lu6::factor(std::hint::black_box(d)).map(|l| l.solve_vec(&[1.0; 6])[0]).unwrap_or(0.0);
        }
    }
    let tlu = t.elapsed().as_nanos() as f64 / (reps / 10 * n) as f64;
    let lus: Vec<Lu6> = diags.iter().map(|d| Lu6::factor(d).expect("ok")).collect();
    let t = Instant::now();
    for _ in 0..reps / 10 {
        for (l, d) in lus.iter().zip(&diags) {
            check += std::hint::black_box(l).solve_mat(d).m[1][1];
        }
    }
    let tsm = t.elapsed().as_nanos() as f64 / (reps / 10 * n) as f64;
    let t = Instant::now();
    for _ in 0..reps / 10 {
        for w in diags.windows(2) {
            check += std::hint::black_box(&w[0]).mul_dense(&w[1]).m[1][1];
        }
    }
    let tmu = t.elapsed().as_nanos() as f64 / (reps / 10 * (n - 1)) as f64;
    println!("kernels: Lu6::factor+solve_vec {tlu:.1} ns, solve_mat {tsm:.1} ns, mul_dense {tmu:.1} ns");
    println!("n {n} blocks {} fill {}: factor {tf:.0} ns (copy {tc:.0}), solve {ts:.0} ns (hash {h:016x}, check {check:.3e})", p.nblocks(), p.fill());
}
