//! A stiff surface layer (crust) as a thin plate on the snow below
//! (decision 0011).
//!
//! The crust spreads load sideways by bending. The snow under it answers
//! with its own column law (compaction with plastic memory), so the plate
//! rests on a nonlinear foundation. Where the bending stress passes the
//! crust's tensile strength the crust cracks: a cracked node carries no
//! moment (a hinge), so the plate breaks into pieces that still touch.
//! "Breakable" and "supportive" are not types: they follow from thickness,
//! stiffness, strength and the softness below, against the load.
//!
//! Quasi-static: the plate's own inertia is left out (crust ≈ 5 kg/m² on a
//! foundation of 10⁶–10⁷ Pa/m rings at 70–220 Hz; 0011).
//!
//! Discretisation: deflection w (m, positive down) on a square grid of
//! spacing h; bending energy ½·D·(∇²w)²·h² per interior node with the
//! five-point Laplacian (the Gaussian-curvature term integrates to edge
//! terms for uniform D and is left out); the border nodes carry no
//! curvature (a free edge, kept far from the load). An indenter presses
//! the crust where its depth d exceeds w, with the crust's own
//! through-thickness stiffness E/t per unit area.

use crate::math::Dual;
use crate::snow::Snowpack;

/// A piece of cracked crust resting on snow it has already compacted is
/// held by nothing in a quasi-static solve: where it ends up is
/// indeterminate. Physically it stays put. Each solve ties every node to
/// where it started with HOLD × the crust's contact stiffness (a weak
/// viscosity): 5 Pa/m for 10 mm at 50 MPa, against foundations of
/// 10⁵–10⁷ Pa/m; the elastic checks move < 10⁻⁵ with it.
const HOLD: f64 = 1e-9;

/// Mechanical state of a crust layer. Sources and ranges: decision 0011.
#[derive(Clone, Copy, Debug)]
pub struct Crust {
    /// Thickness t (m).
    pub thickness: f64,
    /// Young's modulus E (Pa).
    pub modulus: f64,
    /// Poisson's ratio ν.
    pub poisson: f64,
    /// Tensile (flexural) strength σ_t (Pa).
    pub strength: f64,
}

impl Crust {
    /// Flexural rigidity D = E·t³ / (12·(1 − ν²)) (N·m).
    pub fn rigidity(&self) -> f64 {
        self.modulus * self.thickness * self.thickness * self.thickness / (12.0 * (1.0 - self.poisson * self.poisson))
    }
    /// Characteristic length ℓ = (D/k)^¼ over a foundation of stiffness k
    /// (Pa/m): the distance over which the plate spreads a load.
    pub fn length(&self, k: f64) -> f64 {
        (self.rigidity() / k).sqrt().sqrt()
    }
    /// Through-thickness stiffness per unit area E/t (Pa/m): how an
    /// indenter presses the crust itself.
    pub fn contact_stiffness(&self) -> f64 {
        self.modulus / self.thickness
    }
}

/// Outcome of one quasi-static solve.
#[derive(Clone, Copy, Debug, Default)]
pub struct PlateSolve {
    /// Newton iterations.
    pub iterations: usize,
    /// Total load the indenter carries (N), and the applied loads.
    pub indenter_load: f64,
    /// Largest Newton correction at the end (m).
    pub last_correction: f64,
}

#[derive(Debug)]
pub struct NoConvergence {
    pub last_correction: f64,
}

/// A crust plate over a rectangle of the snow surface.
pub struct Plate {
    pub crust: Crust,
    /// Node spacing (m).
    pub h: f64,
    pub nx: usize,
    pub ny: usize,
    /// World position of node (0, 0).
    pub origin: [f64; 2],
    /// Deflection (m, positive down).
    pub w: Vec<f64>,
    /// Plastic sinkage of the snow under each node (the memory).
    pub dp: Vec<f64>,
    /// Cracked nodes: no bending stiffness.
    pub cracked: Vec<bool>,
    /// A foundation that also pulls (the closed forms' Winkler bed), for
    /// checks only. Snow under a crust does not hold it down.
    pub bilateral: bool,
    /// Wrap the plate around in x (a strip uniform along x, for benches).
    pub periodic_x: bool,
    /// A beam lying along y on the crust (a ski on the bench), solved with
    /// the plate.
    pub beam: Option<Beam>,
}

/// A beam along the plate's y axis, one node per plate row: a ski lying
/// flat on the crust under prescribed loads (bench fixture).
#[derive(Clone, Debug)]
pub struct Beam {
    /// Plate x of the beam's centre line.
    pub x: f64,
    /// Per row: whether the beam is there, its bending stiffness EI
    /// (N·m²), the base's half-width (m), the base's lift above the line
    /// through its contact points (m), and the applied load (N, down).
    pub on: Vec<bool>,
    pub ei: Vec<f64>,
    pub half_width: Vec<f64>,
    pub lift: Vec<f64>,
    pub load: Vec<f64>,
    /// Downward displacement of the contact line (m).
    pub v: Vec<f64>,
}

impl Plate {
    /// `nx` × `ny` nodes; keep `nx` ≤ `ny` (the band is 2·nx wide).
    pub fn new(crust: Crust, h: f64, nx: usize, ny: usize, origin: [f64; 2]) -> Self {
        assert!(nx >= 5 && ny >= 5 && nx <= ny);
        let n = nx * ny;
        Self { crust, h, nx, ny, origin, w: vec![0.0; n], dp: vec![0.0; n], cracked: vec![false; n], bilateral: false, periodic_x: false, beam: None }
    }

    pub fn len(&self) -> usize {
        self.nx * self.ny
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn node(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }
    pub fn position(&self, k: usize) -> [f64; 2] {
        [self.origin[0] + (k % self.nx) as f64 * self.h, self.origin[1] + (k / self.nx) as f64 * self.h]
    }
    fn interior(&self, k: usize) -> bool {
        let (i, j) = (k % self.nx, k / self.nx);
        (self.periodic_x || (i > 0 && i + 1 < self.nx)) && j > 0 && j + 1 < self.ny
    }
    /// Node at (i + di, j + dj), wrapping in x when periodic.
    fn at(&self, k: usize, di: isize, dj: isize) -> usize {
        let nx = self.nx as isize;
        let (i, j) = ((k % self.nx) as isize + di, (k / self.nx) as isize + dj);
        let i = if self.periodic_x { i.rem_euclid(nx) } else { i };
        (j * nx + i) as usize
    }
    /// Bending rigidity at node k (0 on the border; cracks are handled
    /// by the terms).
    fn d_at(&self, k: usize) -> f64 {
        if self.interior(k) { self.crust.rigidity() } else { 0.0 }
    }
    /// The bending energy as a sum of squares, coef·(c·w)², through `f`:
    /// per interior node ½·D·h²·[(1−ν)(κ_xx² + κ_yy²) + ν(κ_xx + κ_yy)²]
    /// (= ½·D·h²·(κ_xx² + κ_yy² + 2ν·κ_xx·κ_yy)), and per cell the twist
    /// D·(1−ν)·h²·κ_xy². Only rigid motions cost nothing. A crack goes
    /// through the crust: every term that touches a cracked node drops,
    /// so the two sides no longer share moment or shear and can move
    /// apart (a hinge, which keeps the shear, would let the broken piece
    /// drag the intact crust down with it).
    fn terms(&self, f: impl FnMut(f64, &[(usize, f64)])) {
        let cracked = &self.cracked;
        let mut f = f;
        self.all_terms(|coef, c| {
            if !c.iter().any(|&(m, _)| cracked[m]) {
                f(coef, c);
            }
        });
    }
    fn all_terms(&self, mut f: impl FnMut(f64, &[(usize, f64)])) {
        let (d, nu, h2, nx) = (self.crust.rigidity(), self.crust.poisson, self.h * self.h, self.nx);
        let inv = 1.0 / h2;
        for k in 0..self.len() {
            if self.d_at(k) > 0.0 {
                let (l, r, dn, up) = (self.at(k, -1, 0), self.at(k, 1, 0), self.at(k, 0, -1), self.at(k, 0, 1));
                f(0.5 * d * h2 * (1.0 - nu), &[(l, inv), (k, -2.0 * inv), (r, inv)]);
                f(0.5 * d * h2 * (1.0 - nu), &[(dn, inv), (k, -2.0 * inv), (up, inv)]);
                f(0.5 * d * h2 * nu, &[(l, inv), (r, inv), (k, -4.0 * inv), (dn, inv), (up, inv)]);
            }
        }
        let ni = if self.periodic_x { nx } else { nx - 1 };
        for j in 0..self.ny - 1 {
            for i in 0..ni {
                let k = self.node(i, j);
                let c = [k, self.at(k, 1, 0), k + nx, self.at(k, 1, 1)];
                f(d * (1.0 - nu) * h2, &[(c[3], inv), (c[1], -inv), (c[2], -inv), (c[0], inv)]);
            }
        }
    }
    /// Twist of the cell whose lower-left node is k.
    fn twist(&self, k: usize) -> f64 {
        (self.w[self.at(k, 1, 1)] - self.w[self.at(k, 1, 0)] - self.w[self.at(k, 0, 1)] + self.w[k]) / (self.h * self.h)
    }

    /// Unknowns per plate row: the row's nodes, then the beam's node.
    fn stride(&self) -> usize {
        self.nx + usize::from(self.beam.is_some())
    }
    /// Unknown index of plate node k.
    fn var(&self, k: usize) -> usize {
        (k / self.nx) * self.stride() + k % self.nx
    }
    /// Unknown index of the beam's node in row j.
    fn beam_var(&self, j: usize) -> usize {
        j * self.stride() + self.nx
    }

    /// Quasi-static equilibrium: the plate (and the beam, if any) under an
    /// indenter of depth `depth` (m, positive down; ≤ 0 or NaN where
    /// absent) and applied loads `force` (N per node, positive down), on
    /// `pack` with the plastic memory as it stands. Minimises the bending
    /// energy plus the snow's work plus the contact penalties by Newton
    /// with a backtracking line search; the energy is convex, so it
    /// converges.
    pub fn solve(&mut self, pack: &Snowpack, depth: &[f64], force: &[f64]) -> Result<PlateSolve, NoConvergence> {
        let n = self.len();
        let nv = self.ny * self.stride();
        let bw = 2 * self.stride();
        let h2 = self.h * self.h;
        let kc = self.crust.contact_stiffness();
        let mut x = vec![0.0; nv];
        for k in 0..n {
            x[self.var(k)] = self.w[k];
        }
        if let Some(b) = &self.beam {
            for j in 0..self.ny {
                x[self.beam_var(j)] = b.v[j];
            }
        }
        let x0 = x.clone();
        let mut last = f64::INFINITY;
        for it in 1..=80 {
            let mut g = vec![0.0; nv];
            let mut a = Band::new(nv, bw);
            self.each_term(&x, depth, force, pack, &x0, &mut |t| match t {
                // coef·(c·x)² for quadratic terms ...
                Term::Quad(coef, c) => {
                    let v: f64 = c.iter().map(|&(m, cm)| cm * x[m]).sum();
                    for &(p, cp) in c {
                        g[p] += 2.0 * coef * v * cp;
                        for &(q, cq) in c {
                            if q <= p {
                                a.add(p, q, 2.0 * coef * cp * cq);
                            }
                        }
                    }
                }
                // ... and per-unknown gradient and curvature for the rest.
                Term::Diag(m, gm, hm) => {
                    g[m] += gm;
                    a.add(m, m, hm);
                }
            });
            a.factor();
            let mut dx: Vec<f64> = g.iter().map(|v| -v).collect();
            a.solve(&mut dx);
            let e0 = self.energy(pack, &x, depth, force, &x0);
            let slope: f64 = g.iter().zip(&dx).map(|(a, b)| a * b).sum();
            let mut alpha = 1.0;
            let mut trial = x.clone();
            loop {
                for m in 0..nv {
                    trial[m] = x[m] + alpha * dx[m];
                }
                let e = self.energy(pack, &trial, depth, force, &x0);
                if e <= e0 + 1e-4 * alpha * slope || alpha < 1e-6 {
                    break;
                }
                alpha *= 0.5;
            }
            x.copy_from_slice(&trial);
            last = dx.iter().fold(0.0_f64, |m, v| m.max(v.abs())) * alpha;
            if std::env::var("PLATE_TRACE").is_ok() {
                eprintln!("    it {it}: α {alpha:.3e} |dx| {last:.3e} E {e0:.6e}");
            }
            if last < 1e-10 {
                for k in 0..n {
                    self.w[k] = x[self.var(k)];
                }
                let mut load: f64 = (0..n).filter(|&k| depth[k] > self.w[k]).map(|k| h2 * kc * (depth[k] - self.w[k])).sum();
                let vars: Vec<usize> = (0..self.ny).map(|j| self.beam_var(j)).collect();
                if let Some(b) = self.beam.as_mut() {
                    for j in 0..self.ny {
                        b.v[j] = x[vars[j]];
                    }
                }
                if let Some(b) = &self.beam {
                    load += (0..n).filter_map(|k| self.beam_gap(b, k).map(|(j, lift)| (k, j, lift))).map(|(k, j, lift)| h2 * kc * (b.v[j] - lift - self.w[k]).max(0.0)).sum::<f64>();
                }
                return Ok(PlateSolve { iterations: it, indenter_load: load, last_correction: last });
            }
        }
        Err(NoConvergence { last_correction: last })
    }

    /// For plate node k under the beam: its row and the beam base's lift
    /// there.
    fn beam_gap(&self, b: &Beam, k: usize) -> Option<(usize, f64)> {
        let j = k / self.nx;
        let xk = self.position(k)[0];
        (b.on[j] && (xk - b.x).abs() <= b.half_width[j]).then_some((j, b.lift[j]))
    }

    /// Walks the energy: `quad(coef, c)` for each term coef·(c·x)², and
    /// `diag(m, g, h)` for each unknown's remaining gradient and curvature
    /// (snow, indenter, hold, loads). Beam–crust contact is quadratic in
    /// (v_j − w_k) while engaged and goes through `quad`.
    #[allow(clippy::too_many_arguments)]
    fn each_term(&self, x: &[f64], depth: &[f64], force: &[f64], pack: &Snowpack, x0: &[f64], out: &mut impl FnMut(Term)) {
        let h2 = self.h * self.h;
        let kc = self.crust.contact_stiffness();
        let eps = HOLD * kc;
        self.terms(|coef, c| {
            let cv: Vec<(usize, f64)> = c.iter().map(|&(m, cm)| (self.var(m), cm)).collect();
            out(Term::Quad(coef, &cv));
        });
        for k in 0..self.len() {
            let m = self.var(k);
            let w = x[m];
            let (p, kp) = if self.bilateral { bed(pack, w) } else { foundation(pack, w, self.dp[k]) };
            let mut gk = h2 * p - force[k] + h2 * eps * (w - x0[m]);
            let mut hk = h2 * kp + h2 * eps;
            if depth[k] > w {
                gk -= h2 * kc * (depth[k] - w);
                hk += h2 * kc;
            }
            out(Term::Diag(m, gk, hk));
        }
        if let Some(b) = &self.beam {
            let hb = self.h;
            for j in 0..self.ny {
                let m = self.beam_var(j);
                out(Term::Diag(m, -b.load[j] + h2 * eps * (x[m] - x0[m]), h2 * eps));
                if j > 0 && j + 1 < self.ny && b.on[j - 1] && b.on[j] && b.on[j + 1] {
                    let inv = 1.0 / (hb * hb);
                    out(Term::Quad(0.5 * b.ei[j] * hb, &[(self.beam_var(j - 1), inv), (m, -2.0 * inv), (self.beam_var(j + 1), inv)]));
                }
            }
            for k in 0..self.len() {
                if let Some((j, lift)) = self.beam_gap(b, k) {
                    let (mv, mw) = (self.beam_var(j), self.var(k));
                    // Engaged at e ≥ 0 (contact closing), so an untouched
                    // ski resting on its contact points starts definite.
                    let e = x[mv] - lift - x[mw];
                    if e >= 0.0 {
                        // ½·kc·h²·(v − w − lift)²: quadratic in (v − w)
                        // with a linear part from the lift.
                        out(Term::Quad(0.5 * kc * h2, &[(mv, 1.0), (mw, -1.0)]));
                        out(Term::Diag(mv, -kc * h2 * lift, 0.0));
                        out(Term::Diag(mw, kc * h2 * lift, 0.0));
                    }
                }
            }
        }
    }

    fn energy(&self, pack: &Snowpack, x: &[f64], depth: &[f64], force: &[f64], x0: &[f64]) -> f64 {
        let h2 = self.h * self.h;
        let kc = self.crust.contact_stiffness();
        let eps = HOLD * kc;
        let mut e = 0.0;
        self.terms(|coef, c| {
            let v: f64 = c.iter().map(|&(m, cm)| cm * x[self.var(m)]).sum();
            e += coef * v * v;
        });
        for k in 0..self.len() {
            let m = self.var(k);
            let w = x[m];
            e += 0.5 * h2 * eps * (w - x0[m]) * (w - x0[m]);
            e += if self.bilateral { 0.5 * h2 * bed(pack, 0.0).1 * w * w } else { h2 * pack.energy(w, self.dp[k]) } - force[k] * w;
            if depth[k] > w {
                e += 0.5 * h2 * kc * (depth[k] - w) * (depth[k] - w);
            }
        }
        if let Some(b) = &self.beam {
            for j in 0..self.ny {
                let m = self.beam_var(j);
                e += 0.5 * h2 * eps * (x[m] - x0[m]) * (x[m] - x0[m]) - b.load[j] * x[m];
                if j > 0 && j + 1 < self.ny && b.on[j - 1] && b.on[j] && b.on[j + 1] {
                    let kap = (x[self.beam_var(j - 1)] - 2.0 * x[m] + x[self.beam_var(j + 1)]) / (self.h * self.h);
                    e += 0.5 * b.ei[j] * self.h * kap * kap;
                }
            }
            for k in 0..self.len() {
                if let Some((j, lift)) = self.beam_gap(b, k) {
                    let pen = x[self.beam_var(j)] - lift - x[self.var(k)];
                    if pen > 0.0 {
                        e += 0.5 * kc * h2 * pen * pen;
                    }
                }
            }
        }
        e
    }

    /// Bending moments per unit width at node k: (M_x, M_y, M_xy) (N·m/m).
    pub fn moments(&self, k: usize) -> [f64; 3] {
        let d = self.d_at(k);
        if d == 0.0 {
            return [0.0; 3];
        }
        let (h2, w, cr) = (self.h * self.h, &self.w, &self.cracked);
        if cr[k] {
            return [0.0; 3];
        }
        // Each curvature only where its term is still in the energy.
        let (l, r, dn, up) = (self.at(k, -1, 0), self.at(k, 1, 0), self.at(k, 0, -1), self.at(k, 0, 1));
        let kxx = if cr[l] || cr[r] { 0.0 } else { (w[l] - 2.0 * w[k] + w[r]) / h2 };
        let kyy = if cr[dn] || cr[up] { 0.0 } else { (w[dn] - 2.0 * w[k] + w[up]) / h2 };
        let cells = [self.at(k, -1, -1), self.at(k, 0, -1), self.at(k, -1, 0), k];
        let kxy = 0.25
            * cells
                .iter()
                .filter(|&&c| ![c, self.at(c, 1, 0), self.at(c, 0, 1), self.at(c, 1, 1)].iter().any(|&m| cr[m]))
                .map(|&c| self.twist(c))
                .sum::<f64>();
        let nu = self.crust.poisson;
        [-d * (kxx + nu * kyy), -d * (kyy + nu * kxx), -d * (1.0 - nu) * kxy]
    }

    /// Largest principal bending stress at node k: 6·|M|/t² (Pa), on
    /// whichever face is in tension.
    pub fn stress(&self, k: usize) -> f64 {
        let [mx, my, mxy] = self.moments(k);
        let c = 0.5 * (mx + my);
        let r = (0.25 * (mx - my) * (mx - my) + mxy * mxy).sqrt();
        6.0 * (c.abs() + r) / (self.crust.thickness * self.crust.thickness)
    }

    /// Crack every node whose bending stress passes the strength. Returns
    /// how many cracked.
    pub fn crack(&mut self) -> usize {
        let over: Vec<usize> = (0..self.len()).filter(|&k| !self.cracked[k] && self.interior(k) && self.stress(k) > self.crust.strength).collect();
        for &k in &over {
            self.cracked[k] = true;
        }
        over.len()
    }

    /// Keep the snow's plastic sinkage under the current deflection.
    pub fn commit(&mut self, pack: &Snowpack) {
        for k in 0..self.len() {
            self.dp[k] = self.dp[k].max(pack.plastic_after(self.w[k]));
        }
    }
}

/// Pressure of the snow under the crust at deflection w over plastic
/// sinkage dp, and its slope: zero above dp, elastic reload to the
/// crossing, the virgin law beyond (the column law, 0002/0009).
/// At w = dp exactly (an untouched plate starts there) the slope is the
/// one just inside contact, so Newton's first matrix is definite.
fn foundation(pack: &Snowpack, w: f64, dp: f64) -> (f64, f64) {
    let ds = pack.crossing(dp);
    if w < dp {
        return (0.0, 0.0);
    }
    if w == dp {
        let k = if ds > dp { pack.ke } else { pack.virgin(Dual::<1>::var(dp + 1e-12, 0)).d[0] };
        return (0.0, k);
    }
    if w <= ds {
        (pack.ke * (w - dp), pack.ke)
    } else {
        let p = pack.virgin(Dual::<1>::var(w, 0));
        (p.v, p.d[0])
    }
}

/// The linear two-way bed of the closed forms, at the virgin slope at 0.
fn bed(pack: &Snowpack, w: f64) -> (f64, f64) {
    let k = pack.virgin(Dual::<1>::var(1e-12, 0)).d[0];
    (k * w, k)
}

/// Symmetric positive-definite band matrix, lower band stored, with an
/// in-place Cholesky factorisation.
/// One piece of the plate's energy, for assembling its gradient and
/// Hessian.
enum Term<'a> {
    Quad(f64, &'a [(usize, f64)]),
    Diag(usize, f64, f64),
}

struct Band {
    n: usize,
    bw: usize,
    a: Vec<f64>,
}

impl Band {
    fn new(n: usize, bw: usize) -> Self {
        Self { n, bw, a: vec![0.0; n * (bw + 1)] }
    }
    /// Entry (i, j), j ≤ i ≤ j + bw.
    fn idx(&self, i: usize, j: usize) -> usize {
        i * (self.bw + 1) + (i - j)
    }
    fn add(&mut self, i: usize, j: usize, v: f64) {
        let (i, j) = if i >= j { (i, j) } else { (j, i) };
        let k = self.idx(i, j);
        self.a[k] += v;
    }
    fn get(&self, i: usize, j: usize) -> f64 {
        self.a[self.idx(i, j)]
    }
    fn factor(&mut self) {
        let (n, bw) = (self.n, self.bw);
        for i in 0..n {
            let j0 = i.saturating_sub(bw);
            for j in j0..=i {
                let m0 = j0.max(j.saturating_sub(bw));
                let mut s = self.get(i, j);
                for m in m0..j {
                    s -= self.get(i, m) * self.get(j, m);
                }
                let k = self.idx(i, j);
                if i == j {
                    self.a[k] = s.max(1e-300).sqrt();
                } else {
                    self.a[k] = s / self.get(j, j);
                }
            }
        }
    }
    fn solve(&self, x: &mut [f64]) {
        let (n, bw) = (self.n, self.bw);
        for i in 0..n {
            let mut s = x[i];
            for m in i.saturating_sub(bw)..i {
                s -= self.get(i, m) * x[m];
            }
            x[i] = s / self.get(i, i);
        }
        for i in (0..n).rev() {
            let mut s = x[i];
            for m in i + 1..(i + bw + 1).min(n) {
                s -= self.get(m, i) * x[m];
            }
            x[i] = s / self.get(i, i);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cambered beam pressed into the crust through a load at its middle:
    /// the crust carries all of it (equilibrium of the coupled solve) and
    /// the beam bends symmetrically.
    #[test]
    fn beam_load_balances_contact() {
        let crust = Crust { thickness: 0.01, modulus: 50e6, poisson: 0.2, strength: f64::INFINITY };
        let pack = Snowpack::federolf_soft();
        let h = 0.01;
        let (nx, ny) = (15, 61);
        let mut p = Plate::new(crust, h, nx, ny, [-0.07, -0.05]);
        let s_at = |j: usize| -0.05 + j as f64 * h;
        let len = 0.5;
        let on: Vec<bool> = (0..ny).map(|j| (0.0..=len).contains(&s_at(j))).collect();
        let total = 200.0;
        let mid: Vec<bool> = (0..ny).map(|j| (s_at(j) - 0.5 * len).abs() <= 0.05 + 1e-9).collect();
        let nm = mid.iter().filter(|&&b| b).count() as f64;
        p.beam = Some(Beam {
            x: 0.0,
            ei: vec![50.0; ny],
            half_width: vec![0.03; ny],
            lift: (0..ny)
                .map(|j| {
                    let u = s_at(j) / len;
                    if on[j] { 2e-3 * 4.0 * u * (1.0 - u) } else { 0.0 }
                })
                .collect(),
            load: (0..ny).map(|j| if mid[j] { total / nm } else { 0.0 }).collect(),
            on,
            v: vec![0.0; ny],
        });
        let n = p.len();
        let s = p.solve(&pack, &vec![f64::NAN; n], &vec![0.0; n]).expect("solve");
        assert!((s.indenter_load / total - 1.0).abs() < 1e-6, "contact {} vs load {total}", s.indenter_load);
        let v = &p.beam.as_ref().unwrap().v;
        // Rows 5 and 55 are the beam's ends (s = 0, len).
        for k in 0..=25 {
            let (a, b) = (5 + k, 55 - k);
            assert!((v[a] - v[b]).abs() < 1e-8, "symmetric at {k}: {} vs {}", v[a], v[b]);
        }
    }

    /// A strip of uniform pressure on a two-way linear bed against Hetényi's
    /// beam on an elastic foundation (the plate in cylindrical bending).
    #[test]
    fn strip_matches_hetenyi() {
        let crust = Crust { thickness: 0.01, modulus: 50e6, poisson: 0.2, strength: f64::INFINITY };
        let k = 1e6;
        let pack = Snowpack::mossner("bed", k);
        let (l, d) = (crust.length(k), crust.rigidity());
        let beta = (k / (4.0 * d)).sqrt().sqrt();
        let h = l / 10.0;
        let (a, q) = (0.035, 5e3);
        let ny = 2 * ((10.0 * l + a) / h).ceil() as usize + 1;
        let mut p = Plate::new(crust, h, 7, ny, [0.0, -((ny / 2) as f64) * h]);
        p.bilateral = true;
        p.periodic_x = true;
        let n = p.len();
        let force: Vec<f64> = (0..n)
            .map(|kk| {
                let y = p.position(kk)[1];
                q * ((y + 0.5 * h).min(a) - (y - 0.5 * h).max(-a)).max(0.0) * h
            })
            .collect();
        p.solve(&pack, &vec![f64::NAN; n], &force).expect("solve");
        let c = p.node(3, ny / 2);
        let w0 = q / k * (1.0 - crate::math::det::exp(-beta * a) * crate::math::det::cos(beta * a));
        let m0 = q / (2.0 * beta * beta) * crate::math::det::exp(-beta * a) * crate::math::det::sin(beta * a);
        assert!((p.w[c] / w0 - 1.0).abs() < 2e-3, "w {} vs {}", p.w[c], w0);
        assert!((p.moments(c)[1] / m0 - 1.0).abs() < 2e-3, "M {} vs {}", p.moments(c)[1], m0);
    }

    /// A crust that cracks through stops carrying: past its crack the strip
    /// presses about as on the snow alone.
    #[test]
    fn crack_releases_support() {
        let crust = Crust { thickness: 0.01, modulus: 50e6, poisson: 0.2, strength: 200e3 };
        let pack = Snowpack::federolf_soft();
        let h = crust.length(pack.column.max_slope()) / 6.0;
        let b = 0.035;
        let ny = 2 * ((8.0 * crust.length(pack.column.max_slope()) + b) / h).ceil() as usize + 1;
        let mut p = Plate::new(crust, h, 7, ny, [0.0, -((ny / 2) as f64) * h]);
        p.periodic_x = true;
        let n = p.len();
        let force = vec![0.0; n];
        let mut load = 0.0;
        let mut z = 0.0;
        let mut cracked_at = None;
        while z < 4e-3 {
            z += 0.1e-3;
            let depth: Vec<f64> = (0..n).map(|kk| if p.position(kk)[1].abs() <= b + 1e-12 { z } else { f64::NAN }).collect();
            load = p.solve(&pack, &depth, &force).unwrap().indenter_load;
            while p.crack() > 0 {
                cracked_at.get_or_insert(z);
                load = p.solve(&pack, &depth, &force).unwrap().indenter_load;
            }
            p.commit(&pack);
        }
        let z1 = cracked_at.expect("the crust must crack");
        assert!(z1 > 0.3e-3 && z1 < 1.5e-3, "first crack at {z1}");
        let bare = pack.virgin_f64(z) * 2.0 * b * 7.0 * h;
        assert!((load / bare - 1.0).abs() < 0.15, "after breaking {load} vs bare {bare}");
    }
}
