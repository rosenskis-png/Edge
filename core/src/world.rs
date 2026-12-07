//! The world: bodies, force systems, and the coupled implicit integrator.
//!
//! Integrator: linearly-implicit BDF2 in momentum form (see
//! `docs/decisions/0001-solver.md`). Unknowns are the end-of-step velocities
//! u = (v, ω) of every dynamic body. Positions follow from u:
//!
//! - x(u) = x̂ + γh·v,
//! - R(u) = exp([ξ̂ + γh·ω]×)·R_n,
//!
//! with x̂ = (4x_n − x_{n−1})/3, ξ̂ = −log(R_{n−1} R_nᵀ)/3, γ = 2/3 (BDF2), or
//! x̂ = x_n, ξ̂ = 0, γ = 1 on a first step (BDF1). The residual per body is
//!
//!   G(u) = P(u) − P̂ − γh·(F(u) + m·g),   P = (m v, R I Rᵀ ω),
//!
//! with P̂ = (4P_n − P_{n−1})/3. Writing the rotational equation for angular
//! momentum makes world angular momentum exactly conserved in free flight.
//! Newton's method from the extrapolated velocities solves G = 0; the
//! Jacobian comes from dual-number evaluation of every term, seeded so that
//! one pass gives ∂F/∂v + γh·∂F/∂x.

use crate::body::{Body, BodyId, BodyState, History, Wrench};
use crate::math::{Dual, Mat3, Mat6, Quat, Real, Vec3, Vec6, perturb_rot};
use crate::snow::Snow;
use crate::solver::sparse::{BlockMatrix, Pattern, Singular};
use crate::system::{EvalCtx, ForceSystem};

pub type SystemId = usize;

#[derive(Debug, Clone, PartialEq)]
pub enum SolveError {
    /// A diagonal block of the step matrix was singular.
    Singular { body: BodyId, name: String },
    /// Static solve did not converge.
    NoConvergence { iterations: usize, last_correction: f64 },
}

#[derive(Debug, Clone, Copy, Default)]
pub struct StepStats {
    /// Largest velocity correction (m/s or rad/s) of the last Newton iteration.
    pub last_correction: f64,
    /// ‖G‖∞ after the step (only when residual diagnostics are on), N·s.
    pub residual: Option<f64>,
    pub bdf2: bool,
}

struct Topology {
    var_of_body: Vec<Option<usize>>,
    body_of_var: Vec<BodyId>,
    pattern: Pattern,
    matrix: BlockMatrix,
}

pub struct World {
    pub bodies: Vec<Body>,
    pub systems: Vec<Box<dyn ForceSystem>>,
    pub gravity: Vec3,
    /// The snow every contact system sees.
    pub snow: Snow,
    pub t: f64,
    h: f64,
    /// Newton iterations per step.
    pub newton_iters: usize,
    /// Compute the post-step residual (one extra evaluation per step).
    pub residual_diagnostics: bool,
    topo: Option<Topology>,
}

/// Per-body predictor data for one step.
#[derive(Clone, Copy)]
struct Pred {
    xh: Vec3,
    xi_h: Vec3,
    rn: Mat3,
    qn: Quat,
    ph: Vec3,
    lh: Vec3,
}

impl World {
    pub fn new(h: f64) -> Self {
        Self {
            bodies: Vec::new(),
            systems: Vec::new(),
            gravity: Vec3::new(0.0, 0.0, -9.81),
            snow: Snow::none(),
            t: 0.0,
            h,
            newton_iters: 1,
            residual_diagnostics: false,
            topo: None,
        }
    }
    pub fn h(&self) -> f64 {
        self.h
    }
    /// Change the step size. The next step is first order.
    pub fn set_h(&mut self, h: f64) {
        self.h = h;
        for b in self.bodies.iter_mut() {
            b.reset_history();
        }
    }
    pub fn add_body(&mut self, b: Body) -> BodyId {
        self.bodies.push(b);
        self.topo = None;
        self.bodies.len() - 1
    }
    pub fn add_system(&mut self, s: Box<dyn ForceSystem>) -> SystemId {
        self.systems.push(s);
        self.topo = None;
        self.systems.len() - 1
    }
    /// Call after changing which bodies are dynamic or a system's term
    /// structure.
    pub fn invalidate_topology(&mut self) {
        self.topo = None;
    }
    pub fn system<S: ForceSystem>(&self, id: SystemId) -> &S {
        self.systems[id].as_any().downcast_ref::<S>().expect("system type")
    }
    pub fn system_mut<S: ForceSystem>(&mut self, id: SystemId) -> &mut S {
        self.systems[id].as_any_mut().downcast_mut::<S>().expect("system type")
    }
    pub fn states(&self) -> Vec<BodyState<f64>> {
        self.bodies.iter().map(|b| b.state()).collect()
    }

    fn topology(&mut self) -> &mut Topology {
        if self.topo.is_none() {
            let mut var_of_body = vec![None; self.bodies.len()];
            let mut body_of_var = Vec::new();
            for (i, b) in self.bodies.iter().enumerate() {
                if b.is_dynamic() {
                    var_of_body[i] = Some(body_of_var.len());
                    body_of_var.push(i);
                }
            }
            let mut edges = Vec::new();
            for s in &self.systems {
                for i in 0..s.term_count() {
                    let tb = s.term_bodies(i);
                    let ids = tb.as_slice();
                    for &a in ids {
                        for &b in ids {
                            if let (Some(va), Some(vb)) = (var_of_body[a], var_of_body[b])
                                && va < vb
                            {
                                edges.push((va, vb));
                            }
                        }
                    }
                }
            }
            edges.sort_unstable();
            edges.dedup();
            let pattern = Pattern::new(body_of_var.len(), &edges);
            let matrix = BlockMatrix::new(&pattern);
            self.topo = Some(Topology { var_of_body, body_of_var, pattern, matrix });
        }
        self.topo.as_mut().expect("topology")
    }

    /// Advance one step.
    pub fn step(&mut self) -> Result<StepStats, SolveError> {
        let h = self.h;
        self.topology();
        let topo = self.topo.take().expect("topology");
        let result = self.step_inner(&topo, h);
        self.topo = Some(topo);
        result
    }

    fn step_inner(&mut self, topo: &Topology, h: f64) -> Result<StepStats, SolveError> {
        let nv = topo.body_of_var.len();
        let bdf2 = topo.body_of_var.iter().all(|&b| self.bodies[b].hist.is_some());
        let gamma = if bdf2 { 2.0 / 3.0 } else { 1.0 };
        let gh = gamma * h;
        let mut pred = Vec::with_capacity(nv);
        let mut u: Vec<Vec6> = Vec::with_capacity(nv);
        for &bi in &topo.body_of_var {
            let b = &self.bodies[bi];
            let (pn, ln) = b.momentum();
            let rn = b.rot();
            if bdf2 {
                let hs = b.hist.expect("history");
                let xi_prev = (hs.q * b.q.conj()).log();
                pred.push(Pred {
                    xh: (b.x * 4.0 - hs.x) * (1.0 / 3.0),
                    xi_h: xi_prev * (-1.0 / 3.0),
                    rn,
                    qn: b.q,
                    ph: (pn * 4.0 - hs.p) * (1.0 / 3.0),
                    lh: (ln * 4.0 - hs.l) * (1.0 / 3.0),
                });
                let v0 = b.v * 2.0 - hs.v;
                let w0 = b.w * 2.0 - hs.w;
                u.push([v0.x, v0.y, v0.z, w0.x, w0.y, w0.z]);
            } else {
                pred.push(Pred { xh: b.x, xi_h: Vec3::ZERO, rn, qn: b.q, ph: pn, lh: ln });
                u.push([b.v.x, b.v.y, b.v.z, b.w.x, b.w.y, b.w.z]);
            }
        }
        let ctx = EvalCtx { t: self.t + h, h, snow: &self.snow };
        let mut mat = topo.matrix.clone();
        let mut g = vec![[0.0; 6]; nv];
        let mut last_correction = 0.0;
        for _ in 0..self.newton_iters.max(1) {
            let states = self.states_from_u(topo, &pred, &u, gh);
            mat.clear();
            self.residual_and_jacobian(topo, &pred, &u, &states, gh, &ctx, &mut g, Some(&mut mat));
            mat.factor(&topo.pattern).map_err(|Singular { var }| {
                let body = topo.body_of_var[var];
                SolveError::Singular { body, name: self.bodies[body].name.clone() }
            })?;
            for r in g.iter_mut() {
                for x in r.iter_mut() {
                    *x = -*x;
                }
            }
            mat.solve(&topo.pattern, &mut g);
            last_correction = 0.0;
            for (ui, di) in u.iter_mut().zip(g.iter()) {
                for k in 0..6 {
                    ui[k] += di[k];
                    last_correction = f64::max(last_correction, di[k].abs());
                }
            }
        }
        let states = self.states_from_u(topo, &pred, &u, gh);
        let residual = if self.residual_diagnostics {
            self.residual_and_jacobian(topo, &pred, &u, &states, gh, &ctx, &mut g, None);
            Some(g.iter().flatten().fold(0.0f64, |m, x| m.max(x.abs())))
        } else {
            None
        };
        // Accept.
        for (k, &bi) in topo.body_of_var.iter().enumerate() {
            let p = &pred[k];
            let b = &mut self.bodies[bi];
            let (pn, ln) = b.momentum();
            b.hist = Some(History { x: b.x, q: b.q, v: b.v, w: b.w, p: pn, l: ln });
            let v = Vec3::new(u[k][0], u[k][1], u[k][2]);
            let w = Vec3::new(u[k][3], u[k][4], u[k][5]);
            b.x = p.xh + v * gh;
            b.q = (Quat::exp(p.xi_h + w * gh) * p.qn).normalized();
            b.v = v;
            b.w = w;
        }
        self.t += h;
        let states = self.states();
        let ctx = EvalCtx { t: self.t, h, snow: &self.snow };
        for s in self.systems.iter_mut() {
            s.commit(&ctx, &states);
        }
        for s in self.systems.iter() {
            s.imprint(&states, &mut self.snow);
        }
        Ok(StepStats { last_correction, residual, bdf2 })
    }

    fn states_from_u(&self, topo: &Topology, pred: &[Pred], u: &[Vec6], gh: f64) -> Vec<BodyState<f64>> {
        let mut out: Vec<BodyState<f64>> = self.bodies.iter().map(|b| b.state()).collect();
        for (k, &bi) in topo.body_of_var.iter().enumerate() {
            let p = &pred[k];
            let v = Vec3::new(u[k][0], u[k][1], u[k][2]);
            let w = Vec3::new(u[k][3], u[k][4], u[k][5]);
            out[bi] = BodyState { x: p.xh + v * gh, r: Mat3::exp_rot(p.xi_h + w * gh).mul(&p.rn), v, w };
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn residual_and_jacobian(
        &self,
        topo: &Topology,
        pred: &[Pred],
        u: &[Vec6],
        states: &[BodyState<f64>],
        gh: f64,
        ctx: &EvalCtx,
        g: &mut [Vec6],
        mut mat: Option<&mut BlockMatrix>,
    ) {
        // Inertia and gravity.
        for (k, &bi) in topo.body_of_var.iter().enumerate() {
            let b = &self.bodies[bi];
            let p = &pred[k];
            let s = seed::<6>(&states[bi], Some(0), gh, 1.0);
            let ib = Mat3::<Dual<6>>::cst(&b.inertia);
            let l = s.r.mul(&ib).mul(&s.r.transpose()).mul_vec(s.w);
            let pl = Vec3::new(u[k][0], u[k][1], u[k][2]) * b.mass;
            let grav = self.gravity * (b.mass * gh);
            let lin = pl - p.ph - grav;
            g[k] = [lin.x, lin.y, lin.z, l.x.val() - p.lh.x, l.y.val() - p.lh.y, l.z.val() - p.lh.z];
            if let Some(m) = mat.as_deref_mut() {
                let mut blk = Mat6::ZERO;
                for i in 0..3 {
                    blk.m[i][i] = b.mass;
                }
                for (i, li) in [l.x, l.y, l.z].iter().enumerate() {
                    for j in 0..3 {
                        blk.m[3 + i][3 + j] = li.d[3 + j];
                    }
                }
                m.add(&topo.pattern, k, k, &blk);
            }
        }
        // Forces: G −= γh·W, J −= γh·∂W/∂u.
        assemble_forces(&self.systems, topo, states, gh, 1.0, -gh, ctx, g, mat);
    }

    /// Solve for static equilibrium (F + m g = 0) by Newton's method on the
    /// configuration. Velocities are set to zero.
    pub fn solve_static(&mut self, tol: f64, max_iters: usize) -> Result<usize, SolveError> {
        self.topology();
        let topo = self.topo.take().expect("topology");
        let r = self.static_inner(&topo, tol, max_iters);
        self.topo = Some(topo);
        r
    }

    fn static_inner(&mut self, topo: &Topology, tol: f64, max_iters: usize) -> Result<usize, SolveError> {
        let nv = topo.body_of_var.len();
        for &bi in &topo.body_of_var {
            self.bodies[bi].v = Vec3::ZERO;
            self.bodies[bi].w = Vec3::ZERO;
            self.bodies[bi].reset_history();
        }
        let ctx = EvalCtx { t: self.t, h: self.h, snow: &self.snow };
        let mut mat = topo.matrix.clone();
        let mut last = f64::INFINITY;
        for it in 0..max_iters {
            let states = self.states();
            let mut g = vec![[0.0; 6]; nv];
            for (k, &bi) in topo.body_of_var.iter().enumerate() {
                let w = self.gravity * self.bodies[bi].mass;
                g[k] = [-w.x, -w.y, -w.z, 0.0, 0.0, 0.0];
            }
            mat.clear();
            assemble_forces(&self.systems, topo, &states, 1.0, 0.0, -1.0, &ctx, &mut g, Some(&mut mat));
            mat.factor(&topo.pattern).map_err(|Singular { var }| {
                let body = topo.body_of_var[var];
                SolveError::Singular { body, name: self.bodies[body].name.clone() }
            })?;
            for r in g.iter_mut() {
                for x in r.iter_mut() {
                    *x = -*x;
                }
            }
            mat.solve(&topo.pattern, &mut g);
            last = 0.0;
            for (k, &bi) in topo.body_of_var.iter().enumerate() {
                let d = g[k];
                let b = &mut self.bodies[bi];
                b.x += Vec3::new(d[0], d[1], d[2]);
                b.q = (Quat::exp(Vec3::new(d[3], d[4], d[5])) * b.q).normalized();
                last = d.iter().fold(last, |m, x| m.max(x.abs()));
            }
            if last < tol {
                return Ok(it + 1);
            }
        }
        Err(SolveError::NoConvergence { iterations: max_iters, last_correction: last })
    }

    /// Dense tangent −∂F/∂(δx, δθ) at the current configuration with zero
    /// velocity seeds (the stiffness matrix), over dynamic bodies in
    /// `body_of_var` order. For modal analysis in the bench.
    pub fn stiffness_dense(&mut self) -> (Vec<BodyId>, Vec<Vec<f64>>) {
        self.topology();
        let topo = self.topo.take().expect("topology");
        let nv = topo.body_of_var.len();
        let states = self.states();
        let ctx = EvalCtx { t: self.t, h: self.h, snow: &self.snow };
        let mut mat = topo.matrix.clone();
        mat.clear();
        let mut g = vec![[0.0; 6]; nv];
        assemble_forces(&self.systems, &topo, &states, 1.0, 0.0, -1.0, &ctx, &mut g, Some(&mut mat));
        let mut dense = vec![vec![0.0; 6 * nv]; 6 * nv];
        for i in 0..nv {
            for j in 0..nv {
                if let Some(b) = try_get(&topo.pattern, &mat, i, j) {
                    for r in 0..6 {
                        for c in 0..6 {
                            dense[6 * i + r][6 * j + c] = b.m[r][c];
                        }
                    }
                }
            }
        }
        let bov = topo.body_of_var.clone();
        self.topo = Some(topo);
        (bov, dense)
    }

    /// Kinetic + gravitational + elastic energy (systems that report it).
    pub fn energy(&self) -> f64 {
        let states = self.states();
        let mut e = 0.0;
        for b in self.bodies.iter().filter(|b| b.is_dynamic()) {
            e += b.kinetic_energy() - b.mass * self.gravity.dot(b.x);
        }
        for s in &self.systems {
            e += s.potential_energy(&states);
        }
        e
    }
}

fn try_get<'a>(p: &Pattern, m: &'a BlockMatrix, i: usize, j: usize) -> Option<&'a Mat6> {
    p.try_idx(i, j).map(|k| &m.blocks[k])
}

/// A body state as dual numbers: perturbation variables 6·slot..6·slot+6 are
/// (δv, δω); positions move by `ax`·δv and rotations by `ax`·δω (left),
/// velocities by `av`·(δv, δω).
fn seed<const N: usize>(s: &BodyState<f64>, slot: Option<usize>, ax: f64, av: f64) -> BodyState<Dual<N>> {
    let Some(k) = slot else {
        return BodyState::cst(s);
    };
    let o = 6 * k;
    let var = |i: usize, scale: f64| {
        let mut d = [0.0; N];
        d[o + i] = scale;
        Dual::new(0.0, d)
    };
    let dx = Vec3::new(var(0, ax), var(1, ax), var(2, ax));
    let dv = Vec3::new(var(0, av), var(1, av), var(2, av));
    let dth = Vec3::new(var(3, ax), var(4, ax), var(5, ax));
    let dw = Vec3::new(var(3, av), var(4, av), var(5, av));
    BodyState { x: Vec3::cst(s.x) + dx, r: perturb_rot(&s.r, dth), v: Vec3::cst(s.v) + dv, w: Vec3::cst(s.w) + dw }
}

/// Adds `scale`·W to `g` and `scale`·∂W/∂u to the matrix for every term.
#[allow(clippy::too_many_arguments)]
fn assemble_forces(
    systems: &[Box<dyn ForceSystem>],
    topo: &Topology,
    states: &[BodyState<f64>],
    ax: f64,
    av: f64,
    scale: f64,
    ctx: &EvalCtx,
    g: &mut [Vec6],
    mut mat: Option<&mut BlockMatrix>,
) {
    for s in systems {
        for i in 0..s.term_count() {
            let tb = s.term_bodies(i);
            let ids = tb.as_slice();
            match ids.len() {
                1 => accumulate::<6>(ids, topo, states, ax, av, scale, g, mat.as_deref_mut(), |st, out| s.eval_d6(i, ctx, st, out)),
                2 => accumulate::<12>(ids, topo, states, ax, av, scale, g, mat.as_deref_mut(), |st, out| s.eval_d12(i, ctx, st, out)),
                _ => accumulate::<18>(ids, topo, states, ax, av, scale, g, mat.as_deref_mut(), |st, out| s.eval_d18(i, ctx, st, out)),
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn accumulate<const N: usize>(
    ids: &[BodyId],
    topo: &Topology,
    states: &[BodyState<f64>],
    ax: f64,
    av: f64,
    scale: f64,
    g: &mut [Vec6],
    mat: Option<&mut BlockMatrix>,
    eval: impl Fn(&[BodyState<Dual<N>>], &mut [Wrench<Dual<N>>]),
) {
    let k = ids.len();
    let mut st = [BodyState::<Dual<N>>::cst(&states[ids[0]]); 3];
    let mut slots: [Option<usize>; 3] = [None; 3];
    for (j, &b) in ids.iter().enumerate() {
        slots[j] = topo.var_of_body[b];
        st[j] = seed::<N>(&states[b], slots[j].map(|_| j), ax, av);
    }
    let mut out = [Wrench::<Dual<N>>::zero(); 3];
    eval(&st[..k], &mut out[..k]);
    let mut mat = mat;
    for a in 0..k {
        let Some(va) = slots[a] else { continue };
        let w = &out[a];
        let comps = [w.f.x, w.f.y, w.f.z, w.t.x, w.t.y, w.t.z];
        for r in 0..6 {
            g[va][r] += scale * comps[r].val();
        }
        if let Some(m) = mat.as_deref_mut() {
            for bj in 0..k {
                let Some(vb) = slots[bj] else { continue };
                let mut blk = Mat6::ZERO;
                for r in 0..6 {
                    for c in 0..6 {
                        blk.m[r][c] = scale * comps[r].d[6 * bj + c];
                    }
                }
                m.add(&topo.pattern, va, vb, &blk);
            }
        }
    }
}
