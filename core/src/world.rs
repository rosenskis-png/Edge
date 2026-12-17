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
//! Newton's method from the extrapolated velocities solves G = 0 to
//! convergence, with a backtracking line search on ‖G‖ (contact makes F
//! continuous but only piecewise smooth, so undamped steps can overshoot).
//! A step that does not converge is an error, never silently accepted. The
//! Jacobian comes from dual-number evaluation of every term, seeded so that
//! one pass gives ∂F/∂v + γh·∂F/∂x.

use crate::body::{Body, BodyId, BodyState, History, Wrench};
use crate::math::{Dual, Mat3, Mat6, Quat, Real, Vec3, Vec6, perturb_rot};
use crate::snow::Snow;
use crate::solver::sparse::{BlockMatrix, Pattern, Singular};
use crate::system::{EvalCtx, ForceSystem, Shift, TermBodies};

pub type SystemId = usize;

#[derive(Debug, Clone, PartialEq)]
pub enum SolveError {
    /// A diagonal block of the step matrix was singular.
    Singular { body: BodyId, name: String },
    /// Static solve did not converge.
    NoConvergence { iterations: usize, last_correction: f64 },
    /// The solve converged farther than [`World::max_stray`] from its
    /// initial guess (m), so the step is split.
    Strayed { dev: f64 },
}

#[derive(Debug, Clone, Copy, Default)]
pub struct StepStats {
    /// Largest component of the last full Newton correction (m/s or rad/s).
    pub last_correction: f64,
    /// ‖G‖∞ at the accepted solution, N·s.
    pub residual: f64,
    /// Newton iterations taken.
    pub iterations: usize,
    /// Extra residual evaluations spent in line searches, all iterations.
    pub line_evals: usize,
    /// Iterations whose Newton direction did not descend the step's
    /// incremental potential (Jacobian not positive definite there), so it
    /// was regularized (Levenberg–Marquardt) until it did.
    pub regularized: usize,
    /// Iterations where even that failed, so the line search fell back to
    /// backtracking on ‖G‖₂.
    pub non_descent: usize,
    /// Iterations whose direction the trust region scaled down
    /// (`NewtonSettings::max_move`).
    pub clipped: usize,
    pub bdf2: bool,
    /// How far the accepted end-of-step pose lies from the solver's
    /// initial guess (m): the largest body displacement, rotations counted
    /// at a 5 cm lever.
    pub guess_dev: f64,
}

/// Newton convergence settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NewtonSettings {
    /// Converged when the largest full Newton correction (m/s, rad/s) or
    /// the largest residual (N·s, N·m·s) falls below these. The Newton
    /// correction bounds the remaining error whatever step length was
    /// taken. The velocity tolerance is raised to the round-off floor
    /// `ROUNDOFF_ULPS·ε·|x|max/(γh)`, the velocity whose step moves the
    /// largest position coordinate by a few ulps: below it the correction is
    /// noise (measured: 1.4·10⁻¹² m/s on glacier snow at |x| ≈ 1 m,
    /// h = 0.5 ms). The floor grows with distance from the origin.
    pub tol_velocity: f64,
    pub tol_residual: f64,
    /// Iterations before the step fails.
    pub max_iters: usize,
    /// Chord steps: after an iteration that cut the residual tenfold at
    /// full step, the next reuses its factored Jacobian with the residual
    /// the line search already has (no derivative evaluation). Converged
    /// on a chord step only if it, too, cut the residual (the correction of
    /// a slow chord understates the error) or on the residual tolerance.
    pub chord: bool,
    /// Fail the step after this many iterations in a row whose step
    /// (α times the Newton correction) moved the iterate less than the
    /// velocity tolerance while the correction stayed above it (0: never).
    /// Such an iterate is stuck: the line search found no descent along a
    /// direction the next iteration will compute again, because the
    /// function and its Jacobian at an iterate that has not moved are the
    /// ones it already had (the column contact's frozen lists stay frozen).
    /// Measured (2026-12-09, perf suite): every failed step stalled from
    /// its first few iterations to the 40th. At 3, all 41 scenarios give
    /// identical iterations, retries and readings, so no stalled step ever
    /// recovered; the retry starts 30-odd iterations sooner.
    pub stall_iters: usize,
    /// Trust region: the largest move (m) and turn (rad) of any body that
    /// one Newton trial may make within the step; a longer direction is
    /// scaled down whole before the line search. The converged step is the
    /// same (the test is on the full correction); only a wild iterate is
    /// tamed. Found on the functional branch (decision 0013, 2026-12-10):
    /// at a landing one line-search trial posed a ski absurdly and swept
    /// its elements across square metres of snow columns, over 1 GB in
    /// one step. 5 cm is a 1 ms step's travel at 45 m/s, 0.3 rad (17°)
    /// far more than a ski turns in a step.
    pub max_move: f64,
    pub max_turn: f64,
}

/// Ulps of position the velocity tolerance is floored at.
pub const ROUNDOFF_ULPS: f64 = 64.0;

impl Default for NewtonSettings {
    fn default() -> Self {
        Self { tol_velocity: 1e-12, tol_residual: 1e-12, max_iters: 40, chord: false, stall_iters: 3, max_move: 0.05, max_turn: 0.3 }
    }
}

impl NewtonSettings {
    /// The game's settings (Cottonwood, 2026-12-17): the default's, with
    /// the velocity tolerance at 1e-8 m/s. The default's 1e-12 sits at the
    /// round-off floor, which a skier on the interim mount (two skis, stiff
    /// suspension and stops) does not reach: measured on a two-ski Stuben
    /// glide, 65% of iterations corrected the velocity by less than 1e-8
    /// m/s, and 42% of steps ran out of iterations and were halved. At
    /// 1e-8 (a step's position to ~1e-11 m) no step is halved, iterations
    /// per step fall from ~17 to 3.7, and 1e-7, 1e-8 and 1e-9 agree on the
    /// glide's speed and position to 7 digits. The default stays the
    /// reference (bench, goldens).
    pub fn game() -> Self {
        Self { tol_velocity: 1e-8, ..Self::default() }
    }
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
    pub newton: NewtonSettings,
    /// When set, each Newton iteration of every step appends
    /// (‖G‖∞ before, step length α, ‖G‖∞ after, max |Δu|) here.
    pub newton_trace: Option<Vec<[f64; 6]>>,
    /// Diagnostic: when Some, a failed step fills it with the force terms
    /// whose wrench changes most between the last iterate and a step of
    /// 1e-9 m/s along the last Newton correction (a jump finder).
    pub jump_report: Option<Vec<String>>,
    /// Diagnostic: when Some, [`World::step_retry`] records each step it had
    /// to split, with the failed attempt's Newton trace and jump report.
    pub retry_log: Option<Vec<String>>,
    /// Where this frame's origin lies in the first frame's coordinates: the
    /// sum of the origin's moves ([`World::shift_origin`]).
    pub origin: Vec3,
    /// Keep coordinates small: after each accepted step whose bodies' mass
    /// centre lies farther than this (m, in any axis) from the origin, move
    /// the origin there. A position's roundoff grows with its distance from
    /// the origin, and the stiff terms turn it into residual noise (measured
    /// at 2 km: 40 % more Newton iterations). None: never.
    pub recentre: Option<f64>,
    /// Split a step whose accepted pose lies farther than this (m,
    /// [`StepStats::guess_dev`]) from the solver's initial guess, as
    /// [`World::step_retry`] splits a failed one: the column contact finds
    /// which columns a step sweeps once, at the guess, so a pose that
    /// strays from it by the contact's own width cut the wrong ones (0010,
    /// "A step per snow"). The innermost split is accepted whatever it
    /// strays. None: never.
    pub max_stray: Option<f64>,
    /// Whether the step being solved may be rejected for straying.
    split_left: bool,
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
            newton: NewtonSettings::default(),
            newton_trace: None,
            jump_report: None,
            retry_log: None,
            origin: Vec3::ZERO,
            recentre: None,
            max_stray: None,
            split_left: false,
            topo: None,
        }
    }
    /// Move the origin to `p` (in this frame), rounded so that the column
    /// grid stays on its cells: in plan to whole column tiles, in height to
    /// 2⁻¹⁰ m. Every position the world keeps (bodies, their history, the
    /// terrain, the columns and the systems' own) becomes x − d. Between
    /// steps only. Returns d.
    pub fn shift_origin(&mut self, p: Vec3) -> Vec3 {
        let n = crate::snow::columns::Columns::tile_columns();
        let cell = self.snow.columns.cell();
        // Whole tiles of the coarsest grid (another snow's, 0028): r of
        // this grid's tiles each.
        let r = (self.snow.max_cell() / cell).round() as i64;
        let pitch = (n * r) as f64 * cell;
        let (ti, tj) = ((p.x / pitch).round() as i64 * r, (p.y / pitch).round() as i64 * r);
        let cols = (ti * n, tj * n);
        let d = Vec3::new(cols.0 as f64 * cell, cols.1 as f64 * cell, (p.z * 1024.0).round() / 1024.0);
        let s = Shift { d, cols, tiles: (ti, tj) };
        for b in self.bodies.iter_mut() {
            b.x -= d;
            if let Some(h) = b.hist.as_mut() {
                h.x -= d;
            }
        }
        self.snow.shift_origin(&s);
        for sys in self.systems.iter_mut() {
            sys.shift_origin(&s);
        }
        self.origin += d;
        d
    }
    /// The dynamic bodies' mass centre.
    pub fn mass_centre(&self) -> Vec3 {
        let (mut m, mut mx) = (0.0, Vec3::ZERO);
        for b in self.bodies.iter().filter(|b| matches!(b.motion, crate::body::Motion::Dynamic)) {
            m += b.mass;
            mx += b.x * b.mass;
        }
        if m > 0.0 { mx * (1.0 / m) } else { Vec3::ZERO }
    }
    /// [`World::recentre`], after an accepted step.
    fn maybe_recentre(&mut self) {
        if let Some(r) = self.recentre {
            let c = self.mass_centre();
            if c.x.abs().max(c.y.abs()).max(c.z.abs()) > r {
                self.shift_origin(c);
            }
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
        if result.is_ok() {
            self.maybe_recentre();
        }
        result
    }

    /// [`World::step`], but a step whose Newton solve fails is retried as
    /// two half steps (each retried the same way, down to h/2^depth). The
    /// BDF history is restarted (first order) for the retry and after it.
    /// Returns the last solve's stats and the number of solves accepted
    /// (1: no retry). A fallback for force discontinuities the solve cannot
    /// converge across (decision 0001); callers should report the count.
    pub fn step_retry(&mut self, depth: u32) -> Result<(StepStats, usize), SolveError> {
        let h = self.h;
        self.topology();
        let topo = self.topo.take().expect("topology");
        let result = self.step_split(&topo, h, depth);
        self.topo = Some(topo);
        if result.is_ok() {
            self.maybe_recentre();
        }
        result
    }

    fn step_split(&mut self, topo: &Topology, h: f64, depth: u32) -> Result<(StepStats, usize), SolveError> {
        self.split_left = depth > 0;
        let r = self.step_inner(topo, h);
        self.split_left = false;
        match r {
            Ok(s) => Ok((s, 1)),
            Err(e) if depth == 0 => Err(e),
            Err(e) => {
                if self.retry_log.is_some() && self.newton_trace.is_none() {
                    // Repeat the failed attempt (deterministic, so it fails
                    // again and leaves the state alone) with diagnostics on,
                    // and as the attempt was: a step that strayed fails only
                    // while it may still be split.
                    self.newton_trace = Some(Vec::new());
                    self.jump_report = Some(Vec::new());
                    self.split_left = true;
                    let again = self.step_inner(topo, h);
                    self.split_left = false;
                    let rows = self.newton_trace.take().unwrap_or_default();
                    let jumps = self.jump_report.take().unwrap_or_default();
                    assert!(again.is_err(), "a repeated step must fail as before");
                    let mut msg = format!("t {:.4} s, h {:.2e} s: {e:?}", self.t, h);
                    for r in rows.iter().skip(rows.len().saturating_sub(6)) {
                        msg += &format!("\n    r0 {:.3e} α {:.4} r {:.3e} |d| {:.3e} probe {:+.3} {:+.3}", r[0], r[1], r[2], r[3], r[4], r[5]);
                    }
                    for j in jumps.iter().take(4) {
                        msg += &format!("\n  {j}");
                    }
                    self.retry_log.as_mut().unwrap().push(msg);
                }
                for b in self.bodies.iter_mut() {
                    b.reset_history();
                }
                let (_, n1) = self.step_split(topo, 0.5 * h, depth - 1)?;
                let (s, n2) = self.step_split(topo, 0.5 * h, depth - 1)?;
                for b in self.bodies.iter_mut() {
                    b.reset_history();
                }
                Ok((s, n1 + n2))
            }
        }
    }

    fn step_inner(&mut self, topo: &Topology, h: f64) -> Result<StepStats, SolveError> {
        use crate::stats::{self, phase};
        let tq = crate::stats::mark();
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
        let guess = self.states_from_u(topo, &pred, &u, gh);
        let u_guess = u.clone();
        let ctx = EvalCtx { t: self.t + h, h, snow: &self.snow };
        phase(stats::PREDICT, tq);
        let tq = crate::stats::mark();
        crate::system::run_stage(&self.systems, crate::system::Stage::Begin, &ctx, &guess);
        for s in self.systems.iter_mut() {
            s.begin_step(&ctx, &guess);
        }
        phase(stats::BEGIN, tq);
        let mut mat = topo.matrix.clone();
        let mut g = vec![[0.0; 6]; nv];
        let mut d = vec![[0.0; 6]; nv];
        let mut u_try = u.clone();
        let mut g_try = vec![[0.0; 6]; nv];
        let norm2 = |v: &[Vec6]| v.iter().flatten().map(|x| x * x).sum::<f64>().sqrt();
        // Six independent maxima (exact in any order), not one long chain.
        let norm_inf = |v: &[Vec6]| {
            let mut m = [0.0f64; 6];
            for x in v {
                for k in 0..6 {
                    m[k] = m[k].max(x[k].abs());
                }
            }
            m.iter().fold(0.0f64, |a, &b| a.max(b))
        };
        let dot = |a: &[Vec6], b: &[Vec6]| a.iter().zip(b).map(|(x, y)| (0..6).map(|k| x[k] * y[k]).sum::<f64>()).sum::<f64>();
        let (mut raw, mut lm) = (mat.clone(), mat.clone());
        let mut d_lm = vec![[0.0; 6]; nv];
        let mut stats = StepStats { bdf2, ..Default::default() };
        let settings = self.newton;
        let x_scale = topo.body_of_var.iter().map(|&b| self.bodies[b].x).fold(1.0f64, |m, x| m.max(x.x.abs()).max(x.y.abs()).max(x.z.abs()));
        let tol_velocity = settings.tol_velocity.max(ROUNDOFF_ULPS * f64::EPSILON * x_scale / gh);
        let mut converged = false;
        // The next iteration may be a chord step (`NewtonSettings::chord`):
        // `g` then already holds the residual at `u`.
        let mut chord_next = false;
        let mut stalled = 0usize;
        for it in 0..settings.max_iters.max(1) {
            let chord = chord_next;
            stats.iterations = it + 1;
            let r0;
            if chord {
                r0 = norm_inf(&g);
            } else {
                let tq = crate::stats::mark();
                let states = self.states_from_u(topo, &pred, &u, gh);
                mat.clear();
                self.residual_and_jacobian(topo, &pred, &u, &states, gh, &ctx, &mut g, Some(&mut mat));
                phase(stats::RESIDUAL, tq);
                r0 = norm_inf(&g);
                if it > 0 && r0 <= settings.tol_residual {
                    stats.residual = r0;
                    converged = true;
                    break;
                }
                let tq = crate::stats::mark();
                raw.clone_from(&mat);
                let factored = mat.factor(&topo.pattern);
                phase(stats::FACTOR, tq);
                factored.map_err(|Singular { var }| {
                    let body = topo.body_of_var[var];
                    SolveError::Singular { body, name: self.bodies[body].name.clone() }
                })?;
            }
            for (di, gi) in d.iter_mut().zip(g.iter()) {
                for k in 0..6 {
                    di[k] = -gi[k];
                }
            }
            mat.solve(&topo.pattern, &mut d);
            // Converge on the full Newton correction (the distance to the
            // solution Newton estimates), not the damped step actually taken.
            let correction = norm_inf(&d);
            // Diagnostic (trace only): the slope of ½‖G‖² along d by finite
            // differences at two scales, relative to the −‖G‖² a consistent
            // Jacobian predicts. ≈1 at both scales: consistent; ≈1 only at
            // the smaller: a kink nearby; at neither: the Jacobian is wrong.
            let mut probe = [0.0; 2];
            if self.newton_trace.is_some() {
                let m2 = norm2(&g) * norm2(&g);
                for (slot, eps) in [(0, 1e-4), (1, 1e-8)] {
                    for ((ut, ui), di) in u_try.iter_mut().zip(u.iter()).zip(d.iter()) {
                        for k in 0..6 {
                            ut[k] = ui[k] + eps * di[k];
                        }
                    }
                    let st = self.states_from_u(topo, &pred, &u_try, gh);
                    self.residual_f64(topo, &pred, &u_try, &st, gh, &ctx, &mut g_try);
                    probe[slot] = (norm2(&g_try) * norm2(&g_try) - m2) / (2.0 * eps) / -m2;
                }
            }
            // A Newton direction that climbs the incremental potential (the
            // Jacobian is indefinite along it: the snow's δ_p is a max of
            // planes, so the work has concave kinks where a face rides a
            // ridge) is regularized, J + λ·|diag J|, until it descends, so
            // that Φ stays the one merit function. Falling back to ‖G‖ there
            // instead lets the two merits undo each other's steps (measured:
            // A → B on Φ, B → A on ‖G‖, forever; 2026-12-07).
            if dot(&d, &g) >= 0.0 {
                let mut lam = 1e-4;
                for _ in 0..8 {
                    lam *= 10.0;
                    lm.clone_from(&raw);
                    let mut big = 0.0f64;
                    for v in 0..nv {
                        let b = lm.get(&topo.pattern, v, v);
                        big = (0..6).fold(big, |m, r| m.max(b.m[r][r].abs()));
                    }
                    for v in 0..nv {
                        let mut add = Mat6::ZERO;
                        let b = *lm.get(&topo.pattern, v, v);
                        for r in 0..6 {
                            add.m[r][r] = lam * b.m[r][r].abs().max(1e-9 * big);
                        }
                        lm.add(&topo.pattern, v, v, &add);
                    }
                    if lm.factor(&topo.pattern).is_err() {
                        continue;
                    }
                    for (di, gi) in d_lm.iter_mut().zip(g.iter()) {
                        for k in 0..6 {
                            di[k] = -gi[k];
                        }
                    }
                    lm.solve(&topo.pattern, &mut d_lm);
                    if dot(&d_lm, &g) < 0.0 {
                        d.clone_from(&d_lm);
                        stats.regularized += 1;
                        break;
                    }
                }
            }
            // Trust region (`NewtonSettings::max_move`): the trial pose is
            // the iterate's plus γh·d per body.
            if settings.max_move.is_finite() || settings.max_turn.is_finite() {
                let (mut lin, mut ang) = (0.0f64, 0.0f64);
                for di in &d {
                    lin = lin.max((di[0] * di[0] + di[1] * di[1] + di[2] * di[2]).sqrt());
                    ang = ang.max((di[3] * di[3] + di[4] * di[4] + di[5] * di[5]).sqrt());
                }
                let k = (settings.max_move / (lin * gh)).min(settings.max_turn / (ang * gh));
                if k < 1.0 {
                    for x in d.iter_mut().flatten() {
                        *x *= k;
                    }
                    stats.clipped += 1;
                }
            }
            let tq = crate::stats::mark();
            let alpha = self.line_search(topo, &pred, &u, &d, &g, gh, &ctx, &mut u_try, &mut g_try, &mut stats);
            phase(stats::LINE, tq);
            core::mem::swap(&mut u, &mut u_try);
            stats.last_correction = correction;
            stats.residual = norm_inf(&g_try);
            let trace_row = [r0, alpha, stats.residual, correction, probe[0], probe[1]];
            if let Some(t) = self.newton_trace.as_mut() {
                t.push(trace_row);
            }
            let cut = stats.residual / r0.max(1e-300);
            if (stats.last_correction <= tol_velocity && (!chord || cut < 0.25)) || stats.residual <= settings.tol_residual {
                converged = true;
                break;
            }
            // A stalled iterate (see `NewtonSettings::stall_iters`).
            if settings.stall_iters > 0 && alpha * correction <= tol_velocity {
                stalled += 1;
                if stalled >= settings.stall_iters {
                    break;
                }
            } else {
                stalled = 0;
            }
            // Not where a system's linearization went stale at the new
            // iterate (the column lists: a chord step would never re-record).
            chord_next = settings.chord && alpha == 1.0 && cut < 0.1 && self.systems.iter().all(|s| s.chord_ok());
            if chord_next {
                g.clone_from(&g_try);
            }
        }
        if !converged {
            if self.jump_report.is_some() {
                // The probe's smaller scale: 1e-8 of the correction.
                let u1: Vec<Vec6> = u.iter().zip(&d).map(|(a, b)| core::array::from_fn(|k| a[k] + 1e-8 * b[k])).collect();
                let (s0, s1) = (self.states_from_u(topo, &pred, &u, gh), self.states_from_u(topo, &pred, &u1, gh));
                let mut rows: Vec<(f64, String)> = Vec::new();
                for sys in &self.systems {
                    for i in 0..sys.term_count() {
                        let ids = sys.term_bodies(i);
                        let ids = ids.as_slice();
                        let n = ids.len();
                        let (mut a, mut b) = ([Wrench::<f64>::zero(); 3], [Wrench::<f64>::zero(); 3]);
                        let (mut st0, mut st1) = ([s0[ids[0]]; 3], [s1[ids[0]]; 3]);
                        for (j, &bi) in ids.iter().enumerate() {
                            st0[j] = s0[bi];
                            st1[j] = s1[bi];
                        }
                        sys.eval_f64(i, &ctx, &st0[..n], &mut a[..n]);
                        sys.eval_f64(i, &ctx, &st1[..n], &mut b[..n]);
                        let jump = (0..n).map(|j| (a[j].f - b[j].f).norm().max((a[j].t - b[j].t).norm())).fold(0.0, f64::max);
                        if jump > 0.0 {
                            rows.push((jump, format!("{} term {i}: Δ {jump:.3e} (force {:.3e})", sys.name(), a[0].f.norm())));
                        }
                    }
                }
                rows.sort_by(|p, q| q.0.total_cmp(&p.0));
                self.jump_report = Some(rows.into_iter().take(8).map(|r| r.1).collect());
            }
            return Err(SolveError::NoConvergence { iterations: stats.iterations, last_correction: stats.last_correction });
        }
        stats.guess_dev = u.iter().zip(&u_guess).map(|(a, b)| (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max).max(0.05 * (3..6).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max)) * gh).fold(0.0, f64::max);
        if let Some(m) = self.max_stray
            && self.split_left
            && stats.guess_dev > m
        {
            return Err(SolveError::Strayed { dev: stats.guess_dev });
        }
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
        let tq = crate::stats::mark();
        crate::system::run_stage(&self.systems, crate::system::Stage::Raise, &ctx, &states);
        crate::system::run_stage(&self.systems, crate::system::Stage::Commit, &ctx, &states);
        for s in self.systems.iter_mut() {
            s.commit(&ctx, &states);
        }
        crate::stats::phase(crate::stats::COMMIT, tq);
        let tq = crate::stats::mark();
        for s in self.systems.iter() {
            s.imprint(&states, &mut self.snow);
        }
        self.snow.finish_step();
        crate::stats::phase(crate::stats::IMPRINT, tq);
        Ok(stats)
    }

    fn states_from_u(&self, topo: &Topology, pred: &[Pred], u: &[Vec6], gh: f64) -> Vec<BodyState<f64>> {
        // Bodies that are variables are set below; only the others' states
        // are read from them.
        let mut out: Vec<BodyState<f64>> = self.bodies.iter().zip(&topo.var_of_body).map(|(b, v)| if v.is_some() { BodyState { x: b.x, r: Mat3::identity(), v: b.v, w: b.w } } else { b.state() }).collect();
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
        mat: Option<&mut BlockMatrix>,
    ) {
        // Inertia and gravity, per body on the workers with the force
        // terms (each written before any force is added, as in order).
        let jac = mat.is_some();
        let inertia = |k: usize, o: &mut TermOut| {
            let bi = topo.body_of_var[k];
            let b = &self.bodies[bi];
            let p = &pred[k];
            let s = seed::<6>(&states[bi], Some(0), gh, 1.0);
            let ib = Mat3::<Dual<6>>::cst(&b.inertia);
            let l = s.r.mul(&ib).mul(&s.r.transpose()).mul_vec(s.w);
            let pl = Vec3::new(u[k][0], u[k][1], u[k][2]) * b.mass;
            let grav = self.gravity * (b.mass * gh);
            let lin = pl - p.ph - grav;
            (o.k, o.slots) = (1, [Some(k), None, None]);
            o.val[0] = [lin.x, lin.y, lin.z, l.x.val() - p.lh.x, l.y.val() - p.lh.y, l.z.val() - p.lh.z];
            if jac {
                let blk = &mut o.blk[0][0];
                *blk = Mat6::ZERO;
                for i in 0..3 {
                    blk.m[i][i] = b.mass;
                }
                for (i, li) in [l.x, l.y, l.z].iter().enumerate() {
                    for j in 0..3 {
                        blk.m[3 + i][3 + j] = li.d[3 + j];
                    }
                }
                o.idx[0][0] = topo.pattern.idx(k, k);
            }
        };
        // Forces: G −= γh·W, J −= γh·∂W/∂u.
        assemble_forces(&self.systems, topo, states, gh, 1.0, -gh, ctx, g, mat, Some((topo.body_of_var.len(), &inertia)));
    }

    /// Step length along the Newton direction d.
    ///
    /// For the conservative forces, the step equation is the stationarity
    /// of an incremental potential: G = ∇ᵤΦ with
    /// Φ(u) = ½(u − û)ᵀM(u − û) + E(x(u)). The slope of Φ along d is then
    /// s(α) = d·G(u + αd), computed from residuals alone. The line search
    /// takes the full step if Φ still descends at α = 1, and otherwise finds
    /// the minimiser of Φ along d (zero of s, Illinois on a sign bracket) to
    /// |s| ≤ C2·|s(0)| (strong Wolfe). This is the right globalisation for
    /// stiff contact: Φ is convex and C¹ through contact onset and the
    /// elastic→virgin kink, whereas ‖G‖ is kinked there and backtracking on
    /// it crawls (measured: glacier snow, α ≈ 1/64 for 30 iterations).
    ///
    /// If d does not descend Φ (s(0) ≥ 0: the Jacobian is not positive
    /// definite there: rotations, friction, buckling), fall back to
    /// backtracking on ‖G‖₂, for which the exact Newton direction always
    /// descends. Leaves the accepted point in u_try and its residual in g_try.
    #[allow(clippy::too_many_arguments)]
    fn line_search(
        &self,
        topo: &Topology,
        pred: &[Pred],
        u: &[Vec6],
        d: &[Vec6],
        g: &[Vec6],
        gh: f64,
        ctx: &EvalCtx,
        u_try: &mut [Vec6],
        g_try: &mut [Vec6],
        stats: &mut StepStats,
    ) -> f64 {
        const C2: f64 = 0.25;
        const MAX_EVALS: usize = 40;
        let dot = |a: &[Vec6], b: &[Vec6]| a.iter().zip(b).map(|(x, y)| (0..6).map(|k| x[k] * y[k]).sum::<f64>()).sum::<f64>();
        let norm2 = |v: &[Vec6]| dot(v, v).sqrt();
        let eval = |alpha: f64, u_try: &mut [Vec6], g_try: &mut [Vec6]| {
            for ((ut, ui), di) in u_try.iter_mut().zip(u).zip(d) {
                for k in 0..6 {
                    ut[k] = ui[k] + alpha * di[k];
                }
            }
            let st = self.states_from_u(topo, pred, u_try, gh);
            self.residual_f64(topo, pred, u_try, &st, gh, ctx, g_try);
        };
        let s0 = dot(d, g);
        eval(1.0, u_try, g_try);
        if s0 < 0.0 {
            let s1 = dot(d, g_try);
            if s1 <= C2 * -s0 {
                return 1.0;
            }
            // Bracket [a, b] with s(a) < 0 < s(b).
            let (mut a, mut sa, mut b, mut sb) = (0.0, s0, 1.0, s1);
            let mut side = 0i8;
            for _ in 0..MAX_EVALS {
                let mut c = (a * sb - b * sa) / (sb - sa);
                if !(c > a && c < b) {
                    c = 0.5 * (a + b);
                }
                eval(c, u_try, g_try);
                stats.line_evals += 1;
                let sc = dot(d, g_try);
                if sc.abs() <= C2 * -s0 {
                    return c;
                }
                if sc < 0.0 {
                    (a, sa) = (c, sc);
                    if side == -1 {
                        sb *= 0.5;
                    }
                    side = -1;
                } else {
                    (b, sb) = (c, sc);
                    if side == 1 {
                        sa *= 0.5;
                    }
                    side = 1;
                }
                if b - a <= 1e-12 {
                    break;
                }
            }
            // Bracket exhausted: the left end still descends Φ.
            if a > 0.0 {
                eval(a, u_try, g_try);
                stats.line_evals += 1;
                return a;
            }
            eval(1.0, u_try, g_try);
            stats.line_evals += 1;
        }
        stats.non_descent += 1;
        let m0 = norm2(g);
        let mut alpha = 1.0;
        while norm2(g_try) > (1.0 - 1e-4 * alpha) * m0 && alpha >= 1.0 / 1024.0 {
            alpha *= 0.5;
            eval(alpha, u_try, g_try);
            stats.line_evals += 1;
        }
        alpha
    }

    #[allow(clippy::too_many_arguments)]
    fn residual_f64(&self, topo: &Topology, pred: &[Pred], u: &[Vec6], states: &[BodyState<f64>], gh: f64, ctx: &EvalCtx, g: &mut [Vec6]) {
        for (k, &bi) in topo.body_of_var.iter().enumerate() {
            let b = &self.bodies[bi];
            let p = &pred[k];
            let r = &states[bi].r;
            let l = r.mul(&b.inertia).mul(&r.transpose()).mul_vec(states[bi].w);
            let lin = Vec3::new(u[k][0], u[k][1], u[k][2]) * b.mass - p.ph - self.gravity * (b.mass * gh);
            g[k] = [lin.x, lin.y, lin.z, l.x - p.lh.x, l.y - p.lh.y, l.z - p.lh.z];
        }
        crate::system::run_stage(&self.systems, crate::system::Stage::Eval, ctx, states);
        let terms = term_list(&self.systems);
        // In place on the workers, into outputs kept from call to call.
        let mut outs = F64_OUT.with(|b| b.take());
        outs.resize(terms.len(), (TermBodies::one(0), [Wrench::<f64>::zero(); 3]));
        par_fill(&mut outs, |t, o| {
            let (si, i) = terms[t];
            let s = &self.systems[si];
            let tb = s.term_bodies(i);
            let ids = tb.as_slice();
            let n = ids.len();
            let mut st = [states[ids[0]]; 3];
            for (j, &b) in ids.iter().enumerate() {
                st[j] = states[b];
            }
            let mut out = [Wrench::<f64>::zero(); 3];
            s.eval_f64(i, ctx, &st[..n], &mut out[..n]);
            *o = (tb, out);
        });
        for (tb, out) in &outs {
            for (j, &b) in tb.as_slice().iter().enumerate() {
                if let Some(v) = topo.var_of_body[b] {
                    let w = &out[j];
                    let c = [w.f.x, w.f.y, w.f.z, w.t.x, w.t.y, w.t.z];
                    for r in 0..6 {
                        g[v][r] -= gh * c[r];
                    }
                }
            }
        }
        F64_OUT.with(|b| *b.borrow_mut() = outs);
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
            assemble_forces(&self.systems, topo, &states, 1.0, 0.0, -1.0, &ctx, &mut g, Some(&mut mat), None);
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
        assemble_forces(&self.systems, &topo, &states, 1.0, 0.0, -1.0, &ctx, &mut g, Some(&mut mat), None);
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
/// Every (system, term) pair, in assembly order.
fn term_list(systems: &[Box<dyn ForceSystem>]) -> Vec<(usize, usize)> {
    systems.iter().enumerate().flat_map(|(si, s)| (0..s.term_count()).map(move |i| (si, i))).collect()
}

/// Worker threads for term evaluation: EDGE_THREADS, else the machine's
/// parallelism (at most 16). Terms are evaluated independently and summed
/// in a fixed order, so results do not depend on it.
fn threads() -> usize {
    static N: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *N.get_or_init(|| {
        std::env::var("EDGE_THREADS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| std::thread::available_parallelism().map_or(1, |n| n.get().min(16)))
            .max(1)
    })
}

/// f(0), …, f(n − 1), computed on up to [`threads`] threads of the
/// persistent pool ([`crate::pool`]), in index order whichever thread ran
/// each.
#[track_caller]
pub(crate) fn par_map<R: Send>(n: usize, f: impl Fn(usize) -> R + Sync) -> Vec<R> {
    let k = threads().min(n);
    if k <= 1 || crate::pool::in_worker() {
        return (0..n).map(f).collect();
    }
    let slots = crate::pool::Slots((0..n).map(|_| std::cell::UnsafeCell::new(None)).collect());
    let task = |i: usize| {
        let v = f(i);
        // SAFETY: index i is claimed by exactly one task.
        unsafe { slots.put(i, v) };
    };
    crate::pool::Pool::get(threads()).run(std::panic::Location::caller(), n, &task);
    slots.0.into_iter().map(|c| c.into_inner().expect("term output")).collect()
}

/// Run `f(i, &mut out[i])` for every i on the pool, in place (serially
/// inside a worker or with one thread). Unlike [`par_map`] nothing is
/// allocated or moved: for large outputs reused from call to call.
#[track_caller]
pub(crate) fn par_fill<R: Send>(out: &mut [R], f: impl Fn(usize, &mut R) + Sync) {
    let n = out.len();
    if threads().min(n) <= 1 || crate::pool::in_worker() {
        for (i, r) in out.iter_mut().enumerate() {
            f(i, r);
        }
        return;
    }
    struct Ptr<R>(*mut R);
    // SAFETY: each task touches only its own element.
    unsafe impl<R: Send> Sync for Ptr<R> {}
    let p = Ptr(out.as_mut_ptr());
    let task = |i: usize| {
        let p = &p;
        // SAFETY: index i < n is claimed by exactly one task.
        f(i, unsafe { &mut *p.0.add(i) });
    };
    crate::pool::Pool::get(threads()).run(std::panic::Location::caller(), n, &task);
}

/// One term's wrenches on its bodies, times the assembly's scale: values,
/// and the derivative blocks (body a's wrench by body b's coordinates)
/// with their indices in the pattern. Filled by the workers, so that the
/// serial assembly only adds.
#[derive(Clone)]
struct TermOut {
    k: usize,
    slots: [Option<usize>; 3],
    val: [[f64; 6]; 3],
    blk: [[Mat6; 3]; 3],
    idx: [[usize; 3]; 3],
}

impl Default for TermOut {
    fn default() -> Self {
        Self { k: 0, slots: [None; 3], val: [[0.0; 6]; 3], blk: [[Mat6::ZERO; 3]; 3], idx: [[0; 3]; 3] }
    }
}

thread_local! {
    /// [`World::residual_f64`]'s term outputs, kept from call to call.
    static F64_OUT: std::cell::RefCell<Vec<(TermBodies, [Wrench<f64>; 3])>> = const { std::cell::RefCell::new(Vec::new()) };
    /// [`assemble_forces`]' term outputs, kept from call to call.
    static TERM_OUT: std::cell::RefCell<Vec<TermOut>> = const { std::cell::RefCell::new(Vec::new()) };
}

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
    mat: Option<&mut BlockMatrix>,
    first: Option<(usize, &FirstOut)>,
) {
    crate::system::run_stage(systems, crate::system::Stage::Eval, ctx, states);
    let terms = term_list(systems);
    // Outputs: `first`'s (each sets its variable's G entry), then the terms'.
    let n0 = first.map_or(0, |f| f.0);
    let n = n0 + terms.len();
    let mut outs = TERM_OUT.with(|b| b.take());
    if outs.len() < n {
        outs.resize(n, TermOut::default());
    }
    let jac = mat.is_some().then_some(&topo.pattern);
    par_fill(&mut outs[..n], |t, o| {
        if t < n0 {
            return (first.expect("first").1)(t, o);
        }
        let (si, i) = terms[t - n0];
        let s = &systems[si];
        let tb = s.term_bodies(i);
        let ids = tb.as_slice();
        match ids.len() {
            1 => eval_term::<6>(ids, topo, states, ax, av, scale, jac, o, |st, out| s.eval_d6(i, ctx, st, out)),
            2 => eval_term::<12>(ids, topo, states, ax, av, scale, jac, o, |st, out| s.eval_d12(i, ctx, st, out)),
            _ => eval_term::<18>(ids, topo, states, ax, av, scale, jac, o, |st, out| s.eval_d18(i, ctx, st, out)),
        }
    });
    // Summed in output order. Split by block and variable ranges over the
    // workers, each sum keeps that order (bit-identical at any thread count).
    let nb = mat.as_ref().map_or(0, |m| m.blocks.len());
    let nv = g.len();
    struct Dst(*mut Vec6, *mut Mat6);
    // SAFETY: each chunk writes only its own disjoint ranges.
    unsafe impl Sync for Dst {}
    let dst = Dst(g.as_mut_ptr(), mat.map_or(std::ptr::null_mut(), |m| m.blocks.as_mut_ptr()));
    let has_m = nb > 0;
    let outs_ref = &outs[..n];
    // A few chunks: the merge is short and memory-bound, so waking every
    // worker would cost more than it saves.
    let chunks = if threads() <= 1 || crate::pool::in_worker() { 1 } else { threads().min(4) };
    let merge = |c: usize| {
        let dst = &dst;
        let (b0, b1, v0, v1) = (c * nb / chunks, (c + 1) * nb / chunks, c * nv / chunks, (c + 1) * nv / chunks);
        for (t, o) in outs_ref.iter().enumerate() {
            if t < n0 {
                let va = o.slots[0].expect("slot");
                if (v0..v1).contains(&va) {
                    // SAFETY: va < nv, in this chunk's range only.
                    unsafe { *dst.0.add(va) = o.val[0] };
                }
                let k = o.idx[0][0];
                if has_m && (b0..b1).contains(&k) {
                    // SAFETY: k < nb, in this chunk's range only.
                    unsafe { (*dst.1.add(k)).add_assign(&o.blk[0][0]) };
                }
                continue;
            }
            for a in 0..o.k {
                let Some(va) = o.slots[a] else { continue };
                if (v0..v1).contains(&va) {
                    // SAFETY: as above.
                    let gv = unsafe { &mut *dst.0.add(va) };
                    for r in 0..6 {
                        gv[r] += o.val[a][r];
                    }
                }
                if has_m {
                    for bj in 0..o.k {
                        let k = o.idx[a][bj];
                        if o.slots[bj].is_some() && (b0..b1).contains(&k) {
                            // SAFETY: as above.
                            unsafe { (*dst.1.add(k)).add_assign(&o.blk[a][bj]) };
                        }
                    }
                }
            }
        }
    };
    if chunks == 1 {
        merge(0);
    } else {
        crate::pool::Pool::get(threads()).run(std::panic::Location::caller(), chunks, &merge);
    }
    TERM_OUT.with(|b| *b.borrow_mut() = outs);
}

/// Outputs written before the terms' (inertia): output k sets its
/// variable's G entry.
type FirstOut<'a> = dyn Fn(usize, &mut TermOut) + Sync + 'a;

#[allow(clippy::too_many_arguments)]
fn eval_term<const N: usize>(
    ids: &[BodyId],
    topo: &Topology,
    states: &[BodyState<f64>],
    ax: f64,
    av: f64,
    scale: f64,
    jac: Option<&Pattern>,
    o: &mut TermOut,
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
    (o.k, o.slots) = (k, slots);
    for a in 0..k {
        let w = &out[a];
        let comps = [w.f.x, w.f.y, w.f.z, w.t.x, w.t.y, w.t.z];
        for r in 0..6 {
            o.val[a][r] = scale * comps[r].val();
        }
        let (Some(p), Some(va)) = (jac, slots[a]) else { continue };
        for bj in 0..k {
            let Some(vb) = slots[bj] else { continue };
            o.idx[a][bj] = p.idx(va, vb);
            let blk = &mut o.blk[a][bj];
            for r in 0..6 {
                for c in 0..6 {
                    blk.m[r][c] = scale * comps[r].d[6 * bj + c];
                }
            }
        }
    }
}
