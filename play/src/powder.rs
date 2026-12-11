//! Flight build, deep-snow prototype (best guesses, not data): the work
//! the column contact does not do when a buried ski moves sideways.
//!
//! The column law does work only through faces inclined to a column: a
//! base pressed down into it, a rockered shovel running over it. A column
//! entered *sideways at depth δ*, through the ski's vertical edge, is
//! crushed to δ with no work done; the snow is compacted for free, and a
//! flat ski skids across deep snow with nothing but its friction to stop
//! it. Energy says what is missing: sweeping the leading edge across
//! virgin snow costs the column's crush work per area, Ψ_v(δ) = ∫₀^δ p_v,
//! for each metre of ski, so a force Ψ_v(δ_lead)·length against the motion
//! across the ski (δ_lead: the leading bottom edge's depth below the
//! undisturbed surface). A column already crushed to δ_p (the ski's own
//! trench, read from the column memory one cell ahead of the edge) costs
//! only Ψ_v(δ_lead) − Ψ_v(δ_p). The snow swept is set moving with the
//! ski: a momentum flux ρ₀·(δ_lead − δ_p)·v⊥² per metre on top.
//!
//! A ski edged base-first raises its leading edge (δ_lead small: the base
//! does the crushing, through the column law); one caught top-first drops
//! it (δ_lead large). No separate face terms are needed.
//!
//! Second, snow inertia on the base: snow the base drives into at normal
//! speed v_n is set moving by a compaction front, a pressure
//! ρ₀·v_n²/(1 − ρ₀/ρ_f) over the buried base (width × length).
//!
//! Superseded guesses (kept in docs/functional-branch.md, steps 2 and 3):
//! a wall of the full height above the top surface; a wall pressure
//! p_v(d) over the edge and top faces.
//!
//! Known gaps: one width for the whole ski (no sidecut); the trench read
//! at one point per node; the forward direction is left to the columns.
use edge_core::body::{BodyId, BodyState, Wrench};
use edge_core::math::{Real, Vec3};
use edge_core::snow::{Snowpack, ramp_r};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};

/// Half the ski's thickness (m): node to base or top surface.
const HALF_THICK: f64 = 0.01;
/// Half the ski's width (m), one value for the whole ski. Guess.
const HALF_W: f64 = 0.05;
/// Density of the new snow (kg/m³), and the density it compacts to. Guess.
pub const RHO_NEW: f64 = 100.0;
const RHO_FINAL: f64 = 350.0;
/// Default speed (m/s) over which the direction of the sideways force is
/// smoothed. Numerical.
pub const V0: f64 = 0.1;

pub struct BuriedSki {
    pub pack: Snowpack,
    /// Each ski node and the length of ski (m) it stands for.
    pub nodes: Vec<(BodyId, f64)>,
    pub rho: f64,
    /// Which parts are on (for comparison runs).
    pub inertia: bool,
    pub sweep: bool,
    /// Read the column memory (trench) ahead of the leading edge.
    pub memory: bool,
    pub v0: f64,
    /// Per node, the column memory δ_p one cell outside the +y and −y
    /// edges, read at the start of each step from the solver's guess and
    /// held through the step (a lookup that jumps from cell to cell inside
    /// the Newton iteration stops it converging).
    pub trench: Vec<[f64; 2]>,
    /// Largest depth (m) the sweep charges: 80% of the soft layers'
    /// compaction capacity.
    pub cap: f64,
}

impl BuriedSki {
    fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let b = &s[0];
        let len = self.nodes[i].1;
        let snow = ctx.snow;
        let t = &snow.terrain;
        let n = Vec3::cst(t.normal(b.x.x.val(), b.x.y.val()));
        let u = b.r.col(2);
        let h: T = t.height(b.x.x, b.x.y);
        let d = h - b.x.z;
        out[0] = Wrench::zero();
        if d.val() < -(HALF_W + HALF_THICK) {
            return;
        }
        let mut f = Vec3::<T>::zero();
        if self.inertia {
            let buried = (ramp_r(d + T::cst(HALF_THICK), 1e-3) * T::cst(1.0 / (2.0 * HALF_THICK))).min_r(T::cst(1.0));
            let vn = -b.v.dot(u);
            if vn.val() > 0.0 {
                f += u * (vn * vn * T::cst(self.rho / (1.0 - self.rho / RHO_FINAL) * 2.0 * HALF_W * len) * buried);
            }
        }
        if self.sweep {
            let a = b.r.col(0);
            let at = a - n * a.dot(n);
            let at = at * (T::cst(1.0) / (at.norm2() + T::cst(1e-12)).sqrt());
            let vt = b.v - n * b.v.dot(n);
            let vp = vt - at * vt.dot(at);
            let v2 = vp.norm2();
            let e = vp * (T::cst(1.0) / (v2 + T::cst(self.v0 * self.v0)).sqrt());
            // The leading bottom edge: half a width toward the motion.
            let side = b.r.col(1).dot(e);
            let p = b.x + b.r.col(1) * (side * T::cst(HALF_W)) - u * T::cst(HALF_THICK);
            let hp: T = t.height(p.x, p.y);
            // Swept depth, held within the soft layers: below them the hard
            // base takes over, the column law's own edges carry it, and
            // Ψ_v climbs too steeply for the solver near the capacity.
            let dl = (hp - p.z).min_r(T::cst(self.cap));
            if dl.val() > 0.0 {
                // The trench ahead, blended between the two edges' readings
                // by which side leads.
                let [mp, mn] = self.trench.get(i).copied().unwrap_or([0.0; 2]);
                let wp = (side + T::cst(1.0)) * T::cst(0.5);
                let wn = T::cst(1.0) - wp;
                let psi_m = wp * T::cst(self.pack.virgin_energy_f64(mp)) + wn * T::cst(self.pack.virgin_energy_f64(mn));
                let m = wp * T::cst(mp) + wn * T::cst(mn);
                let work = ramp_r(self.pack.virgin_energy(dl) - psi_m, 0.5);
                let swept = ramp_r(dl - m, 1e-3);
                f -= e * ((work + swept * v2 * self.rho) * len);
            }
        }
        out[0] = Wrench::at(f, Vec3::cst(Vec3::ZERO));
    }
}

impl ForceSystem for BuriedSki {
    fn name(&self) -> &str {
        "buried ski (prototype)"
    }
    fn begin_step(&mut self, ctx: &EvalCtx, guess: &[BodyState<f64>]) {
        let cols = &ctx.snow.columns;
        let c = cols.cell();
        self.trench.clear();
        for &(id, _) in &self.nodes {
            if !self.memory {
                self.trench.push([0.0; 2]);
                continue;
            }
            let b = &guess[id];
            let y = b.r.col(1);
            let at = |sgn: f64| {
                let q = b.x + y * (sgn * (HALF_W + c));
                cols.get((q.x / c).floor() as i64, (q.y / c).floor() as i64)
            };
            self.trench.push([at(1.0), at(-1.0)]);
        }
    }
    fn term_count(&self) -> usize {
        self.nodes.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::one(self.nodes[i].0)
    }
    edge_core::forward_terms!();
}
