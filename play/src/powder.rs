//! Flight build, deep-snow prototype (best guesses, not data): what a
//! buried ski meets that the column contact does not give it.
//!
//! The column contact pushes on the underside only, along its normal,
//! with a pressure set by depth alone. Two things are missing in deep
//! snow, and this system adds a guess for each, per ski node:
//!
//! 1. Snow inertia on the base. Snow the base drives into is set moving
//!    at the base's normal speed v_n: a momentum flux ρ₀·v_n² over the
//!    buried base (width × length), along the base normal, when v_n > 0.
//!    In a straight run v_n ≈ 0 (the ski runs in its own trench); in a
//!    skid across the line the base meets new snow.
//! 2. The top face. A ski skidding base-first ploughs with its base (the
//!    columns, plus 1.); the snow above it flows over the top and resists
//!    with only the overburden's friction (≈ 10 N), so nothing is added.
//!    When the top leads (a caught edge), the top face pushes the snow
//!    over its projected height (width·sin θ_top + thickness, at most the
//!    burial) with p_v(d) + ρ₀·v⊥², against the motion across the ski.
//!    The edge face (thickness) always takes the same pressure.
//!
//! First guess, superseded (kept in the record): a wall of the full
//! height above the top surface, d_top × length. It held a planted ski
//! straight against any leg torque, and snapped a pivoted ski back.
//!
//! Known gaps (road bumps): the side wall is assumed virgin (a ski moving
//! back into its own trench should meet nothing); the static wall
//! pressure p_v(d) borrows the vertical law for a sideways crush; the
//! ski's width is one constant, not its sidecut; min/max kinks in the
//! Jacobian.
use edge_core::body::{BodyId, BodyState, Wrench};
use edge_core::math::{Real, Vec3};
use edge_core::snow::{Snowpack, ramp_r};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};

/// Half the ski's thickness (m): node to top surface.
const HALF_THICK: f64 = 0.01;
/// Density of the new snow pushed aside (kg/m³). Guess.
pub const RHO_NEW: f64 = 100.0;
/// Default speed (m/s) over which the face force's direction is smoothed.
/// Numerical.
pub const V0: f64 = 0.1;
/// Ski width under the foot (m), one value for the whole ski. Guess.
const WIDTH: f64 = 0.10;

pub struct BuriedSki {
    pub pack: Snowpack,
    /// Each ski node and the length of ski (m) it stands for.
    pub nodes: Vec<(BodyId, f64)>,
    pub rho: f64,
    /// Which parts are on (for comparison runs).
    pub inertia: bool,
    pub faces: bool,
    /// Scale on the top face (1: on; 0: the edge face alone).
    pub top: f64,
    /// Scale on the static wall pressure p_v(d).
    pub wall: f64,
    /// Speed (m/s) over which the face force's direction is smoothed.
    pub v0: f64,
}

impl BuriedSki {
    fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let b = &s[0];
        let len = self.nodes[i].1;
        let t = &ctx.snow.terrain;
        let n = Vec3::cst(t.normal(b.x.x.val(), b.x.y.val()));
        let u = b.r.col(2);
        // Depth of the node (ski mid-plane) below the surface.
        let h: T = t.height(b.x.x, b.x.y);
        let d: T = (h - b.x.z) * n.z;
        if d.val() <= -HALF_THICK {
            out[0] = Wrench::zero();
            return;
        }
        let mut f = Vec3::<T>::zero();
        // 1. Inertia on the buried base.
        if self.inertia {
            let buried = (ramp_r(d + T::cst(HALF_THICK), 1e-3) * T::cst(1.0 / (2.0 * HALF_THICK))).min_r(T::cst(1.0));
            let vn = -b.v.dot(u);
            if vn.val() > 0.0 {
                f += u * (vn * vn * T::cst(self.rho * WIDTH * len) * buried);
            }
        }
        // 2. Edge face, and the top face when the top leads.
        if self.faces {
            let a = b.r.col(0);
            let at = a - n * a.dot(n);
            let at = at * (T::cst(1.0) / (at.norm2() + T::cst(1e-12)).sqrt());
            let vt = b.v - n * b.v.dot(n);
            let vp = vt - at * vt.dot(at);
            let v2 = vp.norm2();
            let vm = (v2 + T::cst(self.v0 * self.v0)).sqrt();
            let e = vp * (T::cst(1.0) / vm);
            let top = ramp_r(u.dot(e), 1e-3) * T::cst(self.top);
            let burial = ramp_r(d + T::cst(HALF_THICK), 1e-3);
            let face = (top * T::cst(WIDTH) + T::cst(2.0 * HALF_THICK)).min_r(burial);
            let p = self.pack.virgin(ramp_r(d, 1e-3)) * T::cst(self.wall) + v2 * self.rho;
            f -= e * (p * face * len);
        }
        out[0] = Wrench::at(f, Vec3::cst(Vec3::ZERO));
    }
}

impl ForceSystem for BuriedSki {
    fn name(&self) -> &str {
        "buried ski (prototype)"
    }
    fn term_count(&self) -> usize {
        self.nodes.len()
    }
    fn term_bodies(&self, i: usize) -> TermBodies {
        TermBodies::one(self.nodes[i].0)
    }
    edge_core::forward_terms!();
}
