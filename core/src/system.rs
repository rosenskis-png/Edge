//! Force systems: everything that pushes on bodies.
//!
//! A system is a set of *terms*. Each term acts on at most three bodies and
//! is a pure function of their states (plus history the system holds, which
//! changes only in [`ForceSystem::commit`] after a step is accepted). Terms
//! are written once, generic over [`Real`]; the solver evaluates them with
//! dual numbers to get the exact Jacobian. The [`forward_terms!`] macro wires
//! a generic `term` method to the object-safe trait methods.

use crate::body::{BodyId, BodyState, Wrench};
use crate::math::Dual;
use crate::snow::Snow;
use core::any::Any;

/// Read-only context available while evaluating terms.
#[derive(Clone, Copy, Debug)]
pub struct EvalCtx<'a> {
    /// Time at the end of the step being solved.
    pub t: f64,
    /// Step size.
    pub h: f64,
    /// The snow, including its memory as of the start of the step (memory
    /// changes only between steps, in [`ForceSystem::imprint`]).
    pub snow: &'a Snow,
}

/// The bodies a term acts on (one to three).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TermBodies {
    ids: [BodyId; 3],
    n: u8,
}

impl TermBodies {
    pub fn one(a: BodyId) -> Self {
        Self { ids: [a, a, a], n: 1 }
    }
    pub fn two(a: BodyId, b: BodyId) -> Self {
        assert_ne!(a, b, "a term may not act twice on one body");
        Self { ids: [a, b, b], n: 2 }
    }
    pub fn three(a: BodyId, b: BodyId, c: BodyId) -> Self {
        assert!(a != b && b != c && a != c, "a term may not act twice on one body");
        Self { ids: [a, b, c], n: 3 }
    }
    pub fn as_slice(&self) -> &[BodyId] {
        &self.ids[..self.n as usize]
    }
}

/// A move of the world's origin ([`crate::world::World::shift_origin`]):
/// every position becomes x − `d`, every column index (i, j) becomes
/// (i − `cols`.0, j − `cols`.1), and every column tile key (p, q) becomes
/// (p − `tiles`.0, q − `tiles`.1). `d` in plan is a whole number of
/// column tiles, so the column grid stays on its cells.
#[derive(Clone, Copy, Debug)]
pub struct Shift {
    pub d: crate::math::Vec3,
    pub cols: (i64, i64),
    pub tiles: (i64, i64),
}

pub trait ForceSystem: Any + Send + Sync {
    fn name(&self) -> &str;
    fn term_count(&self) -> usize;
    fn term_bodies(&self, i: usize) -> TermBodies;

    /// Wrench on each of the term's bodies, in the order of `term_bodies`.
    fn eval_f64(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<f64>], out: &mut [Wrench<f64>]);
    fn eval_d6(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<Dual<6>>], out: &mut [Wrench<Dual<6>>]);
    fn eval_d12(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<Dual<12>>], out: &mut [Wrench<Dual<12>>]);
    fn eval_d18(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<Dual<18>>], out: &mut [Wrench<Dual<18>>]);

    /// Called before each step's solve with the solver's initial guess of
    /// the end-of-step states (indexed by `BodyId`): precompute what the
    /// step's evaluations share. A retried step calls it again.
    fn begin_step(&mut self, _ctx: &EvalCtx, _guess: &[BodyState<f64>]) {}

    /// Whether the residual last evaluated came from a linearization the
    /// system still holds valid (the column contact's frozen lists within
    /// their recording's reach), so that a chord step may reuse the
    /// factored Jacobian without re-recording. True by default.
    fn chord_ok(&self) -> bool {
        true
    }

    /// Called once per accepted step with the final states of all bodies
    /// (indexed by `BodyId`). History-dependent systems update their own
    /// state here; the snow is still as it was during the step.
    fn commit(&mut self, _ctx: &EvalCtx, _states: &[BodyState<f64>]) {}

    /// Called after every system has committed: leave marks in the snow.
    /// Writes must be order-independent (memory only takes maxima).
    fn imprint(&self, _states: &[BodyState<f64>], _snow: &mut Snow) {}

    /// The world's origin moved between steps: move every world-frame
    /// position and column index the system keeps from one step to the
    /// next ([`Shift`]). Systems that keep none (forces from relative poses,
    /// velocities and directions only) leave the default.
    fn shift_origin(&mut self, _s: &Shift) {}

    /// Stored (elastic) energy, for energy-balance checks. Zero by default.
    fn potential_energy(&self, _states: &[BodyState<f64>]) -> f64 {
        0.0
    }

    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// Implements the evaluation methods of [`ForceSystem`] by forwarding to an
/// inherent generic method
/// `fn term<T: Real>(&self, i: usize, ctx: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>])`.
#[macro_export]
macro_rules! forward_terms {
    () => {
        fn eval_f64(&self, i: usize, ctx: &$crate::system::EvalCtx<'_>, s: &[$crate::body::BodyState<f64>], out: &mut [$crate::body::Wrench<f64>]) {
            self.term(i, ctx, s, out)
        }
        fn eval_d6(&self, i: usize, ctx: &$crate::system::EvalCtx<'_>, s: &[$crate::body::BodyState<$crate::math::Dual<6>>], out: &mut [$crate::body::Wrench<$crate::math::Dual<6>>]) {
            self.term(i, ctx, s, out)
        }
        fn eval_d12(&self, i: usize, ctx: &$crate::system::EvalCtx<'_>, s: &[$crate::body::BodyState<$crate::math::Dual<12>>], out: &mut [$crate::body::Wrench<$crate::math::Dual<12>>]) {
            self.term(i, ctx, s, out)
        }
        fn eval_d18(&self, i: usize, ctx: &$crate::system::EvalCtx<'_>, s: &[$crate::body::BodyState<$crate::math::Dual<18>>], out: &mut [$crate::body::Wrench<$crate::math::Dual<18>>]) {
            self.term(i, ctx, s, out)
        }
        fn as_any(&self) -> &dyn core::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn core::any::Any {
            self
        }
    };
}
