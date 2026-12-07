//! Rigid bodies: the only kind of degree of freedom in the simulation.
//!
//! Every body has 6 DOF. The state is the centre-of-mass position, the
//! orientation (body → world), the centre-of-mass velocity and the angular
//! velocity, both in world coordinates. Rotation perturbations are always
//! left (world-frame) perturbations: R → exp([δθ]×)·R.

use crate::math::{Mat3, Quat, Real, Vec3};

pub type BodyId = usize;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    /// Integrated by the solver.
    Dynamic,
    /// Never moves (test-bench ground, anchors).
    Fixed,
}

/// State one step back, kept for the two-step (BDF2) integrator.
#[derive(Clone, Copy, Debug)]
pub(crate) struct History {
    pub x: Vec3,
    pub q: Quat,
    pub v: Vec3,
    pub w: Vec3,
    /// Linear and angular (world, about the CoM) momentum.
    pub p: Vec3,
    pub l: Vec3,
}

#[derive(Clone, Debug)]
pub struct Body {
    pub name: String,
    pub mass: f64,
    /// Inertia tensor about the CoM in body coordinates.
    pub inertia: Mat3,
    pub x: Vec3,
    pub q: Quat,
    pub v: Vec3,
    pub w: Vec3,
    pub motion: Motion,
    pub(crate) hist: Option<History>,
}

impl Body {
    pub fn new(name: impl Into<String>, mass: f64, inertia: Mat3, x: Vec3, q: Quat) -> Self {
        Self { name: name.into(), mass, inertia, x, q, v: Vec3::ZERO, w: Vec3::ZERO, motion: Motion::Dynamic, hist: None }
    }
    pub fn fixed(name: impl Into<String>, x: Vec3, q: Quat) -> Self {
        Self { motion: Motion::Fixed, ..Self::new(name, 0.0, Mat3::zero(), x, q) }
    }
    pub fn is_dynamic(&self) -> bool {
        self.motion == Motion::Dynamic
    }
    pub fn rot(&self) -> Mat3 {
        self.q.to_mat()
    }
    pub fn world_inertia(&self) -> Mat3 {
        let r = self.rot();
        r.mul(&self.inertia).mul(&r.transpose())
    }
    /// Linear and angular momentum (world frame, about the CoM).
    pub fn momentum(&self) -> (Vec3, Vec3) {
        (self.v * self.mass, self.world_inertia().mul_vec(self.w))
    }
    pub fn kinetic_energy(&self) -> f64 {
        0.5 * self.mass * self.v.norm2() + 0.5 * self.w.dot(self.world_inertia().mul_vec(self.w))
    }
    /// World position of a point given in body coordinates.
    pub fn point(&self, local: Vec3) -> Vec3 {
        self.x + self.q.rotate(local)
    }
    pub fn point_velocity(&self, local: Vec3) -> Vec3 {
        self.v + self.w.cross(self.q.rotate(local))
    }
    pub fn state(&self) -> BodyState<f64> {
        BodyState { x: self.x, r: self.rot(), v: self.v, w: self.w }
    }
    /// Forget the integrator history (after teleporting a body or changing
    /// the time step). The next step is first order.
    pub fn reset_history(&mut self) {
        self.hist = None;
    }
}

/// A body's kinematic state as seen by force laws, over any scalar so that
/// the solver can evaluate it with dual numbers.
#[derive(Clone, Copy, Debug)]
pub struct BodyState<T: Real> {
    pub x: Vec3<T>,
    pub r: Mat3<T>,
    pub v: Vec3<T>,
    pub w: Vec3<T>,
}

impl<T: Real> BodyState<T> {
    pub fn cst(s: &BodyState<f64>) -> Self {
        Self { x: Vec3::cst(s.x), r: Mat3::cst(&s.r), v: Vec3::cst(s.v), w: Vec3::cst(s.w) }
    }
    /// The value part.
    pub fn val(&self) -> BodyState<f64> {
        BodyState { x: self.x.val(), r: self.r.val(), v: self.v.val(), w: self.w.val() }
    }
    /// World position of a body-coordinate point.
    pub fn point(&self, local: Vec3) -> Vec3<T> {
        self.x + self.r.mul_vec(Vec3::cst(local))
    }
    /// World velocity of a body-coordinate point.
    pub fn point_velocity(&self, local: Vec3) -> Vec3<T> {
        self.v + self.w.cross(self.r.mul_vec(Vec3::cst(local)))
    }
}

/// Force through the CoM and torque about the CoM, both in world coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Wrench<T: Real> {
    pub f: Vec3<T>,
    pub t: Vec3<T>,
}

impl<T: Real> Wrench<T> {
    pub fn zero() -> Self {
        Self { f: Vec3::zero(), t: Vec3::zero() }
    }
    /// Force `f` applied at world offset `r` from the CoM.
    pub fn at(f: Vec3<T>, r: Vec3<T>) -> Self {
        Self { f, t: r.cross(f) }
    }
}

impl<T: Real> core::ops::AddAssign for Wrench<T> {
    fn add_assign(&mut self, o: Self) {
        self.f += o.f;
        self.t += o.t;
    }
}
