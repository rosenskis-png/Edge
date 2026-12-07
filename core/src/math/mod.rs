//! Math: deterministic scalar functions, forward-mode AD, small linear algebra.

pub mod det;
pub mod mat6;
pub mod real;
pub mod rot;
pub mod vec3;

pub use mat6::{Lu6, Mat6, Vec6};
pub use real::{Dual, Real};
pub use rot::{Mat3, Quat, exp_rot, jl_inv, perturb_rot, skew};
pub use vec3::Vec3;
