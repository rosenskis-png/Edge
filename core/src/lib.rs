//! Edge physics core.
//!
//! A ski is a free flexible body defined only by its construction; snow is a
//! layered elastoplastic material with memory; everything is advanced by one
//! coupled implicit solver. External forces on skis come only from contact.
//! See README.md for the principles this code is held to.

pub mod math;
pub mod obstacle;
pub mod body;
pub mod joint;
pub mod ski;
pub mod skier;
pub mod snow;
pub mod solver;
pub mod system;
pub mod stats;
pub mod world;
mod pool;
mod scratch;
