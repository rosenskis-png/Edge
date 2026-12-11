//! The dev-playable prototype's session (decision 0013): a generated run,
//! two skis, the skier's body and the rider, stepped together, with a row
//! of telemetry per step for the client's recorder.

pub mod session;
pub mod events;
pub mod levels;
pub mod terrain;
pub mod powder;

pub use session::{Config, Session, StepRow};
