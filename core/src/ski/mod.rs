//! Skis: construction parameters, derived continuous properties, and the
//! discretized flexible body.

pub mod design;
pub mod model;
pub mod profile;

pub use design::{EdgeTune, Plate, SkiDesign, preset, presets, uniform_test_beam};
pub use model::{Attachment, Discretization, Placement, SkiModel, Station};
pub use profile::{RefOmegas, SectionMass, SectionProps, SkiProfile};
