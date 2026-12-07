//! Skis: construction parameters, derived continuous properties, and the
//! discretized flexible body.

pub mod contact;
pub mod design;
pub mod model;
pub mod profile;
pub mod section;

pub use contact::{Bristle, ContactSettings, SkiContact, StationReport};
pub use design::{EdgeTune, Plate, SkiDesign, base, preset, presets, uniform_test_beam};
pub use model::{Attachment, Discretization, Placement, SkiModel, Station};
pub use profile::{RefOmegas, SectionMass, SectionProps, SkiProfile};
pub use section::Section;
