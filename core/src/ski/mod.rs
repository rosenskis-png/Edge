//! Skis: construction parameters, derived continuous properties, and the
//! discretized flexible body.

pub mod columns;
pub mod contact;
pub mod design;
pub mod model;
pub mod profile;
pub mod section;

pub use columns::{COLUMN_ROUND, ColumnContact, ColumnSettings};
pub use contact::{Bristle, ContactSettings, ContactView, SkiContact, StationReport};
pub use design::{EdgeTune, Plate, SkiDesign, base, preset, presets, uniform_test_beam};
pub use model::{Attachment, Discretization, Placement, SkiModel, Station};
pub use profile::{RefOmegas, SectionMass, SectionProps, SkiProfile};
pub use section::Section;
