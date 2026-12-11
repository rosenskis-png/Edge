//! Edge bench: headless physics checks. Each check states a real-world or
//! analytic claim, measures the simulation, and passes or fails. No check
//! may be satisfied by adding a term that produces the expected outcome
//! (README: principles, stop rule).

pub mod beam;
pub mod linalg;
pub mod rig;
pub mod corner;
pub mod golden;
pub mod probe;
pub mod sledge;

use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Criterion {
    /// |measured − expected| ≤ tol·|expected|.
    Rel(f64),
    /// measured ≤ expected.
    AtMost,
    /// measured ≥ expected.
    AtLeast,
    /// lo ≤ measured ≤ hi (expected is informational).
    Range(f64, f64),
}

#[derive(Clone, Debug)]
pub struct Check {
    pub name: String,
    pub measured: f64,
    pub expected: f64,
    pub criterion: Criterion,
    pub unit: &'static str,
}

impl Check {
    pub fn new(name: impl Into<String>, measured: f64, expected: f64, criterion: Criterion, unit: &'static str) -> Self {
        Self { name: name.into(), measured, expected, criterion, unit }
    }
    pub fn pass(&self) -> bool {
        let (m, e) = (self.measured, self.expected);
        if !m.is_finite() {
            return false;
        }
        match self.criterion {
            Criterion::Rel(tol) => (m - e).abs() <= tol * e.abs(),
            Criterion::AtMost => m <= e,
            Criterion::AtLeast => m >= e,
            Criterion::Range(lo, hi) => (lo..=hi).contains(&m),
        }
    }
}

impl fmt::Display for Check {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let crit = match self.criterion {
            Criterion::Rel(t) => format!("±{:.2}%", t * 100.0),
            Criterion::AtMost => "≤".into(),
            Criterion::AtLeast => "≥".into(),
            Criterion::Range(lo, hi) => format!("[{lo:.4e}, {hi:.4e}]"),
        };
        let err = if let Criterion::Rel(_) = self.criterion { format!(" ({:+.3}%)", (self.measured / self.expected - 1.0) * 100.0) } else { String::new() };
        write!(
            f,
            "{} {:<58} {:>12.5e} vs {:>12.5e} {:<4} {}{}",
            if self.pass() { "PASS" } else { "FAIL" },
            self.name,
            self.measured,
            self.expected,
            self.unit,
            crit,
            err
        )
    }
}
