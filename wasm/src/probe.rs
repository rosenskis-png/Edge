//! Stage 0 of the ski-first build (0018): the cost probe's exports. The
//! page times each call; `edge_probe_info` reports what the run did.

use std::cell::RefCell;

use edge_bench::probe::Probe;

thread_local! {
    static P: RefCell<Option<Probe>> = const { RefCell::new(None) };
    static INFO: RefCell<[f64; 6]> = const { RefCell::new([0.0; 6]) };
}

/// A probe run: scenario, snow (`probe_snow`), cell (mm), step (ms), ring
/// spacing (mm), structural element (m).
#[unsafe(no_mangle)]
pub extern "C" fn edge_probe_new(scenario: u32, snow: u32, cell_mm: f64, h_ms: f64, ring_mm: f64, elem_m: f64) -> u32 {
    let disc = edge_core::ski::Discretization { element_length: elem_m, ..Default::default() };
    let p = Probe::with_disc(scenario, snow, cell_mm * 1e-3, h_ms * 1e-3, disc, ring_mm * 1e-3);
    let settle = p.settle;
    P.with(|s| *s.borrow_mut() = Some(p));
    settle
}

/// Step `n` times; 1 while the run is alive.
#[unsafe(no_mangle)]
pub extern "C" fn edge_probe_step(n: u32) -> i32 {
    P.with(|s| s.borrow_mut().as_mut().map_or(0, |p| p.run(n) as i32))
}

/// [steps, Newton iterations, retries, columns, failed, carriage height m].
#[unsafe(no_mangle)]
pub extern "C" fn edge_probe_info() -> *const f64 {
    P.with(|s| {
        if let Some(p) = s.borrow().as_ref() {
            INFO.with(|i| *i.borrow_mut() = [p.steps as f64, p.iters as f64, p.retries as f64, p.columns() as f64, p.failed as u8 as f64, p.height()]);
        }
    });
    INFO.with(|i| i.borrow().as_ptr())
}
