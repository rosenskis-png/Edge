//! C-ABI WebAssembly exports of the Edge physics core, for the dev viewer
//! and the native/WASM identity gate (README, Milestone 1).
//!
//! `identity_digest` runs the Milestone 1 rig and hashes everything the run
//! produced, bit for bit. The same function compiled natively and to
//! wasm32 must return the same value (`wasm/identity.sh`).

use edge_bench::rig::{Rig, RigSpec};
use edge_core::ski::ColumnSettings;
use edge_core::snow::Snowpack;

/// FNV-1a over the bit patterns of f64 values.
struct Digest(u64);

impl Digest {
    fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    fn f(&mut self, x: f64) {
        for b in x.to_bits().to_le_bytes() {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }
}

/// The rig sliding down a 12° slope on hard snow, edged 30° with the ski
/// 60° off the fall line: Newton, the rod, the binding joints, contact with
/// the step sweep and friction, and the snow memory all take part. Runs
/// `steps` steps of 1 ms (each retried in half steps if Newton fails) and
/// digests the step statistics, every body's final state, the station
/// reports and the memory sampled over the track.
///
/// On the column contact (0010, the default), the columns' depths over the
/// track are digested too.
pub fn identity_digest(steps: u32) -> u64 {
    identity_run(steps, true).0
}

/// [`identity_digest`] on the station contact (0002, 0003, 0009).
pub fn identity_digest_stations(steps: u32) -> u64 {
    identity_run(steps, false).0
}

/// [`identity_digest`] (or its station form) and a one-line summary of the
/// run (native only).
pub fn identity_run(steps: u32, columns: bool) -> (u64, String) {
    let mut spec = RigSpec::new("GS race", Snowpack::federolf_hard());
    spec.columns = columns.then(ColumnSettings::default);
    spec.slope = 12f64.to_radians();
    spec.edge_angle = 30f64.to_radians();
    spec.heading = 60f64.to_radians();
    spec.h = 1e-3;
    let mut rig = Rig::build(&spec);
    let mut d = Digest::new();
    let (mut iters, mut solves, mut failed) = (0, 0, false);
    for _ in 0..steps {
        match rig.world.step_retry(5) {
            Ok((st, retried)) => {
                iters += st.iterations;
                solves += retried;
                d.f(st.iterations as f64);
                d.f(retried as f64);
                d.f(st.last_correction);
                d.f(st.residual);
            }
            Err(_) => {
                failed = true;
                d.f(-1.0);
                break;
            }
        }
    }
    for b in &rig.world.bodies {
        for v in [b.x, b.v, b.w] {
            d.f(v.x);
            d.f(v.y);
            d.f(v.z);
        }
        d.f(b.q.w);
        d.f(b.q.x);
        d.f(b.q.y);
        d.f(b.q.z);
    }
    for r in rig.view().reports() {
        d.f(r.load);
        d.f(r.force.x);
        d.f(r.force.y);
        d.f(r.force.z);
        d.f(r.max_sinkage);
    }
    let m = &rig.world.snow.memory;
    d.f(m.kink_count() as f64);
    // Off-grid samples over the ski's reach.
    let c = rig.carriage;
    let p = rig.world.bodies[c].x;
    if columns {
        // Every 7th column over ±1 m around the carriage.
        let cols = &rig.world.snow.columns;
        let cell = cols.cell();
        let (i0, j0) = ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64);
        let n = (1.0 / cell) as i64;
        for j in (j0 - n..=j0 + n).step_by(7) {
            for i in (i0 - n..=i0 + n).step_by(7) {
                d.f(cols.get(i, j));
            }
        }
    }
    for i in -400..=400 {
        for j in -400..=400 {
            let (x, y) = (p.x + i as f64 * 2.37e-3, p.y + j as f64 * 2.37e-3);
            d.f(m.at(x, y));
        }
    }
    let load: f64 = rig.view().reports().iter().map(|r| r.load).sum();
    let summary = format!(
        "{steps} steps{}, {iters} Newton iterations, {solves} solves accepted, load {load:.0} N, carriage v ({:+.3}, {:+.3}, {:+.3}) m/s, {} kinks",
        if failed { " (failed)" } else { "" },
        rig.world.bodies[c].v.x,
        rig.world.bodies[c].v.y,
        rig.world.bodies[c].v.z,
        m.kink_count()
    );
    (d.0, summary)
}

/// Wasm export of [`identity_digest`].
#[unsafe(no_mangle)]
pub extern "C" fn edge_identity(steps: u32) -> u64 {
    identity_digest(steps)
}

/// Wasm export of [`identity_digest_stations`].
#[unsafe(no_mangle)]
pub extern "C" fn edge_identity_stations(steps: u32) -> u64 {
    identity_digest_stations(steps)
}
