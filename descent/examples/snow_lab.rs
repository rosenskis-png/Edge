//! Reproducible contact workload. Print elapsed microseconds, then a digest
//! over every returned frame or both skis' telemetry, and phase times in us.
//! Set EDGE_THREADS before launching. Compare digests across builds first.
use edge_core::stats;
use edge_descent::{Run, single::{Single, Config, Yaw}};
use std::time::Instant;

fn main() {
    let pair = std::env::args().nth(1).as_deref() == Some("pair");
    let mut digest = 0_u64;
    let mut sample = |frame: &[f64]| {
        for value in frame {
            assert!(value.is_finite());
            digest = digest.wrapping_mul(0x100000001b3) ^ value.to_bits();
        }
    };
    let (before, start);
    if pair {
        let mut run = Single::new(Config { race_ski: true, pair: true, fine: true,
            yaw: Yaw::Player, speed: 18., slope: 26_f64.to_radians(), ..Config::default() }).unwrap();
        before = stats::snapshot();
        start = Instant::now();
        for edge in [0.7, -0.8, 0.0] {
            for _ in 0..160 {
                let rows = run.step(edge, if edge == 0.0 { 0.8 } else { 0.0 }).unwrap();
                assert_eq!(rows.len(), 2);
                for row in rows {
                    assert_eq!(row[27], 0.0);
                    sample(&row);
                }
            }
        }
    } else {
        let mut run = Run::start().unwrap();
        before = stats::snapshot();
        start = Instant::now();
        for (edge, rotary) in [(0., 0.), (1., 0.), (-1., 0.), (0., 1.)] {
            for _ in 0..100 {
                run.tick(6, edge, rotary, 0.).unwrap();
                assert_eq!(run.frame[27], 0.);
                sample(&run.frame);
            }
        }
    }
    let us = start.elapsed().as_micros();
    let after = stats::snapshot();
    let phases = std::array::from_fn::<_, 10, _>(|i| (after.phase_ns[i] - before.phase_ns[i]) / 1000);
    println!("{us} {digest:016x} {phases:?}");
}
