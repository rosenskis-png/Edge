//! Moving the world's origin (`World::shift_origin`) leaves the motion as
//! it was: a carve on columns with the origin moved at every step, by odd
//! amounts each way, follows the unmoved run to roundoff.

use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Vec3, det};
use edge_core::ski::{ColumnSettings, ContactSettings, Discretization};
use edge_core::snow::{Columns, Snowpack};

fn corner() -> Corner {
    let spec = CornerSpec {
        ski: mossner_ski("gs"),
        pack: Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        load: 43.0,
        edge_angle: -35f64.to_radians(),
        pitch_kr: 0.0,
        h: 2e-3,
        disc: Discretization::default(),
        contact: ContactSettings::default(),
        columns: Some(ColumnSettings::default()),
    };
    let mut c = Corner::build(&spec);
    c.world.snow.columns = Columns::new(0.5e-3);
    c
}

/// Settle 0.1 s, launch a carve at 8 m/s, run 0.1 s; `shift` moves the
/// origin before step i. Returns the carriage's position (first frame),
/// velocity and the summed load.
fn run(shift: &dyn Fn(usize) -> Option<Vec3>) -> (Vec3, Vec3, f64) {
    let mut c = corner();
    let mut i = 0;
    let mut step = |c: &mut Corner| {
        if let Some(p) = shift(i) {
            c.world.shift_origin(p);
        }
        i += 1;
        c.world.step_retry(RETRY_DEPTH).expect("step");
    };
    for _ in 0..50 {
        step(&mut c);
    }
    let r0 = c.edge_radius();
    {
        let d = c.drive_mut();
        d.c_lat = 0.0;
        d.speed = 8.0;
        d.lateral = 43.0 * (64.0 / r0 - 0.5 * 9.81 * det::tan(35f64.to_radians()));
    }
    c.launch(8.0, 8.0 / r0);
    for _ in 0..50 {
        step(&mut c);
    }
    let b = &c.world.bodies[c.carriage];
    let load = c.contact().reports().iter().map(|r| r.load).sum();
    (c.world.origin + b.x, b.v, load)
}

#[test]
fn a_moved_origin_leaves_the_motion_alone() {
    let (x0, v0, n0) = run(&|_| None);
    // About 1.3 tiles in plan and 0.3 m in height each step, alternating,
    // and once 2 km out and back.
    let (x1, v1, n1) = run(&|i| match i {
        30 => Some(Vec3::new(2000.0, -1500.0, 700.0)),
        31 => Some(Vec3::new(-2000.0, 1500.0, -700.0)),
        _ if i % 2 == 0 => Some(Vec3::new(0.041, -0.043, 0.3)),
        _ => Some(Vec3::new(-0.04, 0.045, -0.31)),
    });
    let dx = (x1 - x0).norm();
    let dv = (v1 - v0).norm();
    // Measured (2026-12-09): 2·10⁻¹² m, 1.7·10⁻¹⁰ m/s, 2·10⁻⁹ of the load;
    // without moving one field (the rings' last points) 0.9 mm, 0.02 m/s.
    assert!(dx < 1e-10 && dv < 1e-8 && (n1 - n0).abs() < 1e-7 * n0, "position {dx:.3e} m, velocity {dv:.3e} m/s, load {n0} vs {n1} N");
}
