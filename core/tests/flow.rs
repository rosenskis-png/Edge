//! Flowing snow layer: exact Coulomb behaviour, true static rest, mass
//! bookkeeping (docs/decisions/0004-local-snow-transport.md).

use edge_core::snow::{Edges, FlowLayer};

const G: f64 = 9.81;
const MU: f64 = 0.45; // inside the measured 0.22–0.55 (Platzer et al. 2007)

fn chute(nx: usize, ny: usize, dx: f64, slope_deg: f64, edges: Edges) -> FlowLayer {
    FlowLayer::new(nx, ny, dx, slope_deg.to_radians(), MU, G, edges)
}

/// Away from its ends, a uniform layer steeper than its friction angle
/// accelerates at exactly A = g(sin ζ − μ cos ζ): no gradients, no advection.
#[test]
fn uniform_layer_accelerates_at_coulomb_rate() {
    let mut f = chute(200, 1, 0.02, 38.0, Edges::CHUTE);
    for i in 0..200 {
        f.set_h(i, 0, 0.1);
    }
    let (gx, gz) = f.gravity();
    let a = gx - MU * gz;
    let dt = 1e-3;
    for _ in 0..500 {
        let r = f.step(dt);
        assert_eq!(r.limited, 0);
    }
    let u = f.u(100, 0);
    assert!((u - a * f.time()).abs() <= 1e-10 * u, "u {u} vs A t {}", a * f.time());
    assert_eq!(f.h(100, 0), 0.1, "interior depth must stay exactly uniform");
}

/// Below its friction angle the same layer never moves: velocities stay
/// exactly zero away from its edges.
#[test]
fn uniform_layer_below_friction_angle_is_exactly_static() {
    let mut f = chute(200, 1, 0.02, 20.0, Edges::CHUTE);
    for i in 0..200 {
        f.set_h(i, 0, 0.1);
    }
    for _ in 0..2000 {
        f.step(1e-3);
    }
    assert!(f.at_rest());
    assert!(f.depths().iter().all(|&h| h == 0.1));
}

/// A block of snow on a slope below its friction angle slumps until every
/// surface slope is within the yield, then stops exactly, in finite time, and
/// stays bit-identical. Volume in a closed box is conserved to rounding.
#[test]
fn slumping_block_comes_to_exact_rest() {
    let (nx, ny, dx) = (80, 30, 0.02);
    let mut f = chute(nx, ny, dx, 20.0, Edges { up: edge_core::snow::Edge::Wall, down: edge_core::snow::Edge::Wall, ..Edges::CHUTE });
    for j in 10..20 {
        for i in 20..40 {
            f.set_h(i, j, 0.05);
        }
    }
    let v0 = f.volume();
    let mut steps = 0;
    while !f.at_rest() || steps == 0 {
        let r = f.step(1e-3);
        assert_eq!(r.limited, 0);
        steps += 1;
        assert!(steps < 20_000, "no exact rest after 20 s");
    }
    let frozen = f.depths().to_vec();
    for _ in 0..2000 {
        f.step(1e-3);
    }
    assert!(f.at_rest());
    assert_eq!(f.depths(), &frozen[..], "a static deposit must not creep");
    assert!((f.volume() - v0).abs() <= 1e-12 * v0);

    // Every wet x-face satisfies the static yield condition along x.
    let (gx, gz) = f.gravity();
    for j in 0..ny {
        for i in 1..nx {
            let (hl, hr) = (f.h(i - 1, j), f.h(i, j));
            if hl > 0.0 || hr > 0.0 {
                let drive = gx - gz * (hr - hl) / dx;
                assert!(drive.abs() <= MU * gz * (1.0 + 1e-12), "face ({i},{j}) drive {drive}");
            }
        }
    }
}

/// With an open bottom, volume in the grid plus volume out is conserved.
#[test]
fn outflow_is_counted() {
    let mut f = chute(100, 4, 0.02, 40.0, Edges::CHUTE);
    for j in 0..4 {
        for i in 0..30 {
            f.set_h(i, j, 0.08);
        }
    }
    let v0 = f.volume();
    for _ in 0..3000 {
        let dt = f.stable_dt(0.4).min(1e-3);
        f.step(dt);
    }
    assert!(f.outflow() > 0.5 * v0, "most of the snow should have left: {}", f.outflow());
    assert!((f.volume() + f.outflow() - v0).abs() <= 1e-12 * v0);
}
