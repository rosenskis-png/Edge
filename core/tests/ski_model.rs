//! The discretized ski reproduces its construction exactly at rest.

use edge_core::math::{Mat3, Vec3};
use edge_core::ski::{Discretization, Placement, SkiModel, SkiProfile, preset};
use edge_core::world::World;

fn build(name: &str, disc: Discretization) -> (World, SkiModel) {
    let mut w = World::new(1e-3);
    w.gravity = Vec3::ZERO;
    let place = Placement { origin: Vec3::new(0.3, -0.2, 0.1), rot: Mat3::exp_rot(Vec3::new(0.1, -0.2, 0.7)) };
    let p = SkiProfile::new(preset(name).unwrap());
    let m = SkiModel::build(&mut w, p, disc, place, Some(0.31));
    (w, m)
}

/// Station poses at rest coincide with the reference base points and
/// tangent frames, for every station, whatever the placement.
#[test]
fn stations_exact_at_rest() {
    for name in ["Slalom", "Freeride", "Twin"] {
        let (w, m) = build(name, Discretization::default());
        let states = m.node_states(&w);
        for st in &m.stations {
            let (p, r) = m.station_pose(st, &states[st.node], &states[st.node + 1]);
            let expect = m.placement.apply(m.rest_base_point(st.s));
            assert!((p - expect).norm() < 1e-12, "{name} station s={}: {:?}", st.s, p - expect);
            let slope = m.profile.neutral_slope(st.s);
            let n = (1.0 + slope * slope).sqrt();
            let ex = m.placement.rot.mul_vec(Vec3::new(1.0 / n, 0.0, slope / n));
            assert!((r.col(0) - ex).norm() < 1e-9);
        }
    }
}

/// Built mass equals the integrated profile plus the binding; the unloaded
/// ski is in equilibrium (zero elastic force) with no gravity.
#[test]
fn mass_and_rest_equilibrium() {
    let (mut w, m) = build("All-mountain", Discretization::default());
    let p = &m.profile;
    let expect = p.integrate(0.0, p.length(), |s| p.section_mass(s).total() * p.arc_factor(s)) + p.d.binding_mass;
    let rel = (m.mass(&w) - expect).abs() / expect;
    assert!(rel < 1e-7, "mass {} vs {expect} (rel {rel})", m.mass(&w));
    let x0: Vec<Vec3> = w.bodies.iter().map(|b| b.x).collect();
    let iters = w.solve_static(1e-12, 5).unwrap();
    assert_eq!(iters, 1);
    for (b, x) in w.bodies.iter().zip(x0) {
        assert!((b.x - x).norm() < 1e-12);
    }
}

/// Nodes sit at the boot toe and heel; station spacing honours the request.
#[test]
fn layout() {
    let (_, m) = build("GS", Discretization { element_length: 0.08, station_spacing: 0.03, ..Default::default() });
    let sm = m.profile.s_mount();
    let toe = m.toe.unwrap();
    let heel = m.heel.unwrap();
    assert!((m.node_s[toe.node] - (sm + 0.155)).abs() < 1e-12);
    assert!((m.node_s[heel.node] - (sm - 0.155)).abs() < 1e-12);
    let l = m.profile.length();
    assert!(m.stations.len() as f64 >= l / 0.03);
    for e in m.node_s.windows(2) {
        assert!(e[1] - e[0] < 0.08 * 1.5 && e[1] > e[0]);
    }
}
