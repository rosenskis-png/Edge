//! Convergence of real-ski cantilever responses with structural resolution
//! (curvature-adaptive layout): errors vs the continuum unit-load reference.

use edge_bench::beam::*;
use edge_core::ski::*;
fn main() {
    for name in ["All-mountain", "Freeride"] {
        let d = preset(name).unwrap();
        let rf = cantilever_reference(&d, TipLoad::Flap(0.05));
        let rt = cantilever_reference(&d, TipLoad::Torsion(0.02));
        for k in 0..4 {
            let f2 = (1u32 << k) as f64;
            let el = 0.18 / f2;
            let disc = Discretization { element_length: el, max_turn: 0.16 / f2, station_spacing: 0.04 };
            let f = cantilever(&d, disc, TipLoad::Flap(0.05));
            let t = cantilever(&d, disc, TipLoad::Torsion(0.02));
            let mut w = edge_core::world::World::new(1e-3);
            let m = SkiModel::build(&mut w, SkiProfile::new(d.clone()), disc, Placement { origin: edge_core::math::Vec3::ZERO, rot: edge_core::math::Mat3::identity() }, Some(0.31));
            println!("{name:12} nodes={:3} el={el:.4} flap err={:+.4}%  tors err={:+.4}%", m.bodies.len(), (f/rf-1.0)*100.0, (t/rt-1.0)*100.0);
        }
    }
}
