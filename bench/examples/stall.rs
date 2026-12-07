//! Find a step whose Newton iteration stalls and print its trace.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::snow::Snowpack;

fn main() {
    let nofric = std::env::var("NOFRIC").is_ok();
    let mut pack = Snowpack::soft_piste();
    if nofric {
        pack.mu_static = 0.0;
        pack.mu_kinetic = 0.0;
    }
    let mut spec = RigSpec::new("All-mountain", pack);
    spec.h = 5e-4;
    let mut rig = Rig::build(&spec);
    let mut worst = 0;
    for i in 0..1200 {
        rig.world.newton_trace = Some(Vec::new());
        let r = rig.world.step();
        let tr = rig.world.newton_trace.take().unwrap();
        if tr.len() > worst || r.is_err() {
            worst = tr.len();
            println!("step {i}: {} iterations, err={:?}", tr.len(), r.as_ref().err());
            if tr.len() > 8 {
                for (k, row) in tr.iter().enumerate() {
                    println!("   it {k:2}: |G| {:.3e} alpha {:.4} -> {:.3e}  |du| {:.3e}", row[0], row[1], row[2], row[3]);
                }
            }
        }
        if r.is_err() {
            break;
        }
    }
}
