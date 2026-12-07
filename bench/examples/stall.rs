//! Find a step whose Newton iteration stalls and print its trace.
use edge_bench::rig::{Rig, RigSpec};
use edge_core::snow::Snowpack;

fn main() {
    let nofric = std::env::var("NOFRIC").is_ok();
    let which = std::env::var("SNOW").unwrap_or_else(|_| "soft".into()).to_lowercase();
    let mut pack = [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::hard_piste(), Snowpack::glacier()]
        .into_iter()
        .find(|p| p.name.to_lowercase().starts_with(&which))
        .expect("snow type");
    if nofric {
        pack.mu_static = 0.0;
        pack.mu_kinetic = 0.0;
    }
    let mut spec = RigSpec::new("All-mountain", pack);
    spec.h = 5e-4;
    let mut rig = Rig::build(&spec);
    let mut worst = 0;
    let steps: usize = std::env::var("STEPS").ok().map(|s| s.parse().unwrap()).unwrap_or(1200);
    for i in 0..steps {
        rig.world.newton_trace = Some(Vec::new());
        let r = rig.world.step();
        let tr = rig.world.newton_trace.take().unwrap();
        if tr.len() > worst || r.is_err() {
            worst = tr.len();
            println!("step {i}: {} iterations, err={:?}", tr.len(), r.as_ref().err());
            if tr.len() > 8 {
                for (k, row) in tr.iter().enumerate() {
                    println!("   it {k:2}: |G| {:.3e} alpha {:.4} -> {:.3e}  |du| {:.3e}  slope ratio {:+.4} (1e-4) {:+.4} (1e-8)", row[0], row[1], row[2], row[3], row[4], row[5]);
                }
            }
        }
        if r.is_err() {
            break;
        }
    }
}
