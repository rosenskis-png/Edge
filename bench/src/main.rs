//! Runs every bench check and prints a report. Exit code 1 if any fail.

fn main() {
    let checks = edge_bench::beam::checks();
    let mut failed = 0;
    println!("== Structure (ski as a Cosserat rod) ==");
    for c in &checks {
        println!("{c}");
        if !c.pass() {
            failed += 1;
        }
    }
    println!("\n{} checks, {} failed", checks.len(), failed);
    if failed > 0 {
        std::process::exit(1);
    }
}
