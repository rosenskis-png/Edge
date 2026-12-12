//! Native side of the native/WASM identity gate: prints
//! `identity_digest(steps)` as 16 hex digits. Usage: identity [steps]
fn main() {
    let steps = std::env::args().nth(1).map_or(300, |s| s.parse().expect("steps"));
    if std::env::args().nth(2).as_deref() == Some("single") {
        println!("{:016x}", edge_wasm::edge_single_identity(steps));
        return;
    }
    let (d, summary) = edge_wasm::identity_run(steps);
    eprintln!("{summary}");
    println!("{d:016x}");
}
