//! Native side of the native/WASM identity gate: prints
//! `identity_digest(steps)` as 16 hex digits. Usage: identity [steps]
//! [columns]: `columns` runs the column contact (0010).
fn main() {
    let steps = std::env::args().nth(1).map_or(300, |s| s.parse().expect("steps"));
    let columns = std::env::args().nth(2).as_deref() == Some("columns");
    let (d, summary) = edge_wasm::identity_run(steps, columns);
    eprintln!("{summary}");
    println!("{d:016x}");
}
