//! The quick validation tier: prints `name digest summary` for each golden
//! scenario (`edge_bench::golden`). `bench/golden.sh` compares the lines
//! with `bench/golden.txt`.
fn main() {
    for (name, d, s) in edge_bench::golden::all() {
        println!("{name} {d:016x} {s}");
    }
}
