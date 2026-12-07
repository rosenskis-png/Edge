//! Every structural bench check must pass.

#[test]
fn structure_checks_pass() {
    let checks = edge_bench::beam::checks();
    let failed: Vec<String> = checks.iter().filter(|c| !c.pass()).map(|c| c.to_string()).collect();
    assert!(failed.is_empty(), "failed checks:\n{}", failed.join("\n"));
}
