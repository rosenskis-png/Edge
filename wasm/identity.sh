#!/bin/sh
# Milestone 1 gate: the native and WebAssembly builds give identical
# results. Runs the same rig scenario both ways and compares the digests.
# Usage: wasm/identity.sh [steps] [stations]   (needs the wasm32-unknown-unknown target and node)
set -e
cd "$(dirname "$0")/.."
steps=${1:-300}
mode=${2:-}
cargo build -q --release -p edge-wasm --target wasm32-unknown-unknown
native=$(cargo run -q --release -p edge-wasm --example identity -- "$steps" $mode)
wasm=$(node wasm/identity.mjs target/wasm32-unknown-unknown/release/edge_wasm.wasm "$steps" $mode)
echo "native $native"
echo "wasm   $wasm"
[ "$native" = "$wasm" ] && echo "identical ($steps steps${mode:+, $mode})"
