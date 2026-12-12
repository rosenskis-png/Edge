#!/bin/sh
# Milestone 1 gate: the native and WebAssembly builds give identical
# results. Runs the same rig scenario both ways and compares the digests.
# Usage: wasm/identity.sh [steps] [single]   (needs the wasm32-unknown-unknown target and node)
set -e
cd "$(dirname "$0")/.."
steps=${1:-300}
cargo build -q --release -p edge-wasm --target wasm32-unknown-unknown
native=$(cargo run -q --release -p edge-wasm --example identity -- "$steps" "${2:-}")
wasm=$(node wasm/identity.mjs target/wasm32-unknown-unknown/release/edge_wasm.wasm "$steps" "${2:-}")
echo "native $native"
echo "wasm   $wasm"
[ "$native" = "$wasm" ] && echo "identical ($steps steps)"
