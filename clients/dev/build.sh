#!/bin/sh
# Builds the dev viewer into clients/dev/dist: the page and the core as
# WebAssembly (the same build the native/WASM identity gate checks).
# Serve dist with any static server, e.g. python3 -m http.server -d clients/dev/dist
set -e
cd "$(dirname "$0")/../.."
cargo build -q --release -p edge-wasm --target wasm32-unknown-unknown
mkdir -p clients/dev/dist
cp clients/dev/index.html clients/dev/dist/
cp target/wasm32-unknown-unknown/release/edge_wasm.wasm clients/dev/dist/
ls -l clients/dev/dist
