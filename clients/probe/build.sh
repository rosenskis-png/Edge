#!/bin/sh
# Builds the stage-0 cost probe (decision 0018) into clients/probe/dist.
set -e
cd "$(dirname "$0")/../.."
cargo build -q --release -p edge-wasm --target wasm32-unknown-unknown
mkdir -p clients/probe/dist
cp clients/probe/index.html target/wasm32-unknown-unknown/release/edge_wasm.wasm clients/probe/dist/
ls -l clients/probe/dist
