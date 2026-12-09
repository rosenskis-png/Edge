#!/bin/sh
# Cost and behaviour suite (bench/examples/perfsuite.rs): every scenario's
# wall time per step against real time, Newton iterations, retries and its
# behaviour readings. Args: scenario name filters. Env: EDGE_THREADS
# (default 4), T, H, CELL, RING, ROUND, TOL (see the example's doc).
set -e
cd "$(dirname "$0")/.."
cargo build --release --example perfsuite 2>&1 | grep -E "^(warning|error)" -A5 || true
EDGE_THREADS=${EDGE_THREADS:-4} ./target/release/examples/perfsuite "$@"
