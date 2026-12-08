#!/bin/sh
# Quick validation tier (docs/validation.md): short runs at fast settings,
# hashed bit for bit (edge_bench::golden), compared with bench/golden.txt.
# A change meant to leave the physics alone must pass unchanged; a physics
# change goes through bench/reference.sh, then `bless` re-records.
# Usage: bench/golden.sh [bless | threads]
#   threads: also run single-threaded; the results must not change.
set -e
cd "$(dirname "$0")/.."
cargo build -q --release -p edge-bench --example golden
run() { target/release/examples/golden; }
out=$(mktemp)
trap 'rm -f "$out" "$out.1"' EXIT
run > "$out"
if [ "$1" = bless ]; then
    cp "$out" bench/golden.txt
    cat bench/golden.txt
    echo "recorded bench/golden.txt"
    exit 0
fi
status=0
if [ "$1" = threads ]; then
    EDGE_THREADS=1 run > "$out.1"
    if cmp -s "$out" "$out.1"; then echo "thread count: identical"; else echo "thread count CHANGES the results:"; diff "$out.1" "$out" || true; status=1; fi
fi
if cmp -s bench/golden.txt "$out"; then
    echo "golden: identical ($(wc -l < "$out") scenarios)"
else
    echo "golden: CHANGED (< recorded, > now)"
    diff bench/golden.txt "$out" || true
    status=1
fi
exit $status
