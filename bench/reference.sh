#!/bin/sh
# Reference validation tier (docs/validation.md): the gates and the
# convergence ladders at reference settings (fine cells, short steps, the
# reference sweep), for a change to the physics and at milestones. Each run's
# output goes to $OUT/<name>.txt; the report prints its summary lines beside
# the value recorded in the docs. Compare by eye: these converge, they are
# not bit-identical. Takes ~10 min; run it in the background.
# Usage: bench/reference.sh [out-dir]   (default target/reference)
cd "$(dirname "$0")/.."
OUT=${1:-target/reference}
mkdir -p "$OUT"
cargo build -q --release -p edge-bench --examples || exit 1
B=target/release/examples
report="$OUT/report.txt"
: > "$report"
# run <name> <expected (doc)> <grep pattern for the summary> <command...>
run() {
    name=$1 expect=$2 pat=$3
    shift 3
    start=$(date +%s)
    env "$@" > "$OUT/$name.txt" 2>&1
    code=$?
    {
        [ "$code" = 0 ] && echo "== $name ($(($(date +%s) - start)) s)" || echo "== $name ($(($(date +%s) - start)) s, EXIT $code)"
        echo "   recorded: $expect"
        grep -E "$pat" "$OUT/$name.txt" | sed 's/^/   /'
    } >> "$report"
    echo "done $name"
}
CO=$B/cornering
# Native/WASM identity (needs the wasm32 target and node).
run identity "identical, 88c73c2d810970c2 at 1000 steps (d07f809f657b715c before 0024 stage 2; the coarse blocks leave it unchanged)" "identical|native|wasm" sh wasm/identity.sh 1000
# Carve at 8 m/s, 35°, DEMAND 0.5, pitch free: cell and step ladders, reference sweep (0010 Results).
for cell in 0.5 0.25 0.125; do
    run "carve8-cell$cell" "R_path 21.9 m, ratio 1.00 (0.5 mm; the same before 0022; 22.2 before the aged reload, 0019)" "second half" PITCH_FREE=1 V=8 DEMAND=0.5 EDGE=35 CELL=$cell $CO gs
done
for h in 2 1 0.5; do
    run "carve8-h$h" "R_path 21.9 / 22.1 / 22.1 m at h 2 / 1 / 0.5 ms (the same before 0022; 22.2 / 22.5 / 22.5 before 0019)" "second half" PITCH_FREE=1 V=8 DEMAND=0.5 EDGE=35 CELL=0.5 H=$h $CO gs
done
run carve8-sweep-all "R_path 23.9 m, ratio 0.93 at h 2 ms (23.2 before 0022); 22.1 / 22.0 at h 1 / 0.5 ms before 0022, where the modes agree (22.2 before 0019)" "second half" PITCH_FREE=1 V=8 DEMAND=0.5 EDGE=35 CELL=0.5 SWEEP_EDGES=all $CO gs
run carve40 "R_path 28.3 m, ratio 0.82 (h 1 ms; 27.5, 0.85 before 0022; 26.7 before 0019; then sil 26.6, all 27.3; at h 2 ms 27.7: 0010 Open)" "second half" PITCH_FREE=1 V=40 DEMAND=0.5 EDGE=35 CELL=0.5 T=1 H=1 $CO gs
run carve40-sweep-all "R_path 28.3 m (h 1 ms, Newton 1e-7 with chord; 27.4 before 0022; 26.8 before 0019; 27.3 at 1e-6, 27.0 before the reload fix, 0010)" "second half" PITCH_FREE=1 V=40 DEMAND=0.5 EDGE=35 CELL=0.5 T=1 H=1 SWEEP_EDGES=all $CO gs
# Speed limit and static hold (0008, on columns, 0.25 mm, F = 0).
for v in 8 14; do
    run "speed$v" "v 8: R_path 22.3, ratio 1.01; v 14: R_path 32.5, ratio 0.70 (before 0022: 22.3, 1.00; 31.6, 0.71; before 0019: 22.7, 0.99; 37.1–37.2, 0.61)" "second half" V=$v EDGE=35 $CO gs
done
run hold170 "drift 1.756 mm at 0.3 s, 1.708 mm at 1.5 and at 3 s (no creep), Newton 1e-7 with chord (before 0022: 1.302, 1.584; before 0021: 1.388, 1.647; before 0019: 1.070, 1.195; at 1e-6 0.955, 1.135)" "^ +(0\.30|1\.50|3\.00) " V=0 F=-170 T=3 EDGE=35 $CO gs
# Steady skid (0010 Results), cell and step ladders and the reference sweep.
for args in "CELL=0.5 H=2" "CELL=0.25 H=2" "CELL=0.5 H=1" "CELL=0.5 H=2 SWEEP_EDGES=all"; do
    run "skid45-$(echo $args | tr ' =' '_-')" "drag 0.411, side +0.623 (−30°, 45 m/s; 0.411, +0.625 at 0.25 mm; 0.414, +0.629 at h 1 ms; the all sweep 0.413, +0.627; before 0022 0.417, +0.634; before 0021 0.445, +0.682; before 0019 0.391, +0.588)" "snow force|second half" $args V=45 EDGE=35 DRIVE=path SLIP=-30 PITCH_FREE=1 T=0.5 $CO gs
done
# Machining with crushing friction against Tada (0010 Results).
run tada "average piste at 0.25 mm, 15/30/45/60°: F_c/N 0.412 / 0.718 / 1.094 / 1.786 (before 0022 0.414 / 0.723 / 1.084 / 1.789, tan Ψ + 0.146 / 0.146 / 0.084 / 0.057; before 0019 0.408 / 0.711 / 1.068 / 1.776)" "F_c/N" MU_CRUSH=0.15 CELLS=0.5,0.25 STATE=1 $B/colmachining 700
# Rig skid bench (0010 Results).
run rigskid "12.91 / 12.71 / 12.26 m/s² at h 1 / 0.5 / 0.25 ms, 11.52 at 0.125 (before 0022 13.17 / 13.23 / 13.00, 12.23 at 0.125: not converged in h under either law; before 0019 9.53 / 9.62 / 9.58)" "^ +true" SWEEP=1 $B/skid
cat "$report"
