# EDGE | first local session

Keep main untouched. Use only codex/pc-launch and its experimental children. No publishing, merging, blessing references or global settings changes. Confirm git status and inspect local edits first. Read CLAUDE.md, descent/README.md and docs/validation.md. The original playable base is ede451a. The old README's snow pin refers to that base. This checkout includes experimental geometry reuse, direct grid with fallback, the retry tracing correction (9a29bc2), profiling and passive flight forecasts through 04e7f3e. Prediction must never affect the solve. Excluded seed and solver experiments stay excluded.

## First hour

1. Read target/Edge-report.txt. If missing, run py -3.13 pc/check.py. Capture versions and failures. Compare four golden lines at one and four workers against bench/golden.txt. For differences isolate compiler, CPU, checkout and input before changing code. Keep all references. Run py -3.13 pc/check.py --flight for 470 state digests and the two unloaded intervals. pc/roller.hashes is the Linux adaptive benchmark capture, not independent evidence of physical validity.
2. Run cargo run --locked --release -p edge-descent with one browser tab. Compare straight run, first two gates, release, pivot, brake, pause and restart on keyboard and USB DualSense. Record perceived delay, camera discomfort and any slowdown. Reproduce before tuning. The playable scene solves one ski and mirrors the geometry into two cosmetic skis. The separate two-ski roller lab has no gameplay jump control.
3. Before profiling close the editors and downloads. Establish a separate detached worktree at ede451a with a separate target directory. Build identical locked release settings. Time the line example on each, one warmup, five alternating pairs, EDGE_THREADS=1. Compare printed physical rows without the wall line. Check bench examples separately at 1/2/4/8 workers in fresh processes. Use medians and tails, not fastest runs. Traced roller timings include instrumentation and are not game FPS.

## First visual milestone

Use a new local Unreal blank project outside the Rust repo. Start with recorded playback before live integration. Import target/Larkspur.fbx as static meshes with transforms preserved, combine if necessary. Disable generated collision. The finish is 600 m along slope, 539.28 m horizontally and 263.02 m below start. First gate is at 32 m and its opening spans 3.5 to 10 m skier left. Verify 650 cm opening and parity before dressing. FBX importers can reorient axes. Correct the root once and check against the markers.

Read target/motion.csv. Columns are actual seconds, heading in degrees, then 15 groups of slope-local metres x downhill, y left, z normal and lateral tilt (vertical component, not angle). For Unreal centimetres use 100 times (x cos26 + z sin26, -y, -x sin26 + z cos26) with angles in degrees. Reverse winding for the handedness change. Match pc/scene.py's visual offsets and duplicated decks for this test. Interpolate by timestamp and verify frames 1, 61 and 125 against Blender. Presentation never writes back into physics.

Then build a narrow Rust C ABI with opaque run ownership, versioned snapshots, explicit lengths, validated inputs and errors contained at the boundary. Test lifecycle, reset and record/replay before linking an Unreal plugin. One simulation owner advances fixed native steps at the existing 750 or 1500 Hz. Use elapsed simulation time, publish complete snapshots, interpolate on render, expose lag without skipping solves. Bind analog edge, pivot, stance and pause. Avoid double application of dead zones. Compare scripted outcomes before accepting the bridge.

Art order after parity is first-person camera, near snow shading and tracks, lighting, distant terrain and realistic tree clusters, then equipment and skier animation. Keep this course planar until terrain and contact agree. Measure CPU simulation time, GPU time and input latency separately. Defer full body, new terrain physics and force feedback until the basic run works.

## Regeneration

Run the Python check to write target/motion.csv. From the repo root run the following with Blender on PATH or use its full executable path. Use a fresh background process, never an open scene. Generated files in target are disposable.

    blender -b --factory-startup --python-exit-code 1 -P pc/scene.py

The exporter reads the current browser offsets. Check pitch, spacing, flag size and ski styling manually if the browser course changes. For a fresh offline game use rustup target add wasm32-unknown-unknown, then cargo build --locked --release --target wasm32-unknown-unknown --lib -p edge-descent and py -3.13 descent/pack.py.
