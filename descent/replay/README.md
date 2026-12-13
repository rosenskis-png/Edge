# Larkspur camera study

This is a standalone pose replay. The existing game and controller test run unchanged. Build from the repository root with the wasm32 target installed, Node and Python 3.

```sh
cargo build --locked --release --target wasm32-unknown-unknown --lib -p edge-descent
node descent/replay/capture.cjs > target/poses.jsonl
python descent/replay/pack.py target/poses.jsonl
```

Use a UTF-8 shell for the redirect. Open target/Edge-Replay.html in a WebGL 2 browser. Drag the timeline to pause. Change view while paused to compare identical poses. The rate button cycles through full, half and quarter speed. The script applies edge commands at distance thresholds and ends with pivot and braking inputs. It is a short scripted demonstration, not a recorded player session.

## Rendering the same trajectory in another engine

Each JSON line contains 97 numbers rounded to seven decimal places. Use actual times since the integration rate changes. The first 37 follow single.rs HEADER. Time in seconds is at 0, edge in degrees at 3, single ski load in N at 7, speed in m/s at 8, course and slip in degrees at 9 and 10, and carriage X and Y at 11 and 12. In the slope frame X runs downhill, Y left, Z out of the surface. Apply the 26 degree pitch once when converting to a horizontal world frame.

The remaining 15 groups of four are sampled from tail to tip. Each group stores station X, Y, Z in metres and the vertical component of the ski's local lateral unit vector. These are station positions and partial orientations, not full rigid transforms. The browser approximates local roll, lifts the topsheet for visibility and draws two cosmetic copies. The tracks are illustrative. A future engine can interpolate these same samples before adding live simulation. Use the file for camera comparisons, not solver restarts.

The packer shares the scene and draw code from web/index.html via named source boundaries. Recheck these if the live renderer changes.
