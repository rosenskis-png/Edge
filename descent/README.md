# EDGE · First Descent

Larkspur is a 600 m downhill playground on a 17° planar pitch. Link turns through twelve optional gates or free ski. The finish reports time, gates and peak speed. This prototype simulates one flexible ski and renders two copies. No physical skier or independent wedge.

## Sideslip edge

The default Auto setting tips the ski up to 5° as it slips sideways. It starts near 5° of actual slip and reaches full strength around 60°. It tapers away as you edge manually and has no influence from 12° of commanded edge onward. Pause and tap **Sideslip edge** to compare Auto and Manual mid-run. This setting persists through restarts within the page.

## Touch controls

Open the standalone HTML on a phone, preferably in landscape. Slide the left pad sideways to edge. Slide the right pad sideways to pivot, up to stiffen or down to tuck. For a braking skid, pivot and then edge in the same direction. Lift a thumb to release just that pad. View switches cameras. Pause includes Restart.

## Play on Windows 11 x64

1. Extract the Windows zip. Run edge-descent.exe and leave its console open. The executable is unsigned. It serves the game only on the computer's loopback address and opens your default browser. If needed, copy the printed URL into Edge or Chrome. Use one tab per host.
2. Connect a DualSense over USB and press a button while the tab has focus, or use the keyboard. Look for Gamepad in the top right. Only standard browser mappings are read. Click Start run for audio.
3. Begin with small inputs. Release the edge before changing sides. To brake, pivot first with L2 or Q, then progressively edge left while holding the pivot. Mirror with R2 or E and right. The red poles bound the run.
4. Close the console to quit. The separate First-Descent.html build works offline without a server and runs physics in a browser worker. Use only one build at a time.

|Action|DualSense|Keyboard|
|---|---|---|
|Start or restart|Cross|Enter to start, R to restart|
|Edge|Left stick sideways|Left/right or A/D|
|Rotate|L2 / R2|Q / E|
|Stiffen / compress|Right stick up / down|Up / down|
|Change camera|Triangle|C|
|Look back|Hold R3|Hold B|
|Pause / resume|Options|Escape|

The lower-left indicator appears under 0.9× simulation speed. Physics slows under heavy load rather than skipping steps. Take pauses in a focused tab. There is no controller rumble, collision with gate poles, jump, or moving terrain. Passing through a gate scores one point. A roll beyond 70°, speed under 0.68 m/s or leaving the piste ends the run.

## Build from the repository root

Use stable Rust with edition 2024 support. No npm or web assets are needed.

```sh
cargo run --locked --release -p edge-descent
cargo test --locked --release -p edge-descent --lib
cargo run --locked --release -p edge-descent --example line
rustup target add wasm32-unknown-unknown
cargo build --locked --release --target wasm32-unknown-unknown --lib -p edge-descent
python descent/pack.py
```

The last command writes target/First-Descent.html. Use EDGE_THREADS=1 for native timings. The Windows host defaults to one physics thread. On Linux open the printed URL. The line example asserts turn direction, slip on release, opposite edge engagement, pivot and braking. The benchmark uses fixed script inputs, independent of gate placement.

## Mechanics and limitations

The snow core is pinned to ab4189f. The controller descends from the single-ski lab. An external roll moment at the plate stands in for a balanced skier. It is gated by live contact. A hidden yaw inertia takes the opposite of each rotary input. On release an active controller resists slip and slip rate with a limited torque. This is a gameplay choice. Neutral will tend to straighten a flat ski. The hidden rotor has unlimited travel. Suspension takes vertical forces and the suspended mass carries quadratic air drag. Turning and braking come from the simulated contact. No velocity, turn radius or course is imposed after launch.

The visible skis copy 15 sections of the single solved ski, with exaggerated width and tips. Two cosmetic tracks follow the copies. Snow memory is under the single physical ski. Use the physics output for research comparisons only after a finer grid and timestep comparison. This is a deliberately coarse play configuration.
