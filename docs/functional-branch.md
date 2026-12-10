# The functional-game branch (`claude/functional-game`)

The question this branch asks: what if we made a functioning game that's as close to real as possible, but more willing to give up accuracy to be functional? It is kept apart from `main`. Every departure from the README Principles is listed here, so it can be judged or undone.

## Departures

1. **Upright assist** (`play/src/session.rs`, `Upright`). This is a torque on the trunk toward the body line the rider wants (k 30 kN·m/rad, c 3 kN·m·s/rad). It also softly holds the trunk's heading to the skis' mean heading (3 kN·m/rad). It breaks Principle 1: an assist on the body, not a muscle. Without the heading hold the trunk's yaw was free. It drifted against the skis, the leg targets (in the trunk frame) twisted the boots, and the skier pitched over within 2–3 s of the first turn.
2. **The body line from the trunk's path, not the felt foot force** (`rider/src/lib.rs`). The body line is the snow normal, leaned by the turn's sideways acceleration (balance in a steady turn), plus the commanded lean (8° at full tip). The acceleration comes from the trunk's velocity, filtered over 0.3 s. Following the felt foot force (filtered over 30 ms after a 50 ms delay) fed the snow's chatter back into the lean. Edges swung 0–54° at a ~1 s period under constant tip; with this they hold 33–41°.
3. **Legs.** Damping is about twice the stiffness ratio before (c 3.5 kN·s/m against k 25 kN/m), and the caps are higher (lateral 1.5 BW, vertical 4 BW). The rider's voluntary movements follow over 0.15 s (was 0.08 s).
4. **Fidelity** (`Fidelity`, overridable by env: CELL, RING, ELEM, STATION in mm, TOL, H in ms): 4 mm cells, 0.5 m ski elements, 0.15 m stations, tolerance 1e-5, fixed 4 ms step. Mean RT is about 1.6–2.4 natively on one VM thread in turns (~1 when running straight). The cost is then mostly column contact (~60%) and terrain height lookups inside it (~19%), so a coarser cell no longer helps. Larger steps raised the Newton iterations in turns and cost as much as they saved.
5. **A fall** needs the trunk to be down (on the snow, or tipped past 80°) for 0.4 s on end, so a hard landing that folds the legs for a moment does not end the run.

## Terrain

`play/src/terrain.rs` is now an open big-mountain face, 2400 × 600 m at 2 m spacing:
- the fall line runs 26–44° with benches, after a gentle first pitch;
- bowls, and spines and gullies;
- rounded rock bands of 5–14 m (50–60° faces);
- couloirs with walls;
- pillows.

Rock bands are shaped so the field's curvature bound stays about 0.65 /m: the contact uses that bound as a culling margin everywhere. For seed 7, 72% of the face is over 30°. `cargo run --release -p edge-play --example hillshade > h.pgm` draws it.

## Measured (headless, `play/examples/run.rs`, seed 1)

- **No input:** stands, runs straight to 39 m/s, and takes a big air off a rock band at ~10 s, upright through it.
- **Linked turns** (±0.7 tip every 1.6 s), first pitch: clean, with edges ±33–43° and both skis loaded. On the steep face it fell at 11.6 s, landing from an air; the fall rule was changed after that run.
