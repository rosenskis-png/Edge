# 0015 — Watching the physics: the replay viewer and free-running scenarios

**Status:** built 2026-12-10. Tooling; the physics is unchanged (golden identical).

## Context
Every gate so far reads numbers off steady, driven benches. The user asked to judge the physics by eye as well: watch each test at real speed and see whether it looks like skiing. One fact shapes how: the 43 suite scenarios are driven. The carriage drive holds the speed, and in skids it also holds the path and the slip. Watching them can show a ski's line, bend, chatter and landings. It cannot show whether a ski slows as it should.

## Choice
- **Recorder** (`perfsuite`, `RECORD=dir`). Per scenario, at 60 Hz from launch, it records:
  - the carriage's position, orientation and velocity;
  - per ski, per group of 6 contact rings (≈ 5 cm): the middle ring's pose, the group's load, its load-weighted pressure centroid and its largest sinkage;
  - the terrain sampled over the path.

  Each scenario writes its own entry; `index.json` is rebuilt from all of them, so a partial re-run replaces only its own. Layout in `record` and `record_finish`.
- **Free-running set** (`SET=free`, 12 scenarios; `SET=all` with the suite). Only gravity and the edge hold act: roll is held to the snow, pitch and yaw are free. In the hockey stops the yaw lock also holds the launch heading, as a skier holds the skis across. One hockey stop runs with the yaw free. Each scenario is named for the behaviour the eye checks. The driven suite is unchanged; `T` applies only to it.
- **Viewer** (`bench/viewer/index.html`, three.js 0.147).
  - Cameras: chase, side, above, spectator (zoomed like a course-side camera) and orbit.
  - Playback from 0.1× to 2×, with scrubbing, looping and play-through.
  - Tracks drawn from each ring group's pressure centroid, coloured by sinkage; the ski's base coloured by load.
  - Speed and snow load traced over time.
- **Build** (`bench/viewer.sh`, ~15 min). It records all 55 scenarios (driven 3 s, free 3–5 s) and packs each as base64 of its gzip, which the artifact server will serve; 22 MB in all. It is published as the owner's private artifact "Edge replay"; re-publish after a physics change.
- **Fix to a reading:** `R_path` summed raw heading differences, which are wrong when a run turns past ±180° (only in runs longer than the suite's 1 s). They are now wrapped.

## First watch (measured 2026-12-10, physics of c213478)
| Scenario | Reading |
|---|---|
| free straight e0, 15°, 10 m/s | 10 → 18.6 m/s in 4 s. Resistance ≈ 0.04 g: glide only, since the model has no air drag. |
| … launched 5° off its path | Lines up: slip 5° → 3°. |
| … tail first, 5° off its path | The same speed gain as forward. Slip 175° → 177°: it holds its line tail first and does not swap ends. Driven check (`cornering gs`, `DRIVE=path EDGE=0 V=10`, `SLIP=−5` and `−175`): drag 0.040 per vertical both ways. |
| free carve e35, 20°, launched down the fall line at 10 m/s | 10 → 18.6 m/s, heading turns 74° in 5 s, slip −1°. The arc widens once speed passes the ≈ 12 m/s at which a 35° edge carries its 22 m line (v² = g·tan θ·R). |
| free carve traverse e35, 20°, 15 m/s | Carves 87° uphill, stops at 3.2 s, slides back. |
| free pair carve | The same as the single ski to the printed digit. |
| hockey stop, yaw held, e30, 15 m/s, Stuben | Stops in 2.31 s over 17.5 m (mean 0.66 g). Speed falls linearly: the drag does not depend on speed. Snow load swings 0–4.6× weight at ≈ 8–10 Hz, so the ski hops and leaves a washboard track. |
| … soft (Federolf soft) | 1.99 s, 14.9 m (0.77 g); longer airborne gaps. |
| … e40, 20° slope, 20 m/s, hard | 20 → 7.3 m/s in 4 s down the 20° slope. Net 0.32 g; the snow's share ≈ 0.66 g. |
| hockey stop, yaw free | The ski swings into line with its path (heading −20°, slip → 0) and runs on at 2.3 m/s. |
| skid 45°, yaw free | Turns 87°, slows to 0.8 m/s in 4 s. |
| roller400 straight, 20 m/s | Flies off the crest and lands. Snow load peaks at 81× weight at touchdown; 14 retries; worst frame 21× real time. |

Driven scenarios run for 3 s instead of the suite's 1 s:
- **Spin-outs after airs.** roller150 carve v15 and wave5 carve v30 spin out after their airs (slip 72°, 76°). The drive's side force is constant, not transmitted through the snow, so it keeps pushing while the ski is in the air. This is a bench artifact.
- **Flagged carves.** carve v30 e50 hard and carve v20 e50 load90 read R_path ≈ 1.25 R_e over 1.5–3 s and are flagged. They pass within the suite's 1 s.

The first version of the tail-first scenario launched uphill, with the fall line along the heading. It read as 0.55 g of braking. That was a setup error, and watching it caught the error.

## Readings
1. **The rigid carriage is a poor stand-in for a skier once it runs free.**
   - With no legs, a held skid hops and a landing peaks at ~80× weight.
   - Chatter and landing feel cannot be judged until a body with compliant legs carries the ski (HANDOFF open item 2).
   - Run straight, tail first, carving and stopping, its behaviour reads as skiing.
2. **Skid braking does not depend on speed.** A hockey stop loses speed linearly. This is the known gap: the displaced snow carries no momentum (0004, 0005).
3. **The magnitude is plausible but unchecked.** Hockey-stop deceleration of 0.66–0.77 g of body weight has no measured gate yet.
4. **Tail-first is stable in the model.** A flat ski run tail first holds its line. There is no data either way yet; the earlier claim that it is yaw-unstable was not measured.

## Open
1. **A behaviour catalogue.** For each free scenario: what real skiing does, with sourced ranges where data exist (skid deceleration first), so watching has something to fail against.
2. **The drive's side force in the air.** Carry it through the snow (scale it by contact) or drop it for airs, so driven runs over terrain stay meaningful past their first air.
3. **Legs.** A compliant link between the carriage mass and the ski, or the skier body (0013's successor), before judging chatter and landings.
4. **The snow's own cut in the viewer.** Columns are forgotten behind the ski. Tracks today are pressure centroids, not the cut's depth and width.
