# 0013 — The dev-playable prototype (vertical slice)

**Status:** planned 2026-12-09, not started. One question is the user's to settle before building: the platform (below, "Decision needed").

**Standing (2026-12-10):** built in another session as an iPhone browser game (WASM), on `claude/bold-faraday-88cxv9` and `claude/functional-game`. Reaching real time there took departures this record rules out (an upright and heading torque on the trunk, coarse cells and steps, Newton accepted early); that branch's `docs/functional-branch.md` lists them. Its snow and ski lessons (curved terrain, airtime, the sweep) are on main in [0014](0014-curved-terrain-and-airtime.md). The skier, rider and client stay on that branch.

**Standing (2026-12-11):** the playable build is now planned in [0018](0018-ski-first-game.md): skis first, offline on an iPhone.

## Why now
The physics core has been built and checked on a rig: a carriage that holds the edge angle and drives the speed, with no skier. That rig can no longer find what matters next. Every result is steady state, and the game is all transients: edge changes, linked turns, unweighting, landings, and snow that changes under a live skier. Nobody, including the person building it, has yet watched this physics ski and judged whether it looks and feels like skiing.

The slice moves the judge from bench numbers to a person holding a controller. It exposes integration problems (control, transients, cost under play) early, while they are cheap to fix. The rig benches stay as regression gates.

## What the user asked for (2026-12-09)
- Simple graphics.
- A simple skier body with functional balance and strength.
- Controls of the body, not the path (README "Controls", option b), with a moderate assist.
- A recorder that captures data whenever the physics needs more than 1 ms of compute per 1 ms of game time, and statistics on how much game time was spent over that line.
- The ski physics is openly the game's main CPU cost.

## Decision needed: where it runs
| | Native desktop app | Browser (WASM) app |
|---|---|---|
| Physics speed | Full: multithreaded. Estimate on the target desktop, two skis: 0.6 of real time on average, worst ≈ 1.2 (the skier adds a few bodies to ~80). | Single-threaded: the dev viewer runs ≈ 8× slower than real time on a desktop browser, a phone slower again. It would play in slow motion, and the recorder would read "over budget" all the time. |
| How the user gets it | A build per OS: built by CI and downloaded, or built locally with `cargo run`. | A link that opens anywhere, phone included. |
| Threads in the browser | n/a | Possible (SharedArrayBuffer needs cross-origin isolation, an atomics build, and web workers in place of `core/src/pool.rs`), but a project of its own. |

**Recommendation: native first.** It is the only option where the recorder means what the user asked for, and the final target is a desktop anyway. Write the game crate so that the same code also builds for the browser (e.g. with macroquad, which targets both), to give a slow-motion phone view later. What the next session needs from the user: which OS the desktop runs (Windows, macOS or Linux), and whether they can run `cargo`, or want a downloadable build.

## Design

### Crates (README "Architecture")
- `core/`: gains the skier's body: its bodies, the leg actuators as a `ForceSystem`, the boot–binding joints. No controller logic.
- `rider/` (new): the rider's nervous system. Senses with human delays → actuator targets. Player commands in, targets out. It can only reach the body through the actuators (README Principle 7, interface separation).
- `clients/play/` (new): the app. Window, input, rendering, the game loop and the recorder.
- `bench/`: a headless `replay` example that re-runs a recorded session from its input log.

### The skier, version 1
- **Bodies.** One trunk body (pelvis, torso, head and arms lumped; ≈ 60 kg, inertia of a 1.75 m person) and two boots, each fixed to its ski through the existing binding joints (`Joint6`, as on the rig).
- **Legs as actuators.** Each leg is a 6-DOF spring–damper between trunk and boot with a commanded rest pose. Its translation is the foot's position under the hip: lateral is inclination and angulation, vertical is flex and extend, fore–aft is stance. Its rotation is the foot's orientation: roll is edging from ankle and knee, yaw is hip rotation. Leg mass, ≈ 10 kg each, goes into the boot bodies.
- **Strength.** Each actuator's force and torque saturate smoothly (tanh, so Newton keeps a continuous Jacobian) at an elite capability profile. Starting points: leg extension of a few body weights (to be sourced), hip rotation per Heinrich et al. 2022 and trunk per Hildebrandt et al. 2017 (both in references.md). Every value goes into constants.md with its source. Every superhuman value goes into the README's list of unreal elements.
- **Version 2, only if version 1 cannot ski:** articulated legs (thigh, shank, knee hinge) per the README rider.

### The rider and the assist
- The player is the conscious skier. The rider is the trained nervous system (README Principle 3).
- "Moderate assist" means a strong rider, never a helping snow or ski. Concretely:
  - **Lateral balance.** The rider holds the trunk's inclination so that the resultant of gravity and the turn's acceleration passes through the feet's support: tan φ ≈ a_lat/g, measured from the senses (inner ear, foot pressures) with a reflex delay of ≈ 50 ms.
  - **Fore–aft balance.** The rider keeps the pressure centre near the boot centre, plus the player's fore–aft command.
  - **Recovery.** The rider recovers from small errors within its strength.
- **Player inputs** (README Controls):
  - tipping, which sets angulation and the edging intent;
  - fore–aft;
  - flex/extend, where a quick extension pops;
  - rotary, which is hip rotation against the trunk.
- **One assist level parameter** scales the reflex gains and delays between "elite" and "less help". Nothing else changes with it.
- The README's warning applies: a controller that always balances takes over the turn transitions. Crossing into a new turn is a commanded imbalance that the rider carries out, not resists.

### Inputs
- A gamepad (DualSense or Xbox): left stick Y flex/extend, left X rotary, right X tipping, right Y fore–aft.
- A keyboard fallback.
- Inputs are sampled per frame and applied at physics steps. The input log is keyed by step index, so a session replays bit for bit.

### Loop and step size
- **Fixed steps, no dropped physics.** The physics steps at h. If it cannot keep up, game time slows (time dilation) and the recorder notes it.
- **Choosing h.** h = the smallest `Snowpack::step_limit(edge radius, edge angle)` over the two skis at the current edge angles. Quantise h to a few levels (2, 1.41, 1, 0.71, 0.5 ms) with hysteresis, because each `World::set_h` restarts BDF2 at first order (damping).
- **Safety net.** `World::max_stray = 4·contact_width` at the current angle. Use `step_retry`.
- **Floating origin.** On, via `World::recentre = Some(32 m)` (0012).
- **Snow.** Set the cell from the snow: `world.snow.columns = Columns::new(pack.column_cell())`. `Snow::new` alone gives the 0.25 mm reference cell, which is too fine for play.

### The recorder (over 1 ms per ms)
- **Per step, into a ring buffer of the last ≈ 10 s:**
  - wall time of the step and h;
  - game time;
  - Newton iterations, retries and splits;
  - columns in contact;
  - the snow;
  - speed, both edge angles, both loads;
  - the inputs.
- **The real-time factor.** A frame's real-time factor is its physics wall time over the game time it advanced. Over budget means above 1.0.
- **An over-budget episode** is a run of frames above 1.0. When one starts, the recorder keeps the 2 s before it and records until 1 s after it ends. Each episode is written to `recordings/<session>/` as:
  - per-step rows (CSV);
  - a summary (JSON);
  - the step range, so `replay` can re-run it headless under `POOLSTAT=1` for profiling.
- **Session statistics:**
  - total game time, and game time over budget (absolute and %);
  - number of episodes, the longest episode, the worst frame;
  - real-time-factor percentiles;
  - over-budget time broken down by snow, speed band, edge-angle band and manoeuvre (carve, skid, airborne, landing).
- **On screen:** a live real-time meter and the session's over-budget %.
- **The session's input log is always saved,** so any moment can be replayed, not only the over-budget ones.

### Graphics (simple)
- A sloped ground with a grid, for speed and orientation.
- The skis drawn from their node poses, so the flex shows.
- The trunk as a capsule, the legs as lines.
- The groove as a ribbon along the edges' path.
- A chase camera that rides with the body.
- Dev overlays: speed, g, edge angles, Howe's radius for the current edge angle, sideways grip used against the cap (HANDOFF "Grip cap"), and the real-time meter.

### World for version 1
- A long planar slope, 15–25°, with optional rollers. `Terrain::slope` already takes sine waves.
- One snow per run, chosen from a menu: groomed, Federolf average, hard, ice, Federolf soft.
- Snow that varies over the slope needs the core work in HANDOFF open item 3. That comes after the slice works.

## Steps, each one something to watch
1. **Stand.** The skier settles on flat groomed snow and stands. Then on a 20° slope across the fall line: it holds without creep.
2. **Straight run and stop.** Schuss, flex and extend. The recorder and the real-time meter work.
3. **Carve.** Tipping edges the skis and the rider's balance holds the inclination. Linked turns through edge changes.
4. **Skid, sideslip, hockey stop.** Rotary plus edge release.
5. **Snows and rollers.** The snow menu, terrain with rollers, landings.
6. **Review.** Episodes replay headless, and the statistics show where the budget goes.

## Risks to watch
- **Edge changes through flat** are untested on the column contact (the 0–15° blend), and low-angle spin-outs under push were seen on the rig.
- **Stiff actuators** inside the implicit solve: Newton cost and stability. Saturation must stay smooth.
- **Step-size switching** restarts BDF2 at first order. Switching often adds damping.
- **Cost** under live control is unmeasured. Wave landings were the rig's worst frames.
- **Vertical columns on slopes** make the snow 1/cos α stiffer normal to the surface (+10 % at 25°). Keep version 1 at or below 25°.

## Not in the slice
Snow that varies over the terrain, a height-field mountain, powder dynamics (0005), crust coupled to the moving contact (0011), sound and haptics, articulated arms, the phone/touch layer, a polished renderer.
