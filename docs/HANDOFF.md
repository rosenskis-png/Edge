# EDGE game development handoff | Windows | 2026-12-14

**Resume the existing Windows build in C:\Ski.** The live Unreal game is ahead of this GitHub branch. This is a documentation checkpoint, not a backup of the latest implementation. A fresh clone of this branch alone cannot run the Unreal build. If the Windows workspace is absent, request access to it before rebuilding anything.

## Where to work

| Path relative to C:\Ski | Purpose |
| --- | --- |
| Edge | Rust repository. Inspect git status, diff, staged diff, remotes and latest commit before edits. Work on local codex/pc-launch or an experimental child. Base b76f938 includes changes beyond the public playable baseline ede451a. Preserve local edits and untracked files, especially descent/src/bridge.rs. |
| Edge/pc | Read NEXT.md, check.py and scene.py. Also read CLAUDE.md, descent/README.md, docs/validation.md and docs/controls.md. Historical branch instructions are superseded for Windows game work. Leave main and reference results alone. |
| Unreal/EdgeGame | Separate C++ project outside Rust Git. Start with Larkspur.md, EdgeGame.uproject, Source/EdgeGame, Config/DefaultInput.ini and Tools. Do not recreate the project or overwrite maps. |
| Unreal/EdgeGame/Content/EdgeReplay | Larkspur.umap, 90 imported meshes, materials and motion.csv. Project default map remains unchanged. Course is planar at 26 degrees with 22 gates, 6.5 m openings and 600 m downslope. |
| Unreal/EdgeGame/Saved/Logs | EdgeLiveTest.log, EdgeLive.log, EdgeSnow.log, Replay.log and timestamped EdgeTiming CSVs. Inspect locally. Do not publish raw logs or machine-specific credentials. |
| Edge/target | Disposable builds and validation outputs including Edge-report.txt, motion.csv, Larkspur.blend, Larkspur.fbx and line-windows.json. Preserve prior reports before running check.py. |

## Build and test

Windows 11 x64. Git 2.56.1.windows.2, rustc/Cargo 1.100.1 MSVC, Python 3.15.3, Blender 4.5.17 LTS, UE 5.8.4, Visual Studio 18 Community with x64 MSVC 14.52.37032 and SDK 10.0.26100.0. UE warns this compiler is newer than preferred. Resolve Python under %LOCALAPPDATA%\Python\pythoncore-3.15-64, Blender under %ProgramFiles%\Blender Foundation\Blender 4.5, and UE under %USERPROFILE%\Epic Games\UE_5.8. No cloud art service required.

1. From Edge run Python on pc/check.py --flight with the installed interpreter. Use locked release builds. Compare both worker counts against bench/golden.txt. Do not bless changes. The native bridge test compares each frame with direct Rust and checks invalid input, reset and thread ownership.
2. Close the game and editor before linking. From Unreal/EdgeGame use Tools/BuildLive.ps1 to test, build and copy edge_descent.dll to Binaries/Win64, compare its output through Tools/check_bridge.py and build EdgeGameEditor via Tools/BuildReplay.ps1. The latter uses UE's bundled dotnet, project-local UBA storage, no detours and two compile actions. Do not change global settings.
3. Run Ski.cmd for live play. It prepares the groom material if absent, runs the Unreal worker against all 125 reference poses, then opens a window paused. TestSki.cmd also captures the game viewport at 1.5 and 3.5 simulated seconds. Larkspur.cmd verifies the original recorded playback against Blender. In a restricted session UE may fail before logging at Windows MachineId access. Use the normal Windows launcher and inspect logs yourself. Keep the cursor visible, NoCapture and DoNotLock in both modes.
4. Keep the matched Blender reference and motion data together. Tools/reference.py evaluates frames 1, 61 and 125. Tools/compare.py uses Tools/Blender.csv and Saved/Replay.csv. Prior maximum deck error was 0.001019 cm. The DLL reproduced all 125 x 62 preview values over 5,313 native steps. The scripted opening crossed gates at +8.0830 and -4.3081 m and repeated bit-for-bit after reset. The last Rust pass had 50 workspace plus 2 performance-suite tests, all four golden cases at 1 and 4 workers, and 470 roller digests with reload on step 421. These are reproducibility checks, not proof of physical accuracy.

## Runtime and controls

Rust owns the solver. descent/src/bridge.rs exports edge_v1_create/reset/step/destroy. A thread-bound token advances one native step (750 or 1500 Hz), publishing 97 doubles. EdgeLive.cpp owns the simulation thread and passes complete snapshots to LarkspurReplay.cpp. Use simulation time. Never skip solves or feed visual transforms back into the physics. Ski.cmd selects four workers. Visual and timing changes stay outside the solver.

| DualSense | Keyboard | Live intent |
| --- | --- | --- |
| Cross | Space to start, R to reset | Start or resume from pause. Cross while skiing resets to paused start. |
| Options | Space or Enter | Pause or resume |
| Left stick X | A/D or left/right | Edge in ski coordinates |
| L2 / R2 | Q / E | Proportional left / right rotary input |
| Right stick Y | Up / down | Stiffen / compress |
| Triangle | C | First-person / chase |
| Hold R3 | Hold B | Look back |

EdgePad.cpp reads standard USB DualSense reports. Use Unreal's gamepad fallback when native input is absent. Apply the stick dead zone once. See docs/controls.md for the longer-term design. Only one ski is solved with two cosmetic decks. Opposed triggers currently cancel. A real wedge, pressure latch, full skier balance, jump and airborne posture need the corresponding physics. Do not fake them with visual splay or impulses.

The first-person camera uses travel direction, ski slip and suspension. Eye height is provisional. Groom.hlsl and the track ribbons are presentation only. Timing covers the game-thread sample to the first camera/mesh update using that sample, plus queue and worker durations. It excludes USB polling before sampling and GPU/display delay. Measure those separately. Prioritize testing input order and high-edge pacing, then improve snow and camera feel before changing terrain. Document any solver changes with convergence evidence and provenance.

## Windows test checkpoint

- A physical USB DualSense was recognized in Unreal. The player confirmed controls worked throughout. The earlier log included transient reconnects. The reader now ignores unrelated reports and retains a timeout for stale input. Bluetooth and force feedback remain unverified.
- The first interactive timing run produced 6,106 distinct samples. Median sample-to-pose was 3.280 ms, p95 4.051 ms, maximum 871.535 ms. The long outlier was outside worker computation. Pause handling changed afterward. Repeat with Tools/timing.py after a fresh interactive run. Never mix the older screenshot stress run with controller timings.
- TestSki.cmd is now automated and closes itself. A capture stall previously held a stale steering command. The corrected test chooses inputs at each Rust step by position, waits for each requested pose, and cleared both opening gates. Check EdgeLive.log for 2/2, status 0. Demo time is frame-stepped and unsuitable for latency claims. Interactive mode pauses across focus loss or a frame gap above 250 ms.
- EdgeHorizon.cpp and Tools/horizon.py provide provisional scenery outside the piste. Tools/snow.py and Groom.hlsl create a separate groom material. Keep the visual meshes out of the physics. Inspect Saved/EdgeView1.png and EdgeView2.png after TestSki.cmd. The final live chase framing and ridge adjustments need a fresh visual check. The replay camera stays independent.

---

## Historical research handoff from 2026-12-13

The material below predates the Windows game. Use it for research context only.

History lives in the decision records ([index](decisions/README.md)) and in git. Earlier versions of this file were a running log; it was rewritten on 2026-12-09 when the replaced station contact was removed from the code.

## Read first
- [decisions/README.md](decisions/README.md): every decision and where it stands today.
- [decisions/0010-column-contact.md](decisions/0010-column-contact.md): the contact, its results, its open items, and the cost work (long; read its Status, Design and Open sections first).
- [constants.md](constants.md): every value and its source. [provenance.md](provenance.md): every mechanism and what it rests on. [references.md](references.md): every source, and where the full texts are.
- [validation.md](validation.md): how changes are checked (quick tier after every change, reference tier after a physics change).
- `CLAUDE.md` at the repo root: working rules for Claude sessions.

## Archive points
- Branch `claude/archive-2026-12-09-before-cleanup` (commit d07e816): the last state with the station contact (`core/src/ski/contact.rs` in full), the grid-edge memory (`core/src/snow/memory.rs`, decision 0009), its tests (`core/tests/contact.rs`) and the station-only examples (`machining`, `lateral_shear`, `contactcmp`, `jaccheck`, `touchdown`, `settle`). Results quoted in decisions 0002, 0003, 0007 and 0009 were run on that code.
- `claude/funny-planck-msb690` and `claude/youthful-mayer-q9rsw9` are fully contained in `main`. `claude/confident-carson-fyu2wi` is an abandoned line: never merge it.
- `claude/bold-faraday-88cxv9` and `claude/functional-game`: the playable prototype (0013), built in another session as an iPhone browser game. It departs from main on purpose (an upright assist, coarse fidelity, early Newton acceptance); its `docs/functional-branch.md` lists each departure. Don't merge it into main. Its snow and ski lessons moved to main in [0014](decisions/0014-curved-terrain-and-airtime.md).
- Day-to-day work is on `claude/column-contact`, pushed to `main` as well.

## Repository map
```
core/      the physics library (deterministic Rust, no platform dependencies)
  src/world.rs        bodies, systems, the implicit step (BDF2 + Newton), retries, step splits, floating origin
  src/solver/         block-sparse LU
  src/body.rs, joint.rs   rigid bodies; 6-DOF spring-damper joints (bindings, guides)
  src/skier.rs        the skier's legs: actuated joints between the body and the boots (0017)
  src/ski/            ski design → profile → flexible rod model; columns.rs is the contact; contact.rs its shared pieces
  src/snow/mod.rs     Snowpack (the column law, presets, cell and step rules), Snow (terrain + pack + columns)
  src/snow/columns.rs the snow's columns (plastic depth per cell, tiles, swept patches)
  src/snow/crust.rs   crust plate (0011); flow.rs flowing layer (0004); terrain.rs plane + sine waves, or a height field (B-spline)
  src/pool.rs, stats.rs   worker pool (bit-identical at any thread count); per-phase timing
  tests/              columns (contact), integrator, ski_model, flow
bench/     benches and checks (native)
  src/rig.rs, corner.rs, sledge.rs   the one-ski rig, the cornering carriage (one or two skis, or a skier on legs), the sledge
  src/golden.rs       the quick tier's scenarios and the identity run
  examples/           see Diagnostics below; golden.sh, reference.sh, perf.sh, viewer.sh; tools/*.py
  viewer/index.html   the replay viewer (0015): every suite and free-running scenario in 3D at real speed
wasm/      the core as WebAssembly: identity exports and the dev viewer's API (src/viewer.rs)
clients/dev/   the dev viewer page (build.sh → dist/, not committed)
docs/      this file, decisions, constants, provenance, references, validation;
           behaviour.md: the expected-behaviour catalogue and how each entry is checked (0016)
           controls.md: the intended PS5 control scheme and how it maps onto the skier (reference, not built)
```

## What is built and verified
- **Solver (0001).** Implicit BDF2 on rigid bodies, Newton to 10⁻⁷ with a line search on the incremental potential, Levenberg–Marquardt when the direction is not a descent, a trust region on each trial (5 cm, 0.3 rad: 0014), chord iterations gated on the contact's frozen lists, forward-mode AD Jacobians, block-sparse LU. `World::step_retry` halves failed steps; `World::max_stray` splits a step whose pose strays from its guess; `World::set_h` changes the step and restarts BDF2 at first order.
- **Determinism.** libm math only (enforced by clippy), terms summed in a fixed order: native and WebAssembly are bit-identical (`wasm/identity.sh 1000`: 8a726eca6f0d4f83), and results do not depend on the thread count (`bench/golden.sh threads`).
- **Ski.** Defined only by construction (outline, thickness, laminate, camber, mount, edge bevel and radius); a flexible rod that bends both ways and twists; Mössner's GS and carver skis for the benches.
- **Contact (0010).** The ski's underside as rings of section vertices ruled into triangles; the snow as sub-mm columns, each with its own plastic depth; force and Jacobian exact derivatives of the column work. Step sweep along the silhouette, over the snow between the step's start and end poses (0014); frozen per-element lists within a step. Crushing friction μ_c (Tada) and bristle friction (true static friction). On curved terrain the wetted region is bounded from the terrain's curvature (0014), so a ski in the air reads nothing.
- **Terrain.** A plane with sine waves, or a height field (`Terrain::Field`, a C² bicubic B-spline with a curvature bound, 0014).
- **Snow law (0002, 0006).** Crush front: elastic k_e to the onset σ_b, then σ_b plus hardening. Presets: Mössner linear snows by H_V (`soft_piste`, `groomed`, `hard_piste`, `glacier`; Stuben is `mossner(…, 0.67 N/mm³)`) and Federolf's soft, average and hard pistes (crush front). Per snow: `Snowpack::column_cell` (1/16 of the 1 MPa depth, 0.5–2 mm) and `Snowpack::step_limit` (1.25 ms·√(L/0.1 mm), at most 2 ms; L from the snow, edge radius and edge angle).
- **Crust (0011).** A plate on the column law; holds then cracks across sourced ranges, gated with the real ski on the bench. Not coupled to the moving contact.
- **Flowing snow (0004).** A depth-averaged flowing layer, verified (exact Coulomb acceleration, static rest, dam break). Not coupled.
- **Floating origin (0012).** Built, off by default.
- **Skier, stage 1: legs (0017).** A rigid body on two legs above the boots. Each leg is an actuated 6-DOF joint: an impedance toward a target pose, saturating strength, a force–velocity limit along the leg and skeleton stops. Its modes are absorb, stiff, tuck and extend. The body acts on the skis only through the legs; its values are game feel. On the bench (`Corner::build_skier`) the drive still holds the body's roll, so the edge.
- **Dev viewer.** `clients/dev` runs the cornering bench in a browser on the WASM core: the turn from above, load along the ski, groove sections. Single-threaded, about 8× slower than real time on a desktop browser. Published privately as the artifact "Edge carve bench".

## What the bench shows (one ski or two on a carriage, or a skier on legs)
- **Carving (0008, 0010).** With a push the edge can hold (half its demand), every edge angle 15–55° carves on the edge line (ω/(v/R_e) 0.96–1.00); the path radius is in Howe's measured band. The carving speed limit and the carve → skid transition emerge; on hard snow sideways grip saturates at 0.535 g (0.76·tan θ). Static hold: no creep.
- **Grip cap (0010, "What a deep carve holds").** Sideways over vertical load, converged:

  | Snow | 45° | 55° | 65° |
  |---|---|---|---|
  | Stuben / groomed | 0.79 | 0.97 | 1.02 |
  | H_V 3 | 0.77 | ≥ 0.81 | 1.04 |
  | Hard (H_V 10) | 0.69 | 0.78 | 0.84 |
  | H_V 30 | 0.60 | 0.63 | 0.80 |
  | Ice (H_V 90) | 0.51 | 0.50 | 0.55 |

  A sharper edge raises it on ice (0.69 / 0.75 at 15 / 5 µm against 0.51 at 50 µm). Racers reach 1.5–2.5 g; the lever was the reload law (Open 5). With the aged reload (0019) a held skid on Stuben reads 1.03 at 45° and 1.78 at 65° at a converged step; these free-run caps were not re-read. A 65° skid at 2 ms read half its converged side force; the step rule now holds the step to 2 ms·tan 35°/tan θ above 35° (0020: 0.65 ms at 65°), within 5 % of the finest runs.
- **Skid.** A steady skid's sideways force is 0.68–0.73 of the load, independent of speed over 10–45 m/s. Machining against Tada: crushing friction adds +0.13 to +0.15 at every angle.
- **Convergence.** Carve and skid readings converge in cell size and step (ladders in the reference tier).
- **Against the behaviour catalogue (0016, `docs/behaviour.md`).** Free runs read against the user-supplied catalogue: 27 checks pass and 4 fail.
  - **Pass:** glide and glide-out (μ 0.040–0.042, tip or tail first), stall and back-slide up a slope, carve radius against edge (on the edge line, 7–19 % inside R_sc cos θ), hockey-stop rate against edge (0.41/0.66/0.96 g at 15/30/45°), holding and side-slipping at 30°, lift-off over a crest, compression in a dip.
  - **Fail:** a skid on ice brakes at 0.74× hardpack; no preset sinks like soft piste (all are E4–F2 by S7).
- **The skier on legs (0017).**
  - Glide, carve, dip and sinkage match the carriage: the legs add nothing to the snow.
  - The held hockey stop no longer hops: 1.2 W against 1.7 W on the pair carriage.
  - Absorbing over a 0.4 m kicker at 20 m/s, the skier flies 0.67 s and lands at 4.2 W, against 2.2 s and 8.1 W for the carriage (catalogue 11.13).
  - Stiff legs on that kicker crash (6.4 W, then a 176° spin).
  - A tuck-then-extend jump on the flat gives 0.40 s of air.
  - All 7 skier checks pass. The legs add no measurable cost per step.

## Cost
- **Budget (decided 2026-12-09):** the ski physics is openly the game's main CPU cost. Target machine: a ~$3k desktop, 16 cores, single-thread speed ≈ 1.7× this VM.
- **Now, two skis, no skier** (`POOLSTAT=1 PAIR=0.25 bench/perf.sh`, then `bench/tools/desktop_rt.py`), over 43 scenarios (0–45 m/s, 15–65°, eight snows, slopes, headings, waves, rollers, skids, holds), 2026-12-10:
  - the desktop estimate is 0.57–0.67 of real time on average;
  - the worst is 2.44–2.93, the 45 m/s parallel skid on Stuben (2.1 at 30 m/s);
  - 4–7 scenarios are above real time: fast skids, the wave landings, ice.
  - The worst rose from 1.14–1.19 (41 scenarios, 2026-12-09) when the sweep began recording a skid's whole trail (0014). The second ski in a skid runs through the first's trail.
- What a step costs and where it goes: 0010 (the cost entries) and `POOLSTAT=1`.

## Open, ranked by what the game needs
1. **Live control is untested.** Every result is steady state: a fixed edge angle, settled. Untested: edge changes through flat (the 0–15° blend), linked turns, unweighting, landings. Spin-outs at low edge angles under push have been seen. The step limit depends on the edge angle, so at play it must follow the current angle (0013).
   - **Measured in [0019](decisions/0019-free-yaw-and-grip-cap.md)** with the snow alone turning the ski: a linked turn through flat (30° → −30° at 180°/s) engages the new edge and carves on Stuben and soft snow. A released or low-edged ski is nearly yaw-neutral (yaw moments ≈ 1 N·m; Coulomb damping μN·L²cos²β/(12v)), so it keeps the turn's yaw rate or spins out: physics, the skier is the stabiliser. The game's yaw couple must damp yaw; a few N·m holds a steady skid. Unweighting and landings remain untested.
2. **No balance yet (0017 stage 2).** The skier has legs, but the bench's roll spring still holds its edge from outside. Edge from angulation, lean from the body's place over the edges, the balance limit (7.21–7.22) and the controls' mapping (`docs/controls.md`) are next. The legs already absorb: the hockey-stop hop and the rigid landings are gone (0017). Stiff legs crash on the 0.4 m kicker, and that crash is unexamined. The carriage's ≈ 25 Hz vertical mode on hard snow has no physical damping. The aged reload (0019) stiffens it on freshly crushed columns, still without loss. Theile's Kelvin element with a per-column state is the complete form and the next snow step: a stored Kelvin strain per column, decaying as e^(−age/τ) when unloaded and integrated exactly over a step when loaded, which would replace the age rule. Its parallel-dashpot shortcut was built and rejected (0020, 2026-12-13): it double-counts the aged reload above 1/τ and made the 35° free carve hold harder with speed and spin out (7.23 wants the arc to open). The per-column depth record built for it (a stamp and an f32 per column, order-independent max) was cheap and kept the threads identity; it was taken out with the damping, and is the storage pattern for the state. **Angulation holds** (0018, "The angulation hold, measured", 2026-12-11).
   - The column law holds a resultant inside the base normal:
     - at 0.25–6 mm on firm snow and 2–20 mm on soft, except 20 mm cells at 60° in snow that sinks 14–18 mm;
     - static and at 12 m/s;
     - edges of 15–60°.
   - The flight prototype's "no shear across the base" was the chatter of its 6 mm cells (load cv 0.15), not the snow.
   - **The limit is on the other side.** A resultant on the base normal washes out. A carve needs the resultant at least 15° inside the normal at 45°, and at least 23° inside at 60° (the grip cap, Open 5).
   - Soft snow needs a cell of at most about 0.7× its sinkage.
   - Not run: a dynamic edge change.
3. **One snow per world.** `Snow` holds one `Snowpack` and one column grid with one cell size. Snow that varies over the terrain needs a spatial snow state (0006) and grids of different cells meeting. Structural, not tuning.
4. **Columns are vertical; real terrain is steep.** The height field exists (0014), and so do the prototype's 26–44° pitches. The snow's response should not depend on which way is down. Against columns along the surface normal, vertical columns overweight a face's work by 1/cos α when the face is parallel to the surface (+15 % at 30°), and by (1 + tan α tan θ)/cos α for a ski edged θ into the hill on a traverse (×1.82 at α 30°, θ 45°). Dividing the law by n_z fixes only the parallel face. The fix is rasterizing along the local normal (0014 Open 1). The benches tilt gravity on flat snow, which is exact. Scoped in [0019](decisions/0019-free-yaw-and-grip-cap.md) (2026-12-12): the per-column law along n is derived (δ_n = dv/(n·N_f), cross-section c²/n_z, moment arms at the hit points). But the passes' z-over-(x, y) faces cannot represent a base that overhangs in world coordinates (steep pitch, edge into the hill), so the fix needs a snow frame per world or region, a design choice. Today a world on one mean pitch is exact by tilting gravity. On the 13° sledge, vertical columns move Δ by 0.1–0.2 m.
5. **The grip cap and the reload law** (0003 b, 0010). On ice a held skid brakes at 0.74× hardpack, where the catalogue has skids "long and fast" (0016; ice-scraping data wanted). Theile's rate-dependent reload, the virgin curve indexed by plastic sinkage; k_e = 10·H_V on the Mössner presets is unsourced.
   - **Mechanism found ([0019](decisions/0019-free-yaw-and-grip-cap.md)):** the groove floor springs back by p/k_e under the ski's sidewall behind the edge; with R = (H_V/k_e)·tan²θ the cap is (tanθ − R·cotθ)/(1 + R), which matches 45° and 65° measured. Theile's instantaneous reload is stiff (≈ 3·10¹¹ Pa/m), so the sourced law raises the cap to ≈ 1.0 at 45° and 1.6–1.8 at 65° (racers 1.5–2.5 g). **Built (0019, 2026-12-12):** a column crushed `age` ago reloads at k_e/(1/r + (1 − e^(−age/τ))(1 − 1/r)), r = 30, τ = 21 ms, with a step stamp beside each floor. Held skids converge to 1.03 at 45° and 1.78 at 65° (racers 1.5–2.5 g). The 65° residual against tan θ = 2.14 remains, and is not the springback zone. **The step (0020, 2026-12-13):** at 2 ms a held skid lost 14 % of its grip at 45° and 50–77 % at 65°, from a 12.5 Hz load cycle the coarse step drives (not age quantisation, not the sweep per step). The step rule now holds h to 2 ms·tan 35°/tan θ above 35°: within 5 % of the finest runs, and cheaper per simulated second (Newton stops fighting the cycle).
   - **The step halves high-edge grip at 2 ms:** a 65° skid reads 0.87 at 2 ms against 1.78 converged (aged reload). `step_limit` gives 2 ms there (0019's 0.93 ms was an arithmetic slip). Near carves, the error goes roughly as 5 %·ρ² with ρ = u·h/w (sideways travel per step over the base face's width). It is not a general rule, because fast wide skids converge at ρ ≈ 15. So there is no slip term yet. Bench high-edge near-carves at h ≤ 0.5 ms.
6. **Displaced snow: skid braking, powder and deep snow** (0004, 0005): the inertia of displaced snow, the plow pile, snow above the ski. Today powder is soft columns with no flotation dynamics, and no preset sinks like soft piste (S7: all are E4–F2, 0016), and skid drag does not depend on speed: a free hockey stop loses speed linearly (0.66 g on Stuben from 15 m/s, 0.77 g on soft; 0015), and no gate measures skid deceleration yet.
7. **The sledge gate (0007)**, re-run on columns with the aged reload ([0019](decisions/0019-free-yaw-and-grip-cap.md), 2026-12-12; the bench now tilts gravity over flat snow): Δ 2.46 m (GS) and 10.56 m (CA) with μ_k 0.04, 13–15 % fast. With μ_k fitted to the light-barrier times (0.08 / 0.07): Δ 3.64 m / 6.51 m. Mössner's elastic model gives 2.32 / 10.47 m, their hypoplastic 0.85 / 0.70 m. **Parked 2026-12-13:** two independent photogrammetric estimates put the stance at 0.43 m and the whole-sledge centre of mass at 0.34 m, centred, which brackets the assumed geometry. At that geometry Δ barely moves and the sledge still tips late. The gate stays a detector and is not fitted further; 0019 lists the two diagnostics to run if it is reopened. GS carves about 12 % tighter than the track from the start, the same at every μ. Past the fall line the sledge tips: the unsourced stance and centre-of-mass height decide it. About 4 min per run at 1 ms.
8. **Landings and fast skids at fine cells** (0014 Open 2–6): a flat landing touches the whole base (10⁵ columns or more at sub-mm cells). Fast skids pay for their swept trail (2–2.7× since 0014). The end pose can stray past the 2 mm sweep margin at a landing. Height-field lookups run per column.
9. **Smaller items:** lateral-force aliasing at section creases (0010 Open); the γ effect on steep faces (0003 d); μ_c's dependence on snow state; elastic-branch damping (Mellor tan δ); the crust coupled to the moving contact (0011); unsourced constants (μ_s, z_ref, rig constants, ski torsion and loss factors); the rig's energy total omits the bristle's stored energy; `World::solve_static` has no friction.

## Next
**The game is planned in [0018](decisions/0018-ski-first-game.md)** (the user, 2026-12-11): skis first. A point-mass body sits on two legs whose force acts along a line through the centre of mass, with capped joint moments, goal-pressure absorption and no reflex delay. The skier's efforts stay human-sized, and there is no jointed body until the skis feel right. A lift-served mountain, played offline on an iPhone at close to real time. **Standing (the user, 2026-12-13):** the target is a desktop computer; the phone was always a development tool and stays one. It is a tangent to learn from, built by a new thread on its own branch and GitHub Pages. That thread does the snow work it needs itself, with a departure ledger: a soft snow that sinks 1–5 cm, columns along the normal (Open 4), the angulation hold, free-yaw stability. What proves out comes back here. Before 0018: the skier was to be rebuilt in a separate thread (the user, 2026-12-10). Stage 1's legs and a parked stage-2 attempt are in 0017, with its lessons and the user's notes: the ankle is locked in a ski boot, and the start pose needs revisiting. This thread continues on snow physics. Then decision [0013](decisions/0013-playable-prototype.md): a dev-playable prototype with a simple skier (balance and strength), body controls with a moderate rider assist, simple graphics, and a recorder for every stretch where the physics falls behind real time.

## Diagnostics (bench/examples)
| Example | What it does |
|---|---|
| `perfsuite` (`bench/perf.sh`) | 43 cost and behaviour scenarios, among them waves and two rollers (airs off a height-field ridge); env options in its header (`PAIR`, `POOLSTAT`, `STATIONLOG`, `PREDLOG`, `STEPTRACE`, `FREE`, `DEMAND`, `SNOW`, `HV`, `CELL`, `H`, …). `SET=free` runs the 31 free-running scenarios (gravity and the edge hold only), each read against the behaviour catalogue (`catalogue <entry>: PASS|FAIL`, then set checks; `docs/behaviour.md`); `SET=skier` the 10 with a skier on legs (0017), and `SKIER=absorb\|stiff\|tuck` puts one on any scenario; `SET=all` all three; `RECORD=dir` writes each run's motion for the viewer |
| `bench/viewer.sh` | records all 84 scenarios (~20 min; filters record some, e.g. `bench/viewer.sh skier`) into `target/viewer`; watch with `python3 -m http.server -d target/viewer`, or publish its index.html, data/index.json and data/*.txt as the "Edge replay" artifact (0015) |
| `cornering gs\|ca` | the cornering carriage; carve, skid (`DRIVE=path SLIP=β`), hold (`V=0 F=…`); env in its header |
| `golden` (`bench/golden.sh`) | the quick tier's four digests (rig, carve, skid, skier) |
| `coljac` | each contact term's Jacobian against central differences |
| `colmachining` | sideways machining under a fixed load (Tada's test) |
| `crustlab` | the crust plate on the bench, with and without the ski |
| `skid` | the rig skidding sideways; deceleration |
| `settle_check` | does the snow carry the rig once settled |
| `stall` | finds the worst Newton step and prints its trace (with a finite-difference slope probe) |
| `rigcheck` | the rig in free fall: internal energy must not grow |
| `sledge_turn gs\|ca` | the 0007 sledge gate (not re-run on columns) |
| `sluff_chute` | the flowing layer's verification |
| `snowlab` | ski-less indentation checks of column laws against published data |
| `structure_convergence` | ski beam responses against the continuum reference |
| `factorbench` | timing of the block-sparse LU |

`bench/tools/desktop_rt.py` turns a `POOLSTAT=1` suite run into the desktop estimate; `bench/tools/station_sum.py` sums `STATIONLOG=1` output along the ski.

## Game branch only · codex/first-descent

See [First Descent](../descent/README.md) for the playable slice on ab4189f. The desktop host embeds the WebGL client, uses loopback and reads standard gamepads. Run the line example for the release and braking regression. On the development host one physics thread completed its 8.02 simulated seconds in 7.93 s without rendering. At 3.26 s the measured slip was 0.4°, after releasing at 2.26 s. The opposite turn reached −31.3° course. The triggered pivot and edge took speed from 12.06 m/s at 6.27 s to 2.07 at 8.02 s. Results are for the soft play grid only. Retest before changing the pinned snow revision.

### First Descent · 17° update

The 10° results above describe the original slice. At 17° on the same snow, the line regression reversed course from +26.2° to −20.3°, then braked from 17.41 m/s at 6.27 s to 3.27 at 9.27 s. A straight run passed 600 m in 25.95 s. Alternating pivot input sin(i·0.05236) with zero manual edge, 12 steps per sample for i=1..374 after a one-step launch, ended at 16.90 m/s in Auto and 18.96 in Manual, against 18.79 straight. The physics step stays fixed. Render requests span at most six steps and two near fast edge transitions. A repeated alternating ±0.76 edge script (62 samples per side) gave identical frames at every common sample. Near flat (|edge| < 10°), the local WASM compute time per reply in this test fell from 54 to 8 ms at p95 and 127 to 83 ms worst. The smaller packets improve response, but individual solver stalls remain. No device FPS claim.

## Larkspur GS · playable branch

Use descent/README.md for the new course and controls. The line example checks a high-edge reversal and a braking skid. The opening two gates can be linked with early edge changes. A clean 22-gate run and high-edge frame pacing on physical phones remain playtest questions. The snow model is unchanged.
