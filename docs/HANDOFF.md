# Handoff: state at 2026-12-15

Edge is a ski game built on real ski–snow physics ([README](../README.md): the vision and the rules). The physics core runs on test benches. The game is built by a second agent (Codex) on `codex/*` branches, on a pinned `main` ([AGENTS.md](../AGENTS.md) sets the division, 2026-12-15). This file is the physics state. The game's state lives in `descent/HANDOFF.md` on the game branch.

This file is the current state only. History lives in the decision records ([index](decisions/README.md)) and in git. Earlier versions of this file were a running log; it was rewritten on 2026-12-09 when the replaced station contact was removed from the code.

## Read first
- [decisions/README.md](decisions/README.md): every decision and where it stands today.
- [decisions/0010-column-contact.md](decisions/0010-column-contact.md): the contact, its results, its open items, and the cost work (long; read its Status, Design and Open sections first).
- [constants.md](constants.md): every value and its source. [provenance.md](provenance.md): every mechanism and what it rests on. [references.md](references.md): every source, and where the full texts are.
- [validation.md](validation.md): how changes are checked (quick tier after every change, reference tier after a physics change).
- `CLAUDE.md` at the repo root: working rules for Claude sessions. `AGENTS.md`: who owns what, and the rules for the game agent.

## Archive points
Branches retired on 2026-12-15 are kept on the branch `archive`. Its one commit has each retired tip as a parent, and its README lists them. Restore one with `git branch <name> <commit>`. Decision records name these branches as they were:
- `claude/archive-2026-12-09-before-cleanup` (commit d07e816): the last state with the station contact (`core/src/ski/contact.rs` in full), the grid-edge memory (`core/src/snow/memory.rs`, decision 0009), its tests (`core/tests/contact.rs`) and the station-only examples (`machining`, `lateral_shear`, `contactcmp`, `jaccheck`, `touchdown`, `settle`). Results quoted in decisions 0002, 0003, 0007 and 0009 were run on that code.
- `claude/funny-planck-msb690` and `claude/youthful-mayer-q9rsw9` were fully contained in `main`. `claude/confident-carson-fyu2wi` is an abandoned line: never merge it.
- `claude/bold-faraday-88cxv9` and `claude/functional-game`: the playable prototype (0013), built in another session as an iPhone browser game. It departs from main on purpose (an upright assist, coarse fidelity, early Newton acceptance); its `docs/functional-branch.md` lists each departure. Don't merge it into main. Its snow and ski lessons moved to main in [0014](decisions/0014-curved-terrain-and-airtime.md).
- `claude/flight-game` (the flight build, 0018's first pass), `claude/funny-hawking-405hoz` (0018 rider, work in progress), `claude/stoic-allen-7311eq` (0018's ski-first build and client; `gh-pages` still serves it under `/ski/`), `codex/single-ski-lab` (the game agent's single-ski lab on top of it, whose own `0019-single-ski.md` is not physics 0019), and `codex/first-descent` (contained in `codex/edge-replay`).

Live branches: `main` (physics), `claude/column-contact` (day-to-day physics work, pushed to `main` as well), `codex/edge-replay` (the game), `gh-pages` (web builds) and `archive`. The game is on `codex/edge-replay`, First Descent and then Larkspur GS, on `ab4189f`. The Windows machine is ahead of it on `codex/pc-launch`, which is not pushed. Each Claude session also gets a branch of its own. Delete it once its work is on `main`.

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
- **Determinism.** libm math only (enforced by clippy), terms summed in a fixed order: native and WebAssembly are bit-identical (`wasm/identity.sh 1000`: d07f809f657b715c, 2026-12-15), and results do not depend on the thread count (`bench/golden.sh threads`).
- **Ski.** Defined only by construction (outline, thickness, laminate, camber, mount, edge bevel and radius); a flexible rod that bends both ways and twists; Mössner's GS and carver skis for the benches.
- **Contact (0010).** The ski's underside as rings of section vertices ruled into triangles; the snow as sub-mm columns, each with its own plastic depth; force and Jacobian exact derivatives of the column work. Step sweep along the silhouette, over the snow between the step's start and end poses (0014); frozen per-element lists within a step. Crushing friction μ_c (Tada) and bristle friction (true static friction). On curved terrain the wetted region is bounded from the terrain's curvature (0014), so a ski in the air reads nothing.
- **Terrain.** A plane with sine waves, or a height field (`Terrain::Field`, a C² bicubic B-spline with a curvature bound, 0014).
- **Snow law (0002, 0006).** Crush front: elastic k_e to the onset σ_b, then σ_b plus hardening. Presets: Mössner linear snows by H_V (`soft_piste`, `groomed`, `hard_piste`, `glacier`; Stuben is `mossner(…, 0.67 N/mm³)`) and Federolf's soft, average and hard pistes (crush front). The reload is Theile's series element with a Kelvin strain per column (0022, on by default; the age rule of 0019 behind `series = false`). Per snow: `Snowpack::column_cell` (1/16 of the 1 MPa depth, 0.5–2 mm) and `Snowpack::step_limit` (1.25 ms·√(L/0.1 mm), at most 2 ms; L from the snow, edge radius and edge angle).
- **Crush-front momentum (0021, on by default).** The crushing part of each face carries ρ*·v_n² more, the momentum of the snow the front takes up (Brown 1980's jump relations; ρ* = ρ₀ρ₁/(ρ₁ − ρ₀), 1260 kg/m³ on prepared piste from Federolf's 450 → 700). Exact against the closed form on a plunger and an edged skid, independent of step and cell, Jacobian checked (`inertialab`, `coljac`). It lifts a skidding ski (planing) rather than braking it: at a fixed load a planar base's side over vertical force stays tan θ. Hockey stops run 1–2 % longer on Stuben, 7 % on fsoft. `INERTIA=0` turns it off in the benches.
- **New snow (0021).** `Snowpack::new_snow(ρ₀, depth)` (`new_snow_10`: 10 cm at 100 kg/m³ on a groomed base): confined compaction to Abele & Gow's envelope, CRREL's shallow-snow sinkage, in closed form (`column::Envelope`) over a linear base. Shallow snow only (no pressure bulb, no snow above the ski). A standing ski costs 19.9 ms per 2 ms step single-threaded (10× real time), 6.6 ms on four threads (3.3×); fsoft costs 4.2 ms. It was 75× before the closed form and the per-column crossing cache (0021, 2026-12-15).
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
  - Stiff legs on that kicker pitch the skier forward off the lip (0.84 rad/s). It lands 42° over and falls at 1.20 s, which is physics. The earlier spin and 10⁵ J came from the bench's roll hold, whose frame reverses past 90° of pitch. The bench now lets go of a skier tilted past 80°, and the run ends there. It cost 25× real time with 1755 retries, and now 7× with 4 (0017, "The stiff landing, examined", 2026-12-15).
  - A tuck-then-extend jump on the flat gives 0.40 s of air.
  - All 7 skier checks pass. The legs add no measurable cost per step.

## Cost
- **Budget (decided 2026-12-09):** the ski physics is openly the game's main CPU cost. Target machine: a ~$3k desktop, 16 cores, single-thread speed ≈ 1.7× this VM.
- **Now, two skis, no skier** (`POOLSTAT=1 PAIR=0.25 bench/perf.sh`, then `bench/tools/desktop_rt.py`), over 43 scenarios (0–45 m/s, 15–65°, eight snows, slopes, headings, waves, rollers, skids, holds), 2026-12-15, crush-front momentum on:
  - the desktop estimate is 0.65 of real time on average (model; 0.78 with the pool's simulated scheduling);
  - the worst is 1.75, the 45 m/s parallel skid on Stuben (1.44 at 30 m/s);
  - 5 scenarios are above real time: the fast skids, the 30 m/s wave landing, the 45 m/s ice carve and the 65° carve.
  - History: 0.57–0.67 mean and 2.44–2.93 worst on 2026-12-10, when the sweep had begun recording a skid's whole trail (0014; the second ski in a skid runs through the first's trail). Timings move a few per cent between runs and with the VM: compare within a run pair.
- **Crush-front momentum on** (0021, 2026-12-15, same suite and tool, off → on): summed ms/step +6 % (the contact evaluation +8 %, untouched phases +2 %), Newton iterations unchanged, model mean 0.77 → 0.80 of real time, worst 2.98 → 2.96, 12 → 10 scenarios above real time. (The off run reads above the 2026-12-10 numbers; the suite's scenarios and the VM's speed have moved since, so compare within a run pair.)
- **The sweep's candidate store** (0010, 2026-12-15): candidates in a dense band of rows instead of a hashed and sorted map, same results bit for bit. Summed ms/step 229.8 → 182.0, desktop mean 0.80 → 0.65 of real time, worst 2.96 → 1.75 (the 45 m/s skid), 5 scenarios above real time (fast skids, the wave landings, ice, the 65° carve).
- **A nonlinear column law** (0021, 2026-12-15; only `new_snow` has one): a column's crossing is solved once per recording and carries p_v(δ*) and its slope, and the frozen passes reuse it. A standing ski on new snow went 149 → 19.9 ms per step single-threaded, with the same roots. The piste presets are linear and untouched: golden identical, and the 43-scenario suite moved +4 % summed with every phase +2–8 %, the untouched ones (imprint, raise, factor) included, and iterations identical in 43 of 43, which is the VM's drift.
- **Theile's series element on** (0022, 2026-12-15, same suite and tool, run back to back): summed ms/step 203.5 → 211.8 (+4.1 %), Newton iterations +3.0 %, model mean 0.72 → 0.74 of real time, worst 2.43 → 2.20, 8 → 9 scenarios above it. The age-rule run read 0.72 mean against the 0.65 above: the VM, between sessions.
- **The sweep scan per column** (0010, 2026-12-15, after 0022; same results bit for bit): in every skid the whole base sweeps fresh snow each step (2.3–2.9·10⁵ columns), and the scan had become half the step. The per-column visit now inlines and candidates are copied less. Suite pair back to back: summed ms/step 227.1 → 204.9 (−9.8 %), iterations identical in 43 of 43, model mean 0.80 → 0.73 of real time, worst 2.57 → 2.04 (the 45 m/s skid), 13 → 10 above real time. The wave landings are untouched: there the terrain's sines per column dominate the scan (a per-column height cache is the next cut if they matter).
- What a step costs and where it goes: 0010 (the cost entries) and `POOLSTAT=1`.

## Open, ranked by what the game needs
1. **Live control is untested.** Every result is steady state: a fixed edge angle, settled. Untested: edge changes through flat (the 0–15° blend), linked turns, unweighting, landings. Spin-outs at low edge angles under push have been seen. The step limit depends on the edge angle, so at play it must follow the current angle (0013).
   - **Measured in [0019](decisions/0019-free-yaw-and-grip-cap.md)** with the snow alone turning the ski: a linked turn through flat (30° → −30° at 180°/s) engages the new edge and carves on Stuben and soft snow. A released or low-edged ski is nearly yaw-neutral (yaw moments ≈ 1 N·m; Coulomb damping μN·L²cos²β/(12v)), so it keeps the turn's yaw rate or spins out: physics, the skier is the stabiliser. The game's yaw couple must damp yaw; a few N·m holds a steady skid. Unweighting and landings remain untested.
2. **No balance yet (0017 stage 2).** The skier has legs, but the bench's roll spring still holds its edge from outside. Edge from angulation, lean from the body's place over the edges, the balance limit (7.21–7.22) and the controls' mapping (`docs/controls.md`) are next. The legs already absorb: the hockey-stop hop and the rigid landings are gone (0017). Stiff legs fall on the 0.4 m kicker, and the bench lets go there. The body has no contact with the snow (0017, 2026-12-15). **The snow now damps the vertical mode:** Theile's series element per column is built and **on by default** ([0022](decisions/0022-series-element-per-column.md), 2026-12-15), replacing 0019's age rule (`SERIES=0` in `perfsuite`, `coljac` and `skid` brings the age rule back). The element: exact over a step, yield indexed by plastic sinkage (so the memory keeps its meaning), loss tan δ 2.3 at 25 Hz, a fast crush up to p/K₂ stiffer (≤ 9.7 % in sinkage on the Mössner presets, set by the unsourced k_e = 10·H_V) and the creep after it. In the contact the catalogue does not tell it from the age rule (free 23/4, skier 7/0 under both). 7.23's arc opens further (R_path 72.9 → 77.7 m; the data about 100 m). The hard traverse hold's bounce damps (load cv 0.048 → 0.008 at 0.5 ms). The hard-snow skid's 18–20 Hz cycle of load pulses stays under both laws at h ≤ 1 ms, and the 30 m/s hard carve chatters more (cv 0.21 → 0.39). Both are the driven rig's: the cycle survives with every friction and the inertia off, and it is fed by the drive that holds speed and slip. Undriven, the element damps: the free hard hockey stop's cv 0.113 → 0.070, the skier's 20 m/s hard carve 0.157 → 0.064. Measured cleanly it costs +4.1 % summed (iterations +3.0 %). The reference tier moves a few per cent (carve40 27.5 → 28.3 m, the 45 m/s skid 0.417 / 0.634 → 0.411 / 0.623, the hold 1.58 → 1.71 mm), with the same convergence. As first framed: a stored Kelvin strain per column, decaying as e^(−age/τ) when unloaded and integrated exactly over a step when loaded, which would replace the age rule. Its parallel-dashpot shortcut was built and rejected (0020, 2026-12-13): it double-counts the aged reload above 1/τ and made the 35° free carve hold harder with speed and spin out (7.23 wants the arc to open). The per-column depth record built for it (a stamp and an f32 per column, order-independent max) was cheap and kept the threads identity; it was taken out with the damping, and is the storage pattern for the state. **Angulation holds** (0018, "The angulation hold, measured", 2026-12-11).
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
6. **Displaced snow: spray, sluff, the plow pile, deep snow** (0004, 0005, [0021](decisions/0021-crush-front-momentum.md)). The momentum of crushed snow is built (0021); it planes a ski up rather than braking it. What remains needs snow that leaves the column: the column model reads every crushed column as compacted in place, so spray (cut snow thrown out), the plow pile shoved ahead of a skid (A3, the soft-snow skid drag) and the sluff a turn releases all need a removal field beside δ_p and a sourced chip law (which share of the swept volume is cut away), then 0004's exchange laws (deposition, entrainment) and airborne parcels. Skid drag still does not depend on speed; no gate measures skid deceleration. Deep snow needs the pressure bulb (B4) and snow above the ski (A4) before powder float can be judged: in 10 cm of new snow the ski rides on the compacted layer at any speed (0021). No piste preset sinks like soft piste (S7, 0016); `new_snow` is the first loose snow.
7. **The sledge gate (0007)**, re-run on columns with the aged reload ([0019](decisions/0019-free-yaw-and-grip-cap.md), 2026-12-12; the bench now tilts gravity over flat snow): Δ 2.46 m (GS) and 10.56 m (CA) with μ_k 0.04, 13–15 % fast. With μ_k fitted to the light-barrier times (0.08 / 0.07): Δ 3.64 m / 6.51 m. Mössner's elastic model gives 2.32 / 10.47 m, their hypoplastic 0.85 / 0.70 m. **Parked 2026-12-13:** two independent photogrammetric estimates put the stance at 0.43 m and the whole-sledge centre of mass at 0.34 m, centred, which brackets the assumed geometry. At that geometry Δ barely moves and the sledge still tips late. The gate stays a detector and is not fitted further; 0019 lists the two diagnostics to run if it is reopened. GS carves about 12 % tighter than the track from the start, the same at every μ. Past the fall line the sledge tips: the unsourced stance and centre-of-mass height decide it. About 4 min per run at 1 ms.
8. **Landings and fast skids at fine cells** (0014 Open 2–6): a flat landing touches the whole base (10⁵ columns or more at sub-mm cells). Fast skids pay for their swept trail (2–2.7× since 0014; the candidate store halved it again, 2026-12-15, so the trail's geometry and its writes are what is left). The end pose can stray past the 2 mm sweep margin at a landing. Height-field lookups run per column.
9. **Smaller items:** lateral-force aliasing at section creases (0010 Open); the γ effect on steep faces (0003 d); μ_c's dependence on snow state; elastic-branch damping (Mellor tan δ); the crust coupled to the moving contact (0011); unsourced constants (μ_s, z_ref, rig constants, ski torsion and loss factors); the rig's energy total omits the bristle's stored energy; `World::solve_static` has no friction.

## The game: physics review (2026-12-15, `codex/edge-replay` at cfe0a07)
The pushed game branch leaves `core/`, `bench/` and `wasm/` byte-identical to `ab4189f`. (`b1a5238` rolled back 0019/0020, and `4b6e079` restored them, so nothing built in between ran on the current snow.) Its speed comes from play settings, not from faster physics. Departures from the physics defaults, for review:
- **Tolerance 1e-3** on both Newton tolerances (core default 1e-12), inherited from 0018's game defaults. It is fine for play. Its results are not evidence.
- **Snow:** `Snowpack::crush("Soft 1 cm", 1.5 kPa, 0.2 MPa/m)`, 50× softer in hardening than Federolf's soft piste. 0018 allowed a soft snow that sinks 1–5 cm. On a GS course at 62° edge it is far from race snow, and it is probably also what keeps the step and the cell cheap. It is the first thing to revisit for realism.
- **The step:** 1/750 s, switching to 1/1500 s at 43° of *requested* edge and back at 37°. This meets 0020's rule today: 0.745 ms allowed at 62°, and 1/750 s is legal to 46.4°. But the thresholds are fixed by hand on the request, not the actual edge, with about 3° of margin. Asked: use `Snowpack::step_limit` on the actual edge.
- **External roll couple** (PD 1200 N·m/rad, 24 N·m·s/rad, capped at 120 N·m) toward an edge-angle target. This departs from Principles 1 and 4, within 0018's skier-side change.
- **Hidden yaw rotor with unlimited travel.** It is internal and conserves momentum, but its feedback on slip straightens a flat ski in neutral, and no skier can counter-rotate without limit. It needs a travel limit.
- **Sideslip edge assist, on by default:** up to 5° of extra edge request from the measured slip. It is in the request path, so it is game side under AGENTS.md, but it is an assist and should be named as one.
- One ski is solved and two are drawn. Air drag uses the sledge's quadratic law on the suspended mass.
- Not reviewable: `codex/pc-launch` (base `b76f938`, the Rust bridge `descent/src/bridge.rs`) is only on the Windows machine.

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
| `inertialab` | the crush front's momentum on prescribed motions, off against on: plunger, edged skid, planing plate (0021) |
| `kelvinlab` | Theile's series element on one column (0022): fast-crush depth by rate and snow, loss tangent against frequency and step, creep after a held load |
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
