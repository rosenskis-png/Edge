# Handoff: state at 2026-12-08

Read first:
- `docs/references.md` lists every source, what we take from it and where.
- `docs/provenance.md` gives the status of each mechanism: measured, physics or assumption.
- `docs/constants.md` lists the values.
- Decision 0003 (results b–d) covers the contact work; 0009 is the memory (δ_p stored on shared grid edges, continuous by construction). 0007 is the sledge gate, 0008 the carving gates on the cornering bench.
- **Decision 0010 is the contact** (branch `claude/column-contact`, accepted 2026-12-08): an Eulerian column contact, the default in the rig, the cornering bench and the identity digest. It replaces stations, edge memory and bridges. Read it before the station sections below, which describe the contact it replaced (`CONTACT=stations` still selects it).
- Branch `claude/confident-carson-fyu2wi` is abandoned: never merge it.

## Column contact (0010), state at 2026-12-08
- **What it is.** The ski surface is rings of section vertices every 10 mm, ruled into triangles. The snow is a grid of 0.25 mm columns, each holding its own plastic depth δ_p, stored in 64×64 tiles that are forgotten once farther than the binding-to-ski-end reach from the hull of the skis' outlines (this step and the last). Work Π = c²Σψ(δ, δ_p); force and Jacobian are its exact derivatives.
- **Sweep and memory.** Only lines along the ski on the silhouette against the motion sweep (`SWEEP_EDGES`, default `sil-lines`; `all` is the reference). Candidates are scanned only where the faces lie below the surface; a swept strip reaching beyond is kept on the snow as patches and written into columns only when a ski is about to stand on it (bit-identical to writing them all).
- **Cost** (35°, one ski, 4 threads, `TOL=1e-4`): 2.4 ms per 2 ms step at 0.5 mm cells in the 8 m/s carve, 11 ms in the 40 m/s skid bench (was 21.7; the developed skid single-threaded 153 → ~31). The station contact takes 60.6. Breakdowns in 0010.
- **Design speed 45 m/s** (fastest verified World Cup downhill peak, 44.97 m/s).
- **Verified:** Jacobian (`coljac`); cell convergence at 35° (R_path 24.2 m at 0.5 / 0.25 / 0.125 mm); machining (`colmachining`, table in 0010); Howe at 35–55°.
- **Open, in order:**
  1. Howe: with a push the edge can hold (`DEMAND=k`, k = 0.5) every angle 15–55° carves (ω/(v/R_e) 0.96–1.00). The edge line bends 8–20 % tighter than Howe at 8 m/s, not at 40 m/s (0010 Open; measured tracks to decide, later).
  2. Lateral-force aliasing at section creases: per-face pieces for columns that straddle a crease (the crease filter was withdrawn).
     Edge radius checked (2026-12-08): R_path 23.2 / 24.2 / 34.8 m at 0.015 / 0.05 / 0.2 mm, identical at 0.5 and 0.25 mm cells. That is edge sharpness in the model, not sampling; whether its size is right is open (no data yet). Ring spacing 10 / 20 / 40 mm all give 24.2 m.
  3. R_path moves ~2 % per halving of h at 35–45°.
  3b. Speed: the 5 cm sweep cap is gone; 40 m/s converges in h and in cell (0.5 / 0.25 mm: slip within 0.5°, R_path within 4 % over 0.6 s). Fresh snow in closed form was measured and not built: machining reloads its own trail (4 % of its pressure is fresh), so only a fast skid's force would get cheaper (0010 Results). The skid bench accelerates (40 → 78 m/s in 1 s): a fixed-speed skid bench is wanted.
  3c. Steady skid bench (`DRIVE=path SLIP=β`, 0010 Results): converged in h and cell, forces speed-independent (10–45 m/s), across the ski 0.68–0.73·N. Its cost at small slip was the memory writing overlapping swept patches: now 15.9 ms per 2 ms step at −10°, 45 m/s (was 91), bit-identical. A fast skid costs 16–19 ms per 2 ms step on 2 threads (carve 2.4–2.7 on 4): the frame-budget question for fast skids is open (0010 Open).
  4. 0008 gates on columns (2026-12-08, 0008): speed limit and carve → skid emerge as on stations, saturating at 0.535 g = 0.76·tan θ (stations 0.83); static hold holds with no creep. Crushing friction against Tada (0010): μ_c adds +0.13 to +0.15 at every angle; the steep-angle shortfall is the frictionless machining deficit.
- **Benches:** `cornering gs` (columns by default; env CELL mm, RING mm, LOCK, PITCH_FREE, TOL, DEMAND k, EDGE_R mm, SWEEP_EDGES; DRIVE=path holds the speed along the path, SLIP deg then holds the slip: a steady skid), `colmachining`, `coljac`, `contactcmp` (env SLIP, KICK).
- **Tests:** `cargo test --release` passes; clippy is clean (2026-12-08).
- **Validation tiers** (`docs/validation.md`): after every change `bench/golden.sh` (bit-identical digests of four short runs, ~20 s); after a physics change `bench/reference.sh` (convergence ladders and gates, ~10 min, background), then `bench/golden.sh bless`.

## Built and verified
- **Core.**
  - Deterministic Rust (libm math, enforced by clippy) with forward-mode AD Jacobians.
  - Flexible-rod ski.
  - BDF2 with converged Newton and a line search on the incremental potential (0001).
  - When the Newton direction is not a descent direction, Levenberg–Marquardt regularization (J + λ|diag J|, λ = 10⁻³…10⁴) before the ‖G‖ fallback. Convergence is judged on the unregularized correction.
  - `World::step_retry(depth)` halves a failed step down to h/2^depth. `retry_log` records why a step failed (Newton trace, largest jumps).
  - Call `reset_history()` after a teleport or kick.
  - **Floating origin (0012).** `World::shift_origin` moves every kept position by whole column tiles; `World::recentre = Some(r)` does it after any step that ends farther than r out, and `World::origin` gives first-frame coordinates (`origin + x`). Off by default; the game should set it (32 m). Without it, 2 km out costs 40 % more Newton iterations and doubles an ice hold's drift. `bench/tests/origin.rs` checks that moving the origin every step leaves a carve within 2·10⁻¹² m.
- **Snow column law (0002, 0006 P6).**
  - L5 crush front: elastic k_e up to σ_b, then σ_b + h·(δ − δ_e).
  - Federolf piste states (soft/average/hard), with k_e = `KE_SURFACE` 10¹⁰ Pa/m (Theile, near-surface). The Mössner presets are kept for tests.
  - Plastic memory (0009): δ_p at 2 mm nodes plus its kinks along each grid edge; each cell rebuilds its interior from its four edges, so the field is continuous by construction. An imprint is an exact max on nodes and edges. Straight grooves narrower than a cell are exact; crossing kink lines inside one cell are a continuous guess.
  - Contact force is the exact gradient of the column work; the Jacobian is consistent.
- **Step sweep (0003 c).** Incremental plastic update within a step: bridges plus a crush-work flux, ramped over `SWEEP_RAMP`. A straight cut is exact at any step.
  - It is the one discontinuity left in the contact: bridges switch with the swept hull's topology, and the flux loads the friction. Under friction a few steps per run fail and are retried in half steps (sledge: `RETRY_DEPTH` 5). `SWEEP=0` gives no retries.
- **Friction.**
  - Station bristle (μ_s, μ_k = 0.04).
  - Crushing friction μ_c = 0.15 (0003 d, Tada 2014):
    - acts on the vertical load of crushing contact;
    - gated to faces rising ahead of the motion (full from 15°);
    - opposes the station's across-ski travel.
- **Machining gate** (`machining 700 crush <deg>`, `STEPS=60`). F_c/N − tan Ψ with μ_k + μ_c:
  - average piste: +0.19–0.20 at 15–60°;
  - hard piste: +0.16–0.17 at 15–45°, +0.04 at 60° (springback);
  - Tada measures +0.19 ± 0.03.
- **Skid rig** (`skid [v] [deg]`, env SWEEP, H, MU_CRUSH, TRACE). At 20°, 13.9–14.8 m/s² over h = 1…0.125 ms.
- **Flowing layer (0004).** See below.

## Next, in order
1. **Sledge gate (0007): the path holds; friction and the unknown sledge geometry now decide it.**
   - Before: hard-snow skis yawed at about half their carving rate (GS path ~45 m on a 23 m edge arc; CA Δ = 14.9 m).
   - Cause: sections were extruded and slid along the centreline, where a sidecut ski's outline runs along the edge line. Fixed with `outline` in contact.rs.
   - With the fix:
     - GS stays within 1.4 m of the measured track for 43 m (Δ 7.7 m), and CA within 3.3 m for 26 m (Δ 12.6 m).
     - Both then tip over outward at 1.5× the measured speed.
     - Our μ_k 0.04 plus contact dissipation is short of their lumped μ 0.08–0.12, and stance and centre-of-mass height are assumed.
   - In progress: runs with their μ as a diagnostic.
   - Wall shear (0006 P6.5) stays open on its own merits.
2. **Bridge switches (0003 c):** the step sweep's representation of the swept floor changes when its hull's topology does, and that is now the only source of Newton retries (see Flags). Make the bridge and no-bridge forms agree at a hull degeneracy. Then re-run the 0008 gates: the memory change moved the cornering bench (R_path 28.3 → 27.6 m, ω/(v/R_e) 0.97 → 0.89 since the first pass).
3. **Open contact items (0003 d, b):**
   - steep faces at small attack angle cut 27–39 % lighter in Tada's data (the model is invariant);
   - hard snow at 60° is short of tan Ψ: Theile's rate-dependent reload, which needs the virgin curve indexed by plastic sinkage;
   - μ_c's snow-state dependence;
   - the 0–15° blend.
4. **State variables:** post-crush hardening source, density and sintering memory; `Snowpack` built from a local layer state (0006).
5. **Elastic-branch damping** (Mellor tan δ; one Zener state per column).
6. **Remaining Milestone 1 gates** (0008 has the first pass of the carving gates: Howe in band, speed limit and carve → skid emerge, at 0.83·tan θ on hard snow):
   - static hold on a slope: holds at 22° and 30° equivalents with no creep (0008), on the bench rather than a true slope;
   - groove riding (indirect so far);
   - carve → skid at other edge angles and on soft snow, and by edge angle at fixed speed;
   - time-step and resolution halving: the carve is within 3–4 % (0008); still to do for skid and static;
   - breakable crust: the crust is a plate on the column law (0011, `crustlab`). It is validated against Hetényi and Hertz, and it holds then cracks at 250–2500 N/m line load across sourced ranges, after which it loses its support. **Passes on the bench with the real ski** (2026-12-09, `crustlab ski`): the GS ski on the crust, solved with it, holds 72–1013 N on the boot across the lab's crusts at 35–65 % of the bare snow's sinkage, then cracks over 0.2–1.1 m of its length and drops to the bare snow's sinkage. Over Federolf soft the drop is under 1 mm; over powder it would be centimetres (0011 Open 2). Not yet coupled to the moving ski contact (0011 Open 1);
   - native/WASM identity: passes on the rig, bit-identical, on the column contact (the default; `wasm/identity.sh 1000`, 868f0a05dc794ecc at Newton tolerance 10⁻⁶, 2026-12-08) and on stations (`wasm/identity.sh 1000 stations`), independent of EDGE_THREADS;
   - dev viewer: `clients/dev` (build with `clients/dev/build.sh`) runs the 0008 cornering bench in the browser on the WASM core, the same build the identity gate checks. It draws the turn from above, cutting depth and load along the ski, and groove sections at tail, waist and shovel (the tail rides in the groove the shovel cut). It runs about 8× slower than real time on a desktop browser; on a phone it is slower again, not yet measured. Published privately as the artifact "Edge carve bench" (2026-12-09); not yet run on a phone. The rig, skid and crust are not in it yet.

## Snow-on-snow: priority is the near field (decision 0005), sluff and spray second (0004)
- **Frame: [0006](decisions/0006-one-snow.md), one snow.**
  - No snow types in code: a local snow state, the same laws everywhere, types emerge as regimes.
  - Mössner 2013 full text: H_V and S_f are independent, and neither is set by density. The state needs at least compaction resistance and bond strength, plus density, temperature, water and damage.
  - Next code step: build `Snowpack` from a layer state (presets become test states).
- **0005 (priority).** What displaced snow does beneath and around the ski: compaction, shear-off, inertia, the plow pile, extrusion, snow above the ski, crust. Every force is inside the coupled solve.
  - Order (0003 is done): build a ski-less snow lab bench, then add the inertia of displaced snow (the biggest felt gap in soft snow and powder), then the plow pile, deep snow, crust.
- **0004 (secondary, bar: physically driven and convincing).**
  - **Built:**
    - `core/src/snow/flow.rs`: depth-averaged flowing layer, staggered grid, Coulomb projection with the yield decided per cell, mass then momentum, counted outflow;
    - tests: `core/tests/flow.rs`;
    - bench: `cargo run --release -p edge-bench --example sluff_chute [dambreak|rest|regimes]`.
  - **Verified:** exact Coulomb acceleration, exact static rest without creep, dam break converging to the exact solution, mass to rounding.
  - **Finding:** constant μ has no steady-uniform chute regime. Rheology waits for the Rognon et al. chute data.

## Flags and known limitations
- **Unsourced constants** (docs/constants.md):
  - k_e = 10·H_V on the old Mössner presets only. The Federolf states use the sourced `KE_SURFACE`.
  - μ_s, z_ref.
  - All rig constants.
  - Ski torsion modulus and loss factors.
- **Performance:** one ski on fresh snow is ~13× slower than real time at h = 0.5 ms (6.5 ms/step).
  - **Perf suite (2026-12-09 b).** `bench/perf.sh` runs 41 scenarios (0–45 m/s, edge 15–65°, eight snows, slopes and headings to the fall line, waves, skids, holds) and prints per scenario the real-time factor (wall/simulated, mean and worst 60 Hz frame), Newton iterations, retries and behaviour readings with flags. Frozen column lists and the rounded law (0010) took the mean RT from 3.56 to 2.32 on 4 threads (this host), Newton from ≈ 4.8 to ≈ 2.3 iterations, behaviour unchanged. The Newton stall below was face switches at creases, not the law's kinks; it is solved.
  - **Serial phases (2026-12-09 c).** The imprint (raises, forget, settle) ran serially and cost a third of the step on 4 threads. Raises are now filtered (no-ops dropped) and applied in parallel by atomic max, settle and the next-step regions run in parallel, forget uses a cheap exact test, and the pool claims longest first and skips needless wakes (0010). 45 m/s carve 3.66 → 2.66 ms per step, 15 m/s carve 2.33 → 2.09, 45° skid 4.39 → 4.14; bit-identical. `POOLSTAT=1 bench/examples/perfsuite …` prints phase times and the serial/pool split.
  - **Residual jumps and stalled Newton (2026-12-09 d).** Two jumps were left in the column force. The recording and frozen passes took crease-band columns at different depths. The swept reload ignored a column's memory where it was deeper than the sweep's. Both are fixed: retries in the suite 108 → 31, and the 45 m/s ice carve RT 6.30 → 3.51. A Newton that stalls (its step below tolerance, 3 times in a row) now fails at once instead of at the 40th iteration, with the same results. On ice the 15 m/s carve's R_path rose ≈ 0.7 m (less grip: the old reload overstated pressure). The load cv rose on two fast carves, from the launch transient, which the old retries had damped (0010).
  - **Allocation and serial work (2026-12-09 f).** A depth clip on each raster row, per-thread scratch buffers (the allocator's locks took 17 % of 4-thread samples), and serial imprint/commit work moved into the pool. Desktop estimate, two skis: 7 of 41 scenarios above real time (was 13), worst 1.42 (was 1.8); one ski worst 0.71. Results unchanged bit for bit (0010).
  - **Two skis, one swept-column law (2026-12-09 g).** `PAIR=0.25 bench/examples/perfsuite` runs both skis on one carriage. A parallel skid costs ≈ 2.8× one ski: the trailing ski crosses the leading ski's track, so settle must write ≈ 10⁵ columns a step. The patch inverse is now closed form, forget/settle run once per step for all skis, and more serial work runs in the pool (45 m/s two-ski skid 6.5 → 5.7 ms per step). A swept column now has one law with the memory max(m, F(b)) instead of two branches that jumped at b = δ: retries 40 → 14 over the suite, two-ski ice carve 41 → 9. Desktop estimate, two skis: 6 of 41 above real time, worst 1.34 (45 m/s skid). Found on the way: the carriage's vertical mode on hard snow (≈ 25 Hz) has no physical damping, and the 2 ms step damps it. Skid load readings therefore depend on h; physical damping (skier's legs, snow's delayed recovery) is open (0010).
  - **A cell per snow (2026-12-09 h).** The column cell now follows the snow: `Snowpack::column_cell` gives a sixteenth of the depth at which the virgin curve reaches 1 MPa, held to 0.5–2 mm. That is 2 mm for Federolf soft, 1 mm for Federolf average and 0.5 mm otherwise; `perfsuite` uses it unless `CELL` is set. Deep, soft contact resolves as well at 1–2 mm. On stiff snow a coarser cell costs Newton iterations, and ice is not converged even at 0.5 mm (R_path +8 %, open). Two-ski Federolf-soft skid 12.7 → 5.9 ms per step; desktop estimate, two skis: 5 of 41 above real time, mean 0.64 (0010).
  - **Gated chord, tolerance 10⁻⁷ (2026-12-09 h).** Chord iterations had been rejected because they skipped re-recording the frozen lists. They now run only when every element's last pass was within `FREEZE_MOVE` of its recording (`ForceSystem::chord_ok`), so a chord iterate sees what a full iteration would. The 10⁻⁶ bench tolerance was not converged on ice (15 m/s carve R_path 25.8 against 25.0 m). The column benches now run 10⁻⁷ with gated chord: 5 % cheaper over the suite than before and converged on ice. Two-ski ice carve 5.02 → 4.40 ms per step, retries 9 → 3. Reference tier as recorded (0010).
  - **Commit per element (2026-12-09 i).** The vertex copy, the outline and the regions ahead now run inside each element's commit task (bit-identical). Two-ski 45 m/s skid: serial commit 0.14 → 0.05 ms per step, desktop estimate 1.22 → 1.18 (0010).
  - **Simulated desktop estimate; stages across skis (2026-12-09 i).** `POOLSTAT` now records each pool job's makespan on 16 threads from its own task times. It shows per-ski jobs waiting on their busiest element: by it, 8 of 41 two-ski scenarios are above real time (worst wave15 1.64, 45 m/s skid 1.58), not 5. The world now runs both skis' begin and commit tasks in one job (`ForceSystem::stage_tasks`, `system::run_stage`). Bit-identical; 16-thread pool time of the 45 m/s skid 1.4 → 1.31 ms (0010).
  - **Cell by snow, measured; two Newton ideas withdrawn (2026-12-09 k).** Cells 0.25–2.8 mm across nine snows (`perfsuite` `HV`/`SNOW`, `colmachining` `HV`). Rig readings (carves, skids, holds) move ≤ 1 % from 0.35 to 1.0 mm on every snow. Sideways cutting with no travel along the edge does not: F_c/N needs the cut depth to span ≈ 5 cells, so 0.5 mm is already 10–15 % low on Stuben and 40–75 % low at H_V 6. Stiffer snow needs finer cells there, not coarser. The rule stays; 0.7 mm on Stuben (two-ski skids and waves 25–40 % cheaper, sideways cutting a further 10–20 % low) is the measured fallback. The 65° carve on stiff snow washes out at every cell down to 0.125 mm: the undamped vertical mode, not resolution. Folding the line-search trial into the Jacobian (ice retries 3 → 12) and exact crease-band derivatives (neutral) are withdrawn (0010).
  - **Serial kernels; pool; coarsenings measured (2026-12-09 l).** Kept, bit-identical: the f64 residual in place, a block LU with stored block indices and six-lane maxima (factor serial −25 % on ice v45), and per-call-site pool claim plans. Withdrawn: chunked claims (prediction fails on jobs whose indices change meaning; wave15 +9 %), split contact elements (shorter critical path, but more iterations; suite mean 0.64 → 0.70), and an AVX2 build (no gain). A 1–3 m/s lower top speed saves nothing measurable. 20 mm rings: suite mean −12 % (skid v45 1.38 → 1.15) with matching skids and soft carves and 3 s ice/hard statistics within the spread of 7.5–15 mm; a measured fallback, not adopted (0010).
  - **Retries cut (2026-12-09 m).** Retries set the worst frames. Two causes fixed. (1) A carving edge's swept ribbon is vertical in plan, and `swept_depth` divided by its n_z as that changed sign: one column's swept depth flipped between 10⁻⁴ and −2850 m. Now the tangent correction fades out as the ribbon turns vertical (`RIBBON_EPS`), exact to 0.5 % elsewhere. (2) Line-search trials far from the frozen lists' pose (a 9 mm Newton step in fresh snow) missed columns and cycled. An f64 evaluation past `FREEZE_MARGIN` now records anew. Two-ski suite: retries 22 → 1, worst frames summed −24 %, mean RT 2.25 → 2.16. Readings and the reference tier unchanged; golden re-recorded. Desktop estimate (interleaved, best of 3): 45 m/s ice carve 1.06 → 0.98, wave15 1.45 → 1.31; above 1 now only the 30/45 m/s parallel skids (1.24, 1.29) and the two wave stress cases (0010).
  - **Trial records, Jacobian reuses (2026-12-09 m).** Any column pass past `FREEZE_MOVE` now records anew, so a line-search trial's pass serves the Jacobian at the same pose: one pass per full iteration instead of two. This is the fold withdrawn in (k); it works once the swept-depth jump is gone. Chord gating is now implicit (`chord_ok` removed). Desktop estimate (interleaved): 45 m/s skid 1.34 → 1.19, wave15 1.26 → 1.14; suite retries 1 → 0, mean RT −4 %. Readings within their spread; reference unchanged (0010). FREEZE_MOVE itself was swept 0.5–30 µm. At 20 µm and above the 15 m/s ice carve breaks (R_path 35 m, then −50° slip). Below 10 µm ice readings scatter with no trend (R_path 24.3–26.2 m, hold drift 1.7–8.0 mm), the known path dependence. It stays at 10 µm. Standing after (m), two skis, one full-suite run: 4 of 41 scenarios above real time on the desktop estimate, 45 m/s skid 1.17, 30 m/s skid 1.11, wave5 30 m/s 1.08, wave15 1.07; 45 m/s ice carve 0.93; mean 0.54. At the start of (m): 6 above, worst 1.42, mean 0.64.
  - **Toward real time (2026-12-09).** The carve bench at the game's settings (0.5 mm cells, h = 2 ms, 8 m/s, 35°) runs 7.2 / 4.6 / 2.6 ms per step on 1 / 2 / 4 threads; real time is 2.0. Term evaluation now runs on a persistent worker pool (`core/src/pool.rs`) that claims terms one at a time. Spawning threads per evaluation, as before, gave 4.0 ms on 4 threads. Results are bit-identical at any thread count (golden).
  - **Where a step goes** (one thread, 0.5 mm cells, 8 m/s, 2026-12-09): 4.0 Newton iterations per step; each runs one column pass per element (31 elements) for the line search's residual and one dual-number Jacobian. That is 5 column passes per element per step and ≈ 10⁵ column visits. The line-search residuals take ≈ 40 %, the Jacobians ≈ 33 %, the sweep scan 5 %. On four threads the workers idle ≈ 25 % (serial phases and the longest element). Pose products with constants skip the dual work of the constant (bit-identical, −4 %).
  - **Newton stalls on the column law's kinks.** After the first iteration the residual sits at 10⁻⁴–5·10⁻⁵ for 1–4 iterations, then drops to 10⁻⁷ in one: the law is piecewise linear (onset at δ_p, the reload/virgin crossing, face switches at creases), so iterates churn through column branch changes until the set settles. Removing crush friction, the step sweep or all friction does not change it. Rounding the onset over 1 µm cuts the mean from 4.75 to 3.67 iterations (a model change, not adopted). Chord iterations (one Jacobian per step) keep the iteration count but their error estimate is optimistic: the 40 m/s carve gives R 27.1 m at 10⁻⁶ against 26.7 m converged; at 10⁻⁷ it gives 26.7 m and saves ≈ 10 %. Not adopted.
  - **No cheaper fidelity level found.** 1 mm cells with 20 mm rings: carve (35°, 45°), the carve→skid onset at 14 m/s and the 45 m/s skid forces agree within 1 % at half the cost, but machining at 60° comes out 22 % low (0.769 against 0.986 tan Ψ) and the static hold's drift 25 % small. 20 mm rings alone save 7 % and move the hold drift 21 %. The defaults stay.
  - **High speed.** At 40 m/s, h = 1 ms costs 11.5 ms per step on one thread. h = 2 ms costs the same per simulated second (6.5 iterations, retries) and is biased (0010). The `all` sweep costs 17–55× more. Real time at 40–45 m/s needs ≈ 1 ms per step.
  - Sledge (two skis, 1–3·10⁴ facets, h = 1 ms), GS, first 100 run steps: 1386 ms/step on 2026-12-08 before these changes; 366 ms/step on one thread now, 244 on two. Settle: 254 → 46 s.
  - Edge memory (0009): GS settle 44 s on two threads, 3·10⁴ kinks; GS without the sweep 173 ms/step on one thread (other jobs running). On the cornering bench the memory (stamp, cell rebuilds, lookups) is ~45 % of the time, with ~22 pieces per cell that has kinks, mostly fans where near-parallel kink lines did not pair. Better pairing is the next speedup.
  - Results are bit-identical on the cornering bench and the sledge settle: plan cache per pose, imprint bucketing, envelope walk, hashed tiles, tan(slope) kept, δ_p looked up once per breakpoint window, parallel terms.
  - The strip-end fix (0007, 2026-12-08 b) is the one change to results.
  - Terms (contact stations, rods, joints) are evaluated on `EDGE_THREADS` threads (default: all cores, at most 16) and summed in a fixed order, so results do not depend on the thread count. Set `EDGE_THREADS=1` per job when running several jobs at once.
  - Profile before the edge memory: breakpoints ~35 %, plane lookups ~20 %, add_facet ~9 % (sample grid), terms 6 %. Serial at commit: the imprint (stations share cells, so it stays in order).
  - Next if needed: an exact pre-filter for the envelope walk's crossing search; split the imprint into a parallel geometry phase and an ordered apply; loosening the Newton tolerance (≈15 % fewer iterations) would be a decision-0001 change, not an optimization.
- **Solver retries at the step sweep's bridge switches.**
  - Newton stalls on some steps (descent probe ≪ 0 at ε = 10⁻⁸; the jump report points at a contact station), and the half-step retry rescues them (sledge `RETRY_DEPTH` 5).
  - The memory cause is gone: halos (CA settle Δ 2.3·10⁴ N) were replaced by the edge memory (0009), and the CA settle passes.
  - Located 2026-12-08 with a plan diff at the failing iterate (a debug hook, not committed). With the station's plan held fixed, its force changes by 10⁻⁹ N over the probe; replanned, by 3–9 N. In every case the sweep's bridge set changed: a swept-hull edge coplanar with a face appears or vanishes at finite width (moving bridges, and the old-only "fixed" bridges of 40f6ea3).
  - The swept floor itself is continuous there; its representation is not. Under a bridge a face rests on δ_p = plastic_after(δ) moving with the vertex, plus the crush flux at the vertex; without it, on memory with the column law's crush work. The pressure is the same; ψ_p·G and the flux are not. A µm mismatch against k_e = 10¹⁰ Pa/m is newtons.
  - GS sledge, first 400 run steps (μ_k 0.107, one thread): no retries with `SWEEP=0`. With the sweep, 66 retried steps (64 without the fixed bridges, so they are not the cause). The halo memory, same window: 20 retried, but 10.4 Newton iterations per step against 7.7 now and 2.6× the wall time per step.
  - Why it jumps (analysis, 2026-12-08): the step's potential is continuous across the switch (at the degeneracy the bridge plane is the face's own plastic floor F* = plastic_after(δ), and ψ(δ, F*) + W_D = ψ(δ, δ_p,old)), but the force is not its gradient there. The face force takes ∇ of the bridge plane as if it were fixed in the world while the plane moves with the vertex, so at the degeneracy the bridge still pushes sideways by ≈ p_v·∇F*, and the flux at the vertex vanishes with it.
  - Fix direction (a decision, 0003 c): a variational strip. Per column Π = D(δ_p,old → F) + E(δ, F) with F = max(F*, bridge floor); since ∂Π/∂F = 0 at F = F* (plastic consistency), Π is C¹ across the switch whatever the hull does. It brings back the strip-depth terms 0003 c dropped to keep a straight cut at exactly tan Ψ, so that check must be redone with them.
- **Skid rig** (2026-12-08): its settle failure (step 64) bisected to the fixed bridges of 40f6ea3, now removed (they also changed no GS retry count). The old 0.15 s settle kicked a rig still ringing (F_z 2.7× weight), so the bench measured a transient; the default is now 0.6 s. Settled, the halo and edge memories agree (11.16 vs 11.27 m/s² at 1 ms); the halo memory gives 11.16 / 11.52 / 12.68 m/s² at h = 1 / 0.5 / 0.25 ms, an impact transient not converged in h (pre-existing).
- **Carving gates re-run (2026-12-08, edge memory, T = 2 s):**
  - Speed limit table: matches 0008 to within 0.4 m.
  - Static hold: no creep (1.138 mm at −170 N, 2.018 mm at −250 N).
  - Halving: 27.2 / 27.0 / 27.0 m (h 2 / 1 ms, cell 1 mm).
  - Howe: 25° 30.2 m, 35° 26.6 m (in band). 15° 40.0 m (wide).
  - 45° and 55° diverge in yaw after ~1 s (slip to −30° and −60°) at 2 mm cells; at 1 mm cells 45° holds (slip −0.53°, R 21 m). Not the kink cap (16 and 32 also diverge), not the fixed bridges. Not yet known whether the halo memory also diverged after 0008's averaging window.
- **Large worlds:** the Newton tolerance floor is 64 ulps of position per step, so it grows with distance from the origin (10⁻⁹ m/s at 1 km). Positions must be kept local (origin rebasing or per-region frames) before the terrain milestone.
- **Energy accounting:** the rig's energy total omits the friction bristle's stored energy, so with friction it can rise by ~10⁻⁵ J in a step. Frictionless it never rises.
- **`World::solve_static` has no friction** (the bristle advances with the step's velocity). Static checks run dynamically.
- **Deep snow and powder** need sourced pressure–sinkage data and snow above the ski's top surface.

## Diagnostics
- `stall` (env SNOW, NOFRIC, STEPS): finds the worst Newton step and prints its trace. The trace includes a finite-difference slope probe: ≈1 at both scales means the Jacobian is consistent; ≈1 only at the small scale means a kink nearby; at neither means the Jacobian is wrong.
- `settle` (env SNOW, NOFRIC, DUR; arg h): drop the rig, report force, sinkage, energy rise, wall time.
- `lateral_shear` (args e_mm, edge_deg): Mössner's shear test across memory cell sizes.
- `touchdown`, `rigcheck`, `jaccheck`: earlier rig and Jacobian checks.
- `sledge_turn` env NTRACE=k prints the Newton iterates of every k-th step; NEWTON_TRACE and RETRY_LOG trace failed and retried steps.
