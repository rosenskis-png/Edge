# 0014 — Curved terrain and airtime: lessons from the functional prototype

**Status:** built 2026-12-10. The snow and ski lessons of the playable prototype, taken onto main at main's fidelity.

## Where the lessons come from
Another session built the 0013 prototype as a browser game on the user's iPhone:
- branch `claude/bold-faraday-88cxv9`: the first build;
- branch `claude/functional-game`: the game.

Both start from main at 8e1e787. To reach real time in a phone browser, the game departs from main on purpose, and its `docs/functional-branch.md` lists each departure:
- an upright and heading torque on the trunk;
- 6 mm cells, 0.5 m elements, 4 ms steps and tolerance 10⁻³;
- Newton accepted early, under a solver-effort governor;
- frozen lists reused within 0.3 mm.

It ran a skier over a generated 2400 × 600 m mountain: pitches of 26–44°, rock bands, airs. That was the first time this physics met curved terrain and real airtime.

The user's direction (2026-12-10): take the **snow and ski** fixes, above all those for curved terrain and leaving the snow, at full accuracy. The skier, the rider and the client stay on that branch ("we will eventually have far better other systems"). The speed departures stay there too.

## What moved to main
1. **Height-field terrain** (`Terrain::Field`, `HeightField`, `core/src/snow/terrain.rs`), taken from the prototype with its tests:
   - control heights on a regular grid, read as a uniform bicubic B-spline: C², so the contact sees no force jumps from the terrain's shape;
   - beyond its span the surface continues flat from the edge;
   - the curvature bound is the largest second (and mixed) difference of the control heights over spacing², a valid bound because B-spline derivatives are convex combinations of those differences.
2. **Wet points on curved terrain** (`wet_points_into`, `core/src/ski/columns.rs`).
   - **Before:** every vertex counted as wet on a curved terrain. A ski in the air therefore read the region under its whole footprint every step. The prototype found this: after an air, "the snow prepared a far too large area for the landing".
   - **Now:** a point counts as wet where its depth plus κL²/6 is ≥ 0, with κ the terrain's curvature bound and L the longest plan edge of the element's faces, diagonals included.
   - **Why the bound holds:** a function whose second derivative is bounded by κ exceeds its linear interpolation on a triangle by at most κR²/2, R the radius of the smallest enclosing circle (Waldron 1998). For any triangle R ≤ L/√3. So a face whose vertices all lie higher than that has no point below the surface.
   - **Not taken:** the prototype's fixed 3 cm slack.
3. **The sweep reads the start pose too** (the column step sweep, same file). A step's swept candidates were kept within `SWEEP_MARGIN` (2 mm) of the hull of the wet points at the solver's guess, which is the end of the step. Now the hull also takes the wet points at the start pose. This is the largest finding (below). It is not a curved-terrain matter: it was hidden there by the old every-vertex rule, and on flat snow by benches that never leave the snow.
4. **Newton trust region** (`NewtonSettings::max_move` 5 cm, `max_turn` 0.3 rad, on by default; `StepStats::clipped`).
   - **What it does:** a Newton direction that would move any body farther within one trial is scaled down whole before the line search. Convergence is still tested on the full correction, so a converged step is unchanged.
   - **Why:** in the prototype, one line-search trial at a landing posed a ski absurdly and swept it across square metres of columns: over 1 GB in one step, which caused the out-of-memory kills.
   - **Effect on main:** it never engaged on main's benches. Golden was identical with it on, and the wave runs gave identical iterations and readings.
5. **Bench:** two roller scenarios in the perf suite (43 now, from 41). Each is a C² ridge across the launch heading, built as a height field, that the ski flies off and lands from:
   - 0.15 m high (crest curvature 0.14/m) at 15 m/s;
   - 0.40 m high (0.27/m) at 20 m/s.

   `STEPTRACE=1` prints the carriage state after every step, to find where two builds part.

## What the measurements show (2026-12-10, perf suite, 1 s per scenario, 4 threads)
**Finding the start-pose gap.** With the new wet-point rule alone, wave15 and the rollers changed results. On wave15 the change was already there after the 0.3 s settle onto the waves: the carriage 0.66 mm apart sideways. A wider sweep margin moved the new rule onto the old one:

| margin | difference from the old rule after the settle |
|---|---|
| 2 mm | 0.66 mm |
| 20 mm | 0.03 mm |
| 200 mm | same as at 20 mm |

On all 41 flat scenarios the 20 mm margin gave identical readings and iteration counts. So the margin is not the issue on flat snow. The difference is touchdown: those are the only runs where the ski meets the snow from the air. Adding the start pose's wet points reproduced the old rule **bit for bit** over the whole wave15 trace, and over wave5 and the flat skids. The old every-vertex rule had been covering the start's side.

**What the start side holds.** A step sweeps the snow between its start and end poses:
- In a carve that band stays close to the end pose's wet hull.
- In a skid the edge plows a band as wide as the step's sideways travel: 22 mm per step at 45 m/s and 30° slip, h 1 ms. Only a ~4 mm strip around each end pose was recorded. The trail between those strips was lost.
- The golden 45 m/s skid moves identically, but 78,315 of the 86,327 sampled track columns are now deeper, all of them, by up to 1.42 mm. The skid's own forces don't read its trail within the run. A second ski in a skid runs through it, and so does a ski crossing a track.

**Ice chatter falls** where a ski reads its own trail:

| scenario | load cv before | after | flag |
|---|---|---|---|
| carve 15 m/s, 35°, ice | 0.037 | 0.021 | cleared |
| carve 45 m/s, 35°, ice | 0.576 | 0.187 | cleared |

Iteration counts moved slightly on the 15° carve, the slope25 fall0 carve, the hard and ice skids and the ice hold. Their readings are unchanged to the printed digits. On the 41 old scenarios the behaviour flags went from 6 to 4. The two rollers add two, as stress cases: the carriage has no legs.

**Cost.**
- **Carves:** unchanged within the noise (±10 % run to run on this VM).
- **Fast skids pay for the trail they now leave:**

  | skid | RT before | RT after |
  |---|---|---|
  | 45 m/s, 30° slip | 1.88 | 5.07 |
  | 30 m/s, 30° slip | 1.91 | 3.65 |
  | 10 m/s, 45° slip | 1.19 | 1.98 |
  | 10 m/s, 80° slip | 1.02 | 2.27 |

- **Suite:** the summed RT of the 41 old scenarios went from 41.0 to 48.1.
- **Rollers:** RT 1.06 and 0.65. The worst 60 Hz frame is 9.85 at the 0.15 m landing.

**Golden.** `skid-45ms-slip-30-0.1s` changed (the trail), with 975 Newton iterations and every printed reading identical. The rig and carve digests did not change. Re-blessed in this commit. The reference tier: see Results below.

## Not taken, and why
- **Stale ring motion** (ignore a ring's motion over 0.5 m since its last commit, curved terrain only). On main every element commits every step (`ring_last` is set at each commit), so the motion is one step's travel. That is at most 9 cm at 45 m/s and 2 ms. The guard can't trigger.
- **Fidelity and solver shortcuts:** coarse cells, elements and steps; tolerance 10⁻³; Newton accepted early (`accept_after`); the effort governor; frozen lists reused within 0.3 mm (`set_freeze`). The prototype's own measurements of the alternatives also stay there: the velocity-guess switch was ~10 % worse off, and the looser line search was worse too.
- **The upright and heading assist:** it breaks README Principle 1.
- **The skier body, the rider, the play session and the web client:** these are systems the user will replace. The prototype's notes record what they taught:
  - a body line that followed the felt foot force fed the snow's chatter back into the lean;
  - with the leg targets in the trunk's frame and nothing holding the trunk's heading, the trunk's yaw drifted and the skier pitched over within 2–3 s.

## Open
1. **Vertical columns on slopes** (HANDOFF open item; the prototype's terrain is 26–44°). The snow's response should not depend on which way is down: gravity's stress in the snow, ρgh ≈ 300 Pa at 0.1 m, is three or more orders below a ski's. So the reference is columns along the surface normal. Against it, vertical columns weight a face's work as follows (quadratic ψ, ski in traverse edged θ into a slope α):

   | | work ratio | at α = 30°, θ = 45° |
   |---|---|---|
   | vertical columns as now | (1 + tan α tan θ)/cos α | 1.82 |
   | dividing the law by n_z (depth δ·n_z, weight 1/n_z) | 1 + tan α tan θ | 1.58 |
   | face parallel to the surface, or ski down the fall line, with that correction | 1 | 1 |
   | face parallel to the surface, vertical columns | 1/cos α | 1.15 |

   Only columns along the surface normal are invariant. That means rasterizing along the local normal, a change to the contact's core, and the most important accuracy item for real terrain. The benches tilt gravity on flat snow, which is exact. Supporting evidence: Federolf 2006 finds compaction following an inclined plate (provenance).
   - **Standing (2026-12-15):** taken up in [0024](0024-columns-on-steep-terrain.md): columns along the local normal, each element's contact in a frame rotated to it. Stage 0 measured the error on real slopes against tilted gravity.
   - **Standing (2026-12-16):** done for uniform slopes ([0024](0024-columns-on-steep-terrain.md) stages 1–2, on by default). Curved terrain still has vertical columns (0024 stage 3).
   - **Standing (2026-12-16, later):** curved terrain too ([0024](0024-columns-on-steep-terrain.md) stage 3): a frame per element, from the normal under its centre.
2. **The end pose straying past the margin at landings.** In the roller150 landing step (v_z −1.86 m/s) the end pose differs from the old every-vertex rule's by up to 5·10⁻⁷ m; with a 20 mm margin, by 4·10⁻⁸. From there the flight's chaos grows the difference. The end pose strays more than `SWEEP_MARGIN` from the guess, though within the stray limit, which is 4 contact widths, ~6 mm on Stuben. Either the margin should cover the stray limit, or the limit should be no wider than the margin. Each costs: a 20 mm margin doubles the skid cost.
3. **Trail cost in fast skids** (above): the swept candidates' work grows with the step's sideways travel.
4. **Landings at fine cells.** A flat landing touches the whole base: ≈ 0.12 m², 1300–3000 columns at the prototype's 6 mm cells. At main's sub-mm cells that is 10⁵ or more. The desktop budget's worst frames are landings and fast skids.
5. **Terrain lookups on a height field.** Each column reads z₀ through a 4 × 4 bicubic evaluation. In the prototype that was 19 % of the cost at 6 mm cells; at sub-mm cells it is per column. Candidates:
   - a per-tile cache of z₀;
   - a local curvature bound instead of the field's global one, which is also used as a culling margin.
6. **Newton at landings.** In the prototype, landing steps took 8–17 iterations with 10–36 line evaluations. It reported "retries of essentially converged steps crawling against a small kink in the ski beam term". Not reproduced on main yet: roller150 takes 5.05 iterations per step and one retry. The `stall` example is the tool.

## Results
**Reference tier, 2026-12-10** (`bench/reference.sh`, 19 runs, no failures). Everything matches its recorded value or moves by at most 0.5 %. Identity is unchanged: 8a726eca6f0d4f83 at 1000 steps, native = wasm.

| run | recorded | now |
|---|---|---|
| carve ladders (cell 0.5 / 0.25 / 0.125 mm; h 2 / 1 / 0.5 ms; "all" sweep) | — | identical |
| 45 m/s skid ladder | drag 0.391, side +0.588 | drag 0.391, side +0.587–0.588 |
| carve40 | 26.7 m | 26.7 m |
| carve40, "all" sweep | 26.8 m | 26.7 m |
| speed8 | 22.7 m | 22.7 m |
| speed14 | 37.1–37.2 m | 37.3 m |
| hold170 at 0.3 s | 1.070 mm | 1.081 mm |
| hold170 at 1.5 / 3 s | 1.195 mm | 1.199 / 1.200 mm |
| Tada machining, 15 / 30 / 45 / 60°, F_c/N | 0.408 / 0.711 / 1.068 / 1.776 | 0.407 / 0.713 / 1.070 / 1.778 |
| rig skid, h 1 / 0.5 / 0.25 ms | 9.53 / 9.62 / 9.58 m/s² | 9.55 / 9.62 / 9.58 m/s² |

The runs that moved read snow their own sweep just wrote: a hold that micro-slides, machining, a sliding rig, a near-skidding carve.

**Checks.** Golden re-blessed: only the skid digest changed. Tests pass. Clippy is clean.

**Desktop estimate** (`POOLSTAT=1 PAIR=0.25`, two skis, 43 scenarios, `bench/tools/desktop_rt.py`):

| | before (41 scenarios, 2026-12-09) | now |
|---|---|---|
| mean, of real time | 0.59–0.60 | 0.57 (model) / 0.67 (sim) |
| worst | 1.14–1.19 | 2.44 / 2.93: the 45 m/s skid on Stuben; 1.77 / 2.11 at 30 m/s |
| scenarios above real time | 5–6 | 4 / 7 |

The worst cases are now fast parallel skids, whose sweep records the whole trail and whose second ski runs through the first's.
