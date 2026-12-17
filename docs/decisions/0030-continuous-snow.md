# 0030: Continuous snow: a state by place and by time, set by sliders

**Status:** proposed 2026-12-17. The user chose the four sliders below as the first set (2026-12-17). **Stage A (state by place) built and measured 2026-12-17 on `claude/continuous-snow`, and merged into `main` the same day** (the user: merge it). On main: golden identical at 1 and many threads, native identity unchanged, clippy clean, tests pass. Stages B and C are not built.
- **Off unless a world sets state fields.** With none, every result is bit-identical: golden unchanged at 1 and many threads, and the native identity 88c73c2d810970c2 unchanged. The WASM half was not run (no node on that machine).
- Where a world sets them, they take over 0028 stage 2's palette and top depth (0028 has a Standing line).
- The values below are the laws' existing ones. Every new choice is marked as a judgment call or an open question.
- **Found in stage A,** for the user ("Stage A: what is left"):
  - the new-snow weight slider stops below 317 kg/m³, not 500;
  - a top thinning to nothing jumps (0028's two-layer law);
  - the band rule does not know the edge angle.

## Context
- **The user (2026-12-17):** the end goal is smooth, natural transitions between snow states set by sliders, not snow presets. Asked whether snow should vary across the map or over time, the user answered both.
- **What 0028 stage 2 does:** a class map over a palette of snowpacks, read at the nearest node, with a column grid per class.
  - Boundaries are sharp, and a track's memory stops at them. 0028 accepted that because the snow really changes at a real boundary. Inside a smooth gradient there is no such boundary, so the loss would be an artefact.
  - A palette cannot move over time.
- **What the laws already have.** Every preset in use is a point in one family:
  - **The base:** Mössner et al. 2013's one linear layer, p = H_V·δ, over their measured range H_V = 0.04–90 N/mm³, from soft spring snow to the late-summer glacier. Reload k_e = 10·H_V.
  - **The top:** new snow of density ρ₀ and depth D over that base, on Abele & Gow's envelope (0021), with its own μ_k of 0.06 (Wolfsperger et al. 2021) going over to the base's where the compacted top thins to a film (0028, two layers).
  - **Theile's series element and reload, the same everywhere** (0022; a world's snows share `series`).
  - **D already varies by place:** `Snow::top_depth` with `Snowpack::at_depth` (0028, two layers).
  - **Nearly smooth as the top vanishes:** at D → 0⁺ the law keeps the envelope's onset σ_b(ρ₀), about 0.1 kPa at 100 kg/m³, against 10–100 kPa under a ski. At D = 0 it is the base.

## Proposal
1. **A state, not a class.** Each place has a snow state: H_V of the base, ρ₀ and D of the top, and μ_k of each. Temperature, wetness and crusts come later. They need sources (0028 plan, item 1).
2. **By place:** each state variable is a smooth field over the map, a bicubic B-spline like the cover's depth (0028), sampled at each ski element's centre at the step's guess. As today, an element takes one law per step. An element is at most 9 cm long, so a gradient is followed at that scale.
3. **Over time:** sliders move the fields, or later the weather that sets them (stage C). The fields are read at each step's start. A law changes between steps, never within one, so every solve sees one law.
4. **Tracks keep their compaction** (judgment call). A column's memory is a depth: its plastic sinkage δ_p and Kelvin strain (0022). When the snow changes under it, the depth stays and the new law reads it. A track pressed into firm snow that softens stays a track.
5. **Grids by cell band, with memory handed over** (new mechanism).
   - The cell follows the law (`Snowpack::plan_cell`: the depth to 1 MPa over 16, 0.5–2 mm, powers of two apart). 0028's grid per class becomes a grid per band (0.5, 1, 2 mm).
   - Where an element's band changes, because it crosses a gradient or because a slider changed the snow under it, the element first carries the memory it reaches into its new band. Fine to coarse takes the mean of the fine columns in a coarse cell; coarse to fine copies (judgment call). Measure the mean against a single fine-grid run.
   - A track then runs on across a band edge.
6. **The step and the cost.**
   - The step is taken from the hardest law an element can reach within a step, as the bench now takes the shorter of two snows' limits.
   - A blend is nonlinear. The linear law's fast path is left only on bare piste, so fresh snow's cost is the normal case (HANDOFF Cost: the commit is creep).
   - An element whose state changed builds its own law: a 145-entry table, an exp and a ln each, a few µs. Cache it by exact state. Measure.

## Sliders: the first set (chosen by the user, 2026-12-17)
Each is a physical variable within a measured range.

| Slider | Variable | Range | Note |
|---|---|---|---|
| Firmness | H_V of the base, log scale | 0.04–90 N/mm³ (Mössner 2013) | spring slush to glacier ice |
| New snow | D, the top's depth | 0 to about 10 cm | shallow snow only: the columns have vertical walls, so depth beyond about a ski's width is outside the law (0021) |
| New snow weight | ρ₀, the top's density | about 50 to below 500 kg/m³ | the envelope needs ρ₀ < 500; check the low end against Abele & Gow |
| Glide | μ_k per layer | measured ranges (docs/constants.md) | temperature and wetness need sources (0028 left out) |

Weather sliders (snowfall, temperature, sun, wind, time) that drive these through a model are stage C: 0028's snow-cover model, built on top of this.

## Stages
- **A. State by place:** the fields, a law per element, grids by band with memory handed over.
  - Measure a piste-to-new-snow gradient over 20 m: forces as smooth as the gradient, a track continuous across a band edge, and the cost against 0028's palette.
- **B. State over time:** sliders moving the fields during a run.
  - Tracks persist. Snowfall over a track (below).
  - Measure a run while firmness and new snow are swept.
- **C. Weather to state:** 0028 stage 3, the snow-cover model.

## Open
- **Snowfall over a track.** A column holds one memory (0022). New snow on a track is an uncompacted top over a compacted base, and real tracks are felt through it. That needs a memory per layer. Until then, either the track is forgotten under new snow or kept at the surface. To decide.
- **The fine-to-coarse rule** (mean or max), measured. *Stage A: indistinguishable in every run; the mean is kept (judgment call).*
- **Deep snow** beyond the shallow-snow law.
- **Friction by temperature and wetness, and wet snow's mechanics,** which need sources.
- **The reload switch:** new snow's own constructor (`new_snow_on`) switches k_e between 3·10⁸ Pa/m and 10× the steepest slope. With the base's H_V varying, that switch must not become a jump; check it. *Stage A: it is a tenfold jump at 0.3 N/mm³, so a state's law does not use it (below).*

## Stage A: built (2026-12-17, `claude/continuous-snow`)
### What was built
- **State fields** (`core/src/snow/state.rs`, `StateFields`): five bicubic B-spline fields over the map, in the cover's form (0028).
  - Firmness, as log₁₀ of the base's H_V in N/mm³, within Mössner's 0.04–90.
  - The top's depth D (≥ 0) and density ρ₀ (0 < ρ₀ < 317 kg/m³, below).
  - μ_k of the base and of the top (0–1).
  - A field reads its control value exactly where it is flat (`HeightField::height_flat`), so a uniform state is exactly the preset it names.
  - `Snow::set_state` turns them on. Off by default.
- **The law of a state** (`state::law`): the base is `Snowpack::mossner(H_V)` with its μ_k. Where D > 0, a top at ρ₀ with its μ_k goes over it (`with_top`), built 10 cm deep and scaled to D (`at_depth`, 0028). Everything else is the world's snowpack's: μ_s, the bristle, μ_c, Theile's reload ratio and τ, the series element.
  - **The presets are points of the family, bit for bit:** a skier's run on `STATE=stuben` (0.67 N/mm³, bare) is bit-identical to one on Stuben, and on `STATE=new10` (10 cm at 100 kg/m³ over it) to one on 0028's `topstuben`.
- **A law per element per step.** Each ski element samples the fields at its centre at the step's guess and takes one law (`ColumnContact::elem_law`).
  - An element whose state is the same bits as last step's keeps its law.
  - One whose base or depth changed but not its top's density builds from last step's law and shares the top's inversion table (`Snowpack::with_top_on`, `ColumnLaw::with_layers`).
  - A law whose layers are all linear now keeps only the envelope in its table and sums its layers' sinkage on the fly. The sum is the same, so existing laws are bit-identical.
- **Grids by cell band.**
  - The world keeps grids at its cell × 1, 2 and 4 (0.5, 1 and 2 mm on level snow), up to 2 mm·cos α (`Snow::set_state`), instead of one per class. All share one clock (step counter and times ring), so stamps compare across grids.
  - An element's band is the coarsest one at or below its law's plan cell. The plan cell comes from a closed-form depth to 1 MPa (`Snowpack::depth_to`, `column_cell_closed`), which matches `column_cell`'s bisection to 10⁻¹⁵ at 0.012 µs instead of 24 µs (`Snow::band_of`).
  - The band an element uses in step n+1 is its law's band in step n, chosen at the commit. The grid lags the law by one step at a band edge. That lets the carry run in the imprint, the one phase where the snow is writable.
- **Memory carried across bands** (`Columns::carry`). Where an element's band changes, its imprint first carries the memory of its reach next step from the old band's grid into the new one. The reach is its new and committed vertices and their motion, grown by the sweep margin and the coarser cell. The memory is δ_p, the Kelvin strain and the stamps.
  - **Fine to coarse:** the mean of the q×q fine columns' δ_p (`Carry::Mean`, the default), or their deepest (`Carry::Max`). The stamp is the newest pressed column's (mean) or the deepest's (max). The strain is decayed to the step, then averaged or maxed, and kept if the coarse column's own decayed strain is larger.
  - **Coarse to fine:** a copy.
  - **Judgment calls:** the mean rule, and the rule for the stamp.
- **Lazily written patches** settle with the law at their tile's centre (64 columns: 3.2–12.8 cm). Judgment call: one law per element's scale.
- **The step** (`StateFields::step_limit_near`): the step limit of the hardest state within reach, which takes the greatest H_V, the least D and the greatest ρ₀ among the control values that reach there. The bench, with one step per run, takes the whole field's.
- **The ground under a cover** takes the state's densities and friction (`state::ground`).
- **Bench:** `perfsuite`'s `STATE=a[;b;at;len]` (a state, or a straight ramp between two along the run, on a 0.5 m field grid), plus `STATE_CARRY=max`, `STATE_BANDS=0` (one fine grid), `STATETRACE=1` and `T_RUN`. `bench/examples/statelaw.rs` times the laws and prints the two jumps.

### Checks
- **Off without fields:** golden identical at 1 and many threads, native identity 88c73c2d810970c2 unchanged. STEPTRACE digests are identical before and after for 0028's `new10`, `topstuben` with a ramped top, and `new10ice`. Clippy clean. `cargo test --release --workspace` passes.
- **Unit tests:** a law is a function of its state; fields read exactly where flat; the step limit bounds every reachable state's; new layers share the envelope's table; the band rule against bisection; a carry between bands.

### What a law costs (`statelaw`, one thread, nothing else timing)
| Operation | µs |
|---|---|
| Sample the five fields at a point | 0.080 |
| Build a law cold (new top density) | 2.74 |
| Build from a neighbour (new H_V or new D, same ρ₀) | 0.275 |
| Keep the law (same state) | 0.031 |
| The base alone | 0.093 |
| 0028's `at_depth` | 0.042 |
| The band rule (closed form) / by bisection | 0.012 / 24.0 |

Even a hundred elements' laws cost under 0.03 ms a step, against 4–15 ms for the step. In the POOLSTAT runs below, the begin phase, where the laws are built, adds 0.17 ms of task time per step out of 116.

### The two possible jumps (proposal Open, brief item 4)
- **The reload switch.** `new_snow_on` gives k_e = 3.0·10⁸ Pa/m at a base slope of 2.97·10⁸, and 3.03·10⁹ at 3.03·10⁸: a tenfold jump at H_V = 0.3 N/mm³, inside the firmness slider's range. A state's law does not use `new_snow_on`. It uses `with_top` over the base, whose reload is the base's 10·H_V, continuous in H_V. Below 0.3 N/mm³ that reloads at 10·H_V where `new_snow_on` would give 3·10⁸ (4·10⁸ against 3·10⁸ at 0.04 N/mm³). k_e = 10·H_V is unsourced either way (Open 5).
- **D → 0: a jump, from the two-layer law's form.**
  - A top's law, a state's as 0028's, puts the top's onset σ_b(ρ₀) on the whole column. Below it the column is elastic at k_e = 10·H_V, the base included, and the base yields only above it.
  - At D → 0⁺ the top's own crush vanishes but that onset stays. So the law is the base offset by 0.9·σ_b/H_V in sinkage (0.9 = 1 − H_V/k_e), and at D = 0 the offset goes at once. At a fixed small depth the pressure jumps by 0.9·σ_b:

    | ρ₀ (kg/m³) | 50 | 100 | 200 | 250 | 280 | 300 | 310 |
    |---|---|---|---|---|---|---|---|
    | σ_b (kPa) | 0.049 | 0.106 | 0.49 | 1.06 | 1.69 | 2.30 | 2.68 |
    | front momentum ρ* (kg/m³) | 59 | 146 | 541 | 1179 | 2381 | 5499 | 13455 |

  - **In sinkage it is small.** Under 10 kPa, Stuben sinks 14.93 µm bare and 14.78 µm under a vanishing top at 100 kg/m³, or 11.84 µm at 300. The softest base (0.04 N/mm³) sinks 250 µm bare, 247.6 µm at 100 and 198.3 µm at 300. So the jump is at most 52 µm.
  - **In a run it is felt at 300 kg/m³, and barely at 100.** The runs have a 2 cm top thinning over 5 m (3–8 m), with both layers at μ_k 0.04 so the friction's going over is not in them. The lowest 0.1 s mean load where the ramp ends:

    | Top | Ending at 0 (D1m, D2m) | Ending at 0.5 cm (D1e, D2e) |
    |---|---|---|
    | 300 kg/m³ | 0.972 W | 0.995 W |
    | 100 kg/m³ | 0.967 W | 0.976 W |

    - At 100 kg/m³ most of the dip is the ramp's end itself: the ski stops rising as the compaction under it stops thinning. Reaching zero adds 1 %.
    - At 300 kg/m³ the top compacts little, so the ramp's end costs nothing, and the 2.3 % is the jump. At a single step the load reaches 0.96 W. With the tops' own friction (D1, D2: μ_k 0.06 over 0.04) the dips are the same.
  - **Not changed in stage A.** The fix is in 0028's two-layer law: let the base yield below the top's onset, as two layers in series would. That changes every result with a top, so it goes through the reference tier. Open for the user.

### The density limit (new: a limit of the law)
- The top's law needs ρ₀ < ρ₁, where ρ₁ = max(317 kg/m³, ρ₀) is the density the skier's 3 kPa crushes it to (`Snowpack::new_snow_crushed`, Abele & Gow's envelope, 0021). Snow at 317 kg/m³ or denser is not crushed by a skier's base pressure, so there is no crush front.
- The front's momentum ρ* = ρ₀ρ₁/(ρ₁ − ρ₀) grows without bound toward 317 (the table above).
- So the new-snow weight slider stops below 317 kg/m³ (`state::density_max`, asserted), not at the ~500 the proposal gave.
- Beyond it the onset alone would be 10.7, 23.2 and 42.9 kPa at 400, 450 and 490 kg/m³: such a top is a firm layer, not new snow. Capped ("What is left").

### Measured: the skier on legs
`perfsuite` `SET=skier`: absorb mode, h = 2 ms, 4 s. The straight run is at 15° and 10 m/s; the carve is flat at 35° edge and 8 m/s. A ramp `a;b;at;len` runs from state a to state b along the run between `at` and `at + len` m, rounded by the B-spline over about 1 m at each end. cost.exe was not running at the start or end of any run, and one run ran at a time; times vary about 10 % run to run.

**Piste into new snow, straight, 15°:**

| Run | Snow | ms/step | v (m/s) | Run (m) | Peak load over 0.1 s | Notes |
|---|---|---|---|---|---|---|
| R1 | Stuben | 3.92 | 10 → 16.8 | 54.2 | 1.0 W | |
| R2 | state new10, uniform | 3.84 | 10 → 14.8 | 50.2 | 1.1 W | bit-identical to 0028's `topstuben` |
| R3 | 0028 palette, `topstuben` from 3 m | 4.07 | 10 → 14.9 | 50.7 | 1.9 W | 3.80 W at a step, 2 retries |
| R4 | state ramp Stuben → new10 over 3–23 m | 6.58 | 10 → 15.2 | 51.8 | 1.1 W | at most 1.07 W anywhere on the ramp; 124 band carries (0.92 M columns) |
| R7 | 0028 palette, new snow onto Stuben from 3 m | 4.37 | 10 → 16.5 | 52.9 | 2.1 W | 0.08 s of air, 13.5 W at a step |
| R8 | state ramp new10 → Stuben over 3–23 m | 6.49 | 10 → 16.2 | 52.1 | 1.1 W | 124 band carries (3.0 M columns) |

- **As smooth as the gradient.** Along R4's ramp the load stays within 1.07 W. The largest rise, 6 % for 0.1 s at the ramp's far end (23 m), is the sinking ski decelerating vertically where the ramp's rounded end stops its sinking. That works out to about +5.5 % from the sinkage rate and the rounding. R8 has no rise beyond 1.1 W. The palette's edge jolts at 1.9–2.1 W, and new snow onto piste throws the skier into 0.08 s of air.
- **The end speeds** agree with the uniform snows they end on, less the distance run on the ramp.

**A track across a band edge** (the first 1.6 s of R4, through the 0.5 → 1 mm edge at a 1.2–1.7 cm top and the 1 → 2 mm edge at 3.7–4.1 cm):

| Run | Grids | ms/step | Largest load difference from one fine grid |
|---|---|---|---|
| B1 | bands, mean carry | 10.75 | 0.0148 W at t 0.60–0.62 s, then ≤ 0.004 W |
| B2 | bands, max carry | 11.04 | 0.0147 W at t 0.60–0.62 s, then ≤ 0.004 W |
| B3 | one 0.5 mm grid (`STATE_BANDS=0`) | 30.67 | (reference) |

- The three runs are identical before the first carry (t 0.5 s).
- The largest difference is 1.5 % of the skier's weight, for a few steps, while the loaded elements under the boot change band (58 carries of 2 elements each, t 0.506–1.006 s). After the edges the runs agree within 0.4 %, and the end speeds within 10⁻⁴ m/s.
- The mean and max rules cannot be told apart here.
- One fine grid gives the same run at 3× the cost.

**A carve across the gradient** (flat, 35°, 8 m/s; the snow from 2 m on):

| Run | Snow | ms/step | v (m/s) | Turned | R_path | Peak load over 0.1 s (largest at a step) | Largest load off its 50 ms mean, 3–8 m | Retries |
|---|---|---|---|---|---|---|---|---|
| C1 | Stuben | 2.39 | 8 → 5.0 | 62° | 21.6 m | 1.4 W (1.46) | ±0.31 W | 2 |
| C2 | 0028 palette, `topstuben` from 2 m | 8.30 | 8 → 3.5 | 54° | 28.9 m | 2.0 W (2.28) | ±1.39 W at the edge | 7 |
| C3 | state ramp Stuben → new10 over 2–12 m, mean | 16.35 | 8 → 3.5 | 40° | 29.6 m | 1.4 W (1.53) | ±0.23 W | 19 |
| C4 | the same, max carry | 13.17 | 8 → 3.5 | 40° | 29.6 m | 1.4 W (1.52) | ±0.27 W | 13 |
| C5 | the same, one 0.5 mm grid (`STATE_BANDS=0`) | 25.65 | 8 → 3.6 | 39° | 30.4 m | 1.4 W (1.46) | ±0.18 W | 0 |

- **Smooth:** the carve's own chatter on Stuben is ±0.31 W about its 50 ms mean. Across the gradient the load stays within that, against a 1.4 W jolt at the palette's edge.
- **Mean against max in the carve:** the two runs part where the carries start (largest 0.29 W, mean 0.10 W over t 0.5–0.8 s), which is the carve's chatter put out of phase. They end 0.007 m/s and 0.014 m apart.
- **Against one fine grid (C5):**
  - The banded runs part from C5 where the carries start (t 0.34 s), at the chatter's scale. 50 ms mean loads differ by up to 0.10 W while the elements change band, and by 0.02 W after. Mean and max differ from each other by as much.
  - After the carries end (0.84 s) the speed difference grows steadily. The banded runs end 2.7 % slower (3.47 against 3.57 m/s, and 0.2 m shorter). They chatter more in the deep snow, ±0.04–0.07 W about the 50 ms mean against ±0.005–0.012, and retry 13–19 times against none.
  - **That is the cell, not the carry:** the 2 mm cell under an edged ski in 10 cm of new snow. 0028's palette uses the same cell there (C2: ±0.04–0.08 W, 7 retries). `plan_cell` picks the cell from the law's depth to 1 MPa alone, and edged carves need 0.5 mm (HANDOFF Cost, the flat ski). In the straight run the bands and one fine grid agree within 0.0007 W in 50 ms means.
  - Open: a band rule that knows the edge angle.
- C2 and C3 are different snows along the path (an edge at 2 m against 10 m of ramp), so their turn is not a check.

**Thinning to nothing:** the D1, D2, D1m, D2m, D1e and D2e runs above (D → 0).

### Cost against 0028's palette
- **For the same snow it is the same.** A uniform state builds the same law bit for bit, so it does the same work. 1 cm at 100 kg/m³ over Stuben runs at 31.6 ms/step as a state and at 34.4 as 0028's top (U1, U1p; runs vary about 10 %).
- **A gradient costs more than a palette edge, because it runs through thin tops.** A palette edge never has those.

  | Uniform top over Stuben | ms/step |
  |---|---|
  | none (R1) | 3.92 |
  | 10 cm at 100 kg/m³ (R2) | 3.84 |
  | 3 cm at 100 (U3) | 12.58 |
  | 2 cm at 300 (D3) | 12.81 |
  | 1 cm at 100 (U1) | 31.56 |
  | 1 cm at 100, 0028's own `topstuben` with `TOP=1` (U1p) | 34.35 |

  - The thin top is 0028's own cost ("Two layers": 2–4× bare ice in a glide, 17–19× in a carve). A thin top stiffens toward its base, so it puts the base's fine cell and a nonlinear, stiffening law under the whole ski.
  - A 20 m ramp spends a few metres there: R4 6.58 against R3 4.07 ms/step over 4 s, and B1 10.75 over the ramp's first 1.6 s.
- **Where the time goes** (POOLSTAT, same runs; POOLSTAT's instrumentation makes every number larger, so compare within these rows):

  | Run | Wall ms/step | Task sum | Commit tasks | Begin tasks | Imprint (serial, where the carries run) |
  |---|---|---|---|---|---|
  | P3: palette | 12.49 | 69.5 | 30.9 | 2.22 | 1.53 |
  | P4: ramp Stuben → new10 | 15.16 | 116.4 | 68.0 | 2.39 | 1.82 |
  | P8: ramp new10 → Stuben | 15.73 | 116.6 | 59.0 | 2.17 | 2.02 |

  - The extra is the commit, the nonlinear law's creep through the thin part (HANDOFF Cost: fresh snow's commit is creep).
  - The laws themselves cost nothing visible (begin).
  - The carries add 0.3–0.5 ms a step to the imprint, averaged over the run. They fall in about 250 steps.

### Stage A: what is left
- **Decided 2026-12-17.** Claude recommended both, and the user approved the merge without objecting to either:
  - **The new-snow weight slider stays capped below 317 kg/m³** (`state::density_max`). Dense, heavy snow comes from the firmness slider. A law of its own for denser tops (a firm layer: an onset of 10–43 kPa at 400–490 kg/m³ from the same envelope, with no crush front) waits for a source on how such a layer yields.
  - **The D → 0 jump is left for now:** at most 52 µm, a 2.3% load dip for 0.1 s. It is fixed when 0028's two-layer law is next changed (the base yielding below the top's onset), through the reference tier.
- **Merged into `main`** (2026-12-17, the user).
- **The band rule ignores the edge.** An edged carve in 10 cm of new snow runs on the 2 mm band, as on 0028's palette. That is 2.7 % slower than at 0.5 mm, with more chatter and retries (C5). A band rule that knows the edge angle would cost more where skis are edged.
- **Judgment calls to confirm:** the mean carry (indistinguishable from max in every run), the stamp rule, the per-tile law for lazily written patches, and tracks keeping their compaction (proposal 4: not yet exercised, since that needs fields moving over time, stage B).
- **Cost:** thin tops (1–3 cm) cost 3–8× a 10 cm top or bare piste: 0028's open cost, which gradients now visit. A cheaper commit for the nonlinear law (HANDOFF Cost: σ* stored at the raise, or warm starts) would help everywhere.
- **The step** is the hardest reachable state's; the game must pass its reach (speed × step plus the ski's half-length).
- **Not built:** the proposal's Open items: snowfall over a track, deep snow, friction by temperature and wetness. Stages B (sliders moving the fields during a run) and C (weather to state).
