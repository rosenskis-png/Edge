# Behaviour catalogue: what a ski should do, and how the model is checked

The specification of expected behaviour, and where the model is checked against it. Two documents supplied by the user on 2026-12-10 define it. Their full texts are not in the repository (`references.md` says where they are):

- **the catalogue**, *Ski–snow interaction: a systematic catalogue of expected ski behavior*. It has 265 numbered entries: single-ski primitives (ch. 3), slope and low speed (4), pairs (5–6), turn phases (7), speed thresholds (8), snow surfaces (9), terrain (10), air (11) and failures (12). Every entry cites mechanisms M1–M19 and behaviour classes B1–B27. Appendix D gives the relations and the measured field values;
- **the terrain and snow document**, *Big-mountain terrain and snow: types, sliders and how they change*. It describes snow by ten sliders S1–S10 and defines 35 snow types as slider profiles. It also gives 38 terrain features and 15 processes that change snow. Its Appendix A maps each slider onto the catalogue's mechanisms.

Decision [0016](decisions/0016-behaviour-catalogue.md) records why the catalogue is used this way and what the first run found.

## How it is run
- `SET=free target/release/examples/perfsuite` runs the free-running scenarios. Each scenario carries the catalogue entries it tests (`Sc::cat`) and a reading (`Check`). It prints `catalogue <entry>: PASS|FAIL expected: …; measured: …` per scenario, then the **set checks**, which compare scenarios with each other. A filter runs some of them, for example `perfsuite "free carve flat"`.
- `bench/viewer.sh` records them along with the driven suite. The replay viewer tags each scenario with its entries: green passes, red fails, grey is judged by eye. It shows the expectation and the measurement, and lists the set checks at the top.
- **Rules.** Each band is fixed before the run: it comes from the catalogue's relation and its field values (Appendix D.2). Where no value exists, I set the band, and this file says so. A failing check stays red until the physics behind it changes. A check is a detector and is never a target to tune toward (README Principles; 0015 Readings).

## Checked (first run 2026-12-10, commit of 0016)
GS ski (Mössner), 43 kg per ski, Stuben snow unless named. R_sc = 33.0 m is the ski's sidecut radius, through the tail's widest point, the waist and the tip's widest point. The field range of μ is 0.023–0.139 (catalogue D.2).

| Entry | Expected | Scenario | Band | Measured | |
|---|---|---|---|---|---|
| 3.01 | flat ski down the fall line accelerates at g(sin α − μ cos α), less air drag | free straight, 15°, 10 m/s | μ in field range | a 2.16 m/s², μ 0.040 | pass |
| 3.38 | tail first: the same physics, tip and tail swapped | free tail-first, slip 175° | μ in range; set: within 15 % of tip first | μ 0.041; slip stays 177° | pass |
| 4.12, 4.14 | launched up the fall line: slows, stops, slides back tail first and runs straight | free uphill stall, 15°, 10 m/s | stop at 2.59–3.63 s (the μ range), then μ in range | stops at 3.36 s, back at 2.16 m/s² (μ 0.040), straight | pass |
| 4.15 | glides out on the flat at μg (from 5 m/s, about 25 m at μ 0.05) | free glide-out, 5 m/s | μ from distance and from time in range, within 15 % of each other; set: within 15 % of 3.01 | 31.4 m in 12.1 s: μ 0.041 and 0.042 | pass |
| 3.11, 3.12 | a clean carve, β ≈ 0, R ≈ R_sc cos θ; tighter with more edge | free carve on the flat, 8 m/s, θ 20/35/50° | R within 20 % of R_sc cos θ, slip ≤ 2° (band mine) | 25.0/22.3/19.7 m against 31.0/27.1/21.2; slip ≤ 0.1° | pass, with a bias (below) |
| 3.36 | hockey stop: rapid deceleration behind a fan of snow; the edge angle sets the rate | held across, 15 m/s, θ 15/30/45° | stops; set: rate rises with θ | 0.41/0.66/0.96 g | pass |
| 3.36 | the same on Federolf's soft piste | held across, θ 30°, fsoft | stops | 0.77 g | pass |
| 9.03 | ice: the edge barely penetrates, skids are long and fast | held across, θ 30°, ice | set: under half of hardpack's rate (band mine) | 0.58 g against 0.72 g (0.81×), the GS ski's 50 µm edge | **fail** |
| 10.05 | over a crest the ski leaves the snow when v² > g·r·cos α | 15 cm ridge (r 6.9 m at the crest), 6 and 11 m/s | flies exactly when launched above 8.4 m/s | 6 m/s stays on; 11 m/s flies 0.60 s | pass |
| 10.06 | in a compression the load spikes | 1 m deep, 16 m wide dip (r 10.7 m), 7 m/s | peak 0.1 s load within 25 % of W(1 + v²/(g·r)) at the floor's speed | 1.58 W against 1.66 W | pass |
| 4.03 | across the fall line, uphill edge set: holds | 30°, θ 35° Stuben; θ 40° hard (driven suite, no side force) | drift < 5 mm in the run | holds | pass |
| 4.04 | sideslip: the edge angle sets the slip, flat is a free slip | 30°, θ 20° hard | drift > 20 mm | slips | pass |
| S7 | standing, the ski sinks as the snow type does | free stand, every preset | the S7 band of the type each preset stands for (table below) | 0.01–3.8 mm | 5 pass, **3 fail** |

**Carve radius bias.** The ski carves on its own edge line: R_path equals the edge line's radius within 0.3 m, with no slip. That edge line lies 7–19 % inside R_sc cos θ, and the gap is largest at low edge. The edge sinks deeper under the boot than at the tip and tail, which bends the line past the sidecut. Pulling the radius in from 31 to 25 m at 20° takes about 9 mm more depth under the boot (estimate). The catalogue's relation is the geometric ideal of a fully pressed ski on a rigid surface. The gap should close on harder snow. That is untested.

## The skier on legs (0017, stage 1)
`SET=skier` runs ten scenarios with a skier on legs, two skis 0.25 m apart, absorbing unless named. The bench still holds the edge; balance is stage 2. All checks passed at the first run (2026-12-10). With air drag on the skier (0023, 2026-12-15), 6 pass and 1 fails: 3.11, at the band's edge. `DRAG=0` runs without drag. The values below are with drag.

| Entry | Scenario | Measured | |
|---|---|---|---|
| 3.01 | straight, 15°, 10 m/s | μ 0.040, as the carriage, with the air drag's 0.49 m/s² added back (10 → 16.8 m/s in 4 s; 18.6 without drag) | pass |
| S7 | standing, Stuben | 0.09 mm | pass |
| 3.11 | carve on the flat, 35°, 8 m/s | R_path 21.3 m against 27.1 (± 20 %, so 21.7–32.5); the edged ski's line is 21.2 m. Without drag it reads 22.6 m and passes: the slower skier follows the ski's line more closely (0023) | fail |
| 3.36 | held hockey stop, 30°, 15 m/s | stops in 2.13 s, 0.72 g with the air's share; load peaks at 1.2 W (the carriage hops) | pass |
| 10.05 | 1.5 m crest at 6 and 11 m/s | stays on; off the snow 0.16 s (the legs extend to follow the snow) | pass ×2 |
| 10.06 | 1 m dip at 7 m/s | 1.62 W against 1.66 | pass |
| 11.13 (set) | 0.4 m kicker at 20 m/s: absorbing against stiff legs and the rigid carriage | absorbing leaves lower and flies shorter (0.69 s against 0.70 and 2.08 s; the body rises 0.76 m against 0.93 m stiff) | set check |
| 11.19 | the same kicker, by eye | absorbing lands pitched 3° forward at 4.3 W; stiff legs land pitched 31° forward at 4.6 W and fall at 1.25 s (0017, "The stiff landing, examined"; 0023 for the change with drag) | by eye |
| 11.02 | jump on the flat at 10 m/s: tuck, then extend | 0.40 s in the air, from the legs' power alone | by eye |

## Snow presets against the snow types (S7)
Each preset was mapped to a snow type by its name and origin, before the run. S7 is the type's sinkage under nominal load.

| Preset | Origin | Type | S7 | Sinks standing | |
|---|---|---|---|---|---|
| `fsoft` | Federolf's soft Davos piste | E3 packed powder | 1–3 cm | 3.84 mm | fail |
| `soft` | Mössner H_V 0.2 N/mm³ | E3 packed powder | 1–3 cm | 0.32 mm | fail |
| `groomed` | H_V 1.0 | E5 corduroy | 0.2–1 cm | 0.06 mm | fail |
| `favg`, `stuben`, `fhard` | Federolf average and hard pistes; Mössner's Stuben | E4 hardpack, chalk | under 1 cm | 0.03–0.10 mm | pass |
| `hard` | H_V 10 | E6 boilerplate | 0 | 0.04 mm | pass |
| `ice` | glacier | F2 glacier ice | 0 | 0.01 mm | pass |

**Reading.** All eight presets are prepared pistes, by sinkage E4 to F2. Only `fsoft` reaches into E5. The names "soft" mean soft *among pistes*: Mössner's H_V and Federolf's plates measured edge and plate penetration on race-prepared snow. Under a flat base at 3 kPa, a volume law p = H_V·δ sinks micrometres. The doc's softer families are not represented: new snow (A), wind-affected (B1–B2), sun-softened (C3–C5) and settled (E1–E3, E5). They need a snow law for loose snow (HANDOFF open 6), not a smaller H_V.

## Watched by eye (no band yet)
| Entry | Scenario | What to watch |
|---|---|---|
| 3.02 | free straight, launched 5° off its path | a flat ski is near-neutral and wanders; here the slip drifts from 5° to 3° in 4 s |
| 7.21, 7.23 | free carve θ 35° down a 20° slope from 10 m/s | lateral force grows with v² until the platform gives; the arc opens to R_path ≈ 100 m by 18 m/s at about 1° slip. The carriage holds its edge by the drive, so this is the snow's limit, not the skier's balance limit (8.x) |
| 11.19 | free over a 40 cm ridge at 20 m/s | a flat landing: the full vertical velocity is absorbed. With no legs the peak is many times a skier's (0015) |
| — | yaw-free hockey stop; skid at 45°; carve traverse; pair | the ski weathervanes to its path; a skid swings toward its heading and slows (3.34); it carves uphill to a stop and slides back; a pair runs a single ski's line |

The driven suite's airs (`wave5 carve v30`, `roller150 carve v15`, `roller400 carve v20`) crash after landing. The drive keeps pushing the carriage inward at about 1.5 g in the air and keeps holding its speed afterwards, so the carriage lands crabbed and spins (0015 Open 2). Judge airs on the free runs.

## Not testable yet, by what is missing
| Missing | Entries it blocks |
|---|---|
| **The skier's balance and active pressure** (legs exist: 0017, stage 1) | 7.x turn phases (initiation, transition, unweighting), 7.22 and 8.x (the balance limit v² = g·R·tan φ), 10.05's back seat, jump turns (7.27), pivots (7.32), Appendix B's named moves; chapter 12's failures as falls |
| **Air drag** (built for the skier, 0023; not for the rigid carriage) | Terminal speed in a tuck or upright follows from the inputs (CdA 0.23–0.66 m², D.2), so it is no independent check. 3.01 on the skier now adds the drag back |
| **Displaced snow**: flotation, plowing, spray, sluff | 9.12–9.20 (M6, M7), 3.38's tail digging into soft snow, 4.14's plow, the spray of 3.36, the terrain document's chapter 8 (sluff) |
| **Snow state beyond hardness** | friction with temperature and water (M1, S3–S4; 9.10, 9.19–9.21), suction (M16, 9.30), static friction at a crawl (4.16, 4.17), grain (S5) |
| **Ice grip** | 9.03–9.05: see the failing check above. The grip cap falls with hardness (0.79 on groomed to 0.51 on ice at 45°, HANDOFF), but μ_c, the crushing friction, does not depend on the snow state (`constants.md`), so a skid on ice brakes at 0.81× hardpack. **The edge decides it (2026-12-15):** on ice the held stop at 30° brakes at 0.71 / 0.58 / 0.34 g with a 5 / 50 / 200 µm edge radius (stopping in 2.15 / 2.64 / 4.47 s), and is converged in the cell (2.62 s at 0.25 mm, 2.64 s at 0.5 mm). The edge's contact on ice is about as wide as its corner, so a round corner turns the force toward vertical: a dull edge skids long on ice, and a sharp one holds nearly as on hardpack. That is the racers' reason to sharpen. The check's "long and fast" fits a dull edge; how sharp the catalogue's ski is, it does not say |
| **Surface relief and variability** | S8 to S9: sastrugi, moguls, crud and chatter (9.22–9.25, 10.14–10.17; M10, M17). The waves and height field give the terrain's geometry. Relief at the corduroy scale is separate from it (0025): set corduroy barely touches a long ski, and frozen corduroy crossed at speed makes the rigid carriage bounce at 37 Hz, which legs absorb. No check reads chatter yet. Crud and chunks need loose snow |
| **Snow that varies over the terrain** | the terrain document's chapters 9–12 (processes, aspect, daily cycle, weather) need a spatial snow state (HANDOFF open 3) |
| **Pairs beyond a fixed stance** | chapters 5–6 (wedge, V, crossing; M19) |
| **Big-mountain terrain** | the terrain document's features F.01–F.38 at their 30–60° pitches need columns along the surface normal (HANDOFF open 4) |

## How the sliders map onto the model today
| Slider | In the model |
|---|---|
| S1 density | not a parameter: the column law has no density (0006) |
| S2 hardness | the column law: H_V (Mössner), or σ_b and h (Federolf). It sets edge bite (M3) and the platform (M4) |
| S3 water, S4 temperature, S5 grain | none: μ_k = 0.04 throughout |
| S6 cohesion | crust only: the plate (0011) |
| S7 supportability | emerges from S2 under the load (table above); bottomless or breakable only through the crust plate |
| S8 roughness | geometry: the terrain's waves and height field (metres), and relief in the pack's own snow (0025: corduroy, grooves, ridges; millimetres to centimetres). No loose snow |
| S9 variability, S10 depth | none: one snow per world, no ground beneath |
