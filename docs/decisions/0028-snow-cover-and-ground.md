# 0028: The snow cover over the ground, and snow by location

**Status:** stages 1 (the ground under the snow) and 2 (snow by location) built and measured 2026-12-16; two layers (a top of varying depth over a base, with the friction going over to the base's) built and measured 2026-12-17; merged into `main` 2026-12-16 (the user: build the game integration on 0028). It departs from validated physics: the judgment calls stay marked. Off unless a world has a cover, a snow map or a snow with a top: with none of them, every result is bit-identical (golden unchanged, native/WASM identity 88c73c2d810970c2 unchanged). The judgment calls are marked as such.

**Standing (2026-12-17, [0030](0030-continuous-snow.md) stage A, on `claude/continuous-snow`, not merged):** a world that sets snow state fields (`Snow::set_state`) uses them instead of stage 2's palette and the top depth. Each element takes a law from the state at its centre. The grids are by cell band (0.5, 1 and 2 mm) instead of by class, and an element that changes band carries its memory across. Every palette snow used for piste and new snow is a point of the state family, bit for bit. The palette and top depth stay for worlds that set no fields. A world sets one or the other (asserted).

## Context
- **The user's question (2026-12-16),** after seeing the game's procedural prototype (a granite massif, 23 runs, cliffs, forest, ~1,100 m of vertical): what the snow, terrain and physics need before a game like it can be built on them. Three things were named:
  - the snow must work with a terrain mesh or grid;
  - snow on top of a rock must be treated properly;
  - the snow types must form for reasons, so that the generator knows why and where each kind of snow forms.
- **The user's go-ahead:** "Try to keep it based in reality as much as possible, but we are starting to cross into territory where we will need to make judgment calls, but based off of what seems realistic." On its own branch.
- **What the model had:**
  - one `Snowpack` per world (HANDOFF Open 3);
  - snow that is deep everywhere: the column law ends in an infinite layer (`column.rs` asserts it), so nothing lies under the snow;
  - rocks only as rigid obstacles beside the snow (0027): a rock under a thin cover is reached once the ski has crushed the cover, but the columns treat the cover as deep until then.

## Decision: the architecture
- **The terrain stays the snow's surface.** Frames, cells, curvature and relief (0024, 0025) all come from it, as before. A world that has a ground and a snow depth composes the terrain as their sum along the normal and gives the depth separately. The renderer draws that same surface (one surface function shared by physics and renderer; the game's linear landscape against our C² spline is the game's to reconcile).
- **The cover** (`edge_core::snow::cover::Cover`, `Snow::cover`): the snow's thickness D(x, y) along the surface normal, a bicubic B-spline of non-negative control values (so D ≥ 0 everywhere). The ground is implied: the surface less D along the normal. No overhangs: a ground that overhangs is an obstacle (0027).
- **Rocks:** a rock a height grid can hold is part of the ground, under its cover (stage 1). A rock that stands out of the snow, or is too steep or too small for the grid, stays an obstacle (0027).
- **Snow by location** (stage 2): a palette of snowpacks and a class per cell of the cover.
- **The snow-cover model** (stage 3, later): the generator supplies the ground, forest, pistes and a weather scenario. The physics returns the snow's state and its surface.

## Stage 1: the ground under the snow (built)
**The column law is unchanged.** It still models the snow as deep. What the cover adds is where the ground stops the ski.

- **Where the ski meets the ground** (`Cover::stop`). Under a ski the crush front runs down from the surface, crushing snow of density ρ₀ to ρ₁ (0021). It reaches the ground when the ski has sunk D·(1 − ρ₀/ρ₁). Below that, the crushed layer (D·ρ₀/ρ₁ thick) lies on rock, and compacting it further needs stresses far above a ski's: Abele & Gow's envelope rises e-fold per 65 kg/m³ (0021). So the ground acts as rigid at that depth.
  - **Judgment call:** the stop is rigid at the crush front's density. In fact the crushed layer goes on compacting along the envelope as the stress rises, so the real stop is a little deeper and stiff rather than rigid.
- **The contact.** `ObstacleContact` (0027) holds the ski at the stop with its rigid law: penalty stiffness, Hunt–Crossley damping, Coulomb friction. The ski's sampling is the one 0027 uses (base, edges, sides). Its signed distance is first order: the gap to the surface along its normal, less the stop depth. Its normal is the gradient of (surface − stop depth), normalized. On a plane under a linear depth this is exact (checked: `obstacle::tests::ground_distance`).
- **Friction** (judgment call): μ_snow + (μ_rock − μ_snow)·exp(−t·ln 2 / t_f).
  - t is the crushed layer left between base and ground, and t_f = 2 mm (`GROUND_FILM`).
  - So bare ground (no snow left) gives the 0027 rock friction for that surface pair, and 2 mm of crushed snow halves the step toward the snow's friction. A few millimetres keep the base off the rock.
  - No measurement was found. It is the simplest blend that is right at both ends.
- **Who touches the ground:** the skis only. The skier's body and boots have no snow contact (0017), so they have no ground either.
- **Densities:** the pack's ρ₀ and ρ₁, or the piste's 450 → 700 kg/m³ (0021) for a snowpack whose inertia is off.
- **Cost:** a ground test per ski element per step (the distance at the element's centre against its reach). Only elements within reach evaluate the ground per station.

### Measured (skier on legs, straight run on 15°, 10 m/s, 4 s)
"Band" is a strip of shallow snow 1 m or 5 m long across the run, 3 m ahead of the skis' middle, in otherwise deep snow (`BAND=depth,at,len` in `perfsuite`). Forces are peaks; the impulse is the normal force's.

| Snow | Cover | On the ground | Peak ground force | Peak friction | Speed across | Reading |
|---|---|---|---|---|---|---|
| Stuben (hard piste) | 20 mm everywhere | never | | | | The ski sinks under 1 mm on hard snow, so the stop (7 mm) is never reached. |
| Stuben | bare band, 1 m | 182 ms | 647 N | 202 N | 10.45 → 10.64 m/s | Part of the weight goes onto the rock, briefly. |
| Stuben | bare band, 5 m | 562 ms | 822 N (the whole weight) | 256 N (μ 0.31) | 10.45 → 10.44 m/s | The mean normal (623 N, from the impulse) at base-on-rock μ 0.31 is about the 218 N of gravity along the slope, so the speed holds. |
| New snow, 10 cm (deep, no cover) | none | | | | 10 → 15.4 m/s (run) | The reference. |
| New snow, 10 cm | 50 mm everywhere | the whole run | 949 N | 39 N | 10 → 16.2 m/s (run) | Rides on the ground through 14 mm of crushed snow, with snow friction. The columns carry 0.1 W. Faster than deep snow: it no longer plows. |
| New snow, 10 cm | band of 20 mm, 1 m | 198 ms | 2,476 N | 167 N | 10.34 → 10.67 m/s | The skis drop off the shallow band's step: 0.03 s of air, 1.8 W. |
| New snow, 10 cm | bare band, 1 m | 128 ms | 2,716 N | 762 N | 10.33 → 10.15 m/s | Bare rock in powder: a hard hit and a 0.2 m/s brake. |

The band's edge is a step in the ground (the cover's spline rounds it over 0.1 m). A skier in powder meets it as a ledge that hits at 2–3× body weight. That is what a hidden rock band under shallow cover does, though real ones are not straight-edged.

### Stage 1 leaves out
- **The column's own stiffening as its crushed layer nears the ground.** A finite layer over rock would need a reload stiffness that grows with the crush, which one k_e per law cannot give.
- **A law whose own depth differs from the cover's.** The new-snow preset's envelope keeps its 10 cm, so new snow 50 mm deep is a 10 cm law stopped at 50 mm.
- **Ground other than rock.** Under a piste the "ground" is often old snow. That is stage 2 (snow by location) and phase 2 (layers).

## Stage 2: snow by location (built)
One world now holds several snows: groomed piste, its edge, the powder beyond, a wind slab.
- **The map** (`cover::SnowMap`, set with `Snow::set_map`): a class per node of a plan grid, read at the nearest node, and a palette of snowpacks. Class 0 is the world's own snowpack (`Snow::pack`); class k is `palette[k − 1]`. The generator's grid would be 5–10 m. The bench uses 0.5 m.
- **Each ski element takes one snow per step** (≤ 9 cm long): the class at its centre at the step's guess. Every pass, the evaluation and the commit of that step use it: the column law, the crush front's density, the friction, the reload and decay tables. A boundary is sharp to within an element. This is a numerical choice, like the element's frame (0024).
- **Each snow has its own column grid** (`Snow::grids`), at its own cell (`Snowpack::plan_cell`), rounded down to the world grid's cell times a power of two. An element reads and writes its snow's grid.
  - **Why:** one grid at the finest snow's cell made new snow unaffordable. 10 cm of new snow on Stuben's 0.5 mm grid had not finished 4 s of skiing after 12 minutes, against 16 s on its own 2 mm grid (the cell bounds are 0.5–2 mm, so 16× the columns, and more in the sweep).
  - **The cost of separate grids:** memory does not cross a boundary. A track that runs from one snow into another starts fresh in the second, and its columns in the first stay where they were. Physically the snow changes there anyway. The error is confined to the boundary.
  - **Recentring** (`World::shift_origin`) moves by whole tiles of the coarsest grid. The cells are powers of two apart, so that is whole tiles of every grid (`Shift::at_cell`). With no map, the move is unchanged.
- **Snows of a world must share `series`** (the columns keep one kind of state, 0022). This is asserted.
- **The step must suit the hardest snow** the skis can reach. The bench takes the shorter of the two snows' `step_limit`.
- **The ground (stage 1) takes the local snow's** densities and friction.

### Measured (skier on legs, 4 s; the other snow from 3 m ahead of the skis' middle unless stated)
| Run | End speed | Distance | Peak load | Reading |
|---|---|---|---|---|
| Straight, 15°, 10 m/s, all Stuben | 16.8 m/s | 54.2 m | 1.0 W | reference |
| Same, all new snow (10 cm) | 15.4 m/s | 51.6 m | 1.1 W | reference |
| Stuben into new snow | 15.5 m/s | 51.9 m | 1.9 W | The skis ride at the piste's surface. Ahead, the new snow's surface is at the same height, so the shovel plows into 5 cm of fresh: a jolt of 1.9 W, then the new snow's speed. |
| New snow onto Stuben | 16.5 m/s | 53.1 m | 2.0 W, 0.05 s of air | Sunk about 5 cm, the skis meet the piste as a 5 cm step and are thrown up onto it. |
| Stuben with a 1 m strip of new snow | 16.7 m/s | 54.0 m | 1.2 W, 0.02 s of air | A short drag and a small hop |
| Carve, 35° edge, flat, 8 m/s: Stuben / new snow / Stuben into new snow at 2 m | 5.0 / 4.6 / 4.6 m/s | | 1.4 / 1.4 / 1.9 W | R_path 21.6 / 23.0 / 23.0 m: once in the new snow, the carve is the new snow's |

**Checks:**
- A map whose other snow is never reached (1 km ahead) gives readings identical to no map.
- Recentring every 5 m, with grids of 0.5 and 2 mm, matches the run without recentring to the readings' precision, as recentring does without a map. That covers both directions of crossing.
- Unit tests: nearest-node classes and shifts; grid cells at powers of two; per-grid shifts by whole tiles.

**What the bench leaves to the generator:** both snows' surfaces lie at one height here. A real piste edge rarely does: grooming lowers the surface, and fresh snow raises the snow beside it. The terrain is the snow's surface (stage 1), so the generator sets those heights, and the physics does the rest. The 5 cm step from new snow onto the piste is then the generator's to shape.

### Stage 2 leaves out
- **Blended boundaries:** classes are nearest-node. A transition (wind-affected, half-groomed) is another palette snow.
- **The viewer** (`wasm/src/viewer.rs`) draws the world's own grid only.
- **A track's memory across a boundary** (above).

## Two layers: a top of varying depth over a base (built 2026-12-17)
The user asked (2026-12-17) for the two pieces 0029 left out: friction that goes over to the base's when the ski presses through, and a top layer whose depth varies by location. On this branch only: the friction switch and the top's friction are judgment calls.

- **The law** (`Snowpack::with_top(name, base, ρ₀, D, μ_s, μ_k)`): the base's layers in series with the top's envelope (Abele & Gow, 0021), as `new_snow_on` builds it (0029). Everything else is the base's:
  - the reload k_e, so the law turns into the base's as D goes to 0 (over a stiff base, `new_snow_on` also takes ten times the base's slope);
  - the bristle, the crushing friction and Theile's element.
  - The top's inertia (its ρ₀, and ρ₁ at `NEW_SNOW_PRESSURE`) is the whole column's.
  - The base must be a layered law with no onset or envelope of its own (Mössner's snows); this is asserted.
  - `new_snow_over(name, base, ρ₀, D)` is the preset, with the top's μ_k = 0.06 (below).
- **Depth by location** (`Snow::top_depth`): a `Cover`, the same B-spline depth field as stage 1, giving the top's depth D(x, y).
  - `ColumnLaw::scaled(s)` scales the envelope's depth. Its inversion table stores the layers' and the envelope's sinkage apart, so every scale shares it.
  - s = 1 is the law as built, bit for bit (unit test). A scaled law matches the law built at the scaled depth to round-off (unit test).
  - Each element takes its snowpack at the depth under its centre at the step's guess (`Snow::pack_at`), as it takes its class (stage 2). The pack is kept in its sweep, and every pass and the commit use it. Where D = 0 the element takes the base itself.
  - The world's lazily written patches (`Snow::finish_step`) keep each column's memory at its own depth.
  - **Numerical:** an element (≤ 9 cm) reads one depth per step. A generator's depth field varies over metres.
- **The friction switch** (judgment call). Each column has a base share w = 2^(−t/t_f):
  - t is the thickness of top left under it, D·ρ₀/ρ_f(σ) (`ColumnLaw::remaining`). σ is the larger of the column's virgin stress now and at its memory, because the top keeps its density when it unloads.
  - t_f = 2 mm, the film over which stage 1's ground takes over the friction (`GROUND_FILM`).
  - The element's μ = μ_top + (μ_base − μ_top)·b, with b = Σ w·p·A / Σ p·A over its columns. This holds for μ_s and μ_k alike.
  - b is taken from the last commit (lagged one step) and held constant through the step's Newton, so it adds no Jacobian terms.
  - **Why per column:** under an edged ski the edge can cut to the base while the flat of the base still rides on the top.
  - **What it gives:** 10 cm at 100 kg/m³ compacts at most to 1.09 cm (ice density), so the ski never reaches the base (b ≤ 0.023). 1 cm compacts to 1–2.5 mm under a ski, a mixed friction. A dusting of 1–3 mm is nearly all base.
- **The top's friction** (judgment call; `NEW_SNOW_MU_KINETIC` = 0.06). Source: Wolfsperger, Meyer & Gilgien (2021), Table 5. Skis on groomed tracks at Davos, 214 runs over two winters, gave:
  - new dry snow: 0.060 ± 0.008 at −1…0 °C, and 0.079 ± 0.007 in falling snow at −7 °C;
  - groomed winter snow: 0.042–0.059;
  - dry spring snow: 0.026–0.037;
  - wet snow: up to 0.138.
  - Their multivariate model (R²adj 0.77) puts most of the spread on the snow's specific surface area and liquid water content.
  - The model's 0.04 for every other snow sits in their winter band.
  - The top's μ_s is 0.12, as every snow's (unsourced).
  - The one-snow presets (`new10`, `new10ice`) keep 0.04, as on `main`.
  - **Caveat:** their coefficient is the whole ski's resistance on a groomed track, compaction included, although a ski sinks little in groomed new snow. The model adds compaction through the columns, so 0.06 may count part of it twice.

### Measured
**The glide** (the free rig, `=free straight e0 slope15 v10`: one ski launched at 10 m/s down 15°). μ is read from the acceleration, a = g(sin α − μ cos α), so it includes compaction. SNOW = `topice` (new snow at 100 kg/m³ over ice, built 10 cm), with TOP = the top's depth.

| Snow | End speed | μ from the glide | Base's share of the friction | ms per step, step |
|---|---|---|---|---|
| Ice | 18.6 m/s | 0.040 | — | 38, 0.9 ms |
| Top 0 (TOP=0) | 18.6 m/s | 0.040 | 1 (the base itself) | bit-identical to ice, 4,525 steps |
| Top 1 mm | 18.6 m/s | 0.042 | 0.92 | 178, 2 ms |
| Top 3 mm | 18.4 m/s | 0.045 | 0.77 | 317, 2 ms |
| Top 1 cm | 18.1 m/s | 0.054 | 0.40 | 383, 2 ms |
| Top 3 cm | 17.7 m/s | 0.066 | 0.054 | 102, 2 ms |
| Top 10 cm (as built) | 16.4 m/s | 0.101 | 0.000 | 81, 2 ms |
| 10 cm on ice, one friction (`new10ice`, μ 0.04) | 17.1 m/s | 0.082 | — | 77, 2 ms |

**The skier on legs** (4 s): a carve held at 35° on flat snow at 8 m/s (`=skier carve flat e35 v8`) and a hockey stop held at 90° slip and 30° edge from 15 m/s (`=skier hockey-stop held slip90 e30 v15`).

| Snow | Carve: end speed, path radius | Base's share | Hockey stop: time, distance, mean deceleration | Base's share |
|---|---|---|---|---|
| Ice | 5.4 m/s, 22.8 m | — | 2.77 s, 20.4 m, 0.55 g | — |
| Top 1 cm | 4.8 m/s, 21.9 m | 0.62 | 2.25 s, 16.7 m, 0.68 g | 0.62 |
| Top 10 cm | 3.4 m/s, 27.4 m | 0.001 | 2.05 s, 15.8 m, 0.75 g | 0.002 |
| 10 cm on ice, one friction (`new10ice`, 0029) | 4.5 m/s, 24.0 m | — | | |

**Reading.**
- **The edge reaches the base before the flat of the ski does.** Under 1 cm the base takes 0.62 of the friction in the carve and the stop, against 0.40 in the flat glide. The edge's stress compacts the top thinner.
- **10 cm never reaches the ice,** in a carve or a stop. Its friction is the top's, 0.06, so it carves 1.1 m/s slower than the one-friction preset at 0.04. Most of that is the friction (0.02·g over 4 s is 0.8 m/s).
- **The stop shortens as the top deepens** (20.4 → 16.7 → 15.8 m): the top's ploughing and friction.

**A top that varies along the run** (the glide, `TOPTRACE`): the top's depth runs in a straight ramp from 3 to 8 m ahead.
- **10 cm → 0:** the base's share stays 0 to 5 m (4 cm left), then 0.09 at about 2.6 cm, 0.45 at about 1.2 cm and 1.00 on bare ice. The acceleration goes from 1.7 to 2.1 m/s².
- **0 → 10 cm:** the base's share falls from 1.00 to 0.56 (about 6 mm), 0.16 and 0.03, and is 0 by 6.5 m. The acceleration falls from 2.1 to about 1.6 m/s². This run was stopped at 2.2 s, after the handover, for its cost (below).
- Both handovers are smooth, with no jolt in speed. The share at a given depth matches the uniform runs.

**Checks:**
- golden identical (4 scenarios);
- `new10` bit-identical to the commit before (every step of a straight run, 2,000 steps, against a build of f8299c7), so the envelope's table and scale change nothing at scale 1;
- TOP=0 is bit-identical to bare ice;
- unit tests: the scaled law against the law built at that depth, and the top's share and friction (`top_over_base`).

**Cost.** A snow's cell follows the depth its virgin curve needs to reach 1 MPa (0010). For a top on ice that is ice's 0.5 mm below about 1 cm, 1.6 mm at 3 cm and 2 mm at 10 cm. The bench takes the cell and step that the top needs at its thinnest TOP (`top_thinnest`). A world sets them, not the snowpack, because only the world knows its depth field.
- **Slowdown** (wall time over simulated time; three single-threaded runs at once):

  | Run | Ice | 1 mm | 3 mm | 1 cm | 3 cm | 10 cm |
  |---|---|---|---|---|---|---|
  | Glide | 43 | 89 | 158 | 191 | 51 | 41 |
  | Carve | 20 | | | 374 | | 95 |
  | Hockey stop | 16 | | | 280 | | 32 |

- **A top of a few millimetres to a centimetre on ice is the dear case:** 2–4× ice in a glide and 17–19× in a carve or a stop. Three things add up:
  - the fine grid;
  - the 2 ms step that the step rule allows for the top's wider contact;
  - Newton taking 11.5 iterations a step in the carve, against 7.4 on ice. The envelope stiffens tenfold between 1 and 10 MPa as the top nears ice's density, right where an edge works.
- **Ice's step (0.9 ms) is not cheaper:** the 1 cm carve at H = 0.9 had not finished after 25 minutes of CPU, against about 27 minutes for the whole run at 2 ms. It was stopped, so its readings are not recorded.
- **One grid per snow at its thinnest cell** makes a world whose top runs from 10 cm to nothing pay a dusting's price everywhere: the 0 → 10 cm ramp ran at ice's grid into 10 cm of top. Splitting the depths into palette classes, each with its own cell (stage 2), is the remedy if a game needs it. Not built.

### Two layers leave out
- **A base of any kind:** the base must be layered without an onset (Mössner's snows). Federolf's crush snows and an envelope base are refused.
- **The top's own hardness and reload:** the top is Abele & Gow's loose snow, with the base's reload stiffness.
- **More than two layers, or a crust between them** (the plan's item 1).
- **Friction by temperature and wetness:** one μ per layer.
- **The crush front's momentum** (0021) loads the bristle as the top's: it takes no base share.
- **The share's lag:** one step, about 1 ms. A ski that drops onto a dusting starts that step on the top's friction.
- **The surface the generator gives:** the terrain is the top's surface. Where the top thins over a level base, the generator lowers the surface. The bench keeps the surface level, so its base slopes under a ramp.

## Plan for the later stages
1. **Mechanics from state:** layers with a coupled crust, wet snow and its friction. (Two layers with the friction going over to the base's: built, above.)
2. **The snow-cover model:** exposure fields (elevation and temperature, sun, wind, shedding, forest, people), a weather scenario, a reduced snowpack of 3–5 layers per 5–10 m cell, output as grain classes. Its references were named from memory and are not yet checked, so none is cited as provenance: Fierz et al. 2009 (the international classification), Lehning et al. 2002 (SNOWPACK), Vionnet et al. 2012 (Crocus), Liston & Elder 2006 (SnowModel), Winstral et al. 2002 (the wind-shelter index Sx), Bernhardt & Schulz 2010 (SnowSlide), Hedstrom & Pomeroy 1998 (interception), Geldsetzer & Jamieson 2000 (density from hand hardness), Kietzig et al. 2010 (ice friction).
3. **Live evolution:** the cover changing under play (tracks, scraping to the ground, sluff).
