# 0028: The snow cover over the ground, and snow by location

**Status:** stages 1 (the ground under the snow) and 2 (snow by location) built and measured 2026-12-16, on branch `claude/snow-cover` only. It is not merged into `main`, because it departs from validated physics (the user, 2026-12-16). Off unless a world has a cover or a snow map: with neither, every result is bit-identical (golden unchanged, native/WASM identity 88c73c2d810970c2 unchanged). The judgment calls are marked as such.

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

## Plan for the later stages
1. **Mechanics from state:** layers with a coupled crust, wet snow and its friction.
2. **The snow-cover model:** exposure fields (elevation and temperature, sun, wind, shedding, forest, people), a weather scenario, a reduced snowpack of 3–5 layers per 5–10 m cell, output as grain classes. Its references were named from memory and are not yet checked, so none is cited as provenance: Fierz et al. 2009 (the international classification), Lehning et al. 2002 (SNOWPACK), Vionnet et al. 2012 (Crocus), Liston & Elder 2006 (SnowModel), Winstral et al. 2002 (the wind-shelter index Sx), Bernhardt & Schulz 2010 (SnowSlide), Hedstrom & Pomeroy 1998 (interception), Geldsetzer & Jamieson 2000 (density from hand hardness), Kietzig et al. 2010 (ice friction).
3. **Live evolution:** the cover changing under play (tracks, scraping to the ground, sluff).
