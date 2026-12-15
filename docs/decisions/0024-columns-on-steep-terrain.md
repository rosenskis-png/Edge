# 0024: Columns on steep terrain

**Status:** stage 0 (the problem, measured) done 2026-12-15. The design below was chosen, and stage 1 is in progress.

## Context
- **The user's direction (2026-12-15).** The mountain will have chutes of 40–60°. Ideally the snow should behave correctly at any angle snow can hold.
- **The column contact assumes vertical columns** (0010). Each column is a vertical line in world coordinates, and its depth is measured straight down from the snow surface.
  - The benches avoid the problem: they tilt gravity over flat snow. Gravity's own stress in the snow (ρgh ≈ 300 Pa at 0.1 m) is three or more orders below a ski's, so a ski on a uniform slope behaves exactly as on flat snow under tilted gravity. That frame is exact.
  - A real mountain cannot tilt gravity. Its slope is in the terrain, and the columns are then tilted from the snow's own normal by the slope angle.
- **What is wrong with that.** 0014 Open 1 gave the work ratio of vertical columns against columns along the surface normal:
  - 1/cos α for a face parallel to the surface;
  - (1 + tan α·tan θ)/cos α for a ski edged θ into a slope α (×1.82 at α 30°, θ 45°).
- **Overhanging faces.** Past α + θ = 90° the base faces up in world coordinates, while it still faces the snow along the normal. Every pass writes a face as z over (x, y) and skips faces whose world normal points up (0019 Open 4).
- **What 0019 scoped.** A per-column factor κ = 1/(n·N_f) corrects the depth and the weights of a face that can still be written as z over (x, y). It cannot represent the overhang, so 0019 placed the fix in a snow frame per world or region.

## Stage 0: the problem, measured (2026-12-15)
`bench/examples/steep.rs` builds the same single-ski carriage two ways:
- "grav": flat snow, gravity tilted by the slope (exact);
- "terrain": the whole rig rotated so that gravity is vertical and the snow is the plane `Terrain::slope`.

Every reading is taken in the snow's frame. The setup is GS ski, 43 kg, at the snow's own cell and step. Holds sit at rest across the slope, edged into the hill, for 1 s after a 0.3 s settle. Runs go straight down the fall line, flat, launched at 10 m/s.

| Scenario | grav: drift (mm) or μ | terrain | Δ depth along the normal (mm, + shallower) |
|---|---|---|---|
| hold 15°, e30, Stuben | 1.53 | 1.53 | −0.04 |
| hold 15°, e30, hard | 1.99 | 1.99 | +0.34 |
| hold 30°, e35, Stuben | 3.93 | 1.16 | −1.12 |
| hold 30°, e35, hard | 4.00 | 8.40 | +0.44 |
| hold 30°, e45, Stuben | 2.46 | 1.87 | −0.16 |
| hold 30°, e45, hard | 2.85 | 2.61 | +0.17 |
| hold 45°, e50, Stuben (base at 95°: overhangs) | 2.50 | 1.54 | +1.98 |
| hold 45°, e50, hard (overhangs) | 20.2 | **545** | +3.30 |
| hold 45°, e60, Stuben (105°) | 0.28 | 0.85 | −0.62 |
| hold 45°, e60, hard (105°) | 4.62 | 2.41 | −0.47 |
| hold 60°, e65, Stuben (125°) | 3.67 | 7.01 | +1.88 |
| hold 60°, e65, hard (125°) | 686 | 2688 | +0.12 |
| run 15°, e0, Stuben | μ 0.040 | 0.040 | +0.015 |
| run 30°, e0, Stuben | μ 0.040 | 0.040 | +0.017 |
| run 45°, e0, Stuben | μ 0.040 | 0.040 | +0.098 |

**Readings:**
- A flat ski down the fall line keeps its glide (μ exact) and sits a little high. At 30° the 0.017 mm matches the 1/cos α stiffening of Stuben's 0.12 mm sinkage.
- Edged holds are unreliable from 30° up:
  - the drift is off by up to 27×;
  - depths are off by up to 3.3 mm, where hard snow sinks about 0.04 mm;
  - on 45° hard snow at a 50° edge, the reference holds within 20 mm, while the real slope lets the ski slide 0.55 m in a second.
- The overhanging cases do not fail outright: the edge's other faces still touch. But they carry the ski on the wrong faces.
- At 15° the two frames agree in drift. The error grows with the slope, as the work ratio says it should.
- The reference itself slides on 60° hard snow at a 65° edge (0.69 m in 1 s). That is the model's grip cap (0019), not this item.

## Choice
**Columns along the local surface normal, anchored on the world's plan grid. Each element of the ski computes its contact in a frame rotated to that normal.**
- **The column.** Column (i, j) keeps its place in the snow's grid, which is unchanged: plan cells c × c, tiles and memory as now.
  - Its anchor is the snow surface above its plan centre: s = (x_i, y_j, z₀(x_i, y_j)).
  - Its axis is the terrain's unit normal n there. Its depth is the distance along −n from s to the ski's face.
  - Its cross-section across the axis is the anchor's share of the surface, c²/n_z.
  - The memory (plastic depth, Kelvin strain, stamps) is a depth along that axis. Snow deposits in layers parallel to the surface, and a frame-invariant law has to measure along the surface's normal. Federolf et al. (2006) find compaction following an inclined plate, not the vertical (provenance, "Vertical, local columns").
- **The element's frame.** At the start of a step each element takes n_e, the terrain normal under its centre at the guess. It is fixed for the step, like the guess's vertex heights (0010).
  - A rotation R_e takes n_e to z. In that frame the snow surface is level, the columns are vertical, and the faces that face the snow along n_e are graphs over the frame's plane. The overhang is gone: a base at 125° from horizontal is at 65° from n_e.
  - Everything physical is computed there, with today's code: depths, the law, face normals, moments, the crushing friction's direction and gate, the crush front's momentum, the bristle's load. The vertex forces are rotated back with R_eᵀ. A rotation keeps angles and lengths, so no term is distorted.
- **Finding the columns.** A column is under a face when its axis meets the face. Seen along n_e, a face maps to a triangle on the surface, and that triangle maps to a plan triangle whose vertices are the anchors of the face's vertices: P(q) = q_xy + t_q·n_xy. Here t_q is the distance along n_e from vertex q up to the surface. On a plane the map is affine and exact. On curved terrain the depths stay exact, because each column uses its own anchor height and the plane of the face.
  - The row scan, the spans and the depth floor run on these mapped plan triangles, in grid cells as now.
  - Each column's position goes into the frame as R_e·(s − o).
  - Vertices are shared between the triangles of an element, so the mapped triangles still tile the plane, and each column belongs to one face.
- **The memory, the sweep and the patches.** The candidates that skids sweep, the patches recorded on tiles and their settle, and the wet points all use the same two maps.
  - A patch carries its frame, so a later settle measures its depth along the axis it was swept with.
  - A column's raise is a depth along its axis, as above.
- **Why per element.** An element is a few centimetres long. On the sharpest terrain in the suite (the 0.4 m roller, crest radius 6.9 m), the normal turns about 0.4° across one element and 14° along a ski.
  - A column is only read by elements standing over it, so their n_e differ from the column's own normal by a fraction of a degree.
  - At the element boundaries the mapped triangles of neighbouring elements can overlap or gap by t·Δn: about 8 µm at 1 mm depth on that crest, against a 500 µm cell, and zero on a uniform slope.
- **Flat terrain is bit-identical.** Where the normal is exactly z, R_e is the identity and the code takes today's path. Golden, the suite and every flat bench stay as they are. The benches that tilt gravity keep doing so.

**Rejected:**
- **A snow frame per world.** It is exact on a uniform slope and trivial to build. But wherever the terrain departs from the frame by Δ, the error is (1 + tan Δ·tan θ)/cos Δ: +16 % at Δ 5° and a 60° edge, +52 % at Δ 15°. Regions with their own frames would need their grids to meet at seams, and the tracks would break there.
- **A per-column κ in world coordinates (0019).** It cannot represent the overhanging faces that are the point of this item.
- **A shear instead of a rotation.** The map q' = q + t·n_xy (with z kept) makes the columns vertical and the depths right, and needs no change to the passes. It distorts the friction directions and the crush front's velocity (the shear is s·c, 0.5 at 45°), so the frictional terms would come out wrong.

## Stages and checks
1. **Faces in the element's frame:** the f64, frozen and dual passes; the vertex depths along n_e (closed form on a plane, Newton on a height field). Check: the steep bench's holds and runs. Terrain must match grav within the lattice's noise. The lattice is not the same: at the same plan cell, the columns are c/cos α apart along the fall line in the snow, so the test also runs grav at the matching cell. Golden identical.
2. **The sweep, the patches, the settle and the wet points in the frame.** Check: skids and hockey stops on 30–60° slopes against grav.
3. **Curved terrain:** n_e from a height field's gradient. Check: the roller, dip and wave scenarios move by the change in physics, not by noise. The catalogue's crest and dip checks still pass. A rollover from 30° into 50° runs smoothly.
4. **The cell along the fall line.** The plan grid spaces columns c/cos α apart in the snow along the fall line: 1.41c at 45°, 2c at 60°. The edge's strip needs about 0.5 mm on firm snow (0010), so a steep world needs a finer plan cell, or cells set per contact (0010, "The flat ski").

**How we will know it works:** the steep bench's two frames agree at every slope (15–60°) and every edge, within the noise of the lattice and the cell. A ski's behaviour then depends only on its angle to the snow, not on the snow's angle to gravity.

## Not changed by this
- The terrain is a height field, so it holds any slope below vertical but no overhanging terrain (cornices, spines that curl over).
- Gravity's stress in the snow itself is still ignored. That is right at ski scale, and it is the same assumption the tilted-gravity benches rest on.
- Sluff, slab release and the snowpack's stability on steep slopes are not in the contact. Sluff is part of 0021's open spray and sluff work.
