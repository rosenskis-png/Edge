# 0024: Columns on steep terrain

**Status:** stage 0 (the problem, measured) done 2026-12-15. The design below was chosen. Stages 1–2 (uniform slopes: the passes, then the sweep and patches) built 2026-12-16; `ColumnSettings::slope_frame` is on by default. Stage 3 (curved terrain, a frame per element) built 2026-12-16 under the same setting. Stage 4 (the plan cell along the fall line, `Snowpack::plan_cell`) built 2026-12-16.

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

## Stage 1: built (2026-12-16)
**What was built.** `ski::frame::Frame` and its use in the column contact, behind `ColumnSettings::slope_frame` (off by default).
- **Where it applies.** The frame is built for an affine `Terrain::slope` with a nonzero gradient. Elsewhere it is `None` and the code takes the old path, bit for bit: golden is identical, single- and multi-threaded.
  - Stage 1 uses one frame per world, the slope's own. On a plane, per-element frames would all be that frame. Curved terrain (stage 3) needs n_e per element.
- **The rotation.** R takes the slope's normal n to z, by Rodrigues' formula: R = I + [v]× + [v]×²/(1 + n_z), v = n × z. No angle is formed.
  - A column keeps its plan cell. Its anchor is the surface point above the cell's centre, at frame position (x', y') = A·(x − o_x, y − o_y) with z' = 0. A is the top-left 2×2 of R plus R's third column times the gradient.
  - A face is rasterized on the plan grid through its vertices' anchors, P(q') = o + A⁻¹·q'_xy. P is affine, so the triangle stays a triangle, the row scan, spans and depth floor run unchanged, and each column belongs to one face.
- **What is in the frame.**
  - **Eval:** ring poses, vertices, the dual increments (dp and dθ rotated by R), the plane, the depths, the law, the crushing friction's direction and gate, and the crush front's travel (the last commit's ring points mapped into the frame). The cross-section is c²/n_z.
  - **Back to the world:** the ring wrenches (with Rᵀ, before the Jacobian), the face forces, the momentum flux, and the bristle's centroid.
  - **Record and frozen passes:** vertex depths are −z', columns sit at their anchors, and the crease bands and lower planes use the anchors.
  - **The commit:** the outline and the region ahead are given as the anchors under the frame's points.
- **Not yet in the frame.** The step sweep, its patches and the settle are left for stage 2, so with `slope_frame` on a slope has no sweep. The coarse blocks are also off in the frame.
- **Standing (2026-12-16):** stage 2 (below) brought the sweep and patches into the frame, and `slope_frame` is now on by default. The coarse blocks are still off in the frame.

**Check.** The steep bench, with the sweep off in both frames (`SWEEP=0`). The vertical baseline is the same bench with `NORMAL=0`. Drift is in mm, and Δz is the settle depth along the normal relative to grav (mm, + shallower).

| Scenario | grav | vertical columns | Δz | normal columns | Δz |
|---|---|---|---|---|---|
| hold 15°, e30, Stuben | 1.64 | 1.48 | +0.08 | 1.46 | −0.02 |
| hold 15°, e30, hard | 0.48 | 0.73 | +0.35 | 1.03 | +0.47 |
| hold 30°, e35, Stuben | 3.57 | **1848** | −0.28 | 3.61 | −0.10 |
| hold 30°, e45, Stuben | 2.62 | 1.99 | −0.22 | 2.52 | +0.02 |
| hold 30°, e45, hard | 10.5 | 2.86 | +2.17 | 3.85 | +2.24 |
| hold 45°, e50, Stuben | 2.14 | **3411** | +6.2 | 1.82 | +0.06 |
| hold 45°, e60, Stuben | 0.62 | 0.89 | −0.07 | 0.66 | −0.03 |
| run 15° / 30° / 45°, flat, Stuben | μ 0.040 | 0.040 | +0.016 / +0.018 / +0.097 | 0.040 | 0.000 / 0.000 / 0.000 |
| hold 30° e35, 45° e50, 45° e60, 60° e65, all hard; 60° e65 Stuben | slide 1.6–6.1 m | slide | | slide (within 15 % of grav) | |

The lattice is matched at the plan cell c·cos α: the terrain frame's columns along the fall line, which runs across the held edge, are then c apart, as the reference's are.

| Scenario | grav at cell 0.45 / 0.5 / 0.55 mm | normal columns at c·cos α |
|---|---|---|
| hold 15°, e30, hard | drift 0.23 / 0.48 / 0.73; z 163.95 / 163.91 / 164.83 | 0.52; z 163.90 |
| hold 30°, e45, hard | drift 3.67 / 10.5 / 6.92; z 144.78 / 143.08 / 145.00 | 5.26; z 144.74 |

**Readings:**
- With columns along the normal, the two frames agree on every Stuben hold to 0.1 mm in depth and within the drift's own scatter. Vertical columns let two of them slide away (1.8 m and 3.4 m) where the reference holds.
- The fall-line runs now settle to the reference's depth exactly. Vertical columns sat up to 0.1 mm high.
- The hard holds agree within the reference's own scatter between neighbouring cells, once the lattice is matched. The 30° e45 hold is near the grip limit, and there the reference's depth moves 2 mm between cells of 0.45, 0.5 and 0.55 mm. The unmatched 2.2 mm in the first table is that noise.
- **Not a result of this stage:** with the sweep off, the reference itself slides on hard snow from 30° (1.6 m at e35, where it held within 4 mm with the sweep in stage 0). The sweep carries the hold on hard snow. So the frame cannot become the default before stage 2.
- **Cost:** the reference's: 0.9–1.6 ms a step on the holds and 6.2–6.5 ms on the runs, against 1.0–1.6 ms and 6.2–7.7 ms.

## Stage 2: the sweep and patches in the frame, and the default (2026-12-16)
**What was built.** The step sweep runs in the frame too (`scan_into`).
- **The candidates.** The poses and the last commit's vertices are mapped into the frame. A swept edge's four corners go to the plan quad of their anchors.
  - The anchor map is affine, so a column's place on the quad, (s, t), is the same in plan as in the frame. The scan's spans and cells are therefore unchanged.
  - The swept depth is 0 − z′(s, t), the corners' heights over the frame's plane. `swept_depth` takes the start into the frame as well.
- **The patches.** A patch is read in plan as z₀ − z (`swept_memory`). On a slope each corner is written at its anchor, at height z₀(anchor) + z′.
  - z₀ is affine, so its bilinear interpolation over the quad is z₀ itself. The patch's depth at any column is then its depth along the normal, exactly. The settle reads it unchanged.
  - This is exact on a plane only. Curved terrain (stage 3) needs the patch to carry its frame.
- **The wet points** (the sweep's hull, and the region ahead from stage 1) are the anchors of the frame's wet points.
- **Made the default:** `slope_frame` is on. Off, it gives vertical columns, for comparison.
  - It changes only worlds on a uniform slope with a real `Terrain::slope`. The perfsuite, the catalogue and the replay viewer tilt gravity over flat snow, so they are unchanged.
  - In golden only the 12° rig moves: load 306 N as before, velocity by a few mm/s, Newton iterations 1255 → 1229. The native/WASM identity is the same rig, now 88c73c2d810970c2 at 1000 steps, identical both ways.

**Check 1: the steep bench with the sweep on in both frames.** Columns along the normal, against stage 0's vertical columns. Drift is in mm, and Δz is in mm as above.

| Scenario | grav | vertical (stage 0) | Δz | normal | Δz |
|---|---|---|---|---|---|
| hold 15°, e30, Stuben | 1.53 | 1.53 | −0.04 | 1.53 | −0.04 |
| hold 15°, e30, hard | 1.99 | 1.99 | +0.34 | 0.37 | −0.34 |
| hold 30°, e35, Stuben | 3.93 | 1.16 | −1.12 | 3.31 | +0.01 |
| hold 30°, e35, hard | 4.00 | 8.40 | +0.44 | 3.91 | −0.07 |
| hold 30°, e45, Stuben | 2.46 | 1.87 | −0.16 | 2.45 | +0.04 |
| hold 30°, e45, hard | 2.85 | 2.61 | +0.17 | 1.48 | −0.76 |
| hold 45°, e50, Stuben | 2.50 | 1.54 | +1.98 | 1.88 | +0.19 |
| hold 45°, e50, hard | 20.2 | **545** | +3.30 | 57.0 | +2.81 |
| hold 45°, e60, Stuben | 0.28 | 0.85 | −0.62 | 0.28 | +0.03 |
| hold 45°, e60, hard | 4.62 | 2.41 | −0.47 | 1.03 | −0.15 |
| hold 60°, e65, Stuben | 3.67 | 7.01 | +1.88 | 3.98 | +0.16 |
| hold 60°, e65, hard (slides: the grip cap) | 686 | 2688 | +0.12 | 578 | +0.64 |
| run 15° / 30° / 45°, flat, Stuben | μ 0.040 | 0.040 | +0.015 / +0.017 / +0.098 | 0.040 | 0.000 |

**Check 2: sideslips and skids** (new in the bench). A sideslip is a hold edged below its grip. A skid is launched at 10 m/s, 45° from its held heading toward the downhill-facing base. Drift (mm) or final speed (m/s), with columns along the normal.

| Scenario | grav | normal | Δz |
|---|---|---|---|
| sideslip 30°, e20, Stuben / hard | 428 / 594 | 438 / 594 | +0.10 / +0.10 |
| skid 30°, e20, Stuben / hard | 11.65 / 11.57 | 11.66 / 11.73 | +0.01 / −0.09 |
| sideslip 45°, e30, Stuben / hard | 1552 / 2577 | 1572 / 2184 | +1.16 / −3.19 |
| skid 45°, e30, Stuben / hard | 13.22 / 13.10 | 13.36 / 13.17 | +0.01 / +0.20 |
| sideslip 60°, e40, Stuben / hard | 3025 / 4026 | 3034 / 4044 | +0.11 / −0.14 |
| skid 60°, e40, Stuben / hard | 15.10 / 14.72 | 15.01 / 14.86 | 0.00 / +0.46 |

**Check 3: the lattice.** Each hard hold, and the one sideslip off by more than 3 %, re-run with the terrain frame at the matched cell c·cos α and grav at 0.45 and 0.55 mm. Drift (mm) and the carriage's height z (mm).

| Scenario | grav 0.45 / 0.5 / 0.55 mm | normal at c·cos α |
|---|---|---|
| hold 15°, e30, hard | 0.84 / 1.99 / 0.39; z 165.02 / 164.71 / 164.17 | 1.60; z 164.68 |
| hold 30°, e35, hard | 4.42 / 4.00 / 3.83; z 161.13 / 161.04 / 160.85 | 4.05; z 160.89 |
| hold 30°, e45, hard | 1.75 / 2.85 / 1.20; z 145.50 / 146.15 / 145.25 | 2.65; z 146.02 |
| hold 45°, e50, hard | 29.8 / 20.2 / 27.3 (54.4 at 0.40, 29.1 at 0.35); z 136.5–137.3 | 35.5 (25.7 at 0.40, 36.5 at 0.30); z 137.1–137.8 |
| hold 45°, e60, hard | 5.93 / 4.62 / 6.08; z 114.64 / 113.84 / 113.97 | 5.63; z 114.44 |
| hold 60°, e65, hard (slides) | 730 / 686 / 741; z 109.54 / 109.14 / 109.46 | 633; z 109.47 |
| sideslip 45°, e30, hard | 2379 / 2577 / 2519; z 167.90 / 168.95 / 166.72 | 2303 (2245 at 0.40); z 166.61 (166.46) |

**Check 4: the sledge turn** (0007's 13° gate, GS ski, `sledge_turn gs`): the real slope (`TILTED`) against tilted gravity.

| | Δ (m) | time over 66.9 m |
|---|---|---|
| tilted gravity (the reference) | 2.34 | 8.63 s |
| real slope, normal columns | 2.47 | 8.65 s |
| real slope, vertical columns | 3.28 | 8.39 s |

**Readings:**
- On Stuben every hold, sideslip and skid agrees with the reference: depth within 0.2 mm, drift within its scatter, speed within 1 %. The one exception is the 45° e30 sideslip's settle depth, +1.2 mm, taken while it slides.
- The runs settle at the reference's depth exactly.
- On hard snow, once the lattice is matched, five of the six holds fall inside the reference's scatter between neighbouring cells. In the other two near-limit cases the terrain frame sits at the edge of that scatter:
  - 45° e50: the drifts overlap, and the depth is about 0.5 mm shallower on average.
  - The 45° e30 sideslip slides 3 % less than the reference's least, and sits 0.1 mm lower than its lowest.
  - Near the grip limit the reference itself moves 8 % in slide and 2 mm in depth from cell to cell. These differences are of that size, and no mechanism other than the lattice separates the two frames.
- The sledge's track matches the reference's to 0.01 m at every point until it tips past the fall line, where the run is chaotic. With vertical columns it departs earlier and runs 3 % fast.
- **Cost** (one pass each, the machine otherwise idle): holds take 1.2–2.0 ms a step in the terrain frame, against the reference's 1.1–1.4. Skids take 1.8–2.6 ms, against 2.0–3.1.

**What is left.** Stage 3: curved terrain, with a frame per element and patches that carry their frame. Stage 4: the fall-line cell, which the hard holds above show matters at 45° and more.
- **Standing (2026-12-16):** stage 3 (below) is built. Stage 4 is built too (below, "Stage 4").

## Stage 3: curved terrain, a frame per element (2026-12-16)
**What was built.** Columns along the normal on any terrain, the game's height fields included, under the same `slope_frame` setting.
- **The element's frame.** `Frame::at` takes the terrain's normal under the element's centre (the midpoint of its two nodes) at the guess. The frame is fixed for the step and kept with the element's sweep (`Sweep.frame`), so the scan, the passes and the commit all use the same one.
  - On an affine slope every element's frame would be the slope's own, so the code keeps the world frame `Frame::of` and its closed forms. Uniform slopes and flat snow are bit-identical to stage 2. `COL_ELEM_FRAME=1` forces per-element frames on a plane, as a check.
- **A vertex's depth along n_e and its anchor.** These come from a Newton solve for where the line through the vertex along n_e meets the surface (`Frame::plan_depth_from`). This is exact on any height field. Each solve starts from the guess's own solution, shifted by the vertex's height change, and stops at 1 nm.
- **The columns.** A column's frame position is R_e·(s − o), with the anchor's own height (z′ is no longer 0). Its depth against the face's plane is therefore exact. A face is still rasterized on the plan grid through its vertices' anchors. On curved terrain that map is not affine. The mapped triangle's edges are chords, off by about κL²/8 (nanometres for a face of centimetres on the suite's sharpest curvature), so the columns along an edge can fall to the neighbouring face.
- **The sweep.** A swept quad's corners are at their anchors and depths along n_e. A candidate column is inverted in the frame's plane at the column's own anchor (bilinear over the frame corners), not in plan.
- **The patches.** A patch is written at its anchors with plan height z₀(p) − d, where d is the depth along n_e. A later settle reads z₀ − z at a column's plan centre, which gives the depth along the normal it was swept with, to κL²/8 across a patch of millimetres (below a micrometre). That meets the design's "a patch carries its frame": the settle reads only that depth.
- **The wet points.** Crossings are found in the frame and interpolated in plan. The slack for the surface's curvature between two vertices is κl²/6.
- **Also built.** `Terrain::height_gradient` (one B-spline lookup, or one sincos per wave, bit-identical to the separate calls) and `det::sincos`.
- **Not in the frame:** the coarse blocks, as before.
  - **Standing (2026-12-16):** they are now in the frame (below, "The coarse blocks in the frame").

**Check 1: per-element frames on a plane equal stage 2.** On the steep bench, terrain frame, `COL_ELEM_FRAME=1` exercises every curved path (Newton depths, anchor heights, the frame-plane inversion) on a plane where the answer is known. All 27 rows are identical to the slope frame's closed forms, to the printed digit, except one: the 45° Stuben skid ends at 13.360 m/s against 13.355. This covers 12 holds, 3 runs, 6 sideslips and 6 skids at 15–60°, on Stuben and hard snow, drift and depth included. The one difference is the 1 nm Newton stop against the closed form, grown through a skid. The cost is about the same.

**Check 2: the curved scenarios.** The perfsuite's roller, dip and wave scenarios (14 scenarios, `SET=all`), with vertical columns (`NORMAL=0`) and with normal columns.

| Scenario | vertical columns | normal columns |
|---|---|---|
| carriage, roller 0.15 m, 6 m/s | stays on (catalogue 10.05 pass), peak 1.3 W | same |
| carriage, roller 0.15 m, 11 m/s | air 0.60 s (pass), peak 3.1 W, 9.8 m/s | air 0.61 s (pass), same |
| carriage, dip, 7 m/s | peak 1.58 W (catalogue 10.06 pass) | 1.58 W (pass) |
| carriage, roller 0.4 m, 20 m/s | air 2.08 s, heading +15°, 15 solves retried, peak 8.4 W | air 1.67 s, heading +12°, 16 retried, peak 8.2 W |
| skier, roller 0.15 m, 6 / 11 m/s | air 0.00 / 0.16 s (pass) | same |
| skier, dip, 7 m/s | peak 1.62 W (pass) | same |
| skier, roller 0.4 m, 20 m/s, absorbing / stiff | air 0.69 / 0.70 s (set 11.13 pass), the stiff one falls at 1.25 s | same |
| carve on 5 mm waves, 15 m/s | R 22.3 m, slip +0.07° | same |
| carve on 5 mm waves, 30 m/s | R 38.9 m, slip +3.06°, 0 retried | R 39.1 m, slip +3.48°, 1 retried |
| carve on 15 mm waves, 15 m/s | R 23.2 m, slip 0.00° | spins out, slip −57.9° |
| carves over the rollers | flagged (airborne: no steady carve to read) | same |
| catalogue checks | 7 pass, 0 fail | 7 pass, 0 fail |

**Check 3: which differences are chaos.** Two rows moved. Each was re-run with the whole rig moved sideways by 0–0.6 mm against the column grid (`DY`), in both column types.
- **The carve on 15 mm waves:**

  | edge | vertical columns hold | normal columns hold |
  |---|---|---|
  | 35° (offsets 0–0.6 mm) | 6 of 12 | 2 of 12 |
  | 40° (0–0.5 mm) | 3 of 6 | 2 of 6 |
  | 45° (0–0.5 mm) | 5 of 6 | 5 of 6 |

  Every run that fails spins out to a slip of 52–78°, in both. So the scenario is at the grip limit in both, and sub-millimetre offsets decide it. Vertical columns' clean result at offset 0 was one draw. The 6/12 against 2/12 at 35° is weak evidence of a bias (p ≈ 0.1), and it vanishes at 45°. The waves' slope is at most 2°, which changes an edged column's work by up to 2.5 % (0014 Open 1). That is the size of change that tips a case at the limit.
- **The rigid carriage over the 0.4 m roller:** under the offsets, vertical columns give an air of 1.78–2.08 s and a heading change of 0–19°, and normal columns 1.67–2.03 s and 4–14°. A rigid ski landing from 2 s of air at 20 m/s bounces, and the bounce is chaotic. The change is inside that scatter.

**Check 4: a rollover from 30° into 50°.** `steep rollover`: a carriage runs flat down the fall line at 6 m/s, from 30° over a rollover into 50°. The terrain is a B-spline field at 0.1 m, with the angle blended by a smoothstep over 6 m. It runs over 2 s, to 16.7 m down. Normal and vertical columns give:
- the end speed: 18.381 m/s on Stuben and 18.383 m/s on hard snow, in both;
- the mean snow force on hard snow: 257.5 N in both;
- no retried solves in either.

The largest change in the snow force in one step, on hard snow, is 63 N with normal columns and 64 N with vertical ones. It comes at u ≈ 7.8 m, at a touchdown. Past the crest v²/R exceeds g·cos θ, so the ski leaves the snow briefly, which is physical. A flat run is a weak test of the column type: on uniform slopes, vertical columns changed a flat run's glide by nothing and its depth by at most 0.1 mm (stage 1). What the rollover shows is that the per-element frames run smoothly through a 20° turn of the normal, with no jumps and no retries.

**Cost.** One thread, best of 3, ms a step:

| scenario | vertical | normal |
|---|---|---|
| carve on 5 mm waves, 15 m/s | 6.65 | 7.62 (+15 %) |
| carve over the 0.4 m roller | 4.43 | 4.82 (+9 %) |
| carriage through the dip | 34.1 | 39.1 (+15 %) |

- In instructions (callgrind, the 5 mm carve, 0.1 s): 20.59 G vertical, 23.26 G normal (+13 %). The first working version took 26.10 G (+27 %).
- **The cuts:**
  - the scan's vertex solves are kept with the sweep, and the first pass reuses them when its guess vertex is bit-identical;
  - each Newton solve starts from the guess's solution and stops at 1 nm;
  - height and gradient come from one lookup, and sin and cos from one call.
- The Newton solves are now 11.6 % of the instructions, about 4.6 million of them over the 0.1 s (about 580 instructions each).

**Readings:**
- On a plane the curved code gives the stage-2 answer, so its pieces are right where the answer is known.
- On the suite's curved terrain the catalogue's crest, dip and absorption checks pass with the same readings. Two rows move, and both move within their own chaos, measured.
- The game's height-field terrain gets normal columns once it merges `main`. That costs about 10–15 % in the contact.
- **Not measured: an exact reference on curved terrain.** There is none: tilted gravity is exact only on a plane. Check 1 tests the code paths, and checks 2–4 test the behaviour.

## The coarse blocks in the frame (2026-12-16)
**What was built.** The coarse blocks (0010, `ColumnSettings::coarse`) run in the frame, on uniform slopes and curved terrain.
- A block's sampled column and, at the commit, each of its columns take their frame positions, as fine columns do (`Frame::column`).
- The stride test, |∇d|·k·c ≤ d_max/N, is unchanged. It reads the depth's gradient over the plan grid. On a plane the depth along n is linear in plan, and on curved terrain it departs from linear by the same κL² bound the fine rows use.
- Off by default, as before, and golden is identical.

**Check: uniform slopes.** The steep bench's fall-line runs (a flat base, where blocks apply), with k = 5, ms a step on one thread:

| run | reference, no blocks → blocks | terrain frame, no blocks → blocks | μ | depth against the reference with blocks |
|---|---|---|---|---|
| 15° | 25.9 → 14.8 | 24.5 → 16.0 | 0.040 in all four | −0.001 mm |
| 30° | 24.2 → 14.0 | 21.0 → 12.1 | 0.040 | −0.003 mm |
| 45° | 29.1 → 14.5 | 19.0 → 11.1 | 0.040 | +0.003 mm |

**Check: curved terrain.** The perfsuite's roller, dip and wave scenarios, normal columns, with no blocks and with k = 5. Each pass ran alone, threads auto, ms a step:

| scenario | no blocks | blocks | readings |
|---|---|---|---|
| carriage, roller 0.15 m, 6 / 11 m/s | 10.6 / 11.4 | 7.8 / 7.6 | the same; air 0.61 → 0.59 s |
| carriage, dip | 10.1 | 7.4 | peak 1.58 W, the same |
| carriage, roller 0.4 m | 8.4 | 5.8 | air 1.67 → 1.70 s (its chaos, check 3 above) |
| skier, roller 0.15 m, 6 / 11 m/s | 20.3 / 19.7 | 13.9 / 14.2 | the same |
| skier, dip | 19.3 | 13.6 | the same |
| skier, roller 0.4 m, absorbing / stiff | 19.2 / 12.1 | 14.2 / 7.6 | the same |
| carves on waves | 2.6–4.7 | 2.4–5.3 | the 30 m/s carve's slip 3.48° → 2.62°; the 15 mm one spins out in both |
| whole set | mean RT 5.31, worst frame 55.0 | mean RT 3.94, worst frame 27.8 | catalogue 7 pass, 0 fail in both |

- Vertical columns with blocks run at mean RT 3.70. With blocks, normal columns on curved terrain cost less than vertical columns did without them (5.07).
- The 30 m/s wave carve's slip moves the same way with vertical columns (3.06° → 3.37°). It is a carve at 1 ms steps with retries, and it moves by a few tenths of a degree with any change of discretization.

**The whole suite with blocks** (`SET=all T=3`, k = 5, against the replay run of e536acf without blocks). This is the comparison 0010 left open, the skier set and the other snows included:
- **Unchanged:** 60 of 90 lines read the same.
- **The last digit:** the driven carves and skids, the holds and the hockey stops on ice and on a slope. Examples: R_path 22.6 → 22.5 m; the 30° sideslip's drift 3631 → 3659 mm (0.8 %).
- **Within their own chaos:**
  - the free skids and the traverse that spins: heading 101° → 96°, 110° → 112°;
  - the unheld hockey stop on Stuben: 2.8 → 3.2 m/s at the end;
  - the carves that spin out on the waves and over the 0.4 m roller;
  - the rigid carriage's air.
- **The catalogue:** 34 pass and 4 fail, against 33 and 5. The one that flips is 3.11, the skier's carve with air drag, at its band's edge: R_path 21.3 → 21.8 m against a lower end of 21.7 m. A detector, not a result.
- **Cost:** mean RT 2.70 → 2.18. The stands on soft, groomed, Stuben and hard snow halve. One frame is worse: the carve over the 0.4 m roller crash-lands spun out in both (slip 41° and 73°), with 33 and 45 retries, and its worst frame goes from RT 29.6 to 84.3. Without it, the worst frame falls from 58.9 to 27.1.
- **Against turning it on:**
  - The soft new-snow stand (fsoft) reads the same, but needs 4.35 Newton iterations and 2.27 line searches a step, against 2.52 and 0.30.
  - **A gap not tested:** a block reads one column's memory for all k² columns, and its stride test looks only at the face's depth, not at how the memory varies across the block. A flat base crossing an old track's edge (moguls, a second pass, the game's tracked-out snow) samples that edge instead of resolving it. No scenario in the suite has a flat ski crossing an old track.
  - So `coarse` stays off by default. Turning it on needs a memory-spread test in the stride decision, a scenario that crosses an old track, and the soft-snow iterations understood.
  - **Standing (2026-12-16, later):** all three were done the same day, and the blocks are now on by default (below).

## The memory test and the default (2026-12-16)
**What was built.**
- **The memory test.** Before a block's column stands for the block, every column of the block is read. If their onsets (δ_p plus the Kelvin strain) spread wider than d_max/`coarse_res`, the block goes column by column, as a block holding a column swept this step already did. It is the same tolerance the stride test puts on the face's depth. `COL_SPREAD=0` skips the test, to compare.
- **An old track to cross** (perfsuite `TRACK`, mm). It stamps a band of memory 70 mm wide at 30° across the launch line, 1.2 m ahead of the body, inside the memory's reach.
- **The lattice on the unmoved grid.** The blocks are cut by (i + m) mod k, where m is the columns the origin has moved in all (`Columns::moved`). Before, they were cut by i mod k. An origin shift moves whole tiles of 64 columns, which are never a multiple of 5, so every shift re-cut the snow into different blocks.
- **Ties rounded up.** A block's evaluated column is its centroid rounded with floor(x + ½), not `round`, which breaks ties away from zero and so differently on either side of the origin.
- The last two are origin-invariance bugs in the blocks as built in c8cfa2c. They were found when turning the blocks on failed the moved-origin test (`bench/tests/origin.rs`) by 0.84 µm and 2·10⁻⁵ of the load, where it must hold to roundoff. With both fixed it passes.

**Check: crossing an old track.** A flat ski at 10 m/s down 15° (Stuben), across a track 0.5 mm deep. The table gives the largest difference from the run without blocks over the run (carriage height):

| | without the track | with the track |
|---|---|---|
| the track's own effect (no blocks, track against none) | | −150 to +105 µm in height, ±29 mm/s vertical |
| blocks without the memory test | 2.36 µm | 2.67 µm |
| blocks with it | 2.19 µm | 2.26 µm |

- The carriage drops into the track and rebounds. Blocks follow that response to 2–3 µm either way, about their difference without a track.
- Without the test, a block sampled at a track edge adds about 0.5 µm. The test removes it.

**Check: the soft new-snow stand.** Unchecked blocks needed 4.35 Newton iterations and 2.27 line searches a step. With the memory test it needs 2.53 and 0.35, the same as with no blocks (2.52 and 0.30). That earlier trouble was a block reading one column's memory for columns that did not match it.

**Check: the whole suite** (`SET=all T=3`, k = 5 with the memory test and N = 8, against e536acf's replay run without blocks):
- **Unchanged:** 53 of 84 lines read the same.
- **The last digit, or within their chaos:** the rest, as with unchecked blocks above.
- **The catalogue:** 34 pass and 4 fail. The one that flips is 3.11 at its band's edge (R_path 21.3 → 22.1 m).
- **Summed step cost over the suite** (threads auto): 397.8 ms with no blocks, 345.0 with checked blocks, 313.4 with unchecked ones.
  - On one thread, checked and unchecked blocks cost the same on edged skids and carves, where blocks hardly apply (10.32 / 10.13 ms against 10.32 / 10.14). Differences of 15–37 % seen there at threads auto were noise.
  - On a flat ski the test costs 14–18 % over unchecked blocks (one thread). The straight glide runs at 16.3 ms a step against 27.4 without blocks.

**The reference tier, and the tolerance.** With the blocks on, the reference tier matched its recorded values except one: the 60° column machining at 0.25 mm, F_c/N 1.786 → 1.801.
- There a face tilted 30° lies 4.4 mm deep. The tolerance d_max/8 (0.55 mm) let it take blocks of 3 columns, and the sampling at its contact line moved the force by 0.8 %, with no saving.
- **Not a principled bound:** the law's elastic range. δ_e = σ_b/k_e is 0.4 mm on Federolf's average piste and 0 for a law with no onset, so it is no scale to bound a block by.
- **The bound kept:** N is a numerical tolerance. It is tightened until the converged readings stop moving: at N = 12 the machining reads 1.786 again at every angle.
  - The flat runs cost within 1–5 % of what they did at N = 8 (one thread: straight 17.61 → 17.73 ms, the Stuben stand 14.98 → 15.19, the glide-out 15.30 → 16.01).
  - Their readings are the same.
- `coarse_res` is now 12.
- (The statistic "columns in contact" counted all of a block's columns. It now counts them only when the block's column is in contact, as for a single column; that changes no force.)

**The default.** `coarse` is now 5 and `coarse_res` 12, with the memory test always on.
- **What moved:**
  - golden's carve, skid and skier digests, with every printed reading the same (the skid's load 961 → 962 N). The 12° rig takes no blocks at N = 12 and keeps its digest.
  - the replays.
- **Unchanged:** the native/WASM digest (88c73c2d810970c2: that world takes no blocks).
- **The reference tier** matches its recorded values, the machining exactly. Elsewhere the last digit moves:
  - the 170 N hold's drift 1.756 / 1.708 → 1.744 / 1.700 mm;
  - the rig skid 12.91 / 12.71 / 12.26 → 12.92 / 12.72 / 12.27 m/s²;
  - a skid's R_path 318.3 → 318.7 m;
  - a carve's slip −0.09° → −0.08°.
- **Still open:** a moving flat ski needs more Newton iterations with blocks (2.2 → 3.6 on the straight glide). This is the step-to-step jitter of a 2.5 mm resolution (0010, "Why it is 2×"). It costs time, but it changes no reading the suite takes.
  - **Standing (2026-12-16):** its cause is now measured, and it is not a 2.5 mm resolution as such: it is blocks straddling the column law's contact corner (below, "The blocks' Newton penalty"). It stays open, with no fix that pays.

## The blocks' Newton penalty (2026-12-16)
**The question.** With blocks, a gliding flat ski needs 3.6 Newton iterations a step against 2.2 (the straight glide down 15°, Stuben, 10 → 18.6 m/s). The step still costs less (16.8 ms against 23.9 on one thread), but the extra iteration takes back part of the saving.

**What it is.**
- Newton contracts at the same rate with blocks, about 10³ an iteration. What differs is where it starts: the residual at the step's guess is 15–20 times larger (1.5·10⁻³ against 9·10⁻⁵ at step 600). So one more iteration is needed.
- The snow load jitters from step to step. The rms of its second difference is 0.82 N with blocks against 0.029 N without, on a load of 446 N.
- **The cause is the column law's corners.** A ski gliding on firm snow sinks about as far as the law's elastic range (δ_e ≈ 0.4 mm). Under the tail, the columns ride the forebody's track a fraction of a millimetre past their onset. A block's columns spread over about ±d_max/12 ≈ 0.4 mm in depth past onset, so 25 columns straddle the contact corner while one column's depth and state stand for them all. The block's force is then all or nothing across the corner. The ski crosses about 10 columns of the lattice a step, so which blocks straddle changes every step.
- **Measured per block** at the recording pass, against the exact sum over its columns (rms over 14 million blocks): the error is 2.6 % of the block's force.
  - Blocks straddling the contact corner are 6 % of blocks and carry 70 % of the squared error.
  - Taking each column's own depth with the block's mean state is worse, 6.6 %. The onsets vary across the contact boundary column by column, not smoothly.

**What was tried**, on the glide (T = 1.5 s, one thread; none kept):

| | iterations | load jitter (N) | ms/step |
|---|---|---|---|
| no blocks | 2.18 | 0.029 | 21.5–23.9 |
| blocks (the default) | 3.61 | 0.82 | 16.2–16.9 |
| the block's depth and moment arm at its centroid | 3.54 | | 16.2 |
| and its columns' mean state | 3.45 | | 18.0 |
| only full blocks (partial ones column by column) | 3.45 | 0.68 | 22.1 |
| blocks straddling contact go column by column | 2.65 | 0.057 | 20.2 |
| blocks straddling contact or the yield corner go column by column | 2.33 | 0.028 | 20.1 |
| that, with the centroid and the mean state | 1.96 | 0.020 | 20.4 |
| the law's mean over the block's spread of depth past onset (exact on the reload line, the trapezoid past the yield corner) | 3.57 | 0.47 | 17.8 |

- Sending the straddling blocks column by column removes the jitter, but it costs what the blocks save. Those blocks are 15 % of blocks and hold about three times as many columns as the coarse blocks evaluate.
- A smooth rule (the law's mean over the block's spread) only halves the jitter. The onsets do not spread uniformly, as that rule assumes.
- So the penalty is the price of sampling the contact boundary coarsely, and the only remedy found is to resolve it. The blocks stay as they are: the glide costs 16–17 ms a step with them, against 21.5–24 without.

**The commit.** With blocks, the commit costs 4.3–4.6 ms a step against 1.6 without (`POOLSTAT`). It visits every column of every block. It must: under the series element, every loaded column's Kelvin strain moves every step.
- Two cuts measured no change in wall time (three alternating runs each, within ±10 % noise), and were not kept:
  - skipping the crossing solve for a column short of the yield corner's least depth;
  - walking a block's mask without division.

**The replays** (0e85d52 against e536acf, threads auto):
- **The catalogue reads the same:** 33 pass and 5 fail (S7 ×3, 3.11, 9.03). 3.11's R_path moves 21.3 → 21.6 m.
- **Cost:** the summed step cost is 370.8 → 329.7 ms.
  - Flat and standing runs are 20–46 % cheaper.
  - Edged carves read 0–40 % dearer. One-thread checks put that down to noise: the 35° carve on average Federolf snow costs 4.98 against 5.03 ms, the 170 N hold 3.27 against 3.28.
- **The roller400 carve's worst frame** rose from 29.6 to 142 times real time. That is the carriage tumbling off the roller, with retries 33 → 66 over 3 s on one thread. Swept over four lateral offsets of the rig (DY 0, 0.3, 0.7 and 1.3 mm, one thread):
  - retries read 33 / 48 / 32 / 43 without blocks and 66 / 48 / 62 / 37 with them;
  - the worst frame reads 117–383 times real time without blocks and 200–433 with them.
  - Across the suite the retries move both ways: the free roller400 16 → 10, wave15 11 → 3, wave5 at 30 m/s 6 → 21.
  - So blocks may add some retries to a legless carriage's tumbling landings, within a wide scatter. The skier on legs shows none: its roller400 worst frame went 58.9 → 32.9.

## Stage 4: the plan cell along the fall line (2026-12-16)
**The problem.** The column grid is laid out in plan. On a slope α its columns lie c/cos α apart in the snow along the fall line (1.41c at 45°, 2c at 60°, 2.9c at 70°). On a traverse that is the direction across the held edge, the one the edge's strip needs resolved (0010: about 0.5 mm on firm snow).

**What was built.**
- `Snowpack::plan_cell(α)` = `column_cell()`·cos α: the plan cell that keeps the snow's own cell along the fall line, and is finer by cos α across it.
- `Terrain::max_slope()`: a bound on the steepest slope anywhere, the atan of a bound on |∇z₀|.
  - For a plane with waves it is the plane's grade plus each wave's amplitude times its wavenumber.
  - For a height field (`HeightField::grade_bound`) it is the largest control-point differences along x and y over the spacing. The B-spline's gradient components are convex combinations of those.
- **One grid serves a world,** so the world's steepest snow sets the cell. That is `max_slope`, or the steepest slope the world holds snow on, where its terrain is steeper (a cliff band would drive the cell toward zero). The world builder chooses; the physics gives the rule.
- **The benches use it.**
  - `steep` lays the terrain frame out at c·cos α by default; `TCELL` sets the plan cell itself.
  - `perfsuite` takes `plan_cell` at the terrain's steepest by default. Its curved terrain is gentle: the roller400 and the dip reach about 13°, the roller150 6° and the waves 1–2°, so their cells refine by 0.5–2.5 %. `CELL` still sets the plan cell.
- **The steep bench gained 70° cases** (holds at e75, a sideslip and a skid at e50) and a 60° fall-line run.
- **What moved:** the replays of perfsuite's curved terrain, from the finer cell. The catalogue reads the same (33 pass, 5 fail), and so do the smooth rows (crest, dip, absorption, the roller150 carve). The chaotic ones moved within their scatter: the rigid carriage over the 0.4 m roller, and the carves on waves at their grip limit. Golden, the identity digest and the reference tier do not use these defaults.

**Check: the whole steep bench at the matched cell** (`steep`, threads auto; reference against terrain frame; drift in mm, μ, or a skid's final speed in m/s):

| Scenario | grav | terrain | Δz mm |
|---|---|---|---|
| hold 15° e30, Stuben / hard | 1.530 / 1.631 | 1.533 / 1.670 | −0.006 / −0.006 |
| hold 30° e35, Stuben / hard | 3.939 / 4.003 | 3.918 / 3.985 | −0.001 / −0.103 |
| hold 30° e45, Stuben / hard | 2.474 / 2.533 | 2.467 / 2.411 | 0.001 / 0.049 |
| hold 45° e50, Stuben / hard | 2.504 / 26.85 | 2.466 / 102.2 | −0.002 / 0.165 |
| hold 45° e60, Stuben / hard | 0.277 / 2.380 | 0.283 / 3.289 | 0.007 / −0.016 |
| hold 60° e65, Stuben / hard (slides) | 3.701 / 511.0 | 3.648 / 730.2 | −0.012 / −0.187 |
| hold 70° e75, Stuben / hard (slides) | 20.84 / 2466 | 21.07 / 2574 | −0.015 / 0.169 |
| run 15° / 30° / 45° / 60°, Stuben | μ 0.040 each | μ 0.040 each | ≤ 0.001 |
| sideslip 30° e20, Stuben / hard | 428.5 / 593.8 | 431.2 / 592.5 | −0.008 / −0.053 |
| skid 30° e20, Stuben / hard | 11.66 / 11.61 | 11.61 / 11.69 | −0.054 / −0.076 |
| sideslip 45° e30, Stuben / hard | 1556 / 2369 | 1544 / 2381 | 0.038 / −0.459 |
| skid 45° e30, Stuben / hard | 13.30 / 13.13 | 13.53 / 13.36 | 0.090 / 0.118 |
| sideslip 60° e40, Stuben / hard | 3039 / 3994 | 3008 / 4027 | 0.048 / 0.046 |
| skid 60° e40, Stuben / hard | 15.05 / 14.67 | 15.37 / 15.77 | 0.032 / 0.353 |
| sideslip 70° e50, Stuben / hard | 3932 / 5152 | 3925 / 5163 | 0.052 / 0.167 |
| skid 70° e50, Stuben / hard | 16.03 / 15.87 | 16.22 / 15.98 | −0.042 / 0.022 |

- **The rollover** (30° into 50°) at the plan cell for 50°: no extra solves on either snow. The largest one-step change in the snow force is 8.7 N on Stuben and 56.6 N on hard snow, against a mean of 263 N.
- **On Stuben every reading agrees** with the reference at every angle up to 70°: holds within 0.06 mm of drift (1 % at 70°), slides within 1 %, skids within 2 %, μ exact, depth within 0.1 mm.
- **On hard snow, three cases disagree:** the 45° e50 hold (27 against 102 mm), the 60° e65 slide (511 against 730 mm) and the 60° skid (14.67 against 15.77 m/s). All three are near the grip limit.

**Check: those three at finer cells** (one thread; the snow's cell, which the terrain frame lays out at c·cos α):

| Scenario | grav 0.5 / 0.35 / 0.25 / 0.2 mm | terrain 0.5 / 0.25 mm |
|---|---|---|
| skid 60° e40, hard (m/s) | 14.67 / 15.11 / 15.40 / 15.64 | 15.77 / 15.70 |
| hold 45° e50, hard (drift mm) | 26.9 / – / 66.8 / 55.4 | 102.2 / 64.1 |
| hold 60° e65, hard (drift mm) | 511 / – / 720 / – | 730 / 586 |

- **The reference is not converged at 0.5 mm in these cases.** The skid rises 7 % from 0.5 to 0.2 mm, and the hold's drift moves by 2×. At a common finer cell the frames meet: the skid 15.64 against 15.70, the hold 66.8 against 64.1.
- **The terrain frame at the matched cell is finer than the reference across the fall line,** and it already reads the skid near its converged value.
- **The 60° slide** stays within both frames' scatter: 511–741 mm in the reference over 0.25–0.55 mm (with check 3's), 586–730 in the terrain frame.
- So the differences are hard snow's cell dependence near the grip limit, which both frames share (0010's cell study found ice unconverged even at 0.5 mm). They are not the frame.
- **Not done:** pinning that limit (a cell study of hard snow near the grip limit). It is 0010's open question, not this decision's.

**Cost.** On the slope itself, at c·cos α the terrain frame costs 1.1–2.3× the reference (threads auto). A flat ski running down a 60° fall line costs 9.6 against 4.7 ms a step: the ski's plan footprint shrinks by cos α, so the columns under it grow by 1/cos α, not 1/cos² α.

The price is on the world's gentle parts: one grid serves the world, so its groomers run at the chutes' cell. Flat terrain at the plan cells for α = 0 / 45 / 60 / 70° (0.5 / 0.354 / 0.25 / 0.171 mm, Stuben, one thread), in ms per step:

| Scenario | 0° | 45° | 60° | 70° |
|---|---|---|---|---|
| carve v15 e35 | 5.26 | 6.66 | 11.43 | 22.55 |
| skid v10 slip45 e35 | 17.47 | 25.95 | 44.61 | 104.4 |
| flat glide v10 down 15° (tilted gravity) | 18.52 | 33.67 | 71.29 | 130.4 |
| flat stand | 20.09 | 38.25 | 62.80 | 130.3 |

- The readings do not move (R_path 22.2 m, drag 0.588): Stuben is converged at 0.5 mm, and the finer cell buys nothing there.
- The cost grows close to 1/cos² α. The coarse blocks do not absorb it under a flat base, because the recording pass and the commit still visit every column.
- **For the game:** a world with 45° chutes costs 1.3–1.9× on its gentle parts, one with 60° chutes 2–4×. If that is too much, the remedy is a grid with its cell set per region (tiles at the cell their terrain needs). That is not built: a ski crossing between tiles of different cells would need rasterizing at both.

## Not changed by this
- The terrain is a height field, so it holds any slope below vertical but no overhanging terrain (cornices, spines that curl over).
- Gravity's stress in the snow itself is still ignored. That is right at ski scale, and it is the same assumption the tilted-gravity benches rest on.
- Sluff, slab release and the snowpack's stability on steep slopes are not in the contact. Sluff is part of 0021's open spray and sluff work.
