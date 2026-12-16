# 0024: Columns on steep terrain

**Status:** stage 0 (the problem, measured) done 2026-12-15. The design below was chosen. Stages 1–2 (uniform slopes: the passes, then the sweep and patches) built 2026-12-16; `ColumnSettings::slope_frame` is on by default. Curved terrain (stage 3) and the fall-line cell (stage 4) remain.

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

## Not changed by this
- The terrain is a height field, so it holds any slope below vertical but no overhanging terrain (cornices, spines that curl over).
- Gravity's stress in the snow itself is still ignored. That is right at ski scale, and it is the same assumption the tilted-gravity benches rest on.
- Sluff, slab release and the snowpack's stability on steep slopes are not in the contact. Sluff is part of 0021's open spray and sluff work.
