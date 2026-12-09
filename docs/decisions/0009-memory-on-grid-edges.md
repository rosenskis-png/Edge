# 0009 — Plastic memory stored on shared grid edges

**Status:** implemented 2026-12-08 (`core/src/snow/memory.rs`). Replaces the 2 mm raster, detailed cells and halos of 0003 (results a and e).

**Standing (2026-12-09): superseded by 0010 and removed from the code** with the station contact (`core/src/snow/memory.rs` is in the archive branch named in docs/HANDOFF.md).

## Problem
The old memory had three layers:
- a 2 mm raster of node values;
- "detailed" cells with frozen corners and up to 4 exact facets, where an imprint kinked inside a cell;
- halos: each cell's field reached its neighbours tapered at `HALO_SLOPE` = 50, and the field was the max of all of them.

Neighbouring cells stored the same groove in different forms, so they disagreed on their shared border:
- exact facets next to raster chords;
- frozen corners next to live nodes;
- the facet cap acting in one cell only;
- kink lines the detail trigger missed (the plastic front at δ_e, crossings with older memory).

The halo turned a 1 mm disagreement into a ramp about 20 µm wide at slope 50. Under a loaded face, ψ_p·∇δ_p jumped by about 10⁴ N across it (CA settle: station 36, Δ 2.3·10⁴ N), and Newton stalled.

The halo is a penalty method for continuity, and `HALO_SLOPE` is its penalty constant. A stiff value makes Newton fail. A soft one widens fake walls that carry load, which is tuning toward an outcome (README stop rule). No value works.

## Design
Continuity is a property of borders, and two cells share each border. So the detail lives on the borders.

**Storage.**
- δ_p at the nodes of a square grid (2 mm in the game), in 64×64 tiles.
- On each grid edge, the 1-D piecewise-linear δ_p along it: its interior kinks (position s, value v).
- Each kink also keeps the unit direction d of the kink line through it.

**A cell's interior is a function of its four edges only.**
1. **Join.**
   - Kinks on different sides are paired into chords by direction. The score for chord direction u is |u×d_a| + |u×d_b|, and only mutual best partners are joined.
   - A kink whose best fit is a corner off its own side is joined to that corner. This covers a kink line through a node.
2. **Cut.**
   - The convex cell is split along each chord in turn.
   - Where chords cross, the crossing point is interpolated in a canonical order, so the result does not depend on the order in which kinks were stored.
3. **Fill.**
   - A face whose vertices are coplanar (within `planar_tol`, roundoff) is one plane, fitted by least squares.
   - Any other face is fanned from its vertices' mean.

Every piece boundary on the cell's border passes through that edge's kinks, and each piece is linear between consecutive border vertices. Both cells therefore reproduce the edge's own function: the field is continuous by construction, to roundoff. There are no halos.

**Imprint (stamp): δ_p ← max(δ_p, imprint) on every node and edge it reaches.** This is an exact 1-D operation.
- **Part.** A station's imprint is one part: the underside of its swept section (the max of its hull planes) mapped through the column law (`plastic_raw`). It is restricted to the station's slab (two lines across the ski) and the band its section swept (two lines along it).
- **Nodes.** A node takes the imprint of the parts whose region holds it.
- **Edges with both nodes held by one part.** The edge takes that part's exact imprint.
- **Edges with one node held.** The edge takes min(imprint, the chord between the new node values).
  - A slab's end therefore tapers within one cell, and adjacent stations join without a dip.
  - The model ski is a row of rigid slabs whose imprints step where slabs meet. The design review flagged that this step must be spread explicitly over one cell length, as the raster did; this rule does that.
- **New kinks** appear wherever the imprint's own kinks (edge, bevel, base, plastic front) or its crossing with older memory cross an edge. There is no rule for where to look, so the two kink types the old trigger missed come for free.
- **Stored direction of a new kink.**
  - At a slab end: the slab end's direction.
  - At an old kink that survives: its own direction.
  - Otherwise: the line where the two planes either side meet, i.e. perpendicular to the jump in ∇δ_p across the kink.

**Cap.** At most `KINKS_PER_EDGE` = 8 kinks per edge. Beyond that, the kink whose removal changes δ_p least (its distance off the chord of its neighbours) is dropped. Both cells see the same edge, so the loss is a smooth error, never a wall.

**Interface.** The contact asks for "plane at a point" and "kink lines along a segment", as before. The mesh's chords and fan lines are `GridLine`s, so piece ends move with the face exactly as grid crossings did. The column law, the integrator and the solver are unchanged.

## Exactness
- **Exact:** straight kink lines that do not meet inside a cell. This covers a groove narrower than a cell, oblique grooves, kink lines through a node, and several parallel lines (a track's groove and both of its edges). Tests check each case to 10⁻¹⁵ m.
- **Approximate:** kink lines that cross or end inside one cell, i.e. two tracks crossing within a cell, or a track's first or last imprint.
  - There the interior is a continuous guess.
  - Test: two steep V grooves (slope 1.5) crossing at 50°. The field is exact farther than 4 mm from the ridge crossing. The worst error within it is 0.21 mm (bound 0.3 mm), in the two cells the crossing occupies.
- **Small forgetting:** a rebuilt interior can sit slightly below what an imprint put there, inside a cell where lines cross. The error stays within that cell and has no jumps.

## The joining rule, and the "wobbly curve" question
A curved groove (a carved arc) is stored as a polyline: one kink per edge it crosses, joined by straight chords. The questions were whether this wobbles the way a 3-point curve does in a paint program, and whether some smoothing or a joining instruction is needed.

- **No wobble.**
  - Each kink is an exact sample of the true kink line on the edge, so the stored curve is a polyline inscribed in the true one.
  - Its error is the sagitta (2.8 mm)²/(8R) ≈ 0.1 µm at R = 10 m, against mm-deep grooves.
  - The direction changes by about 3·10⁻⁴ rad per cell.
  - A paint program's curve wobbles because it fits a smooth curve through points, and the fit overshoots. Straight chords cannot overshoot.
- **No curved joins.**
  - The contact integration is exact because δ_p is one plane between straight breakpoints, and the force is the exact gradient because those breakpoints are straight lines that move with the face.
  - A curved join would need a quadrature with its own error, and the Jacobian would lose its consistency (decision 0001).
- **The "middle point" is the stored direction.**
  - The extra point a 3-point curve uses to say which way the curve goes appears here as the direction each kink stores.
  - It is what makes joining unambiguous: two kinks are joined only if their directions agree with the chord between them.
- **No numerical smoothing.**
  - A smoothing pass would erase grooves and has no physical source, so the stop rule forbids it.
  - Physical changes of the memory are another matter: sintering, new snow, or the snow's own lateral relaxation. Each would enter as a model term with its own source, when one is found.
  - Rendering may smooth however it likes; that does not touch physics.
- **Where the many kinks really come from.**
  - Each time step imprints a straight, rotated copy of the ski's groove, and their max is a polyline that approximates the curved wall.
  - So the step size discretizes the curve, not the grid. At 1 ms and 8 m/s the steps are 8 mm apart. The step sweep (0003 c) bridges them within a step.

## Alternatives (from the design review)
- **Store each step's imprint and look it up through the grid.**
  - It is exact, but imprints step at slab ends, so those steps later sit under other slabs, and that needs a smoothing patch anyway.
  - Storage grows with steps × stations.
- **One triangulated surface for the whole slope.**
  - This is the standard in machining simulation, but robust mesh overlay is a project in itself.
  - This design is that idea with vertices confined to grid edges, so the grid doubles as the lookup index.
- **Finer raster.**
  - Gigabytes over a run.
  - It still misses hard-snow grooves.
  - The number of kink lines per face explodes.
- **Keep the halos, change `HALO_SLOPE`.** That is a penalty constant either way, as argued above.

## Constants
- **Removed:** `HALO_SLOPE`, `HALO_TOL`, `FACETS_PER_CELL`, `FACET_SAMPLES`, `FACET_TOL`, `FACET_SLOPE_TOL`, and the frozen corners.
- **Added:** `KINKS_PER_EDGE` = 8, a numerical assumption. It allows a track crossing an edge (edge, bevel, base, both plastic fronts) plus a few older kinks.
- **Roundoff tolerances:** `straight_tol` (a value on a chord) and `planar_tol` (a piece's vertices on one plane; it bounds the continuity error). Both are ~10⁻¹³ relative.

## Evidence (2026-12-08)
- **Unit tests** (`memory.rs`):
  - the field is continuous across cell borders to 10⁻¹³ m after 24 random overlapping grooves (> 3000 kinks), from either side;
  - each interval between breakpoints is one plane;
  - a groove narrower than a cell is exact, and a shallower copy adds no kinks;
  - an oblique groove is exact, and its ends taper within one cell;
  - crossing grooves are exact away from the crossing.
- **Sledge CA (0007):**
  - The settle passes (it failed at step 23 with halos) and the run proceeds.
  - The largest contact-force jumps in the retry log fall from 2.3·10⁴ N to 0.1–3 N.
- **Machining gate** (`STEPS=60 machining 700 crush`, every state and angle, cells 2 and 0.5 mm): within 0.004 F_c/N of the halo memory everywhere. The two cell sizes agree to 0.001.
- **Convergence** (`machining 700 conv`, groomed, 45°, frictionless): F_c/N 0.895 / 0.897 / 0.897 / 0.897 at 2 / 1 / 0.5 / 0.25 mm cells. The table at the top of 0003 predates the step sweep and no longer applies.
- **Cornering V=8, second half:**

  | Memory | R_path | ω/(v/R_e) | slip |
  |---|---|---|---|
  | Before the halo experiments | 28.3 m | 0.97 | not recorded |
  | With the halo experiments | 27.2 m | 0.87 | −0.14° |
  | Now | 27.6 m | 0.89 | −0.06° |

  The 0008 gates have not been re-run.
- **`settle_check`:** completes.
- **Skid rig:** the settle fails at step 64 with the old memory too, with last correction 1.1·10⁻⁷, barely above tolerance. It is not caused by this change.

## Open
- **GS sledge retries.**
  - First 400 run steps, μ_k 0.107:
    - this memory with the step sweep: 66 retried in half steps (64 and 7.7 Newton iterations per step without the fixed bridges);
    - this memory with `SWEEP=0`: none, 7.1 iterations per step;
    - the halo memory with the sweep: 20 retried, at 10.4 iterations per step and 2.6× the wall time per step.
  - The memory is not the cause. A plan diff at the failing iterates shows the station force continuous to 10⁻⁹ N with the plan held fixed; replanned, it jumps by 3–9 N because the sweep's bridge set changed.
  - A swept-hull edge coplanar with a face appears or vanishes at finite width, and the two representations of that floor (bridge plus crush flux, or memory plus the column law's crush work) give the same pressure but different ψ_p·G and flux.
  - This is the bridge issue the design review left on watch (0003 c). Removing the experimental fixed bridges does not change the count (64).
- **Cost.**
  - Memory takes about 45 % of the cornering bench's time.
  - There are about 22 pieces per cell with kinks, mostly fans where near-parallel lines failed to pair.
  - Better pairing of near-parallel lines would cut this.
