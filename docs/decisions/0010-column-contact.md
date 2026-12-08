# 0010 — Contact summed over the snow's own columns

**Status:** implemented 2026-12-08 on branch `claude/column-contact` (`core/src/ski/columns.rs`, `core/src/snow/columns.rs`). Benches select it with `CONTACT=columns`. `SkiContact` (0002, 0003, 0009) stays the default until the gates are re-run and this decision is accepted.

## Problem
The station contact integrates the column work along the ski's faces against the plastic memory (0009). Three things kept it from the goal:
- **Cost.** One ski at 35° on the cornering bench takes 60.6 ms per 2 ms step, about 30× slower than real time.
- **Memory gradients in the force.** The face force includes ψ_p·∇δ_p, so any seam in the memory field is a force jump. Halos (0009) and the step sweep's bridge switches (0003 c) are both instances, and the bridge switches still cause Newton retries.
- **A forward-support artifact** (`contactcmp`, 2026-12-08). At fixed depth in steady straight motion, the stations keep ~5 % of their static support at any h ≤ 2 ms. Each station lands in its own slab imprint, which leads it by 20 mm. Columns, which only ride on what the forebody crushed, keep ~47 %; about half is the expected answer.

## Design
**Columns.** The snow is a grid of vertical columns of side c (`COLUMN_CELL` 0.25 mm). Each holds one number, its plastic sinkage δ_p. Columns live in 64×64 tiles that exist only where something touched the snow.
- A tile is forgotten once it lies farther than the reach (binding to farther ski end) from the convex hull, in plan, of the skis' outlines at this step and the previous one. For two skis the hull is about a ski length by the stance. Seen from the skis, snow moves through it in a straight line while they translate, so the hull alone covers a sideslip at any speed; the reach covers a pivot about the binding and sliding back. The rule is in distance, not time, so the memory held does not grow with speed (at 8 m/s one ski holds 78 tiles; the 2 s rule it replaces held 413, and at 40 m/s it would have held about 2 000). The memory exists so that the same ski's tail and the other ski feel what passed moments earlier. Tracks from earlier runs are out of scope (user direction, 2026-12-08).

**The ski's underside.** Cross-sections ("rings", 22 vertices) every `ring_spacing` = 10 mm along each rod element, from the same station map as the station contact. Consecutive rings are joined by flat triangles (each quad between rings is split in two). One force term per element.

**The work and the force.** Π = c²·Σ ψ(δ_i, δ_p,i) over columns, with δ_i the snow surface's height over column i's centre minus the ski's underside there. The columns do not move, so −∂Π/∂pose acts through the ski's surface only:
- each column pushes along its triangle's normal, scaled to plan area (n/|n_z|);
- the push is shared among the triangle's three vertices by barycentric weights;
- the vertex forces are summed into a force and moment per ring, and each ring's 6×12 pose Jacobian maps them onto the element's two nodes.

The memory enters only as values at column centres, never as a gradient. A coarse or seamed memory costs accuracy, not smoothness.

**Step sweep.** A column that a lower crease passed over within the step has been crushed to the deepest point of the swept surface b, even if the ski has moved on (0003 c). Per column, the incremental potential with δ_p as internal variable gives, for b > δ, the elastic reload p = max(0, p_v(b) − k_e(b − δ)). The swept surface of each crease segment is the bilinear patch between its positions at the last commit and now.
- Which columns are swept, and where on their patch, is found once per step at the solver's initial guess (`begin_step`) and kept for the whole step, the commit included. Re-finding them at every evaluation made the force jump between Newton iterates.
- b itself is evaluated at the current pose, so it carries its derivatives.
- The variational ∂Π/∂b term is dropped. With it, machining held F_c/N at 0.85·tan Ψ at 30 steps; the patch's vertical "support" pushed the cutting face up. Without it, 0.958–0.966. The force of a swept column is therefore not exactly a gradient. Its Jacobian is still exact for the force as written.

**Friction.**
- One bristle per element at the centroid of face-normal pressure, as in the station contact.
- Crushing friction μ_c per triangle, on the crushing share of its columns' load (χ: the part of a column's sinkage past its crossing).

**Exact Jacobian without dual numbers per column.** Columns are evaluated in plain f64. Per triangle they add up S = (Σp, Σp·x, Σp·y) and the stiffness moments K = (Σk, Σk·x, Σk·y, Σk·x², Σk·xy, Σk·y²), with k = dp/dδ. The derivative of S follows exactly from the triangle's plane z = α + βx + γy: dS = −K·(dα, dβ, dγ) (`Moments::lift`). Only swept columns are evaluated with dual numbers. `coljac` gives a worst relative error of 1.2·10⁻⁵ against finite differences, which is the finite-difference noise.

**Crease filter: built, off by default.** A column centre near a crease of the section (base to bevel, base to sidewall) sees one face or the other depending on which side of the crease line it falls. As the crease moves across the grid, columns flip faces, which is lattice noise. The filter rounded each crease over one cell.
- It blunts the cutting edge. The pressure jumps across the crease (loaded side face, crushed base), and any filter that gives a straddling column one pressure spreads the side face's load over the base.
- The carving gates then stop converging in the cell: at 35°, R_path is 45.8 m at 0.5 mm and 29.9 m at 0.25 mm, against 24.2 m at 0.5, 0.25 and 0.125 mm unfiltered.
- Unfiltered point columns are unbiased on average.
- The proper fix, deferred: split a straddling column into per-face pieces, each with its own depth and pressure.

## Cost structure
Per step:
1. `begin_step`: the sweep scan, in parallel over elements.
2. Newton: each iteration evaluates every element once with derivatives (Dual<12>) and once in f64 at the line-search point.
3. The commit's evaluation, in parallel over elements.

Per element and pose:
- An **f64 pass** finds the lower triangles below the surface, scans their columns row by row, and stores each triangle's moments and its swept columns. It is cached by pose: the Jacobian evaluation at a line-search point and the commit reuse the residual's. The commit's key compares to roundoff, because the accepted state is rebuilt from a normalized quaternion.
- Over dual numbers, each ring in contact gets its pose as value + J·δq, where J is computed once per pose and δq is the nodes' increments. That is exact for first-order duals. Rings without contact get no dual geometry and no Jacobian.

| (35°, one ski, 4 threads) | ms per 2 ms step |
|---|---|
| station contact (0009 memory) | 60.6 |
| columns, first prototype (0.25 mm, strict tolerance, 6.4 Newton iterations per step) | 13 180 |
| columns 0.5 mm, before this pass | 7.6 |
| columns 0.5 mm now | 2.6 |
| columns 0.25 mm now | 4.0 |

Single-threaded at 0.5 mm the step costs ~4.4 ms:

| Part | ms | Share |
|---|---|---|
| f64 passes (~3.7 per step) | 1.6 | 37 % |
| dual-number parts | 1.0 | 22 % |
| sweep scan | 0.6 | 14 % |
| ring Jacobians | 0.6 | 13 % |
| setup | 0.4 | 9 % |
| commit | 0.15 | 3 % |

## Rules and priors changed (under the user's 2026-12-08 grant)
- **Newton tolerance as a physical quantity.** Benches run with `TOL=1e-4` on the velocity correction and the residual instead of 10⁻¹². Results agree with the strict tolerance at ~4× lower cost. The world default is unchanged.
- **The column cell is a resolution parameter.** Results must converge as it is halved. It is bounded below by the grain scale.
- **Memory is transient and local:** forgotten farther than the reach (binding to farther ski end, 1.13 m on the GS ski) from the hull of the skis' outlines. Replaced a 2 s timer, 2026-12-08: 127 tiles at 8 m/s instead of 413, the same results, independent of speed.
- **Performance is a gate.** The contact must fit real time for two skis on the target desktop.

## Results
**Fresh snow, static** (`contactcmp`, 6 mm deep):
- The vertical force agrees with the station contact within 1.6 %.
- The lateral force at the edge crease, exactly 0, shows lattice aliasing: +98 / −36 / +1.4 N at 0.5 / 0.25 / 0.125 mm.

**Machining** (`colmachining`, μ_c 0, 700 N/m), F_c/N in units of tan Ψ at cells 0.5 / 0.25 / 0.125 mm:

| Snow | 15° | 30° | 45° | 60° |
|---|---|---|---|---|
| Average piste | 0.974 / 0.976 / 0.972 | 0.914 / 0.980 / 0.969 | 0.880 / 0.929 / 0.962 | 0.907 / 0.944 / 0.941 |
| Hard piste | 0.887 / 0.916 / 0.935 | 0.788 / 0.922 / 0.937 | 0.833 / 0.870 / 0.921 | 0.851 / 0.880 / 0.881 |

**Cornering bench, Howe** (`cornering gs`, PITCH_FREE=1, V=8, F = −0.6·tan θ·m·g, 0.5 mm cells, T = 2 s, second half), R_path at h = 2 / 1 / 0.5 ms:

| θ | Howe | Columns | Slip | Station contact (HANDOFF, 2026-12-08) |
|---|---|---|---|---|
| 15° | 31.9 m | spins out: 10.5 / 10.5 / 10.8 | −50° | 40.0 m, drifts wide (ω/(v/R_e) 0.63) |
| 25° | 29.9 m | spins out: 14.1 / 14.1 / 13.4 | −36° | 30.2 m |
| 35° | 27.1 m | 24.2 / 23.7 / 23.2 | −0.1° | 26.6 m |
| 45° | 23.4 m | 22.9 / 22.8 / 22.2 | −0.2° | diverges in yaw at 2 mm memory cells |
| 55° | 19.0 m | 25.9 / 23.5 / 23.3 | −0.5° | diverges in yaw at 2 mm memory cells |

- At 35° the cell is converged: 24.2 m at 0.5, 0.25 and 0.125 mm. Ring spacing has no effect.
- The step size moves R_path by about 0.5 m per halving at 35° and 45°. At 55°, h = 2 ms is outside the converged range (3.2 Newton iterations per step); 1 and 0.5 ms agree.
- **15° and 25° spin out because the bench asks for more grip than the edge has, not because of yaw.** The snow must supply the centripetal force plus the push F, a lateral/vertical demand of v²/(gR) + 0.6·tan θ: 0.42 at 15° and 0.55 at 25° (V = 8, R ≈ 25 m), against tan θ = 0.27 and 0.47 that a face can hold, plus the provisional μ_c. At 35° it is 0.69 against 0.70, at the limit, which fits ω/(v/R_e) 0.89 there. With a demand the edge can meet (F = 0), the free-yaw ski carves (2026-12-08):

  | θ, V | R_path | R_e | ω/(v/R_e) | slip |
  |---|---|---|---|---|
  | 15°, 6 m/s | 25.6 m | 25.5 m | 0.99 | 0.03° |
  | 15°, 8 m/s | 25.4 m | 25.4 m | 1.00 | 0.02° |
  | 25°, 8 m/s | 24.2 m | 24.1 m | 1.00 | 0.06° |

  With yaw locked at the bench's F, the torque the snow fails to supply is −0.5 to −1.1 N·m at 15° and 25°. Skiers put 10–20 N·m of rotation moment through each hip and knee during an ordinary turn (Heinrich et al. 2022, 0.17–0.28 N·m/kg at 75 kg), so that torque would be imperceptible. The station contact drifts wide at 15° under the same F (R 40 m).

**Edge radius and ring spacing** (35°, as above, h = 2 ms), R_path:

| Edge radius | 0.5 mm cells | 0.25 mm cells |
|---|---|---|
| 0.015 mm (sharp) | 23.2 m | 23.2 m |
| 0.05 mm (normal, the GS ski's) | 24.2 m | 24.2 m |
| 0.2 mm (dull) | 34.8 m, ω/(v/R_e) 0.63 | 34.8 m |

- The trend is smooth and identical at both cells, so it is edge sharpness in the model, not lattice sampling, although the corner is smaller than a cell. It enters through the continuous parts: the swept depth along the corner's vertex lines and the face normals at the tip. A one-facet chamfer instead of the 8-facet rounding (a blunter tip) gave 25.3 m, which fits the trend.
- Ring spacing 10 / 20 / 40 mm: 24.2 / 24.2 / 24.2 m.

**High speed** (35°, F as above, 0.5 mm cells, T = 1 s). The step sweep used to be skipped for any vertex that moved more than 5 cm in a step (`MAX_SWEEP`), so above 25 m/s at h = 2 ms it switched off silently. With that cap, 30 and 40 m/s spun the ski the wrong way (R_path −279 and −628 m) and the 2 s memory held 11 000 and 24 000 tiles. The cap is gone from the column contact (a teleport calls `reset_history`):
- 40 m/s, h = 2 / 1 / 0.5 ms: R_path 36.1 / 36.9 / 37.6 m, slip −62.8 / −62.2 / −61.6°. It converges in h as at 8 m/s.
- 20, 30, 40 m/s are far past the carving limit at 35° (13.6 m/s), so the free-yaw ski skids sideways (slip −39 to −63°).
- **Cost explodes in a skid:** 105 ms per step at 40 m/s single-threaded, against 4.4 at 8 m/s, and 84 % of it is the sweep scan. Every lower vertex line sweeps a patch as wide as the sideways travel, and the 9 vertices of the rounded edge corner sweep nearly the same patch.

## Open
- **Howe gate demand.** Set the push so the lateral demand stays within the edge's hold (e.g. F = −m·(k·g·tan θ − v²/R) with k < 1) instead of F = −0.6·tan θ·m·g, which is infeasible below 30° and marginal at 35°. Report the locked-yaw torque next to Heinrich's joint moments.
- Per-face pieces for columns that straddle a crease (lattice noise at the edge).
- **Sweep scan cost in skids.** For a convex section that translates, only the silhouette vertices (where the adjacent faces' normals change sign against the motion) trace the bottom of the swept volume; the rest of it is the start pose (in memory) and the end pose (plain columns). Scanning only those should cut the scan by the number of lower vertices (~13 → 1–2 per strip) without changing results.
- **Edge sharpness:** the model's grip depends strongly on the steel edge radius (Results). Is the size of that dependence right? No data found yet on edge radius against grip or turn radius.
- Re-run the remaining 0008 gates (speed limit, static hold, halving) with columns, then decide whether columns become the default.
- The step-size trend at 35–45° (≈ 2 % per halving).
