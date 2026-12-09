# 0012 — A floating origin

**Status:** implemented 2026-12-09 (`World::shift_origin`, `World::recentre`; test `bench/tests/origin.rs`). Off by default: the game sets `recentre`.

## Problem
Positions are f64 in one world frame. A coordinate's roundoff is an ulp of its size: 7·10⁻¹⁵ m at 45 m, 2.3·10⁻¹³ m at 2 km. Within a step the solver rebuilds every position as x = x̂ + γh·v. The stiff terms (the ski's beam joints, the bindings, the columns' depths) turn that roundoff into residual noise. The Newton correction then stalls at the noise floor and not at the solution.

Measured with the rig moved 2 km in x and y (`perfsuite` `ORIGIN=2000`, 4 threads), against the same runs at the origin:
- 15 m/s carve on stuben: 2.27 → 3.22 Newton iterations per step, line searches 0.01 → 0.50 per step. After the second iteration the residual sits at ≈ 10⁻⁶ instead of 10⁻⁸.
- 45 m/s skid: 1.77 → 2.28 iterations per step.
- Ice hold under 170 N: drift 3.04 → 6.37 mm in 1 s.
- R_path, slip, drag: unchanged to the printed digits.

A run of a few kilometres is ordinary for a ski game, and anything moving 10–20 % more expensive and noisier with distance from an arbitrary point is not physics. The velocity tolerance's roundoff floor (`ROUNDOFF_ULPS`, 0001) already grew with |x|. It kept the solve from failing but not from the extra iterations.

The patch inverse (`invert_bilinear`) had the same fault on its own scale. Its step test asked for 10⁻¹³ of a patch, below the roundoff of coordinates tens of metres out, so the calls ran all 20 iterations there. It now solves relative to a corner (0010, 2026-12-09 f).

## Design
- **Move the origin, not the arithmetic.** `World::shift_origin(p)` moves the frame's origin to p between steps. Every position the world keeps becomes x − d:
  - bodies and their BDF2 history;
  - the terrain (its origin; each wave's phase gains k·d, taken mod 2π);
  - the columns (tiles re-keyed, pending patches and hulls moved);
  - each force system's own world-frame state (`ForceSystem::shift_origin`; the column contact's rings, outline, ahead points, raise lists and reports).

  `World::origin` sums the moves, so a position in the first frame is `origin + x`.
- **On the grid.** d is rounded in plan to whole column tiles (64 cells, 32 mm at 0.5 mm cells), so every column keeps its cell and its memory. In height it is rounded to 2⁻¹⁰ m. The differences x − d are of nearby numbers, so they are exact. The column centres are recomputed from shifted indices, which differs from the shifted centres by one roundoff, once.
- **Automatic.** `World::recentre = Some(r)`: after each accepted step whose dynamic bodies' mass centre lies more than r from the origin in any axis, the origin moves there. A shift re-keys the tiles once (≈ 2000 at the 45 m/s skid), every r/v seconds.
- **Translation-invariant systems do nothing.** That covers joints, point loads, the drive and air drag, whose forces come from relative poses, velocities and directions. The default `shift_origin` is a no-op, so a new system that keeps world positions must override it.
- **The station contact refuses.** Its memory (0009) holds pieces, planes and kink lines in world coordinates. Moving them is possible but unused: the column contact is the default. `SkiContact::shift_origin` panics, and `Snow::shift_origin` asserts that the station memory is empty.

## Results
- **2 km out with `RECENTRE=32`:** the same iterations, line searches, retries and readings as at the origin (carve 2.27 its/step; skid 1.77; ice hold drift 3.04 mm).
- **Recentring every ~25 steps (`RECENTRE=1`) at the origin:** readings identical to no recentring.
- **`bench/tests/origin.rs`.** A 0.2 s carve with the origin moved at every step (≈ ±1.3 tiles in plan, ±0.3 m in height, and once 2 km out and back) ends within 2·10⁻¹² m, 1.7·10⁻¹⁰ m/s and 2·10⁻⁹ of the load of the unmoved run. Left unmoved, one field (the rings' last points) gives 0.9 mm and 0.02 m/s.

## Open
- The game sets `recentre` (32 m is ample) and renders at `origin + x`. The benches leave it off, so their positions stay in one frame. `perfsuite` reads positions through `origin`.
- A world more than ~10⁶ m across would need `origin` itself kept in a wider type. Not needed for a ski area.
