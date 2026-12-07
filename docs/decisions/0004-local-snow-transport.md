# 0004 — Local snow transport: where displaced snow goes (spray, sluff, deposit)

**Status:** proposed. First increment implemented: the flowing layer (`core/src/snow/flow.rs`) with its verification bench (`sluff_chute`). Everything after step 1 below is design, not code.

## Scope
Snow the skier sets moving, inside a window around the player (tens of metres).

- **Seen:**
  - the spray fan off an edge;
  - the "swoosh" of each powder turn running down the fall line as a small sluff;
  - deposits and piles.
- **Heard:** sluff hiss, spray.
- **Felt:**
  - skiing onto your own deposit;
  - your own sluff catching up on a steep face;
  - the pile a skid builds in soft snow.

**Out of scope:**
- slab release (weak-layer fracture) and large avalanches;
- wind transport;
- anything outside the window.

Slab avalanches stay on the omitted list (README).

The momentum of snow displaced *under* the ski (powder float, planing, tip dive) belongs to the contact law (0002, deep snow), inside the coupled solve. This layer only receives that snow once it has left the ski.

## What is felt and what is cosmetic
Order-of-magnitude estimates (mine, unsourced; for prioritising only). The inertial force of snow the ski displaces is about ρ·e·L·v_n², where e is the depth of the advancing face, L its length and v_n its speed into the snow.

| Situation | Snow inertia | Compare with | Verdict |
|---|---|---|---|
| Hard piste skid (ρ 500, e 0.2 mm, v 5 m/s) | ~3 N | shear-off S_f·L·e ≈ 70 N | negligible: deleting removed snow (0003) is right |
| Soft snow skid (ρ 250, e 3 cm, v 5 → 10 m/s) | ~200 → 900 N | shear-off ~1 kN, rider weight ~800 N | large, and grows with v²: fast skids in soft snow hit a wall, slow smears don't |
| Powder at 15 m/s, 10° attack (ρ₀ 100 → 300) | ~1 kPa (ρ₀v_n²·ρ₁/(ρ₁−ρ₀), compaction front) | a skier's planing pressure, a few kPa | same order: this is float, the speed settling and tip dive (README, Snow) |
| Powder at 5 m/s | ~0.1 kPa | same | small: slow skiers sink |

The README already requires this ("the momentum of the displaced snow adds resistance that grows with speed"); no decision implements it yet. So, ranked by how much each part of this track is felt:
1. **Near field: displaced snow's inertia at the advancing face.** Inside the coupled solve. It is a force, so it is the core of soft-snow, slush and powder feel. A velocity-dependent force with convex dissipation potential ∝ |v_n|³ fits the incremental-potential solver (0001).
2. **Deposits and the plow pile.** Snow that stays ahead of or beside the ski, plus the snowpack state that skier traffic leaves behind. Afternoon chop *is* accumulated deposits, so this is the process the README asks crud to come from ("skier traffic, never hand-placed").
3. **Your own sluff on steep faces:** occasionally felt (it overtakes and hits you, you land in its runout).
4. **Spray and the visible sluff fan:** seen and heard only, which is still a feel channel (README principle 6).

## Three states of snow, and the exchanges between them
```
              removal (0003 shear-off, powder displaced)
 snowpack ───────────────────────────────────────────► airborne parcels / flowing layer
 (columns,  ◄──── deposition (flow stops) ───── flowing layer ◄── landing ── airborne
  memory)   ───── entrainment (loose top layer) ──►
```
- **Mass is conserved across every exchange and bookkept.**
- Mass leaving the window is counted, not dropped silently (the layer already counts outflow).

## Model per state
- **Flowing layer:** depth-averaged (Savage–Hutter type) granular layer on a grid aligned with a local reference plane at the window's mean slope. Depth and bed deviation are measured normal to the plane.
  - **Why depth-averaged:**
    - Sluff is thin (cm–dm) compared with its length (m), so the shallow assumption holds.
    - Measured flowing-snow data are depth-averaged quantities: basal shear/normal stress, flow depth, mean velocity. The model's variables are the data's.
  - **Why not particles or MPM:**
    - cost;
    - cross-target determinism (GPU atomics are not bit-reproducible);
    - nothing measured to check them against at that resolution.
  - **Limits:**
    - not valid where flow meets an obstacle comparable to its depth with a free jet (sluff splashing off a skier's legs);
    - not valid over bed curvature sharper than the flow depth.
- **Airborne:** ballistic parcels with air drag. Landing puts mass into the flowing layer or the snowpack. Needs 0003's removal and the ski's velocity at the advancing face as the source.
- **Snowpack:** the existing columns.
  - Deposits add a loose top layer.
  - Entrainment removes the loose top layer.
  - Memory must store the added layer: a third field beside δ_p and 0003's removal r.

## Numerics (implemented)
- **Staggered grid** (Stelling & Duinmeijer 2003, *Int. J. Numer. Meth. Fluids* 43). Depths at cell centres, velocities on faces.
  - **Why staggered: true static rest.**
    - A collocated Godunov or Rusanov scheme moves mass in proportion to depth jumps even when every velocity is zero. A pile whose surface slopes would creep.
    - That is the old prototype's speed-smoothed friction failure again (README, lessons).
    - Here mass moves only through face velocities.
- **Order: mass, then momentum.** Mass is updated with the old velocities and upwind depths. Momentum uses the new depths.
  - The along-face advection is then a convex combination of upwind velocities, weighted by the mass entering the face's control volume. Velocities stay bounded at thin fronts.
  - Measured: the first version divided by the old depth, and a front cell reached 9·10⁴ m/s within 8 steps.
- **Coulomb friction as an exact projection:** u ← max(0, 1 − Δt μ g_z/|T|) u*.
  - **The yield is a vector criterion, decided per cell** from the cell's trial velocity T_c (the average of its face predictors). A face takes the larger factor of its two cells.
  - Measured: deciding per face, with the other component interpolated, let a single y-face yield while its x-faces did not. It decayed at 0.1 % per step forever and never reached rest.
  - With the per-cell decision, both components yield together and the block in the bench stops exactly at 1.3–1.5 s.
  - **Recorded approximation:** an isolated face whose own driving exceeds the yield can be held if both its cells' averages are within it. In practice that is the last cell of a deposit toe. It is O(Δx), and the deposit's integral measures converge (below).
  - A face whose donor cell is dry, or that would draw inward through an outflow edge, has zero velocity before the projection, so it lends no speed to its neighbours' yield.
- **Positivity and CFL:** the step is explicit.
  - Outgoing fluxes that exceed a cell's content are scaled.
  - Faces whose incoming momentum exceeds their control volume are capped.
  - Both are counted in `StepReport::limited` and are zero in every bench case. Non-zero means the step was too large.

## Physics in the current increment
- Basal Coulomb friction μ with normal stress ρ g_z h. Measured flowing-snow range μ = 0.22–0.55, no velocity dependence of basal S/N (Platzer et al. 2007). The bench uses 0.45.
- **Omitted, recorded:**
  - **Hydrostatic pressure (K = 1).** Savage–Hutter's earth-pressure coefficient is not used.
  - **Bed-curvature normal stress.** Needed before sluff runs through ruts or over rollers.
  - **Cohesion.** Platzer measured about 500 Pa in wet snow.
  - **Side-wall friction.**

## Evidence (bench/examples/sluff_chute.rs, core/tests/flow.rs)
**Verification:**
- **Uniform layer, interior.** Above the friction angle, u = A·t with A = g(sin ζ − μ cos ζ), to 10⁻¹⁰. Below it, velocities are exactly zero and depth bit-identical after 2 s.
- **Dam break on a 38° incline vs the exact solution** (Ritter's solution in the frame accelerating at A; cf. Mangeney et al. 2000):

  | Δx | L1 error / L1 | front (10 % h₀) error |
  |---|---|---|
  | 4 cm | 5.6 % | +5.5 cm |
  | 2 cm | 3.4 % | +7.5 cm |
  | 1 cm | 2.0 % | +4.5 cm |
  | 0.5 cm | 1.1 % | +2.5 cm |

  - Convergence rate 0.7–0.8 (first-order scheme, non-smooth front).
  - Halving Δt at 1 cm changes the L1 error by under 2 %.
  - Fronts defined at 1 % or 0.1 % of h₀ also converge, more slowly: the tip is where first-order diffusion concentrates.
- **Slumping block on 20°** (friction angle 24.2°, closed box):
  - Reaches exact rest at 1.3–1.5 s and stays bit-identical.
  - Every wet face satisfies the static yield.
  - Volume conserved to 10⁻¹⁴.
  - Centroid travel 0.135 / 0.125 / 0.119 / 0.115 m at Δx 4 / 2 / 1 / 0.5 cm (converging, rate ≈ 0.8). Lateral spread converged to 0.5 %.
- **Outflow:** volume in the grid plus volume out equals the initial volume to 10⁻¹².

**First physical finding:** a 1 m × 10 cm release in a 10 m chute with constant μ = 0.45:
- At 20° it stops, its toe 2.7 m down.
- At every slope from 25° to 50° it accelerates all the way. Front speed at 9 m exceeds that at 5 m by 16–40 %.

A constant-μ Coulomb law has **no steady-uniform regime**. Rognon, Naaim and Chevoir ran natural snow in a 10 m × 0.2 m chute at Col du Lac Blanc over 30°–45° and found three regimes: stopped, steady-uniform between, and accelerating. If their full data confirm a steady band at these lengths, the law needs rate dependence:
- μ(I) (GDR MiDi 2004; Jop, Forterre & Pouliquen 2006), or
- a Voellmy-type velocity-squared drag.

Choose from the chute data, never from how sluff looks.

**Tension to resolve from the full papers:**
- Platzer found basal S/N independent of velocity.
- A steady band then needs the rate dependence to be internal to the flow (shear across depth), or to come from wall friction in a 0.2 m-wide chute.
- The replication must model the chute's walls, or it will mis-fit μ.

## Sequence
Ordered by what is felt (above).
1. **Done.** Flowing layer and verification bench.
2. **Near-field inertia at the advancing face, after 0003.** Removed and compacted snow carries momentum.
   - Shear-off: ρ·e·L·v_n² on the face.
   - Powder: a compaction front on virgin loading.
   - In the coupled solve, energy-consistent, exact-gradient tested like the column work.
   - Gate data to source: lateral and penetration force against speed in soft snow and powder. Leads: dynamic or impact compaction of snow; snowplow resistance against speed (a blade pushing a growing pile, measured by road engineering).
3. **Snowpack exchange.**
   - Deposition: a stopped flow becomes a top layer with sourced deposit density and hardness.
   - Entrainment of the loose surface layer by moving sluff: an erosion law to source, e.g. erosion where basal shear exceeds the surface layer's shear strength.
   - This is what makes sluff on a steep powder face grow.
   - Needs memory to hold added layers.
   - Also the plow pile that stays with the ski in soft snow.
   - An offline skier-traffic run of the same model is how chop gets made.
4. **Source from the ski.** Removed snow enters as mass and velocity, into the layer when it stays on the surface and as airborne parcels otherwise. The split is decided by the ejection velocity, not a constant.
5. **Rheology from chute data.** Needs the Rognon et al. full text (geometry, release, snow, velocity profiles) and side-wall friction to replicate it. Gate: the regimes at the chute's slopes, with sourced constants. It governs how far and how fast sluff runs, which is mostly seen, so it comes after the felt parts.
6. **Airborne spray parcels:** ballistic flight, sourced drag, landing exchange.
7. **Moving window.** The grid follows the player. The reference plane updates when the mean slope changes. Mass leaving the window is counted.
8. **Force of flowing sluff on skis and body.** See the open question below.
9. **Feel channels:** sluff hiss and visuals driven by the layer's state.

Later gates, sources needed:
- runout and deposit angle of small loose-snow releases;
- opening angle of point releases (De Biagi 2013 derives it from Mohr–Coulomb, theory only; a measured value is needed).

## Open questions
- **Coupling with the one coupled solve (README, Solver).**
  - Deposits and entrainment change the snowpack between steps, the way plastic memory already updates after a converged step. That is acceptable.
  - The *force* of moving sluff on the skier is a contact force, and lagged coupling of forces is forbidden. Options:
    - (a) put the layer's faces in contact with the skier inside the implicit solve;
    - (b) operator splitting, with a bench test showing results do not change when the split step is halved.
  - Decide at step 8, with that test.
- **Step rate.** CFL at 5 cm cells and sluff speeds up to about 10 m/s allows Δt ≈ 2 ms, a sub-multiple of the ski step. The convergence rule applies to the combination.
- **Steep, curved terrain.** One reference plane per window. The bed deviation must stay small relative to the window, or the window needs local planes.
- **Densities.** Flowing and deposit densities need sources before step 3 (the layer is volume-only until then).
- **Cost.** Active-tile storage like the memory raster: sluff occupies a small fraction of the window.

## References
- Stelling G.S., Duinmeijer S.P.A. (2003). A staggered conservative scheme for every Froude number in rapidly varied shallow water flows. *Int. J. Numer. Meth. Fluids* 43.
- Platzer K., Bartelt P., Kern M. (2007). Measurements of dense snow avalanche basal shear to normal stress ratios (S/N). *Geophys. Res. Lett.* 34, doi:10.1029/2006GL028670.
- Rognon P., Naaim M., Chevoir F. Snow chute experiments at Col du Lac Blanc (EGU 2006 abstract). Full paper to locate.
- Naaim M. et al. Dense avalanche friction coefficients: influence of physical properties of snow. *J. Glaciol.* The static coefficient rises with temperature and density.
- Mangeney A., Heinrich P., Roche R. (2000). Analytical solution for testing debris avalanche numerical models. *Pure Appl. Geophys.* 157.
- GDR MiDi (2004). On dense granular flows. *Eur. Phys. J. E* 14. Jop P., Forterre Y., Pouliquen O. (2006). A constitutive law for dense granular flows. *Nature* 441.
- De Biagi V. (2013). Opening angle of loose snow avalanches (GEAM).
