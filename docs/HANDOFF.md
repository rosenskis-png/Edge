# Handoff — state at the end of the first build thread

## Built and verified
- **Core:**
  - Deterministic Rust (libm transcendental math, enforced by clippy).
  - Forward-mode AD Jacobians.
  - Flexible-rod ski model built from construction parameters.
  - BDF2 with converged Newton and a line search on the incremental potential (decision 0001).
- **Snow (decision 0002):**
  - Layered vertical-column compaction law with elastic reload.
  - Plastic memory on a sparse 2 mm raster.
  - Ski–snow contact force as the exact gradient of the column work (verified to 10⁻⁹), with a consistent Jacobian (8·10⁻⁶).
  - Bristle friction.
  - Mössner's F = H_V·V reproduced exactly.
- **Bench:**
  - Carriage + binding + guide rig (`bench/src/rig.rs`).
  - Settles on all four snow types; frictionless energy never rises; h vs h/2 agree to 1–6 %.

## Next, in order
1. **Sideways snow resistance (decision 0003).** The model's sideways resistance is plowing, 10–100× too strong on hard snow and resolution-dependent. Implement Mössner's decomposition: column work for the normal direction, an elastoplastic shear element per station for sideways, removal as a second memory field. Gate: `cargo run --release -p edge-bench --example lateral_shear -- <e_mm> <edge_deg>` gives S_f in 0.04–0.40 N/mm², independent of cell size.
2. **Sourced inputs needed for (1):**
   - Density for each snow preset (Mössner 2013 full text reports H_V and density per snow type; doi:10.3189/2013JoG13J031).
   - Snow elastic modulus vs density (Mellor 1975, IAHS Publ. 114, Fig. 2; read values from the plot).
3. **Elastic-branch damping:**
   - Data: Mellor 1975, Figs 4–5, tan δ ≈ 0.04–0.15 dense snow, up to ~0.4 low density. Theile et al. 2009 report delayed-elastic recovery under a ski base.
   - Recommended: one Zener internal state per column, stored with the memory, fitted to tan δ by density and temperature.
   - Until then the rig rings ±10 % after 1 s (recorded in 0002).
4. **Two-scale memory:** only if a convergence test of vertical groove riding (tail in the tip's groove, Mössner 2014) shows the 2 mm raster is insufficient. Grip no longer depends on it once (1) is in.
5. **Remaining Milestone 1 gates:**
   - static hold on a slope, groove riding, Howe band, speed limit, carve→skid (dynamic rig, after 1–3);
   - breakable crust (needs a plate layer and sourced crust data);
   - h/resolution convergence of each;
   - native/WASM identical results and the touch dev viewer (not started).

## Parallel track: local snow transport (decision 0004)
Spray, sluff (the "swoosh" of each turn) and deposits, within a window around the player. Independent of the ski until 0003 provides removed snow as a source.
- **Built:**
  - `core/src/snow/flow.rs`: a depth-averaged flowing layer on a slope-aligned staggered grid. Coulomb friction is an exact projection with the yield decided per cell. Mass then momentum. Outflow is counted.
  - Tests: `core/tests/flow.rs`.
  - Bench: `cargo run --release -p edge-bench --example sluff_chute [dambreak|rest|regimes]`.
- **Verified:**
  - exact Coulomb acceleration;
  - exact static rest, with no creep;
  - dam break on an incline converging to the exact solution;
  - mass to rounding.
- **Finding:** constant μ gives no steady-uniform chute regime (stops below atan μ, accelerates above). The measured natural-snow chute (Rognon et al., Col du Lac Blanc, 30°–45°) reportedly has one.
- **Next, ordered by what is felt (0004):**
  1. After 0003: the inertia of displaced snow at the advancing face, inside the solve. It is a large, speed-dependent force in soft snow and powder.
  2. Deposits and the plow pile.
  3. The ski as a source.
  4. Chute rheology (Rognon et al. full paper needed).
  5. Spray parcels, then the moving window.

## Flags and known limitations
- **Unsourced constants** (docs/constants.md):
  - k_e = 10·H_V. Theile 2009 (~3 µm elastic rebound) could source it from the full text: paywalled, doi:10.1007/s11249-009-9476-9.
  - μ_s, z_ref.
  - All rig constants.
  - Ski torsion modulus and loss factors.
- **Performance:** one ski is ~13× slower than real time at h = 0.5 ms (6.5 ms/step).
  - Profile: kink roots in `plan` 43 %, memory BTreeMap lookups 25 %, Dual<12> station evaluation 22 %.
  - Plan: cache tiles per piece, do AD in the station's 6 coordinates and chain through J, remove allocations in `plan`. Do it after the snow model settles.
- **Large worlds:** the Newton tolerance floor is 64 ulps of position per step, so it grows with distance from the origin (10⁻⁹ m/s at 1 km). Positions must be kept local (origin rebasing or per-region frames) before the terrain milestone.
- **Energy accounting:** the rig's energy total omits the friction bristle's stored energy, so with friction it can rise by ~10⁻⁵ J in a step. Frictionless it never rises.
- **`World::solve_static` has no friction** (the bristle advances with the step's velocity). Static checks run dynamically.
- **Deep snow and powder** need sourced pressure–sinkage data and snow above the ski's top surface.

## Diagnostics
- `stall` (env SNOW, NOFRIC, STEPS): finds the worst Newton step and prints its trace. The trace includes a finite-difference slope probe: ≈1 at both scales means the Jacobian is consistent; ≈1 only at the small scale means a kink nearby; at neither means the Jacobian is wrong.
- `settle` (env SNOW, NOFRIC, DUR; arg h): drop the rig, report force, sinkage, energy rise, wall time.
- `lateral_shear` (args e_mm, edge_deg): Mössner's shear test across memory cell sizes.
- `touchdown`, `rigcheck`, `jaccheck`: earlier rig and Jacobian checks.
