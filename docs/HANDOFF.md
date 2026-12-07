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
1. **Sideways snow resistance (decision 0003, revised).** The column law has the right mechanism: under load control the snow pushes normal to the base, F_c ≈ N·tan Ψ, as machining data show. But it is unconverged at the 2 mm raster (hard piste holds at 15 %, glacier at 3 %), and its converged value depends on the unsourced k_e. Next: prototype facet memory, then make k_e scale-aware. Gate: `cargo run --release -p edge-bench --example machining -- 700 conv` within 5 % of converged at the game raster, ≥ 0.9·tan Ψ.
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

## Snow-on-snow: priority is the near field (decision 0005), sluff and spray second (0004)
- **Frame: [0006](decisions/0006-one-snow.md), one snow.**
  - No snow types in code: a local snow state, the same laws everywhere, types emerge as regimes.
  - Mössner 2013 full text: H_V and S_f are independent, and neither is set by density. The state needs at least compaction resistance and bond strength, plus density, temperature, water and damage.
  - Next code step: 0003 (facet memory), then build `Snowpack` from a layer state (presets become test states).
- **0005 (priority).** What displaced snow does beneath and around the ski: compaction, shear-off, inertia, the plow pile, extrusion, snow above the ski, crust. Every force is inside the coupled solve.
  - Order: implement 0003 (revised), read the listed sources, build a ski-less snow lab bench, then add the inertia of displaced snow (the biggest felt gap in soft snow and powder), then the plow pile, deep snow, crust.
- **0004 (secondary, bar: physically driven and convincing).**
  - **Built:**
    - `core/src/snow/flow.rs`: depth-averaged flowing layer, staggered grid, Coulomb projection with the yield decided per cell, mass then momentum, counted outflow;
    - tests: `core/tests/flow.rs`;
    - bench: `cargo run --release -p edge-bench --example sluff_chute [dambreak|rest|regimes]`.
  - **Verified:** exact Coulomb acceleration, exact static rest without creep, dam break converging to the exact solution, mass to rounding.
  - **Finding:** constant μ has no steady-uniform chute regime. Rheology waits for the Rognon et al. chute data.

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
