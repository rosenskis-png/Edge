# Handoff — current state

The plan was revised after the first thread: evidence tiers (docs/constants.md), a register of patches and approximations (docs/approximations.md), and re-sequenced milestones (README). Optimisation waits until the ideal model is trusted (README principle 9).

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
1. **Done: sideways snow resistance (decision 0003).**
   - Memory frozen in the station's frame for lateral translation, so there is no plowing and the force is still an exact gradient.
   - Shear element per station.
   - Removal as a second memory field.
   - The `lateral_shear` gate passes at every cell size.
   - **Its flag is the next problem:** uncoupled vertical/lateral failure predicts a carved turn cannot hold on any preset (4–17× short). Next: a decision record for a coupled (V, H) yield surface, then the static-hold and carving gates. Mössner 2014's full text (doi:10.1111/sms.12035, paywalled) would show how their model held carved turns.
2. **Sourced inputs needed for (1):**
   - **Done: Mössner 2013 full text read.** There is no per-site table, H_V is unrelated to density and S_f is unrelated to H_V, so presets carry S_f as an independent input (0003). The measured test used a 90° blade.
   - The unloading stiffness source (doi:10.1111/sms.12035) is paywalled. It would retire the k_e patch: it needs a manual download.
   - Snow elastic modulus vs density (Mellor 1975, IAHS Publ. 114, Fig. 2; read values from the plot).
3. **Damping:**
   - **Snow elastic branch.**
     - Data: Mellor 1975, Figs 4–5: tan δ ≈ 0.04–0.15 for dense snow, up to ~0.4 at low density. Theile et al. 2009 report delayed-elastic recovery under a ski base.
     - Recommended: one Zener internal state per column, stored with the memory, fitted to tan δ by density and temperature.
     - It matters for soft snow, edge-only contact and chatter. It is **not** the cause of the rig's ringing: that is the 23 Hz carriage-on-ski mode at ζ ≈ 2 %, with < 2 % of its energy in the snow (0002, `ring` example).
   - **Laminate.** Replace stiffness-proportional damping with a frequency-independent form before any chatter result is trusted (docs/approximations.md, #2).
4. **Two-scale memory:** only if a convergence test of vertical groove riding (tail in the tip's groove, Mössner 2014) shows the 2 mm raster is insufficient. Grip no longer depends on it once (1) is in.
5. **Remaining Milestone 1 gates:**
   - static hold on a slope, groove riding, Howe band, speed limit, carve→skid (dynamic rig, after 1–3);
   - h/resolution convergence of each;
   - per-build determinism.
   - Breakable crust moved to Milestone 3. The dev viewer moved to Milestone 2.

## Flags and known limitations
- **Unsourced constants** (docs/constants.md):
  - k_e = 10·H_V. Theile 2009 (~3 µm elastic rebound) could source it from the full text: paywalled, doi:10.1007/s11249-009-9476-9.
  - μ_s, z_ref.
  - All rig constants.
  - Ski torsion modulus and loss factors.
- **Performance (deferred by principle 9):** one ski is ~13× slower than real time at h = 0.5 ms (6.5 ms/step).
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
- `ring` (env SNOW, NOFRIC, DUR, KE_SCALE; arg h): frequency and damping ratio of the rig's ringing after touchdown. KE_SCALE scales the snow's reload stiffness to measure the snow's share of the mode.
- `touchdown`, `rigcheck`, `jaccheck`: earlier rig and Jacobian checks.
