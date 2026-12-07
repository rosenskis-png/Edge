# Register of patches and approximations

These are places where the model does something because the maths, the solver or the test needs it, not because reality was measured to do it. Each entry gives its class, why it exists, which way it errs, and what retires it.

Audit (end of first build thread): **no term in the physics exists to produce an outcome.** There are no clamps, smoothing, grip factors or caps on forces. The numerical tolerances in the code are round-off guards and solver stopping criteria, and none of them changes a converged answer. What remains is below.

**Classes:**
- **Patch:** exists to make the maths or the solver work. Its value or form has no physical source.
- **Approximation:** a real mechanism, simplified. The error has a known direction.
- **Fixture:** belongs to the test machine and never enters the game.

| # | What | Class | Why it exists | Error and its direction | Retired by |
|---|---|---|---|---|---|
| 1 | k_e = 10·H_V, the snow's elastic reload stiffness | **Patch** | The plastic update δ_p ← max(δ_p, δ − p_col/k_e) needs k_e > sup p_col'. The factor 10 has no source. | Sets rebound (~1/10 of the sinkage) and the groove wall's stiffness. Unknown direction. | Theile et al. 2009 full text (~3 µm rebound under a ski base) or the snow elastic modulus vs density (Mellor 1975, Fig. 2), via the column's depth. |
| 2 | Stiffness-proportional laminate damping, c = β·k | **Patch** (convenient form) | It is the easy form for an implicit solver. | Real laminate damping is close to frequency-independent. This form over-damps in proportion to frequency: ζ at 100 Hz is ~5× the first mode's. **It suppresses chatter** (50–150 Hz). | A hysteretic form (complex-stiffness approximation, or a few internal states per joint fitted to a flat loss factor). Needed before any chatter gate. |
| 3 | Bristle friction pre-slide length z_ref = 0.2 mm | **Patch** (value), approximation (form) | Lets static friction hold exactly inside a Newton solver: the friction force is a stiff spring until breakaway. Pre-sliding displacement is real; this value is invented. | Sets the tangential stiffness N/z_ref, and the creep before breakaway. Too large lets a ski "walk"; too small makes the solve stiff. | A measured pre-sliding displacement, or a convergence test showing outcomes don't depend on it below some value. |
| 4 | μ_s = 0.12 | **Patch** (value) | Static friction needs a number. | Directly sets breakaway on a slope. | A source for ski-base static friction on snow. |
| 5 | Friction acts at each face's centroid, in the plane normal to the resultant contact force, with N taken along the face's inward normal | Approximation | Gives a consistent friction direction on a curved cross-section. | Small, except on the edge corner, where the split between faces matters. | Checked once edge-only contact on hard snow is tested. |
| 6 | The bristle advances with the step's velocity, so `World::solve_static` has no friction | Approximation (implementation) | Friction is rate-based. | Static solves are frictionless; static checks run dynamically instead. | Low priority. |
| 7 | Snow moves only vertically (column model) | Approximation, **supported for piste snow** | Mössner 2013: penetration is volume-governed up to 60° of tilt on hard snow. | Wrong where snow flows sideways: powder, slush, and the side of an edge (hence 0003). | Decision 0003 for shear. A displaced-snow momentum mechanism for powder. |
| 8 | Sideways resistance is plowing through memory | **Wrong mechanism, measured** | It was the only sideways path the column model has. | 10–100× too strong on hard snow, and resolution-dependent (0003). | Decision 0003. |
| 9 | *Proposed in 0003:* project the memory-gradient force out of the snow plane at station level | **Would be a patch** | One of the two candidate ways to remove plowing. | It deletes a force by decree rather than deriving it, so it can break energy consistency. | Prefer 0003 option 1(a), or a derivation. Use 1(b) only if it passes the exact-gradient test and the removed work is accounted for. |
| 10 | *Proposed in 0003:* yield = min(S_f·e, plowing work) | Approximation | Picks the cheaper of two failure mechanisms (least work). | Defensible, but the switch between regimes is unsourced. | Check against Mössner's S_f data across H_V. |
| 11 | Laminate moduli e_flex, g_torsion chosen so stiffness and torsion frequency land in published ranges | Approximation (calibrated to a range) | Laminate properties are not published per ski. | The flex is matched in range; torsion is matched by frequency, which is closer to fitting an outcome. | A measured torsional stiffness distribution (ski-testing literature). |
| 12 | Camber shape c·sin²(πξ), sidecut transition 0.3 | Approximation (geometry) | Smooth, simple shapes. | Barely affects results; smoothness matters more. | Measured profiles, if a gate turns out to depend on them. |
| 13 | Snow with infinite depth and one layer per preset | Approximation | Matches Mössner's single-law measurements. | No base and no layering in the presets yet. | The layered column law already exists. Presets need sourced layer data. |
| 14 | Binding stiffness and damping, guide stiffness, 40 kg carriage | **Fixture** | The test machine needs them. **The guide applies an external, non-contact torque**: acceptable on a test rig, never in the game. | Rings longer than a ski under a skier (see 0002). | Retired in the game by the rider's body and boots. |
| 15 | No snow damping on unload/reload below the previous maximum | Missing mechanism (sourced data exists) | Not built yet. | Too little loss in soft snow, in edge-only contact and in chatter. Negligible for the rig's bounce mode (measured, 0002). | Zener column state fitted to tan δ (Mellor 1975). |

## Numerical choices, not patches
- **Newton:** tolerance floor of 64 ulps of position per step; line-search constants. These change the cost, not the answer.
- **Discretization:** midpoint quadrature, 10 mm pieces, 2 mm memory cells, 4 cm station spacing. Each one is subject to the convergence gate.
- **Jacobian:** the station map's second derivative is left out of the Newton matrix. This affects only the convergence rate (measured ~10⁻⁵ of the contact stiffness); residuals are exact.
- **Integrator:** BDF2's own damping, (ωh)³/3: 0.03 % at 17 Hz, measured (0001).
