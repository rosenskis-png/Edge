# Documented constants

Every number the physics reads appears here with its evidence status. Tuning any of these toward an outcome is forbidden (README principles). A value changes only when its evidence or its reasoning changes.

## Evidence policy
Measured data does not exist for much of what the game needs: powder, crust, corn, chop. A value without a direct measurement is allowed, but it has to earn its place.

**Statuses:**
- **sourced:** a cited measurement or standard reference, used within the conditions it was measured in.
- **extrapolated:** a cited source used beyond the conditions it was measured in. Every extrapolated value states:
  1. **links** to each source it extrapolates from, and what was measured there;
  2. **the logic** of the extrapolation: why the same mechanism holds in the new regime;
  3. **its scaling:** how the quantity changes with the main state variables (depth, speed, density, temperature, angle), and why that is the physically right trend;
  4. **a plausible range** and a **macro check**: limiting cases, dimensional analysis, consistency with neighbouring regimes, energy and momentum budgets;
  5. **sensitivity:** whether any gate's outcome changes across the plausible range. If it does, the gate reports the spread rather than one number.
- **estimate:** derived from first principles or typical published values without a linked source yet. It must gain links to become extrapolated.
- **provisional:** a placeholder. A gate whose outcome depends on it cannot be signed off.
- **fixture:** belongs to the test machine only.

**The anti-slop rule: scaling first, magnitude second.** "Visually similar but mechanically wrong" almost always means the right magnitude at one operating point with the wrong scaling. The first measured failure was exactly that: sideways resistance about right on soft snow, scaling with hardness where reality barely does (0003).
- An estimate with the right mechanism and scaling and an uncertain magnitude is acceptable.
- A value matched at one point by a mechanism with the wrong scaling is not, however good it looks.
- Every new mechanism is also tested in combination with the existing ones (energy never created, limiting cases recovered), because approximations that are each plausible can combine into nonsense.

Patches and approximations in the model's form, as opposed to its numbers, are registered in docs/approximations.md.

## Materials and geometry (core/src/ski)
| Constant | Value | Status | Source / reasoning |
|---|---|---|---|
| E_steel | 200 GPa | sourced | Standard value for carbon/stainless steel |
| ρ_steel | 7850 kg/m³ | sourced | Standard value |
| κ (shear correction, rectangle) | 5/6 | sourced | Timoshenko beam theory |
| Torsion constant | J = wt³/3·(1 − 0.63 t/w) | sourced | Roark, thin rectangle |
| `e_flex` | 8–10.5 GPa | estimate | Effective flexural modulus of a wood/glass laminate section. Chosen so underfoot EI lands at 200–480 N·m², the range of published ski flex-distribution measurements. |
| `g_torsion` | 1.1–1.6 GPa | estimate | Effective laminate shear modulus. First free-free torsion lands at 67–132 Hz. Needs a sourced torsional-stiffness distribution. |
| `g_core` | 80 MPa | estimate | Transverse shear modulus of a poplar/ash core. Only affects shear flexibility, which is small. |
| `section_density` | 800 kg/m³ | estimate | Average density of a wood-core laminate section. Gives 1.7–2.1 kg ski mass without binding, the range of manufacturer specs. |
| `edge_base_mass` | 0.15 kg/m | estimate | Steel edges (2 × 4 mm² × 7850 kg/m³ = 0.063 kg/m) plus a 1.3 mm sintered base (about 0.09 kg/m). |
| `steel_edge_area` | 4 mm² per edge | estimate | Typical 2 × 2 mm edge profile |
| `binding_mass` | 1.1 kg (race 1.4 kg) per ski | estimate | Manufacturer specs for alpine bindings. The race plate is separate (0.6 kg). |
| Plate `ei_add` | 80–90 N·m² | provisional | Race-plate bending stiffness. Needs a sourced measurement. |
| `loss_factor` | 0.025–0.04 | estimate | Damping ratio ζ = η/2 ≈ 1.2–2 % of the first bending mode, the range reported for alpine skis in vibration studies. Needs a citation. |
| `sidecut_transition` | 0.3 | provisional | Fraction of the waist-to-widest distance over which the edge turns parallel. Geometric design choice, never fitted to an outcome. |
| Camber shape | c·sin²(π ξ) | estimate | C¹ camber with zero slope at the contact points. The exact unloaded shape barely matters; smoothness does. |

## Damping model
- **Structural damping is stiffness-proportional per deformation family:** c = β k, with β = η/ω₁.
  - ω₁ is the first free-free mode of that family (flap, edge, torsion, axial), estimated by a Rayleigh quotient on the continuous profile.
  - Shear damping uses the β of the matching bending plane.
  - The bench confirms ζ = η/2 at the first bending mode (measured 1.506 % vs 1.5 %).
- **Approximation, recorded:**
  - Real laminate damping is closer to hysteretic, roughly frequency-independent ζ.
  - Stiffness-proportional damping over-damps higher modes in proportion to frequency: ζ = η/2 · ω/ω₁.
  - Revisit if the Milestone 1 chatter behaviour depends on it.

## Snow (core/src/snow, core/src/ski/contact.rs)
| Constant | Value | Status | Source / reasoning |
|---|---|---|---|
| Penetration law | p = H_V·δ (single layer) | sourced | Mössner et al. 2013, J. Glaciol. 59(218):1170–1178, doi:10.3189/2013JoG13J031, Eqn 12, F_n = H_V·V (rmse 56.1 N). 236 tests with a 200 × 62 mm piece of real ski, edge angles 0–60°, loads 12–492 N, densities 420–620 kg/m³. Alternative fit Eqn 11, F_n = (1 + 0.14ϑ)·H_V·V (ϑ in rad; rmse 53.8 N); the authors doubt the edge term. **Sensitivity:** ≤ +15 % at 60°. |
| H_V presets | 0.2 / 1 / 10 / 90 N/mm³ | sourced range, chosen points | Same paper: H_V measured from 0.04 (fresh snow on pistes) to 90 N/mm³ (late-summer glacier). Soft piste, groomed, hard piste, glacier are points inside the measured range, not fits to any outcome. **H_V is not predicted by density** (p = 0.99), nor by the drop penetrometer (p = 0.83). Federolf et al. 2006, quoted there, give much lower values with another method: 0.21 / 0.16 / 0.022 N/mm³ (race piste / compact recreational / spring snow). |
| Failure shear stress S_f | presets 0.06 / 0.12 / 0.2 / 0.3 N/mm² (soft / groomed / hard / glacier) | sourced range, chosen points | Used by the shear element (0003). Groomed ≈ Eqn 14 at the mean measured density (556 kg/m³ → 0.125). Soft and glacier lie near the paired endpoints. Hard is a chosen point. Same paper.<br>**Test:** 108 static tests. A plate was rotated manually by a lever until it sheared off; F_t = S_f·e·L. The blade edge angle was 90° (vertical) except at two sites. Densities 420–740 kg/m³.<br>**Range:** 0.04 (fresh snow) to 0.30 (late-summer glacier), up to 0.40 on World Cup slopes.<br>**Relations:**<ul><li>S_f(ρ) = −0.047 + 0.00031ρ (Eqn 14; 0.11 at 500 kg/m³). Significant, but "rmse quite large".</li><li>**No relation to H_V** (n = 35, p = 0.52).</li><li>On soft snow S_f depends on edge angle (p < 0.01); on hard snow it doesn't (p = 0.50).</li></ul>**So S_f is an independent input per preset, not derived from H_V.** Only the endpoints pair by site: fresh snow 0.04 / 0.04, glacier 90 / 0.30. Gates report the spread across 0.04–0.40 for the middle presets.<br>Federolf et al. 2006 (quoted there): 0.52 / 0.086 / 0.094 N/mm². |
| k_e (elastic reload) | 10·H_V | provisional | Must exceed the virgin stiffness. Sets rebound and groove-wall stiffness.<br>Mössner 2013 (J. Glaciol.): "snow is not elastic. Deformations of the snow surface made by the ski remain". **Source to obtain:** the steepness of the unloading/reloading branch was determined in Mössner et al., Scand. J. Med. Sci. Sports, doi:10.1111/sms.12035. The publisher refuses automated access. Also Theile et al. 2009 (~3 µm rebound), paywalled. |
| G_s (shear element stiffness) | 100 MPa per unit contact length | provisional | Estimate of the shear modulus of dense snow (E of order 0.1–1 GPa for 400–600 kg/m³, dynamic tests). To be read from Mellor 1975, Fig. 2. Sets pre-failure compliance only; the yield, and so the `lateral_shear` gate, doesn't depend on it. |
| μ_k | 0.04 | estimate | Within the 0.02–0.1 range reported for polyethylene bases on snow. Needs a citation tied to temperature and speed. |
| μ_s | 0.12 | provisional | No source for ski-on-snow static friction. |
| z_ref (bristle) | 0.2 mm | provisional | Pre-sliding displacement scale. No source. |
| Memory cell | 2 mm | provisional | Set by the contact convergence gate. Sub-cell grooves are smeared. |
| Quadrature `max_piece` | 10 mm | provisional | Set by the contact convergence gate; exact for plane terrain with the linear law. |
| Edge corner segments | 8 per corner | accepted | Sagitta 0.5 % of the tune radius. |

## Solver
| Constant | Value | Status | Notes |
|---|---|---|---|
| Step h | 1 ms (bench default) | provisional | Set by the convergence gate. See docs/decisions/0001-solver.md for BDF2 dispersion. |
| Newton tolerance | 10⁻¹² m/s (floored at 64 ulps of position per step) or 10⁻¹² N·s residual; 40 iterations max | accepted | Converged Newton, line search on the incremental potential (decision 0001). Non-convergence is an error. |
| Line search C2 | 0.25 | accepted | Strong-Wolfe curvature fraction. Efficiency only; the solution does not depend on it. |
| `element_length` / `max_turn` | 0.09 m / 0.08 rad | accepted | Structural error ≤ 0.25 % vs the continuum (bench) |
| `station_spacing` | 0.04 m | provisional | Set by the contact convergence gate |

## Test rig (bench/src/rig.rs)
Fixture properties of the testing machine, not of the ski or the snow. No source: chosen stiff enough not to dominate the ski's response.

| Constant | Value | Status | Notes |
|---|---|---|---|
| `BOOT_SOLE` | 0.31 m | estimate | Mid-size adult boot sole length |
| `BINDING_K` | 2·10⁶ N/m | fixture | Toe and heel translational stiffness |
| `HEEL_K_LONG` | 1·10⁵ N/m | fixture | Heel forward-pressure spring along the ski, so the ski can bend under the boot |
| `BINDING_KR` | 2·10⁴ N·m/rad | fixture | Rotational stiffness per binding piece |
| `BINDING_BETA` | 2·10⁻⁴ s | fixture | Binding damping c/k |
| `GUIDE_KR` / `GUIDE_BETA` | 2·10⁵ N·m/rad / 2·10⁻³ s | fixture | Rotational guide holding the carriage's attitude; translation free |
| Carriage | 40 kg, 0.3×0.12×0.2 m box | fixture | Load on one ski |
