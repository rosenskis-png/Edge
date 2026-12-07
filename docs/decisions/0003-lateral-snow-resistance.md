# 0003 — Sideways snow resistance: shear at the advancing face, not plowing through memory

**Status:** proposed, not implemented. Supersedes the "shear-off as a second branch of the column work" option in 0002 and changes the role of two-scale memory. Next thread starts here.

## Evidence (bench/examples/lateral_shear.rs)
Mössner's sideways shear test replicated with prescribed motion: a 0.3 m uniform tool, edged 45°, pressed to depth e (imprinting as it goes), then pushed sideways the way its base faces, at constant depth. Friction excluded. Measured value to compare: S_f = F_t/(L·e) = 0.04–0.40 N/mm² (Mössner et al. 2013, J. Glaciol. 59(218); S_f(ρ) = −0.047 + 0.00031ρ, ρ in kg/m³).

**Correction from the full text (Mössner 2013).** The field test used a **vertical blade (edge angle 90°)**, except at two sites, rotated by hand until it sheared off (static). Rerun at 90°, the model gives the same implied S_f as at 45° below (groomed 0.45, hard 4.5, glacier 40.5 N/mm² at e = 1 mm, converged from 1 mm cells). The diagnosis holds at the measured geometry. The gate compares at 90°. Other angles are secondary: S_f depends on angle on soft snow only.

Implied S_f (N/mm²) from the current model, e = 1 mm, 45°:

| Snow (H_V, N/mm³) | cell 2 mm | 1 mm | 0.5 mm | 0.25 mm |
|---|---|---|---|---|
| Soft piste (0.2) | 0.049 | 0.090 | 0.090 | 0.090 |
| Groomed (1) | 0.247 | 0.450 | 0.450 | 0.450 |
| Hard piste (10) | 2.47 | 4.50 | 4.50 | 4.50 |
| Glacier (90) | 22.2 | 40.5 | 40.5 | 40.5 |

At e = 0.2 mm (typical on hard snow) it is unconverged down to 0.25 mm cells (groomed 0.012 → 0.088; hard 0.115 → 0.884, doubling with every halving).

What this shows:
1. **Wrong mechanism.** The column model's sideways resistance is the plowing work, (1 − H_V/k_e)·H_V·e²/2 per unit length at 45°: implied S_f ≈ 0.45·H_V·e. It scales with hardness. The measured S_f barely does: it spans 0.04–0.4 N/mm² while H_V spans three orders of magnitude. The model is plausible for soft and groomed snow at mm depths, and 10–100× too strong on hard snow and ice.
2. **Wrong resolution.** Sideways resistance comes from the memory gradient at the notch wall, which needs cells of about e/4 to converge. On hard snow (e = 0.05–0.3 mm) that is 10–80 µm.
3. **They cancel by accident.** At 2 mm cells on hard snow, under-resolution (8× low at e = 0.2 mm) offsets the wrong mechanism (10× high). Results could have looked right for the wrong reasons. The bench must test converged resolution.

## Why "shear-off as a second branch of the column work" (0002 option 1) is ill-posed
- A column pressed straight down cannot shear off: the snow has nowhere to go. That is why Mössner's penetration law F = H_V·V holds at pressures far above S_f.
- Only a face advancing sideways, with a free surface ahead, fails the snow in shear.
- The failure mode therefore depends on the direction the face moves. A per-column work density that depends only on the column's depth cannot express that. min(ψ, S_f·δ) per column would cap vertical pressure at S_f, contradicting the penetration data.

## Proposal: Mössner's decomposition, made energy-consistent
Mössner et al. 2014 (Scand. J. Med. Sci. Sports 24(3):577–585) split the snow force into a penetration force normal to the surface (volume law, hypoplastic memory), a shear force parallel to it, and friction. They matched measured trajectories with it. Proposed:

1. **Normal: the column work, unchanged in substance.** Compaction, memory, rebound. But its sideways force from memory gradients (the −ψ_p·∇δ_p in-plane component, i.e. plowing) is removed. Two candidate formulations, to be settled with an exact-gradient test:
   - (a) Evaluate the step's column work with the memory frozen in the station's frame for in-plane translation.
   - (b) Project the in-plane memory-gradient force out at the station level and account the work separately.
2. **Sideways: one elastoplastic shear element per station**, like the friction bristle.
   - Anchor z_s in the snow plane, perpendicular to the ski axis.
   - Pre-failure stiffness from the snow's elastic shear modulus. Mellor 1975, Fig. 2 (Young's modulus vs density, dynamic tests) is the source; values still to be read off the plot.
   - Yield force per station = ds·min(S_f(ρ)·e, plowing work per unit swept area at depth e).
   - e is the depth of the advancing face's lowest point below the local snow surface on the side it moves toward. It is measured geometrically, so it needs no notch wall resolved. The plowing alternative keeps compaction where it is cheaper (soft snow).
   - Slip is shear-off: the work S_f·e per unit swept area is dissipated.
3. **Removal as a second memory field.** Sheared snow is removed (it becomes spray), not compacted. A column then reloads from its new, lowered surface at zero stress, unlike a compacted column. The memory stores both removed depth r and compaction δ_p; the column law acts on δ − r.
4. **Friction (bristle), unchanged,** in parallel.

Consequences:
- **Edge grip on a slope** is the shear strength of the snow ahead of the edge at its current penetration (S_f·L·e), plus friction. No resolved groove is needed.
- **Two-scale memory is demoted.** It is no longer required for grip, only for accuracy of vertical groove riding (afterbody in the forebody's groove), and should be built only if a convergence test of vertical groove riding shows the 2 mm raster is insufficient. Memory must still resolve ruts and tracks (cm scale), which the raster does.
- **Rut guidance** comes through e (a ski pressed toward a rut wall meets a deeper advancing face), not through plowing.
- **Presets need S_f as their own input.** The full paper has no per-site table. H_V shows no relation to density (p = 0.99) and S_f none to H_V (p = 0.52), so neither can be derived from the other. Each preset carries (H_V, S_f) from the measured ranges, endpoints paired by site, and the gates report the spread across S_f for the middle presets. Density is still needed for damping and the elastic modulus, and S_f(ρ) gives a rough cross-check.

## Acceptance
- `lateral_shear` at a 90° blade returns the preset's S_f (within the measured 0.04–0.40 N/mm²), independent of memory cell size and of H_V.
- An existing groove still guides a ski.
- The exact-gradient and Jacobian tests are rewritten for the new split.
- Then static hold on a slope (dynamic rig) and carve→skid.

## Open questions for the implementer
- Which of 1(a) or 1(b) keeps the normal force an exact gradient. Prototype both against `force_is_gradient_of_contact_work`.
- Direction of e when the slip direction reverses inside a step: take e for the trial slip direction, as the bristle takes μ for its mode.
- Whether the shear element also needs a component along the ski (snow ahead of the tip when the ski is pushed axially into a wall). Probably yes; same law with the tip's section.
