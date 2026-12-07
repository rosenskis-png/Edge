# 0003 — Sideways snow resistance: shear at the advancing face, not plowing through memory

**Status:** implemented. The lateral shear gate passes: S_f is reproduced exactly at every cell size, depth and angle where shear governs. It supersedes the "shear-off as a second branch of the column work" option in 0002 and changes the role of two-scale memory.

**New flag: edge hold in a carved turn** (see the end). The decomposition as built predicts that a carving edge cannot hold on any preset. The likely missing piece is coupling between vertical and lateral failure. It is the expected failure of the next gates.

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

## Decision: Mössner's decomposition, made energy-consistent (implemented)
Mössner et al. 2014 (Scand. J. Med. Sci. Sports 24(3):577–585, doi:10.1111/sms.12035) split the snow force into a penetration force normal to the surface (volume law, hypoplastic memory), a shear force parallel to it, and friction, and matched measured trajectories with it. Implemented in core/src/ski/contact.rs as follows.

1. **Compaction: the column work, with the memory frozen in the station's frame for lateral translation** (option 1(a)).
   - Within a step, memory is read at m = q − s, where s = l·(l·(p − p₀)) is the station point's horizontal displacement across the ski since the last commit.
   - Moving along the ski still compacts new snow: forebody drag and groove riding are unchanged. Moving sideways no longer plows.
   - The force is still the exact gradient of the column work.
     - In F, the lateral part of the memory traction (p∇r − ψ_c∇c) is absent.
     - In M (rotation), the full traction is kept.
   - The anchor is fixed at each commit, and before the first step by a new `ForceSystem::prepare` hook, so the shift is a fixed function of pose within a step.
   - Option 1(b), deleting the force component by decree, was not used (docs/approximations.md, #9).
2. **Shear: one elastoplastic element per station** (like the friction bristle).
   - **Direction:** ℓ = ν × x, in the terrain plane, perpendicular to the ski axis.
   - **Point of action:** the section's deepest point L.
   - **Stiffness:** k = G_s·ds, with G_s an estimate of the snow's shear modulus (provisional).
   - **Yield:** Y = ds·min(S_f·e, plowing work per unit area swept at depth e) (`Snowpack::lateral_yield`). Plowing governs only for shallow cuts in soft snow: below about 0.7 mm on soft piste and 0.3 mm on groomed.
   - **e:** the depth of L below the snow surface sampled beyond the footprint in the direction of the trial slip, at the footprint's extent + depth + one memory cell. It is geometric, so no groove wall needs to be resolved. In virgin snow it is exactly L's depth.
   - **Presets carry S_f** as an independent input (chosen points in Mössner's range; docs/constants.md).
3. **Removal: a second memory field.**
   - Memory stores the removed depth r and the compaction c measured from the removed surface z₀ − r.
   - When the shear element slides with shear governing, the band L swept across the ski over the slab is removed down to L's depth. Compacted snow above that level goes with it, and the column below is virgin.
   - The column law is unchanged, applied from z₀ − r.
4. **Friction (bristle), unchanged,** in parallel. Its normal is the compaction force's direction.

## Measured
- **Gate (`lateral_shear`, vertical blade, as Mössner measured).**
  - At 90° and 45°, e = 0.05–1 mm, every preset where shear governs: implied S_f = preset S_f exactly, and identical at cells of 2, 1, 0.5 and 0.25 mm.
  - The compaction force's lateral component is exactly zero.
  - The swept band is removed to the blade's depth.
  - Where plowing governs (soft piste and groomed at e = 0.2 mm; both at 0.05 mm), the resistance is the plowing work. It is equally cell-independent, but below the measured S_f range. That is a model prediction for shallow cuts, not a measurement.
  - Before this change, the model gave 0.09–40.5 N/mm², with hard-snow results doubling at every halving of the cell.
- **What the gate does and doesn't prove.** The yield is S_f·e by construction, so the gate checks that the mechanism is wired as intended: e is measured correctly and independently of resolution, no plowing is left, and the removal happens. It is not a prediction. The predictions are in the dynamic gates.
- **Tests (core/tests/contact.rs):**
  - The compaction force is the exact gradient of the column work. Snow includes a groove, a removed band compacted from its own surface, and a lateral memory shift; error ≤ 10⁻⁷ of the force scale.
  - The full Jacobian (compaction + shear + friction) matches finite differences to < 10⁻⁴ with shear and friction both sticking and sliding.
  - A fast version of the gate.
- **Rig (`settle`, 0.3 s).**
  - Identical to before on soft, groomed and hard piste, with and without friction, since a flat drop barely moves sideways.
  - On glacier with friction, the load at a still-ringing instant differs by 7 %, from the shear element's lateral stiffness.
  - Energy never rises over a step, now counting the shear element's stored energy.
  - Wall time is about 50 % higher (deferred, README principle 9).

## Flag: edge hold in a carved turn (expected to fail the next gates)
The decomposition as built is uncoupled: the vertical H_V law alone sets how deep the edge sits, and the lateral capacity is S_f·e at that depth.
- **The arithmetic:** an outside ski in a 1.5 g carved turn at 45° edge angle (≈ 1000 N over 1.2 m: 590 N/m both vertical and lateral).

  | Preset | e from the H_V law | Lateral capacity S_f·e | Short by | e that S_f·e needs |
  |---|---|---|---|---|
  | Soft piste | 2.4 mm | 145 N/m | 4.0× | 9.8 mm |
  | Groomed | 1.1 mm | 130 N/m | 4.5× | 4.9 mm |
  | Hard piste | 0.34 mm | 69 N/m | 8.6× | 2.9 mm |
  | Glacier | 0.11 mm | 34 N/m | 17× | 2.0 mm |

  So the model predicts that no preset can hold a carved turn. Real skiers carve on groomed snow and leave tracks several mm deep, so the model is missing something.
- **Most likely missing mechanism: vertical–lateral coupling.**
  - In soil mechanics, a footing under inclined load has a reduced vertical bearing capacity (bearing-capacity inclination factors; yield surfaces in (V, H)).
  - Mössner's own tilted-plate definition says the same: at lateral failure the stress normal to the face is S_f (F = F_t/sin ϑ on A = L·e/sin ϑ), far below H_V·δ.
  - A laterally loaded edge would therefore cut in until S_f·e carries the load. That gives 2–10 mm depending on snow, which is plausible against carving tracks.
- **Not patched.** It needs its own decision record: a coupled yield surface for the station, with the geotechnical relations as linked extrapolated sources under the evidence policy, and Mössner 2014's full text (paywalled) to see how they got carving to hold.
- **The static-hold and carving-radius gates will show it directly.** They are next.

## Remaining approximations (docs/approximations.md)
- **The snow state rides along sideways for the whole step.** At commit, memory is updated at the true position: compaction under the new footprint, removal of the swept band. In steady sliding the two views agree. Sliding from an elastically unloaded groove into virgin snow creates a little energy at commit (the new snow is imprinted as loaded to its depth). Not yet measured on a dynamic test.
- **No shear along the ski** (a tip pushed into a wall).
- **Removal resets compacted snow to virgin.**
- **Removal order across systems:** within one system removal precedes compaction, but two skis' imprints in the same step are applied system by system.

## Acceptance
- ✅ `lateral_shear` at a 90° blade returns the preset's S_f (within the measured 0.04–0.40 N/mm²), independent of memory cell size and of H_V.
- ☐ An existing groove still guides a ski: needs the dynamic rig (rut guidance now comes through e).
- ✅ The exact-gradient and Jacobian tests are rewritten for the new split.
- ☐ Then static hold on a slope (dynamic rig) and carve→skid. See the flag above.

## Open questions, as resolved
- **1(a) or 1(b):** 1(a), lateral translation only, and it is an exact gradient.
- **Direction of e when the slip reverses inside a step:** e is taken for the trial slip's direction, as the bristle takes μ for its mode. At reversal the trial displacement is near zero, so the switch is continuous in force.
- **Shear along the ski:** not yet. Registered.
