# 0003 — Sideways snow resistance: keep the column law, resolve the edge

**Status:** revised 2026-12-07; not implemented. Version 1 proposed replacing plowing with a Mössner shear element. It is withdrawn: it rested on comparing the model at a prescribed depth against an onset strength, which is the wrong test for skiing. Its evidence is kept at the end, reinterpreted. The next thread starts here.

**Standing (2026-12-09):** implemented through the column contact (0010): sideways resistance from the column law at the resolved edge, plus crushing friction μ_c (results d). The station contact's step sweep and bridges (result c) were removed with it on 2026-12-09. Still open: steep faces at small attack angle (γ), the rate-dependent reload (also the grip cap's lever, 0010), μ_c's snow-state dependence, the 0–15° blend.

## What changed
In skiing the load is given and the depth is the response. Machining of snow and ice under those conditions has been measured (Komissarov 2021, Sports Eng. 24:4, synthesising Tada & Hirano, Tada & Kobayashi and Lieu & Mote): the sideways force is F_c ≈ N·tan Ψ to 1.45·N·tan Ψ, with little dependence on hardness. The snow pushes back almost normal to the base. Hardness sets the depth, not the ratio.

The column-work gradient gives the same result in its sharp, rigid-plastic limit. Every column under a face of slope tan Ψ contributes ∂W/∂y = tan Ψ·∂W/∂z, so F_c = N·tan Ψ.

Version 1 found the model "10–100× too strong on hard snow", but only at a fixed 1 mm depth. On hard snow, a skier's load reaches only a fraction of that depth.

Mössner's S_f (2013) is the force at which a plate pushed sideways at a fixed depth starts to shear the snow. That is a different quantity, and Mössner reports that Merchant cutting theory does not predict it.

## Evidence (bench/examples/machining.rs)
- **Setup:** a 0.3 m uniform tool edged at Ψ, carrying 700 N/m (load control). It is pushed sideways the way its base faces, imprinting as it goes, with the depth solved at every step. Friction is excluded, and the edge radius is 0.05 mm.
- **Reported:** the mean F_c/N over the second half of the travel. At 45°, tan Ψ = 1.

| Memory cell | 2 mm | 1 | 0.5 | 0.25 | 0.125 | 0.0625 |
|---|---|---|---|---|---|---|
| Groomed (depth 1.08 mm) | 0.475 | 0.522 | 0.659 | 0.723 | 0.750 | 0.759 |
| Hard piste (depth 0.32 mm) | 0.147 | 0.279 | 0.441 | 0.524 | 0.623 | 0.655 |

Glacier at 2 mm: 0.03.

Sensitivity to the elastic reload stiffness (groomed, 0.125 mm cell):

| k_e | 2·H_V | 10·H_V (current) | 100·H_V |
|---|---|---|---|
| F_c/N | 0.313 | 0.750 | 0.871 |

What this shows:
1. **The mechanism is right; the resolution is wrong.**
   - At the game's 2 mm raster, hard snow holds at 15 % of the measured value and glacier ice at 3 %. In play, edges would wash out on firm snow for a numerical reason.
   - Results converge only with cells ≲ depth/10, which is 30 µm on hard snow and less on ice.
   - Two-scale memory, or something that replaces it, is back on the critical path.
2. **The unsourced elastic constant sets the converged value.**
   - In the column law the groove floor behind the edge springs back by p/k_e. It then bears on the trailing corner and carries load the cutting face never sees.
   - The deficit fits 1 − F_c/N ≈ 0.12 + 1.2·H_V/k_e. That is a three-point fit, not a law.
   - The 0.12 floor is unexplained. Suspects: the 0.05 mm edge radius against a 1 mm depth, or residual resolution.
3. **k_e should not be a per-snow constant.**
   - The elastic (Winkler) stiffness of a strip of width B on an elastic half-space is k ≈ 0.65·E/(B(1−ν²)) (Vesić 1961, the twelfth-root stiffness-ratio factor dropped: it stays within about 3× of 1 for any plausible ski).
   - For dry, bonded snow, E spans three or more orders of magnitude across field densities (Mellor 1975, Fig. 2; values not yet read off the plot). Take roughly 10⁷–10⁹ Pa.
   - Under the edge (B ≈ 1 mm) that gives k_e ≈ 10–1000·H_V for groomed snow. Under a wide base on soft snow (B ≈ 50 mm) it gives ≈ 0.2–20·H_V.
   - The fixed 10·H_V is plausible for the base and probably too soft at the edge. The springback deficit in point 2 is therefore likely an artefact.

## Plan
1. **Resolve the edge without a fine raster everywhere.** Prototype against the gate in this order:
   - **(a) Facet memory (recommended).**
     - Each memory cell stores the profiles of the last K committed ski cross-sections that cut it: each a convex wedge (base plane and sidewall plane, with the edge's roundness), instead of one depth per cell.
     - Each profile is extruded along its vertices' outline (the edge line for the edge), not the centreline: 2026-12-08, see 0007. So are the ends of the step sweep's strips (the lines through the vertices along their outlines), not lines of constant u.
     - Plastic depth is δ_p = max over those cuts. The column work integrates analytically over the cell: depth is piecewise linear, so the work is piecewise quadratic.
     - A straight cut is then exact at any cell size, and the cost is K per cut cell.
     - Risk: skidding leaves many overlapping cuts. Pruning down to K must never raise the floor.
   - **(b) A fine raster band following each edge** (two-scale memory, 0002). It is simpler, but at 30 µm × 2 mm cells it still needs about 10⁵ cells per edge. The band is world-fixed while the ski rotates.
2. **Replace k_e with measured reload rheology (Theile et al. 2009).**
   - The E/B idea below is superseded: Theile shows bulk (matrix) elasticity is negligible under a ski (0.5 µm of 22 µm at 150 kPa), and ≈ 20 µm is *delayed* elasticity in the surface grain layer, recovered with τ ≈ 21 ms (Kelvin K ≈ 1.3·10¹⁰ Pa/m, c ≈ 2.7·10⁸ Pa·s/m per area, hard snow).
   - Model: a stiff instantaneous reload spring in series with a Kelvin element whose state (delayed deflection) lives in memory and relaxes over time. Under a skidding edge the trailing corner passes in ≈ 0.3 ms, so the floor cannot spring back onto it: hold moves toward the stiff end of the sweep (0.87 at 100·H_V).
   - Open: Theile measured one snow; how K and τ vary with state is unsourced.
   - Superseded idea: k_e = 0.65·E(state)/(B(1−ν²)), with B the width of the contact patch at the station.
   - This needs E(ρ): read Mellor's Fig. 2, and request under-ski values from Theile et al. 2009.
   - Until then, report the gate at both 10·H_V and 100·H_V.
3. **Removal stays open (0005).** The model compacts what a real edge cuts away as a chip.
   - Under load control, the work per unit sweep is N·tan Ψ either way.
   - This choice changes the groove left behind and the spray mass, not the hold.
4. **No shear element.** S_f stays in constants.md as measured onset data. A use for it must come from a test that fails without it.

## Acceptance
- **Convergence and the theoretical limit.** `machining` at the game's raster, Ψ = 30–60°, all presets:
  - frictionless F_c/N within 5 % of its converged value;
  - the converged value ≥ 0.9·tan Ψ when the depth is much larger than the edge radius (the frictionless machining limit is tan Ψ).
- **With bristle friction included:** within the measured band, tan Ψ to 1.45·tan Ψ. Since 2026-12-07 (d), with μ_c: F_c/N − tan Ψ = 0.19 ± 0.03 at Ψ = 15–45° (Tada 2014; no data at 60°).
- **Edge tune.** On ice, F_c/N falls when the depth is ≲ the edge radius (DULL against SHARP; Komissarov's edge force). Qualitative until there is data.
- **Existing tests.** Grooves still guide, and the exact-gradient and Jacobian tests pass.
- **Then the dynamic rig:** static hold on a slope, and carve → skid.

## Version 1 evidence, reinterpreted (bench/examples/lateral_shear.rs)
- **Test:** depth prescribed at e = 1 mm and the tool pushed sideways.
- **Result:** the model's implied S_f ≈ 0.45·H_V·e, i.e. groomed 0.45 N/mm² and hard piste 4.5 N/mm². It converged at cells ≈ e/4, and at e = 0.2 mm it was unconverged down to 0.25 mm cells.
- **What still holds:** the resolution finding.
- **What does not:** the comparison against S_f (0.04–0.40 N/mm², Mössner 2013), which pitted a depth-controlled plowing force against an onset strength.
- **A version 1 hazard that remains:** at 2 mm cells, under-resolution can make results look right for the wrong reasons. The gate must test converged resolution.

## Update 2026-12-07: the column law, not the resolution or k_e, is the remaining cause
0006 P6 (snow lab, Abele & Gow 1976, Federolf 2005, Fukue 1977, Tada & Hirano 2002) replaces the linear column law with a crush plateau (L5): an elastic ramp to the onset σ_b, then constant σ_b, then slow hardening. Under a plateau, crush work is σ_b × crushed volume, so the existing column-work gradient on the existing vertical-column memory gives a reaction normal to the face and linear in depth. That is what Tada & Hirano measured on snow (P_H ≈ σ_b for every edge and attack angle; face friction 9–22°). The elastic reload that caused the 0.76·tan Ψ shortfall shrinks to δ_e = σ_b/k ≈ 0.07 mm.
**Next:** put L5 into `ColumnLaw` (keep the energy and exact-gradient structure; the plateau makes p(δ) concave, so revisit `crossing`'s convexity assumption), add face friction from the existing bristle model, and rerun `machining`. Gate unchanged: F_c/N within tan Ψ … 1.45·tan Ψ, edge-tune effect, tests.

### Result 2026-12-07: L5 implemented; the remaining lever is the edge-scale elastic stiffness
`machining 700 crush` / `crushdiag`, 45°, friction excluded, Federolf average piste (σ_b 0.2 MPa, h 0.05 GPa/m):

| k_e | δ_e = σ_b/k_e | cell | depth | F_c/N |
|---|---|---|---|---|
| C = 0.5 GPa/m (plate unloading) | 0.40 mm | 2 mm | 2.57 mm | 0.709 |
| C | 0.40 mm | 0.5 mm | 2.57 mm | 0.709 |
| 10·C | 0.04 mm | 2 mm | 2.58 mm | 0.945 |
| 10·C | 0.04 mm | 0.5 mm | 2.58 mm | 0.945 |

Hard piste with C: 0.672 at 1.48 mm.
- **Resolution is settled.** Facet memory makes the 2 mm raster exact here.
- **Why.** For every column under the leading base face, a sideways step dy deepens it by tan Ψ·dy, so the base face alone gives F_c = tan Ψ·N_base under any column law. The shortfall is the trailing face: the crushed floor springs back by ≈ δ_e, adding vertical load that pushes the tool forward. Roughly F_c/N ≈ (1 − r)/(1 + r) with r ≈ δ_e/(2e), plus a small hardening term. My earlier "δ_e ≈ 0.07 mm" used the piston ramp. With Federolf's plate-scale unloading C, δ_e is 15 % of the depth.
- **Which k_e the edge sees.** Two sources say the springback under a passing edge is small:
  - Unloading stiffness rises as the contact shrinks (0006 P6 item 2: plate C 0.15–1.15 GPa/m vs grain-scale Theile ≈ 13 GPa/m), and the trailing springback zone is only ≈ δ_e wide.
  - Theile's reload is ≈ 90 % delayed (τ ≈ 21 ms), while the trailing face passes a point in well under a millisecond.

  So k_e at the edge should be ≥ 10·C, which gives 0.95·tan Ψ before face friction. With Tada & Hirano's face friction (9–22°) that lands inside the measured band, tan Ψ … 1.45·tan Ψ.
- **Not done yet.** A contact-size- or rate-dependent k_e (stiff at the edge, plate-scale under the base, where rebound governs groove riding) is the next model change. The single-constant alternative, Theile's k_e everywhere, would make base rebound ~25× stiffer than Federolf measured.

### Result 2026-12-07 (b): near-surface k_e, face friction, and a time-step artifact
**Which stiffness.** Theile's 20 µm recovery was measured on a 5 mm-thick sample, so it is a near-surface property: K ≈ 0.75–1.3·10¹⁰ Pa/m, bulk excluded. Federolf's plate C (0.15–1.15 GPa/m) is mostly bulk compliance, ≈ E/a over a ≈ 0.1 m plate. Under a ski that bulk term is a smooth settlement, p̄·b/E of tens of µm, uniform across a station, so it changes no contact geometry. It is not modelled (feel: contact frequency only).
- The crush-front states now use `KE_SURFACE` = 1·10¹⁰.
- `federolf_plate` keeps k_e = C for comparison.

`machining 700 crush <deg>`, cell 2 mm, 240 steps, F_c/N in units of tan Ψ:

| state, k_e | μ | 15° | 30° | 45° | 60° |
|---|---|---|---|---|---|
| average, plate C | 0 | 0.65 | 0.74 | 0.71 | 0.57 |
| average, surface | 0 | 0.93 | 0.95 | 0.96 | 0.94 |
| average, surface | μ_k 0.04 | 1.09 | 1.04 | 1.04 | 1.03 |
| hard, plate C | 0 | 0.52 | 0.67 | 0.67 | 0.44 |
| hard, surface | 0 | 0.90 | 0.93 | 0.93 | 0.82 (0.87 at 1 and 0.5 mm cells) |
| hard, surface | μ_k 0.04 | 1.06 | 1.02 | 1.01 | 0.85 |

The residual below tan Ψ has two causes:
1. **Springback, set by k_e.** Hard at 60°, 0.5 mm cells: 0.87 / 0.95 / 0.95 at k_e = 10¹⁰ / 10¹¹ / 10¹². Theile's delay says a passing edge (≪ τ) sees the instantaneous stiffness (≥ 10¹¹), which would remove this. That needs a rate-dependent reload, a Zener column. In it the virgin curve must be indexed by plastic rather than total sinkage. Deferred: it matters only where the springback width is a sizeable fraction of contact width (hard snow, high edge angle).
2. **A time-step artifact, ≈ 5 % here.** Average, 15°, k_e 10¹¹: 0.95 / 0.97 / 0.99 at 240 / 480 / 960 steps (`STEPS`).
   - **Cause.** The force at a new pose uses memory imprinted at the old pose. The strip the edge swept in between is still unimprinted, so the trailing face crushes it at virgin pressure, and that pushes the tool forward.
   - **Size.** The error is ≈ dy·tan Ψ/e. The game has the same structure each step (imprint after commit). In a skid at Ψ 20°, e ≈ 1 mm, h = 0.5 ms, the error is ≈ 18 % at 1 m/s sideways and ≈ 50 % at 3 m/s: a purely numerical loss of hold with skid speed.
   - **Fix.** Evaluate the force against memory that already includes the floor swept from the step's start pose to the trial pose. This is the incremental potential of rate-independent plasticity: the work of the columns crushed within the step is counted at their maximum depth, and the backward-Euler counterpart of the frozen-memory, forward-Euler update. Next.

**Face friction.** Using the existing station bristle at μ_k it adds ≈ 0.04–0.15·tan Ψ. With the surface k_e, 7 of 8 cells land in tan Ψ … 1.45·tan Ψ; hard at 60° fails (cause 1).
- Tada & Kobayashi's "tan Ψ + 0.2, independent of angle" (2–5 m/s) is not a face-friction shape: it needs φ ≈ 10° at 15° but ≈ 3° at 60°.
- An additive, angle-independent sideways term is what Mössner's S·ε onset also shows (0006 P6 item 3). Shear failure of the snow is the candidate. Open.

### Result 2026-12-07 (c): the step sweep (incremental plastic update)
**Model.** Within a step, the contact now sees the memory committed at the step start plus the floor each section vertex swept since. That floor is a "bridge": a plane over the band between the vertex's old and new across-ski position. Each sweeping vertex is also resisted by D·ds per unit sideways advance. D is the work to crush the column at the vertex from its old δ_p to the vertex's depth, less the elastic part given back.
- **Why both parts.** This is the incremental potential of rate-independent plasticity, W = (column work over memory + bridges) + (work dissipated in the swept strips). With the bridges alone the hold got worse (0.44 against 0.55 frozen in the unit test).
- **Where frozen memory gets its sideways force.** In the tool-attached column work, the sideways force comes only from ∇δ_p. Snow first covered within the step has ∇δ_p = 0, so with frozen memory its crushing gives no sideways force. The trailing face's re-crushing of the swept strip had partly hidden that.
- **What the flux gives.** For a straight cut the flux term gives F_c = tan Ψ·N_base exactly at any step.
- **Dropped term.** The variational form's strip-depth terms are left out. They add O(step) vertical support that a real constant-depth cut does not have.
- **Numerical choices:**
  - The bridges are built from the trial vertex inside the differentiated evaluation, so Newton sees the strip's true stiffness, not k_e against a floor held fixed. Without this the settle phase did not converge.
  - The sweep blends in over 10–20 µm of sideways travel per step (`SWEEP_RAMP`). Cutting is rate-independent, so the sideways resistance is set-valued at rest, like dry friction; at fine steps near rest this stalled Newton.
- **Rotation.** Rotation within a step is ignored, as in the imprint.

**Checks:**
- **Unit test** `step_sweep_removes_step_dependence` (fixed depth, 45°, 1 mm step). F_c/N is 0.9595 after one step and 0.9595 after ten; frozen memory gives 0.5504.
- **Jacobian** against finite differences to < 10⁻⁴ with the sweep on, groomed and crush snow.
- **Machining** (average, 45°, k_e 10¹⁰): 0.966 at both 30 and 240 steps.
- **Skid** (`skid`, rig, 40 kg, 20° edge, 1 m/s sideways, average piste). Deceleration over 20 ms:

  | h | 1 ms | 0.5 ms | 0.25 ms | 0.125 ms |
  |---|---|---|---|---|
  | with sweep (m/s²) | 10.29 | 10.36 | 10.60 | 10.67 |
  | frozen memory (m/s²) | 9.40 | 9.82 | 10.34 | 10.53 |

  At 1 ms that is a 4 % error against 12 % frozen. What remains is dynamics: the ski climbs its groove wall. Newton effort is the same: 5.7 against 5.6 iterations per step.

**Machining table with the sweep** (`STEPS=60 machining 700 crush <deg>`, 2 mm cells), F_c/N in units of tan Ψ:

| state, k_e | μ | 15° | 30° | 45° | 60° |
|---|---|---|---|---|---|
| average, plate C | 0 | 0.68 | 0.74 | 0.71 | 0.57 |
| average, surface | 0 | 0.97 | 0.97 | 0.97 | 0.95 |
| average, surface | μ_k | 1.13 | 1.06 | 1.04 | 1.03 |
| hard, plate C | 0 | 0.53 | 0.68 | 0.67 | 0.50 |
| hard, surface | 0 | 0.92 | 0.94 | 0.93 | 0.88 |
| hard, surface | μ_k | 1.08 | 1.03 | 1.01 | 0.94 |

- **Resolution.** Hard 60° gives the same at 0.5 mm cells (1.520), so the earlier "2 mm unconverged" reading was the step artifact.
- **Gate** (tan Ψ … 1.45·tan Ψ): 7 of 8 pass. Hard 60° misses at 0.94, from springback at k_e 10¹⁰. Theile's delay predicts the instantaneous stiffness under a passing edge, which would lift it to ≈ 1.0 (b, cause 1).
- **Speed.** Tada & Kobayashi's angle-independent +0.2 at speed is still unexplained (shear failure, 0006 P6 item 3).

### Result 2026-12-07 (d): Tada 2014. The low-angle excess is crushing friction, not face friction
**Source.** Tada N. (2014), "Measurement of compacted snow cutting forces for analysis and design of a snow ski and a snowboard", *J. Ski Sci.* 11(1):81–86. Japanese text, English figures.
- **Rig.** Steel cutter, Ra 1.6 µm. Edging angle α = 15 / 45 / 90° (rake α − 90°). Attack angle γ = 15 / 45 / 90°, the angle between edge and cutting velocity, so γ = 90° is a pure sideways cut. V = 1 / 3 / 5 m/s. Depth d_c = 3–6 mm.
- **Snow.** Dendritic snow compacted to 361 kg/m³, −6 °C, cut within 30 min (unsintered).
- **Forces.** F_H runs along the velocity, F_T lies in the cut plane perpendicular to it, F_V is normal to the cut plane. Each is reported as P = F/(edge length in contact · d_c). Force ∝ depth was checked in earlier work.
- **Second snow.** Fig. 9 adds Tada & Kobayashi 2005's granular snow (554 kg/m³, −4.2 °C) at γ = 15°, V = 3 m/s.

**Edge frame.** Values are read by eye, ±10 kPa. Across the edge: F_c = P_H sin γ + P_T cos γ. Along it: F_a = P_H cos γ − P_T sin γ.

| snow | α | γ | F_c | F_a | P_V (kPa) | F_c/P_V | − tan α |
|---|---|---|---|---|---|---|---|
| compacted | 15° | 15° | 199 | 29 | 415 | 0.48 | 0.21 |
| | | 45° | 223 | 18 | 495 | 0.45 | 0.18 |
| | | 90° | 225 | 0 | 490 | 0.46 | 0.19 |
| | 45° | 15° | 105 | 18 | 90 | 1.17 | 0.17 |
| | | 45° | 138 | 11 | 110 | 1.25 | 0.25 |
| | | 90° | 145 | 0 | 125 | 1.16 | 0.16 |
| | 90° | 15 / 45 / 90° | 68 / 67 / 110 | 13 / 4 / 0 | ≈ 10 | | |
| granular | 15° | 15° | 107 | 13 | 240 | 0.45 | 0.18 |
| | 45° | 15° | 47 | 3 | 40 | 1.18 | 0.18 |

1. **Attack angle hardly matters per unit edge length.** At α = 15°, F_c and F_V stay within 12 % from γ = 15° to 90°. Motion along a straight edge is nearly invisible, which is what a rate-independent column model predicts.
   - Exception: steep faces at γ = 15° lose 27 % (α = 45°) and 39 % (α = 90°), in F_c and F_V alike. A candidate is oblique chip flow along the edge.
   - Not modelled: one snow, three angles.
2. **The column identity holds across edge angle.** At γ = 90°, P_V·tan α = p̄ is 131 kPa at 15° and 125 kPa at 45°. At 90°, F_c = 110 ≈ p̄ as well. The crush work sets F_c, and the face normal sets F_V = F_c/tan α (before the excess).
3. **The excess is 0.19 ± 0.03, flat.** F_c/F_V − tan α takes this value in all eight cutting cases: both snows, both α, every γ. This rules out face friction three ways:
   - As a friction angle it would need μ = 0.17 at 15° but 0.08 at 45°.
   - At γ = 15° about 96 % of the face's slip runs along the edge, so isotropic face friction would put only about a quarter of itself across. Yet the excess does not change.
   - The along-edge drag F_a ≈ 0.04–0.07·N (granular 0.05) bounds the face friction coefficient itself.

   So the excess resists crushing across the edge, is proportional to the vertical load, and ignores the along-edge slip. Call it crushing friction μ_c.
   - Mechanism (hypothesis, not needed by the model): freshly crushed snow is dragged across with the face and shears on a near-horizontal plane under the crushed layer, a Coulomb plane loaded by F_V. Along the edge nothing new is crushed, so the face slides over a formed track. A dead zone in negative-rake cutting is the analogy.
4. **Speed.** Fig. 6 shows no dependence over 1–5 m/s, i.e. across-edge speeds of 0.26–3.5 m/s. Cutting is rate-independent, as modelled. Theile's 21 ms reload delay leaves no visible trace at these speeds (Fig. 6 shows only P_T at α = 45°).
5. **Magnitude.** p̄ ≈ 128 kPa lies between Federolf's soft and average states. The granular snow is weaker despite its density (p̄ ≈ 64 kPa at 15°): it is unsintered, with few bonds.

**Model.** μ_c = 0.15 (`MU_CRUSH`) is the 0.19 excess less the model's face friction μ_k = 0.04, which acts across the edge in a sideways cut.
- It multiplies the vertical load of each quadrature point.
- A face-slope gate requires the face to rise ahead of the motion, s = (n·ĉ)/(−n_z)·sgn(du) > 0. Plastic loading needs both yield and a positive crush rate, and a flat base sliding over its own imprint is at yield but crushes nothing. The gate is C² from 0 at s = 0 (physics) to 1 at s = tan 15° (`CRUSH_SLOPE`, the lowest angle measured). The blend between is an assumption.
- Each point is weighted by χ = (δ − δ_p)/(δ* − δ_p), clipped to [0, 1]: 0 at the reload start, 1 on the virgin branch. The weight is continuous, so the band's ends stay fixed under differentiation.
- The force is horizontal, perpendicular to the ski axis. It opposes the station's across-ski travel since the last commit, with the same `SWEEP_RAMP` blend as the crush-work flux.
- Rotation within a step is ignored, as in the sweep. It does nothing while the ski presses straight down or runs along its axis.
- The travel ramp is C² (smootherstep): with the C¹ smoothstep the settle stalled at h = 0.5 ms, Newton cycling at the 10 µm ramp scale.
- A first version took its sense from the sweep's bridges. Bridges appear only when a vertex cuts rather than presses (its path is shallower than its face), so μ_c switched on and off and the skid rig's settle stopped converging. Keyed to the station's travel alone, it is continuous.
- Snow-state dependence is unknown: two snows give the same 0.19.

**Machining with μ_c** (`STEPS=60 machining 700 crush <deg>`, 2 mm cells, surface k_e), excess F_c/N − tan Ψ. Tada: +0.19 ± 0.03 at 15° and 45°.

| state | friction | 15° | 30° | 45° | 60° |
|---|---|---|---|---|---|
| average | μ_c | +0.140 | +0.131 | +0.113 | +0.052 |
| average | μ_c + μ_k | +0.185 | +0.187 | +0.196 | +0.200 |
| hard | μ_c | +0.123 | +0.108 | +0.076 | −0.075 |
| hard | μ_c + μ_k | +0.168 | +0.163 | +0.158 | +0.042 |

- **Gate.**
  - Average is within Tada's band at every angle.
  - Hard is within it at 15–45° (no data at 60°). Its 60° shortfall is the springback deficit of (b), cause 1, which the frictionless rows show.
  - In units of tan Ψ, average with μ_k is 1.69 / 1.32 / 1.20 / 1.12. That is above the old 1.45·tan Ψ synthesis band at 15°, where Tada measures 1.71.
- **Flat ski** (`skid 1 0`): unchanged by μ_c, decelerating at 0.33 m/s² ≈ μ_k·g. At 5°, μ_c is partly gated on (2.21 → 2.58 m/s²).
- **Skid** (`skid 1 20`, sweep on). Deceleration at h = 1 / 0.5 / 0.25 / 0.125 ms:

  | | 1 ms | 0.5 ms | 0.25 ms | 0.125 ms |
  |---|---|---|---|---|
  | with μ_c (m/s²) | 13.86 | 14.21 | 14.65 | 14.75 |
  | without μ_c (m/s²) | 10.29 | 10.36 | 10.60 | 10.67 |

  - The +35 % matches the lateral ratio (tan 20° + μ_k + μ_c)/(tan 20° + μ_k) ≈ 1.37. The reported snow force gives F_y/F_z = 0.53.
  - The step spread is 6 % (4 % without μ_c). It is dominated by the 20 ms window, in which the ski climbs out of its groove.
  - Newton effort is unchanged: 5.8 iterations per step at 1 ms.
- **Fixed with it.** `commit` records the new position before it evaluates the station report, so a term reading `last_commit` saw zero travel. The plan now carries the position at planning time.
- **Open.**
  - At γ = 15°, steep faces cut 27–39 % lighter per unit edge length in Tada's data. The model is invariant there.
  - Snow-state dependence of μ_c is unknown.
  - Edge angles 0–15° are an interpolation.

### Result 2026-12-07 (e): a continuous memory field
**Superseded 2026-12-08 by decision 0009.** Halos are a penalty method for continuity: neighbours still disagreed by up to mm on their borders, and the 50:1 ramp carried load under a face (CA settle: Δ 2.3·10⁴ N). The memory now stores its detail on grid edges, which neighbouring cells share. The solver change (Levenberg–Marquardt on non-descent directions) below stands.

**Symptom.** Settles stalled in Newton (one-ski rig on flat hard snow at step 258–295; the sledge within 0.1 s). A jump finder (`World::jump_report`) located the cause: one station's force changed from −0.13 to −2214 N under a 10⁻⁸ perturbation of the iterate, on a 10⁻¹⁴-long piece next to a face vertex.

**Cause.** δ_p jumped across the borders of detailed cells.
- A facet's concave groove sits above the neighbour's node chord.
- Frozen corners lag the live nodes the plain neighbour uses.
- The 4-facet cap drops or bakes facets in one cell only.

The contact handled jumps exactly, with a line term ψ·(…)/dn at each piece end on a cell border. The work of a discontinuous field is itself discontinuous in the pose wherever a face lies along the jump line, and the term blows up as dn → 0. No solver converges on that.

**Fix: halos** (`memory.rs`). Each cell's field also reaches into its 8 neighbours:
- A detailed cell contributes its own terms (frozen-corner triangle, facets) on the side or corner facing the neighbour.
- A detailed cell receives the live raster from each plain neighbour.
- Each halo is less HALO_SLOPE = 50 times the L∞ distance from its source.
- The field is the max of a cell's own terms and the halos reaching it. Every term is continuous and meets its source's own field on their shared border, so the max is continuous by construction.
- Where neighbours agree the halos never win. Where they disagree, the field follows the higher side and falls off at 88.9° over (disagreement)/50: 1 µm per 50 µm.
- A halo is dropped one cell on, where it is 0.1 m below its source. This assumes neighbours never disagree by more than that.
- Pieces now break where a halo meets the own field (lines move with the face as before). Halos that cannot rise above the own field over a piece or point are skipped, using a per-cell upper bound; this is exact.
- With δ_p continuous, the memory's line terms would cancel between pieces. They are dropped, since near dn → 0 their roundoff would not cancel. `Breakpoint::jump` keeps them for the one remaining jump, a bridge's fixed band end.

**Solver.** The fix exposed a second stall: Newton 2-cycling between states A and B. Φ descended to B; at B the Newton direction pointed back to A and climbed Φ. A max of planes in δ_p makes the work concave where a face rides a ridge, so J is indefinite there, and the ‖G‖ fallback accepted the climb. Now a direction that climbs Φ is regularized (Levenberg–Marquardt) until it descends, so Φ stays the only merit function (0001).

**Evidence.**
- Unit tests:
  - continuity, with neighbours whose own fields jump by > 10⁻⁵ m, holds to the slope bound at 10⁻¹¹ m from every border;
  - breakpoints with and without halo skipping agree;
  - each piece is one plane.
- `settle_check 0.67 35 0` (one ski, flat hard snow, 300 steps) now completes with μ on and with μ = 0. Before, it stalled at step 295 / 258; with continuity alone, at 270 / 265 (the cycle).
- Unchanged: the machining gate table above, to the third decimal at every angle and state; skid at 1 ms, 13.86 / 12.92 m/s² with / without the sweep; Newton iterations per step.
- Cost: +8 % on `skid 1 20`, after looking up each piece's plane once (the first version was +84 %).
- On a facet-heavy memory (the sledge, 2 skis, ~20 000 facets) the breakpoint search dominated: 10–20 million line pairs per step. Exact pruning before the pairwise search cuts the pairs 12×. A line some other line of its group lies on or under at both interval ends can never be that group's min inside; a group under another group's chord at both ends can never be the max. Further speedups: the own field is evaluated before any halo, and detailed cells live in a hash map, so the 3×3 lookup is O(1). Together 735 → 434 ms per step on the sledge, with bit-identical iterates.

