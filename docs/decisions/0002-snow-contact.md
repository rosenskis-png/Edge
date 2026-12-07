# 0002 — Snow contact: vertical columns with memory, energy-gradient forces, bristle friction

**Status:** accepted for compaction, memory and friction. **Sideways resistance is wrong and is redesigned in 0003** (measured: plowing scales with hardness and is 10–100× too strong on hard snow; option 1 below is ill-posed).

## Context
The snow must be a material, not a surface with a friction coefficient: the ski sinks, compacts, leaves a groove, rides in it, and meets a different response the next time it passes. Measured data for compacted piste snow (Mössner et al. 2013, *J. Glaciol.* 59(218):1170–1178) gives:

- **Penetration law.** A flat tool pressed into the snow follows p = H_V·ε, F_n = H_V·V (V = penetrated volume), H_V = 0.04 N/mm³ (fresh snow on pistes) to 90 N/mm³ (late-summer glacier).
- **Edge angle.** For hard snow, penetration does not depend on the tool's tilt up to 60°: compaction is governed by volume, not by face orientation.
- **Lateral failure.** Pushed sideways, the snow fails in shear at S_f = F_t/(L·e) = 0.04–0.30 N/mm² (0.40 on World Cup slopes); S_f(ρ) = −0.047 + 0.00031ρ.
- **Memory matters.** Mössner et al. 2014: a hypoplastic model in which the afterbody stays at the forebody's max-load penetration matched measured trajectories to 0.14–0.44 m; an elastic model was off by 0.6–7.5 m.

## Decision

### Material: vertical columns with plastic memory
- **Column law.** Every point (X, Y) of the snow is a vertical column with sinkage δ below the undisturbed surface z₀ and plastic sinkage δ_p left by everything that has loaded it.
  - Virgin loading: p_col(δ), layered — δ(σ) = Σ D(1 − e^{−σ/(HD)}) + Σ σ/H. One infinite layer is Mössner's linear law; a soft layer of finite capacity over a hard one compacts first.
  - Elastic unload/reload at k_e: p = max(0, min(k_e(δ − δ_p), p_col(δ))).
  - After loading: δ_p ← max(δ_p, δ − p_col(δ)/k_e). A max, so the order contacts write in never matters. Requires k_e > sup p_col' (asserted).
- **Work per unit area** ψ(δ, δ_p) = ∫_{δ_p}^{δ} p dδ' (elastic part stored, virgin part dissipated) in closed form, with ∂ψ/∂δ = p and ∂ψ/∂δ_p = −k_e(min(δ, δ*) − δ_p).

### Memory: sparse triangulated raster
- δ_p stored at the nodes of a 2 mm square grid, in 64×64 tiles allocated only where snow has been loaded; linear on triangles (cells split along a diagonal), so it is continuous and exactly linear along any segment between grid-line crossings.
- Replaces the earlier plan of Lagrangian panels: bounded query cost, robust for any motion, streamable.
- **Limitation:** features narrower than a cell are smeared. On hard snow and ice the micro-groove a sharp edge cuts (tens of µm wide) is not retained.

### Forces: the exact gradient of the column work
- Each contact station is a slab of ski (its tributary length) with the real cross-section: flat base, base bevel, the steel edge rounded with its tune radius, side bevel, top.
- With memory frozen during a step, the slab's contact work is E = ds·Σ_lower faces ∫ ψ(δ(q), δ_p(q))·(−n_z) dℓ (midpoint rule along the ski).
- The force is its exact gradient (core/src/ski/contact.rs):
  - **Vertical support:** p·g per unit footprint, with g the terrain's upward normal (unnormalised).
  - **Sideways support:** −ψ_p·∇δ_p, i.e. only from memory. A ski is held by the walls of the groove it has cut.
  - **Rolling moment:** ψ·(n × ẑ) from the footprint changing with roll.
- **Rejected alternative:** face-normal tractions (−p·n on each face) plus a ψ "wall" at the footprint's sides. It is the gradient only for motion within the cross-section plane. For motion along the ski it misses the slab end caps and can create energy (a ski sliding tail-first gains energy). Replaced.
- **Integration.** Breakpoints at contact onset and at the elastic→virgin crossing are held fixed under differentiation (the force density is continuous there). Breakpoints where a face crosses a memory grid line move with the face: ∇δ_p jumps there, and that motion is the groove wall's stiffness. Holding them fixed gave an 18 % Jacobian error; moving them gives 8·10⁻⁶ (tests/contact.rs).
- **Mapping to nodes.** Station forces reach the two nodes through Jᵀ of the station map (exact virtual work). The map's own second derivative is left out of the Newton matrix: measured ~10⁻⁵ of the contact stiffness.

### Friction: elastoplastic bristle per station
- Tangential anchor displacement z with force −(N/z_ref)·z, |z| ≤ μ·z_ref.
- μ_s while stuck, μ_k while sliding; mode changes at commit.
- N is the snow force's component along each face's inward normal; friction acts at its centroid, in the plane normal to the resultant contact force.
- The slip velocity comes from the same J, so friction power is exactly −F·v ≤ 0.
- **Limitation:** the bristle advances with the step's velocity (z += h·v), so `World::solve_static` sees no friction. Static-hold checks run dynamically.

## Flag: lateral shear failure (blocks the carve→skid gate)
- **What is missing.** The column model only compacts. Pushed sideways into snow, a face either compacts new columns (cost ψ per unit swept area, the "plowing" resistance) or is held by its groove wall (k_e-stiff).
- **How far off it is.** Real snow at the side of an edge fails in shear well before that. Per Mössner's data, the column model's lateral resistance at the side of an edge cut to depth e is H_V·e²/2 per unit length against a measured failure load S_f·e: too strong by H_V·e/(2S_f) ≈ 5–20× at carving depths.
- **What it governs:** skidding, the carve→skid transition, hockey stops, breakaway on ice, and spray.
- **Why not patch it.**
  - A pointwise pressure cap on tilted faces would contradict Mössner's tilted-tool data (compaction governs to 60°).
  - A lateral force cap at the station level is an unreal subsystem.
- **What correct physics needs.** A direction-dependent mechanism: a face advancing laterally into snow shears off a chip (resistance ~S_f·e per unit length, snow displaced and removed from the column), while a face advancing vertically compacts.
- **Options, for decision:**
  1. **Shear-off as a second dissipation mechanism in the column work.** When the lateral work rate per unit length exceeds S_f·e·v_lateral, the excess columns fail: their δ_p is set to the face, the snow is removed (it becomes spray), and the work is S_f·e per unit swept area instead of ψ. Keeps one energy functional with two dissipation branches; needs a sourced S_f per snow type (Mössner gives it).
  2. **A 2D cross-section plasticity model** (Drucker–Prager in the y–z plane per station). Physically richest; an order of magnitude more cost and parameters, few of them sourced.
  3. ~~Recommendation: option 1.~~ **Withdrawn:** option 1 is ill-posed, because the failure mode depends on the direction the face moves, which a column work density cannot express. See 0003.

## Measured on the rig (bench/src/rig.rs, `settle` example)
40 kg carriage on one All-mountain ski, flat snow, dropped from 10 µm, 1 s simulated:

| Snow | H_V (N/mm³) | Max sinkage, h = 0.5 / 0.25 ms (µm) | Fz at 1 s, h / h/2 (N; weight 423) |
|---|---|---|---|
| Soft piste | 0.2 | 224 / 226 | 368 / 371 |
| Groomed | 1 | 59 / 60 | 445 / 448 |
| Hard piste | 10 | 13.4 / 13.6 | 399 / 402 |
| Glacier | 90 | 10.6 / 11.3 | 432 / 439 |

- **Energy.** Frictionless, the total energy (bodies + elastic + stored snow work) never rises over a step. With friction it rises by up to 2·10⁻⁵ J in a step: bristle storage, which the total does not include.
- **Time-step agreement** within 1 % in force and 1–6 % in sinkage at the same instant of a still-ringing response.
- **The rig rings after touchdown; diagnosed (`ring` example).**
  - **The mode:** the 40 kg carriage bouncing on the ski's bending, at 21 Hz (soft piste) to 25 Hz (hard piste).
  - **Its damping:** ζ ≈ 1.5–2.7 % (noisy estimate), from the laminate loss factor plus the binding fixture. The envelope falls by e every ~0.3 s, so it does shed energy, at about the rate the ski's laminate sets.
  - **Snow holds almost none of this mode's energy.** Halving k_e moves the frequency by < 3 % on groomed and not measurably on soft piste: the snow is a near-rigid support for this mode. Its share of the modal strain energy is ≲ 2 %, so snow damping at the measured tan δ ≤ 0.4 would add ≲ 0.4 % to ζ.
  - **Why it rings longer than a ski under a skier:** the fixture is a lossless dead mass on stiff, lightly damped bindings. A real skier's boots, legs and muscles are the dominant energy sink for this mode. The ringing is a property of the test machine, not evidence that the ski or snow is wrong.
  - **Where snow damping does matter:** modes and contacts where the snow is about as compliant as the structure. That means soft snow, an edge-only contact patch on hard snow (small area, so low contact stiffness), and chatter. It is still to be implemented, because it is real and sourced, but it is not the fix for the rig's ringing.

### Data found for elastic-branch damping (not yet implemented)
- **Loss factor of snow** (Mellor 1975, *A review of basic snow mechanics*, IAHS Publ. 114:251–291, Figs 4–5, compiling Chae 1967 and Nakaya 1959): tan δ ≈ 0.04–0.15 over 10–10⁴ Hz, decreasing with frequency. At 500 Hz and −9 °C it is 0.04–0.2 over density, higher at lower density, with "indications that tan δ rises to high values, say 0.4" for surface-layer densities. Strongly temperature-dependent between −5 and −20 °C.
- **Hard-packed snow under a ski base** (Theile et al. 2009, *Tribol. Lett.* 36:223–231, abstract and figure captions only; full text paywalled): about 3 µm of elastic rebound on unloading, plus delayed-elastic (viscoelastic) recovery that is complete after unloading, and a load/unload hysteresis loop. Supports the model's structure: plastic compaction, a stiff elastic branch with a small recoverable part, and a rate-dependent elastic branch.
- **Rejected as sources:** fitted spring–damper contact laws in skiing simulations (e.g. arXiv 2411.08056 takes a Hunt–Crossley law from a piston–cylinder study and fits it to trajectories). They are curve fits, not snow data.
- **Implementation options:**
  1. Kelvin–Voigt on the elastic branch with c = (tan δ/ω_ref)·k_e. This is the ski laminate's approximation: exact at ω_ref, and it over-damps above it, opposite to the measured trend.
  2. A Zener / Maxwell-branch column with one internal state per column. It can match a flat-to-decreasing tan δ over 10–1000 Hz, and its state would live in the short-term memory.
  - Presets then need density (also needed for S_f(ρ)) and temperature.

## Other open items
- **Deep snow and powder.** Mössner covers compacted piste snow only. The layered law can represent soft-over-hard, but powder needs sourced pressure–sinkage data, and deep snow needs the ski's top surface in the column model (snow above the ski).
- **Breakable crust** needs a plate (bending + fracture) layer; columns cannot represent it.
- **k_e** (elastic reload stiffness) is provisional at 10·H_V: no source.
- **Ice** beyond H_V = 90 N/mm³ is hardness-limited and unsourced.
- **μ_s** and **z_ref** are unsourced.
- **Step size.** BDF2 needs h ≤ 0.5 ms to keep 100+ Hz modes accurate (decision 0001); contact stiffness on hard snow may set a tighter bound. The convergence gate decides.
