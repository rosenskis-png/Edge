# 0006 — One snow: continuous local state, one set of laws, emergent "types"

**Status:** proposed. This is the frame the other snow decisions (0002–0005) are held to. Nothing in the code is "powder", "hard pack" or "crud". A location has a snow *state*, every location obeys the *same laws*, and what a skier would call a type is a region of behaviour that comes out of the state and the ski's motion.

Rock and other non-snow materials stay separate (non-penetrable, own friction). Ice is snow at the dense limit, not a separate material.

## Where things stand (audit)
**Already one law everywhere:**
- the column compaction law (0002) with layers, memory, elastic reload and exact-gradient forces;
- bristle friction;
- the flowing-layer friction (0004).

**Types in disguise:**
- **Presets.** `soft_piste`, `groomed`, `hard_piste`, `glacier` are four H_V values. They are fine as test fixtures, but nothing beyond tests may select behaviour by name.
- **k_e = 10·H_V.** An unsourced ratio that ties elastic stiffness to hardness.
- **Friction constants.** μ_s, μ_k are constant; they should depend on temperature, speed and water.
- **S_f(ρ).** A density-only regression. The data say density is nowhere near enough (below).

**Missing:**
- a density field;
- microstructure, damage and sintering state;
- inertia of displaced snow (0005);
- lateral coupling of stiff layers (crust as a plate);
- water and temperature.

## What the data say about "properties" (Mössner et al. 2013, full text read)
- **Conditions:**
  - 236 penetration and 108 shear tests on groomed Alpine slopes, density 420–740 kg/m³;
  - penetration tool L = 200 mm, W = 62 mm, edge angle 0°–60°, quasi-static loads 12–492 N;
  - shear measured at the *onset* of failure only.
- **Results:**
  - **H_V shows no relation to density** (p = 0.99) or to drop-cone penetrometer hardness (p = 0.83), while it spans 0.04–90 N/mm³.
  - **S_f relates only weakly to density:** S_f = −0.047 + 0.00031ρ, rmse 0.059 N/mm² on values of 0.04–0.40.
  - **H_V and S_f are independent of each other** (n = 35, p = 0.52).
- **Consequences:**
  1. A density-only snow state cannot produce real snow. At the same density, snow differs by three orders of magnitude in compaction resistance, because of bonding, sintering, temperature and water.
  2. At least **two independent mechanical properties** exist even within groomed snow:
     - resistance to further compaction (H_V);
     - bond strength in shear (S_f).
  3. Edge hold comes from both. The edge sinks to e ≈ √(2F·tan θ/(H_V·L)) and holds S_f·e·L. So grip ∝ S_f/√H_V.
     - "Ice" (tiny e despite strong snow) emerges from H_V and S_f, with no ice type.
     - So does "soft snow that holds" (deep e).
- **Two findings that correct earlier plans:**
  - **Locality.** The volume law F_n = H_V·V holds across edge angles 0°–60° with only a 15 % trend, (0.99 + 0.14θ)·H_V·V, although the contact width changes from 62 mm to a few mm.
    - So the compaction response is local: each point's pressure depends on its own depth, which is the column model's assumption.
    - My first guess, that H_V hides a zone depth proportional to contact width (so wider skis would see lower H_V), is refuted by this data.
    - The zero-intercept linear rise of pressure with depth remains physically unexplained (open problem P2).
  - **Machining theory fails at the onset of failure.** Merchant's shear-plane theory (S_f = 2S·cot((θ − ψ)/2)) predicts a steep rise of shearing resistance at low edge angles. Measured S_f is flat on hard snow and falls slightly on soft snow (S_f = 0.059(1 − 0.266θ)).
    - 0005's plan to use cutting theory for the advancing face must explain this, or not be used.
    - Candidate explanation (hypothesis): a wedge of compacted snow forms at the edge (the "dead zone" of soil cutting at large cutting angles). The failure plane is then set by the wedge, not the edge angle.
    - Continued (dynamic) shearing was not measured. Its speed dependence is still unsourced.

## Proposed: the snow state
**Per layer of each column**, evolving in play. Every mechanical parameter the laws read is a function of this state, through sourced relations where they exist (level 2). Where they don't, the parameter is carried as a state field with a sourced range (level 1). Level 1 already removes types; level 2 deepens where the properties come from.

| State variable | Meaning | Feeds |
|---|---|---|
| ρ | density | inertia, compaction capacity (ρ → ρ_lock), S_f trend, E |
| compaction resistance (H_V today; plastic hardening modulus over a material length) | how hard further compaction is | column law |
| bond strength (S_f today; cohesion) | chip formation, crust breaking, sluff release; not the edge hold, which follows machining (0003) |
| snow-on-snow friction (tan φ) | residual granular friction | plow pile, flow, chunks |
| temperature T | bonding, brittleness, base friction | all of the above over time |
| liquid water θ_w | capillary cohesion, slush, glide | cohesion, friction |
| damage D (fraction of bonds broken by recent action) | disturbed vs sintered snow at the same density | strength and stiffness; heals by sintering |

- **Microstructure.** Sintering degree (bond/grain size) and grain size are the level-2 variables behind compaction resistance and bond strength. They are the same variables snowpack models such as SNOWPACK carry, so the mountain's snowpack processes can produce them later.

**Evolution laws** (all general, none per type):
- compaction raises ρ and memory (exists);
- snow cut at an advancing face leaves as damaged snow (0005, 0004);
- damage heals by sintering at a temperature-dependent rate (source to find: age hardening of disturbed or groomed snow);
- melt and refreeze change θ_w and bonding.

Chop, frozen chunder, corn and crud are then histories, not inputs.

## The laws: one set, everywhere
1. **Compaction:** the column law (0002) with local compaction resistance and a capacity from density. Local, as Mössner's edge-angle invariance supports.
2. **Inertia of displaced snow** (0005): the momentum flux of the compaction front, from ρ and the compaction it causes. It is bounded by the elastic impedance where snow barely compacts, and it is the same formula in powder and on ice; only the numbers differ.
3. **Cutting at the advancing face** (0003): the column law under load gives F_c ≈ N·tan Ψ, as machining data show. Bond strength shapes the chip, not the hold.
4. **Granular friction** for retained, flowing or loose snow (0004, 0005 A3).
5. **Lateral coupling of stiff layers.**
   - A layer whose stiffness and cohesion make it act as a plate spreads load between columns: plate bending stiffness from its state, failure from its tensile strength.
   - Breakable crust, wind slab and a frozen surface on soft snow are this one law. It is the missing structural piece for the Milestone 1 crust gate.
6. **Base friction** of ski on snow, μ(T, v, θ_w, ρ). Not snow-on-snow; it is listed so it doesn't stay constant.

## Emergent "types": a regime map
What a skier calls a type is where a location sits on a few dimensionless numbers, computed from state and motion, never stored:

| Number | Compares | Large | Small |
|---|---|---|---|
| ρ·v_n² / (compaction resistance × depth) | snow inertia vs compaction | powder float, speed settling, tip dive | static sinkage only (groomed) |
| ρ·v_t² / S_f | inertia vs bond strength at the face | soft-snow skid "wall" | static shear-off |
| S_f / √(H_V) at the load | edge hold | holds | "ice": edge skates |
| soft-layer depth / ski width | sinkage capacity vs footprint | deep: float matters | shallow: base reached, "dust on crust" |
| plate length of a stiff layer / ski length | load spreading | supportive crust | breakable crust |
| e / grain size | cut depth vs microstructure | continuum | grain-scale bite (hard snow, ice: open problem P3) |

## Open problems (where this may push past current snow science)
- **P1. Map microstructure to the two independent properties.** Evidence and leads: Johnson & Schneebeli 1999 (penetration force = number of bonds × bond force); elastic modulus vs density and microstructure (Mellor 1975, and later micro-CT studies); the elasto-viscoplastic Cam-Clay family with cohesion, compaction hardening and bond breakage against sintering (Gaume et al. 2018; Li et al. 2021; Bonnetier et al. 2026). Until done, level 1 carries the two properties as state with sourced ranges.
- **P2. Why is pressure linear in depth with zero intercept, and local?** A crushable column under uniform stress predicts a plateau, not a line.
  - Candidates:
    - a near-surface hardness gradient in groomed snow;
    - hardening concentrated in a band of material thickness;
    - elastic-plastic grain contacts.
  - A wrong answer here makes powder (where the law is extrapolated) wrong.
  - Test: the snow lab (0005) with sourced low-density compression data (crush curves, compaction bands).
- **P3. Edge bite below the grain scale.** On hard snow, e ≈ 0.05–0.3 mm is below the grain size, so continuum laws are formally invalid. S_f there is a statistical bond property. Leads: Johnson & Schneebeli bond counting; Lieu & Mote 1984 ice machining.
- **P4. The face failure mechanism** (compacted wedge vs shear plane) and its speed dependence (continued shearing). Data needed: Brown & Outwater 1989 (dynamic shear tool); Hirano & Tada oblique cutting; the later side-slipping "machining snow and ice" paper (not yet retrieved); snow cutting force measurements.
- **P6. Contact size.** The column law makes pressure depend only on the local sinkage. Three sources suggest it also depends on the width of the contact: Federolf et al. 2006 (cm-wide plates, H ≈ 0.01–0.08 N/mm³), Mössner 2013 (1–2 mm edge contacts, H_V ≈ 0.1–20 N/mm³; its Fig. 5 example, flat 62 mm tool vs 45° edge, differs 12×), and DIC indentation (deformation over ~6 widths). The established form is Bekker's terramechanics law p = (k_c/b + k_φ)·zⁿ: a compacted bulb whose depth scales with the contact width. If it holds, "hard pack under the edge, soft under the base" is one snow seen through two contact widths, which is exactly the emergence this decision asks for. Federolf also shows the compaction direction follows the plate (A ∝ 1/cos θ) and that shear-out takes over above 30–45° edging (chatter). Test before building: a snow-lab bench that reproduces Mössner (flat and edged) and Federolf (inclined plate) with one parameter set. Candidate forms: width-dependent hardness per contact patch, or a nonlocal (stress-spreading) compaction kernel. Wanted: plate-size series on snow (Bekker parameters for snow, e.g. Wong, *Theory of Ground Vehicles*; CRREL snow-trafficability reports).
  - **Candidate laws after Federolf 2005 and Wong 1990** (2026-12-07). Wong's bevameter series (4 and 10 cm plates and cones, deep natural snow, ρ < 0.3, sinkage to 60 cm) finds no consistent size term: k_c scatters around zero, sometimes negative, and one 10 cm element fits as well as two sizes. So Bekker's k_c/b is not established for snow at cm–dm scale. It does not test mm edges on dense piste. Federolf's thesis offers a different reading that needs no size term:
    - **L1, crushable foam per column.** A stiff ramp, then a crush plateau σ_c, then slow hardening. Federolf's 1 cm² vertical piston on one sintered sample (ρ 505) shows exactly this: p = 2.35 MPa/mm·D over the first ≈ 0.7 mm, then p = 1.6 MPa + 0.052 MPa/mm·D. Piste plates are plateau-dominated (p = 0.385 MPa + 0.019 MPa/mm·D at ρ 440), so piste "B" is σ_c and "A" is hardening. In the lab B rises exponentially with density (B = 0.0006·e^{0.0158ρ} MPa) and A does not; a compacted bulb with a sharp front forms (450 → 710 kg/m³). Crushable foam is also what Federolf 2010 and Shoop et al. 2006 name for FE snow.
    - **Why L1 is attractive.** With a plateau, the column work per displaced volume is ≈ σ_c, so the force to push an edge sideways through fresh snow is ≈ σ_c·ε per length: linear in depth and nearly independent of edge angle. That is Mössner's measured shear law F_t = S_f·e·L. The ranges agree: S_f = 0.04–0.30 (0.40 World Cup) N/mm², piste B = 0–0.4 (0.63 at high angle) MPa. Mössner's own fits barely separate F ∝ area (H_A, rmse 58.4 N) from F ∝ volume (H_V, 53.6 N). If F ∝ area holds, the 400× spread of H_V may partly be depth, not snow: a plateau read as H_V gives 2σ_c/e.
    - **Against L1 alone.** Mössner's 45° edge example reaches ≈ 1.9 MPa at about 1.2 mm with F(e) curving upward, far above any piste plateau. Either that snow was much harder, or narrow contacts lift the plateau (confinement or perimeter shear, which is Bekker's form again). This is the open question, and the bench is where it gets decided.
    - **L2, perimeter shear.** A punch must shear the bulb along its edge (Federolf observed this): p = σ_c + 2τ·D/b. This is a mechanistic k_c/b. It is weak in loose deep snow, which is consistent with Wong.
    - **L3, Bekker empirical.** Kept as a reference fit.
    - **Unchanged facts.** Speed has little effect from 0.1 to 1.5 m/s (Federolf; Lieu for cutting). Above ≈ 40° edging, repeated shear fractures cap the pressure: A falls from 0.015–0.035 to 0–0.015 MPa/mm. The bulb sinters fast, so compacted snow is harder afterwards, which bears on memory.
  - **L4, leading candidate (2026-12-07): uniaxial compaction of a column of width-scaled depth.** Each column compacts uniaxially over an affected depth h = max(c·w, h_min), where w is the local contact width (the smaller dimension). Its pressure follows the snow's compaction envelope σ(ρ): δ = h·(1 − ρ0/ρ), p = σ(ρ). Below the onset σ(ρ0) the response is elastic.
    - **Sources.**
      - *Envelope.* Abele & Gow 1975, via Shoop 2001 Table 2. σ1 = 0.05 / 0.2 / 0.5 / 1 / 2 MPa at ρ = 380 / 470 / 540 / 620 / 770 kg/m³; void ratio linear in ln p with λ = 0.33 (critical-state form). Near ρ0 = 440 this gives onset ≈ 0.14 MPa and dσ/dε ≈ 1–1.3 MPa.
      - *Mechanism.* Fukue 1977 thesis (McGill), plate 3.5 × 5.5 cm. At brittle rates (≥ 0.6 mm/s, i.e. every skiing rate) the compacted zone stays under the plate, about as deep as the plate is wide, with shear at the plate edges and no surface effect. The force is a fracture sawtooth around a plateau. Slow, ductile penetration (≤ 0.25 mm/s) instead spreads a bulb and resists about 5× more. A 1.2 mm blade gives a force constant with depth (tip crush + edge cutting shear + friction).
    - **Fitted.** c and h_min.
    - **Checks, by hand.**
      - *Inclined plate.* Contact width grows with depth (l = D/sin θ), so the mean strain stays about sin θ/(2c) and the pressure is constant in D. That is Federolf's B-dominated fits, with B rising with θ. Federolf Fig. 44b (ρ 440, 30°): B = 0.385 MPa needs c ≈ 1.3, and the small A = 0.019 MPa/mm is the envelope's curvature.
      - *Vertical piston.* Federolf's 1 cm² piston (w = 10 mm, h ≈ 13 mm) hardens at 0.052 MPa/mm, i.e. dσ/dε ≈ 0.7 MPa, consistent with the envelope.
      - *Ski edge.* At mm contact widths h_min governs and the law reduces to our linear columns, H = (dσ/dε)/h_min. Mössner's H_V = 0.3–3 N/mm³ implies h_min ≈ 0.4–4 mm, the grain scale of piste snow. It also gives F(e) convex at small e (Mössner) and F ∝ area once c·w > h_min (the near-tie of H_A and H_V).
      - *Sideways push.* Through fresh snow it costs about onset stress × depth: Mössner's S_f·e.
    - **Limits.**
      - Abele & Gow is slow compression of initially light snow. Fast, sintered snow sits higher (Federolf lab B = 0.0006·e^{0.0158ρ} MPa), so the envelope must depend on bonding, which is this decision's state variable.
      - Wong's deep-snow punching (a plug pushed ahead over dm) is a different regime and is not claimed.
    - **Code consequences.** The column law becomes p(δ; h) with h from the local contact width per station, which the contact code already knows. Density in memory (consequence 3) raises the onset for compacted snow: harder groove walls follow without a rule. L1–L3 remain as comparisons.
  - **L5, crush front (supersedes L4's mechanism, 2026-12-07, after Abele & Gow 1976).** Abele & Gow 1976 (CRREL 76-21) compressed compacted snow (ρ0 = 0.28–0.76 g/cm³) uniaxially at 40 cm/s (strain rate 1–10 s⁻¹, ski-like), −1 to −34 °C. Findings:
    - **Yield envelope.** The stress needed to start any deformation of snow at density ρ is σ_y ≈ 0.05 MPa·e^{0.0154(ρ − 500)} (0.5 bar at 0.5 g/cm³, 50 bar at 0.8 g/cm³, mean of −1 and −34 °C).
    - **Compaction paths.** After yield the paths climb toward the same envelope, so the snow behaves as critical-state: a compacted layer of density ρ yields at σ_y(ρ).
    - **Temperature.** It matters only near 0 °C and below 10 bar.
    - **Recrystallization.** Rapid compaction recrystallizes the grains, so compacted snow sinters fast; Federolf saw the same in his bulbs.
    - **The exponent is independent.** Federolf's lab onset B = 0.0006·e^{0.0158ρ} (sintered samples, 1 cm² piston) has the same exponent, 0.0158 vs 0.0154, from different snow, device and lab. Only the amplitude differs, ≈ 30× (sintering).
    - **Mechanism.** Fresh bonded snow resists elastically until its bond-breaking onset σ_b (state: density × sintering, Federolf's B). Then a crush front advances. Each layer it passes is crushed to the density whose envelope stress equals the applied pressure: ρ1 = 500 + ln(σ_b/0.05 MPa)/0.0154. The pressure stays at the plateau σ_b, which is Fukue's brittle sawtooth and Federolf's B-dominated plates. Hardening (Federolf's small A) is geometric: shear along the contact perimeter (Fukue, Federolf) and bulb growth. On the 1 cm² piston, A = 0.052 MPa/mm corresponds to a perimeter shear τ ≈ 0.13 MPa, the range of Mössner's S_f.
    - **Cross-prediction (no fit).** Federolf's sample at ρ0 = 450 has σ_b = 0.73 MPa, so the law predicts a bulb density ρ1 ≈ 674 kg/m³. Federolf measured 710 (0.5 mm below the piston) and 690 (4.1 mm).
    - **The elastic ramp.** The ramp before σ_b is Federolf's 2.35 MPa/mm over ≈ 0.7 mm. At mm contacts that ramp is what Mössner's H_V measures.
    - **Free memory.** A crushed column has density ρ1 and reloads elastically up to σ_y(ρ1) = the pressure that made it, which is exactly the plastic memory we already keep. Sintering then raises σ_b of the compacted snow over time.
    - **Sideways force.** The column-work gradient gives ≈ σ_b·e per length, Mössner's S_f·e with S_f ≈ σ_b (0.04–0.3 vs 0–0.4 MPa).
    - **Constants.**
      - *Sourced.* The envelope (k = 0.0154 m³/kg; amplitude for broken snow from A&G).
      - *State variables.* σ_b and τ; the ramp stiffness is the elastic modulus with a depth scale.
      - *Retired.* L4's c and h_min.
    - **Open, for the bench.** Whether the ramp and perimeter shear reproduce Mössner's convex F(e) for edges.
  - **Bench v1 results (`cargo run --release -p edge-bench --example snowlab`, analytic, instant).**
    1. *Crushed density.* L5 predicts 674 kg/m³ with nothing fitted; Federolf measured 690–710. The envelope amplitude for fresh bonded snow is ≈ 32× Abele & Gow's broken-snow envelope (sintering).
    2. *Column direction (revised below under Tada & Hirano: affects only the hardening term):* On Federolf's inclined plates (pushed along their normal), along-motion columns give A ∝ 1/cos θ exactly (A/A20 = 1.09 at 30°, 1.23 at 40°, matching his fit), while vertical columns give the opposite trend (0.85 at 30°, 0.66 at 40°). Mössner's device pushes vertically, so its vertical columns are along-motion too. Both datasets agree.
    3. *Plateau plus hardening.* L5 with along-motion columns gives B ≈ σ_b with no angle dependence (Federolf tabulates one B per snow) but A ≈ 0. Federolf's A needs post-crush hardening p = σ_b + H'·δ with H' = 2A ≈ 0.01–0.08 MPa/mm (the old cm-scale column H). Its source (piste density gradient, perimeter shear, bulb growth) is open.
    4. *Edge tool.* Under L5 the effective H_V = F/V equals k while k·e < σ_b, then falls as 2σ_b/e. Mössner's H_V would then depend on test depth, and his raw F(e) would show it.
    5. *Shear is a separate property.* Mössner's sledge carries 0.8 N/mm at 35° and ≈ 3 mm depth. With σ_b set to his fitted shear strength S, L5 needs ε = 4.5 mm (GS) and 9.6 mm (CA). So the crush onset σ_b is not S_f. They are two independent properties, as P1 already holds (H_V and S_f uncorrelated). Mössner's sideways S_f·e is then wall shear τ·e (τ ≈ 0.13 MPa from the piston perimeter, within his S_f range), not crushing.
    - **Consequence for the game, open.** Our columns are vertical. That is along-motion for a ski sinking into its own groove, but not for a skidding ski pushing sideways into the wall, where the data say compaction runs along the push. This is the machining problem of 0003 seen from the snow side: a column axis that follows the local motion would make the lateral resistance crush-dominated (σ_b·e) rather than vertical-column-dominated (H·e²), and it would put the reaction normal to the face (Lieu; Komissarov).
  - **Tada & Hirano 2002 (snow cutting) and what it settles (bench item 6).** Steel cutter as a ski sole on compact snow (ρ 383, vane shear 24.9 kPa, −5.9 °C), 0.065 m/s, depths 2–6 mm, edge angle α 15–90°, attack γ 30–90°.
    - **Linear in depth.** Measured forces are linear in depth and width. A crush plateau predicts that (work = σ_b × swept volume). Linear columns predict depth².
    - **Horizontal pressure barely moves.** P_H = 136–199 kPa across all α and γ. A plateau predicts exactly P_H = σ_b, since the work per unit travel is σ_b·d·b for any tool angle.
    - **Direction.** The reaction is the face normal tilted by face friction φ = 9–22° (μ ≈ 0.15–0.4, steel on snow at low speed). Frictionless face-normal would overpredict P_V by 1.6–2.2×. P_T = P_H·cot γ holds at γ = 45° within 10 % and overshoots 1.45× at 30°, which is friction along the edge.
    - **Magnitudes.** σ_b ≈ 0.16 MPa, 19× the A&G broken-snow envelope at 383 (Federolf's sintered lab: 32×), 6.4× the vane shear. The crushed layer is predicted at 576 kg/m³ (not measured).
    - **Correction to bench result 2: the column axis matters less than it looked.** With a plateau, crush work is σ_b × crushed volume whatever the axis. So the work gradient of our *vertical* column memory already gives F = σ_b·∂V/∂pose: a reaction normal to the face, linear in depth, and Tada's P_H independent of α. The axis only enters the small hardening term (Federolf's A ∝ 1/cos θ), a second-order effect. **No change of column direction is needed for the game.**
    - **Consequence for 0003.** The sideways shortfall (0.76·tan Ψ) came from the linear law: work ∝ δ², and the elastic reload of the groove floor is comparable to the plastic work. With a plateau, δ_e = σ_b/k ≈ 0.07 mm ≪ depth, so the reload is negligible and the reaction should go to the face normal, i.e. tan Ψ, plus face friction. That is the measured band (tan Ψ … 1.45·tan Ψ). This is a prediction for the machining bench once L5 is in the column law.
  - **Snow-lab bench, targets** (one parameter set per snow state; each row is data the law was not fitted to):
    1. *Indentation vs depth and width.* Federolf 2005 piston ramp→plateau (one sample, internally consistent), inclined plates (A(θ), B, D = 3–30 mm, the 40° transition); Mössner 2013 flat 62 mm tool vs 45° edge and the H_A ≈ H_V tie; Wong 1990 (no size term at cm–dm in deep snow). Fukue 1977 brittle plate (plateau sawtooth) and 1.2 mm blade (constant force). Missing: one dense snow tested at both mm and cm contact widths.
    2. *Unload stiffness vs contact size.* Theile 2009 grain-scale delayed elasticity (≈ 13 MPa/mm per area); Federolf 2010 plate unloading C = 0.15–1.15 MPa/mm (vs loading 2A = 0.01–0.08); Mössner 2014 unload branch 10–100× the load branch. Grain-to-plate, unload stiffness falls ~10–100× as the contact widens, the E/b pattern, now with Theile's delay on top.
    3. *Sideways onset.* Mössner 2014: shear force S·ε per length, S = 0.06–0.15 N/mm², independent of edge angle. The column-work gradient scales as H·ε² instead; the two cross at ε ≈ 2S/H ≈ 1 mm (CA snow). Either the gradient is capped by a failure law, or the measured onset is a different event (plate at fixed depth vs a riding ski, 0003).
    4. *Fracture at high edge angle.* Federolf 2010 Fig. 6 (hard racing snow, plate 20–60°): smooth below 40°, a ±20–30 % sawtooth with a 1–2 mm depth period at 55–60°.
    5. *Whole turn* (system gate, not snow-lab): Mössner 2014 sledge, 13° slope, 35° edging, GS and carver skis with sidecut, EI, GJ, mass and start state given; track error 0.44 / 0.14 m with memory vs 0.6 / 7.5 m elastic; afterbody depth ≈ 3 mm, track ≈ 20 mm wide. Federolf 2010: carved grooves open at ≈ 120°, not 90°, from the sidecut sweep, and the rear ski rides the groove. Our swept facets should produce both without a rule for it.
- **P5. Water.** Capillary cohesion at low θ_w, loss of cohesion and viscous drag at high θ_w (slush). Sources needed.

Method for each: derive, then check against data the derivation was not fitted to. Cross-prediction is the gate. The H_V geometry guess above is the template: it was derived, checked, and refuted within the hour.

## Consequences for the code (in order)
1. **Snowpack built from a state.** `Snowpack` takes a layer state (compaction resistance, bond strength, ρ, friction, T, θ_w, damage). The four presets become documented example states used by tests only.
2. **0003 with k_e (through E) read from the local state**, not from a preset, from its first commit.
3. **Density and damage fields** in memory beside δ_p and removal r. Deposits (0004/0005) write damaged, low-density snow.
4. **The snow lab bench** (0005): every law checked against sourced data across the state space, not per type.
5. **Plate coupling** for stiff layers before the crust gate.
6. **Level 2 relations** as P1 yields them.

## References
- Mössner M., Innerhofer G., Schindelwig K., Kaps P., Schretter H., Nachbauer W. (2013). Measurement of mechanical properties of snow for simulation of skiing. *J. Glaciol.* 59(218):1170–1178, doi:10.3189/2013JoG13J031. Full text read for this record.
- Johnson J.B., Schneebeli M. (1999). Penetration force F = N·f from microstructure. Cited in Mössner 2013.
- Gaume J. et al. (2018). Dynamic anticrack propagation in snow. *Nat. Commun.* 9, doi:10.1038/s41467-018-05181-w. Modified Cam-Clay with a cohesion shift; hardening and softening by p₀.
- Li X. et al. (2021). *Landslides*, doi:10.1007/s10346-021-01692-8. Densification and granulation from one elastoplastic law.
- Bonnetier et al. (EGU 2026). Elasto-viscoplastic Cam-Clay-type law with compaction hardening and bond breakage against sintering.
- Huang and Lee; indentation size effects in snow (*J. Glaciol.*, doi:10.3189/2013JoG12J064): strength falls with indenter size; grain size matters.
- Johnson J.B. et al. (1993). Gas-gun shock compaction of snow, 2–40 MPa (ERDC). Furnish & Boslough (1996), Hugoniot of snow (Sandia). Brown R.L. (1980), pressure waves in snow (*J. Glaciol.*). Compaction-front data; mostly above ski pressures.
