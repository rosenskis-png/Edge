# 0021: The momentum of displaced snow (crush-front inertia), new snow, and what spray and sluff still need

**Status:** built 2026-12-15 (HANDOFF Open 6; 0005 B2 and A2's compaction part). The user asked for "displaced snow inertia, sluff, spray" as an overnight project with no input.
- **Built and verified:** the momentum the ski gives the snow it crushes, as a pressure ρ*·v_n² on the crushing part of each face. It is exact against its closed form on a plunger and an edged skid. It is independent of the step and the cell, and its Jacobian is checked. ON by default (see "Default").
- **Built:** a new-snow preset. It is loose snow of any density and depth over a groomed base, compacted to Abele & Gow's envelope (CRREL's shallow-snow sinkage). It was slow: 75× real time single-threaded on a standing ski. **Standing (2026-12-15):** 10× single-threaded and 3.3× on four threads, with the law in closed form and each column's crossing solved once per recording (below).
- **Found:**
  - On a planar face the momentum flux does not raise skid braking at a fixed load. It lifts the ski instead (planing), because it acts along the face normal as the quasi-static pressure does.
  - Speed-dependent skid drag needs snow thrown *horizontally*: the plow and casting (0005 A2–A3). Compaction cannot give it.
  - In shallow new snow, planing barely changes the depth: the envelope's log law puts the ski on the compacted layer at any speed.
- **Not built (stop and report):** spray and sluff. In the compaction picture, the snow the front takes up moves *into* the pack, along the face's outward normal. Spray is snow cut off and thrown out, which the column model cannot separate from compaction. That split needs a removal field (0003 plan 3, 0005 A1) and a sourced chip law. Sluff needs 0004 step 2's exchange laws (deposition and entrainment). Both are scoped below. Neither is approximated by an outcome term.

## The physics
**Jump relations.** Brown (1980, *J. Glaciol.* 25(91):99–107, "Pressure waves in snow") writes the plastic wave in snow as a jump: Δp = ρ₀·C₀·Δv in Lagrangian form, with the distension ratio α carried across.
- Take a front between snow at rest (ρ₀) and snow moving with the face at v (ρ₁).
- Mass conservation gives the front's speed into the snow: U = v·ρ₁/(ρ₁ − ρ₀).
- The momentum given to the snow, per unit area and time, is ρ₀·U·v = ρ*·v², with **ρ* = ρ₀ρ₁/(ρ₁ − ρ₀)**.

This is the "locking material" reading of snow (Hanagud 1967, *Physics of Snow and Ice* 1(2):807–826). It is also crushable foam's shock enhancement, σ = σ_y + ρ₀v²/ε_D with ε_D = 1 − ρ₀/ρ₁ (the same expression: ρ₀/ε_D = ρ*).

**The quasi-static part stays the column law's.** Abele & Gow (1975, CRREL RR 336, abstract) found no significant effect of deformation rate over 0.027–27 cm/s. 0005 B1's working hypothesis, quasi-static strength plus a separate inertial term, is the form used. The older study in 0005 B1, with hardness falling 10× up to 65 cm/s, is still unread and in conflict.

**The values.**
- **Prepared piste.** Federolf (2005) crushed ρ₀ = 450 to a bulb of 690–710 kg/m³ (0006 P6), so ρ* = 1260 kg/m³ (`PISTE_DENSITY`, `PISTE_CRUSHED`).
  - It is used for every prepared-piste preset: Mössner's pistes span 420–740 kg/m³, with H_V unrelated to density.
  - A crush snow built with `Snowpack::crush` and no stated density has no inertia.
- **New snow.** ρ₁ is the envelope's density at a skier's base pressure (below).

**Sizes, ρ*·v_n²:**

| Case | v_n | ρ*·v_n² | Against |
|---|---|---|---|
| carve on piste, base sinking | ≪ 0.1 m/s | < 10 Pa | σ_b 0.2 MPa: nothing |
| skid on piste at 10 m/s, 30° edge | 5 m/s | 32 kPa | σ_b 0.2 MPa + h·d: about 13 % |
| plate pushed into piste at 5 m/s | 5 m/s | 32 kPa | as above |
| new snow (ρ* 146), 10° pitch at 20 m/s | 3.5 m/s | 1.8 kPa | 3 kPa base pressure: 59 % |

## The implementation (`core/src/ski/columns.rs`, `ColumnSettings::inertia`)
**Form.** Each face's normal advance t_n since the last commit gives v_n = t_n/h. The face's crushing columns carry an added pressure K·χ along the face, K = ρ*·v_n²:
- t_n is the face normal dotted with its two rings' mean travel, with the ramp's rounding.
- χ is the column's crush weight: 0 on reload, 1 on the virgin curve, already used for crushing friction.

The term is built over T like the rest: χ's moments from the f64 pass are lifted by the plane's perturbations, and K is over T through the travel. Its parts:
- **Crushing friction:** it takes no part. μ_c's weight is the quasi-static crush's. Tada measured μ_c quasi-statically, so whether it scales with the inertial load is unknown; excluding it is the conservative reading.
- **Bristle:** it loads the bristle as the face does, so base friction acts on it.
- **Steps with no travel:** where h = 0 (`snow_force`, `ring_wrenches`), or on the first step of a ring with no travel, it is zero.

**A first form failed, as a measurement.** The first build used the impulse form K'·ΔF, with ΔF each column's plastic gain this step. That counted the snow by the mass actually crushed. On the edged skid it read 15 % low at 0.5 mm per step and 70 % low at 10 mm per step.
- The cause: the columns the trailing edge sweeps in its last u·h leave every face's footprint before the end-of-step evaluation, a loss of tanθ·u·h/(2d).
- The χ form puts the steady-state force on the crushing area at the end of the step. Its impulse over an impact step is the same: ρ*·A·v·t_n.

**Diagnostics.** `ColumnContact::last_inertia` is the force, and `last_front_mass` the mass the front took up this step (ρ*·c²·Σχ·t_n/|n_z|). `snow_force_h` evaluates at a step of h for prescribed-motion benches.

## Verification (`bench/examples/inertialab.rs`, `coljac INERTIA=1`)
**Plunge.** A flat 0.3 × 0.07 m plate is pushed down at v (Federolf average). ΔF_z = 5.733, 91.73 and 573.3 N at 0.5, 2 and 5 m/s, which is v² exactly.
- The figures are identical at h = 1, 0.5 and 0.25 ms and at cells of 1 and 0.5 mm.
- Against ρ*·v²·A, with A = F_off/p_v(d), the ratio is 1.000 at 5 m/s. It is 1.07 at the slower speeds, where the run's last quarter averages depths of 9–11 mm and A is read at 11.

**Skid.** The plate is edged 30° and held 4 mm deep, moving sideways base-first. ΔF = (−8.275, +14.33) N at 5 m/s, along the base normal (cot 30° = 1.732).
- It is identical over h = 1, 0.5 and 0.25 ms, cells of 1 and 0.5 mm, and depths of 2–16 mm, and ∝ u² from 2 to 10 m/s.
- Against ρ*·u²·d·L·sin²θ, with L the rings' span (0.2627 m; the plunger's area gives the same):

  | Edge | 15° | 30° | 45° | 60° |
  |---|---|---|---|---|
  | ratio, 0.5 mm cell | 1.005 | 1.010 | 1.000 | 1.083 |

- At 60° the plan footprint is 2.3 mm wide, 4–5 columns. Over cells of 0.5, 0.25 and 0.125 mm it reads 1.08 / 0.97 / 1.01 at 1 ms: column-count noise, converged within 3 %.
- **A bench error, recorded.** The first skid moved the plate with its edge leading. The base then retreats and only the sidewall ploughs, which made the ratio wander.

**Jacobian.** `coljac` with inertia on: worst 8.8·10⁻⁵ relative, against 2.5·10⁻⁵ off, at 0.9 mm of travel.
- With a Mössner snow of H_V 0.005 N/mm³ and 6 mm of travel, inertia is 70 % of the force (2.60 against 0.75 N). The error is still 3.8·10⁻⁵ relative.

**Golden** is unchanged with the term off. With it on (the default), the four digests change and are re-recorded; the thread count leaves them identical, and native and WebAssembly agree (`wasm/identity.sh 1000`: e2ebd547f7b69b14).

**Reference tier** (`bench/reference.sh`, 19 runs, no failures, 2026-12-15). The carves (8 and 14 m/s, 35° and 40°, every cell, step and sweep), Tada's machining and the rig skid read their recorded values to the last digit. Two runs move, both from the term, and both read the same as recorded with `INERTIA=0`:
- **The 45 m/s skid at 30° slip:** drag/vertical 0.445 → 0.417, side/vertical 0.682 → 0.634, vertical 445 → 462 N. It is converged in cell and step as before (0.418/0.635 at 0.25 mm, 0.418/0.636 at 1 ms, the all sweep 0.420/0.640). The base's normal speed is about 13 m/s, so ρ*·v_n² ≈ 0.2 MPa, the size of σ_b. Its direction alone, a 35° normal seen from a path 30° off the heading, would give drag 0.350 and side 0.606 per vertical. Both ratios move toward it: the ski planes up, and the base's normal force takes a larger share of the load from crushing friction and the rest of the contact.
- **The 170 N side hold:** the drift is 1.388 → 1.302 mm at 0.3 s and 1.647 → 1.584 mm at 1.5 and 3 s, still with no creep. The term acts only while the ski settles in; a held ski has no travel and none.

## Free runs: on against off (`SET=free`, `SET=skier`, Stuben unless named)
The catalogue reads the same: 23 pass and 4 fail, the same checks. There are no failures and no new retries. What moved:

| Scenario | Off | On |
|---|---|---|
| held hockey stop, 15° | 3.44 s, 26.1 m | 3.47 s, 26.5 m |
| held hockey stop, 30° | 2.06 s, 15.6 m | 2.09 s, 16.0 m |
| held hockey stop, 45° | 1.33 s, 10.2 m | 1.36 s, 10.3 m |
| held hockey stop, 30°, fsoft | 1.99 s, 14.9 m, peak 1.9 W | 2.13 s, 16.5 m, peak 2.2 W, 0.09 s in the air |
| skid at 45° slip, yaw free | stops at 2.48 s | stops at 2.92 s |
| hockey stop, yaw free | stops at 2.10 s, turned −21° | swings into a carve (slip 0°, R 22.3 m), 2.4 m/s at the end |
| roller 400 at 20 m/s | lands, turned −1° | lands, turned +11° |

**Reading the hockey stops.** At a fixed load a planar base's side force over its vertical force is tan θ, whatever splits its pressure between quasi-static and inertial. The momentum flux acts along the same normal.
- So it lifts the ski: the groove is shallower and the crush weight smaller.
- Crushing friction then brakes a little less, and the stop is 1–2 % longer on Stuben and 7 % longer on fsoft, where it also hops.
- The catalogue's "stops behind a fan of snow" and HANDOFF's "skid drag does not depend on speed" stay as they were. Speed-dependent braking needs the snow thrown sideways (casting, A2) or a pile shoved along (A3), whose momentum is not along the face's normal.

**The yaw-free runs.** These are the balances the catalogue only watches by eye (3.34: a skid swings toward its heading). Small changes in where the pressure acts along the ski tip them either way.

**The skier on legs** (`SET=skier`): 7 pass and 0 fail both ways.
- The held hockey stop runs 2.12 → 2.14 s.
- The flat carve's R_path is 22.0 → 21.9 m.
- The stiff-legged 0.4 m kicker, a crash already open in HANDOFF, spins either way. With inertia off it also failed one step (NoConvergence at step 1102); with it on it failed none.

**Cost** (`POOLSTAT=1 PAIR=0.25 bench/perf.sh`, 43 scenarios, off then on, run one after the other with nothing else running, 2026-12-15):
- Summed ms per step: 216.6 → 229.8 (+6 %); median per scenario +3 %, range −14 % to +40 %.
- By phase, summed over the suite: residual + Jacobian and line search (the contact evaluation, where the term lives) +8 %, begin +4 %, commit +3 %. The phases it does not touch (predict, factor, imprint) moved +2 %, which is the noise floor of the pair. The per-scenario extremes are noise: on the 25° slope (+36 %) factor and imprint rose as much as the contact did, with the same column counts.
- Newton iterations per step: median ratio 1.000 (0.87–1.12). Retries over the suite: 36 → 24.
- Desktop estimate (`bench/tools/desktop_rt.py`): model mean 0.77 → 0.80 of real time, worst 2.98 → 2.96 (the 45 m/s skid); 12 → 10 scenarios above real time.
- So the term costs its arithmetic (one weight per column already weighed for crushing friction, one more moment set per triangle) and nothing in convergence.

## New snow (`Snowpack::new_snow`, `new_snow_10`)
**The law.** Confined uniaxial compaction to the envelope's density: a column of depth D sinks D·(1 − ρ₀/ρ_f(σ)), with ρ_f(σ) = 500 + ln(σ/50 kPa)/0.0154.
- This is CRREL's shallow-snow sinkage, z = h(1 − ρ₀/ρ_f) (Harrison 1975; Richmond, Shoop & Blaisdell 1995, as reviewed by Shenvi, Sandu & Untaroiu 2022, *J. Terramechanics* 100:25–37). There ρ_f is 500–650 for vehicles and is set here by the envelope at the ski's stress.
- The onset is where ρ_f = ρ₀: 106 Pa at 100 kg/m³.

**The law as layers.** The existing `ColumnLaw` represents it as a sum of finite layers, one per half decade of σ from onset to 1 MPa. Each takes the strain the envelope adds over its bin, with its scale at the bin's centre. This is deterministic and has no fit.
- It is within 0.02 of the depth at 1–30 kPa for ρ₀ = 70–150 (a unit test). Near the onset it is low by up to 0.1 at 150 Pa.
- **Standing (2026-12-15):** the layers are replaced by the law itself, in closed form (`column::Envelope`, below). The bins were an approximation of one curve, not a source.

**The law in closed form (2026-12-15).** In the stress σ' past onset, ρ_f = ρ₀ + ln(1 + σ'/σ_y)/k, so the sinkage D·(1 − ρ₀/ρ_f) and its slope D·ρ₀/(ρ_f²·k·(σ_y + σ')) cost one logarithm. The bins cost nine exponentials and were up to 0.1·D off.
- It is increasing and concave, as the layers were, so the column law's crossing and pressure solves (Newton from the σ-table) apply unchanged. The base layer stays in series.
- ρ_f stops at ice, 917 kg/m³, which the envelope reaches at 31 MPa. The layers had stopped at 1 MPa, where ρ_f is 695. Neither matters under a ski.
- Its work ∫δ dσ (the crust's energy) is an exponential integral. It is computed by Gauss–Legendre in t = ln(1 + σ'/σ_y), where the integrand is positive, to round-off.
- The unit test now checks the virgin curve against the formula to 1e-12 of the sinkage at 0.3 kPa–100 MPa for ρ₀ = 40–150, and dΨ/dδ = p to 1e-6.
- **Is the envelope valid for new snow?** Shoop (2001) took the same envelope table (from Abele & Gow 1975) for the cap of her fresh-snow model. How far down in stress its data reach is not checked here; below a few kPa this is an extrapolation.
- The base is a linear layer at Federolf's average hardening, without its 0.2 MPa onset.
- ρ₁ is ρ_f at 3 kPa (317 for ρ₀ = 100), so ρ* = 146. It varies ±15 % over 1–10 kPa.
- k_e = 3·10⁸ Pa/m is **provisional**: snow at about 280 kg/m³ (E ≈ 10 MPa) over the 3.6 cm compacted column. The modulus is unsourced.

**Scope.** Shallow snow only. The columns have vertical walls, so the pressure bulb that spreads under a ski in snow deeper than about its width (0005 B4) is not there. Snow above the ski (A4) is not there either.

**Measured.**
- A free stand on 10 cm at 100 kg/m³ sinks 85.7 mm at its deepest column. That is full compaction onto the base under the boot, with the ends riding higher.
- Planing (the plate pitched 10°, 3 kPa, cell 2 mm): the depth falls 0.0 / 0.2 / 0.9 / 5.9 % at 2 / 5 / 10 / 20 m/s, as ρ*·v²·sin²α rises from 18 Pa to 1.8 kPa. In shallow snow the log law holds the ski on the compacted layer at any speed. Float that a skier feels needs the deep case.
- **Cost.** A standing ski costs 149 ms per step single-threaded (75× real time), against 9.5 ms on fsoft.
  - A σ-table now starts each inversion of a nonlinear law inside its bracket, a 1.7× gain. It is the same root, and the linear presets are untouched.
  - The rest is the number of law solves per column per Newton iteration: the crossing δ*(δ_p), the virgin pressure and their slopes. Caching the crossing per column per step, which is fixed by the column's memory, is the next cut.

**Measured again with the law in closed form (2026-12-15).**
- The free stand sinks 79.9 mm (was 85.7 with the layers). Planing at cell 2 mm: the depth is 79.0 mm (was 80.2), and it falls 0.0 / 0.2 / 0.9 / 5.9 % at 2 / 5 / 10 / 20 m/s, unchanged. At cell 1 mm: 79.2 mm, and 0.0 / 0.2 / 1.0 / 6.2 %.
- **Cost of a standing ski, single-threaded: 149 → 19.9 ms per step** (10× real time; fsoft 4.2 ms on the same run). With four threads, 6.6 ms (3.3×). Newton iterations are unchanged (4.30 per step). Each cut is the same root:
  1. The closed form: 149 → 90.7 ms. One logarithm per law evaluation in place of nine exponentials.
  2. **One solve per crossing:** 90.7 → 39.5 ms. The crossing is solved in σ, so it yields p_v(δ*) and the slope there with δ*. That makes the slope past δ* (the corner's blend) and dδ*/dδ_p free; each was a second inversion. The virgin solve at δ > δ* starts from σ*, a step or two away.
     - At δ ≤ δ* with memory δ_p > 0, the reload line is the smaller branch, so the virgin curve is not solved at all. Past δ_e the virgin curve is convex (δ(σ) concave) with slope below k_e ≤ k_r, so it lies above the line through its point at δ*. Inside δ_e it is k_e·δ, which the steeper line stays under.
     - A linear law keeps its closed form and its arithmetic (golden identical).
  3. **The crossing cached with the recorded column:** 39.5 → 19.9 ms. A column's memory holds through the step, so the frozen passes (about three per recording) reuse its crossing. The commit skips the memory solve for columns at δ ≤ δ*, which cannot raise their memory.
- The unit tests on the rounded corners and the aged reload's slopes (`column_eval_rounds_corners`, `aged_law_slopes`) now also run on new snow, with memories up to 20 mm. Away from the corners, the column contact's law matches the plain law to 1e-9.

## Spray and sluff: what they need
- **Spray.** The snow that flies off a skid or a powder turn is cut and thrown, not compacted.
  - The column model reads every crushed column as compacted in place. The front's momentum then points into the pack, along the face's outward normal.
  - Emitting that mass and momentum as spray would send it into the snow and double-count the mass.
  - Spray needs a removal field r beside δ_p, the chip separated from compaction (0003 plan 3). It also needs a law for which share of the swept volume is cut away, against compacted, by snow state and edge angle.
  - Tada & Hirano's chips and the snowplow casting term (∝ v², 0005 A2) are the leads.
  - **The candidate mechanism for the split is an upper-bound comparison per swept column**, not a fitted share. The snow ahead of a face takes the cheaper of two paths:
    - compaction, at the column law's pressure;
    - shear-out along a plane to the free surface, at a pressure set by the failure shear stress S_f (Mössner et al. 2013, 0.04–0.40 N/mm², sourced) and the plane's geometry (0005 A2's oblique blade).
  - Near the surface, at a shallow cut, the shear-out is cheaper and the chip flies. Deep under the base, compaction is cheaper. It must reduce to Mössner's measured S_f and to Tada's F_c/F_V at low speed before it is used.
  - Then 0004 step 5: ballistic parcels with sourced drag that land into the flowing layer.
- **Sluff.** The flowing layer is built and verified (0004 step 1), but nothing feeds it.
  - It needs 0004 step 2: deposition, a stopped flow becoming a loose top layer, with its density from 0004's sources.
  - It needs entrainment of the loose layer by moving sluff, an erosion law to source.
  - And it needs step 3's source from the ski, which is the removal above.
  - The new-snow preset is the snowpack it would entrain from.
- **The plow pile (A3)**, the dominant soft-snow skid drag, is lumped per station with snow-on-snow Coulomb friction (μ 0.22–0.55, Platzer et al. 2007). It needs the same removal field.

## Open
1. ~~The older rate study (0005 B1).~~ **Settled for now (2026-12-15):** it is Gubler 1975, a rammsonde in sieved snow of unstated density, as reviewed by Floyer & Jamieson (2010, *J. Glaciol.* 56(198):664–672). Every later study reads flat: Fukue 1977 (thin blade, asymptotic above 0.6 mm/s), Abele & Gow 1975 (0.027–27 cm/s), Federolf 2005's Fast Snowdeformer (impact velocity, 420–525 kg/m³) and Floyer & Jamieson's own pushes to 1.2 m/s in 100–350 kg/m³ snow ("little or no relationship between the force response and velocity" once the compaction zone has formed). So the quasi-static part stays rate-independent, and the term does not double-count it. The flat readings are also what the term predicts at those speeds: at 1.2 m/s in 137 kg/m³ snow crushed to about 490 kg/m³ (the envelope at tens of kPa), ρ* ≈ 190 and ρ*·v² ≈ 0.3 kPa, far below a penetrometer tip's pressure. Federolf's free-falling piston in dense snow is the one test fast enough to see it; its impact velocities and forces (ETH Diss. 16065, uploaded in an earlier session, not in this container) are the check to run.
2. Lind & Sanders (*The Physics of Skiing*, ch. 22) plunger law, and Wu et al. 2005's dynamic compression: check ρ* against measured dynamic loads in low-density snow.
3. Crushing friction on the inertial load: unknown (Tada measured quasi-statically).
4. ~~New-snow cost: cache the crossing per column per step.~~ **Done (2026-12-15):** 149 → 19.9 ms per step single-threaded (above). What remains is the virgin solve per crushing column per pass and the crossing per recording; a per-column crossing kept across steps (it changes only where the memory is raised) is the next cut if new snow needs it.
5. Deep snow: the pressure bulb (B4) and snow above the ski (A4), before powder float can be judged.
