# 0005 — Near-field snow: what displaced snow does beneath and around the ski

**Status:** proposed. **This is the priority snow track,** held to the frame of [0006](0006-one-snow.md): one set of laws, local snow state, no snow types. It depends on 0003 (sideways resistance at the edge, resolved), which is implemented first. Sluff and spray (0004) are secondary and receive what this track ejects.

## Principle
Every gram of snow the ski displaces is accounted for, and the force on the ski is what that displacement costs. A piece of snow the ski meets can be:
- **compacted:** it stays, denser (0002);
- **cut** at the advancing face, the machining chip (0003; the model compacts it for now);
- **accelerated:** given momentum it did not have;
- **retained** ahead of the face as a pile that is shoved along;
- **extruded** sideways from under the base;
- **ejected** (hand-off to 0004).

Where several modes are possible, the snow takes the one that costs least, each cost from its own sourced law, evaluated the way skiing controls it: load given, depth responding. 0003 version 1 failed that test by setting a prescribed-depth force against an onset strength. It's a rule of mechanics (the weakest failure mechanism governs), not a tuning knob.

## How much each part is felt
Order-of-magnitude estimates (mine, unsourced; for prioritising only). The inertial force is about ρ·e·L·v_n², where e is the depth of the advancing face, L its length and v_n its speed into the snow.

| Situation | Snow inertia | Compare with | Verdict |
|---|---|---|---|
| Hard piste skid (ρ 500, e 0.2 mm, v 5 m/s) | ~3 N | machining F_c ≈ N·tan Ψ, hundreds of N | negligible: the chip's fate does not change the hold |
| Soft snow skid (ρ 250, e 3 cm, v 5 → 10 m/s) | ~200 → 900 N | machining N·tan Ψ ~0.5–1 kN, rider weight ~800 N | large, ∝ v²: fast skids in soft snow hit a wall, slow smears don't |
| Powder at 15 m/s, 10° attack (ρ₀ 100 → 300) | ~1 kPa (ρ₀v_n²·ρ₁/(ρ₁−ρ₀), compaction front) | a skier's planing pressure, a few kPa | same order: float, speed settling, tip dive |
| Powder at 5 m/s | ~0.1 kPa | same | small: slow skiers sink |

The README already requires this ("the momentum of the displaced snow adds resistance that grows with speed"). No decision implemented it until now.

## Mechanisms
### Beneath the ski
- **B1. Compaction:** 0002, built.
  - **Rate:** snow under a ski is loaded far above the ductile–brittle transition (about 10⁻⁴ s⁻¹ bond strain rate). Penetration resistance there is reported as roughly rate-independent:
    - thin-blade tests: peak force independent of speed above 0.6 mm/s;
    - round-tipped penetrometer (2010): little or no velocity dependence.
  - An older study reports hardness falling about 10× from 6.8·10⁻³ to 65 cm/s.
  - Working hypothesis: quasi-static strength (H_V) plus a separate inertial term (B2). It must be checked against the conflicting study before it is relied on.
  - **Standing (2026-12-15, 0021 Open 1):** the conflicting study is Gubler 1975 (rammsonde, sieved snow). Floyer & Jamieson 2010 review it and find no velocity dependence to 1.2 m/s; Fukue, Abele & Gow and Federolf's Fast Snowdeformer read flat too. The hypothesis stands, and B2 is built (0021).
- **B2. Compaction front in low-density snow.** On virgin loading faster than the snow can yield quasi-statically, the snow ahead of the base is brought to the base's speed across a compaction front. The momentum flux is p_dyn ≈ ρ₀·v_n·U with front speed U = v_n·ρ₁/(ρ₁ − ρ₀).
  - This is float, planing and tip dive.
  - **Sources to read:**
    - Lind & Sanders, *The Physics of Skiing*, ch. 22: plunger compaction law with density-dependent coefficients, and the plowing force of a ski moving forward while compacting;
    - Wu, Andreopoulos & Xanthos 2005, *J. Fluid Mech.*: dynamic compression of snow; contact durations 0.05–0.2 s at 10–30 m/s.
- **B3. Pore air in fresh powder.** Air trapped in highly porous snow carries part of a fast board's load (Wu, Andreopoulos & Weinbaum 2004, *Phys. Rev. Lett.* 93; Wu et al. 2005).
  - Candidate lift term depending on permeability, speed and contact time. Its size relative to B2 must be established before it is included or ruled out.
- **B4. Lateral extrusion.**
  - The column model is vertical. Indentation tests show the strain field extending well beyond the indenter (size effects).
  - In soft snow under a wide base, snow may flow sideways out from under the ski.
  - Test: column model vs measured indentation size effects. Extend the model only if they disagree.
- **B5. Layer failure:** breakable crust (plate bending, punching) and weak-layer collapse under the ski. This is the Milestone 1 crust gate; it needs sourced crust data.

### Around the ski
- **A1. Cutting at the advancing face:** 0003 (machining under load; where the chip goes is A2–A3).
- **A2. Inertia of displaced snow.**
  - **Snowplow field tests** split a plow's resistance into rolling, sliding (friction × edge load), cutting and snow-casting (∝ speed²) terms (Tanaka, TRB SR 115). Model tests found cutting resistance growing with cutting speed.
  - **Caveat (0006):** Mössner et al. 2013 found that Merchant machining theory badly overpredicts the edge-angle dependence of *initial* shear failure. Measured S_f is flat or slightly falling with edge angle. Cutting theory is a candidate only if it explains that, e.g. a compacted dead-zone wedge at the edge.
  - **An edged, skidding ski is an oblique blade.** Shear-plane cutting theory for granular materials includes inertial forces and the oblique-blade ("snow plough") effect (Miedema, Delft Sand, Clay and Rock Cutting Model). It is the candidate framework for A1 and A2 together.
    - It must reduce to Mössner's measured S_f at low speed.
    - It must reproduce measured cutting forces in compacted snow: 400–500 kg/m³, cut depths 10–40 mm, blade angles 15°–90°, with horizontal, lateral and vertical components measured (core.ac.uk 81247132).
- **A3. The plow pile.** Snow retained ahead of the face in soft snow is shoved along.
  - It slides on the snowpack with snow-on-snow Coulomb friction (μ 0.22–0.55, Platzer et al. 2007), with an exact static state (the 0004 projection).
  - It grows with skid distance, spills when it overtops the face (hand-off to 0004), and is deposited when the ski stops.
  - Lumped per contact station, inside the coupled solve.
- **A4. Snow above the ski** in deep snow: overburden on the top surface; tip dive (HANDOFF flags it).
- **A5. Chunks (crud).** Loose blocks on the snowpack are shoved (friction) or crushed (compaction), whichever is cheaper. Deposits from 0004 and skier traffic make them.

## Coupling
- Every force here is contact force inside the one coupled solve (README principles 1 and 7, decision 0001).
- **Rate terms** (B2, A2) are dissipative and velocity-dependent. A force ∝ v_n² has a convex dissipation potential ∝ |v_n|³, so it fits the incremental-potential Newton solve.
- **Pile state** (A3) is either extra degrees of freedom per station or eliminated quasi-statically. Decide with the exact-gradient test.
- **Memory** gains the added-layer field shared with 0004 (deposits) beside δ_p, and a removal field r if chips are separated from compaction (0003 plan 3).

## The bench: a snow lab before the ski
Ski-less tools with prescribed motion: plate, plunger, edged blade, oblique blade. Speeds run from 1 mm/s to 20 m/s, in each snow type. This extends `lateral_shear`. Each mechanism must reproduce its measured data in isolation before it enters the ski:

| Mechanism | Measured data to reproduce |
|---|---|
| B1 | Mössner F = H_V·V; penetrometer rate studies |
| B2 | plunger compaction (Lind & Sanders); dynamic compression (Wu et al.) |
| A1 | Mössner S_f(ρ) |
| A2 | snow cutting forces vs depth, angle and speed; snowplow casting ∝ v² |
| A3 | pile friction (Platzer μ); static hold |

Then the ski gates (Milestone 1) run on top.

## Sequence
1. **Implement 0003 (revised):** facet memory, converged edge hold, scale-aware k_e.
2. **Read the sources** above and record values in constants.md:
   - Mössner 2013 density per preset;
   - the snow-cutting paper;
   - Tanaka;
   - Lind & Sanders ch. 22;
   - Wu et al. 2004/2005;
   - the penetrometer rate studies.
3. **Snow lab bench** for B1 and A1. Then A2 and B2, the inertia: the biggest felt gap.
4. **A3:** the plow pile.
5. **Deep snow:** A4, B3, B4.
6. **B5:** crust and weak layers (Milestone 1 crust gate).

## Sources (leads; read in full before use)
- Mössner M. et al. (2013). *J. Glaciol.* 59(218):1170–1178. Penetration and shear-off, H_V and S_f.
- Lind D., Sanders S.P. *The Physics of Skiing*, ch. 22 (Springer). Compaction law, plowing force.
- Wu Q., Andreopoulos Y., Xanthos S. (2005). Dynamic compression of highly compressible porous media with application to snow compaction. *J. Fluid Mech.*
- Wu Q., Andreopoulos Y., Weinbaum S. (2004). From red cells to snowboarding: a new concept for a train track. *Phys. Rev. Lett.* 93.
- Penetrometer rate effects: "Rate effect experiments on round-tipped penetrometer insertion into uniform snow" (*J. Glaciol.*); "Thin-blade penetration resistance and snow strength" (*J. Glaciol.*); "Mechanical properties of snow using indentation tests: size effects" (*J. Glaciol.*).
- Tanaka, snowplow working resistance, TRB Special Report 115.
- Snow cutting force measurements, compacted snow 400–500 kg/m³ (core.ac.uk/download/81247132.pdf).
- Miedema S.A. The Delft Sand, Clay and Rock Cutting Model, §3.6 "The snow plough effect".
- Platzer K., Bartelt P., Kern M. (2007). *Geophys. Res. Lett.* 34, doi:10.1029/2006GL028670. Snow-on-snow friction of flowing snow.
- Theile T. et al. (2009). *Tribol. Lett.*, doi:10.1007/s11249-009-9476-9. Delayed-elastic snow response under a ski base.
