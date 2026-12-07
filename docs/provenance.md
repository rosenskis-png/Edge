# Provenance ledger

For every model, law and numerical method in the code: what it rests on. Numbers live in [constants.md](constants.md); this file covers the *mechanisms*. Update it in the same commit as any change to physics. If a status is unclear, it is **assumption** until shown otherwise.

| Status | Meaning |
|---|---|
| **measured** | reproduces or uses a cited measurement (a value or a law) |
| **physics** | established theory applied without fitting (conservation laws, beam theory, Coulomb friction) |
| **verified** | a numerical method shown correct: exact solution, gradient check, convergence |
| **estimate** | a value reasoned from typical published values or first principles; a citation is still wanted |
| **assumption** | a modelling choice with a stated reason but no direct evidence |
| **unsourced** | a number or law with no source; must be replaced before sign-off |
| **contradicted** | data disagree; kept only with the disagreement recorded |
| **open** | not settled; work is planned |

## Ski (core/src/ski)
| Mechanism | Status | Basis / note |
|---|---|---|
| Ski as discrete Cosserat rod; joint compliance integrated from the section | physics, verified | Beam theory; matches analytic bending and twist (`bench/tests/structure.rs`), structural error ≤ 0.25 % |
| Section properties from construction: EI = E·w·t³/12, GJ (Roark thin rectangle) | physics | constants.md |
| Laminate moduli `e_flex`, `g_torsion`, core, density | estimate | Chosen so EI, torsion frequency and mass land in published ranges; a sourced distribution is wanted |
| Structural damping, stiffness-proportional per family (β = η/ω₁) | assumption | Real laminate damping is closer to hysteretic; over-damps high modes. Loss factor η is an estimate |
| Camber shape c·sin²(πξ) | assumption | Shape barely matters; smoothness does |

## Solver (core/src/world.rs, solver/)
| Mechanism | Status | Basis / note |
|---|---|---|
| BDF2, converged Newton, line search on the incremental potential | verified | Frictionless energy never rises; h vs h/2 agree to 1–6 % on the rig (decision 0001) |
| AD Jacobians (forward mode) | verified | Contact Jacobian consistent to 8·10⁻⁶ |
| Deterministic math (libm only) | verified (native) | Enforced by clippy. **Native/WASM bit identity not yet tested** |

## Snow contact (core/src/snow, core/src/ski/contact.rs)
| Mechanism | Status | Basis / note |
|---|---|---|
| Penetration law p = H_V·δ, F_n = H_V·V | measured | Mössner et al. 2013; holds over edge angles 0°–60° within 15 % |
| H_V values of the test presets | measured range, chosen points | 0.04–90 N/mm³ measured. Presets are test states, not types (0006) |
| Vertical, local columns (pressure depends on the point's own depth) | **contradicted at cm scale; size effect suspected** | Support: Mössner 2013 fits F_n = H_V·V per experiment (eqn 11, weak angle term). Against: (1) Federolf et al. 2006 (CRST 46:69), inclined plates on real pistes, D = 3–30 mm: mean pressure A·D + B with A = 5 / 25 / 40 MPa/m (soft / recreational / hard-icy, θ < 40°), B = 0 / 0.2 / 0.4 MPa, i.e. column H ≈ 2A = 0.01–0.08 N/mm³, 10–100× below edged-tool H_V; A ∝ 1/cos θ (compaction follows the plate, not the vertical); above 30–45° shear fractures press snow out and A roughly halves. (2) Mössner's own Fig. 5 example: flat 62 mm tool H ≈ 0.13 N/mm³ (e ≤ 0.25 mm) vs 45° edge (contact ≈ 1.7 mm wide) ≈ 1.6 N/mm³, if the same snow (not stated). (3) DIC: deformation spreads ~6 indenter widths. Hypothesis: pressure per sinkage falls with contact width, Bekker's p = (k_c/b + k_φ)·zⁿ of terramechanics; fitting (2) alone gives k_c ≈ 2.6 N/mm², k_φ ≈ 0.09 N/mm³ (one example, speculative). 0006 P6 |
| Layered column law (exponential capacity per layer) | assumption | Shape chosen for a soft layer over a hard one; no source for capacities |
| Elastic reload k_e = 10·H_V (instantaneous) | **contradicted in form**; decisive | Sets the sideways hold: F_c/N 0.31 / 0.75 / 0.87 at 2 / 10 / 100·H_V (`machining ke`). Theile et al. 2009 (Tribol. Lett. 36:223), hard snow ρ ≈ 500, UHMWPE impactor, 100 ms cycles to 150 kPa: 22 µm total; permanent only on first loading (5–10 µm, grain tops and bonds); ≈ 20 µm delayed elastic, fully recovered, Kelvin K₂ = 26.2 N/mm, c_v = 550 kg/s per surface grain (τ ≈ 21 ms); matrix elastic ≈ 0.5 µm (E ≈ 1.2 GPa, negligible); ski base 2–3 µm. Per area (my arithmetic, 0.49 grains/mm² at full load): K ≈ 1.3·10¹⁰ Pa/m ≈ 1.3·H_V of the hard-piste state, c ≈ 2.7·10⁸ Pa·s/m. So reload is mostly *delayed*, a near-surface property (not E/B scaling: the matrix term that argument rests on is negligible). Under an edge (passage ≈ 0.3 ms ≪ τ) only the stiff instantaneous part acts, favouring the stiff end of the sweep. Planned: instantaneous spring + Kelvin recovery with state in memory (0003 plan 2) |
| Contact force = exact gradient of the column work | physics, verified | Gradient to 10⁻⁹, Jacobian to 8·10⁻⁶ |
| Plastic memory on a 2 mm raster, with detailed cells (facet memory) | verified (groomed); hard piste **pending** | Raster alone is unconverged for the sideways force (needs cells ≲ depth/10). Cells where an imprint kinks (edge, bevel, contact front) keep frozen corners plus exact swept facets (0003). Groomed, 45°, 2 mm cells: F_c/N 0.758 vs 0.759 converged at 0.0625 mm; ±4 % chatter at cell crossings. Facets per cell (4) and pruning are numerical choices |
| Force terms for jumps of δ_p at detailed-cell borders | physics, verified | Boundary term of ∫ψ over a moving range; `force_is_gradient_of_contact_work` passes |
| Sideways force while skidding (base pushed into fresh snow) | physics; **open** (resolution, k_e) | The column-work gradient makes the snow push normal to the base, which is what machining data show for snow and ice (Komissarov 2021). Converged at 45°: 0.76·tan Ψ (groomed), against tan Ψ in theory and up to 1.45·tan Ψ measured. The shortfall tracks k_e (the groove floor springs back onto the trailing corner) plus an unexplained ≈ 0.12 (`machining` bench) |
| Bristle friction (elastoplastic, true static) | assumption (form) | Standard pre-sliding friction model; μ_k estimate; μ_s, z_ref **unsourced** |
| Onset shear failure S_f (Mössner) | measured, unused | What it means for a ski under load is open: it is a plate test at prescribed depth (0003 revision) |

## Flowing snow (core/src/snow/flow.rs, decision 0004)
| Mechanism | Status | Basis / note |
|---|---|---|
| Depth-averaged granular equations (Savage–Hutter type), hydrostatic | physics; K = 1 is an assumption | |
| Basal Coulomb friction μ | measured range (Platzer 2007), chosen point 0.45 | Constant μ has no steady chute regime; rate dependence **open** |
| Staggered scheme, exact Coulomb projection, per-cell yield | verified | Exact acceleration, exact rest, dam break converging to the exact solution, mass to rounding. Per-cell yield is an O(Δx) approximation at deposit toes |

## Design claims not yet in code
| Claim | Status | Where |
|---|---|---|
| Inertia of displaced snow matters in soft snow and powder, not on hard snow | estimate (my order-of-magnitude) | 0005 |
| Two independent mechanical properties beyond density (H_V, S_f) | measured (Mössner statistics) | 0006 |
| Regime map of dimensionless numbers | assumption (dimensional analysis), unvalidated | 0006 |
| Merchant machining theory for onset failure | contradicted (Mössner 2013) | 0005, 0006 |
| Ski reaction normal to the base during sustained skidding, F_c ≈ N·tan Ψ | measured (Tada & Hirano; Tada & Kobayashi; Lieu & Mote; synthesis by Komissarov 2021) | 0003 gate |
| Elastic contact stiffness scales as E/B (Winkler modulus of a strip on a half-space) | physics, but **not the dominant compliance** under a ski (Theile 2009) | 0003 plan 2, superseded |
| Facet memory (per-cell wedge profiles) resolves edge cuts at any cell size | assumption, not prototyped | 0003 plan 1 |
| Shear element for sideways resistance (0003 version 1) | withdrawn | Compared a prescribed-depth plowing force against an onset strength |

## Papers wanted (paywalled; ask the user)
Listed only when they unblock the critical path. Kept short on purpose.
1. *(received 2026-12-07, used above)* **Theile, Szabo, Deplazes, Nachbauer, Erard (2009),** *Tribology Letters*, [doi:10.1007/s11249-009-9476-9](https://doi.org/10.1007/s11249-009-9476-9). Elastic and delayed-elastic snow response under a ski base. Sources k_e, which the `machining` bench shows sets edge hold, and the damping that governs rebound and groove riding. **Highest value.**
2. **Federolf, Jeannin, Scheiber, Denoth (2006),** "Deformation of snow during a carving turn", *Cold Regions Science and Technology* 46. Measured pressure–penetration normal to a real ski base: an independent check of the column law under a ski.
3. **Mössner et al. (2014),** *Scand. J. Med. Sci. Sports* 24(3):577–585. The hypoplastic memory model validated on trajectories; the basis of 0002's memory.

Freely available and already used: Mössner 2013 (J. Glaciol.), Komissarov 2021a/b (Sports Engineering, open access), Mellor 1975 (IAHS 114).
