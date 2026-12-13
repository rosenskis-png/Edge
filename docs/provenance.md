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
| Sledge fixture (0007): binding pitch free at toe and heel, heel free along the ski; stance 0.45 m, centre of mass 0.40 m up and midway | pitch and heel from the paper's model; stance and centre of mass are assumptions; since 2026-12-13 inside two independent photogrammetric estimates from the published figures (stance 0.43 m, whole-sledge centre of mass 0.34 m, frame alone ≈ 0.375 m; 0019) | Mössner et al. 2014 joins boot sole and binding with spherical joints. Clamping the pitch locks the ski straight under the boot (a 0.6 m gap on GS snow). The path is sensitive to the centre of mass's lateral position. |
| Section properties from construction: EI = E·w·t³/12, GJ (Roark thin rectangle) | physics | constants.md |
| Laminate moduli `e_flex`, `g_torsion`, core, density | estimate | Chosen so EI, torsion frequency and mass land in published ranges; a sourced distribution is wanted |
| Structural damping, stiffness-proportional per family (β = η/ω₁) | assumption | Real laminate damping is closer to hysteretic; over-damps high modes. Loss factor η is an estimate |
| Camber shape c·sin²(πξ) | assumption | Shape barely matters; smoothness does |

## Solver (core/src/world.rs, solver/)
| Mechanism | Status | Basis / note |
|---|---|---|
| BDF2, converged Newton, line search on the incremental potential | verified | Frictionless energy never rises; h vs h/2 agree to 1–6 % on the rig (decision 0001) |
| AD Jacobians (forward mode) | verified | Contact Jacobian consistent to 8·10⁻⁶ |
| Newton trust region (`NewtonSettings::max_move`, `max_turn`) | numerical safeguard | A direction is scaled down whole if a trial would move any body more than 5 cm or turn it more than 0.3 rad. Convergence is tested on the full correction, so a converged step is unchanged. Golden identical with it on; never engaged on the perf suite's waves. It guards against the prototype's landing trial that swept a ski across square metres of columns, over 1 GB (0014) |
| Deterministic math (libm only) | verified (native and wasm32) | Enforced by clippy. Native/WASM bit identity: `wasm/identity.sh` runs the Milestone 1 rig sliding on a 12° slope, edged 30°, for 1000 steps (Newton with retries, rod, binding, column contact with sweep and friction) and digests every step's statistics, body state, contact report and the columns over the track: identical (8a726eca6f0d4f83, 2026-12-09) |

## Snow contact (core/src/snow, core/src/ski/contact.rs)
| Mechanism | Status | Basis / note |
|---|---|---|
| Penetration law p = H_V·δ, F_n = H_V·V | measured | Mössner et al. 2013; holds over edge angles 0°–60° within 15 % |
| H_V values of the test presets | measured range, chosen points | 0.04–90 N/mm³ measured. Presets are test states, not types (0006) |
| Vertical, local columns (pressure depends on the point's own depth) | **contradicted at cm scale; size effect suspected** | Support: Mössner 2013 fits F_n = H_V·V per experiment (eqn 11, weak angle term). Against: (1) Federolf et al. 2006 (CRST 46:69), inclined plates on real pistes, D = 3–30 mm: mean pressure A·D + B with A = 5 / 25 / 40 MPa/m (soft / recreational / hard-icy, θ < 40°), B = 0 / 0.2 / 0.4 MPa, i.e. column H ≈ 2A = 0.01–0.08 N/mm³, 10–100× below edged-tool H_V; A ∝ 1/cos θ (compaction follows the plate, not the vertical); above 30–45° shear fractures press snow out and A roughly halves. (2) Mössner's own Fig. 5 example: flat 62 mm tool H ≈ 0.13 N/mm³ (e ≤ 0.25 mm) vs 45° edge (contact ≈ 1.7 mm wide) ≈ 1.6 N/mm³, if the same snow (not stated). (3) DIC: deformation spreads ~6 indenter widths. Hypothesis: pressure per sinkage falls with contact width, Bekker's p = (k_c/b + k_φ)·zⁿ of terramechanics; fitting (2) alone gives k_c ≈ 2.6 N/mm², k_φ ≈ 0.09 N/mm³ (one example, speculative). Weakened: Wong 1990 bevameter series (4/10 cm, deep snow) finds no consistent size term. Competing reading: a crush plateau (Federolf 2005), 0006 P6 |
| Column law shape: linear p = H·δ with no crush plateau | **replaced by L5 (crush onset) in code; Federolf presets added; old presets kept for tests**. Was: **in doubt; L5 proposed** (0006 P6: elastic ramp, crush plateau σ_b, crushed density from the Abele & Gow 1976 envelope; predicts Federolf's bulb density 674 vs 690–710 kg/m³ unfitted) | Federolf 2005: ramp then plateau σ_c plus slow hardening on a single sample; piste plates are plateau-dominated. A plateau also predicts Mössner's sideways S·e law. Candidate L1 in 0006 P6 |
| Layered column law (exponential capacity per layer) | assumption | Shape chosen for a soft layer over a hard one; no source for capacities |
| Elastic reload k_e = 10·H_V (instantaneous) | **contradicted in form**; decisive | Sets the sideways hold: F_c/N 0.31 / 0.75 / 0.87 at 2 / 10 / 100·H_V (station `machining ke`, 2026-12-07; that bench was removed with the station contact, its column twin is `colmachining`). Theile et al. 2009 (Tribol. Lett. 36:223), hard snow ρ ≈ 500, UHMWPE impactor, 100 ms cycles to 150 kPa: 22 µm total; permanent only on first loading (5–10 µm, grain tops and bonds); ≈ 20 µm delayed elastic, fully recovered, Kelvin K₂ = 26.2 N/mm, c_v = 550 kg/s per surface grain (τ ≈ 21 ms); matrix elastic ≈ 0.5 µm (E ≈ 1.2 GPa, negligible); ski base 2–3 µm. Per area (my arithmetic, 0.49 grains/mm² at full load): K ≈ 1.3·10¹⁰ Pa/m ≈ 1.3·H_V of the hard-piste state, c ≈ 2.7·10⁸ Pa·s/m. So reload is mostly *delayed*, a near-surface property (not E/B scaling: the matrix term that argument rests on is negligible). Under an edge (passage ≈ 0.3 ms ≪ τ) only the stiff instantaneous part acts, favouring the stiff end of the sweep. Planned: instantaneous spring + Kelvin recovery with state in memory (0003 plan 2). **Built in part (0019, 2026-12-12):** the quasi-static recovery by column age, k_r = k_e/(1/r + (1 − e^(−age/τ))(1 − 1/r)), r = 30, τ = 21 ms. The reload line pivots about its crossing with the virgin curve, so the crush front and swept memory are unchanged. Each column stores the step stamp of its last crush, and a per-step table gives the ratio. Held skids reach the stiff-reload cap (1.03 at 45°, 1.78 at 65°, converged step). Not modelled: the Kelvin loss (the vertical mode's damping, HANDOFF Open 2). **Rejected (0020, 2026-12-13):** that loss as a dashpot c = τ·k_e·(1 − 1/r) parallel to the reload line. Valid only below 1/τ, it adds the viscous element a second time on top of the aged reload, at (τ/h)·K₂ per step instead of ≈ K₂, and it spun the catalogue's 35° carve out. The series element with a per-column state remains the complete form |
| Contact force = exact gradient of the column work | physics, verified | Gradient to 10⁻⁹, Jacobian to 8·10⁻⁶ |
| Sideways force while skidding (base pushed into fresh snow) | physics; **open** (resolution, k_e) | The column-work gradient makes the snow push normal to the base, which is what machining data show for snow and ice (Komissarov 2021). Converged at 45°: 0.76·tan Ψ (groomed), against tan Ψ in theory and up to 1.45·tan Ψ measured. The shortfall tracks k_e (the groove floor springs back onto the trailing corner) plus an unexplained ≈ 0.12 (`machining` bench). **Mechanism (0019):** the sprung-back floor carries the sidewall over a plan width (p/k_e)·tanθ; with p = H_V·d, R = (H_V/k_e)·tan²θ and side/vertical = (tanθ − R·cotθ)/(1 + R), matching held skids at 45° (0.36 / 0.86 / 0.96 / 1.00 at k_e 2 / 10 / 100 / 1000·H_V) and 65° (1.23 against 1.32 at 10·H_V, converged step). With the aged reload (0019): 1.03 at 45°, 1.78 at 65°. The 65° residual against tan θ (2.14) is not the springback zone, which predicts 2.0–2.1 there |
| Unload/reload stiffness vs contact size | physics + data; resolved for the column | Theile 2009 measured a 5 mm sample, so its ≈ 10¹⁰ Pa/m is near-surface (bulk excluded). Federolf plate C = 0.15–1.15 GPa/m ≈ bulk E/a over ≈ 0.1 m. Column k_e = near-surface (`KE_SURFACE`). The bulk term is a smooth station-wide settlement of tens of µm under a ski: not modelled. With plate C as k_e, springback holds F_c/N at 0.44–0.74·tan Ψ; with the surface value, 0.82–0.96 (0003, 2026-12-07 b) |
| Crushing friction μ_c: across-edge resistance ∝ vertical load on crushing contact, independent of along-edge slip | measured (two snows, one lab, steel cutter); mechanism a hypothesis | Tada 2014 (J. Ski Sci. 11:81): F_c/F_V − tan α = 0.19 ± 0.03 over α = 15–45°, γ = 15–90°, compacted and granular snow. It is the same at γ = 15°, where the face slips mostly along the edge, and the along-edge drag is only ≈ 0.05·N, so it is not face friction. Model: μ_c = 0.15 on top of μ_k, on vertical load weighted from 0 at reload start to 1 on the virgin branch, gated to faces rising ahead of the motion (full from 15°; the blend below is an assumption), opposing the station's across-ski travel (0003, 2026-12-07 d). Not modelled: at γ = 15° steep faces (α ≥ 45°) cut 27–39 % lighter per edge length (oblique chip flow?) |
| Sideways onset S·ε, independent of edge angle | measured (Mössner 2004, 2014) | S = 0.06–0.15 N/mm² from the sledge fits. Our gradient scales as H·ε²; reconcile on the bench (0006 P6 item 3) |
| Memory (hypoplastic) decides carved-turn tracks | measured, system level | Mössner 2014: track error 0.14 m with memory vs 7.5 m elastic (carver); Federolf 2010: radius right only with plastic groove plus sidecut sweep (groove ≈ 120°) |
| Bristle friction (elastoplastic, true static) | assumption (form) | Standard pre-sliding friction model; μ_k estimate; μ_s, z_ref **unsourced** |
| Column contact (0010, `core/src/ski/columns.rs`, `core/src/snow/columns.rs`): the ski surface as rings of section vertices, ruled into triangles; one column per sub-mm cell with its own δ_p; work Π = c²Σψ(δ, δ_p) | physics (same column law, Eulerian discretization), verified | Force and Jacobian are exact derivatives of Π (`coljac`, 1.2·10⁻⁵). Converged in the cell at 35° (R_path 24.2 m at 0.5 / 0.25 / 0.125 mm). Fresh-snow vertical force within 1.6 % of the station contact. Lateral force at a crease aliases with the lattice (+98 / −36 / +1.4 N at 0.5 / 0.25 / 0.125 mm) |
| Column step sweep: candidates per step from the lower-crease segments' swept patches; elastic reload p = max(0, p_v(b) − k_e(b − δ)) on the swept floor b | physics, verified on machining | Machining F_c/N 0.88–0.97·tan Ψ at 0.125 mm cells; hard snow at 60° is short, as with stations (0010). The Π_b term is dropped: with it F_c/N fell to 0.85 |
| Height-field terrain (`Terrain::Field`) | physics (geometry), verified | Uniform bicubic B-spline over control heights: C², reproduces a plane exactly; gradient and dual derivatives against central differences (tests in `terrain.rs`); curvature bound from the control points' second and mixed differences, valid because B-spline derivatives are convex combinations of them (0014) |
| Wetted region on curved terrain: depth + κL²/6 ≥ 0 | verified (bound) | The depth g = z₀ − z_face over a face has second derivatives ≥ −κ, so at a point p with barycentric weights λᵢ, Σλᵢg(vᵢ) ≥ g(p) − (κ/2)Σλᵢ\|vᵢ − p\|² ≥ g(p) − κR²/2, R the radius of any circle holding the vertices (the gradient terms sum to zero; Waldron 1998 gives the sharp form). R ≤ L/√3 for longest edge L. Replaced every-vertex counting, which made a ski in the air read its whole footprint (0014) |
| Sweep region: hull of the wet points at the start and at the guess, plus `SWEEP_MARGIN` | physics (the snow a step sweeps lies between its poses), verified by A/B | With the guess alone, fast skids lost the trail between steps' end strips (golden 45 m/s skid: 78,315 of 86,327 sampled track columns up to 1.42 mm too shallow) and touchdowns missed the start side; ice chatter fell with the fix (load cv 0.576 → 0.187 at 45 m/s). Known gap: an end pose straying past the 2 mm margin at a landing (0014 Open 2) |
| Column memory is transient and local (tiles forgotten beyond the binding-to-ski-end reach from the plan hull of the skis' outlines) | assumption | Only the skis' own passage needs the groove; ruts from earlier passes belong to the terrain (0010) |
| Low edge angles carve on the free-yaw carriage when the lateral demand is within tan θ | verified on the bench (0010) | 15° and 25° at F = 0: ω/(v/R_e) 1.00, slip < 0.1°. The 0008 push F = −0.6·tan θ·m·g exceeds tan θ below 30°, which caused the spin-outs. Locked-yaw torque −0.5 to −1.1 N·m, against 10–20 N·m of leg rotation moment in a real turn (Heinrich et al. 2022) |
| Onset shear failure S_f (Mössner) | measured, unused | What it means for a ski under load is open: it is a plate test at prescribed depth (0003 revision) |

## Flowing snow (core/src/snow/flow.rs, decision 0004)
| Mechanism | Status | Basis / note |
|---|---|---|
| Depth-averaged granular equations (Savage–Hutter type), hydrostatic | physics; K = 1 is an assumption | |
| Basal Coulomb friction μ | measured range (Platzer 2007), chosen point 0.45 | Constant μ has no steady chute regime; rate dependence **open** |
| Staggered scheme, exact Coulomb projection, per-cell yield | verified | Exact acceleration, exact rest, dam break converging to the exact solution, mass to rounding. Per-cell yield is an O(Δx) approximation at deposit toes |

## Skier (core/src/skier.rs, decision 0017)
| Mechanism | Status | Basis / note |
|---|---|---|
| The body acts on the skis only through the legs: internal forces, equal and opposite, collinear for force pairs | rule (the line between game and physics) | 0017. Only gravity and the snow move the skier as a whole; the bench drive is a bench device |
| A leg as an impedance toward a target pose, each axis smoothly saturated | game feel | No muscle or reflex model, by the user's direction (0017) |
| Push along the leg falls with extension speed (force–velocity) | form after Samozino et al. 2012 | Linear F–v of ballistic leg extension; it caps jump height without a scripted impulse |
| Skeleton stops on the hip–ankle distance | geometry | Full squat and straight leg |
| The brain: perfect state, no delay or noise | game feel | 0017; `docs/controls.md` for the intended mapping of the pad |

## Design claims not yet in code
| Claim | Status | Where |
|---|---|---|
| Inertia of displaced snow matters in soft snow and powder, not on hard snow | estimate (my order-of-magnitude) | 0005 |
| Two independent mechanical properties beyond density (H_V, S_f) | measured (Mössner statistics) | 0006 |
| Regime map of dimensionless numbers | assumption (dimensional analysis), unvalidated | 0006 |
| Merchant machining theory for onset failure | contradicted (Mössner 2013) | 0005, 0006 |
| Ski reaction during sustained skidding, F_c ≈ N·(tan Ψ + 0.19) | measured (Tada & Hirano; Tada & Kobayashi; Tada 2014; Lieu & Mote; synthesis by Komissarov 2021) | 0003 gate; in code as face normal + μ_k + μ_c |
| Elastic contact stiffness scales as E/B (Winkler modulus of a strip on a half-space) | physics; reinstated as the size scaling of the unload stiffness, with Theile's delay as the time scaling | 0003 plan 2, 0006 P6 |
| Facet memory (per-cell wedge profiles) resolves edge cuts at any cell size | superseded by edge memory (0009) | 0003 plan 1; its cells disagreed with their neighbours, glued by halos |
| Station contact's step sweep (bridges plus a crush-work flux) | removed 2026-12-09 with the station contact; the column contact's sweep replaces it | 0003 c; the bridges' switches were its one discontinuity |
| Plastic memory on shared grid edges (2 mm nodes, kinks on edges) | removed 2026-12-09 with the station contact; columns hold δ_p (0010) | 0009 |
| Shear element for sideways resistance (0003 version 1) | withdrawn | Compared a prescribed-depth plowing force against an onset strength |

## Papers wanted (paywalled; ask the user)
Listed only when they unblock the critical path. Kept short on purpose.
1. *(superseded)* Tada & Kobayashi 2005 (*J. Ski Sci.* 3:11–21): Tada 2014 repeats its method on a second snow and plots its granular data (Fig. 9), which settled the question it was wanted for. Its depth and speed series for granular snow would still help a paper, not the model.
2. *(nice to have)* Any fast (≥ 1 mm/s) indentation of one dense snow at two or more contact widths, to fix c and h_min independently.

Received and used: Tada 2014 (J. Ski Sci. 11(1):81–86, compacted-snow cutting at α, γ = 15/45/90°; crushing friction μ_c); Tada & Hirano 2002 (Sports Eng. 5:15, snow cutting regressions; bench item 6); Abele & Gow 1976 (CRREL 76-21, fast uniaxial compaction of dense snow; yield envelope); Theile et al. 2009; Federolf et al. 2006; Federolf 2005 (Diss. ETH 16065); Federolf et al. 2010 (preprint); Mössner et al. 2014; Wong 1990 (DRES CR 72/90, OCR'd); Fukue M. 1977, doctoral thesis, McGill (mechanical performance of snow: confined compression, shear, 1.2 mm blade and plate penetration); Shoop S. 2001, CRREL TR-01-16 (FE tire–terrain; Drucker–Prager cap and crushable foam for fresh snow, Abele & Gow envelope). Received, off the critical path: Shoop 1993 (methods survey); Almqvist et al. 2025 (friction review); Barthelmes 2018 TerRA (real-time terramechanics with plastic-sinkage hysteresis, no spatial memory; our memory raster does what it says it cannot); Kern et al. 2026 (arXiv 2601.04547, regression-based real-time lunar terramechanics); Muscolo & Binosi 2026 (Front. Sports Act. Living 8:1887357, skier-safety review: names Mössner's hypoplastic contact and Federolf's groove, whose formulation was numerically unstable, as the state of the art, which is useful positioning for a paper). Freely available and used: Mössner 2013, Komissarov 2021a/b, Mellor 1975.

## First Descent

Controller adapted from codex/single-ski-lab 198b0b2. The roll couple is external. The internal yaw actuator uses trigger effort plus feedback on slip and estimated slip rate. The rate combines plate rotation with filtered acceleration of the translating mass. No bound on rotor travel. These are gameplay choices. AirDrag is the quadratic force system in bench/src/sledge.rs, applied to the suspended mass. The game reuses column contact unchanged and rotates gravity over flat snow. See descent/README.md for limitations.

The 17° pitch and optional 0–5° edge bias follow first mobile playtest feedback. This approximates a skier keeping the leading edge clear during a slide. It only changes the requested roll moment through the existing target and slew limit. No new drag or surface roughness is imposed.

## Larkspur GS

The GS field experiment in docs/references.md inspired the pitch and average turning pole geometry. The spacing variations, gate widths, high-edge controller range and integration thresholds are game design choices. The GNSS study tracked helmets, while the game uses the simulated carriage trajectory. Their radii serve only as a scale comparison.
