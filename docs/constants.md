# Documented constants

Every number the physics reads appears here with its source and status.
- **sourced:** taken from a cited measurement or standard reference.
- **estimate:** derived from first principles or typical published values, with the reasoning given.
- **provisional:** a placeholder that needs a better source before Milestone 1 sign-off.

Tuning these toward an outcome is forbidden (README principles). They change only when the source changes.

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
| Penetration law | p = H_V·δ (single layer) | sourced | Mössner et al. 2013, J. Glaciol. 59(218):1170–1178, "p = H_V ε, F_n = H_V V" |
| H_V presets | 0.2 / 1 / 10 / 90 N/mm³ | sourced range, chosen points | Same paper: H_V measured from 0.04 (fresh snow on pistes) to 90 N/mm³ (late-summer glacier). Soft piste, groomed, hard piste, glacier are points inside the measured range, not fits to any outcome. |
| Failure shear stress S_f | 0.04–0.40 N/mm² | sourced (not yet used) | Same paper; S_f(ρ) = −0.047 + 0.00031ρ with rmse 0.059 N/mm² (weak). Onset of failure of a plate at prescribed depth, quasi-static: not the sideways force of a loaded ski, which follows machining (F_c ≈ N·tan Ψ, 0003). **H_V and S_f are statistically independent** (n = 35, p = 0.52), and H_V is unrelated to density (p = 0.99) over 420–740 kg/m³. So they are two independent state properties, not functions of density (decision 0006). Tool 200 × 62 mm, loads 12–492 N, edge angle 0°–60°: F_n = (0.99 + 0.14θ)·H_V·V. |
| Inclined-plate resistance on pistes (cm scale) | p_mean = A·D + B; A = 5 / 25 / 40 MPa/m, B = 0 / 0.2 / 0.4 MPa (soft groomed / recreational / hard-icy, θ < 40°); above 30–45° A ≈ 2 / 15 / 20 | sourced (Federolf et al. 2006, CRST 46:69, Table 1) | 3 mm < D < 30 mm, 30 mm/s. Vertical columns predict p_mean = H·D/2 at any angle, so H ≈ 2A: 10–100× below edged-tool H_V. The test presets (H_V 0.2–90 N/mm³, linear at all depths) are far too stiff at cm depth; see 0006 P6. A* ∝ 1/cos θ measured (fit printed as 0.93·cos⁻¹θ − 63, apparently 93·cos⁻¹θ − 63 MPa/m). |
| Crush-front law (L5) | elastic k_e to onset σ_b, then σ_b + h·(δ − σ_b/k_e) | sourced form; implemented (`Snowpack::crush`) | 0006 P6. Abele & Gow 1976 (yield envelope, crushed density), Federolf 2005 (piston ramp, plateau, bulb density), Fukue 1977 (brittle plateau, confined zone), Tada & Hirano 2002 (cutting ∝ depth, P_H ≈ σ_b at every angle). σ_b = 0 recovers the plain column law. |
| Federolf piste states | σ_b = 0 / 0.2 / 0.4 MPa, h = 0.01 / 0.05 / 0.08 GPa/m (soft / average / hard); k_e = KE_SURFACE | sourced (Federolf 2005 Table 4: B, 2A); k_e from Theile 2009 | Mapping under L5 with along-motion columns, p̄ = σ_b + h·d/2. ≈ 250 Agenvis tests, Davos, 2002–03, θ ≤ 40°. Federolf's unloading C = 0.15 / 0.50 / 1.15 GPa/m is plate-scale (bulk ≈ E/a over a ≈ 0.1 m plate) and kept only as `federolf_plate` for comparison: with it, springback behind the edge holds F_c/N at 0.44–0.74·tan Ψ (0003, 2026-12-07). |
| k_e (elastic reload) | 10·H_V | provisional | No source. Must exceed the virgin stiffness. Sets rebound, groove-wall stiffness and, through springback behind the edge, the sideways hold (F_c/N 0.31 / 0.75 / 0.87 at 2 / 10 / 100·H_V, groomed, 45°). Theile et al. 2009 (hard snow, ρ ≈ 500): reload is ≈ 90 % delayed elastic, Kelvin per area K ≈ 1.3·10¹⁰ Pa/m, c ≈ 2.7·10⁸ Pa·s/m, τ ≈ 21 ms (per-grain fit × 0.49 grains/mm², my conversion); instantaneous part stiff (ski base 2–3 µm, matrix 0.5 µm at 150 kPa). The constant k_e is to become an instantaneous spring plus this Kelvin element (0003). |
| KE_SURFACE (near-surface reload, crush-front states) | 1·10¹⁰ Pa/m | sourced, one snow | Theile et al. 2009: 5 mm sample of sintered ρ ≈ 500 snow under UHMWPE, so bulk compliance excluded (0.5 µm of 22 µm). Recoverable ≈ 20 µm at 150 kPa (secant 7.5·10⁹); Kelvin fit per area ≈ 1.3·10¹⁰. Delayed (τ ≈ 21 ms), so stiffer still under a passing edge: not modelled, since at δ_e ≈ 20–40 µm the hold is already within 7 % of tan Ψ. Variation with snow state unsourced. |
| SWEEP_RAMP | 1·10⁻⁵ m | numerical | Sideways travel per step over which crushing friction blends in (off below, full above 2×; `crush_weight`). Regularises the set-valued, dry-friction-like cutting resistance at rest, which stalls Newton. ≪ any contact width. |
| μ_k | 0.04 | estimate | Within the 0.02–0.1 range reported for polyethylene bases on snow, and inside the behaviour catalogue's field range 0.023–0.139 (its Appendix D.2; 0016). The free glides return it unchanged (0016). Needs a citation tied to temperature and speed. |
| μ_c (MU_CRUSH, crushing friction) | 0.15 | sourced, two snows, one lab | Tada 2014 (compacted 361 kg/m³) and Tada & Kobayashi 2005 (granular 554 kg/m³, via Tada 2014 Fig. 9): F_c/F_V = tan α + 0.19 ± 0.03 at α = 15–45°, γ = 15–90°, 1–5 m/s, steel cutter. 0.15 = 0.19 less μ_k. It acts on the vertical load of crushing contact, against across-edge travel only; the along-edge drag is ≈ 0.05·N (0003, 2026-12-07 d). Variation with snow state is unsourced. |
| CRUSH_SLOPE (μ_c full from face slope) | tan 15° | half sourced | μ_c is zero on a face that does not rise ahead of its across motion (physics: no crush rate) and full from 15°, the lowest edge angle Tada measured (data). The C² blend between is an assumption. |
| μ_s | 0.12 | provisional | No source for ski-on-snow static friction. |
| z_ref (bristle) | 0.2 mm | provisional | Pre-sliding displacement scale. No source. |
| Edge corner segments | 8 per corner | accepted | Sagitta 0.5 % of the tune radius. |
| Column cell (`COLUMN_CELL`, column contact, 0010) | 0.25 mm (benches 0.5 mm; at play `Snowpack::column_cell`: a sixteenth of the 1 MPa depth, 0.5–2 mm) | numerical | A resolution, not a property: results must converge as it is halved. Cornering at 35° gives R_path 24.2 m at 0.5, 0.25 and 0.125 mm. Bounded below by the grain scale (sub-millimetre on pistes, an estimate). |
| Column forgetting reach | binding to farther ski end (1.13 m, GS ski) beyond the plan hull of the skis' outlines, this step and the last | geometry | The hull of both skis covers everything either can meet again while they translate (snow crosses it in a straight line seen from the skis, at any speed). The reach covers a pivot about the binding, whose ski ends sweep circles of that radius, and sliding back as far. Snow beyond reads as fresh. Replaced a 2 s timer, whose memory grew with speed. With several skiers the hull must be per skier. |
| `ring_spacing` (column contact) | 10 mm | numerical | Spacing of the ski-surface rings within an element. No effect on the 35° carve (0010). |
| Sweep edges (`SWEEP_EDGES`, column contact) | `sil-lines`: lines along the ski whose two faces lie on opposite sides of the motion | numerical | Under translation only silhouette edges trace the bottom of the swept volume. Edges across the ski and quad diagonals join faces ≈ ring spacing / bending radius (≈ 5·10⁻⁴ rad) apart, so their patches cut ≈ 2 µm past the poses at 16 mm per step, a tenth of δ_e. All four modes (`lines`, `all`, `sil`, `sil-lines`) agree within the time-step spread; `all` is the reference (0010). |
| `SIL_TOL` | 10⁻⁶ m | numerical | A face moving less than this along its own normal within a step counts as tangent to the motion. The deepest a skipped edge can cut below both poses is half of it. Below Theile's 5–10 µm first-load permanent sinkage. |
| `SWEEP_MARGIN` | 2 mm | numerical | How far the solver's iterates may stray from the step's guess, and the next pose from its prediction (one step's travel ahead). Sweep candidates are kept within it plus a ring spacing of where the faces lie below the surface; swept patches beyond that are recorded, and written into their columns only when a ski will stand over them. A column outside is still read exactly. Results are bit-identical to writing every swept column (0010). |
| Step limit (`STEP_AT_100UM`, `STEP_MAX`; at play `Snowpack::step_limit`) | 1.25 ms at a 0.1 mm contact width, ∝ √width, at most 2 ms | numerical | A resolution, not a property. The width is the larger of the snow's 1 MPa depth and the edge radius, times cot θ above 45°. Calibrated on overloaded carves (0010, "A step per snow"): longer steps on hard snow or ice turn a gradual wash-out into a spin-out. Soft, groomed, Stuben and Federolf snows stay at 2 ms; hard piste (H_V 10) 1.25 ms; ice 0.88 ms with a 50 µm edge, 0.42 ms with a 5 µm one. |
| `STRAY_WIDTHS` (perfsuite, viewer; `World::max_stray`) | 4 contact widths | numerical | A step whose accepted pose lies farther than this from the solver's guess is split. A safety net under the step limit: it catches the overloads the limit misses (heavy demand at 65°) with 0–45 splits per second; at 1–2 widths it splits so often that its first-order restarts damp chatter (0010). |
| Design speed | 45 m/s | requirement | The fastest verified World Cup downhill peak (44.97 m/s). The contact must stay correct and affordable up to it. |
| `EDGE_TOL` (column scanline) | 10⁻⁹ m | numerical | Within this distance of a row span's end the exact edge-function test decides whether a column lies inside a triangle. Roundoff only. |
| `crease_filter` | 0 (off) | withdrawn default | Rounding the section creases over one cell blunted the cutting edge and broke cell convergence (0010). The proper fix is per-face pieces for columns that straddle a crease. |
| `COLUMN_ROUND` (column law corner rounding) | 1 µm | numerical, accepted (2026-12-09) | The onset and reload/virgin corners of the column law, the crush weight and the swept reload are C¹ blends over ±ε (the ramp's box filter). p moves by at most k_e·ε/4 within ε of a corner, against sinkages of 0.1–5 mm. Gives Newton a continuous slope (0010). |
| `FREEZE_MARGIN` | 40 µm | numerical | Depth margin of a step's frozen column lists: columns this far above contact at the recording pose are kept (0010). |
| `FREEZE_MOVE` (env `FREEZE_MOVE`, µm) | 10 µm | numerical | Largest vertex travel from the recording pose at which a Jacobian evaluation keeps the frozen lists; f64 evaluations always keep them. 50 µm breaks ice (hold spins out; its contact is ≈ 40 µm deep) (0010). |
| Crease band of the frozen lists | 2·`FREEZE_MOVE` | numerical | A frozen column this close (plan) to a crease takes its depth under the highest nearby lower plane, the convex section's true surface, so a crease moving past it changes only its force direction (0010). The recording pass takes the same depth, so the two passes agree at the recording pose (2026-12-09 d; they did not, which made a jump in the residual). |

## Flowing snow (core/src/snow/flow.rs, decision 0004)
| Constant | Value | Status | Source / reasoning |
|---|---|---|---|
| Basal friction μ (flowing snow) | 0.22–0.55; bench and tests use 0.45 | sourced range, chosen point | Platzer, Bartelt & Kern 2007, GRL 34, doi:10.1029/2006GL028670: chute force plates, Mohr–Coulomb fit, no velocity dependence of basal S/N. Rate dependence pending the chute-regime evidence (0004). |
| Cohesion | 0 (not modelled) | omitted | Platzer et al. measured about 500 Pa in several wet-snow flows. |
| Earth-pressure coefficient K | 1 (hydrostatic) | estimate | Standard choice in depth-averaged granular models; Savage–Hutter active/passive K not used. |
| Flowing / deposit density | none yet | needed | The layer is volume-only until it exchanges mass with the snowpack (0004 step 3). |
| Bench cell size | 0.5–4 cm | bench | Convergence shown in `sluff_chute`. Game resolution set by the convergence gate once the rheology is sourced. |

## Solver
| Constant | Value | Status | Notes |
|---|---|---|---|
| Step h | 1 ms (bench default) | provisional | Set by the convergence gate. See docs/decisions/0001-solver.md for BDF2 dispersion. |
| Newton tolerance | 10⁻¹² m/s (floored at 64 ulps of position per step) or 10⁻¹² N·s residual; 40 iterations max | accepted | Converged Newton, line search on the incremental potential (decision 0001). Non-convergence is an error. |
| Stalled Newton (`NewtonSettings::stall_iters`) | 3 iterations | numerical (2026-12-09) | A step fails after 3 iterations in a row whose step α·‖d‖ is below the velocity tolerance while ‖d‖ is above it. The iterate is stuck: the next iteration repeats the direction the line search just rejected. It used to repeat to the 40th iteration. Perf suite: the same retries and readings at 2, 3 and 5, and identical iterations and readings on all 41 scenarios at 3 (0010). |
| Newton tolerance on the column contact (`COLUMN_NEWTON_TOL`, rig and cornering defaults) | 10⁻⁷ m/s or 10⁻⁷ N·s, with gated chord iterations (`COLUMN_CHORD`) | accepted for benches (2026-12-08; 10⁻⁷ and chord 2026-12-09 h) | The column force changes stepwise as columns change faces, so Newton stalls near 10⁻⁹ m/s and 10⁻¹² only adds iterations and retried steps: in the 8 m/s carve, 8.1 Newton iterations and 6 retries in 200 steps against 3.8 and none, at 9.2 against 4.4 ms per step. The second-half means match. 10⁻⁶ m/s over 1 ms is 1 nm. Not converged for the static hold: drift 1.328 mm from 1.5 to 3 s at 10⁻⁶ against 1.290–1.291 at 10⁻¹² (−170 N, 0008). The hold itself is unchanged, with no creep (first reference run, 2026-12-08). Since the frozen lists (0010, 2026-12-09) the face switches no longer happen within a step, and Newton converges quadratically in ≈ 2.2 iterations; 10⁻⁶ is kept. **2026-12-09 h:** 10⁻⁶ is not converged on ice (15 m/s carve R_path 25.8 m against 25.0 at 10⁻⁷ and 10⁻⁸; ice hold 3.8 against 2.7 mm). 10⁻⁷ with chord iterations gated on the frozen lists costs 5 % less over the suite than 10⁻⁶ without (0010). |
| Newton tolerance, benches (`TOL`) | 10⁻⁴ m/s on the correction or 10⁻⁴ N·s on the residual | accepted for benches (0010) | A physical tolerance: 10⁻⁴ m/s over a 2 ms step is 0.2 µm of position. Column results agree with the strict tolerance at ~4× lower cost in the 8 m/s carve, **not at 40 m/s**: R_path 27.1 m against 27.7 m at 10⁻⁵–10⁻¹² (0010, 2026-12-08). Use `COLUMN_NEWTON_TOL` (10⁻⁶) for fast runs. |
| Crust plate hold (`crust::HOLD`) | 10⁻⁹ × E/t per unit area | numerical (0011) | Ties each plate node to where its solve started, so a cracked piece resting on snow it already compacted stays put instead of being indeterminate. 5 Pa/m for 10 mm at 50 MPa; the elastic checks move < 10⁻⁵. |
| Crust lab boot-sole load span | ±150 mm about the boot centre, uniform | bench fixture (0011) | How `crustlab ski` loads the ski; a boot sole is ≈ 0.3 m. The crack load depends on it through the ski's bending near the boot. |
| Newton trust region (`NewtonSettings::max_move`, `max_turn`) | 5 cm, 0.3 rad per trial | numerical (2026-12-10, 0014) | A 1 ms step's travel at 45 m/s, and far more than a ski turns in a step. Bounds wild line-search trials (a landing trial in the prototype rasterized millions of columns). Converged results don't depend on it: golden identical with it on. |
| Line search C2 | 0.25 | accepted | Strong-Wolfe curvature fraction. Efficiency only; the solution does not depend on it. |
| `element_length` / `max_turn` | 0.09 m / 0.08 rad | accepted | Structural error ≤ 0.25 % vs the continuum (bench) |
| `station_spacing` | 0.04 m | provisional | Set by the contact convergence gate |

## Skier (core/src/skier.rs; `SkierSpec` in bench/src/corner.rs; decision 0017)
**Game feel, not provenance.** The body is tuned for an expert's responsiveness (0017, the user's direction of 2026-12-10). Its forces are internal to the skier, so none of these values touches the snow or the skis. Sources give a scale only.

| Constant | Value | Status | Notes |
|---|---|---|---|
| Skier mass | 86 kg (43 per ski) | game feel | The carriage's load |
| Boot (boot, foot, shank) | 6.7 kg each; box 0.3 × 0.12 × 0.2 m | game feel | Boot ≈ 2 kg plus foot and shank |
| Body (pelvis and above) | the rest, 72.6 kg; box 0.25 × 0.35 × 0.9 m | game feel | One rigid body |
| Geometry | hips 0.09 m either side, centre 0.15 m above them; legs 0.70 m hip to ankle | game feel | |
| Leg impedance k | 20, 20, 6 kN/m (x, y, along); 3, 3, 1 kN·m/rad (roll, pitch, yaw) | game feel | Along the leg per mode, 0017 table |
| Leg damping c | 1, 1, 1 kN·s/m; 60, 60, 20 N·m·s/rad | game feel | |
| Strength | 1500 N sideways and fore–aft; 300, 300, 100 N·m | game feel | Smooth saturation s/√(1 + (s/lim)²) |
| Push along the leg F₀ | 15 N/kg of skier per leg (30 N/kg both legs) | scale from Samozino et al. 2012 (not re-read) | Force–velocity factor 1 + ż/v₀, between 0.05 and 1.6 |
| v₀ | 3 m/s | scale from Samozino et al. 2012 (not re-read) | Extension speed at which the push vanishes |
| Pull | 300 N | game feel | Lifting a boot |
| Skeleton stops | 0.35 m (squat), 0.86 m (straight); 5·10⁶ N/m² onset, 2·10⁴ N·s/m² | game feel | Force k·x² + c·x·ẋ at penetration x |

## Test rig (bench/src/rig.rs)
Fixture properties of the testing machine, not of the ski or the snow. No source: chosen stiff enough not to dominate the ski's response.

| Constant | Value | Status | Notes |
|---|---|---|---|
| `BOOT_SOLE` | 0.31 m | estimate | Mid-size adult boot sole length |
| `BINDING_K` | 2·10⁶ N/m | provisional | Toe and heel translational stiffness |
| `HEEL_K_LONG` | 1·10⁵ N/m | provisional | Heel forward-pressure spring along the ski, so the ski can bend under the boot |
| `BINDING_KR` | 2·10⁴ N·m/rad | provisional | Rotational stiffness per binding piece |
| `BINDING_BETA` | 2·10⁻⁴ s | provisional | Binding damping c/k |
| `GUIDE_KR` / `GUIDE_BETA` | 2·10⁵ N·m/rad / 2·10⁻³ s | provisional | Rotational guide holding the carriage's attitude; translation free |
| Carriage | 40 kg, 0.3×0.12×0.2 m box | fixture | Load on one ski |

## Ski-first game (0018, unsourced: game feel)
| Value | Where | Source |
|---|---|---|
| Platform 57 kg, upper body 10 kg (yaw 1.8 kg·m²), hips ±0.11 m, leg 0.80 m | `ski/src/session.rs` | Main-thread spec; unsourced |
| Leg impedance: x 4e4 N/m; y 3000 N/m, capped at 600 N; z 1500 N/m plus goal force; roll 1500 N·m/rad, capped at 120; pitch 300, capped at 150; yaw 3000 | `ski/src/session.rs` | Main-thread spec; unsourced |
| Width bar 4e4 N/m, 1500 N·s/m | `ski/src/session.rs` | Unsourced |
| Hold 1500 N·m/rad, 500 N·m·s, cap 250 N·m (specified 80–100) | `ski/src/session.rs` | Departure: see 0018 Build results |
| Newton tolerance 1e-3 m/s | `ski/src/session.rs` | Flight build's game setting |

## 0019 single ski experiments

All choices are test values. One half of an assumed 80 kg load gives 40 kg on the corner carriage. The 0.15 m pad arm is half a 30 cm stance. Roll gain 1200 Nm/rad and damping 24 Nm s/rad apply near flat to both designs. Direct caps at 120 Nm from 0018's estimated range. Pads caps at arm times static normal weight times projected width factor. Stick range ±45° at 3 rad/s. Trigger range ±90° with 0.01 deadzone, 1 m/s minimum planar speed, 60 Nm/rad gain, 10 Nm s/rad damping and 30 Nm cap. Optional yaw drag defaults to zero. Game discretization and tolerance follow ski/src/session.rs. The scenario times and 85° termination threshold are test choices.

### 0019 second pass (test choices, supersedes the original lab defaults)

* The low carriage was a 40 kg box, 0.30 × 0.12 × 0.20 m. Its centre is 100 mm above the toe/heel attachment midpoint, 150.31 mm above the undeformed carver base at the mount. Its diagonal inertia is (0.18133, 0.43333, 0.34800) kg m². Retain that rotational inertia on a 4 kg plate. A co-centred 36 kg slider carries spherical inertia 1.8 kg m² about each axis. The combined centre moves 90% of the relative stroke from the plate. This is an effective model, not a density-derived 4 kg plate.
* The guide uses the local snow normal, sampled once per step. Tangential stiffness and damping 200 kN/m and 1400 Ns/m. Normal goal 36 kg times normal gravity, stiffness 1500 N/m, damping 600 Ns/m. Stops at ±150 mm add quadratic stiffness 5e6 N/m² and damping 2e4 Ns/m² times penetration. Rigid comparison uses 2e6 N/m and 2500 Ns/m instead of the pressure law. Two skis start 220 mm apart. A signed fraction of full edge redistributes up to 40% of each equal goal, giving 70/30 at full input. No width bar or alignment force.
* Roll uses the original gains and slew, external moment scaled at the limit by last accepted normal load divided by static normal weight including the ski, clipped to [0,1]. Pads retain the 40 kg normal weight budget and projected arm. Optional +15 Nm nose-down pitch, capped at ±80 Nm and scaled by the same factor.
* Internal yaw uses relative angular velocity about the sampled normal, 10 Nm s/rad, integral of that rate times 120 Nm/rad, and a ±60 Nm total cap. Zero spring comparison retains damping. Servo requests 60 Nm/rad of wrapped slip error up to 60 Nm. Effort requests 60 Nm times trigger. Free disconnects all three. No world yaw damper. Previous 30 Nm external servo removed.
* Settle 0.6 s under normal gravity, launch at prescribed speed with histories reset. Motion acceleration filter 150 ms. Angulation bounds −10° to 40° mirrored for right turns (within 0.5° of flat use lean sign), lean 65°, saturation 300 ms, edge 70°. Report rising edges without stopping. Effective normal gravity floor 0.1 m/s². Lab abort remains 85°. These are proposed diagnostics, not validated human limits.
