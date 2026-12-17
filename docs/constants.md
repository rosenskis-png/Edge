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
| Camber height (`SkiDesign::camber`; presets 3–9 mm, default 4 mm; Mössner GS bench 7 mm) | 3–9 mm | estimate, unsourced | **The carve depends on it at first order** (0026): GS on the sledge carves at 37 / 31.5 / 26 / 23 m with 0 / 2 / 4 / 7 mm; without camber a steady carve skids out (the afterbody rides above the forebody's groove). An unvetted manufacturer explainer gives 3–5 mm as typical (Salomon). The sledge tracks imply about 4 mm (GS) and 7 mm (carver), a prediction to check against the real skis, not adopted. |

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
| k_e (elastic reload) | 10·H_V | provisional | No source. Must exceed the virgin stiffness. Sets rebound, groove-wall stiffness and, through springback behind the edge, the sideways hold (F_c/N 0.31 / 0.75 / 0.87 at 2 / 10 / 100·H_V, groomed, 45°). Theile et al. 2009 (hard snow, ρ ≈ 500): reload is ≈ 90 % delayed elastic, Kelvin per area K ≈ 1.3·10¹⁰ Pa/m, c ≈ 2.7·10⁸ Pa·s/m, τ ≈ 21 ms (per-grain fit × 0.49 grains/mm², my conversion); instantaneous part stiff (ski base 2–3 µm, matrix 0.5 µm at 150 kPa). The constant k_e is to become an instantaneous spring plus this Kelvin element (0003). 0019: it sets the grip cap through the springback zone under the sidewall. **Built (0019, 2026-12-12):** k_e is now the long-age reload; a column crushed `age` ago reloads at k_e/(1/r + (1 − e^(−age/τ))(1 − 1/r)) (`KE_INSTANT_RATIO`, `RELOAD_TAU`). |
| KE_SURFACE (near-surface reload, crush-front states) | 1·10¹⁰ Pa/m | sourced, one snow | Theile et al. 2009: 5 mm sample of sintered ρ ≈ 500 snow under UHMWPE, so bulk compliance excluded (0.5 µm of 22 µm). Recoverable ≈ 20 µm at 150 kPa (secant 7.5·10⁹); Kelvin fit per area ≈ 1.3·10¹⁰. Delayed (τ ≈ 21 ms), so stiffer still under a passing edge: modelled by column age since 0019 (`KE_INSTANT_RATIO`, `RELOAD_TAU`). Variation with snow state unsourced. Independent support: Federolf et al. 2004 measured unloading C = 15 MPa/mm (1.5·10¹⁰ Pa/m) on the Neuss ski-hall snow (0026); it conflicts 13–100× with the plate values of Federolf 2010. |
| `KE_INSTANT_RATIO` (reload stiffness of a freshly crushed column over k_e; under the series element, 0022, K₁/k_e, with K₂ = k_e·r/(r − 1)) | 30 | sourced, one snow | Theile et al. 2009: matrix recovery ≈ 0.5 µm at 150 kPa ≈ 3·10¹¹ Pa/m, over `KE_SURFACE` 10¹⁰. The ratio is applied to every snow's k_e (variation with state unsourced; the Mössner presets' 10·H_V is itself unsourced). Raises the held-skid cap to the stiff-reload column: 1.03 at 45°, 1.78 at 65° (0019). |
| `RELOAD_TAU` (delayed recovery time constant) | 21 ms | sourced, one snow | Theile et al. 2009, Kelvin fit per surface grain: K₂ = 26.2 N/mm, c_v = 550 kg/s, τ = c/K. Under the series element (0022, on by default since 2026-12-15) it is τ = c/K₂ of each column's Kelvin strain, and the Kelvin loss is modelled; the age rule (0019) used only the quasi-static recovery. |
| `STAMP_RING` (steps whose commit times are kept for column ages) | 4096 | numerical | The ratio table stops at 16τ = 0.34 s, within 10⁻⁷ of 1; the ring covers that down to h = 82 µs. Beyond the table a column reads the age-free k_e (0019). |
| `PISTE_DENSITY`, `PISTE_CRUSHED` (undisturbed and crushed density of prepared piste; crush-front momentum, 0021) | 450 / 700 kg/m³ (ρ* = ρ₀ρ₁/(ρ₁ − ρ₀) = 1260) | sourced, one snow | Federolf 2005: a sintered piste sample of ρ₀ = 450 crushed under a 1 cm² piston to a bulb of 690–710 (0006 P6; L5 predicts 674 from Abele & Gow's envelope). Used for every prepared-piste preset (Mössner, Federolf): Mössner et al. 2013 measured 420–740 and found H_V unrelated to density, so no preset's own density is known. `Snowpack::crush` without `with_density` has none (no inertia). |
| `AG_SIGMA`, `AG_RATE`, `AG_RHO` (Abele & Gow compaction envelope) | σ_y(ρ) = 0.05 MPa·e^(0.0154(ρ − 500)) | sourced | Abele & Gow 1975/1976 via Shoop 2001 Table 2 (0006 P6): the stress that compacts snow to density ρ in confined compression. Used for L5's crushed density and `Snowpack::new_snow`. Below a few kPa an extrapolation (range of the data not checked). |
| `new_snow` law (0021) | sinks D·(1 − ρ₀/ρ_f(σ)) from onset σ_b = σ_y(ρ₀) (106 Pa at 100 kg/m³), ρ_f capped at ice (917 kg/m³, reached at 31 MPa) | sourced form | CRREL's shallow-snow sinkage z = h(1 − ρ₀/ρ_f) (Harrison 1975; Richmond, Shoop & Blaisdell 1995; review Shenvi et al. 2022) with ρ_f from the envelope. In closed form since 2026-12-15 (`column::Envelope`; it was finite layers per half decade, up to 0.1·D off near onset). Shallow snow only (vertical column walls). |
| `new_snow_10_on_ice` (0029) | 10 cm at 100 kg/m³ over a base of 9·10¹⁰ Pa/m; reload 9·10¹¹ Pa/m | chosen preset | The new-snow layer of `new_snow_10` over the ice preset's hardness, for powder on ice. The reload is the base's (`KE_FACTOR`×), since the law needs it above every loading slope. The compacted layer's real springback is far softer (0029). |
| `RHO_ICE` (`snow::column`) | 917 kg/m³ | sourced | Density of ice Ih at 0 °C (Cuffey & Paterson 2010, *The Physics of Glaciers*, 4th ed., ch. 2). The most snow compacts to: caps the envelope's ρ_f. |
| `NEW_SNOW_PRESSURE` | 3 kPa | estimate | Sets new snow's crushed density ρ₁ = ρ_f(3 kPa) (317 for ρ₀ = 100; ρ* 146): a skier's weight (≈ 750 N) over two bases (2 × 1.6 × 0.08 m²). ρ₁ is ±15 % over 1–10 kPa. |
| `NEW_SNOW_BASE` | 0.05 GPa/m | sourced value, chosen use | The groomed base under new snow: Federolf's average piste hardening (Table 4), without its 0.2 MPa onset (a column law has none). |
| `NEW_SNOW_KE` | 3·10⁸ Pa/m | **provisional** | Snow compacted to ≈ 280 kg/m³ (E ≈ 10 MPa, unsourced here) over the ≈ 3.6 cm column 10 cm of 100 kg/m³ snow leaves. |
| `ColumnLaw` inversion table | σ = 10^(k/16) Pa, 1 Pa–1 GPa | numerical | Nonlinear laws only: each inversion (virgin pressure, crossing) starts inside the table's bracket. Same root to 10⁻¹⁴; the linear presets do not use it. |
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
| Step limit (`STEP_AT_100UM`, `STEP_MAX`, `STEP_KNEE`; at play `Snowpack::step_limit`) | 1.25 ms at a 0.1 mm contact width, ∝ √width, at most 2 ms, and at most 2 ms·tan 35°/tan θ above 35° | numerical | A resolution, not a property. The width is the larger of the snow's 1 MPa depth and the edge radius, times cot θ above 45°. The edge term (0020: 1.4 ms at 45°, 0.65 ms at 65°) is calibrated on held skids on Stuben, which then keep their grip within 5 % of 0.25–0.5 ms runs; at 2 ms they lose 14 % at 45° and 50–77 % at 65°. Calibrated on overloaded carves (0010, "A step per snow"): longer steps on hard snow or ice turn a gradual wash-out into a spin-out. Soft, groomed, Stuben and Federolf snows stay at 2 ms; hard piste (H_V 10) 1.25 ms; ice 0.88 ms with a 50 µm edge, 0.42 ms with a 5 µm one. |
| `STRAY_WIDTHS` (perfsuite, viewer; `World::max_stray`) | 4 contact widths | numerical | A step whose accepted pose lies farther than this from the solver's guess is split. A safety net under the step limit: it catches the overloads the limit misses (heavy demand at 65°) with 0–45 splits per second; at 1–2 widths it splits so often that its first-order restarts damp chatter (0010). |
| Design speed | 45 m/s | requirement | The fastest verified World Cup downhill peak (44.97 m/s). The contact must stay correct and affordable up to it. |
| `EDGE_TOL` (column scanline) | 10⁻⁹ m | numerical | Within this distance of a row span's end the exact edge-function test decides whether a column lies inside a triangle. Roundoff only. |
| `crease_filter` | 0 (off) | withdrawn default | Rounding the section creases over one cell blunted the cutting edge and broke cell convergence (0010). The proper fix is per-face pieces for columns that straddle a crease. |
| `COLUMN_ROUND` (column law corner rounding) | 1 µm | numerical, accepted (2026-12-09) | The onset and reload/virgin corners of the column law, the crush weight and the swept reload are C¹ blends over ±ε (the ramp's box filter). p moves by at most k_e·ε/4 within ε of a corner, against sinkages of 0.1–5 mm. Gives Newton a continuous slope (0010). |
| `ColumnSettings::coarse_res` (block resolution) | 12 | numerical (2026-12-16; 8 until the blocks became the default) | A face takes blocks of k columns only where its depth changes by at most d_max/12 across one (d_max the element's deepest vertex). A block goes column by column where its columns' onsets (memory and Kelvin strain) spread wider than that same d_max/12. At 8, a 30°-tilted face of the 4.4 mm deep 60° machining cut took blocks and moved its F_c/N 1.786 → 1.801. 12 restores it, and the flat runs cost within 1–5 % of what they did at 8 (0024, "The memory test and the default"). |
| `ColumnSettings::coarse` (largest block stride) | 5 | numerical (2026-12-16, on by default) | The largest odd k; 1 turns the blocks off. At 5 the flat and curved runs read the same as without blocks, within the last digit or their chaos, at about 13 % less summed cost over the suite and up to 2× less on a flat ski (0010, "The flat ski"; 0024). |
| `FOLD` (columns.rs, curved terrain) | 0.01 m | numerical (0029) | A face whose edge midpoint's anchor maps more than this from the edge's own midpoint, in the frame, is folded: its columns are taken only within a cell of it in the frame, and no blocks. Above the anchor map's departure from affine on smooth terrain (sin φ·κ·L²/8 ≤ 2 mm), below a lip's (tens of cm). |
| `frame::NO_DEPTH` | −1 m | numerical (0029) | The depth a vertex reads when the Newton search along the axis does not converge (last step > 10 µm): out of any contact. On a cornice drop it fires only for vertices more than 0.5 m in the air. |
| `FREEZE_MARGIN` | 40 µm | numerical | Depth margin of a step's frozen column lists: columns this far above contact at the recording pose are kept (0010). |
| `FREEZE_MOVE` (env `FREEZE_MOVE`, µm) | 10 µm | numerical | Largest vertex travel from the recording pose at which a Jacobian evaluation keeps the frozen lists; f64 evaluations always keep them. 50 µm breaks ice (hold spins out; its contact is ≈ 40 µm deep) (0010). |
| Crease band of the frozen lists | 2·`FREEZE_MOVE` | numerical | A frozen column this close (plan) to a crease takes its depth under the highest nearby lower plane, the convex section's true surface, so a crease moving past it changes only its force direction (0010). The recording pass takes the same depth, so the two passes agree at the recording pose (2026-12-09 d; they did not, which made a jump in the residual). |
| Relief profile (`snow::Relief`, decision 0025) | smoothstep s(w) = w²(3 − 2w) across a ridge or groove | chosen form | C¹ at crests and valleys, within 0.6 % of a cosine, with no transcendental function per column. A shape, not a measurement. |
| Corduroy on the benches (`perfsuite` `CORD`) | pitch 25 mm, 5 mm from valley to crest (also 50 mm and 2 mm) | bench geometry, unsourced | No measured corduroy geometry found (2026-12-16). In the user's photo (2026-12-16) the pitch is about a quarter of a ski track's width, so about 2 cm. An unvetted wiki gives 5–10 cm. A scenario's surface, not a model constant. |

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
**Game feel, not provenance.** The body is tuned for an expert's responsiveness (0017, the user's direction of 2026-12-10). Its forces are internal to the skier, so none of these values touches the snow or the skis. Sources give a scale only. The exception is the air drag (the last two rows): an external force, sourced (0023).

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
| Drag area C_dA (`AirDrag::skier`) | 0.23 m² at hip–ankle 0.50 m (the tuck's target), 0.66 m² at 0.86 m (straight); linear between, held outside | sourced range, linear form | The ends are the catalogue's field range (D.2). Linear in shoulder height per skier (Supej et al. 2013, r > 0.94); the body's shoulders stand at the legs' length plus a constant. At the absorbing stance (0.70 m) it is 0.47 m². Physics, not game feel: it is an external force (0023) |
| Air density ρ | 1.0 kg/m³ | standard atmosphere | 1.007 kg/m³ at 2000 m; 1.05 at 2000 m and −10 °C; 1.11 at 1000 m, 0.86 at 3500 m. A game sets it from the altitude (0023) |

## Obstacles (core/src/obstacle.rs, decision 0027)
**Estimates.** No measurement of a ski on rock was found. The values set the size of the forces; the game decides what a crash is from the reported forces.

| Constant | Value | Status | Source / reasoning |
|---|---|---|---|
| Ski stiffness against rigid rock, per area (`ObstacleLaw::ski_stiffness`) | 5·10¹⁰ Pa/m | estimate | The base (UHMWPE, E ≈ 0.7–1 GPa, 1.2–1.5 mm) is in series with the core across its grain (wood, E ≈ 0.3–1 GPa over ~10 mm), and the core dominates. The order of the stiffest snow's reload (Theile's 1.5·10¹⁰, 0022). |
| Ski damping, Hunt–Crossley α (`ski_alpha`) | 0.3 s/m | estimate | Restitution ≈ 1 − α·v: ≈ 0.7 at 1 m/s |
| Onset ε, friction regularization v_ε | 0.1 mm, 0.01 m/s | numerical | ε makes the force C¹ at first touch, and v_ε keeps friction smooth through zero slip |
| μ, base (P-Tex) on rock / wood | 0.30 / 0.25 | estimate | UHMWPE on dry steel ≈ 0.10, measured (Serbiatrib 2013). Rock is far rougher and abrades the soft base. |
| μ, steel edge on rock / wood | 0.50 / 0.35 | estimate | Between dry steel on steel, 0.4–0.6 (handbook tables: RoyMech, hypertextbook), and rock on rock: granite on granite ≈ 0.95, corundum on granite ≈ 0.7, measured (arXiv 2512.01765) |
| μ, sidewall or topsheet on rock / wood | 0.35 / 0.30 | estimate | |
| μ, clothed body on rock / wood | 0.50 / 0.40 | estimate | |
| μ, base (P-Tex) on steel: rail, coping (0029) | 0.10 | data (neighbouring pair) | UHMWPE on dry steel ≈ 0.10, measured (Serbiatrib 2013); manufacturers' dynamic 0.07–0.20 (Interstate Advanced Materials 0.10–0.20, Röchling Polystone M 0.07–0.10, TIVAR DrySlide 0.08) |
| μ, steel edge on steel (0029) | 0.45 | data (handbook range) | Dry steel on steel 0.4–0.6 (RoyMech, hypertextbook) |
| μ, sidewall or topsheet / clothed body on steel (0029) | 0.30 / 0.25 | estimate | |
| μ, base on polyethylene: box top sheet (0029) | 0.25 | data (manufacturer) | UHMW on UHMW 0.20–0.30 (Artek's Duravar guide); self-mated plastics run high (Curbell) |
| μ, steel edge on polyethylene (0029) | 0.20 | estimate | UHMWPE on steel reversed, 0.10–0.20, at its upper end: the edge ploughs the softer plastic |
| μ, sidewall, topsheet or body on polyethylene (0029) | 0.25 | estimate | |
| Ski sampling (`SkiSampling`) | 5 mm along, ≤ 10 mm across the base, edge strip 2 mm | numerical | A rock's rounding should be at least twice the spacing along the ski |
| Body stiffness per collider sphere (perfsuite `BODY_K`) | 5·10⁴ N/m | estimate | Order-of-magnitude check: a 23 kg hub on a ~27 kg effective thorax at 6.7 m/s (Kroell's blunt-thorax conditions) gives ≈ 5 kN and ≈ 10 cm, the size of those tests' responses. The corridors themselves (Kroell 1971, 1974; Lebarbé and Petit 2012) were not retrieved as numbers. |
| Body damping, Hunt–Crossley α (`BODY_ALPHA`) | 0.5 s/m | estimate | Restitution ≈ 0.5 at 1 m/s, near 0 from 2 m/s. 1.0 put α·v near 6 at 6 m/s, outside the form's range (0027). |
| Skier colliders (perfsuite `obstacles`) | body: 5 spheres r 0.15 m from the hips (−0.15 m) to the head (+0.65 m); boot: 3 spheres r 0.07 m up 0.30 m of shank, plus 1 of r 0.06 m at the toe | estimate | From the skier's dimensions (0017). The knees have none. |

## Snow cover (core/src/snow/cover.rs, core/src/obstacle.rs; decision 0028, branch `claude/snow-cover`)
| Constant | Value | Status | Source / reasoning |
|---|---|---|---|
| Crushed film that halves the friction step from rock to snow (`GROUND_FILM`) | 2 mm | judgment call | A few millimetres of crushed snow keep the base off the rock; no measurement found |
| Densities that set the ground's stop for a pack with no inertia (`cover::densities`) | 450 → 700 kg/m³ | from 0021 | The piste's ρ₀ and ρ₁ (`PISTE_DENSITY`, `PISTE_CRUSHED`) |
| Ground contact law and μ on rock | as obstacles | from 0027 | The ski's stiffness, damping and the rock pairs' μ in the table above |
| A palette snow's grid cell (`Snow::set_map`) | its `plan_cell`, rounded down to the world grid's cell × 2ⁿ | numerical | Powers of two keep a recentring whole tiles in every grid |
| Class grid in the bench (perfsuite `SNOWMAP`) | 0.5 m | bench | Places an edge precisely; a generator's would be 5–10 m |
| A top of new snow's μ_k (`NEW_SNOW_MU_KINETIC`, two layers) | 0.06 | judgment call from data | Wolfsperger, Meyer & Gilgien 2021, Table 5: skis on groomed new dry snow 0.060 ± 0.008 (−1…0 °C), 0.079 ± 0.007 in falling snow (−7 °C); groomed winter snow 0.042–0.059, dry spring snow 0.026–0.037. Their coefficient includes compaction, which the columns add again: possibly counted twice in part. |
| A top's μ_s | 0.12 (`MU_STATIC`) | provisional | As every snow's; unsourced |
| Film over which the base's friction takes over under a top (two layers) | 2 mm (`GROUND_FILM`) | judgment call | The same film as the ground's (stage 1): w = 2^(−t/2 mm), t the top left under a column |
| A top's reload, bristle, crushing friction, Theile element (`Snowpack::with_top`) | the base's | judgment call | The law turns into the base's as the top's depth goes to 0 |
| Top-depth field in the bench (perfsuite `TOP`) | 0.1 m apart | bench | Uniform, or a straight ramp |

## Continuous snow (core/src/snow/state.rs; decision 0030 stage A, branch `claude/continuous-snow`)
| Constant | Value | Status | Source / reasoning |
|---|---|---|---|
| Firmness slider: the base's H_V (`HV_MIN`, `HV_MAX`), on a log scale (field in log₁₀ N/mm³) | 0.04–90 N/mm³ | sourced range | Mössner et al. 2013, the range their instrument measured, fresh snow on pistes to the late-summer glacier. The log scale is a design choice for a slider over 3.4 decades. |
| A state's base: reload k_e | 10·H_V (`KE_FACTOR`) | provisional, as every Mössner snow | Continuous in H_V. `new_snow_on`'s rule (k_e = 3·10⁸ below a base slope of 3·10⁸ Pa/m, 10× the slope above) jumps tenfold at 0.3 N/mm³, inside the slider's range, so a state's law does not use it (0030). |
| New snow weight slider: the top's density ρ₀ (`state::density_max`) | above 0, below 317 kg/m³ | **limit of the law** (0030) | ρ_f(`NEW_SNOW_PRESSURE`) from Abele & Gow's envelope. Denser snow is not crushed by the skier's 3 kPa, so the front's ρ₁ would not exceed ρ₀; its momentum ρ* = ρ₀ρ₁/(ρ₁ − ρ₀) grows without bound toward 317 (1180 kg/m³ at 250, 5500 at 300, 13500 at 310). The user's slider reaches toward 500: open. |
| New snow slider: the top's depth D | ≥ 0 | range | Shallow snow only (0021): about 10 cm and less. Not capped in code. |
| Glide slider: each layer's μ_k | 0–1 (asserted); the defaults 0.04 (base, `MU_KINETIC`) and 0.06 (top, `NEW_SNOW_MU_KINETIC`) | as their constants | Wolfsperger et al. 2021's ranges (above). A state's μ_s is the world's (0.12), at least μ_k. |
| What a state leaves to the world's own snowpack | μ_s, z_ref, μ_c, Theile's ratio and τ, the series element | design (0030) | Every state's law shares them, as a world's snows share `series` (0028). |
| Depth a state's top is built at before scaling (`TOP_BUILT`) | 0.10 m | numerical | The scaled law is the law built at the scaled depth to round-off (0028, two layers); a state's law is a pure function of the state. |
| Band cells (`Snow::set_state`) | the world grid's cell × 1, 2, 4 (0.5, 1, 2 mm on level snow), to 2 mm·cos α | numerical | 0010's cell bounds (0.5–2 mm) and `plan_cell`; powers of two keep the bands nested and a recentring whole tiles in each. |
| Band rule (`Snow::band_of`) | the coarsest band at or below the law's plan cell, from the closed-form depth to 1 MPa (`Snowpack::depth_to`) | numerical | The same cell as `column_cell`'s bisection to 10⁻¹⁵ (unit test), 0.012 µs against 24 µs. On Stuben's base at 100 kg/m³ the bands change at a top of about 1.2–1.7 cm (0.5 → 1 mm) and 3.7–4.1 cm (1 → 2 mm). |
| Fine-to-coarse carry (`state::Carry`) | the mean of the fine columns (default); the deepest (`Max`) | **judgment call**, measured (0030) | The mean keeps the compaction the fine columns did; the max keeps a track's floor and widens its walls. In the runs measured they cannot be told apart. |
| A lazily written patch's law under state fields (`Snow::finish_step`) | the law at its column's tile centre (64 columns: 3.2–12.8 cm) | **judgment call**, numerical | The scale over which an element takes one law; a law per column would cost a build per column. |
| Step under state fields (`StateFields::step_limit_near`) | the hardest state within reach (greatest H_V, least D, greatest ρ₀ among the control values there) | numerical | Each makes the contact narrower; the bench, with one step per run, takes the whole field. |
| State fields in the bench (perfsuite `STATE`) | 0.5 m apart; "stuben" 0.67 N/mm³ bare, "new10" 10 cm at 100 kg/m³ over it (μ_k 0.04 / 0.06) | bench | Uniform, or a straight ramp (the B-spline rounds its ends over about 1 m) |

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
