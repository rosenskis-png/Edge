# References and how each is used

This is the single list of sources. The detail lives where each source is used: `provenance.md` (mechanism status), `constants.md` (values) and `decisions/` (analysis). For each source: what we take from it and where.

**Access**
- **R** — received or read in full.
- **F** — freely available and read.
- **C** — known only through a citing paper.
- **W** — wanted.

**Status of what we take**
- **data** — measured values we fit or test against.
- **form** — the shape of a law.
- **gate** — an acceptance test.
- **ctx** — context or positioning only.

## Ski–snow contact: compaction and the column law
| Source | Access | What we take | Where |
|---|---|---|---|
| Mössner M., Innerhofer G., Schindelwig K., Kaps P., Schretter H., Nachbauer W. (2013). Measurement of mechanical properties of snow for simulation of skiing. *J. Glaciol.* 59(218):1170–1178, doi:10.3189/2013JoG13J031 | F | **form + data.** Penetration law F_n = H_V·V. H_V = 0.04–90 N/mm³ spans the test presets. Onset shear strength S_f, independent of H_V and not set by density, which is why the snow state needs two properties (0006). Merchant theory overpredicts the edge-angle dependence. Flat 62 mm tool vs 45° edge example (size effect, P6). | `Snowpack::mossner` presets; 0002, 0003, 0005, 0006; provenance |
| Federolf P. (2005). Finite element simulation of a carving snow ski. Diss. ETH 16065 | R | **data.** Piston ramp then plateau then slow hardening on one sample: the basis of L5, the crush-front law. Table 4 piste states, mean pressure A·D + B. | L5 in `snow/mod.rs`; `federolf_*` presets; 0006 P6 |
| Federolf P. et al. (2006). *Cold Reg. Sci. Technol.* 46:69 | R | **data.** Inclined plates on Davos pistes, D = 3–30 mm, about 250 tests: A = 5/25/40 MPa/m, B = 0/0.2/0.4 MPa. A ∝ 1/cos θ. Shear fractures above 30–45°. Gives σ_b = B and h = 2A. | `federolf_soft/average/hard`; constants (Federolf states) |
| Federolf P. et al. (2010). Preprint (carving simulation with groove memory) | R | **data + gate.** Plate unloading C = 0.15–1.15 GPa/m, read as bulk E/a and kept only as `federolf_plate`. The turn radius is right only with a plastic groove plus sidecut. Its groove formulation was numerically unstable (positioning). | `federolf_plate`; 0003 (b); provenance memory row |
| Theile T., Szabo D., Luthi A., Rhyner H., Schneebeli M. (2009). *Tribol. Lett.* 36:223, doi:10.1007/s11249-009-9476-9 | R | **data.** Hard snow ρ ≈ 500 under UHMWPE, 5 mm sample, 150 kPa cycles: about 20 µm delayed-elastic recovery (Kelvin, τ ≈ 21 ms), 5–10 µm permanent on first load, matrix 0.5 µm. Gives K ≈ 1.3·10¹⁰ Pa/m per area. | `KE_SURFACE`, `KE_INSTANT_RATIO`, `RELOAD_TAU`; 0003 (b); the aged reload (0019); the Kelvin loss still deferred |
| Abele G., Gow A.J. (1975, 1976). CRREL Reports, incl. 76-21 (fast uniaxial compaction of dense snow) | R (1976); C (1975, via Shoop 2001 Table 2) | **data.** Compaction yield envelope σ₁(ρ) and crushed density (λ ≈ 0.33 in ln p). Predicts Federolf's bulb density, 674 vs 690–710 kg/m³. | 0006 P6 (crushed density, L5 rationale) |
| Fukue M. (1977). Mechanical performance of snow under loading. PhD thesis, McGill | R | **data, ctx.** Confined compression, shear, 1.2 mm blade and plate penetration. Supports the plateau reading and the size-effect question. | 0006 P6 |
| Shoop S. (2001). FE modelling of tire–terrain interaction. CRREL TR-01-16 | R | **form, ctx.** Drucker–Prager cap and crushable foam for fresh snow. Source of the Abele & Gow envelope table. | 0006 P6 |
| Wong J.Y. (1990). Bevameter tests in deep snow. DRES CR 72/90 (OCR'd) | R | **data.** 4 and 10 cm plates show no consistent size term. Weakens the Bekker-style size hypothesis. | provenance (column-locality row) |
| Mellor M. (1975). A review of basic snow mechanics. IAHS Publ. 114:251–291 | F | **data.** E(ρ), Fig. 2, not yet digitised. Loss factor tan δ ≈ 0.04–0.15 over 10–10⁴ Hz, Figs 4–5, compiling Chae 1967 and Nakaya 1959. | 0002 elastic-branch damping (planned); 0003 E/B (superseded) |
| Vesić A.B. (1961). Winkler stiffness of a beam on an elastic half-space | C | **form.** k ≈ 0.65·E/(B(1−ν²)). Superseded by Theile for the reload stiffness. | 0003 history |
| Bekker M.G. (terramechanics), p = (k_c/b + k_φ)·zⁿ | C | **form, hypothesis.** A contact-size term. Not adopted; Wong finds no size term. | provenance; 0006 P6 |
| Johnson J.B., Schneebeli M. (1999). Penetration force F = N·f | C (via Mössner 2013) | **ctx.** Bond counting; a lead for mapping microstructure to properties. | 0006 P1, P3 |
| Huang & Lee. Indentation size effect in snow. *J. Glaciol.*, doi:10.3189/2013JoG12J064 | C | **ctx.** Strength falls with indenter size. | 0006 |
| Gaume J. et al. (2018). *Nat. Commun.* 9, doi:10.1038/s41467-018-05181-w; Li X. et al. (2021). *Landslides*, doi:10.1007/s10346-021-01692-8; Bonnetier et al. (EGU 2026) | C | **form, ctx.** Cam-Clay-family elasto-(visco)plastic snow with compaction hardening and bond breakage. A candidate for a future continuum state law. | 0006 |
| Johnson J.B. et al. (1993), gas-gun compaction; Furnish & Boslough (1996), Hugoniot | C | **ctx.** Compaction-front data, mostly above ski pressures. | 0006 |
| Brown R.L. (1980). Pressure waves in snow. *J. Glaciol.* 25(91):99–107 | F | **form.** Jump relations across a plastic wave, Δp = ρ₀C₀Δv: with mass conservation, the crush front's momentum ρ*·v², ρ* = ρ₀ρ₁/(ρ₁ − ρ₀). | 0021 |
| Hanagud S. (1967). Snow as a locking material. *Physics of Snow and Ice* 1(2):807–826 | F (scan, OCR'd) | **form.** Snow compacting to a locking density behind a front; the same jump. | 0021 |
| Floyer J.A., Jamieson J.B. (2010). Rate-effect experiments on round-tipped penetrometer insertion into uniform snow. *J. Glaciol.* 56(198):664–672 | F (abstract, introduction and results read; discussion not) | **ctx.** Hand-driven 12 mm round tip, 100–350 kg/m³, up to 1.2 m/s: after the compaction zone forms, "little or no relationship between the force response and velocity". Reviews Gubler 1975 (rammsonde, sieved snow: hardness down ~10× from 6.8·10⁻³ to 65 cm/s), Fukue 1977 (asymptotic) and Federolf 2005's Fast Snowdeformer (flat in impact velocity, 420–525 kg/m³). | 0021 Open 1 |
| Gubler H. (1975). Rammsonde rate study (as reviewed by Floyer & Jamieson 2010) | C | **ctx.** The one study with strong rate softening; not reproduced since. | 0005 B1, 0021 Open 1 |
| Abele G., Gow A.J. (1975). Compressibility characteristics of undisturbed snow. CRREL RR 336 | C (abstract; DTIC PDF refused) | **data.** No significant effect of deformation rate over 0.027–27 cm/s: quasi-static strength plus a separate inertial term. | 0021 |
| Cuffey K.M., Paterson W.S.B. (2010). *The Physics of Glaciers*, 4th ed. | standard value, not re-read here | **value.** Density of ice, 917 kg/m³: the cap on the envelope's compacted density. | `RHO_ICE`, 0021 |
| Reid S.R., Peng C. (1997). Dynamic uniaxial crushing of wood. *Int. J. Impact Eng.* 19:531 | C | **form.** The crushable-foam shock enhancement σ = σ_y + ρ₀v²/ε_D, the same expression. | 0021 |
| Shenvi M.N., Sandu C., Untaroiu C. (2022). Review of compressed snow mechanics: testing methods. *J. Terramechanics* 100:25–37 | F (accepted manuscript) | **ctx, form.** New snow 70–150 kg/m³; Wong's z = z_w(1 − e^(−p/p_w)); CRREL's shallow-snow model with final densities 500–650 kg/m³ for vehicles. | 0021 |
| Harrison W.L. (1975), Shallow snow model; Richmond P.W., Shoop S.A., Blaisdell G.L. (1995), Cold regions mobility models, CRREL | C (via Shenvi et al. 2022) | **form.** Shallow-snow sinkage z = h(1 − ρ₀/ρ_f). | 0021 (`new_snow`) |

## Sideways resistance: snow and ice cutting
| Source | Access | What we take | Where |
|---|---|---|---|
| **Tada N. (2014).** Measurement of compacted snow cutting forces for analysis and design of a snow ski and a snowboard. *J. Ski Sci.* 11(1):81–86 (Japanese, English figures) | R | **data + gate.** Steel cutter; edge α = 15/45/90°, attack γ = 15/45/90°, 1–5 m/s; compacted dendritic snow, 361 kg/m³, −6 °C. Fig. 9 also has granular snow (Tada & Kobayashi 2005). In the edge frame:<br>• F_c/F_V = tan α + 0.19 ± 0.03 in all cutting cases, independent of attack angle. Not face friction, so it became **crushing friction μ_c = 0.15**.<br>• P_V·tan α is constant across α, which confirms the column identity.<br>• No speed dependence.<br>• Along-edge drag ≈ 0.05·N.<br>• Steep faces at γ = 15° cut 27–39 % lighter (not modelled). | `MU_CRUSH`, `CRUSH_SLOPE` in `ski/contact.rs`; machining gate; 0003 (d) |
| Tada N., Kobayashi T. (2005). Measurement of snow cutting forces for a snow ski. *J. Ski Sci.* 3(1):11–21 | C (data via Tada 2014 Fig. 9 and Komissarov) | **data.** Granular snow, 554 kg/m³, gives the same +0.19 excess. Wanted only for a paper: depth and speed series. | 0003 (d); provenance |
| Tada N., Hirano Y. (2002). In search of the mechanics of a turning alpine ski using snow cutting force measurements. *Sports Eng.* 5(1):15–22 | R | **data.** Snow-cutting regressions with oblique cutting. Revised the column-direction question, which affects only the hardening term. | machining bench item 6; 0006 P6 |
| Tada N., Hirano Y. (1999). Simulation of a turning ski using ice cutting data. *Sports Eng.* 2(1):55–64 | W (not needed yet) | **ctx.** Turning simulation from cutting data. | — |
| Komissarov S.S. (2021a/b). Including *Sports Eng.* 24:4 | F | **gate.** Synthesis of the Tada, Kobayashi, Hirano and Lieu & Mote data: during skidding the reaction is normal to the base, F_c ≈ N·tan Ψ … 1.45·N·tan Ψ. Edge-tune (dull vs sharp) effect on ice. | 0003 gate and acceptance |
| Lieu D.K., Mote C.D. (1984). Ice machining at negative rake | C | **data, ctx.** Ice cutting; edge bite below grain scale. | 0003 gate (via Komissarov); 0006 P3 |
| Brown R.L., Outwater J.O. (1989). Negative-rake snow pushing. ASTM STP 1022:329–336 | C | **ctx.** Lead for the face-failure mechanism. | 0006 P4 |
| Mössner M. et al. (2004) | C | **data.** Sideways onset S·ε, independent of edge angle. | provenance |
| Mössner M. et al. (2014). Carved-turn sledge experiments and simulation | R | **data + system gate.** GS and carver sledge tracks on a 13° slope at 35° edging. Δ at Table 1 mean snow: hypoplastic 0.85 / 0.70 m, elastic 2.32 / 10.47 m; fitted: 0.44 / 0.14 m, 0.60 / 7.5 m; μ(v) fitted to light-barrier times (0.08–0.12). Ski chain of 19 segments, C = EI/0.1 m. Spherical boot-sole joints (pitch free). 1D hypoplastic memory with reload ≈ 10–12×H. Wall shear S·ε per length. S = 0.06–0.15 N/mm². | `sledge_turn`, `bench/src/sledge.rs`; 0007; 0006 P6 item 5; provenance |

## Friction (ski base on snow)
| Source | Access | What we take | Where |
|---|---|---|---|
| Polyethylene-on-snow ranges (general literature) | — | **estimate.** μ_k = 0.04 within 0.02–0.1. Needs a citation tied to temperature and speed. μ_s and z_ref are unsourced. | `MU_KINETIC`, bristle; constants |
| Almqvist A. et al. (2025). Ski–snow friction review | R | **ctx.** Off the critical path; a source for sourcing μ_k later. | provenance (received list) |
| Tada (2014), along-edge drag | R | **data (check).** Steel cutter shows ≈ 0.05·N, consistent with μ_k = 0.04. | 0003 (d) |

## Flowing snow (sluff, spray): decision 0004
| Source | Access | What we take | Where |
|---|---|---|---|
| Stelling G.S., Duinmeijer S.P.A. (2003). *Int. J. Numer. Meth. Fluids* 43 | F | **form.** Staggered conservative shallow-water scheme. | `snow/flow.rs` |
| Platzer K., Bartelt P., Kern M. (2007). *Geophys. Res. Lett.* 34, doi:10.1029/2006GL028670 | F | **data.** Basal S/N 0.22–0.55 (0.45 used), no velocity dependence, cohesion ≈ 500 Pa in wet flows (omitted). | flow basal μ; constants |
| Rognon P., Naaim M., Chevoir F. (EGU 2006). Snow chute, Col du Lac Blanc | W (full paper to locate) | **data, pending.** Chute regimes; decides the rheology beyond constant μ. | 0004 |
| Naaim M. et al. Dense avalanche friction coefficients. *J. Glaciol.* | C | **ctx.** Static μ rises with temperature and density. | 0004 |
| Mangeney A., Heinrich P., Roche R. (2000). *Pure Appl. Geophys.* 157 | F | **gate.** Analytical dam-break solution. | `tests/flow.rs` |
| GDR MiDi (2004), *Eur. Phys. J. E* 14; Jop P., Forterre Y., Pouliquen O. (2006), *Nature* 441 | F | **form, candidate.** μ(I) rheology. | 0004 |
| De Biagi V. (2013). Opening angle of loose snow avalanches | C | **ctx.** Theory only; a measured value is needed. | 0004 |

## Soft snow and powder: decision 0005
| Source | Access | What we take | Where |
|---|---|---|---|
| Wu Q., Andreopoulos Y., Weinbaum S. (2004). *Phys. Rev. Lett.* 93; Wu Q., Andreopoulos Y., Xanthos S. (2005). *J. Fluid Mech.* | C | **ctx.** Pore-air load support in fresh powder; dynamic compression at 10–30 m/s. | 0005 B3 |

## Skier biomechanics
| Source | Access | What we take | Where |
|---|---|---|---|
| Heinrich D., van den Bogert A.J., Nachbauer W. (2022). Estimation of joint moments during turning maneuvers in alpine skiing using a three dimensional musculoskeletal skier model and a forward dynamics optimization framework. *Front. Bioeng. Biotechnol.* 10:894568, doi:10.3389/fbioe.2022.894568 | R | **gate (bound), ctx.** One skier at ~14 m/s, minimum radius ~16 m, Mössner-type ski–snow contact. Peak internal rotation moments: hip −0.17…+0.06 (outside leg) and −0.02…+0.23 N·m/kg (inside); knee −0.08…+0.22 (outside, alternating) and 0.05–0.28 N·m/kg (inside). A leg routinely supplies 10–20 N·m of rotation in a turn, the scale against which a carve's yaw-torque demand is judged. Lumbar, hip, knee and ankle peaks for a future skier model. | 0010 (low-angle carving); provenance |
| Samozino P., Rejc E., Di Prampero P.E., Belli A., Morin J.-B. (2012). Optimal force–velocity profile in ballistic movements — Altius: citius or fortius? *Med. Sci. Sports Exerc.* 44(2):313–322 | C | **ctx.** Linear force–velocity profiles of jumping, F₀ ≈ 30 N/kg and v₀ ≈ 3 m/s in order of magnitude (from memory, not re-read here). The scale of the legs' push and its fall with extension speed; game feel, not a gate. | 0017; constants.md (Skier) |
| Supej M., Sætran L., Oggiano L., Ettema G., Šarabon N., Nemec B., Holmberg H.-C. (2013). Aerodynamic drag is not the major determinant of performance during giant slalom skiing at the elite level. *Scand. J. Med. Sci. Sports* 23(1):e38–e47 (online 2012; PubMed 23121340) | C (the abstract, through a search summary) | **form.** Nine elite skiers in a wind tunnel in several postures and winds: each skier's C_dA is linear in shoulder height (r > 0.94, P < 0.001). The coefficients per skier are in the full text, not read. As the title says, drag is not what decides elite GS. | `AirDrag` in `skier.rs`; 0023 |
| Meyer F., Le Pelley D., Borrani F. (2012). Aerodynamic drag modeling of alpine skiers performing giant slalom turns. *Med. Sci. Sports Exerc.* 44(6):1109–1115, doi:10.1249/MSS.0b013e3182443315 | C (the abstract, through a search summary) | **ctx.** 15 recreational skiers, nine skiing postures, in a wind tunnel. Generalized posture models of C_dA estimate drag within 11–14 %, individualized ones within 4.5–5.3 %. In the field, a dynamic technique lost 10 % more energy to drag than a compact one. The model keeps that: posture is what moves drag. | 0023 |
| Hildebrandt C., Müller L., Heisse C., Raschner C. (2017). Trunk strength characteristics of elite alpine skiers. *J. Hum. Kinet.* 57:51–59, doi:10.1515/hukin-2017-0046 | R | **ctx.** Concentric trunk flexion/extension peak torque at 150°/s: male racers 2.44 / 4.53 N·m/kg, female 2.05 / 3.55 N·m/kg. | future skier model |

## Obstacles (rocks, trees): decision 0027
| Source | Access | What we take | Where |
|---|---|---|---|
| Serbiatrib 2013, pp. 87–91: friction of UHMWPE on steel (scidar.kg.ac.rs/bitstream/123456789/17094/1/Serbiatrib13%20087-091.pdf) | F | **data (neighbouring pair).** UHMWPE on dry steel μ ≈ 0.10. The floor under the base-on-rock estimate. | constants (Obstacles) |
| arXiv 2512.01765: rock friction (granite on granite ≈ 0.95, corundum on granite ≈ 0.7) | F | **data (neighbouring pair).** The ceiling over the steel-on-rock estimate. | constants (Obstacles) |
| RoyMech friction tables (roymech.org/Useful_Tables/Tribology/co_of_frict.html); hypertextbook, steel on steel (hypertextbook.com/facts/2005/steel.shtml) | F | **ctx.** Dry steel on steel 0.4–0.6 | constants (Obstacles) |
| Kroell C.K., Schneider D.C., Nahum A.M. (1971, 1974). Impact tolerance and response of the human thorax (I: Stapp 710851; II: SAE 741187) | C (setup through the VIVA+ validation pages: 23 kg, 152 mm hub, 4.3 and 6.7 m/s) | **ctx, check.** The order-of-magnitude check on the body's stiffness per sphere. The corridors were not retrieved as numbers. | constants (Obstacles); 0027 |
| Lebarbé M., Petit P. (2012). New biofidelity corridors for thorax frontal impacts. IRCOBI, 856–870 | W | **wanted.** The corridors in numbers, to set the body law | 0027 |
| Lobdell T.E. et al. (1973). Impact response of the human thorax. In *Human Impact Response*, Springer, doi:10.1007/978-1-4757-1502-6_11 | W | **form, wanted.** A lumped thorax model, the form to use if the body is split into parts | 0027 |
| Hunt K.H., Crossley F.R.E. (1975). Coefficient of restitution interpreted as damping in vibroimpact. *J. Appl. Mech.* 42(2):440–445 | C | **form.** Damping proportional to penetration times its rate, (1 + 1.5·α·ẋ): continuous at first touch, restitution ≈ 1 − α·v | provenance (Obstacles); `obstacle.rs` |
| Patton D.A. et al. (2020). Review of ski and snowboard injury mechanisms, *MLTJ* (nih.brage.unit.no) | W | **lead.** Collision speeds and outcomes for trees | 0027 |

## Ski friction by snow type: decision 0028 (two layers)
| Source | Access | What we take | Where |
|---|---|---|---|
| Wolfsperger F., Meyer F., Gilgien M. (2021). The snow-friction of freestyle skis and snowboards predicted from snow physical quantities. *Front. Mech. Eng.* 7:728722, doi:10.3389/fmech.2021.728722 (open access) | F | **data.** Table 5, 214 runs on groomed tracks at Davos, two winters: skis on new dry snow 0.060 ± 0.008 (−1…0 °C) and 0.079 ± 0.007 (falling snow, −7 °C); groomed winter snow 0.042–0.059; dry spring snow 0.026–0.037; wet snow to 0.138. A multivariate model (R²adj 0.77) explains the spread mostly by specific surface area and liquid water content. The abstract's range, 0.023–0.139, is the behaviour catalogue's D.2. | constants (Snow cover); 0028 |

## Park features (rails, boxes): decision 0029
| Source | Access | What we take | Where |
|---|---|---|---|
| Interstate Advanced Materials, UHMW spec sheet (interstateam.com/materialspecs/uhmw-specs-rev4.pdf) | F | **data (manufacturer).** UHMW on steel: dynamic 0.10–0.20, static 0.15–0.20 | constants (Obstacles) |
| Röchling, Polystone M Slide (roechling.com, PE-UHMW 1000 pages) | F | **data (manufacturer).** Dynamic 0.07–0.10 on steel | constants (Obstacles) |
| Mitsubishi Chemical Advanced Materials, TIVAR DrySlide data sheet (via polymershapes.com) | F | **data (manufacturer).** Dynamic 0.080 | constants (Obstacles) |
| Artek, Duravar UHMW-PE technical guideline (via polymershapes.com; a copy on scribd.com) | F | **data (manufacturer).** UHMW on UHMW 0.20–0.30: the base on a box's top sheet | constants (Obstacles) |
| Curbell Plastics, Friction and Wear white paper (curbellplastics.com) | F | **ctx.** Self-mated plastics run high | constants (Obstacles) |
| Park-building FAQs: paskiandride.com, newschoolers.com, kitesurfingmag.com | F | **ctx (anecdotal).** Box tops of UHMW or HDPE, steel pipe coping, rails of about 2" pipe: the shapes only | 0029 |

## Expected behaviour (specification)
| Source | Access | What we take | Where |
|---|---|---|---|
| *Ski–snow interaction: a systematic catalogue of expected ski behavior* (user-supplied, 2026-12-10, 44 pp.) | R | **gate + data.** 265 entries of what a ski does: single ski, slope and low speed, pairs, turn phases, speed thresholds, snow surfaces, terrain, air, failures. Mechanisms M1–M19, behaviour classes B1–B27. Appendix D: the relations (glide, glide-out, R ≈ R_sc cos θ, carving speed, lift-off v² = g·r·cos α) and field values (μ 0.023–0.139, peak ground reaction up to 2.89 body weights, CdA 0.23–0.66 m²). | `docs/behaviour.md`; perfsuite `Check`; 0016 |
| *Big-mountain terrain and snow: types, sliders and how they change* (user-supplied, 2026-12-10, 30 pp.) | R | **data + ctx.** Ten snow sliders S1–S10. 35 snow types as slider profiles (S7: sinkage under nominal load, used for the presets). 38 terrain features, pitch bands, 15 processes as slider rules, aspect, daily and weather cycles. Appendix A: from slider to the catalogue's mechanisms, with shapes to tune (μ, grip against hardness, sinkage, deflection). Cites Fierz et al. 2009 (snow classification) and Pomeroy & Gray (drift). | `docs/behaviour.md` (presets, sliders); a spatial snow state later (HANDOFF open 3) |

## Numerical methods
| Source | Access | What we take | Where |
|---|---|---|---|
| Federolf P., Lüthi A., Fauve M., Rhyner H., Ammann W., Dual J. (2004). Determination of turning parameters in carved skiing and application to a numerical ski-binding model. ISBS 2004, Ottawa, 301–304 (ISBS archive, ojs.ub.uni-konstanz.de/cpa) | F | **data + ctx.** Neuss ski hall, a racer on Stöckli skis with Kistler toe and heel plates: outer-ski edge angle 60–74°, inner about 15° lower; outer-ski normal force to about 2500 N (Fig. 2). Snow law there: loading A·d + B, A = 6.5 kPa/mm (< 40° edge), 0.5 kPa/mm (> 40°), B = 65 kPa; unloading C = 15 MPa/mm (page image checked). FE radius agrees with the outer ski's trace (figure only). | 0026; constants (`KE_SURFACE`) |
| Scott N., Yoneyama T., Kagawa H., Osada K. (2007). Measurement of ski snow-pressure profiles. *Sports Eng.* 10:145–156 | C (abstract via a search index) | **data (wanted).** Sensors near the running edge of a carving ski: mean about 50 kPa, spikes to 300 kPa; the outer ski's contact wider toward the rear. No snow state in the abstract. | 0026 Open 3 |
| Salomon, "What are camber and rocker in a ski" (manufacturer explainer, salomon.com) | F (unvetted) | **ctx.** Typical camber underfoot 3–5 mm. Not a measurement. | 0026, constants (camber) |
| Waldron S. (1998). The error in linear interpolation at the vertices of a simplex. *SIAM J. Numer. Anal.* 35(3):1191–1200 | C | **form.** Linear interpolation error ≤ κR²/2 for second derivatives bounded by κ, R the smallest enclosing ball's radius. The one-sided form used is proved in provenance (Taylor at the point, weights summing the gradient term away). | wetted region on curved terrain (0014) |

## Real-time terramechanics and positioning (for a paper)
| Source | Access | What we take | Where |
|---|---|---|---|
| Barthelmes 2018, TerRA | R | **ctx.** Real-time terramechanics with plastic-sinkage hysteresis but no spatial memory. Our memory raster does what it says it cannot. | provenance |
| Kern et al. 2026, arXiv 2601.04547 | R | **ctx.** Regression-based real-time lunar terramechanics. | provenance |
| Reid R.C., Haugen P., Gilgien M., Kipp R.W., Smith G.A. (2020). Alpine ski motion characteristics in slalom. *Front. Sports Act. Living* 2:25, doi 10.3389/fspor.2020.00025 | F (Methods to Conclusions read 2026-12-16; Figure 6 via the text; Equation 1 not in the fetched text) | **gate (band shape).** Six Norwegian national-team skiers, hard compact snow, 19° slope, gates 10 / 13 m, 12 turns each; 50 Hz DLT cameras; a 15-segment model of a 14 m sidecut ski; carving where the attack angle is < 5°. Measured radius against Howe's: RMSE 2.5 / 6.4 m above 45° edge angle, 42.0 / 71.5 m below, 27.2 / 44.5 m overall. Max edge angle 65.7 ± 1.7° / 70.2 ± 1.3° (abstract: 71.0 ± 1.9°), min radius 3.96 ± 0.23 / 4.94 ± 0.59 m, max attack angle 15.1 / 12.1°. The introduction cites Federolf (FE) agreeing below 40° and underestimating above, and Yoneyama et al. at ~2× the edge-defined radius. | 0008 (Howe gate), 0026 |
| Muscolo & Binosi 2026. *Front. Sports Act. Living* 8:1887357 | R | **ctx.** Skier-safety review naming Mössner's hypoplastic contact and Federolf's groove as the state of the art. | provenance |
| Shoop S. (1993). Methods survey (CRREL) | R | **ctx.** | provenance |

## Wanted
1. *(nice to have)* Fast (≥ 1 mm/s) indentation of one dense snow at two or more contact widths, to separate the contact-size term from hardening (0006 P6).
2. *(for the rate-dependent reload, deferred)* Theile-type reload data on a second snow state.
3. *(for the γ effect)* Snow cutting at attack angles below 15°, to test the oblique chip-flow reduction Tada shows for steep faces. Check Tada & Hirano 2002 first; it may already have this.
4. *(flow)* Rognon et al. chute paper (full text).
5. *(ice grip, 0016)* Sideways resistance of a steel edge scraping ice (force per vertical load against edge angle). On ice the model brakes a skid almost as on hardpack.

## Full texts: where they are (2026-12-09)
The repository is **public**, so no paper is committed here. What each paper gave us (values, tables, laws) is written into the tables above, `constants.md` and the decisions, so most work never needs the PDF again. When one is needed, a new session will not have it: the files below were uploaded into one Claude Code session (2026-12-07/08) or fetched there, and lived only in that container. Re-upload them, or fetch them where marked.

| Source | How it came in (file name as uploaded) |
|---|---|
| Mössner et al. 2013, *J. Glaciol.* 59(218) | fetched (open access, doi:10.3189/2013JoG13J031) |
| Federolf 2005, Diss. ETH 16065 | uploaded: `Simulation_of_a_Carving_Snow_Ski.pdf` (143 pp.) |
| Federolf et al. 2006, *Cold Reg. Sci. Technol.* 46:69 | uploaded as phone photos of the pages (about 30 images, 2026-12-07) |
| Federolf et al. 2010, *Sports Eng.* 12:123 (accepted preprint) | uploaded: `Finite_element_simulation_of_the_ski_sno.pdf` |
| Theile et al. 2009, *Tribol. Lett.* 36:223 | uploaded: `s11249-009-9476-9.pdf` |
| Abele & Gow, compressibility of compacted snow (CRREL) | uploaded: `p266001coll1_6184.pdf` (57 pp.) |
| Fukue 1977, PhD thesis, McGill | uploaded: `NK35715.pdf` (284 pp., National Library of Canada scan) |
| The behaviour catalogue and the terrain and snow document (user-supplied) | uploaded 2026-12-10: `Ski_snow_interaction_a_systematic_catalogue_of_expected_ski_behavior.pdf`, `Big-mountain_terrain_and_snow_types__sliders_and_how_they_change.pdf`; ask the user |
| Shoop 2001, CRREL TR-01-16 | uploaded: `finite-element-modeling-of-tire-terrain-interaction-….pdf` |
| Shoop 1993, CRREL Report 93-6 | uploaded: `content.pdf` |
| Wong 1990, bevameter tests in deep snow | uploaded: `DR52-4-7-1990-eng.pdf` (scan without a text layer; OCR'd in session) |
| Tada 2014, *J. Ski Sci.* 11(1) | uploaded: `en.pdf` (6 pp.) |
| Heinrich et al. 2022, *Front. Bioeng. Biotechnol.* 10:894568 | uploaded: `pdf.pdf` (12 pp.) |
| Hildebrandt et al. 2017, *J. Hum. Kinet.* 57 | uploaded: `hukin-57-051.pdf` |
| Muscolo & Binosi 2026, *Front. Sports Act. Living* 8:1887357 | uploaded: `pdf.pdf` (17 pp.) |
| Almqvist et al. 2025, *Sport Sci. Health* 21:3229 | uploaded: `s11332-025-01533-4.pdf` |
| Barthelmes 2018, TerRA | uploaded: `barthelmes2018terra.pdf` |
| Kern et al. 2026, arXiv 2601.04547 | uploaded: `2601.04547.pdf` (open on arXiv) |
| Reid et al. 2020, *Front. Sports Act. Living* 2:25 | fetched (open access) |
| Federolf et al. 2004, ISBS Ottawa | fetched (open access, ISBS archive) |
| *J. Glaciol.* 10(60), 1971, "The relationship between density and strength in snow" | fetched |
| Tada & Hirano 2002, Mössner et al. 2014 | read in session (marked R above); not among the saved files |

To keep them with the project without publishing them, the options are a **private** companion repository (Claude can create one and attach it to a session when asked), or making this repository private.
