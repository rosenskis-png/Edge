# 0011 — Crust as a plate on the snow below

**Status:** plate and crust lab implemented 2026-12-08 (`core/src/snow/crust.rs`, `bench/examples/crustlab.rs`). A ski lying on the crust, solved with it, passes the gate on the bench (2026-12-09, Evidence). Not yet coupled to the moving ski contact (Open 1). It is the lateral coupling of stiff layers that 0006 (law 5) and 0005 (B5) call for, and the Milestone 1 crust gate.

## Problem
A column only feels its own depth (0002, 0010), and on pistes that locality is measured (Mössner 2013: H_V·V across 0–60° of edge angle). A crust is different: a thin stiff layer over softer snow carries load sideways by bending, so a ski on it sinks less than the snow below would let it, until the crust cracks. Columns can't do this, because no column knows its neighbour bends. "Breakable" and "supportive" crust then have to come from the crust's state and the load, with no crust type.

## Design
- **The crust is a Kirchhoff plate.** It has thickness t, modulus E, Poisson's ratio ν and tensile strength σ_t, and rests on the column law of the snow below (with its plastic memory, 0002 / 0009).
- **The plate grid.**
  - Deflection w lives on its own square grid, spacing h ≈ ℓ/6, where ℓ = (D/k)^¼ is the crust's characteristic length on a foundation of stiffness k, and D = E·t³/(12(1−ν²)).
  - That grid is far coarser than the columns: ℓ is 15–75 mm for the crusts below.
- **Energy.**
  - Bending, per interior node: ½·D·h²·[(1−ν)(κ_xx² + κ_yy²) + ν(κ_xx + κ_yy)²].
  - Twist, per cell: D(1−ν)·h²·κ_xy².
  - Only rigid motions cost nothing, so a piece that lifts off the snow stays determinate.
  - The simpler ½·D·(∇²w)² also gives D∇⁴w, but its harmonic modes (w = x² − y²) are free and Newton stalled on them.
- **The snow below.**
  - It pushes back with the column law: pressure from zero up to the plastic sinkage, then elastic reload, then virgin.
  - It never pulls. The crust lifts off where the plate rises.
- **An indenter.** It presses where its depth exceeds w, with the crust's own through-thickness stiffness E/t.
- **Solve.** Newton with backtracking on the total energy. The energy is convex, so it converges, in 2–10 iterations.
- **Quasi-static.**
  - Crust ≈ 5 kg/m² on 10⁶–10⁷ Pa/m rings at 70–220 Hz.
  - At 20 m/s a ski crosses ℓ in 1–4 ms. So the crust's inertia may matter for fast skiing on crust (Open).
- **Fracture.**
  - The bending stress is 6·|M_max|/t², with M_max the principal moment.
  - A node whose stress passes σ_t cracks. Every bending term that touches a cracked node drops, so the crack goes through and the two sides separate.
  - The load step is re-solved until no new node cracks.
  - A hinge, which keeps the shear, let the broken strip drag the intact crust down with it: up to 37 % extra load after breaking.
- **A cracked piece resting on snow it has already compacted** is indeterminate in a quasi-static solve. Each solve ties every node to where it started at 10⁻⁹ × E/t: 5 Pa/m against foundations of 10⁵–10⁷ Pa/m, below the checks' resolution.

## Sources and ranges
| Quantity | Value | Source |
|---|---|---|
| Tensile strength of snow | envelope log σ_m = −4.3 + 3·log ρ (σ_m in 10² N/m², ρ in kg/m³): 135 kPa at 300, 320 kPa at 400 kg/m³; young snow ≲ 400 kg/m³, −1 to −15 °C, centrifugal tests | Sommerfeld 1971, J. Glaciol. 10(60), doi:10.3189/S002214300002205X (full text read) |
| Tensile strength scatter | up to a factor 10 at one density; faceted snow ≈ half as strong as rounded | Jamieson & Johnston 1990, J. Glaciol. 36(122) (abstract) |
| E of snow | 20–70 MPa at 210–360 kg/m³ (dynamic) | Sigrist 2006, ETH thesis (as cited by Reuter et al. 2019; not read) |
| Snow-ice, flexural | 123 ± 37 kPa, E 0.4 ± 0.1 GPa (sea-ice snow-ice, beams) | Prydz Bay, The Cryosphere 16:1941 (2022) (search summary) |
| Lake snow-ice, flexural | 2.4 MPa, E 4.2 GPa | CRREL 1964 (search summary) |
| Melt-freeze crust density | 630–950 kg/m³ (Arctic crust pieces); ice layers 909 ± 28 | Marsh 1984, as cited in The Cryosphere 2016 (search summary) |
| Crust thickness | **unsourced**; it is a state variable that snowpack processes will set | — |

Crust strength and stiffness are poorly sourced. No ski- or crust-specific beam tests were found. The lab therefore spans the ranges, and the gate tests that the behaviour (holds, then cracks, then loses its support) comes out across them, not one number.

## Evidence (crust lab, 2026-12-08)
**Elastic checks** on a two-way linear bed (k = 10⁶ Pa/m, t = 10 mm, E = 50 MPa, ℓ = 45.6 mm):

| h | Strip 70 mm, 5 kPa: w(0) | M(0) | Point load 100 N: w(0) |
|---|---|---|---|
| ℓ/4 | 2.5113 mm | 3.1140 N·m/m | 6.156 mm |
| ℓ/6 | 2.5136 | 3.1321 | 6.080 |
| ℓ/10 | 2.5107 | 3.1266 | 6.034 |
| closed form | 2.5097 (Hetényi) | 3.1256 (Hetényi) | 6.000 (Hertz, P/(8√(kD))) |

- On snow, which can't pull, the plate lifts off past the load: about 9 % more deflection under the strip.

**Break or hold:** a rigid strip 70 mm wide (a ski's width), uniform along its length, pressed into a crust over soft piste (Federolf soft: 10⁷ Pa/m hardening). The table gives the most line load the crust carries before its first crack, at h = ℓ/6, ℓ/10 and ℓ/16:

| Crust (t, E, σ_t) | ℓ | Holds up to (N/m) | Depth there | Cracks at |
|---|---|---|---|---|
| 5 mm, 50 MPa, 200 kPa | 15 mm | 498 / 509 / 525 | 0.50 mm | ±33–34 mm (the strip's edges) |
| 10 mm, 50 MPa, 200 kPa | 26 mm | 889 / 894 / 914 | 0.73 mm | ±32–34 mm |
| 20 mm, 50 MPa, 200 kPa | 43 mm | 1696 / 1898 / 1841 | 1.2 mm | ±29–35 mm |
| 30 mm, 50 MPa, 200 kPa | 59 mm | 2458 / 2434 / 2573 | 1.4 mm | ±23–29 mm |
| 10 mm, 400 MPa, 120 kPa | 43 mm | 254 / 281 / 273 | 0.17 mm | ±29–35 mm |
| 20 mm, 400 MPa, 120 kPa | 73 mm | 436 / 472 / 492 | 0.21 mm | several lines, ±12–32 mm |

- **The threshold sits in a skier's range.** A 700 N skier on one ski with 1.2 m in contact is ≈ 580 N/m static, and 2–3× that in a turn. Thin or stiff, weak crusts break under that; thick ones hold. Nothing in the model names either case.
- **Below the threshold the crust holds and spreads the load.** The 10 mm crust carries 889 N/m at 0.73 mm; the bare snow would sink 1.27 mm under it.
- **Past it, the crust cracks along the strip's edges and its support goes.** The load then follows the bare snow under the strip within ±10 % (for example 3048 against 2940 N/m at 4.2 mm).
- **Resolution.** The crack load moves 3–12 % between h = ℓ/6 and ℓ/16. The spread comes from the rigid strip's square edges falling on or between nodes. A ski's base has rounded edges and is not a rigid punch.

**Ski on crust** (2026-12-09, `crustlab ski`): Mössner's GS ski (1.97 m, EI 742 N·m² at the boot, its width and camber from the profile) lies flat on the crust over Federolf soft. It is a beam along the plate, one node per plate row, solved with the plate in one Newton system. The base presses the crust nodes under its width through the same contact penalty as the indenter (E/t), and only while closing. A load on the boot sole (±150 mm, uniform) ramps in 50 N steps; the first crack is bisected; then the crack loop runs at that load. h = min(ℓ/4, a sixth of the waist).

| Crust (t, E, σ_t) | ℓ | Holds up to | Sinkage at the boot there | After breaking, same load | No crust, same load | Cracked span along the ski |
|---|---|---|---|---|---|---|
| 5 mm, 50 MPa, 200 kPa | 15 mm | 324 N | 0.35 mm | 0.5 mm | 0.5 mm | 0.60 m |
| 10 mm, 50 MPa, 200 kPa | 26 mm | 564 N (567 at h = ℓ/6) | 0.70 | 1.1 | 1.1 | 0.70 |
| 20 mm, 50 MPa, 200 kPa | 43 mm | 1013 N | 1.20 | 2.2 | 2.2 | 0.68 |
| 10 mm, 400 MPa, 120 kPa | 43 mm | 72 N | camber still open (base 1.25 mm above) | — | — | 0.19 |
| 20 mm, 400 MPa, 120 kPa | 73 mm | 328 N | 0.17 | 0.5 | 0.5 | 1.10 |

Sinkage is the base below the untouched surface at the boot. The camber (6.8 mm there) closes first.

- **The gate passes on the bench:** the crust holds under less and breaks under load. Below its crack load it carries the ski at 35–65 % of the bare snow's sinkage. At the crack load, cracks run along the ski over 0.2–1.1 m and the sinkage jumps to the bare snow's.
- **The crack loads span a skier's range.** A standing skier puts 300–450 N on each ski, and 1–3 kN in a turn. The thin and the stiff-weak crusts break under a standing skier. The 20 mm soft crust holds a standing skier and breaks in a turn.
- **The stiff-weak crust breaks before the camber closes.** At 72 N, the ski bears on its contact points, and the crust cracks under them.
- **Over a piste, breaking costs little.** The drop after breaking is 0.2–1.0 mm, because Federolf soft (10⁷ Pa/m) is firm snow. The breakable crust skiers fear is crust over powder, where the drop is centimetres (Open 2).
- **The beam coupling** is checked by equilibrium: the crust carries the applied load to 10⁻⁶, and the beam bends symmetrically (`beam_load_balances_contact`).
- **Cost:** 1–3 min per crust on one core (3·10⁴ plate nodes at the 5 mm crust). It is a lab bench, not the game's solve.

## Open
1. **Coupling to the moving ski contact.** The bench solves a flat ski with the plate in one system. In the game the ski moves, edges and slides. The plate's deflection lowers the tops of the crust's columns. The columns' pressures load the plate. In the implicit step the plate's deflection enters the ski's Jacobian through a Schur complement: the plate solve once per Newton iteration, then one back-substitution per ski degree of freedom near the crust. Cost is not yet measured.
2. **The softness below.** Federolf's soft piste (10⁷ Pa/m) is the softest sourced law. Breakable crust over powder needs a sourced deep-snow law (0005). Over powder, ℓ grows to 0.1–0.2 m and the drop after breaking is far deeper.
3. **Punching shear** as a second failure mode (shear through the thickness at the load's edge). With t ≪ ℓ, bending governs in the cases above; check it once crust shear strength is sourced.
4. **Crust inertia at speed** (Design), and whether fast skiing holds on crust that breaks under a slow skier.
5. **Crust data:** strength, modulus and thickness ranges for wind, sun and melt-freeze crusts. The lab's crusts span plausible ranges, not measured crusts.
