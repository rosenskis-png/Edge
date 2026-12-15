# 0022: Theile's series element per column, with the memory in series

**Status:** law built and checked, and in the contact's form, 2026-12-15 (`snow::kelvin`, `kelvinlab`, `ColumnEval::kel_pressure_at`); **not wired into the passes yet.** It is HANDOFF Open 2's next snow step, and what 0020 said would be right. It would replace 0019's age rule.
- **What it adds.** It adds the loss the snow's reload has and the age rule lacks: tan δ 2.3 at 25 Hz (1.6 as integrated at a 2 ms step). It also adds a crush that is stiffer under fast loading, by up to p/K₂ in sinkage, and the creep after it.
- **What it keeps.** It keeps the memory's meaning. Yield is indexed by plastic sinkage, so a crush to p leaves δ_p = δ_v(p) − p/k_e at any rate. The column then yields at p, as it does now.
- **Where it moves results.** On the Mössner presets, fast crushing sinks up to 9.7 % less at a given stress, and a held load creeps back by as much. That size is H_V/K₂, set by the unsourced k_e = 10·H_V. On Federolf's plateau presets it moves results by 1.4 % or less (3.7 % on hard at 0.5 MPa), and new snow is unaffected.

## The element
Theile et al. (2009) fit hard snow's reload as an instantaneous spring K₁ in series with a Kelvin element, K₂ ∥ c, with τ = c/K₂ ≈ 21 ms. In 0019's ratio form, K₁ = r·k_e and K₂ = k_e·r/(r − 1), with r = 30. A column's sinkage is δ = δ_p + p/K₁ + x: the plastic memory, the instantaneous spring, and the Kelvin strain x, which creeps toward p/K₂. Held long, the elastic part is p/k_e.

**Yield is indexed by plastic sinkage.** The virgin curve p_v(δ) is quasi-static, so its elastic part is relaxed. A column at plastic sinkage δ_pl is at the stress p_y where δ_v(p_y) − p_y/k_e = δ_pl. That is the column law's crossing: p_y(δ_p) = p_v(δ*(δ_p)), which is σ* in [`ColumnLaw::crossing_state`] (0021).

**One step, exactly.** The stress is held at its end value over a step h, so the Kelvin strain moves as x₁ = x₀·E + p·(1 − E)/K₂, with E = e^(−h/τ).
- **Reload (memory fixed).** p = k_eff·(δ − δ_p − E·x₀), with 1/k_eff = 1/K₁ + (1 − E)/K₂. The slope runs from K₁ for h ≪ τ to k_e for h ≫ τ; it is 8.2·k_e at 2 ms, the age rule's value at one step's age. Contact starts at δ_p + E·x₀, where the free surface stands after the step's recovery.
- **Crush (p ≥ p_y).** δ = δ_v(p) − E·(p/K₂ − x₀). This is the virgin curve moved up by the delayed strain that has not yet developed. It meets the reload line at p_y exactly, because 1/k_e − E/K₂ = 1/k_eff.
- **After a crush to p**, δ_p = δ − p/K₁ − x₁ = δ_v(p) − p/k_e. The plastic sinkage does not depend on the rate, so the column then yields at p (shakedown, which 0019's pivot imposed).
- **At E = 0**, every branch is the age-free law of 0010.
- It is one state per column, x, beside δ_p, with x decaying as e^(−age/τ) while the column is free. In place of the stamp's age, it carries the stress history: a column reloaded and released does not look freshly crushed.

**Checks** (unit tests in `snow::kelvin`):
- With r = 1, or with h ≫ τ, it is the age-free law to 1e-9, memory included, on groomed, Federolf average and soft, and new snow.
- The branches are continuous at p_y, and the slopes match finite differences.
- Every crush leaves a column that yields at its stress (1e-7). The state holds the stress the law gave.
- Cycled on its reload line, its loss tangent is the series element's, 1/K* = 1/K₁ + 1/(K₂ + iωc), within 0.2 % at 5, 25 and 100 Hz (8000 steps a cycle).

## Measured on one column (`kelvinlab`)
**Rate.** A fresh column pushed down at v. The depth at which the stress reaches p, against the quasi-static depth:

| Snow, p | 1 mm/s | 1 cm/s | 4 cm/s | 10 cm/s | 1 m/s | 5 m/s |
|---|---|---|---|---|---|---|
| Groomed (H_V 1), 1 MPa | −0.2 % | −2.0 % | −5.8 % | −7.8 % | −9.5 % | −9.6 % |
| Stuben (H_V 0.67), 1 MPa | −0.1 % | −1.3 % | −4.6 % | −7.0 % | −9.4 % | −9.6 % |
| Soft piste (H_V 0.2), 0.5 MPa | −0.1 % | −0.8 % | −3.1 % | −5.8 % | −9.2 % | −9.6 % |
| Hard piste (H_V 10), 3 MPa | −0.7 % | −5.2 % | −8.2 % | −9.1 % | −9.6 % | −9.7 % |
| Federolf average, 1 MPa | 0.0 % | 0.0 % | 0.0 % | −0.1 % | −0.4 % | −0.6 % |
| Federolf hard, 0.5 MPa | 0.0 % | −0.1 % | −1.0 % | −2.2 % | −3.6 % | −3.7 % |
| New snow 10 cm, 30 kPa | 0.0 % | 0.0 % | 0.0 % | 0.0 % | −0.1 % | −0.1 % |

- **The limit is H/K₂** on a linear (Mössner) snow: 1/10.3 with k_e = 10·H_V, which is **unsourced** (`KE_FACTOR`). On Federolf's snows the sinkage is mostly the plateau's, so p/K₂ is a small part of it.
- **Rates in the contact.** Mid-ski columns on a 35° carve deepen about 4 cm/s (0020). A skid's crush front loads columns in well under a millisecond, so it sees the full shift.

**Loss tangent.** A column cycled on its reload line:

| f | 2 Hz | 5 | 12.5 | 25 | 50 | 100 |
|---|---|---|---|---|---|---|
| Element | 0.26 | 0.63 | 1.46 | 2.34 | 2.60 | 1.88 |
| At h = 0.25 ms | 0.25 | 0.62 | 1.43 | 2.22 | 2.35 | 1.62 |
| At h = 2 ms | 0.24 | 0.59 | 1.25 | 1.63 | 1.34 | 0.72 |

The step's exact-for-held-stress integration under-reads the loss as the step nears the period, by 30 % at 20 steps a cycle. The age rule has none at any frequency. |K*| at 25 Hz is 3.4·k_e.

**Creep after a fast load.** Loaded to p at 1 m/s and then held at p, a column creeps on toward p/K₂: 20 / 60 / 94 µm after 5 / 21 / 100 ms on groomed at 1 MPa, against a sinkage of 0.905 mm. Loaded at 1 cm/s, it creeps 20 µm, because the strain developed while it loaded.

## In the contact's form (2026-12-15)
`Snowpack::column_eval_kelvin(ε, h)` gives the contact's law under the element (`ColumnEval::kel_pressure_at`, `kel_commit`). Its corners are rounded over ±ε, as 0010 rounds the age rule's. Sharp, it equals `snow::kelvin` to 1e-9 on four snows, two steps, memories 0–20 mm and two Kelvin strains. Rounded, it stays within k_eff·ε/4 of the sharp law, with its slope by differences.
- The yield corner needs no solve beyond the crossing the recording already caches (0021): p_y = σ_b + σ*.
- The crush branch is closed form on a linear law, and on a nonlinear law one monotone Newton from σ* (`ColumnLaw::pressure_shifted`).
- The law uses the step-start strain x₀ only as E·x₀, the strain decayed to the step's end as if free. So the storage can keep x and its stamp, and the eval reads x·e^(−age/τ) from a table, as the age rule reads its ratios.

## What the contact needs (not built)
- **A Kelvin strain per column** beside δ_p, with the stamp of its last write: x decays as e^(−age/τ) while the column is free. Every column in contact writes its state at the commit, not only the crushed ones, because a reload moves x too. 0020's depth record showed that a stamp plus an f32 per column is cheap and keeps the threads identity.
- **The merge rule** for two faces that press one column in a step: the state of the deeper sinkage. This needs checking against how raises are applied (in order, or concurrently with an order-independent max).
- **The passes.** The crossing becomes δ* = δ_p + E·x₀ + p_y/k_eff, with p_y the cached σ* (0021), so it stays one solve per recording. The crush branch is the column law at a shifted target: one Newton in σ, or closed form for a linear law.
- **Swept columns (worked out 2026-12-15).** A sweep to b crushes the column on its own fast curve, b = δ_v(p_b) − E·p_b/K₂ + E·x₀. That leaves F_k(b) = δ_v(p_b) − p_b/k_e, which is 0010's F(b) with the fast curve's stress. With the memory M = max(δ_p, F_k(b)), the plain law at the state (M, E·x₀) has p_y(M) = p_b (shakedown), so its yield corner M + E·x₀ + p_b/k_eff is exactly b (1/k_e − E/K₂ = 1/k_eff).
  - A trailing face therefore reloads from the sweep's crush point along the step's line, and crushes on below b. This is 0010's "one law with the memory M", and the fresh-stiffness blend is not needed: x carries it.
  - dF_k/db = (1/p_v' − 1/k_e)/(1/p_v' − E/K₂). The zero-pressure test becomes p_b − k_eff·(b − δ) ≤ −k_eff·ε.
- **Lazy patches.** A patch raises a column to F_k(b) with E·x₀ = 0, its strain at the sweep taken as decayed (an approximation, in strips a skid leaves behind). Its Kelvin strain is p_y(F)·(1 − E)/K₂, with the patch's stamp, and p_y follows from F.
- **Gates.** The reference tier moves (Mössner presets at play rates); the catalogue's free runs must be re-read, especially 7.23 (the carve whose arc opens, which the parallel dashpot broke). The carriage's 25 Hz vertical mode should damp. Held skids should keep 0019/0020's grip (the springback zone is the same K₁).

## Sources
Theile, Szabo, Mössner, Schindelwig, Nachbauer 2009 (K₁, K₂, c fit; one hard sintered snow). Its use on every snow, through the ratio to each snow's k_e, is 0019's **assumption**.
