# 0022: Theile's series element per column, with the memory in series

**Status:** law built and checked, and in the contact's form, 2026-12-15 (`snow::kelvin`, `kelvinlab`, `ColumnEval::kel_pressure_at`). Wired into the contact behind `Snowpack::series` (2026-12-15, "In the contact"), and **on by default since 2026-12-15** ("Switched on"): it replaces 0019's age rule, which stays behind `series = false` (`SERIES=0` in the benches). It was HANDOFF Open 2's next snow step, and what 0020 said would be right.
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

## In the contact (2026-12-15)
`Snowpack::series` switches the contact's law (`Snowpack::column_eval_at(ε, h)`); off, every pass is the age rule's and golden is bit-identical. On, it is built as the list above says, with these choices:
- **Storage.** Each tile holds, per column, the Kelvin strain x as f32 under the step stamp of its write, packed stamp-high in one u64 (`Tile::write_x`), so a write is an integer max: the newest step wins, then the larger strain. That is the merge rule for two faces or two skis on one column, independent of order and of the threads. The eval reads E·x₀ = x·e^(−age/τ) from a per-step table (`Columns::decay_table`), as the age rule reads its ratios.
- **Writes.** Every plain column in contact at the accepted state writes its end-of-step strain (`kel_commit`), crushed or not. A free column writes nothing: its stored x decays exactly.
- **The step's stress is its end value** (the exact step above holds p at its end value). So a column swept and left unloaded by the step's end writes no strain; its memory still takes the sweep, F_k(b). This departs from the list above, which gave a lazy patch the strain p_y(F)·(1 − E)/K₂: by the same convention a patch's column is unloaded at its step's end, and its stored strain decays on.
- **Swept columns** follow the derivation above: M = max(δ_p, F_k(b)) with F_k from the crush branch at the column's own E·x₀ (`ColumnEval::kel_swept`, with dF_k/db and the crossing of the new memory, whose yield is p_b, so no second solve), and ∂p/∂M through the onset (1) and the yield corner (1 + p_y'/k_eff, p_y' = 1/(dδ_v/dσ − 1/k_e)) (`kel_pressure_dp`, `crush_weight_band_dp`). The age rule's fresh-stiffness blend is gone.
- **Candidates.** A column is a sweep candidate where F_k(b) > δ_p (`kel_sweeps`): never short of δ_p + E·x₀ + σ_b/k_eff, which rejects most without a solve.
- **Lazy patches** keep F_k(b) from a relaxed column (x₀ = 0, the step's own E: `ColumnEval::swept_memory`), in the scan, the passes and `Snow::finish_step` alike.
- **Checks.** `coljac` with `SERIES=1`: worst relative error 1.5e-5–1e-4 over three angles, two snows, sweep on and off and three evaluation offsets. The one larger case (6.9e-4, 75°, DY 0.5 mm) is the difference step crossing a corner: at a tenth of the step it is 1.1e-5, as the age rule's.

## Measured in the contact (2026-12-15)
`perfsuite` with `SERIES=1` against without. Each pair ran side by side, two threads each, so costs are ±10 %.
- **The catalogue does not tell them apart.** The free set: 23 pass and 4 fail under both, the same checks (the S7 sinkages of the rig's standing ski). The skier set: 7 of 7 under both.
- **7.23 opens further.** The free 35° carve down 20° turns +89° → +86°, slip 1° under both, R_path 72.9 → 77.7 m (the data: about 100 m by 18 m/s). 0020's parallel dashpot spun the same run through 180°. The pair carve: 73.2 → 77.9 m.
- **Carves on the flat** move ≤ 2 % in R_path (e50: 21.1 → 20.7 m).
- **Held hockey stops keep their grip:** 0.44 / 0.73 / 1.13 g → 0.43 / 0.72 / 1.10 g at edge 15° / 30° / 45°; Federolf soft 0.72 g under both.
- **Skids run on a little more.** The free 45° skid no longer stops within its run (stopped at 2.92 s → 1.0 m/s left). The free hockey stop with the yaw free ends at 2.8 m/s against 2.4.
- **Standing sinks a little more:** Stuben 0.10 → 0.12 mm, groomed 0.07 → 0.08 mm, soft 0.34 → 0.36 mm. The stiffer fast response at touchdown reaches a higher peak stress, and the memory keeps it (shakedown).
- **The vertical mode, one ski, h = 0.5 ms:**
  - The traverse hold at 40° on hard snow damps: load cv 0.048 → 0.008, drift 2.64 → 2.04 mm. This is the bounce about a held load that the element was to damp.
  - 0010's skid (10 m/s, slip 30°, edge 20°, hard) does not. At the suite's 2 ms its load cv falls 0.156 → 0.013. At 1 / 0.5 / 0.25 ms it is 1.11 / 0.99 / 1.16 under the age rule and 0.95 / 1.17 / 1.21 under the element. The load trace at 0.5 ms is not a ring about a mean load. It is a cycle at 18–20 Hz of pulses from about 0.1 kN to 2 kN, under both laws. A self-excited cycle has a source (the skid's travel), and the reload's loss does not remove it. What drives it is unexamined; a regenerative cut, as in machining chatter, is a candidate.
  - The 30 m/s carve at 50° on hard snow chatters more: load cv 0.207 → 0.394 (flagged under both).
  - The ice hold at F −170 N drifts 2.17 → 4.10 mm in 1 s: the element's creep under a held load.
  - The 15 m/s carve at 35° on hard snow is unchanged (cv 0.005 / 0.006).
- **Cost.** The free set's mean real-time ratio is 5.08 → 5.43 (+7 %). Standing skis on the Mössner presets are 25–35 % slower: every column in contact writes its strain, and the commit solves its state. A clean timing run is still to do.

**The hard-snow cycle is the driven rig's** (same day, load traces at h = 0.5 ms):
- **What it is not.** Neither friction nor inertia nor the mesh. The 0010 skid keeps it with crushing friction off (load cv 0.75), with base friction off (0.75), with both off (0.66), and with the crush-front momentum off, 4 mm rings or 0.25 mm cells (0.99–1.18).
- **What it is.** The normal contact of an edge plowing sideways into hard snow, fed by the skid mode's drive. The drive holds the carriage's speed and slip, and the rig has no legs.
- **Undriven runs.** Without the drive the element damps the bounce. The free (undriven) hockey stop on hard snow: cv 0.113 → 0.070. The free 50° carve on hard snow at 20 m/s: 0.144 → 0.107.
- **Under the skier on legs.** The hard-snow hockey stop is calm under both laws (0.035 / 0.040). The 35° carve on hard snow at 20 m/s damps: cv 0.157 → 0.064, peak load 2240 → 1602 N.
- **So the element damps the vertical mode wherever nothing feeds it.** The driven rig's skid and fast carve are stress cases of the rig, not of skiing.

**It stays off by default** (as first measured; see "Switched on" below). It is the measured mechanism where the age rule is a fit to it, it moves 7.23 toward the data, and it damps the held bounce. But no check tells the two apart, and it costs more. On hard snow it leaves the skid's chatter and makes the fast carve's worse. To switch, three things are needed: the hard-snow cycle understood (it exists under both laws; done above), the cost recovered, and the reference tier read.

## Switched on (2026-12-15)
The three conditions above are met: the cycle is the driven rig's, the cost is measured, and the reference tier moves by a few per cent with the same convergence. So the element is the default, as the measured mechanism the age rule fitted.
- **Cost, measured cleanly** (`POOLSTAT=1 PAIR=0.25 bench/perf.sh`, the two runs one after the other, 43 scenarios). Summed ms/step 203.5 → 211.8 (+4.1 %), Newton iterations 177.9 → 183.2 (+3.0 %), so the evaluation itself costs about 1 % more. The desktop model: mean 0.72 → 0.74 of real time, worst 2.43 → 2.20, 8 → 9 scenarios above it.
- **The suite at its own steps.** Holds damp: the Stuben hold's load cv 0.089 → 0.001, the hard traverse 0.040 → 0.002. Fast skids halve theirs (45 m/s 0.040 → 0.024), and the hard skid falls 1.06 → 0.17. Two driven fast carves chatter more: 30 m/s at 50° on hard snow 0.055 → 0.274, 45 m/s on ice 0.040 → 0.149. Under the skier on legs at 30 m/s both stay calm: ice 0.028 → 0.038, hard 0.031 → 0.026. Carve radii move ≤ 0.5 m except the 90 kg 50° carve (21.3 → 22.3 m).
- **The reference tier** (`bench/reference.sh`, values recorded there):
  - The 8 m/s carve's cell and step ladders are unchanged (21.9 / 22.1 / 22.1 m).
  - carve40 R_path 27.5 → 28.3 m (ratio 0.85 → 0.82), and its all sweep 27.4 → 28.3.
  - speed14 R_path 31.6 → 32.5 m.
  - The 8 m/s carve's all sweep at 2 ms 23.2 → 23.9 m.
  - The 45 m/s skid: drag and side 0.417 / 0.634 → 0.411 / 0.623, converged in cell, step and sweep (0.411–0.414, 0.623–0.629).
  - Tada's machining within 1 %: 0.412 / 0.718 / 1.094 / 1.786.
  - The static hold drifts 1.756 mm at 0.3 s and 1.708 mm at 1.5 and 3 s (1.302 and 1.584 before): more give, and no creep once settled.
  - The rig skid decelerates at 12.91 / 12.71 / 12.26 m/s² at h 1 / 0.5 / 0.25 ms (13.17 / 13.23 / 13.00 before). It is not converged in h under either law: at 0.125 ms 11.52 against the age rule's 12.23, and the rig's depth drifts with h under both (`skid` takes `SERIES=0`).
    - **Standing (2026-12-15):** it converges, at finer steps, and the reading is an impact. `skid` with `WINDOWS=4` reads four 20 ms windows after the kick. The kick presses the 20°-edged base sideways into the snow, which lifts the rig: the snow pushes up at 3.7× its weight at 4 ms, and from about 24 ms to 64 ms the rig is in a hop, carrying a fraction of its weight. The first window, the reading above, is that impact:
      - series element: 12.91 / 12.71 / 12.26 / 11.52 / 10.86 / 10.61 m/s² at h 1 / 0.5 / 0.25 / 0.125 / 0.0625 / 0.03125 ms. The increments shrink below 0.125 ms, toward about 10.4.
      - age rule: 13.16 / 12.23 / 11.19 / 10.37 at 1 / 0.125 / 0.0625 / 0.03125 ms, still moving by 0.8 a halving.
      - The windows after it (the hop) agree within about 10 % from 1 ms down: 0.94–1.15, 0.48–0.57 and 0.94–1.07 m/s² for 20–80 ms, series element.
      - So at 1 ms an impact on stiff snow reads about 23 % harder than converged: the implicit step damps the fast contact mode, and more of the kick's momentum goes into the snow. The element converges faster in h than the age rule, whose ages are counted in steps.
      - A skier on legs does not see it: the absorbing skier's kicker landing (0017) reads 4.2 W and 0.67–0.68 s of air at h 2, 1, 0.5 and 0.25 ms.
- **Two tests changed with the law, neither loosened.**
  - `flat_press_gives_hardness_times_volume` pressed virgin hard snow 0.15 mm in one 1 ms step. Under the element that press is fast and reads 10 % stiffer (the rate effect above). Mössner's presses are quasi-static, so it now presses over a 1 s step, in which the Kelvin strain relaxes, and holds to 1e-9 as before.
  - `plunge_gains_rho_star_v_squared` took its crushing area from the force over p_v at the depth. A 5 m/s crush now stands above p_v, so that estimate ran 0.4 % high. It now takes the flat face's area and holds to 1e-9 (was 1e-3).
- **Gates.** golden blessed; the native/WASM identity is d07f809f657b715c at 1000 steps; the Jacobian check passes (`coljac`, as above); all tests pass; clippy is clean. The behaviour catalogue as above: free 23 pass and 4 fail, skier 7 of 7, the same checks as under the age rule.

## Sources
Theile, Szabo, Mössner, Schindelwig, Nachbauer 2009 (K₁, K₂, c fit; one hard sintered snow). Its use on every snow, through the ratio to each snow's k_e, is 0019's **assumption**.
