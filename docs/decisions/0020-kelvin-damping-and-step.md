# 0020: Kelvin damping on the reload line (rejected), and the step at high edge angles

**Status:** decided 2026-12-13 (HANDOFF Open 2, and Open 5's step). The user changed the premise the same day: the game's target is a desktop computer, and the phone stays a development tool. So the step need not stay at 2 ms for real time on a phone.
- **The damping was built, measured and taken out.** A parallel dashpot c = τ·k_e·(1 − 1/r) on the reload line converged held skids in the step, but it made a free carve hold its edge harder with speed. It spun the catalogue's 7.23 carve through 180°, where the data has the arc opening. The form is wrong: it double-counts the viscous element that 0019's aged reload already is.
- **The step error is numerical.** It is a load cycle that a coarse step drives, not a missing loss. Above 35°, `Snowpack::step_limit` now also holds the step to 2 ms·tan 35°/tan θ: 1.4 ms at 45° and 0.65 ms at 65°. Held skids then keep their grip within 5 % of 0.25–0.5 ms runs, and cost no more per simulated second.

## What 0019 left
- **The vertical mode.** Theile's element at 25 Hz has a loss tangent of about 3. But 0019's aged reload is a spring at every age, so nothing damps the carriage's bounce (0010) except the integrator.
- **The step.** At 2 ms, the 65° held skid read 0.87 against 1.76 at 0.5 ms.
- **A finding first** (`cornering ca`, Stuben, 0.5 mm cells, V 10 m/s, edge 65°, slip held at −8°, the roll held, the carriage free; the new `EVERY` knob is the report interval).
  - Before any change, the skid is not steady at any step. The snow's load swings between about 400 and 1950 N in a 12.5 Hz cycle, and the slip breathes from 7.2° to 5.3°.
  - With the age-free law (r = 1) the 2 ms error has the same character (0.68 against 1.21), so it is not age quantisation.

## The damping, as built
**Theile's element.** Theile et al. (2009) fit the reload of hard snow with an instantaneous spring K₁ in series with a Kelvin element (K₂ ∥ c), with τ = c/K₂ ≈ 21 ms. In 0019's ratio form, K₁ = r·k_e and the series stiffness is k_e, so K₂ = k_e·r/(r − 1) and c = τ·K₂. The aged reload k_r(age) = k_e/(1/r + (1 − e^(−age/τ))(1 − 1/r)) is this element's creep compliance: its secant stiffness for a load held since the crush.

**The parallel form.** Below 1/τ, the series element's loss is that of a dashpot c_eq = τ·k_e·(1 − 1/r) in parallel with k_e. That is 2.0·10⁸ Pa·s/m on `KE_SURFACE` and 1.36·10⁸ on Stuben.
- **The term.** It was added on the reload line as s(δ − δ_pe)·c_eq·(δ − δ₀)/h:
  - the rate is backward Euler's, with δ₀ the column's depth at the step's start;
  - s is the onset corner's smooth step;
  - the result is bounded to [0, p_v(δ)].
- **Checks.** A unit test checked its slopes against finite differences. `coljac` passed (6·10⁻⁵ relative).
- **The bounds are physics, and needed.** The first version gated the dashpot off smoothly over the crossing corner. At the crush front, half of c_eq then acted on the advancing base wall: about 200 MPa, against p_v of about 1 MPa. Held skids cost 30–50× per step.

**Held skids converged with it** (side force over vertical, second half):

| Edge, slip | 2 ms | 1 ms | 0.5 ms | 0.25 ms |
|---|---|---|---|---|
| 45°, −8° | 1.047 | 1.059 | 1.059 | |
| 65°, −8° | 1.615 | 1.837 | 1.863 | 1.840 |

At 65° the grip rose toward tan θ. Behind an edge moving sideways at u, the sidewall leaves the floor at about u·tan θ, faster than a damped floor springs back, so the springback zone (0019's limiting mechanism) mostly unloads.

**It failed the catalogue.** Spin-outs appeared:
- `free carve e35 slope20 v10 stuben` (7.23) went from +89° and 1° of slip, the arc opening to R_path 73 m (the data: about 100 m by 18 m/s), to +181°: the ski carves on through the fall line and slides back.
- `free pair carve` behaved the same.
- Two stands failed to converge, and glide Newton iterations rose 2.5 → 6.6.

**Two causes, in the order they were found:**
1. **δ₀ under the same face is not the column's own past.** A ski's curved base slides 2 cm along itself per step at 10 m/s, so the same triangle's plane at the step's start reads a depth change of about L²κ/h, about 10 µm a step, on columns whose depth is not changing.
   - The fix built: a per-column record of its depth at the last commit. One atomic per column holds the step stamp and an f32 depth, written by an order-independent max, so the threads identity held.
   - The carve still spun out, and glide cost did not move.
2. **The columns along a carving edge really are loading.** Recorded against their own past, mid-ski columns on the 35° carve deepen by 60–80 µm a step (about 4 cm/s), as the sidecut ski passes over them.
   - At c_eq that is about 5 MPa, so every loading column was pushed onto its crush curve.
   - `KD` 0.1 (a tenth of Theile's) also spun out (+171°). `KD` 0.001 did not (+90°, R_path 70.5 m).
   - The edge then holds harder the faster it moves, the opposite of the platform giving way with v² (7.21, 7.23).

**Why the form is wrong.** In the series element, K₁ limits the stress a fast loading can add. A step of Δδ adds at most K₁·Δδ, and over a step h ≪ τ the Kelvin branch adds only about K₂·Δδ, not c·Δδ/h ≈ (τ/h)·K₂·Δδ. 0019's aged reload already gives a freshly crushed column K₁. The parallel dashpot adds the same viscous element a second time, and at ten to twenty times its true short-time stiffness. The parallel form is valid only below 1/τ, and the contact works above it.

**What would be right.** The series element integrated per column: a stored Kelvin strain x, which decays as e^(−age/τ) when the column is unloaded and is updated exactly over each step when it is loaded. It would replace the age rule (one state instead of a stamp), damp the vertical mode, and cap fast loading at K₁. The depth record above showed that the per-column storage is cheap and keeps the threads identity. This is a law change across the dual and frozen passes, so it was not started here. HANDOFF Open 2 holds it.
- **Standing (2026-12-15):** built in [0022](0022-series-element-per-column.md) and on by default. It damps the bounce about a held load (the Stuben hold's load cv 0.089 → 0.001) and leaves 7.23's arc opening (R_path 72.9 → 77.7 m).

The damping code is not kept: it was taken out.

## The grip error at high edge angles
Without damping, the held skids against the step (`cornering ca` as above; side force over vertical; ms per step on one thread):

| Edge, slip | 2 ms | 1.4 ms | 1 ms | 0.93 ms | 0.65 ms | 0.5 ms | 0.25 ms |
|---|---|---|---|---|---|---|---|
| 25°, −8° | 0.567 (12.9) | | | | | 0.573 (5.8) | |
| 35°, −8° | 0.715 (21.7) | | 0.772 (9.5) | | | 0.780 (6.1) | |
| 45°, −8° | 0.881 (48.7) | 0.986 (12.8) | 1.000 (18.9) | | | 1.023 (12.4) | |
| 55°, −3° | 1.124 (43.4) | 1.295 (20.5) | 1.319 (16.9) | | | 1.337 (12.0) | |
| 65°, −3° | 0.359 (51.7) | | 1.286 (26.8) | 1.361 (24.4) | 1.512 (9.1) | 1.543 (13.8) | 1.588 (4.6) |
| 65°, −8° | 0.872 (63.1) | | 1.568 (29.7) | 1.648 (26.6) | 1.738 (9.2) | 1.755 (13.5) | |

- **The error grows steeply with the edge.** At 2 ms the grip is 1 % low at 25°, 8 % at 35° and 14 % at 45°, and 50–77 % low at 65°.
- **It is not the sweep per step.** It is larger at −3° than at −8° of slip. It is the 12.5 Hz load cycle above, which a coarse step drives on a stiff steep edge.
- **The rule.** `step_limit` is held to `STEP_MAX`·min(1, tan 35°/tan θ) (`STEP_KNEE` = 35°): 2 ms to 35°, 1.4 ms at 45°, 0.98 ms at 55°, 0.65 ms at 65°.
- **Errors against the finest run:** 8 % at 35° (2 ms), 3.6 % at 45° (1.4 ms), 1.3 % at 55° (1 ms), 1 % at 65°, −8° (against 0.5 ms), and 4.8 % at 65°, −3° (against 0.25 ms).
- **Calibration.** The rule is calibrated on these held skids, numerical and not a property. A 2-ms·cot θ form (knee at 45°) was tried first and left 14 % at 45° and 6–12 % at 65°.
- **Cost falls.** A long step on a steep edge is the expensive one: Newton fights the cycle. Per simulated second, on one thread:

  | Case | Old step | Cost (× real time) | New step | Cost (× real time) |
  |---|---|---|---|---|
  | 65°, −8° | 2 ms | 32 | 0.65 ms | 14 |
  | 45°, −8° | 2 ms | 24 | 1.4 ms | 9 |

- **At play the step must follow the current edge** (Open 1 already says so). A fixed step is safe only at the steepest edge expected.
- The unit test `step_limit_by_snow` checks Stuben at 65°, and the √L branch at 50° on hard piste.

**Golden and identity.** Both are unchanged: no golden or identity scenario edges above 35°.

**The catalogue** (`SET=free` and `SET=skier perfsuite`, against the previous commit): PASS/FAIL is unchanged (free 23/4, skier 7/0). Two scenarios moved:
- `free hockey-stop held slip90 e45 v15 stuben`: 1.13 → 1.15 g.
- `free carve flat e50 v8 stuben`: R_path 21.0 → 21.1 m.

The hard-snow and ice scenarios were already below the edge limit, and the skier sets its step at a scenario edge of 35° or less. Mean RT: free 8.48 → 8.24, skier 27.89 → 28.16.
