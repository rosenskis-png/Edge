# 0019: Free yaw of a released ski, and what sets the grip cap

**Status:** measured 2026-12-12 (HANDOFF Open 1 and Open 5). Nothing in the physics is changed. The bench gained knobs, and a reload change is proposed, not built.
- **Free yaw.** A flat or low-edged ski is nearly yaw-neutral on the snow. A released ski keeps the turn's yaw rate, and a ski at a low edge spins out because nothing in the snow stops it. That is physics, not an artefact: the skier is the yaw stabiliser.
- **Grip cap.** The cap comes from the groove floor springing back under the ski's sidewall behind a sideways-moving edge. A closed form from k_e reproduces the measured caps. At 65°, half of the cap at the bench's default 2 ms step was the step.

## Bench (`cornering ca`, no physics change)
- **New knobs:**
  - `CRUSH=onset,hardening`: a crush-front snow (the game's soft snow is 1.5e3,2e5).
  - `KE`: the reload, in units of H_V or of the hardening.
  - `W0`, `B0`: launch yaw rate and slip, not held.
  - `RELEASE=t0,rate,edge2`: the held edge moves to edge2 from t0.
  - `CN`: a diagnostic damper on the carriage's vertical velocity.
- **Settings for every run:**
  - `DRIVE=path F=0 PITCH_FREE=1`. The snow alone turns the carriage, and the roll spring holds the edge (a perfectly balanced invisible skier).
  - Stuben is H_V 0.67 at 0.5 mm cells. Soft is `CRUSH=1.5e3,2e5` at 5 mm.
  - The carriage's yaw inertia is about 0.8 kg·m² (carriage 0.37, plus the ski).
  - Side and drag are the snow force over the second half, per its vertical, across and along the path.

## Open 1: a released or low-edged ski
**Release after a carve.** 30° at 8 m/s, edge to 0 at 180°/s from t = 1 s:

| Case | Before release | After |
|---|---|---|
| Stuben, pitch free | R 11.1 m, slip −0.7° | slip −15° at 1.3 s → −87° at 2.8 s; yaw rate steady 47–50°/s (the carve's was 41°/s) |
| Soft, pitch free | R 12.5 m, slip −0.4° | slip −11° → −71°; rate decays 45 → 37°/s |
| Stuben, pitch held (load centroid 13 cm aft) | R 12.4 m | slip swings ±6° and dies: a weathervane |
| Soft, pitch held | spins out *during* the carve (−35° at 0.4 s), 40 mm sinkage | the bench's pitch hold digs an end in; pitch free carves cleanly |

**Flat ski launched spinning.** 0.7 rad/s (40°/s), edge 0:

| Snow, speed | Yaw rate, early → late (°/s) | Slip at 1.9 s |
|---|---|---|
| Stuben, 8 m/s | 37 → 34–36, rising again past 45° of slip | −66° |
| Stuben, 4 m/s | 35 → 27 | −56° |
| Soft, 8 m/s | 35 → 24 | −54° |
| Soft, 4 m/s | 31 → 15 | −40° |

**Coulomb yaw damping explains it in size.** A flat ski's yaw damping is c = μN·L²·cos²β/(12v).
- With μ 0.04, N 448 N and L 1.55 m, c is 0.2 N·m·s at 8 m/s and 0.45 at 4 m/s.
- The load centroid sits 1 cm ahead of the yaw axis. That gives a divergent μN·x_N ≈ 0.18 N·m.
- The two balance near 40 and 20°/s at β = 45°, against about 35 and 27°/s measured.
- Soft snow damps more, through the plowing of a ski sunk 28 mm.
- The sign of the load centroid's offset decides stability. With the load aft, the ski tracks; with it forward, the ski pivots. That is the instructor's rule.

**Linked turn through flat** (30° → −30° at 180°/s): both snows engage the new edge and carve the new turn with no yaw help.
- Stuben: R −11 m, slip 0.7° within 1.5 s, with a transient of 6°.
- Soft: slip 0.5° within 0.5 s.

**Low edges, free, 8 m/s.**
- At 5° and 10° the ski yaws at or above v/R_e (R_e 10.3 m). The path follows R = v²/(g·side), which is 76 and 28 m. So slip reaches −90° by 1.5 s.
- **Held at a fixed slip,** the yaw torque needed to keep it there:

| Edge | Slip 5° | Slip 15° | Side | Drag |
|---|---|---|---|---|
| 5° | −0.7 N·m | −0.6 N·m | 0.085 | 0.05–0.06 |
| 10° | +0.7 | +1.8 | 0.23 | 0.06–0.10 |
| 20° | +1.1 | +1.5 | 0.42 | 0.08–0.15 |
| 10°, soft | −0.1 | 0.0 | 0.28 | 0.08–0.12 |

**Verdict.**
- The snow has no divergent yaw instability, and no forebody-plowing spin: the moments involved are around 1 N·m.
- What the external single-ski lab saw as a residual drift is the turn's yaw momentum carried into a flat ski. Its own continuation test agrees: removing the incoming yaw rate removes the drift.
- A real skier's legs and body stop the rotation. The game's binding yaw couple must supply that yaw *damping*. A few N·m holds any steady skid on a flat or low-edged ski, so a cap of 15–20 N·m is ample.
- No snow-model change.

## Open 5: the grip cap
**Held skids.** V 10 m/s. The side force is across the path; at 7° of slip the across-ski force is about 1 % higher.

| Edge, slip | Step | k_e = 2·H_V | 10 (preset) | 100 | 1000 |
|---|---|---|---|---|---|
| 45°, −2.3° | 2 ms | 0.34 | 0.81 | 0.96 | 1.00 |
| 45°, −2.3° | 0.5 ms | 0.36 | 0.86 | | |
| 65°, −7° | 2 ms | 0.34 | 0.68 | 0.90 | 0.94 |
| 65°, −7° | 1 ms | | | | 1.57 |
| 65°, −7° | 0.5 ms | | 1.21 | | 1.79 |
| 65°, −7° | 0.25 ms | | 1.23 | | 1.64 (disturbed: R_e reads 2.0 m) |

**Ruled out as the 65° limit at 2 ms:**
- *Cell size,* at k_e 1000: 0.94 / 0.91 / 0.88 at 0.5 / 0.25 / 0.125 mm. At k_e 10: 0.68 / 0.75 at 0.5 / 0.25 mm.
- *The carriage's vertical mode:* `CN=5000`, about 0.4 of critical, gives 0.67 and 0.89.
- *Larger slips:* at −14° it reads 0.64 (k_e 10) and 0.84 (k_e 1000); at −25°, 0.58 and 0.54.

**Mechanism: the springback zone under the sidewall.**
- Behind an edge moving sideways, the crushed floor springs back by δ_e = p/k_e.
- At edge θ, the ski's sidewall leaves the edge at 90° − θ to the horizontal, so it rests on the sprung-back floor over a plan width δ_e·tanθ. There it carries a vertical force of about p²·tanθ/(2k_e) per unit length, with cot θ of it pointing outward.
- The base face carries p·d·cotθ/2 vertically, along its normal.
- With p = H_V·d (Mössner), the ratio of the two is R = (H_V/k_e)·tan²θ. Then:
  - side/vertical = (tanθ − R·cotθ)/(1 + R).
- **Predicted against measured:**

| Edge | k_e | Predicted | Measured |
|---|---|---|---|
| 45° | 2 / 10 / 100 / 1000·H_V | 0.33 / 0.82 / 0.98 / 1.00 | 0.36 / 0.86 / 0.96 / 1.00 (the last two at 2 ms) |
| 65° | 10·H_V | 1.32 | 1.23 (converged step) |

- The k_e lever recorded in 0010 (F_c/N 0.31 / 0.75 / 0.87 at 2 / 10 / 100·H_V) is the same effect.
- The springback zone grows as tan²θ, which is why the cap falls further below tan θ as the edge rises.

**What the sourced reload implies.**
- Theile et al. 2009: the instantaneous reload is stiff (matrix 0.5 µm at 150 kPa, about 3·10¹¹ Pa/m). The recoverable part, about 20 µm, comes back with τ ≈ 21 ms.
- The springback zone forms within (δ_e·tanθ)/u of the edge passing: 0.1–5 ms for skids and carves. So mostly the instantaneous part acts, R becomes small, and the cap approaches the stiff-reload column:
  - about 1.0 at 45°, where the ceiling is tan θ;
  - 1.6–1.8 at 65°, inside the 1.5–2.5 g that racers reach.
- At 65° a residual remains: 1.64–1.79 against tan 65° = 2.14. Unexplained.

**The step.**
- At 2 ms the 65° skid reads about half its converged side force.
- `Snowpack::step_limit` scales the step by cot θ above 45°, which gives 0.93 ms at 65° on Stuben. That is the right shape, but at 1 ms the stiff-reload skid still reads 1.57 against 1.79 at 0.5 ms.
  - *Correction (2026-12-12):* the rule gives 2 ms here, not 0.93 ms. cot θ scales the contact width, and the step goes as its square root: Stuben's 1.49 mm to 1 MPa × cot 65° = 0.70 mm gives 1.25 ms·√7.0 = 3.3 ms, which the 2 ms cap takes. 0.93 ms is 2 ms × cot 65°. So today's rule does not shorten the step at 65° on Stuben at all.
- A hypothesis that fits these points: the error follows the sideways travel per step against the base face's plan width, u·h/(d·cotθ). It is 3.0 at 2 ms and 65° (half the side force), 0.75 at 0.5 ms (converged), and 0.67 at 2 ms and 45° (within 6 %).
- **For the game:** high-edge skids at its 2–3 ms steps lose half their grip to the step. The step must follow the edge angle and the slip speed, as 0013 already said of the edge angle.

## Proposal (not built)
**Standing (2026-12-12):** built in a ratio form; see "Built: the aged reload" below.

**Theile's reload, minimally.** k_e becomes a function of the column's age since it was crushed:
- k_e(Δt) = 1/(1/k_i + (1 − e^(−Δt/τ))/K), with k_i ≈ 3·10¹¹ Pa/m, K ≈ 1.3·10¹⁰ (KE_SURFACE is 10¹⁰), and τ ≈ 21 ms. The age can be tabulated per step, so no exp is needed per column.
- Each column, and each pending patch, stores its crush time beside its floor.
- The deeper floor is always the newer one, so the max-merge of floors and the deferred patches keep their semantics.
- At long ages this returns today's crush-front reload. At short ages it is Theile's instantaneous stiffness.

**Not in this form:**
- Kelvin's damping during reload (c ≈ 2.7·10⁸ Pa·s/m). That damping is also the missing physical damping of the ≈ 25 Hz vertical mode (HANDOFF Open 2), and is the next step after this.
- Variation with snow state. Theile measured one hard snow, and the Mössner presets' 10·H_V is unsourced.

**Cost of the change:**
- Every golden digest, and the identity digest.
- The step rule should gain the slip-speed term at the same time.
- The game thread's soft snow moves less: its reload is already KE_SURFACE, and its sinkage is tens of millimetres.

## Built: the aged reload (2026-12-12)
**Standing (2026-12-15):** [0022](0022-series-element-per-column.md) replaces the age rule as the default with the element it fitted: Theile's series element with a Kelvin strain per column, the same r and τ. The age rule stays behind `Snowpack::series = false`.
**The law.** A column crushed `age` ago reloads at k_r = k_e/(1/r + (1 − e^(−age/τ))·(1 − 1/r)), with r = `KE_INSTANT_RATIO` = 30 and τ = `RELOAD_TAU` = 21 ms (`Snowpack::reload_ratio`).
- **The ratio form.** It is used instead of the proposal's absolute k_i. On `KE_SURFACE` it gives Theile's 3·10¹¹ Pa/m. On the Mössner presets (k_e = 10·H_V, unsourced) it keeps the same proportion. At long ages it is exactly today's k_e.
- **The pivot.** The reload line pivots about the crossing (δ*, p_v(δ*)), and its onset is δ_pe = δ* − (δ* − δ_p)·k_e/k_r. So a young column's floor sits close to its crush depth: only the instantaneous part has sprung back. The crossing, the crush front and the swept memory F(b) are unchanged; only the line from the floor to δ* steepens. The corner rounding and the crush weight use k_r.
- **Ages.**
  - Each column keeps the step stamp of its last crush beside its floor, a u32 per column in a second tile array. A deeper floor brings its stamp, an equal floor keeps the later one, and swept patches carry theirs.
  - Commit times are kept for the last 4096 steps (`STAMP_RING`). Each step tabulates the ratio by steps-ago until the age passes 16τ, where the ratio is within 10⁻⁷ of 1, so no exp is evaluated per column.
  - Undated columns read 1: stamp 0, or crushed before a bench reset its clock.
- **Fresh columns.** Columns swept this step have age 0 (ratio r). They blend C¹ into the stored column's ratio over F(b) − m ∈ (0, ε), so nothing switches where the sweep first deepens a column.
- **Slopes.** ∂p/∂k_r and the crush weight's ∂/∂k_r enter the Jacobian through that blend. The unit test `aged_law_slopes` checks k, q, ∂p/∂k_r and the crush weight's three slopes against finite differences, on two snows, two floors and r = 1.5 / 8 / 30, across both corners.

**Checks.**
- With r = 1 the golden digests are bit-identical: the age-free path keeps 0010's arithmetic.
- `coljac` (Jacobian against finite differences, relative):
  - 45°, 1 mm: 1.4·10⁻⁵ (age-free 9.0·10⁻⁶).
  - 60°, 1 mm: 3.3·10⁻⁵ (9.3·10⁻⁶).
  - 30°, 0.5 mm: 4.5·10⁻⁵ (4.6·10⁻⁶). Here the worst is one entry, 4.8·10⁻³ against 0.88. It is the same at difference steps 0.1 and 0.01. It appears only at 0.25 mm cells (0.125 mm: 7.2·10⁻⁶) and at r ≥ 30. So it is a lattice face flip, not a slope error. Accepted.
- **Held skids** (as in Open 5: V 10 m/s, Stuben, 0.5 mm cells; side/vertical):

| Edge, slip | 2 ms | 1 ms | 0.5 ms | 0.25 ms | Age-free, 0.5 ms |
|---|---|---|---|---|---|
| 45°, −2.2° | 0.983 | 1.020 | 1.030 | | 0.86 |
| 45°, −7.1° | 0.881 | 0.999 | 1.023 | 1.032 | |
| 65°, −6.4° | 0.866 (disturbed: 13.7 Newton iterations a step, 27 regularized) | 1.567 | 1.755 | 1.780 | 1.21 |
| 65°, −1.8° | | | 1.543 | | |

- **Reading.** The aged law reaches the stiff-reload column of the Open 5 table (k_e = 1000·H_V: 1.00 at 45°, 1.79 at 65°, 0.5 ms), as argued: the springback zone forms well inside τ. At 0.5 ms the 65° skid costs the same per step (4.4 ms), with Newton at 3.64 iterations a step against 2.68.
- **The 65° residual is unchanged:** 1.78 against tan 65° = 2.14. The mechanism's formula gives 2.0–2.1 at k_r = 80–300·H_V (ages of one step to none), so the residual is not the springback zone.

**Step convergence** (the same skids). Take the error against the finest step, and set it against ρ = u·h/w. Here u = v·sin(slip) is the sideways speed and w = 1.49 mm·min(1, cot θ) is Stuben's base-face width:

| ρ | Error | Case |
|---|---|---|
| 3.2 | 51 % | 65°, 2 ms (disturbed) |
| 1.66 | 15 % | 45° |
| 1.6 | 12 % | 65° |
| 0.83 | 3.2 % | 45° |
| 0.80 | 1.4 % | 65° |
| 0.52 | 4.6 % | 45° at −2.2° |
| 0.41 | 0.9 % | |

- The error is roughly 5 %·ρ², within a factor 2; the small-slip 45° point lies above that.
- **It is not a general rule.** 0010's 45 m/s skids at 30° slip converge at 1 ms with ρ ≈ 15. There the base face crushes virgin snow across its width, and the springback zone, which the step must resolve, carries little. A founded rule needs the share of the force carried on the reload line, not u alone.
- So the step rule is unchanged. Bench work on high-edge (≥ 55°) near-carves should run at h ≤ 0.5 ms. In the game, 2 ms steps lose a large part of high-edge grip.
- **Standing (2026-12-13):** [0020](0020-kelvin-damping-and-step.md) holds the step to 2 ms·tan 35°/tan θ above 35°, which keeps held skids at 45–65° within 5 % of their finest runs. There the error is larger at −3° than at −8° of slip: a load cycle on the steep edge, not the sweep per step.

**Behaviour catalogue** (`SET=free` and `SET=skier`, r = 1 against 30, 4 jobs in parallel at one thread each).
- **PASS/FAIL is unchanged:** free 23/4, skier 7/0. The four failures are the S7 sinkage bands of the presets, as before.
- **What moved:**
  - Held hockey stops on Stuben brake harder: 0.41 / 0.66 / 0.96 g → 0.45 / 0.74 / 1.13 g at 15 / 30 / 45°. The skier's: 0.63 → 0.72 g.
  - The 50° flat carve's R_path: 19.7 → 21.0 m, against R_sc cos θ = 21.2 m. The skier's 35° carve: 23.9 → 22.0 m (edge line 21.1).
  - Everything else is within 0.1 m, 0.03 s and 0.01 mm.
- **The stiff-legs kicker crash.** It already tumbled at r = 1: turned 176°, with 2092 half-step retries. At r = 30 it fails one step to convergence after 725 retries, so that scenario reports a failure.
- **Cost.**
  - Free set, mean RT: 7.89 → 8.48 (+7 %).
  - Newton iterations a step on Stuben:
    - straight glide: 1.63 → 2.49 (one ski), 1.37 → 2.72 (skier);
    - the skier's carve: 3.50 → 6.53.
  - Per step, that is +28 % (straight, one ski), +37 % (straight, skier) and +71 % (the skier's carve).
  - The young columns under a gliding ski reload 8–30× stiffer, with a kink of 300:1 against the virgin slope, and nothing damps the bounce on them (below).

**Reference tier** (`bench/reference.sh`, before → after):
- **Carves.**
  - 8 m/s carve: R_path 22.2 → 21.9 m. At h 2 / 1 / 0.5 ms: 21.9 / 22.1 / 22.1 m (was 22.2 / 22.5 / 22.5). Cells 0.5 / 0.25 / 0.125 mm agree.
  - The all-edge sweep reads 23.2 m at 2 ms, but 22.1 / 22.0 m at h 1 / 0.5 ms. So the sweep modes agree once the step converges, and the 2 ms gap is the step.
  - 40 m/s carve (h 1 ms): 26.7 → 27.5 m.
  - The 0008 speed limit: v 8 R_path 22.7 → 22.3 m; v 14 37.1 → 31.6 m (ratio 0.61 → 0.71). The faster carve holds a tighter line.
- **The static hold at 170 N** drifts 1.65 mm (was 1.20), with no creep.
- **45 m/s skid at 30° slip:** drag/side 0.391/0.588 → 0.445/0.682. It is converged in cell (0.5 / 0.25 mm) and step (2 / 1 ms), and the all sweep reads 0.449/0.689.
- **Machining against Tada** (average piste, 0.25 mm): F_c/N 0.414 / 0.723 / 1.084 / 1.789 at 15 / 30 / 45 / 60°, against 0.408 / 0.711 / 1.068 / 1.776 before. That is +1–2 %, as expected: the Federolf states already reload at the stiff `KE_SURFACE`.
- **The rig skid's sideways deceleration:** 9.53 / 9.62 / 9.58 → 13.17 / 13.23 / 13.00 m/s² at h 1 / 0.5 / 0.25 ms.
- **The native/WASM identity holds:** 9dda74c3be7d7325 at 1000 steps.

**The vertical mode.**
- Recently crushed columns now reload 8–30× stiffer: a column one 2 ms step old reloads 8× stiffer. So the carriage's undamped bounce on them (0010) is stiffer too: toward 70–140 Hz instead of 25 Hz. At 2 ms, backward Euler still damps it (ωh ≈ 1–2).
- Theile's element at 25 Hz has a dynamic stiffness of about 4·10¹⁰ Pa/m with a loss tangent of about 3. The age law has the right order of stiffness but none of the loss.
- The complete form is the Kelvin element with a state per column (the instantaneous spring in series with K ∥ c). It is the next step (HANDOFF Open 2).
- **Standing (2026-12-13):** [0020](0020-kelvin-damping-and-step.md) tried the parallel dashpot c = τ·k_e·(1 − 1/r) instead and took it out. It double-counts the element that the aged reload already is, and it spun the catalogue's 35° carve out. The per-column state stays the next step.

## Open 7: the sledge gate on columns (2026-12-12)
**Standing (2026-12-16, [0026](0026-validation-sprint.md)):** the early GS tightness is the skis' camber, an estimate: 0 / 2 / 4 / 7 mm give 37 / 31.5 / 26 / 23 m, and nothing in the snow moves it. Refitted, the measured GS track is 27.0–27.8 m over its first 19–29 m, not 26 m.

The gate of 0007, re-run on the column contact with the aged reload: Table 1 mean H, nothing fitted unless stated, h 1 ms.

**The bench change.** `sledge_turn` now tilts gravity over flat snow, which is exact for a planar slope, as on the other benches. `TILTED=1` keeps the old construction, a tilted terrain under vertical gravity. There the columns stay vertical (Open 4), so the pair measures that error on a whole run.

| Run | μ_k | Δ | Track time | Notes |
|---|---|---|---|---|
| GS | 0.04 | 2.46 m | 8.67 s (−13 %) | tips onto the outer ski at 6 s, then leaves the snow |
| GS, tilted terrain | 0.04 | 2.63 m | 8.43 s (−16 %) | |
| GS | 0.08 | 3.64 m | 10.26 s (+3 %) | inner ski off at 9 s |
| GS | 0.12 | 6.10 m | covers 58 of 67 m in 14.5 s | |
| CA | 0.04 | 10.56 m | 8.11 s (−15 %) | tips at 5 s |
| CA, tilted terrain | 0.04 | 10.63 m | 8.16 s (−14 %) | |
| CA | 0.07 | 6.51 m | 9.39 s (−1 %) | inner ski off at 6.5 s |
| CA | 0.10 | 2.77 m | covers 38 of 42 m in 13.7 s | |

Mössner's Δ at the Table 1 means: elastic 2.32 / 10.47 m and hypoplastic 0.85 / 0.70 m (GS / CA). Their μ(v) is fitted to the timing in every case, and is 0.12 / 0.09 at these runs' mean speeds.

**Reading.**
- **The station contact's GS failure is gone.** On columns GS carves at 22.8–23.6 m from the start, against 40–47 m in 0007. The measured track is at 22–37 m (digitized; 26 m over its first 20 m).
- **Now GS turns about 12 % too tight early.** The deviations up to 20 m of arc are the same at every μ (0.5 m at 12 m of arc, 1.0 m at 17 m), so they come from steering, not speed. The path runs inside the track from there; the reference carve at 8 m/s on Stuben (R_path 21.9 m against R_sc cos θ 27.1 m) is the same bending.
- **CA follows the track at 11.5–13.8 m for its first 17 m** (measured 10–12 m), as in 0007.
- **The speed.** With μ_k 0.04 the sledge is 13–15 % fast. A constant μ_k fitted to the light-barrier time is 0.08 (GS) and 0.07 (CA), inside the field range, against their μ(v) of 0.12 / 0.09. The remainder is what our contact dissipates by crushing. Fitted that way, CA improves (Δ 10.6 → 6.5 m), and GS worsens (2.5 → 3.6 m): at the lower speed its tight early turn has longer to accumulate.
- **Tipping decides the second half.**
  - The assumed geometry (stance 0.45 m, centre of mass 0.40 m high and centred, all unsourced: 0007) tips at a lateral acceleration of 5.38 m/s² in the slope plane.
  - The measured CA turn, about 11 m at up to 6 m/s plus the slope's pull, sits near that limit. At matched timing the inner ski still lifts at 6.5 s.
  - So past the fall line the gate cannot separate the snow from the sledge's unsourced geometry.
- **Vertical columns on a 13° terrain** shift Δ by 0.07–0.17 m and the time by 1–3 %, a small effect on this run. The face-work factor (1 + tan α tan θ)/cos α = 1.19 at the 35° edge acts mainly on the lateral crushing. A carve at fixed edge angle takes its radius from the ski's bend, so the factor shows up as a slightly deeper groove more than a different turn.

**Not done: imposed speed.** A speed held by a governor would replace the fitted μ_k. But the early deviation does not depend on speed, and the late one depends on the tipping geometry. Neither would be settled by it.

**Open.** GS's early radius (about 12 % tight): the ski's bend under load on hard snow, or the load split between the skis at the start (outer 364 N, inner 483 N after settling).

### The geometry from the figures, and the gate parked (2026-12-13)
The sledge's dimensions came from two independent photogrammetric estimates made from the published figures: the 2006 CAD render and field photo, and the 2014 line drawing.
- **Estimate 1** scaled by the ski's projected width against the gap between the skis, cross-checked against the weight disc.
- **Estimate 2** recovered the viewing angle from the disc's ellipse and corrected the ski length for foreshortening.

They agree:

| Quantity | Estimate 1 | Estimate 2 |
|---|---|---|
| Stance (boot centre to boot centre) | 0.43 m (0.37–0.52) | 0.43 m (0.39–0.48) |
| Centre of mass of the whole sledge, height | 0.33 m (0.28–0.42) | 0.345 m (0.29–0.41) |
| Lateral position | centred | centred |

`com_height` is the frame's own centre of mass, without the skis (`Sledge::build`), so the whole-sledge 0.34 m corresponds to about 0.375 m. The ballast's lateral position is adjustable on the real sledge (Mössner et al. 2006) and is not known for these runs.

**Runs at that geometry** (stance 0.43 m, `COM_H` 0.375 m):

| Run | μ_k | COM_LAT | Δ | Track time | Inner ski off |
|---|---|---|---|---|---|
| GS | 0.04 | 0.5 | 2.59 m | −14 % | 6.0 s at 10.8 m/s |
| CA | 0.04 | 0.5 | 10.78 m | −13 % | 5.0 s at 7.3 m/s |
| CA | 0.04 | 0.6 | 8.06 m | −17 % | 6.0 s at 8.2 m/s |
| CA | 0.07 | 0.5 | 6.35 m | −1 % | 6.5 s at 6.5 m/s |

A run at stance 0.39 m with `COM_H` 0.30 m, which is more stable than both estimates, gave Δ 3.06 / 4.89 m for GS (μ_k 0.04 / 0.08) and 11.36 / 6.17 m for CA (0.04 / 0.07).

**What the bench builds and what the figures show.**
- **The ankles.** The figures and the bench agree. The frame stands upright to the slope and each ski is held at the edge angle in its binding: the angled feet of the 2006 render and photo. The 2014 line drawing shows the skis flat under the legs, which can only edge if the frame leans 35°. On a plane, that would hold the inner ski about 0.25 m off the snow.
- **Where the skis bite.** The bench measures stance between the ski centrelines. The edged skis bite about 2.7 cm inward of them, so relative to the support the centre of mass sits 2.7 cm toward the outside of the turn. The tipping limit falls from about 0.62 g to about 0.55 g.
  - Whether the real feet offset the ski to compensate cannot be read from the figures.
  - `COM_LAT` 0.6 (+4.3 cm inward) covers this: the tipping comes a second later, but it still happens.

**Reading.**
- **Geometry is not the lever.** Any geometry in the photographic range moves the tipping by about a second and Δ by under a metre, except where the tipping moves.
- **The second half is too much lateral acceleration.** The sledge is too fast where friction is μ_k 0.04, and GS is too tight early. Nothing shows whether the real sledge stayed upright past the end of the measured track.
- **The gate is parked as a detector,** at the 0007 geometry, which is inside the photographic range. It is not tuned further.

**If it is reopened**, the cheap diagnostics are:
- four radii on one run: sidecut × cos θ, the loaded edge's shape, the groove's curvature, and the binding's path;
- a 2×2 crossover of the two skis on the two snows, at fixed speed, load and edge.

Together they would tell whether the early GS tightness is the ski's bend or the contact.

## Open 4: columns along the normal, scoped and not built (2026-12-12)
**What the law needs.** Take a column at plan (x, y) whose axis is the terrain's unit normal n there, under a face z = α + βx + γy with N_f = (−β, −γ, 1). Then:
- **Depth.** Its depth along n is δ_n = κ·dv, with κ = 1/(n·N_f) and dv the vertical depth. This is exact for the face plane.
- **Cross-section.** It is c²/n_z.
- **Forces.** The energy Σ (c²/n_z)·W(δ_n) gives vertex forces along N_f with the same barycentric map as now. The weights become κ/n_z, and the moment arms become X = x − δ_n·κ·n_x and Y = y − δ_n·κ·n_y. The extra term comes from κ's dependence on the face's slopes.
- **Crushing friction.** It acts on the load along n, p·c²/n_z. Its direction is across the edge in the tangent plane, (n × t)/|n × t|, and its gate is the face's slope relative to n.
- **Memory.** The raises and the swept patches go in normal depth. The swept ribbon's depth along n is (S − p)·n plus the tangent-plane correction, regularized in n·nn where today it is regularized in nn_z.
- **The flat case.** With n = ẑ all of this is today's law, so a flat world stays bit-identical.

**Why it is not built.**
- **Steep faces.** Every pass parametrizes a face as z over (x, y) and skips faces whose world normal points up. On a steep pitch with the edge set into the hill (a 40° slope and a 60° edge), the base face overhangs in world coordinates while it faces the snow along n. Those are the cases this item exists for, and a per-column κ cannot represent them.
- **Where the fix lives.** The fix is rasterizing in a snow frame (0014 Open 1): a frame per world or per region, with the column grid fixed in it. A per-column κ would then cover only the local deviations from that frame.
- **The cost.** The frozen moments would need about 20 sums instead of 9 to stay exact, or every column would go through the dual path.
- **The game thread** carries its own version under its departure ledger (0018).

**Measured meanwhile:**
- On the sledge (13°, 35° edges), tilting the terrain under vertical columns instead of tilting gravity moves Δ by 0.07–0.17 m and the time by 1–3 % (Open 7 above).
- A world on one mean pitch is exact today: tilt gravity by the pitch, and let the terrain carry only the deviations from it.
- **Standing (2026-12-15):** [0024](0024-columns-on-steep-terrain.md) answers "Steep faces" without a snow frame. Each element computes its contact in a frame rotated to the local normal, and finds its columns by projecting its faces along that normal onto the plan grid, so a face that overhangs in world coordinates is an ordinary face there.

## Open
- The 65° residual against tan θ.
- The disturbed 0.25 ms stiff-reload run.
- The free-run caps of 0010 (Stuben 0.79 / 0.97 / 1.02 at 45 / 55 / 65°) were not re-read at converged steps.
