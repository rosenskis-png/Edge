# 0017: The skier: legs, then balance

**Status:** stage 1 (legs) built 2026-12-10. A first stage-2 attempt (balance) is parked unfinished: see "Stage 2: first attempt (parked)". The user will build the skier afresh in a separate thread; this record stays as history and as a list of lessons. The carriage path is unchanged: golden's three digests are identical, and a fourth, a skier run, joins them.

## Context
- **Earlier findings.** Watching the replays (0015, 0016), the crashes after the airs and the hop of a held hockey stop look like what a body that does not absorb would do. HANDOFF Open 2 said so: the carriage is rigid and holds its roll exactly, and landing feel cannot be judged without legs.
- **The user's direction (2026-12-10).**
  - Build the skier's legs and balance.
  - Drop the "inner ear, nervous system" layer. Realism is for ski on snow. The body should help the player ski like an expert and feel responsive but realistic.
  - The intended controls (a PS5 pad) are recorded in `docs/controls.md` for reference. They are not built.

## Choice
- **The line between game and physics.**
  - The skier's brain sees the whole state, with no delay and no noise, and its gains are tuned for play.
  - The body acts on the skis only through internal forces: the legs between the body and the boots, equal and opposite, collinear where they are a force pair. In the game, gravity and the snow are the only forces that move the skier as a whole. On the bench, the drive is still a bench device.
  - The body's values are game feel. `constants.md` lists them as such; they are not provenance items.
- **The body (`bench/src/corner.rs`, `Corner::build_skier`; `SkierSpec`).**
  - A rigid body (pelvis and above): 72.6 kg of an 86 kg skier (43 kg per ski, as on the carriage). Box inertia 0.25 × 0.35 × 0.9 m.
  - Its centre is 0.15 m above hips that sit 0.09 m either side of its centre line.
  - A 6.7 kg boot (boot, foot and shank) on each ski, held by the existing toe and heel bindings. Neutral legs are 0.70 m from hip to ankle.
- **A leg (`core/src/skier.rs`).** An actuated 6-DOF joint between the body and one boot, an impedance toward a target pose of the ankle in the body's frame:
  - **Strength.** Each axis is limited smoothly, s/√(1 + (s/lim)²).
  - **Push along the leg** is scaled by a force–velocity factor 1 + ż/v₀, held between 0.05 and 1.6 (eccentric). The scale is after Samozino et al. (2012): F₀ ≈ 30 N/kg for both legs, v₀ ≈ 3 m/s.
  - **Pull** (lifting the boot) is at most 300 N.
  - **Preload.** The leg holds its share of the body's weight, so a soft leg keeps its length.
  - **Skeleton.** Stops on the hip–ankle distance at 0.35 m (full squat) and 0.86 m (straight), with quadratic onset.
- **Leg modes (the right stick, `LegMode`).**

  | Mode | Hip–ankle target | Stiffness along the leg | Damping |
  |---|---|---|---|
  | Absorb (untouched) | 0.70 m | 6 kN/m | 1 kN·s/m |
  | Stiff (held up) | 0.80 m | 30 kN/m | 2 kN·s/m |
  | Tuck (held down) | 0.50 m | 6 kN/m | 1 kN·s/m |
  | Extend (the jump) | 0.86 m | 30 kN/m | 0 |

  A jump is Tuck, then Extend, then Absorb for the landing. The height comes from how fast the legs extend against their force–velocity limit. No impulse is scripted.
- **Stage 1 keeps the bench's roll spring.**
  - The drive acts on the body. Its roll spring still holds the body's roll, and so the edge, from outside the skier. Stage 2 removes it.
  - In held hockey stops, the yaw lock holds the body. The skis follow through the legs' yaw stiffness (100 N·m at most per leg).
- **In perfsuite and the viewer.**
  - `SET=skier` runs 10 skier scenarios, read against the catalogue like the free set. `SET=all` includes them.
  - `SKIER=absorb|stiff|tuck` puts a skier on any scenario.
  - The recorder writes hip and ankle per leg, and the viewer draws the body, legs and boots.
  - A set check reads catalogue 11.13 across the 0.4 m kicker runs.
- **Golden.** A fourth digest, `skier-tuck-8ms-0.2s`, guards the legs bit for bit.

## Results (2026-12-10)
Skier against the carriage with the same two skis 0.25 m apart (`PAIR=0.25`), Stuben, free running (gravity, the snow and the bench's edge hold):

| Run | Pair carriage | Skier, absorbing |
|---|---|---|
| Straight, 15°, from 10 m/s | μ 0.040 | μ 0.040 |
| Carve on the flat, 35°, 8 m/s | R_path 22.8 m | 23.9 m |
| Held hockey stop, 30°, 15 m/s | stops in 2.43 s; load peaks at 1.7 W | 2.44 s (0.63 g); 1.2 W |
| 1.5 m crest (r 6.9 m) at 6 m/s | stays on | stays on |
| Same crest at 11 m/s | 0.60 s off the snow; 3.1 W | 0.16 s; 2.7 W |
| 1 m dip at 7 m/s | 1.6 W | 1.64 W (expected 1.66) |
| 0.4 m kicker (3 m wide) at 20 m/s | 2.16 s off the snow; 8.1 W | 0.67 s; 4.2 W |
| Same kicker, stiff legs | n/a | 1.87 s; 6.4 W; then spins round (176°) |
| Jump on the flat at 10 m/s (Tuck, Extend at 1 s) | n/a | 0.40 s off the snow; 2.8 W on landing |
| Standing (sinkage) | 0.10 mm (one ski) | 0.08 mm |

- Loads are peaks over 0.1 s, in units of the weight W. "Off the snow" counts every interval with the load under 1 % of W, bounces included.
- All 7 catalogue checks on skier scenarios pass: 3.01, S7, 3.11, 3.36, 10.05 twice, and 10.06.
- **Cost (times real time on this VM, skier against pair):**
  - straight 3.8 / 4.0;
  - carve 1.45 / 1.29;
  - hockey stop 3.7 / 3.4;
  - crests 7.2 / 7.7 and 7.8 / 8.5;
  - dip 7.1 / 7.1;
  - kicker 7.5 / 3.3.

  The legs add no measurable cost per step. The skier's kicker costs more because it stays on the snow while the carriage flies. The stiff landing takes 2092 step retries (20× real time).

## Readings
1. **The legs carry the body and add nothing to the snow.** Glide, the carve, the dip and the standing sinkage match the carriage, so stage 1 changes no snow reading.
2. **The legs absorb the way the catalogue says an absorbing skier does.**
   - Over the 0.4 m kicker, the soft legs take up most of the kick (0.35 m of travel to the squat stop). The skier leaves lower and flies a third as long, landing at half the load. This is catalogue 11.13 (pre-jump): "the skis leave earlier and lower, so the skier flies shorter and less high".
   - Over the 11 m/s crest, the legs extend to keep the skis on the snow.
   - Because absorbing is the default (the untouched stick), flying a kicker becomes a choice: the player pops with Extend (11.02).
3. **The hockey stop's hop is gone.** The peak load falls to 1.2 W, against 1.7 W on the pair carriage and 0–4.6 W at 8–10 Hz on one ski (0015), at the same braking rate. The chatter the carriage showed was the rigid body's.
4. **Stiff legs crash on the kicker.** They land at 6.4 W, then the skier spins round. With the roll held by the bench and the yaw free, something after the landing yaws the skis; this was not examined. It is the costliest run. Crash handling is a game question (0013).
   - **Standing (2026-12-15):** examined below ("The stiff landing, examined"). The crash is a forward fall, and is physics. The spin was the bench's roll hold, which reverses once the body pitches past 90°.
5. **The jump is modest and plausible.** 0.40 s in the air means about 2 m/s upward at takeoff and about 0.2 m of rise, with 14 kg of skis and boots on the feet. The height comes from the legs' power alone.

## Stage 2: balance (next)
- **Remove the bench's roll spring from the skier.** The edge comes from angulation (the legs' roll targets) and lean (where the body sits over the edges).
- **The lean.** About the edge the body is an inverted pendulum; it balances at tan φ = v²/(g·R).
  - The controller places the body by the hip offset. It runs a PD on the lean error against the measured specific force, with perfect state.
  - It limits the edge to what it can balance at the speed (catalogue 7.22). Too little edge drifts (7.21).
- **Checks.** 7.21–7.22, linked turns, and the four stick-and-trigger orders of `docs/controls.md` (3.34–3.37, 4.05) once the brain maps them.

## Stage 2: first attempt (parked 2026-12-10)
- **What is in the code.**
  - `skier::Balance` and `Sense`: a brain with perfect state that places the feet under the centre of mass along the snow force's line (PID on the offset) and sets the angulation from the edge asked for.
  - perfsuite `SKIER=balance`. It builds the body at the launch's balance lean, holds it with the roll spring through the settle, then lets go.
  - `BAL=kp,ki,kd,k_lean,d_lean[,tau,shift_mm,angulation_deg]` sets the gains, with open-loop probes. `BALTRACE=1` prints the brain's readings.
  - Nothing in the free or driven sets uses it; golden is unchanged.
- **What it found.** Standing balances. The free carve on the flat at 35° and 8 m/s falls outward within about 1 s in every variant tried, except one with an integral hip shift, which survives in a slow oscillation with the edge sagging to 3°. The lessons:
  1. An offset measured from the force-weighted centre of pressure tracks angular acceleration, not lean. Measure from a geometric support.
  2. The snow force's direction includes the legs' own pushes. Low-pass it, or compute the turn's demand from the motion.
  3. Angulation set as edge minus the measured lean leaves the body's roll free, which is positive feedback.
  4. The two skis' base resists only about ±8° of lean error (load × half the stance against M·g·L).
- **The user's reading (2026-12-10).** The ankle does not move in a ski boot: the shin is locked to the boot in roll, so the edge comes from the knees and hips, and the leg joint should not sit at the ankle. The starting hip and body angles are likely wrong too. The skier will be built in a new thread.

## The stiff landing, examined (2026-12-15)
- **The trace.** `BODYTRACE=1` (perfsuite) prints the body's height, tilt, spin and the world's energy after every step, and each leg's wrench. On 0022's snow:
  - The takeoff pitches the body forward at 0.84 rad/s (the absorbing skier: 0.22 rad/s). The tips drop over the crest while the tails are still on the ramp, and stiff legs pass that pitch to the body. The rate holds through the flight.
  - The skis land at about 1.0 s with the body pitched 42° forward (absorbing: 13°, and it recovers). The landing pitches it over at 4.5 rad/s: past 80° at 1.20 s and 90° at 1.24 s. The body has no contact with the snow, so nothing stops it.
  - At 1.274 s its spin jumps from 4.5 to 83 rad/s about the world x axis, and the total energy from 17.3 to 114 kJ within 10 ms. The leg wrenches stay near 2 kN and 1.6 kN·m, far too small for that.
- **The cause: the bench's hold.** The drive holds roll about the heading, the horizontal part of the body's x axis. That axis reverses as the body pitches through 90°, and the hold (k_r = 4·10⁵ N·m/rad on two skis) then acts on an error near 180°. It supplied the energy. The spin, the 1755 retries and the 24.5× real time followed. Reading 4's spin on the age-rule snow was very likely the same; that build was not re-run.
  - A fade of the hold past 60° of pitch did not cure it. At 97° it still left 14.5 % of k_r acting on the reversed axis, about 58 kN·m.
- **The change: the bench lets go of a fallen skier.** Once the body's up axis lies more than 80° (`FALL_TILT`) from the snow normal at the end of a step, the drive applies nothing for the rest of the run (`Drive::fallen`). Perfsuite then ends the run and adds "fell at" to the line. Continued past the fall instead, the total energy only falls (17.4 → 16.1 kJ over 1.8 s).
  - No upright run comes near 80°: the e65 carve tilts 65°. Golden, plain and threads, is identical. Every other skier and free line is unchanged, and the catalogue holds (skier 7/0, free 23/4).
- **The reading.** The crash is physics: stiff legs off a 0.4 m kicker at 20 m/s pitch the skier onto its nose. What the run reported after the landing was the hold's: the spin, 6.4 W and the 1.87 s off the snow (the skis thrown about). The run now reads 0.69 s off the snow, 4.6 W, fell at 1.20 s. It costs 7× real time with 4 retries.
  - Catalogue 11.13 still passes, but by 0.01 s: absorbing 0.68 s, stiff 0.69 s, the rigid carriage 2.08 s. Air is counted at the skis, and the stiff skier's pitched tips find the snow early. The body separates the two modes: it rises 0.77 m above its start absorbing and 0.94 m stiff.
- **Still open.** A fallen skier needs contact between the body and the snow, or the game ends the run (0013).
- **Standing (2026-12-15, [0023](0023-air-drag-on-the-skier.md)):** with air drag on the skier, the stiff skier leaves the lip turning at 0.66 rad/s, lands pitched 31° forward and falls at 1.25 s; absorbing lands at 3°. With the drag put on the body, 0.15 m above the centre of mass, the stiff skier landed: the fall is marginal.

## Open
1. The stiff landing's spin (Reading 4). **Standing (2026-12-15):** found, the bench's hold ("The stiff landing, examined").
2. `RETRYLOG=1` panics on the stiff landing. Its repeat of a failed step, run with diagnostics on, succeeded where the step had failed, so the diagnostic pass is not side-effect free there. The step results themselves are unaffected and golden is identical.
   - **Standing (2026-12-15):** fixed. The failures were `Strayed` (the accepted pose 9–13 mm from the guess, 0010's split rule), and the repeat ran with the split flag cleared. So straying could not fail it, and it accepted the step before the split ran from the advanced state. The repeat now runs as the attempt did. With `RETRYLOG=1` the stiff run prints its three retries, and its line matches the run without it. Normal runs never take that path (golden identical).
3. The legs' yaw strength (100 N·m) and the pivot under load: `docs/controls.md`, "What the physics will push back on".
4. The body is one rigid body: there is no upper body or arms to counter-rotate. Game feel decides whether to split it.
