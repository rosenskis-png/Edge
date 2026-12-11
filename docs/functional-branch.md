# The functional-game branch (`claude/functional-game`)

The question this branch asks: what if we made a functioning game that's as close to real as possible, but more willing to give up accuracy to be functional? It is kept apart from `main`. Every departure from the README Principles is listed here, so it can be judged or undone.

## Departures

1. **Upright assist** (`play/src/session.rs`, `Upright`). This is a torque on the trunk toward the body line the rider wants (k 30 kN·m/rad, c 3 kN·m·s/rad). It also softly holds the trunk's heading to the skis' mean heading (3 kN·m/rad). It breaks Principle 1: an assist on the body, not a muscle. Without the heading hold the trunk's yaw was free. It drifted against the skis, the leg targets (in the trunk frame) twisted the boots, and the skier pitched over within 2–3 s of the first turn.
2. **The body line from the trunk's path, not the felt foot force** (`rider/src/lib.rs`). The body line is the snow normal, leaned by the turn's sideways acceleration (balance in a steady turn), plus the commanded lean (8° at full tip). The acceleration comes from the trunk's velocity, filtered over 0.3 s. Following the felt foot force (filtered over 30 ms after a 50 ms delay) fed the snow's chatter back into the lean. Edges swung 0–54° at a ~1 s period under constant tip; with this they hold 33–41°.
3. **Legs.** Damping is about twice the stiffness ratio before (c 3.5 kN·s/m against k 25 kN/m), and the caps are higher (lateral 1.5 BW, vertical 4 BW). The rider's voluntary movements follow over 0.15 s (was 0.08 s).
4. **Fidelity** (`Fidelity`, overridable by env: CELL, RING, ELEM, STATION in mm, TOL, H in ms): 6 mm cells, 0.5 m ski elements, 0.15 m stations, fixed 4 ms step, velocity tolerance 1e-3 m/s (was 1e-5). The 6 mm cell matters mostly at landings, where a flat ski touches 1,300–3,000 columns against ~150–200 in a carve; at 4 mm the worst 0.25 s window natively was 1.7–2.1×, at 6 mm 1.2–1.5×. Before the effort levels, mean RT was about 1.6–2.4 natively on one VM thread in turns (~1 when running straight). The cost is then mostly column contact (~60%) and terrain height lookups inside it (~19%), so a coarser cell no longer helps. Larger steps raised the Newton iterations in turns and cost as much as they saved.
5. **Solver effort and a governor** (`core/src/world.rs` `NewtonSettings`, all off by default so `main`'s physics and the golden digests are untouched; `Session::set_effort`, `clients/play/worker.js`).
   - **Effort levels** (`EFFORT`): a step is accepted after 6, 4 or 3 Newton iterations once its full correction is under 0.05, 1 or 3 m/s. A stalled iterate within that bound is accepted too, instead of being split and retried.
   - **Governor:** the worker measures the physics' own load (step wall time over game time, every 0.25 s of game). It starts at the cheapest level (2) and spends headroom on accuracy only: it moves to more effort below 0.35× load, and back above 0.8×.
   - **Pacing:** the worker also paces game time to the wall clock. Before, it stepped as fast as it could.
   - **Why:** in turns, Newton spends ~10 iterations in a rough phase before it converges fast, against the non-smooth snow (measured by trace). The worst stretches were retries of steps that had essentially converged, with corrections of 1e-5 to 0.2 m/s crawling against a small kink in the ski beam term.
   - **The floor:** fewer iterations are not cheaper. At 2 per step, mean RT over 24 s of linked turns was 1.55 against 0.79 at 3, because early-accepted steps make the next ones harder; a governor that could reach 2 spent most of its time there and gained nothing. One iteration alone (linearly implicit) is unstable: the skis sank through the snow within 0.15 s.
6. **Frozen column lists reused within 0.3 mm** of their recording pose, with a 1 mm depth margin (`set_freeze`; defaults 10 µm and 40 µm). Before, nearly every line-search trial re-rasterized the ski against the snow, and those passes cost 2.5× the Jacobian's. Mean cost fell about 25% (0.81 → 0.62 RT natively in linked turns), with the same edges and speeds to a degree or so.
7. **Trust region** (`NewtonSettings::max_move`, `max_turn`: 5 cm and 0.3 rad per trial in the game). A wild line-search trial could pose a ski element so its plan triangles spanned square metres. The contact then rasterized millions of 4 mm columns: one trial allocated over 1 GB and stalled the step. This was the out-of-memory kills seen on long runs.
8. **Wet points on curved terrain** (`core/src/ski/columns.rs`). On a height field, the "where it will stand next" region took every vertex of the element, and shifted it by a ring's last committed motion even when that was stale after an air. It now counts only vertices below the surface plus 3 cm, and ignores a motion over 0.5 m. Affine terrain is unchanged.
9. **A fall** needs the trunk to be down (on the snow, or tipped past 80°) for 0.4 s on end, so a hard landing that folds the legs for a moment does not end the run.

## Terrain

`play/src/terrain.rs` is now an open big-mountain face, 2400 × 600 m at 2 m spacing:
- a gentle start (8–12°), then 15–18° and 21–25° pitches to find your feet on (launch speed 3 m/s), before the fall line runs 26–44° with benches;
- bowls, and spines and gullies;
- rounded rock bands of 5–14 m (50–60° faces);
- couloirs with walls;
- pillows.

Rock bands are shaped so the field's curvature bound stays about 0.65 /m: the contact uses that bound as a culling margin everywhere. For seed 7, 72% of the face is over 30°. `cargo run --release -p edge-play --example hillshade > h.pgm` draws it.

## Measured (headless, `play/examples/run.rs`, seed 1)

- **No input:** stands, runs straight to 39 m/s, and takes a big air off a rock band at ~10 s, upright through it.
- **Linked turns** (±0.7 tip every 1.6 s), first pitch: clean, with edges ±33–43° and both skis loaded. On the steep face it fell at 11.6 s, landing from an air; the fall rule was changed after that run.

## Cost after the effort work (seed 1, 30 s runs, one thread)

| | linked turns | no input (airs off bands) | held carve |
|---|---|---|---|
| native, level 2 fixed: mean / worst 0.25 s window | 0.60 / 1.51 | 0.49 / 1.18 | n/a |
| wasm under V8 (Node), with the governor: mean / worst | 0.94 / 2.34 | 0.74 / 2.39 | 0.97 / 1.53 |

V8 runs the wasm at about 1.6× native cost on this VM. The remaining overruns are landings, where corrections stay above the bound for 8–17 iterations. A looser second tier for those (5× the bound after twice the iterations) made it worse: 71 retries in 30 s of linked turns, against 2. A real iPhone was not measured; the HUD's effort figure and the recorder show what it does.

Also tried and dropped:
- larger steps (6–8 ms) gave mean 0.7–0.9 with worst windows 2.4–12;
- not extrapolating the velocity guess gained ~10%;
- a looser line-search curvature condition (0.6, 0.9) gained nothing;
- skipping the line search (trust-region steps only) diverged at launch.

## Flight build (branch `claude/flight-game`, 2026-12-10)

A playable build with a simplified version of the intended PS5 scheme. It sits on this branch's departures and adds four more:

- **Controls.**
  - Right stick: lean left or right (`tip`), and weight fore and aft. Stick up puts the weight forward, so `fore_aft` is sent negated.
  - Left stick: skid left or right (`rotary`), and up to stand or down to tuck (`flex`).
  - The browser Gamepad API (standard mapping, so a PS5 pad works) and the touch sticks map the same way. Options or the touchpad button restarts.
- **Skid.** The upright assist now holds the trunk's heading to its direction of travel along the snow, when it moves faster than 2 m/s, instead of to the skis' heading. `rotary` turns the feet up to 90° against the trunk, so the left stick sets the skis' angle to the motion, up to 90°. The leg yaw stiffness and cap were raised (1.5e3 to 3e3 N·m/rad, 60 to 300 N·m) to hold the skis across the motion.
- **Body line from the whole felt force.** The rider's wanted body line is now the full specific force a − g, both across and along the motion. Before, it used only the sideways acceleration against the normal's share of g. So a braking skid leans the body back and a traverse stands it plumb, with the edges into the hill. The along-motion lean is clamped at ±0.6 rad and the cross lean at ±1.05 rad.
- **Tuck drag.** ½ρC_dA scales linearly from 0.25 kg/m standing to 0.125 kg/m in a full tuck. That is C_dA of about 0.5 m² standing and 0.25 m² tucked, the usual range for a tuck in the literature; the tuck value is not separately sourced here.

Measured headless (seed 1, launch at 12 m/s; `CMD=tip,fore_aft,flex,rotary run cmd`):

| Run | Result |
|---|---|
| Skid alone, 90° with a flat base | Glides; speed keeps rising. With no edge there is nothing to brake on. |
| Skid 0.5 with tip 0.4 | Brakes from 12 to 0.5 m/s in about 2 s (≈ 5 m/s²) at a 50° edge. |
| Skid 1 with tip 0.6 | A hard, chattering hockey stop. The skis leave the snow between hits and over-rotate past 90°. It stays up. |
| Linked turns | Clean, with edges up to 62°. |

Browser (headless Chromium, this VM): no console errors, and the phone meter reads 0.78× real time.

### Flight build, second pass (2026-12-10)

- **Real time is a ceiling.** The worker used to catch up a lag of up to 0.1 s by running fast. It now lets go of any lag over 0.02 s, so game time never runs faster than the wall clock, though it can fall behind. Headless Chromium measured 0.95–0.97 game seconds per wall second. The HUD shows the game speed: 1.00×, or the lagging rate.
- **The mountain is a peak.** `terrain::generate` now builds a 1300 m square field with the summit at its centre, and the run starts on the summit. Its features:
  - A radial pitch profile: a rounded top (0–7°), a blue shoulder, a red pitch, then random pitches of 18–42° with benches, a runout, and a lip at the edge that turns the skier back.
  - Aspect: some sides are up to ±20% steeper than others.
  - Big ridges and bowls from θ harmonics 3–7, whose height grows with r.
  - Spines, rolls and undulation, as plane waves in random directions.
  - Ten arcs of rock band, seven radial couloirs, and pillows.

  For seed 7, the steepest point is 66.6°, 59% of the ring at 150–520 m is over 30°, and the curvature bound is 0.69 /m. The trees grow below a line 130 m under the summit.
- **Skating** (an assist, like the upright one). Alternate quick taps of the two thumbs push off alternate feet (gamepad L1/R1 or the stick clicks; keys Q/E). Each push is a force on the trunk along the skis, angled 25% away from the pushing foot. It rises and falls as sin² over 0.35 s, peaks at 420 N, fades linearly to nothing at 9 m/s, and acts only on the snow. A push off the same foot twice is taken only after 1 s.
  - From the summit at 0.5 m/s with no input, the skier stays put.
  - Pushing every 0.5 s takes it to 1.35 m/s in 1 s and 3 m/s in 3.6 s, and then the slope takes over.
- **Skid, softer.**
  - The left stick is squared, so half stick asks for 22°, not 45°.
  - The feet turn with a 0.35 s time constant, against 0.15 s for the lean.
  - The leg's yaw stiffness and torque limit are back to the prototype's (1.5e3 N·m/rad, 60 N·m).

  The torque limit hardly matters on a flat ski: a sliding flat ski resists pivoting very little, so at full stick it still reaches 90° in about 0.4 s (12 m/s, tip 0). On edge, the snow holds it: a 0.6 tip with stick 0.3 settles at a 25° skid and carves down to 4 m/s. Because the body line now follows the whole felt force, a skid at tip 0 brakes and leans the body back, and the edge then builds to about 28°. At full stick it stops from 12 m/s in about 2 s.
- **Camera.** It follows the direction of travel above 2 m/s, so a skid doesn't swing it round.

### Flight build, third pass (2026-12-10)

- **Levels.** `terrain::generate(seed, level)` builds one of six levels. The open peak is level 0. Levels 1–5 are runs down +x, 300–420 m wide and 800–900 m long, between rising sides. They are a quarter of the peak's size or less, so they are cheap to draw.

  | Level | Character | Steepest | Curvature bound | Trees |
  |---|---|---|---|---|
  | Rocky summit | Narrow summit, 35–40° through rock knobs 1.5–4 m high, then an open bowl | 65° | 0.52 | 549 |
  | Tree run | 29–36° glades; tree density follows a slow wave, so gaps open and close | 63° | 0.51 | 5202 |
  | Cliff bands | 31–37° with nine rock bands of 5–14 m | 68° | 0.65 | 460 |
  | The chute | A 44–47° couloir, 9–22 m half-width, between 14 m rock walls for 375 m, then the apron | 68° | 0.61 | 614 |
  | Ridge line | A crest rounded at κ 0.28 /m, 50° faces to 35 m either side, gendarmes on the crest | 74° | 0.71 | 352 |

  The figures are for seed 3; the steepest values include rock. Trees come from the physics side. Running into a trunk counts as a fall: the trunk within 0.45 m of a tree's axis. The client draws the trees as instanced meshes, with a trunk and three snowy tiers.
- **Soft landing** (a cheat, as asked). After 0.15 s in the air, in the step before a ski node comes within 8 cm plus 2.5 steps of closing speed of the snow, every body's velocity into the snow is cut to 15% and its spin to 30%. Speed along the snow is kept, and the integrator's history is reset.
  - Measured on Cliff bands, seed 1, no input, 20 s, airs at 30–40 m/s. Before: worst 0.25 s window 3.35× real time, 62 steps over 4×, the slowest 28×, with 20–40 Newton iterations and split solves at every touchdown. After: 1.72×, 20 steps, the slowest 9×. Mean 0.65 to 0.48.
- **The turn.** Leaning now also steers the skis into the turn: `rotary` += 0.2 × `tip`, a carve with some skid.
  - Holding the left thumb against the lean takes that skid away, and fully against it gives a pure carve. The left thumb toward the lean adds skid, with a squared response.
  - Measured (Cliff bands, 12 m/s, tip 0.7 held): a pure carve accelerates from 12 to 18.8 m/s in 3.5 s. With 0.15 added it skids 10–14° and holds about 14 m/s. With 0.25 it skids 28° and slows to 9 m/s.
- **Graphics.**
  - The terrain is drawn in 48×48-cell chunks, so what is off camera is culled. Its shading is baked per vertex: blue in hollows (curvature over ±6 m), brighter on crests, by sun facing, and grey rock with height strata above 39–47°, dusted on ledges.
  - The trees are new, and the far ranges are two rings with snow tops. The fog is closer and the sky fill is brighter.
  - Snow spray comes off loaded skis, by sideways slide, load and speed: 900 points.
  - The chase camera is lower and closer, at 5.2 m behind and 2.1 m up.
- **First person.** The View button (△ on the pad, V on the keys) puts the camera at the eyes, 0.62 m up the trunk, smoothed at 40 ms. It looks along the direction of travel to a point 14 m ahead near the snow, with a quarter of the body's lean in the horizon.
- **Lag spikes.** These are kept on the device, up to 30, with Copy and Clear in the menu. Two kinds are recorded:
  - A *physics* spike is a step over 25 ms and over 6× its game time. It keeps 0.5 s of steps on either side and a guessed cause: landing, split or retried solve, many Newton iterations, many contact columns, or slow step.
  - A *render* spike is a drawn frame over 150 ms, with its draw calls and triangles.

Headless Chromium, with no GPU, ran every level without errors. The game speed there is set by software rendering competing with the physics on 4 cores. The physics itself measured 0.07–0.25× of the target desktop's real-time budget. It has not been measured on a phone.

### Flight build, fourth pass: terrain with consequence (2026-12-10)

Asked for after the critique: "it's all way too soft". Levels 1 and 3–7 are rebuilt in `play/src/levels.rs` on a 1 m grid, each with several lines of different size and danger, and two levels are new (Spine wall, Hanging face).

- **Rock is a material, not paint.** Each control point carries a code: 0 snow, 1 rock, 2 a cornice or crevasse face. The run ends when the trunk comes within 0.7 m of a non-snow point, or above 2 m/s when any ski node comes within 0.15 m of one. Trees are now checked here too.
  - The physics' contact is unchanged: rock is snow-contact geometry with a deadly code. That is a game rule, not physics.
  - Two masks come out of the generator. The one that kills uses a minmod slope (steep on both sides), so a lip or a wall's foot can be skied and only the face kills. The other uses the central slope; it keeps lips and wall feet out of the snow the curvature bound is taken over.
  - Rock is roughened with 7 waves of 2.5–11 m, faded in over 1–4 m from snow, so the snow stays smooth.
- **A curvature bound per level, over snow only.** `HeightField::with_curvature_bound` (core) overrides the global bound with one taken over control points whose 3×3 neighbourhood is all snow. Walls, lips and cliffs no longer force the snow to be round. The bound must stay under 1.6 /m (test `levels_build_within_the_curvature_bound`):

  | Level | Lines | Steepest | Snow bound | Rock |
  |---|---|---|---|---|
  | Summit block | the Ramp (10–18 m), the Needle (3–5 m, 3 m cornice, 4 m rock step), the Minefield (18–32 m, 18 rock blocks) | 80° | 0.98 | 33% |
  | Cliff bands | three bands; segments of 0 (a 16 m sneak), 4, 7, 12, 18 and 30 m, shuffled per band | 87° | 0.91 | 11% |
  | Couloirs | the Funnel (22–33 m, roll-in), the Dogleg (11–14 m, 2.5 m cornice, a rock pillar), the Slot (4–6 m, 4.5 m cornice), the Hourglass (3 m choke, 1.5 m cornice, a 5 m rock step to air) | 86° | 1.31 | 31% |
  | Ridge line | a corniced crest (lee cornices 0–7 m, in runs), three windward chutes of 20, 7 and 5.6 m | 78° | 1.58 | 18% |
  | Spine wall | spines 15–18 m apart under a corniced crest with three gaps; a 12 m bergschrund with three snow bridges | 82° | 0.98 | 6% |
  | Hanging face | a 52–53° face over a 55 m cliff; two ways through, the Ledge (diagonal, 7–10 m) and the Keyhole (6–9 m) | 88° | 0.85 | 13% |

  Widths are snow widths read off the mask along each line (seed 1). The Tree run (2 m grid) and the open peak keep their generators; their rock is now coded from slopes over 52°.
- **Judged landings.** The soft-landing cheat still cuts the velocity into the snow, but the landing is judged first: impact (velocity into the snow) over 11 m/s, or over 7 m/s with the trunk or skis tilted over 25°, trunk over 50°, ski pitch over 40°, or skis over 50° across the motion above 4 m/s, ends the run.
- **Fall causes.** The banner names the cause: hit rock, off the edge (cornice face or crevasse), tree, landed too hard, or down.
- **A cost cheat for falls.**
  - **The rule.** A step that needs 24 or more solves, or 16 or more Newton iterations, while the trunk is tipped past 55° from the snow under the boots, ends the run. Both skis rolled past 80° also count as down (a hard carve is 60–70°).
  - **Measured, Spine wall.** At full lean at 5 m/s the skier tips onto its side. Before the rule, steps ran at 32 solves, the worst 0.25 s window was 19× real time, and the mean over the run was 3.3×. With the rule, the run ends at 5.7 s: the worst window is 1.38× and the mean 0.95×.
  - **Measured, Ridge line.** Off the crest, the worst window is 3.0×.
  - **Tuning.** A first version, tipped past 45° from the snow under the trunk, also ended a 39 m/s carve (edges 64°, 1.17 g) and a run at a cliff lip, where the snow under the trunk is the face below. Linked-turn runs on Open peak and Hanging face (14 s, 43 m/s) now end in no false fall.
- **Client.**
  - Rock and the deadly white faces are painted from the physics' own mask, softened over 3×3, with only a light dusting so rock never reads as snow.
  - Cornices are drawn as rounded white lips leaning over the drop. They are drawn only: the physics has the drop.
  - There are eight levels.
  - On screens under 760 px wide or 520 px tall, the HUD is compact: speed, game speed, and the level name at the bottom.
  - `#start=x,y,heading°` in the URL starts the first run at a spot, for looking at it.

Measured headless runs (`play/examples/run.rs`, seed 1, one thread, no steering unless named):

| Run | Result | Cost |
|---|---|---|
| Funnel | straight-lined to 43 m/s, launched off the apron's rollover, landed at 19 m/s impact (crash 5) | worst window 12× |
| Dogleg | straight into the dogleg wall at 32 m/s (rock) | worst 0.98× |
| Slot | over the 4.5 m cornice, landed (impact 1.5 m/s), drifted into the wall 12 m in (rock) | worst 1.02× |
| Hourglass | drifted into the wall at 23 m/s above the choke (rock) | worst 0.99× |
| Hanging face, linked turns | 14 s, no fall, 43 m/s | worst 3.0×, mean 0.99× |
| Spine wall, from the face | 12 s, no fall | worst 1.17× |
| Ridge line, Summit block | no fall in 12 s; the summit start stops against a line's wall if not steered | worst 1.08×, 1.48× |

The Funnel's worst window comes from a high-speed edge contact with the wall: the skis rolled to 65° at 40 m/s, before the landing. That case still costs.

Not done:
- No steered descent of each line was run headlessly; the lines were checked open by tracing the mask.
- Snow types per zone.
- The headless browser's game speed is not a phone's. On Spine wall it read 0.05×, before the cost cheat for falls.

### Flight build, fifth pass: rock, ragdoll, a GS and a jump park (2026-12-10)

- **Rock.** Rock no longer ends the run.
  - **No control.** While any ski node is within 0.15 m of rock, the commands are zeroed: no hold, no control.
  - **Scrape.** Friction of 0.4 of the weight on the rock acts against the motion along the snow, at the boots.
  - **Knocked down (crash 2).** Touching rock steeper than 50° at over 2 m/s, or slowing by more than 25 m/s² along the motion while on rock. These are game rules, not physics.
- **Ragdoll (client only).** After any fall, the physics run ends as before. The client then throws a particle ragdoll:
  - It has a 7-point rigid torso, knees, feet, and each ski's tip and tail.
  - It starts from the trunk's velocity and spin, which the frame header now carries.
  - It collides with the height field: friction 0.32 on snow and 0.6 on rock.
  - A ski releases on an impact over 4 m/s.
  - The camera goes to a smoothed third person, from first person too.
  - The fall banner shows once the body has been still for 0.8 s, or 8 s in.
  - It is drawn only: no physics term, and nothing it does feeds back.
- **Winter games theme.** The theme is original: "Edge Winter Games 2027" with a snowflake mark. There are no Olympic rings or marks.
- **Giant slalom** (`play/src/events.rs`).
  - 1320 × 300 m on a 2 m grid, on hard snow (pack 4).
  - 41 gates, 24–29 m apart (32–36 m at a delay), set 3.5–6.5 m off the fall line.
  - A 32° wall at 530 m.
  - Nets, start house, finish arch, stands, scoreboard.
  - The client times the start, two splits and the finish. A gate counts when the skier passes between its poles; the best time is kept in the browser.
- **Jump park.** 1260 × 230 m on a 1 m grid, on hard snow.
  - Two lines of tables. The medium line has 9, 12 and 15 m decks with 18–22° takeoffs. The competition line has 18, 22 and 26 m decks with 24–28° takeoffs. All have 30–33° landings.
  - A 34 m big air with a 30° takeoff and a 35° landing.
  - Each landing's length is solved so it returns to the base slope.
  - Speed signs give the takeoff speed that lands a third of the way down the landing. This is a point mass with the skier's drag, found by bisection: 9 m deck 56 km/h, 12 m 59, 15 m 63, 18 m 66, 22 m 70, 26 m 74, 34 m 83.
- **Rider in the air** (`rider/src/lib.rs`).
  - **The fault.** In the air the felt force is drag alone, about 0.1 g. Leaning into it, over the 1 m/s² floor, stood the body plumb, so every table landed at impact 8.4 m/s with the skis pitched 38° to the 33° landing (crash 5). `fore_aft` changed nothing: 38.2–38.3° for every value.
  - **The change.** In the air, the body line is now the snow's normal under the feet, the landing a skier looks at. It is leaned by `tip` and by `fore_aft` (0.35 rad at full).
  - **Status.** It acts through the existing upright assist, so it is the same departure, not a new one.
- **Graphics.**
  - A sky dome; a 9 km ring of ridged far mountains with forest; sun shadows baked from the terrain (soft); ambient occlusion from curvature.
  - Granite colour in linear values. Before, sRGB values made it read pale grey.
  - A wind-ripple and sastrugi normal map at two scales, damped on rock and on groomed snow. Before, its slopes were about 1°.
  - Bluish sky light in the shadows.
- **Home Screen app, offline (iPhone).** iOS does not run a saved page from Files, so `edge-offline.html` does not help there. Instead, `sw.js` (a service worker, cache first, its stamp a hash of the build), a web manifest and icons make the page installable. Opened once online over HTTPS and added to the Home Screen, it plays with no network. The page registers the worker only when it is not framed, so the artifact is unaffected. Checked in headless Chromium at a phone viewport: 11 files cached after one visit, then offline the page reloads and runs at 1.00×.
- **Offline.** `clients/play/offline.py` packs `dist` into one file, `edge-offline.html` (3.0 MB). The modules go in an import map as `data:` URLs, the worker in a blob, the WebAssembly in base64, and the web font is dropped. Checked from `file://` in headless Chromium with the network off: no requests, no errors, the GS clock runs at 1.00×.

Measured headless runs (`play/examples/run.rs`, seed 1, one thread):

| Run | Result | Cost |
|---|---|---|
| Park, competition line, straight, no input | all three tables landed (flights of 2.5–4 s), no fall in 45 s | worst 1.68×, mean 0.42× |
| Same, half weight back held | all landed | worst 1.07× |
| Same, half weight forward held | over-rotated on the 26 m table: impact 7.6 m/s, pitch 35° (crash 5) | worst 1.12× |
| Park, medium line, straight | all three landed, no fall in 45 s | worst 1.29× |
| Park, big air from 885 m | landed (2 s flight at 66 km/h, under the 83 km/h sweet speed) | worst 1.12× |
| GS, linked turns | no fall in 25 s | worst 2.91×, mean 0.97× |
| Hanging face, linked turns | no fall in 14 s, 44 m/s | worst 1.80× |
| Cliff bands, straight | off a band, impact 11.1 m/s (crash 5) | worst 1.18× |

- The core is untouched in this pass: golden is identical.
- In the headless browser (software GL, about 6 frames/s), the ragdoll runs slower than real time, since its step is capped at 0.1 s a frame. A fall into the Couloirs slot slid for the 8 s cap and then showed "Landed too hard".

Not done:
- No steered GS run against the gates headlessly.
- The ragdoll is not physics.
- The frame rate on real hardware is not measured here.

### Flight build: what the prototype found (2026-12-10)

This build was an exercise to find problems that the coding before it had missed. The final game is meant to drop the simplifications. Below are the ski and snow findings that were not expected, then what an iPhone session showed.

**Findings on ski, snow and rider physics**

1. **Balance was the missing physics, not the snow.**
   - The ski–snow contact behaved like skiing from the first run: carves, skids, chatter and airs.
   - The rider could not stay up without help. This branch needed an upright torque on the trunk, plus a soft hold on its heading. Without the heading hold, the trunk's yaw drifted against the skis, the leg targets twisted the boots, and the skier pitched over within 2–3 s of the first turn.
   - The final game needs a balance controller that works through the legs (decision 0017). The largest gap is there.
2. **The felt foot force is the wrong thing to balance on, both on the snow and in the air.**
   - *On the snow:* following it, 50 ms late and filtered over 30 ms, fed the snow's chatter back into the lean. The edges swung 0–54° at about a 1 s period under a constant command: a delayed loop closed through the contact.
   - *In the air:* the felt force is drag alone, about 0.1 g. Leaning into it stood the body plumb over a 33° landing, so every table was unlandable.
   - Real skiers set the body line from the terrain they see ahead and from the vestibular sense, and they anticipate. The final rider's balance target needs that feed-forward from the terrain, not only proprioception.
3. **A discrete mode switch in the rider is a hazard of its own.** The iPhone spikes showed this; see below.
   - The rider's "airborne" flag comes from the delayed, filtered felt force, so it lags the real contact by about 0.1 s.
   - On the Hanging face it missed short hops. The rider used its on-snow rule in the air and its air rule at the touchdown. The two rules' targets were 20–30° apart, the on-snow one at its 60° clamp, standing the body plumb on a 53° face.
   - The upright torque then yanked the body toward each target in turn, at up to ~450°/s. Each change of target split steps even with nothing touching.
   - Lesson: blend the targets continuously, by the contact's own state, never by a lagged threshold.
4. **A flat ski hardly resists pivoting or sliding.**
   - A 90° skid on a flat base glides and keeps speeding up. Braking comes only from the edge.
   - At full stick the leg's 60 N·m limit still turns a flat ski 90° in about 0.4 s.
   - This is correct physics, but it surprised the game design: "skid to slow" has to mean "skid on edge". A hard hockey stop chatters, with the skis leaving the snow between hits, as real ones do.
5. **Landings, not turns, set the cost, and set it at the moment of touchdown.**
   - A flat ski at touchdown meets 1,300–3,000 columns, against 150–200 in a carve. The bounces of a real touchdown took 20–40 Newton iterations and split steps each.
   - This branch hides that with the soft-landing cheat. The final game cannot. It needs a touchdown the integrator can follow: locating the contact event, or a smaller step only there.
   - It also needs the snow's real compliance under impact. Snow compacts over centimetres, which spreads the load over tens of milliseconds. A 4 ms step resolves a column that goes from 0 to 10 kN only coarsely.
6. **Newton against non-smooth snow.**
   - In turns Newton spends about 10 iterations in a rough phase before it converges.
   - Fewer iterations per step were not cheaper: early-accepted steps make the next ones harder.
   - A single iteration (linearly implicit) let the skis sink through the snow within 0.15 s.
   - A wild line-search trial could pose an element over square metres, which rasterised millions of columns and ran out of memory. The fix was a trust region of 5 cm and 0.3 rad per trial.
7. **Terrain geometry that a height field cannot hold.**
   - Cornices and overhangs are drawn only; the physics has just the drop.
   - Vertical rock is a very steep height field.
   - One global curvature bound forced the snow to be round wherever there were walls and lips, so the bound is now taken per level, over snow only.
   - The predicted contact region went stale after an air: the stored motion was from before take-off.
   - The final game needs real 3-D obstacle geometry, at least for rock and cornices, apart from the snow surface.
8. **Rock is not a material in the physics.**
   - In this build rock is snow-contact geometry carrying a code. Losing control on it, the scrape (0.4 of the weight) and the knock-down are game rules.
   - In the final game, rock should be a contact material: rigid, an edge cannot bite, with a friction of its own. The user's "zero control on rock" should then come out of the physics.
9. **Falls and landings are judged by thresholds** (impact speed, tilt, pitch, being down for 0.4 s, a cost-based fall). In the final game a fall should be the balance failing, not a rule.
10. **Determinism holds on the device.**
    - Three restarts of the Hanging face on an iPhone logged identical physics rows for t 0.59–1.59 s, before the inputs diverged.
    - The same touchdown cost the same each time: 11–13 ms at t 0.98 and 25–30 ms at t 1.09.

**An iPhone session, Hanging face (level 7), 17 physics spikes**

- **Normal running is within budget.** Steady steps take 1–4 ms of wall time for 4 ms of game time, about 0.25–1.0×.
- **Every spike was a split or retried solve.** There were two triggers:
  - **Touchdown.**
    - The column count goes from 0 to 100–400 in one step, and the loads reach 5–20 kN per ski within one or two steps.
    - The solve splits 5–10 times, costing 100–384 ms. The worst was 384 ms, 96× its step, landing at 34 m/s.
    - Many of these touchdowns follow flights of 0.15–0.25 s, so the soft-landing cheat should have fired, and the 10–20 g loads say it did not.
    - Not checked: the cheat measures the gap at the ski *nodes*, with the vertical gap times n_z. A ski rolled 40–60° on a 53° face touches with its edge first. This is the likely miss.
  - **A change of rider target in the air.**
    - These steps have no contact columns and need 2–4 solves, at 6–30 ms. They begin exactly where the lagged airborne flag flips (finding 3).
    - Lesser but frequent: 0.25 s at 2 solves each, during every hop.
- **A hop cycle.** On the face at 33–40 m/s the skier bounced at about 3 Hz for more than 10 s: about 0.1 s on the snow at 10–20 g, then 0.2–0.3 s in the air, with the edges going between 35° and 65°. The causes are findings 3 and 5 together. It is not skiing, and it is where most of the cost went.
- **Render spikes.**
  - Frames of 0.65–2.3 s came at the fall-and-restart transitions (game time 11–19 s). This is likely the level and ragdoll setup counted as a frame, not the drawing.
  - One "frame" of 617 s is the phone asleep or the app in the background. The recorder should skip hidden time.
  - The open peak draws 1.06–1.14 M triangles; that should be measured on the phone before it is trusted.

Not done: none of these is fixed on this branch. The soft-landing miss is an inference from the logs, not reproduced headlessly.

### Flight build: the user's play notes, and what they trace to (2026-12-10)

These are the user's notes after playing on an iPhone, each with its likely cause. Nothing here is fixed yet.

1. **"Leaning back keeps it faster; otherwise the skis seem to be below the snow."**
   - Not reproduced in a straight run. Open peak, seed 1, average piste, 15 s, `fore_aft` held at +0.5, 0 and −0.5 reached 10.96, 11.19 and 11.20 m/s.
   - The effect must come from turns or skids, where weight forward loads the shovels, or from the drawing. The drawn snow is linear triangles over 1–2 m cells. In hollows the drawn surface lies above the physics surface, so skis can look buried there.
   - Not yet checked.
2. **Too much bouncing; it plays like an icy race course; hockey stops fail on steep slopes; pivoting is too easy.**
   - Every snow on offer is a piste model. Average piste (the default) crushes only above 0.2 MPa, so a ski penetrates millimetres.
   - There is no deep snow. That means no volume to compact, no lateral bulk resistance to a sideways ski, no buried ski resisting a pivot, and no damping over decimetres. The skier's legs are springs with no active absorption.
3. **The first-person view is too smoothed, and the field of view is too small.**
   - The view looks along the direction of travel, not where the body faces, so a skid hides your heading.
   - The field of view is 58° landscape (72° portrait).
4. **Rocks launch or knock you down at a touch.**
   - These are the game rules for rock: rock steeper than 50° at over 2 m/s knocks you down, and the rock geometry is roughened with 2.5–11 m waves.
   - Rock is not a material in the physics.
5. **Can't take hard enough landings.**
   - The landing judge ends the run over 11 m/s into the snow, or over 7 m/s when tilted. The leg caps are 4 body weights.
   - With no deep snow to decelerate in, a landing has only the legs to stop it.
6. **We need deeper snow.** This is the same cause as 2 and 5.
7. **Narrow chutes are too fast to pick through, and the lean drops you into the slope.**
   - `tip` asks for inclination: the whole body leaning, as in a carve.
   - Big-mountain skiing mostly edges by angulation, with the upper body quiet and plumb and the legs turning beneath. It controls speed by sideslip, pivots and jump turns, all of which need snow that resists a sideways ski (point 2).
8. **The feel: responsive, yet at the mercy of the snow, without feeling cheap.**
   - This is a design target. See the discussion in the session; summarised: legible snow, a reflex layer that absorbs small upsets, and failure that degrades rather than snaps.

Most of points 2, 5, 6 and 7 come down to one missing piece of physics: deep, variable snow.

### Flight build: quick fixes from the play notes (2026-12-10)

- **First person.**
  - The view looks where the body faces (the trunk's forward axis, 60 ms of smoothing), not along the direction of travel.
  - It is pitched down 31° plus 0.6 of the slope along that heading, so the ski tips sit at the bottom of the screen.
  - The field of view in first person is 80° landscape and 95° portrait (was 58° and 72°).
- **Rock.**
  - Knocked down only by hitting a face: over 4 m/s into a face steeper than 50°, instead of any touch above 2 m/s. Brushing rock is "on rock": no control, a scrape.
  - The hard-stop rule on rock rose from 2.5 g to 5 g.
  - The trunk counts as down on rock within 0.45 m of it (was 0.7 m).
  - Rock roughness is at 0.4 of its amplitude and fades in over 2–6 m from the snow (was 1–4 m), so lips and the rock under natural jumps are smooth.
- **Landings.** The judge's limits rose: impact 14 m/s (was 11); 9 m/s when tilted or pitched over 30° (was 7 m/s over 25°); tilt 60° (50°); pitch 45° (40°); sideways 55° at 6 m/s (50° at 4 m/s).
- **The soft-landing cheat** now measures the gap from the ski's lowest edge (half width 5 cm times the roll, plus 2 cm for the ski's bow), not from its node.
- **The recorder** no longer logs a frame that spans the app being hidden, or any frame over 30 s.

Measured (seed 1, one thread, five runs at once):

| Run | Before | After |
|---|---|---|
| Cliff bands, straight | off a band at impact 11.1 m/s (crash 5) | 7 landings; at 23.9 s, impact 10.3 m/s with the skis pitched 37° (crash 5) |
| Jump park, medium and competition lines, from x 150 | all landed | no fall in 40 s; worst 1.72× and 1.78× |
| Hanging face, linked turns | no fall in 14 s | no fall in 14 s |
| Couloirs, Summit block, no input | — | no fall in 20 s and 15 s |

Golden is identical. A straight run from the park's start meets the tree divider between the lines (crash 4); this is by design. The first person was checked in headless Chromium: the ski tips show at the bottom of the screen.

**From the user, for the rider:** an elite skier keeps the skis on the snow as much as possible, using the legs as shock absorbers. The leg lifts over a bump and pushes down into the hollow, holding a roughly constant pressure. That contact is where control comes from, and it should make the player feel in control too. In the final game this is the rider's absorption reflex: a leg-length control that holds the foot force near a target, as a muscle does. It is not an assist. It goes with the deep-snow work, which is next and is to be built on measured data where possible.

## Flight build: second iPhone spike set (levels 8 and 9, seed 1849)

Every spike is again a touchdown or a split solve during one. Read from the rows, the logs show four mechanisms. Each one points at the deep-snow work rather than at the solver.

1. **The level start is a hop.** The skier settles for 0.4 s. Then `launch` sets 5 m/s in one step (the speed column goes from 0.01 to 5.00). Within 40 ms the skis take 1.5–4.2 kN (6.6 g), unload over 0.3 s, leave the snow at 0.72 s, and land at 6.3 g. Both levels show the same sequence. On level 8 the loads also swing between 0.3 and 5.2 kN while the skier is still standing (speed 0.01). The start position sits on rough ground, and the stance chatters on it.
2. **The soft-landing cheat fires but does nothing useful.** In the air the speed drops 0.4–0.66 m/s in a single step with no contact (level 9 at 21.344 and 23.188). That is the cheat, about 0.11 s before touchdown. The landings that follow still peak at 8–12 g. The peak comes from stiffness, not closing speed. Piste snow crushes from 0.2 MPa; over a ski base of about 0.2 m² that is a capacity of about 40 kN. So for any landing the snow is a rigid floor, and a load spike lasting one or two steps (8 ms) is all the floor can give.
3. **A low-speed hop cycle on the steep face.** On level 8 at 18.6–23.8 s, at 4–8 m/s, the skier runs a cycle of about 0.45 s:
   - land at 10–24 g;
   - the load collapses from 11 kN to 0.35 kN in 8 ms (a rebound);
   - 0.2–0.3 s with no columns while `airborne` still reads 0, so the snow rule leans toward a felt force of about zero, and the edge angle drifts from −42° to −58°;
   - then the flag flips, the air rule rolls the body back, and the next landing comes.

   The rebound is elastic energy returned by the legs and the ski (the snow law is plastic). So the leg is underdamped. The user's absorption reflex is exactly the missing element.
4. **Skimming at speed.** At 32–37 m/s (level 8, 57–63 s) touchdowns come every 0.2–0.25 s, about 8 m apart, and the skier is airborne about 60% of the time.
   - Each touchdown slaps 180–630 columns per ski in one step and loads 7–16 kN (up to 35 g).
   - These steps cost 70–108 ms (up to 27× real time, the worst of all the logs).
   - Speed holds near 36 m/s, because flight has no drag and the touchdowns are too short to brake.

   This is the 3 Hz cycle from the first set, and the "chutes too fast" note.

Steady edging on the steep face (level 8, 9–14 s and 31–33 s, edges at 42–76°, 6–12 m/s) costs 6–16 ms per step with a split every 50–100 ms. The columns per ski swing between about 5 and about 400 from one step to the next, and the load jumps with them. That is edge chatter on a stiff platform.

Render spikes: 878 ms at the level 9 start (0.99 M triangles) and 365 ms at a level 8 restart. Both are load-time stalls, likely shader compilation. Warming the renderer up before the first frame would remove them.

## Deep snow, step 1: what the existing column law does with a buried ski (2026-12-11)

Diagnostic snow `SNOW=6` ("deep powder (diagnostic)", `Snowpack::deep_powder_diagnostic`):
- 0.40 m of new snow at ρ₀ ≈ 100 kg/m³, compacting to ρ_f ≈ 350, so a capacity of D = 0.29 m;
- hardness H = 15 kPa/m, chosen so one ski under full weight (≈ 5 kPa) sinks ≈ 0.20 m;
- over settled snow at 5 MPa/m.

These values are provisional and not yet from data. `run` now prints each ski's depth below the undisturbed surface and its column count. All runs are seed 1, one thread.

| Run | Average piste (3) | Diagnostic powder (6) |
|---|---|---|
| Ski depth, at rest / at 10–28 m/s | ≈ 0 | 17–18 cm / 8–14 cm (float rises a little with speed) |
| Gentle level starts (levels 0, 4, 6, launch 3 m/s) | glide on | stop within 3–5 s and stand |
| Cliff-band approach, speed at 5 / 10 / 15 s | 11.6 / 29.0 / 37.6 m/s | 7.2 / 21.7 / 34.8 m/s |
| Cliff-band landing after 1.9 s in the air (normal impact 10.6 m/s) | 4–12 g on the various bands | 16 g, ski reaches 19 cm (the 0.29 m layer bottoms out) |
| Linked turns, Open peak, launch 10 m/s, 10 s | loads drop to 0 every turn; speed 9 → 17 m/s; worst window 48× RT | contact never lost, loads 300–1500 N; turns hold speed at 7–10 m/s; worst window 7.5× RT |
| Columns per ski, 6 mm cell | 5–400 | 2,000–3,200 (the whole buried base): 7–25× RT even standing |
| Same run, 12 / 24 mm cell | – | 700 / 180 columns, 2.6 / 1.2× RT; depth within 0.4 cm and speed within 0.4 m/s of the 6 mm run |

What this says:
1. **Cost is a resolution choice, not a deep-snow problem.** A ski sinking 10–20 cm is resolved at 24 mm as well as at 6 mm. That agrees with the existing rule of a sixteenth of the depth to reach 1 MPa (`column_cell`), whose 2 mm clamp was set for piste. The cell must follow the snow. In layered or mixed snow the field needs one cell size, or a cell per snow region.
2. **Contact and control already change as hoped.** Turns stay in contact with smooth loads, and turning brakes the skier instead of accelerating. That comes from vertical columns under an inclined, buried base.
3. **The straight-line speed is barely limited.** Compaction drag is roughly constant: it costs about 3 m/s by 5 s and nothing measurable at 30 m/s. Whether real powder limits straight-line speed is an open question that needs data. Freeriders do straight-line powder faces at 60–80 km/h, so the "chutes too fast" note may be about braking in turns more than about drag. The candidate mechanisms each need numbers before code:
   - inertia of the compacted snow at the shovel (p = ρ₀v_n²/(1 − ρ₀/ρ_f); estimated at only ~30 N per ski at 20 m/s);
   - snow flowing over the ski's top surface;
   - boots wading where sinkage exceeds the strip the ski has already compacted.
4. **Landings are limited by stroke, and the law is right to say so.** Stopping a normal impact of 10.6 m/s in 0.29 m takes about 19 g, and the run gave 16 g. Soft landings need deep snow, about 1 m or more, and steep landing slopes. They are not a property of soft snow alone. The real depth and capacity distribution therefore matters as much as the hardness.
5. Every gentle level start stops dead in this snow. That is plausible (you push in flat powder), but the levels' starts will need a slope if powder becomes the default.

Not yet tested here: the steep-face hop cycle and the absorption reflex (they need a start position on a steep face), pivot and hockey-stop resistance (blocked until the buried side faces carry load), and chunky or variable snow.

## Deep snow, step 2: the whole pipeline on best guesses, to find the road bumps (2026-12-11)

The user asked: "The real game will continue to be evidence and data driven. But let's go through the process here making up your best guesses so we can find any likely road bumps." Every value below is a guess. Nothing here is fitted to data, and none of it is on `main`. All runs use diagnostic powder (`SNOW=6`), seed 1 and one thread.

**Pieces built (flight branch):**
- **`play/src/powder.rs` (`BuriedSki`), per ski node, powder only:**
  1. Snow inertia on the base: ρ₀·v_n² (ρ₀ = 100 kg/m³) over the buried base (width 0.10 m × node length), along the base normal, when the base drives into snow (v_n > 0).
  2. Side faces: the edge face (2 cm) always. The top face is added only when the top leads (a caught edge), over its projected height, at most the burial. Each face takes p_v(d)·`WALL` + ρ₀·v⊥², against the motion across the ski.

  Env switches for comparison: `BURIED`, `INERTIA`, `FACES`, `TOPFACE`, `WALL` and `V0` (the speed over which the force's direction is smoothed).
- **Cell size follows the snow:** eight cells over the sinkage under 5 kPa, clamped to 6–24 mm. That gives 24 mm in powder and 6 mm on piste (unchanged). A set `CELL` still wins.
- **Absorption reflex in the rider (`RiderParams::absorb`, `absorb_tau`):**
  - The leg shortens by `absorb` metres per body weight felt above one, and lengthens when the load falls below it. It stays within the flex range, returns to neutral in the air, and follows over 0.1 s, behind the 50 ms reflex delay.
  - The rider crate default is 0, so other skiers are unchanged. The flight build uses 0.08 m (`ABSORB`).
- **The rider's sideways lean (`RiderParams::lat_gain`):** a scale on the felt sideways acceleration in the body line. The rider default is 1; the flight build uses 0.5 (`LATGAIN`).
- **Other additions:** the `popstop` script in `run` (crouch, then extend and pivot at once), and the `NOJUDGE` env, which turns off the judged landing.

**Road bumps found, in the order hit:**
1. **Without a side term, a sideways ski in powder hardly brakes.** A full 90° skid at 11 m/s on the cliff-band face lost only 2 m/s in 1.25 s. The columns push only along the base normal, and their pressure doesn't depend on speed. The base-first plough therefore balances the slope's pull and no more.
2. **The first guess for the snow above the ski was wrong in mechanism.**
   - The guess: a wall of the full height above the top surface, d_top × length, with p_v(d_top) + ρ₀v⊥².
   - Its static resistance was about 200 N·m per ski, against the leg's 60 N·m yaw strength. A planted ski could not be pivoted at all. A pop that lifted the skis to about 2 cm pivoted them 31° in 0.15 s, but the wall snapped them straight again within 0.2 s of re-sinking.
   - The physics: snow above a ski moving sideways mostly flows over the top surface. Overburden friction is about 10 N under 0.5 m. What resists is the cross-section the ski presents against the motion: the base through the columns plus inertia, the top only when it leads.
3. **The rewrite stops the skier.** With inertia and faces, the scripted skid at about 10.6 m/s stops to 2 m/s in about 1.25 s (≈ 7 m/s² on a steep face). Inertia alone does little (speed 10.1 → 9.8 at a full 90°). The rider pitches 30–35° forward during the stop: the over-the-front a powder hockey stop risks. Below 2 m/s a held `rotary` spins the skier, because the trunk heading then follows the skis (a flight-build control rule, not snow).
4. **Any lateral hold at the side faces made the straight run unstable through the rider's lean rule.**
   - With the static wall on, an uncommanded straight run grew its edge angle exponentially (doubling about every 0.4 s) from about 6 s, and spun out by about 10 s. This happened with the edge face alone (so it isn't one-sided rectification), at 0.2× the wall pressure, and with a soft hold (smoothing speed 1 m/s instead of 0.1). The drift's direction flipped with tiny asymmetries.
   - With the sideways-acceleration lean set to zero, the same snow ran straight with no drift.
   - The loop: the flight build leans the body line by the felt sideways acceleration. Once the feet are held, a small edge makes a small turn, which leans the line, which adds edge. On piste the loop gain stays below one.
   - Linked turns work at every gain:

     | Lean gain | Powder edges | Piste edges |
     |---|---|---|
     | 1 | overshoot to 50–60°, speed bled to 4 m/s | overshoot to 50°, plus a 3 kN spike and lost contact at 7.5 s |
     | 0.5 | between | between |
     | 0 | steady 25–27° | steady 25–27° |

   - The flight build now uses 0.5. The skier on legs (`main`) has the same structure, so this needs checking there once powder reaches it.
5. **The judged landing is a piste rule.** The first cliff-band landing in powder, 10.2 m/s into the snow with the skis 31° off the slope, is judged a crash (the rule allows 30° above 9 m/s). In powder that's a tip-first dive, which physics should decide. Off for the tests below (`NOJUDGE=1`).
6. **A load reflex can't cut the landing peak; it does kill the rebound.**

   | Absorption gain | Peak g | Rebound after landing |
   |---|---|---|
   | 0 | 8.3 | skis 35 cm up, 0.35 s in the air (the leg spring returns what the plastic snow didn't) |
   | 0.08 m per body weight | 10.8 | ≈ 5 cm |
   | 0.16 m per body weight | 9.0 | ≈ 4 cm |

   The impact lasts about 60 ms, about as long as the reflex delay before the felt-force smoothing and the response lag. Cutting the peak needs anticipation, a sense of the approaching snow (vision or time-to-contact), not proprioception alone.

**Still open, guessed and not built:**
- Trench memory: a ski moving back into its own trench should meet nothing.
- A sideways-crush law for the walls: p_v(d) borrows the vertical law and overstates the initial yield, by roughly 5× on a guess.
- The ski's real width and sidecut in place of one constant.
- Inertia inside the column law itself (per column, instead of per node).
- Deeper (about 1 m) and variable snow.
- Sloped level starts.
- Phone cost: 24 mm powder runs 1.4–2.1× real time mean on one desktop core, with worst windows of 3–17×.

## Deep snow, step 3: critique of step 2, and a rebuild (2026-12-11)

The user asked me to critique the approach, think about better ones, and keep building. All values are still guesses, and all runs are seed 1 on one thread.

**Critique of step 2:**
1. **The side term was an ad hoc pressure × face area,** with a borrowed wall pressure and a `WALL` knob: the kind of term the README rules out. The precise statement of the gap: the column law does work only through faces inclined to a column, and a column entered sideways at depth δ, through the ski's vertical edge, is crushed to δ with no work done.
2. **The roll instability was patched with a gain** (`lat_gain` 0.5) instead of removing its cause. The cause is structural: the boot targets live in the trunk frame, so leaning the body sets the edge angle.
3. **The landing results were misread, twice.** I read the 8.3 g as "at the stroke limit", but every landing in steps 1–2 passed through the soft-landing cheat. The cheat cuts all velocity into the snow to 15% just before touchdown, so those numbers measured the cheat, not the snow or the legs.
4. **The judged landing was switched off** instead of given a derived limit.

**Rebuilt:**
- **`powder.rs`, side sweep from energy.**
  - The force is (Ψ_v(δ_lead) − Ψ_v(δ_p)) × length, against the motion across the ski, plus ρ₀·(δ_lead − δ_p)·v⊥² × length for the snow set moving.
  - δ_lead is the leading bottom edge's depth below the undisturbed surface.
  - Ψ_v = ∫p_v is the column's crush work per area (`Snowpack::virgin_energy`, now `pub`).
  - δ_p is the column memory one cell outside each edge, i.e. trench memory, blended by which edge leads.
  - A ski edged base-first raises its leading edge, so the base and columns do the work. A caught edge lowers it, so the separate edge and top faces of step 2 are gone.
  - The base-inertia term gains the compaction-shock factor 1/(1 − ρ₀/ρ_f) (p = ρ₀v_n²/(1 − ρ₀/ρ_f)).
- **Rider `edge_from_snow`:** the boots' base normal comes from the felt snow normal, rolled by `tip`·`edge_max` (50°). The legs angulate against the lean; leaning no longer edges the skis. Flight default 1 (`EDGESNOW`).
- **Rider `pre_extend`:** in the air the legs reach for full extension, the most stroke for the landing. Flight default 1 (`PREEXT`).
- **Judged landing:** the impact limits scale by √(1 + D/(crouch + extend)), with D the snow's finite compaction capacity. That's 1 on piste and 1.34 in diagnostic powder.
- **`Snowpack::bottomless_powder_guess` (`SNOW=7`):** 1.2 m of new snow, D = 0.86 m, H = 13.5 kPa/m, so a ski sinks ≈ 0.30 m under ≈ 5 kPa.
- **Test switches:** `NOCHEAT` (keep the judge, skip the velocity cut), `SWEEP`, `MEMORY`; and in `run`, `DBG_TRUNK`.

**Results and the road bumps they hit:**
1. **The trench lookup broke Newton.** Read at the ski's position during the iteration, the memory jumps from cell to cell, and the solve failed at 1.9 s. Read once per step in `begin_step` from the solver's guess and held through the iteration, it converges. That's the same discipline as the column contact's frozen lists. Anything that reads the snow field's state from a force term needs it.
2. **A planted pivot in powder needs more than the legs have,** and an unweighted one doesn't. At 12 cm depth, Ψ_v ≈ 126 J/m², so pivoting a ski about its centre takes ΨL²/4 ≈ 90 N·m against the leg's 60 N·m yaw strength. At 5 cm it takes about 14 N·m. On Open peak at 12 m/s:

   | Script | Outcome |
   |---|---|
   | Planted pivot (`stop`) | skid stays ≤ 0.6°, memory on or off |
   | Pop-pivot (`popstop`), memory on | pivots to −20°, then holds a 5–10° skid in its own trench, braking 9.3 → 6.5 m/s in 1 s |
   | Pop-pivot, memory off | snaps straight within 0.2 s: the step-2 snap-back, here from re-sinking into virgin snow on both sides |

   Trench memory is what lets a pivoted ski stay pivoted.
3. **Decoupling the edge from the lean removes the roll instability at its root.** Uncommanded straight run in powder, 14 s on the cliff-band face:

   | Rider | Edge angle |
   |---|---|
   | Coupled (step 2), gain 0.5 | climbs to 24° |
   | Decoupled, gain 0.5 | stays within 1° |

   Linked turns (tip 0.7), decoupled:
   - piste: steady ±35–40° edges, loads about 1 kN;
   - powder: the same edges, braking 10 → 4–5 m/s.

   At the physical balance lean (gain 1), piste is fine but powder spins out at the first turn: a residual yaw coupling, not chased. The flight build keeps gain 0.5.
4. **I added a bug with the decoupling, and found it through a solver failure.**
   - The symptom: the bottomless cliff-band run failed Newton at 16.8 s, landing at 30 m/s with the skis 54–68° sideways. At that speed the inertia term alone is ρ₀·d·v⊥²·L ≈ 34 kN per ski.
   - The cause: in the air the rider held the take-off slope's normal, so the edge, now set from the snow, was set against the wrong slope.
   - The fix: the snow normal under the feet in the air (the landing the rider looks at). Landings then came in at 0.2° pitch and 0.1° yaw, where step 2 had 31° pitch.
   - Along the way I capped the swept depth at 80% of the soft layers' capacity. Below that the hard base takes over, the column law's own edges carry it, and Ψ_v climbs too steeply for the solver.
5. **What the column law can't express: snow pushed aside instead of compacted.**
   - Charging the sweep as crushing assumes the snow ahead of the edge is compacted.
   - The alternative is that snow above the leading edge flows over the ski's top, and the column below restarts virgin. The ski would lose its free support and sink while side-slipping, with little lateral force.
   - The column law has no state for that; it would need a per-column cut depth beside the crush depth.
   - Field experience fits "crush" better (skis locked sideways in deep snow, pivots needing unweighting, big spray on a hockey stop), so the prototype charges it. Which one real snow does, and when, is a question for data.
6. **Landings, measured without the cheat** (`NOCHEAT=1 NOJUDGE=1`, cliff band):

   | Snow | Landing | Peak | Ski depth |
   |---|---|---|---|
   | Piste | 4.7–4.9 g, then a hop train | 11 g at 17.2 s | – |
   | Diagnostic powder, pre-extended | 5–7.7 g over 0.16 s, normal impact 10.5 m/s | 7.7 g | 15 cm |
   | Same, not pre-extended | one 20 ms sample at 29.7 g, then 3–8 g | 29.7 g | 14 cm |
   | Bottomless (lands later, at 29.9 m/s) | one sample at 15.9 g, then 6–7.5 g for 0.12 s | 15.9 g | 56 cm |

   - The compaction shock gives ≈ 14 kPa at 10 m/s, against 2–5 kPa of static compaction. Inertia carries most of a powder landing.
   - Stopping 10 m/s over ≈ 0.85 m of legs plus snow is ≈ 6 g. Flat cliff-band landings at 10 m/s normal impact are hard landings by physics; real riders choose steep landings.
   - So the levels, not the snow, decide whether landings need the cheat.
   - The cost decides the deployed build: cheat-free powder runs worst windows of 6.9× (diagnostic) and 13.3× (bottomless) real time, against 2.4× and 2.0× with the cheat. The cheat stays on in the game.
   - With the cheat and the judge, the diagnostic-powder run lands cleanly and then hits rock at 16.4 s. Bottomless runs the full 24 s at 0.99× real time on average.

**Still open:**
- Cut versus crush (5).
- The residual yaw coupling at full lean (3).
- Steep landings in the level design.
- One ski width, no sidecut, in the powder term.
- Inertia per column instead of per node.
- Variable snow.
- Sloped starts.

**Standing (rider v2, next section):** the rider's `edge_from_snow`, `lat_gain` and `pre_extend` are removed. Edge = lean again, the lean comes from the turn asked for, and the air posture is the snow's normal below without pre-extension.

## Flight rider v2: rewriting the trained skier (2026-12-11)

The user's play log (level 7 face, seed 39769; level 8 GS; level 0) showed edges swinging 35°↔62° at ~3 Hz in step with the airborne flag on the face. In the GS it showed 4 Hz hops at 10–14 kN per ski, and windows up to 72× real time. The ask was to rip out and replace whatever needs it. All values below are judgement for the flight build.

**Measuring.** `run` gains wobble metrics, counted from 1 s after launch:
- hops (both skis without columns > 20 ms, then contact);
- peak g, and the share of time above 3 g;
- RMS rate of the mean edge angle;
- RMS trunk roll rate about the velocity.

`linked` takes `T0`, `PERIOD`, `TIP` and `ROT`. There are four scenarios, all one thread at effort 2:
- **face:** `SEED=39769 LEVEL=7 SNOW=7 T=11 TIP=1 PERIOD=1.5 T0=5`;
- **GS:** `LEVEL=8 V=12 T=10 TIP=1`;
- **piste:** `LEVEL=0 SNOW=3 V=12 T=12 TIP=1`;
- **powder:** `LEVEL=0 SNOW=7 V=12 T=8 TIP=1`.

**Baseline (step-3 rider):**

| Scenario | Hops/s | Peak g | Edge rate rms | Other |
|---|---|---|---|---|
| Face | 0 | 24.1 | 229°/s | right ski spun 180° at 6.2 s; worst window 9.4× RT |
| GS | 1.05 | 10.3 | 115°/s | edges 54° at ~1 g |
| Piste | 0.66 | 8.4 | 121°/s | |
| Powder | – | – | – | stopped from 12 m/s in 3 s, the skis in an A-frame (edges ±50°), one spun 180° |

On the face the skis spun with the buried terms off too (`BURIED=0`). Edges sat at 55–62° while the skier felt ~1 g with a 35–45° felt lean: the body was nowhere near balanced over its edges.

**1. Hill force–velocity in the leg (core, opt-in).**
- `LegMuscle::v_max`: with it set, each axis's force cap follows Hill's hyperbola.
  - Concentric: (1 − u)/(1 + 4u) of the cap, u = shortening speed / v_max.
  - Eccentric: 1.5 − 0.5/(1 − 10u). This asymptote is 1.5× (Zajac 1989), and its slope matches the concentric branch at u = 0.
- The flight build sets v_max = 3.5 m/s on leg length only (`HILL=0` turns it off).
- A saturated leg used to be a force source, a pogo. Now it pushes less the faster it extends.
- Face peak: 24.1 → 4.9 g (edge rate unchanged at 225°/s). GS hops: 1.05 → 0.93/s.
- Off (v_max 0), the arithmetic is unchanged: golden digests and the native/WASM identity are identical.

**2. The rider, rewritten (`rider/src/lib.rs`).** Three cuts failed before the fourth held, and each failure is part of the result.

| Cut | Law | Outcome |
|---|---|---|
| a | One posture law weighted by load (no air/ground switch). Body line along the felt force. Edge = lean + angulation, with angulation from turn-intent feedback. | Face edge rate 229 → 135°/s. Powder fell at 2.2 s with the edges at 92°: the lean ran away. |
| b | Lean from the turn asked for, plus an integrating trim. Cross-under legs at 0.72 m ride height. | GS: 0.9 s of air at each transition (22 g peak). Face: a ski spin and a fall at 6.5 s. |
| c | Feet first: boots tipped from the snow toward the wanted lean, the body following. | GS: edges at −60° with ~0 turn felt, loads chattering 0–2 kN at ~20 Hz. |
| d (kept) | Edge = lean. Lean wanted from the turn, held within a `lead` of the lean the felt turn supports. Cross-under at 0.60 m. Absorb 0.08 m/g. | Below. |

What the failures showed:
- **(a) The felt force's direction is not a balance cue here.** The column contact pushes along the ski base's normal, so on firm snow the felt force leans exactly as far as the edges. A body line that follows it, plus a lean into the turn, integrates without bound.
- **(b) The lean can't be driven faster than the physics lets go.** The upright assist is an external torque. Driving the lean quickly rotates the whole body about the pinned feet and throws the centre of mass up. A trim that adds lean when the turn doesn't come makes it worse.
- **(c) An edge ahead of the body can't hold in this contact model.** The base-normal force at 60° shoves the ski out from under a trunk the assist is holding. Real skiers carry edge > lean because the edge cuts a platform square to the resultant. Here the force is along the base, so it is the same chatter as step 3's `edge_from_snow`.

**The kept law (d), per step:**
- **Contact weight** w = clamp((|F|/W − 0.15)/0.2, 0, 1), from the felt force delayed 50 ms and smoothed over 40 ms. `airborne` is w < 0.5. Every law blends by w; nothing switches.
- **Turn asked for:** a* = tip · min(2 g, v²/8 m).
- **Lean:** the lean a turn needs is φ = atan2(a + g·(r̂·ẑ), g·(n̂·ẑ)): sideways force over gravity's push into the snow, where r̂ is "right" in the snow's plane.
  - The rider wants φ(a*). It holds the lean within `lead` = 15° of φ(a_felt), the lean the measured turn supports.
  - A turn the snow does not give is not leaned into.
  - Through a transition, the body crosses over as the old turn's force lets go.
  - When the carve bites harder than the lean holds, φ(a_felt) rises and pulls the body in.
- **Fore-aft:** the felt force's lean along the skis, bounded at ±0.35 rad, plus `fore_aft`. Along the skis this is not circular: it is drag over load.
- **In the air:** the body line goes to the snow's normal below.
- **Body line:** follows its target with τ 0.15 s, at most 3 rad/s. The upright assist holds the trunk along it.
- **Boots:** square to the body line (edge = lean), turned by `rotary`.
- **Snow normal:** in the trunk frame, carried a reflex forward by the delayed rotation rate, a forward model of the delay.
- **Legs (cross-under):** they hold the centre of mass at 0.60 m above the ankles, leg = 0.60/cos(lean) − hip_below, within 0.40–0.76 m. This keeps the body level through transitions up to ~50° lean.
  - They yield 0.08 m per g of load beyond what the present lean balances: 30 ms in, 150 ms out.
  - `flex` moves the whole range.
- **Removed:** the air/ground mode switch, `lat_gain`, `edge_from_snow`, pre-extension, and the old absorb reflex.

**3. The GS level runs on GS skis** (`Run::ski`, like `Run::snow`).
- A balanced carve needs tan φ = v²/(g·R_sc·cos φ), i.e. sin φ = v²/(g·R_sc).
- Above √(g·R_sc) no lean balances a carve: at any edge angle the ski pulls harder than the lean supports, and each turn ends in a high-side kick.
- That's ~12.5 m/s for the carver (R_sc ≈ 16 m) and ~18 m/s for the GS ski (≈ 33 m). The race runs at 20–28 m/s.
- On the carver the GS level hopped 0.35–0.70/s whatever the rider's gains. On GS skis it hops 0/s. Real GS is raced on ~30 m skis for this reason.

**Results (kept law; GS on GS skis):**

| Scenario | Hops/s | Peak g | >3 g | Edge rate rms | Roll rate rms | Edges, turn rms | Mean / worst RT |
|---|---|---|---|---|---|---|---|
| Face | 0 | 1.0 | 0 % | 28°/s (was 229) | 28°/s | ±27–32°, 1.2 m/s²; speed runs to 35 m/s | 1.01 / 1.26 (was 1.84 / 9.4) |
| GS | 0 (was 1.05) | 5.2 | 0.1 % | 62°/s | 62°/s | ±45–49°, 3.8 m/s² | 1.00 / 2.29 |
| Piste | 0.38 | 16.5 | 2.0 % | 58°/s | 54°/s | ±40–46°, 3.7 m/s² | 0.89 / 2.05 |
| Powder | 0 | 1.2 | 0 % | 27°/s | 26°/s | 0–34°; slows 12 → 2 m/s and stays up | 1.37 / 1.70 |

- The piste's remaining hops are partly terrain: the same run held straight hops 0.28/s, peaking at 19.6 g at 26 m/s. The rest are carver kicks above 12.5 m/s.
- No ski spun in any kept-law run. A moderate piste run (`V=10 TIP=0.6 PERIOD=2`) hopped 0.57/s at up to 18 m/s, with edges ±50° and a turn rms of 6.3 m/s².

**Sweeps (piste and GS on the carver, unless noted):**

| Change | Outcome |
|---|---|
| `lead` 8° | 0.1 hops/s, but edges ±20° and a turn rms of 1.4 m/s²: a rider that barely turns |
| `lead` 25° | hops 0.46–0.66/s. Face edges ±50°, turn rms 2.0, still 33 m/s. |
| `lead` 35° (face) | edges past 65°. The skier bogs down and both skis spin 180°. |
| Line τ 0.08 s, 5 rad/s | ~1 hop/s |
| Ride height 0.52 m | GS 0.12 hops/s, piste 0.47 |
| Absorb 0 / 0.08 / 0.15 | no consistent change (GS 0.35/0.58/0.70, piste 0.38/0.38/0.28). Kept at 0.08 for landings; a jump-park check at 8 m/s did not exercise a jump. |

**What this found about the physics (open, task for the powder pass):**
1. **In deep snow the force does not follow the base.** On the face at 12 m/s with the edges at 60°, the force leans ~35° from the snow normal, and the support is ~0.5 g against gravity's 0.62 g into the slope. The lean the felt turn supports then sits ~25° under the edge, so `lead` sets the powder lean: 15° → ~±30°, 25° → ~±50°, 35° → past what the snow carries.
   - A real tilted planing ski deflects snow sideways at about its tilt. Whether the column law plus sweep under-delivers this, or the snow should in fact do less, is the next question.
2. **The face skims.** At 20–35 m/s the skis plane 4–6 cm deep, and the turns never cross the fall line far enough to hold speed (`lead` 35° did, at 11.7 m/s, by bogging).
3. **Firm snow gives no shear across the base.** Real angulation (edge > lean, the edge cutting a platform square to the resultant) can't be expressed. Every attempt at it chattered.
4. Powder at 12 m/s on level 0 now turns without falling, but the buried skis slow it to ~2 m/s within 6 s.

**Still open:**
- The physics items 1–3 above.
- Hops from terrain rolls at 25+ m/s.
- The upright assist is still what holds the trunk. A balance law without it (foot placement under a free trunk) is the real-game version of this rider.

### Rider v2, second pass: the hopping (2026-12-11)

The user: "the hopping is a little better but still game breaking awful." The first pass had missed the hops, for two reasons:
- **The tests didn't drive the skier the way the game does.** The client sends rotary = 0.2·tip (`AUTO_SKID`), so a full turn yaws the feet 18° against the trunk. Every test above had rotary 0.
- **The hop count only saw long airs.**

**New measures in `run`:**
- `BOUNCE`: contact breaks per second, the share of time with both skis off, with one ski off, and the trunk height's RMS rate.
- A `player` script: tip held at a random level for 0.4–1.5 s at a time, with the game's auto-skid (`PSEED`, `ROT`).
- A per-level matrix.
- `DBG_TRUNK` now prints leg strain and leg force.

**What the hops were, by test:**
1. **Not the solver.** Effort 0 hops as much as effort 2 (piste 0.57/s against 0.38/s).
2. **Level 0's terrain at speed (a level feature).** Its rock bands are cubic smoothstep drops, with lips of about 2.5 m radius. Above √(g·R) ≈ 5 m/s every lip launches, and a 12 m crest at 13.6 m/s showed up as the trunk's velocity along the normal climbing 4 m/s with no force on it. Held straight, level 0 is off the snow 26% of the time at 18–26 m/s. That's "pick your drop", not a bug.
3. **The upright assist (the cause on smooth snow).** At 30,000 N·m/rad it is an external torque about 50× gravity's at a 30° lean. At each turn's end it swung the leaned body upright about its pinned feet faster than the legs could follow, driving the feet into the snow: 2–3 g, then off the snow.
   - The cross-under legs can't keep up: the leg's damper acts on its absolute strain rate, so a leg chasing a moving target lags by c/k = 0.14 s × the target's speed.
   - With the game's skid, the GS hopped 0.58/s (1.28 contact breaks/s). The player-like piste run was off the snow 12.7–29.5% of the time.
4. **Pivoting an edged ski.** The auto-skid flips the feet from −17° to +11° at each transition, while the skis are still on a 45° edge. The swept edge digs in: 2.3 g, off, a 3.2 g landing, then one ski off for 0.3 s.

**Tried and rejected:**
- **Target velocities in the leg** (`LegTarget::vel` and `w`, so the damper acts on the tracking error). Hops went to 2.6–2.9/s: the targets are computed from the sensed state (the lean, the load-driven yield), so feeding their rate forward cancelled the damping that held the vertical. Reverted from the core.
- **Capping the assist torque** (`UPCAP` 800 / 400 N·m): GS 0.23 / 0 hops, but piste turns still 0.47/s.
- **A slower body line** (τ 0.25 s, 1.5 rad/s): GS 0, piste turns 0.09/s, but the player-like run was off the snow 13.8% of the time.
- **Absorb 0:** the GS run fell at 9 s. Kept at 0.08.

**Kept:**
- **Upright assist** 30,000 / 3,000 → 6,000 N·m/rad / 1,340 N·m·s/rad (same damping ratio; `UPK` scales it for tests).
- **`lead`** 15° → 20°.
- **The feet pivot as the edges allow:** τ 0.12 s on flat skis, slowing linearly to 10% of that rate at a 25° edge. Real skiers pivot at the transition, where the skis are flat.
- **Balance kept in a frame that follows the skis once they're thrown sideways.** Along the motion up to a 20° skid, turning to the skis' axis by 60°, with the skis' heading kept from flipping as a skid passes 90°.
  - In a hockey stop, the felt braking is across the skis, so the body leans back against it and edges them.
  - The edge-gated pivot alone had broken the stop: the skis went to 90°, stayed flat, and sped up 9.4 → 11.3 m/s. Now `stop` with lean brakes 9.5 → 3.8 m/s in 3 s. Without lean it brakes only slowly (9.5 → 9.1 m/s, edges creeping to 16°).

**Results, with the game's auto-skid (rotary 0.2·tip):**

| Run | Hops/s | Both skis off | One ski off | Peak g | Edge rate rms |
|---|---|---|---|---|---|
| GS, linked (was) | 0.58 | 4.5 % | 7.5 % | 8.8 | 63°/s |
| GS, linked | 0 | 0 % | 0.8 % | 3.4 | 40°/s |
| Piste, player-like (was) | 0.27 | 12.7 % | 5.4 % | 10.4 | 45°/s |
| Piste, player-like | 0 | 1.0 % | 1.5 % | 4.8 | 35°/s |
| Piste, linked (was) | 0.57 | 11.5 % | 7.5 % | 15.2 | 65°/s |
| Piste, linked | 0 | 0 % | 0.8 % | 3.6 | 43°/s |
| Face, linked | 0 | 0 % | – | 1.2 | 21°/s |

- **Turning is kept:** piste linked edges −28…42° (turn rms 3.9 m/s²), player-like −47…48° (4.4 m/s²).
- **The GS slows to 6–8 m/s:** at full tip the auto-skid's 18° brakes.

**Still open:**
- **Pure carving** (the skid held off) on level 0 still hops 0.22–0.28/s and is off the snow 24–27% of the time: speed builds to 20+ m/s, and the drops launch it.
- **On the face** the player-like run reached 40 m/s skimming at 0.2 g, rolled one ski 70° in the air and fell. Speed control there is the powder-physics item.
- **Level 0 powder** at 12 m/s now comes to a stop.
