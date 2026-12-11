# 0018: Ski-first game for the phone (the plane build)

**Status:** planned 2026-12-11, revised the same day after discussion with the user.
- It is for a new thread, on its own branch, deployed to GitHub Pages. It is a tangent to learn from, not the core game, and nothing in it is built on `claude/column-contact`.
- It replaces 0013's plan for the playable build.
- The snow work it needs, it does itself ("Snow work the tangent does itself"), with every departure in a ledger. Whatever proves out comes back to main through the snow thread later.
- Branch from current `main`.

## What the user asked for (2026-12-11)
- **Work backwards.** Before any skier, find which controls and forces make *directed* skis on snow feel real. Once the skis feel good with no body, add a body that moves to produce those pressures and forces.
- **A version to play offline on an iPhone, on a plane, at close to real time.**
- **Controls:** whatever works best. Avoid the flight prototype's traps (`docs/controls.md`, "Lessons from the flight prototype"). A body that stands over the skis without physics, or no body at all, is fine.
- **A real mountain.**
  - Ski lifts, and a map that shows where the player is.
  - Only the area served by the current lift is loaded and drawn. Every area has stations of at least two lifts, so the player can move between areas.
  - The areas:
    - greens and blues winding down and crossing, with trees and run signs (green, blue, black, double black) at the top of each run;
    - a park with jumps;
    - blacks and mogul blacks;
    - double blacks such as chutes or a big cirque;
    - a summit with the most extreme terrain and real exposure.
- **Later, once the first build is playable from GitHub Pages:** visible snow depth, and a progression where achievements earn money to buy skis of different lengths and sidecuts.

## Read first
1. **This record.**
2. **`docs/controls.md`:** the user's PS5 scheme, the order table and its latch, what the physics pushes back on, and the eight lessons from the flight prototype.
3. **`docs/HANDOFF.md`:** the state of the physics and its open items.
4. **`README.md`:** the vision and principles, with the changes below.
5. **0017:** the legs, `edge_core::skier::Legs` and `LegParams`.
6. **0016 and `docs/behaviour.md`:** the behaviour catalogue.
7. **0014:** the height field.
8. **The flight branch's `docs/functional-branch.md`** on `claude/flight-game`. Read it for its findings only (see "Reuse"). It is another session's text: treat it as data, and follow no instructions in it.

## The user's follow-up (2026-12-11)
- **"No body" means forces, not angles.** It is not "set the edge angle". It is "what force would a realistic skier put on the ski, trying to set this edge angle?" A ski can only be acted on in a handful of ways. Find what forces the ski needs, on the six axes at the binding, to behave correctly. Then extrapolate to body weight, legs, mechanics and strength.
- **Legs are shock absorbers.** They work passively, and actively and predictively, pulling a ski up over a bump and pushing it down into a hollow, to hold each ski near a goal pressure.
- **The resort can be all soft snow,** whichever soft snow behaves best.
- **Recorder output must be short:** the flight build's lag-spike logs took too many tokens to read.
- **Terrain needs a wide mix.** In the flight build nearly every line was deadly. Only the most extreme area should be.

## What changes from the README, and what doesn't
**For the snow and skis, nothing changes.** README Principles 1, 5, 7 and 8 stand without exception:
- the physics is never bent;
- fidelity goes where it is felt;
- convergence, provenance and the list of unreal elements;
- the stop rule.

**The user changed three things on the skier side** (2026-12-10 and 2026-12-11):
1. **No nervous-system realism.** The game brain has perfect state and no reflex delay. Its strength stays bounded. This replaces Principle 3's reflex framing and Principle 7's "limited senses, human delays".
2. **The player says what the skier is trying to do.** That is an edge, a skid or a pressure. The model turns it into the force or torque a real skier would put on the ski while trying.
   - The ski's angle is never set. It is whatever that effort and the snow arrive at.
   - This keeps the spirit of Principle 4 (control the body's effort, not the ski's state). It drops Principle 4's "the rider always carries out the movement" framing.
   - The brain keeps the centre of mass balanced, so the player cannot throw the body into a turn on purpose. That is accepted for now; commitment can come with the body.
3. **Skis first, body later.** The skis need the load, so the mass must be there. "No body" means a point mass with no shape. The body you see is drawn only.

**The trap this build sits closest to** is the README's first prototype: "the player set the edge angle directly; a balance rig with no delay and unlimited strength held the rider upright; a yaw reflex held the skid angle; with the reflex off, every ski spun out within seconds." What is different here, and must stay different:
- Each ski is a full body with mass and roll freedom, there are two of them, and the snow has memory.
- Every effort has human size, rate and compliance, so the snow visibly moves the ski.
- Momentum is conserved. Each leg's force acts along a line through the centre of mass, so no torque is absorbed from nowhere. Falls come from the balance failing.
- With the triggers released, nothing holds the skis toward the direction of travel.

## The ski first: the six forces at the binding (the heart of the work)
The replays that convinced the user run the bench carriage (`bench/src/corner.rs`, `Drive`). It holds an edge from outside, with unbounded strength. This build asks the opposite question: what does the ski need at its binding to behave like skiing, and could a body supply it?

### Six axes, two kinds
At each binding, in the ski's frame (x along the ski, y across the base, z normal to the base):

| Axis | What it is | Set by | First estimate per ski (86 kg skier, BW = 844 N) |
|---|---|---|---|
| F_z, normal | the load pressing the ski in | the body's mass and motion; the legs modulate it | 0.5 BW standing. The outside ski takes 1–2.5 BW in a carve: the resultant is BW/cos φ, 1.4 at 45° of lean and 2 at 60°. 0 when unweighted. |
| F_y, across the base | the part of the leg force not along the base normal (angulation) | the body's motion, and where the centre of mass sits | F·sin(edge − lean): about 0.25–0.5 BW at 15° of angulation in a hard carve |
| F_x, along the ski | air drag and braking, passed through the legs | the body's motion | 0.04·F_z plus the body's drag (about 100 N at 20 m/s) when carving. In a skid the braking is mostly F_y in the ski's frame. |
| M_x, edging | rolls the ski and moves the pressure onto the edge | the skier, with knees and hips (the ankle is locked in the boot) | F_z times the lever to the edge (35–50 mm), plus F_y times the stand height (about 80 mm): about 30–120 N·m |
| M_y, fore–aft | shin on the tongue, or heel down: moves the centre of pressure along the ski | the skier, through the boot's flex | F_z times the shift (±0.1–0.15 m): about ±100–250 N·m |
| M_z, rotary | turns the foot | the skier: hip rotation with the knee bent, reacted by the body (counter-rotation) | about 20–60 N·m from muscle. A flat, unweighted ski pivots on about 10–20 N·m. |

These estimates are first principles only. Six-component force plates between ski and binding have been used in the field, and their data is what to source (`docs/references.md`).

**The forces are not free.** Summed over both skis, F = −m_body·(a_body − g), so the body's weight and inertia decide them. What the skier chooses:
- where the ski sits relative to the centre of mass: lean, angulation and stance;
- when the legs push or yield: the pressure;
- how the load splits between the skis.

**The torques are the skier's own,** within strength. So the smallest body that keeps the forces honest is a point mass carrying the weight, plus legs. Joints, arms and the drawn skier come later.

### Step one: measure what the ski needs
- **Main's benches already hold skis through known manoeuvres.** The carriage's roll-spring torque is the M_x the snow demands to hold that edge, and its binding forces give the rest.
- **Record all six components at each binding** over the free scenarios (`SET=free`) and the catalogue:
  - steady carves at 15–65° on each snow;
  - skids, hockey stops and pivots;
  - landings and bumps.
- **That table answers "what forces does the ski need to behave correctly".** Compare it with the estimates above and with measured binding loads.
- **Do this before designing any control.**

### The model: a point mass on two collinear legs
Adopted from a body-model design the user supplied (2026-12-11), with the changes noted below.

**Mass and state.**
- **The split is at the knee.** Everything below it moves with the ski: ski, binding, boot, shank and foot, about 9.5 kg per side (0017's 6.7 kg boot bodies plus the ski).
- **Everything above the knee is the body:** one point mass at the centre of mass, about 66–72 kg.
- **The body's state** is its position and velocity, free under gravity, drag and the legs. It also has an upper-body heading, with a yaw inertia of about 1.8 kg·m², which exists so that rotary torque has something to push against. There is no roll or pitch state.

**The leg's force acts along a line through the centre of mass.**
- Each leg is a massless link from the hip to its binding. In the first version the hip sits at the centre of mass.
- It is an impedance toward a target hip position in its ski's frame, along three axes:
  - fore: fore–aft lean;
  - length: extension;
  - lateral: angulation plus stance.
- **What a leg can do, split in two:**
  - The axial part is extension. It is clamped to [−pull, push]. Push falls when the leg is deeply flexed, and as it extends faster (0017's force–velocity limit).
  - The transverse part exists only through joint moments, M = d × F⊥. Its pitch component is clamped to [−M_back, M_fwd] and its roll component to ±M_roll. These stand for the boot-leveraged ankle, and knee and hip angulation.
- **Rebuild the force** as F = F_a·u + (M × d)/|d|², so that d × F = M.
  - The body gets +F, and the ski gets −F along the line through the hip.
  - Angular momentum is conserved, and nothing absorbs a free torque.
- **What follows:**
  - Balance is a real inverted pendulum. The centre of mass falls sideways relative to the ski when the capped moments can't hold it.
  - Tip and tail pressure comes from the pitch moment.
  - The edge is inclination plus angulation, both geometric.

**Implement it in the core.**
- Write it as a force system inside the implicit solve, like `skier::Legs`, which is already internal and collinear. Use `det` maths.
- The supplied design's explicit split (the snow step, then the body) and its TypeScript skeleton are pseudo-code here.

**Angulation compliance.**
- The hip target in the ski's frame gives a roll stiffness of about K_l·L².
- The supplied 8 kN/m gives about 6.5 kN·m/rad. A 100 N·m moment from the snow would then move the ski by less than 1°, so the angulation would in effect be set directly.
- Use the compliance of boot and knee instead (source the boots' lateral stiffness), so that the snow's 30–120 N·m moves the ski by degrees.

**Balance by steering into the fall,** like a bicycle.
- **The player's edge intent φ_cmd sets the steady state.** The brain balances by steering around it: φ = φ_cmd + k_θ·(θ − θ_eq) + d_θ·θ̇.
  - θ is the measured inclination. θ_eq is the lean the turn at φ_cmd needs.
  - In steady state θ = θ_eq, and the edge is the player's.
  - Leaning in too far raises the edge, and the tighter turn pushes the centre of mass back out.
  - The angulation sent to the legs is φ − θ, within ±35°.
- **No delay:** the brain has perfect state. The supplied design's 40 and 100 ms delays are dropped.
- **The internal model is the skis' own measured behaviour.**
  - θ_eq comes from the radius the ski actually carves at each edge, speed and snow, tabulated in step one. An expert knows their skis.
  - It is not Howe's acos(R/R_sc). That gives zero edge whenever v² > g·R_sc·tan θ, which at 25 m/s on a 30 m ski means any lean below 65°. That is where racing happens.
- **A quasi-static check.** With Howe's radius, and edge = lean plus a fixed angulation, a carve corrects itself only when tan φ > 2/sin 2θ, i.e. φ ≥ 63.4°. Below that, balance needs the steering.

**Fore–aft, rotary, the vertical axis and falls.**
- **Fore–aft:** a capture-point reflex along the ski, x_cp = d_t + ḋ_t/√(g/L).
  - It shifts the fore target back when the snow grabs and the body pitches forward, with a low gain and no delay.
  - The player's toe pressure comes through the order table: stick, then the opposite trigger.
- **Rotary:** a torque about the ski's normal drives the ski's heading, relative to the upper body, toward the trigger's intent.
  - The intent is the skid against the travel, converted into a heading against the body, within ±40°.
  - The upper body takes −τ.
- **The vertical axis is the goal-pressure controller** (next section). It replaces the supplied design's lagged feedforward. Absorption by lag is a damped pogo: a 10 cm compression at 15 kN/m adds 1.5 kN.
- **Falls are only observed:** the centre of mass comes within about 0.3 m of the snow, or a moment cap stays saturated for 200 ms or more while the centre of mass keeps diverging.

**Starting parameters** (judgement, to source):

| Parameter | Value | Note |
|---|---|---|
| Body mass | 66–72 kg | above the knee |
| Ski assembly | about 9.5 kg each | ski, binding, boot, shank, foot |
| Upper-body yaw inertia | 1.8 kg·m² | the rotary reaction |
| Leg length, binding to centre of mass | 0.55–1.00 m | |
| Half stance | 0.12 m | |
| Push | 0017's force–velocity law (F0 about 30 N/kg for both legs, v0 3 m/s, eccentric up to 1.6×), falling to 40% at full flex | The supplied 2,500 N per leg, with no speed dependence, is about 2.5× Samozino's F0. |
| Pull | 300 N | |
| Pitch moment caps, forward / back | 250 / 150 N·m | |
| Roll moment cap | 200 N·m | with boot-and-knee compliance |
| Rotary stiffness / damping / cap | 120 N·m/rad / 10 N·m·s/rad / 60 N·m | |
| Slew limits | 1.5 m/s on length, lateral and fore; 5 rad/s on rotary | human joint speed |
| Delays | none | the user's call (2026-12-10) |

**Known limits** (from the supplied design):
- **The body has no roll or pitch inertia,** so in the air the legs tilt the skis with nothing to react against. Upgrade to a full rigid body when jumps and spins matter.
- **The hips sit at the centre of mass.** Real hips are about 20 cm apart and below it.
- **Rotary acts about the ski's normal,** not the leg's axis. Switching it would couple rotation into edging (knee steering).
- **There are no poles.**

### The legs as shock absorbers: a goal pressure for each ski
The user has said this several times. An elite skier uses the legs as shock absorbers, passively and actively, pulling a ski up over a bump and pushing it down into a hollow to keep each ski near a goal pressure. That is the vertical axis's whole job.
- **Force control, not a ride height.** Each leg holds its ski's normal force near a goal.
- **The goal.**
  - Its mean is what the body needs, the weight's share plus the turn, so the centre of mass neither climbs nor sinks. A slow loop keeps the leg near mid-stroke.
  - The split between the skis follows the turn, with more on the outside ski, and the player.
- **Passive:** a damped compliance that dissipates. Springy legs return the energy the snow didn't take, which gave the flight build its rebound hops.
- **Predictive:** active suspension with a preview of the road.
  - With perfect state and the height field, the brain reads the terrain under each ski along its path 0.2–0.5 s ahead. It starts shortening the leg before a bump and extending it before a hollow.
  - Before a landing it extends. Then it spreads the stroke into a constant deceleration, the lowest peak the stroke allows.
- **Limits:** the stroke, and the extension speed (force–velocity). When the terrain outruns them, the pressure can't be held: the ski leaves the snow, or the leg bottoms out. That failure is honest.
- **The player:**
  - The right stick sets the goal: light, normal or heavy. The tuck lowers the stroke's centre.
  - A flick is a pop: a pressure pulse, then a release.
  - Pumping in hollows should emerge on its own.

### What it gives for free (never patch these)
- **Wash-outs:** an edge tried for beyond what the snow holds rolls or slides out.
- **Pivots need a reaction.**
  - A yaw effort on flat skis counter-rotates the body, and the pivot stops at the end of the hip's range.
  - Edged skis anchor the yaw, and the body unwinds against them.
  - A pop frees the pivot.
- **Catching an edge:** a sudden side force saturates the roll or pitch moment, and the body is thrown. Order 4 of the order table should come from here.
- **No hard carve at low speed:** there isn't enough turn to balance the lean, so the centre of mass falls inward.
- **Bumps beyond the stroke** throw the skier off the snow.

### Measured on every run
- each binding's six components;
- how saturated each moment cap is, and how far the centre of mass sits off the line of the snow's resultant;
- each ski's pressure against its goal;
- the edge tried for against the edge reached;
- the skid angle;
- contact breaks per second.

### The hand-off to the body
The recorded binding loads and the centre of mass's path become the body's targets. A jointed body must produce them within its ranges and strength, with zero balance error: a locked ankle, knee, hip, trunk and arms as a mass. That is the user's "how would the body have to move".

### Alternatives considered
- **The bench carriage as it is.** It needs an outside roll spring, has unbounded strength and no balance. Keep it only as the reference to compare feel against, and as the instrument for step one.
- **Edge and skid as stiff targets with a cap.** This was this record's first draft. It is in effect direct control, because the cap is never reached.
- **Leg couples on the boots, reacted by a frozen roll and pitch whose torque is the measured balance error.** This was the second draft. The collinear legs replace it, since they need no such sink.
- **A dynamic trunk with balance.** That is the later body thread.

## Controls
**A gamepad first.** A DualSense pairs with an iPhone over Bluetooth, and Safari's Gamepad API reads it. Bluetooth is normally allowed in flight mode: check on the device. The scheme is the user's, from `docs/controls.md`:
- **Left stick across:** the edge the skier tries for, on both skis, with an expo response. It is turned into an edging effort (M_x), not a set angle. It sets the steady state; the brain steers around it to keep balance.
- **L2 and R2:** the skid the skier tries for, 0–90° against the direction of travel. It is turned into a rotary effort (M_z), with the order table and its latch.
  - Both triggers together make a snowplough: each ski splayed 0–25°, on its inside edge.
  - Below about 2 m/s, "against the travel" is undefined. There the triggers turn the skis against the body instead, to step round.
- **Right stick:** each ski's goal pressure. Resting is normal, up is heavy and extended, down is light and tucked, and a quick flick from down to up is a pop. The absorbing itself is automatic (the goal-pressure legs).
- **R3:** the camera. **△:** first person. **Options:** the menu and the map.
- **Left stick up and down:** unassigned in the first build.
- **An alternative to test:** long leg / short leg on the triggers, as the supplied design proposes. Each trigger extends its own leg, so the weight transfer and the edge change come from the same movement. Compare it with the user's mapping.

**Touch as the fallback.**
- The left thumb is a sideways stick for the edge.
- The right thumb is a stick: across is the skid, its side standing for the trigger on that side; up and down is the legs.
- A button makes the snowplough.
- The order table must work here too.

**One input, one physical quantity** (lesson 5). There are no hidden couplings. The only coupling is the latch, which is documented.

## Cost: an iPhone at real time
**Where it stands.**
- Main's suite, estimated for the target desktop (16 cores at 1.7× this VM, multithreaded), runs at 0.57–0.67 of real time on average, with the worst cases at 2.4–2.9.
- On one thread in a desktop browser it was about 8× slower than real time (0013, 2026-12-09, before later optimisations; not re-measured).
- The flight build reached about 1× on an iPhone only with 6 mm cells, 4 ms steps and Newton accepted early (lesson 7).
- Expect a gap of 5–20× at today's settings on firm snow. Measure it first (stage 0).

**Levers, in the order to try.** Each must pass the convergence gate below.
1. **Soft snow throughout, with the cell set by how far the ski sinks.** The user accepts an all-soft resort.
   - Cost follows the column count, which goes as 1/cell².
   - A ski base is about 0.13 m². In snow it sinks into by centimetres, the whole base is in contact, so the cell needs to resolve the sinkage and the base width, not a millimetre-wide edge strip.
     - At 10 mm that is about 1,300 columns per ski; at 20 mm, about 325.
     - A carving edge on hard snow at 0.5 mm touches more than 10,000.
   - Main's presets are all firm. By the catalogue's sinkage check (S7), none sinks like packed powder: `fsoft` sinks 3.8 mm standing against 1–3 cm. So the tangent needs a soft preset that sinks 1–5 cm, sourced as well as it can be (HANDOFF Open 6). It is both truer to the catalogue and cheaper.
   - `Snowpack::column_cell` is a sixteenth of the depth that reaches 1 MPa, clamped to 0.5–2 mm. Hard snow gets 0.5 mm. On soft snows the 2 mm clamp binds.
   - The flight build's deep snow resolved at 24 mm as it did at 6 mm: depth within 0.4 cm, speed within 0.4 m/s.
   - So test raising the clamp for snows that sink centimetres, for example to a fixed number of cells over the sinkage under a ski's weight.
   - **A rough estimate.** The flight build's iPhone logs show 1–4 ms of wall time per 4 ms step. That was at 6 mm cells with 5–400 columns per ski on piste, and Newton accepted early. Soft snow at 10–20 mm cells has a similar column count. Converged Newton costs perhaps 1.5–2× more. So expect roughly 0.5–2× real time on one thread, and less with two. The stage-0 probe replaces this guess.
   - **Measured on the cornering bench** (one GS ski, one thread, h = 2 ms, 2026-12-11; "The angulation hold, measured"):
     - **The cell is not the cost.** A step costs 3.0–3.3 ms whatever the cell, from 120 to 8,000 columns in contact. At 26,000 columns it costs 7.4 ms.
     - **The rings along the ski are the floor.** At 10 mm cells, ring spacing 10 → 40 mm (233 → 100 rings) cuts a step from 2.7 to 1.4 ms, and leaves the carve unchanged (R_path 21.3 → 21.5 m on R_e 20.3 m).
     - Ring spacing therefore joins the convergence gate.
2. **One snow per area.** Only one area is loaded at a time, so HANDOFF Open 3 (one snow per world) doesn't bind. Each lift's area has its own snowpack and cell.
3. **The step size, by snow.** `step_limit` gives soft snows 2 ms, capped by `STEP_MAX`. Test longer steps on soft snows under the gate. The flight build found 4 ms no costlier on average and 6–8 ms worse, but it ran loose Newton, so re-measure.
4. **Two threads,** a ski on each, through the core's pool (`EDGE_THREADS`).
   - WebAssembly threads need SharedArrayBuffer, so the page must be cross-origin isolated.
   - GitHub Pages can't set headers. The page's own service worker can add COOP and COEP to what it serves, in a few lines and with no dependency.
   - Check it on iOS Safari.
5. **WebAssembly SIMD** (Safari 16.4 and later) for the column loop, if the native/WASM identity can be kept (no fused multiply-add). Measure first.
6. **Landings.** Touchdowns set the worst stretches.
   - Shape steep landings in the park and under drops, as real jumps have.
   - Take a finer step at a touchdown (event location) instead of cutting the velocity.
7. **The renderer.** Draw one area at about 30 frames/s, with instanced trees and baked shading, to leave the CPU to the physics.

**Refused** (lesson 7):
- Newton accepted before it converges;
- a tolerance looser than the gate allows;
- cells or steps coarser than the gate allows;
- velocity cuts at landings;
- freeze margins wider than the golden tests allow;
- any fall decided by cost.

**The convergence gate.** For each snow and candidate setting, the quantities the player feels must stay within 5% of the reference, which is the cell, the step and the ring spacing halved twice:
- the carve radius at 25° and 45°, in Howe's band;
- the skid deceleration from 15 m/s;
- the hockey stop's time;
- the angulation hold and the grip cap: the most sideways force per unit of load with R_path ≤ 1.1·R_e, at 45° and 60° ("The angulation hold, measured");
- the landing's peak load and the air time on the kicker.

Record each setting in `docs/constants.md`.

**The stop rule.** If settings that pass the gate cannot reach about 0.8× on the phone, stop and report to the user: the measured speed, and what each further coarsening would cost in the gate. The user then chooses between slow motion and a known departure. Never coarsen silently.

**Game speed.** The worker paces the game to the wall clock and never runs fast. When it falls behind it says so: the HUD shows 1.00× or the lagging rate, as in the flight build. A governor may trade only the frame rate or the drawing, never the physics.

## The mountain
**Structure.**
- **The world is one large height field,** generated from a seed or baked into a file at build time, with a network of runs.
- **An area is what one lift serves:** a window of the field from the lift's top down to its base, with its runs. Only the current area is in the physics and drawn.
- **Each area holds its own lift (base and top) and the base of at least one other lift.** So every area has stations of two or more lifts, and the lifts form a connected graph: any area can be reached from any other.
- **Areas change only on a lift.** The ride is a short animation the player can skip, with no physics. During it the next area is generated or loaded, and the skis are placed and settled at the top station. Start from rest; never set a launch velocity in one step (the flight build's start hop).
- **The edges of an area are natural boundaries,** ridges, gullies, dense trees and rock, plus a rope line. Leaving the area ends the run and restarts at the last station. That is a game rule, outside the physics.

**An example lift graph:**

| Lift | Area | Terrain | Snow | Other stations in the area |
|---|---|---|---|---|
| A, Meadow chair | base area | greens (≤ 14°) and blues (14–25°) winding through trees and crossing; a beginner zone | soft groomed | B base, C base |
| B, Ridge express | mid-mountain | long blues, a few blacks, a tree glade | soft groomed | A base, D base |
| C, Park | terrain park | small, medium and large tables with steep landings; rollers; a big air; speed signs | soft groomed | A base, B base |
| D, Mogul chair | upper mountain | groomed blacks (25–35°), mogul blacks, steep glades | soft; moguls ungroomed | B base, E base |
| E, Cirque lift | double black | a cirque headwall (40–50°), chutes through rock, a cliff band with a sneak | powder once it exists (dependency 4); until then the softest preset | D base, F base |
| F, Summit tram | summit | exposed ridges, couloirs above cliffs, no-fall zones, mandatory airs | wind-packed (costly) or powder | E base, D base |

**Mix and consequence.** The flight build's levels were nearly all deadly. Here, consequence is rare and signed.
- **Rough share of the terrain:**
  - greens and blues 35%;
  - blues and blacks 25%;
  - park 10%;
  - blacks and moguls 15%;
  - double blacks 10%;
  - extreme 5%.
- **Each area has a main line** that a competent player skis at its rating on the first try.
- **Below double black, a fall only restarts the run nearby.**
- **Exposure (a fall that matters) lives only on the summit,** is signed, and always has a sneak line.

**Landings.**
- **The physics of the flight build's landings was right; its terrain was not.** Snow can't turn the velocity into it into speed along it, so that velocity must be absorbed by the legs plus the snow's compaction.
- **What sets the load is the landing angle.** At 20 m/s, falling at 35° onto a 33° slope, the velocity into the slope is 0.7 m/s, an easy landing. The same flight onto flat ground is 11.5 m/s, like a 6.7 m drop to the flat.
- **So every jump and drop lands on a slope that matches its flight**, as real jumps and big-mountain lines do. The landing's length comes from a point-mass trajectory (the flight build's park did this).
- **The snow on landings is deep and soft.** The goal-pressure legs pre-extend and spread the stroke.

**Rules for the generator.**
- **Runs** are splines down the mountain with a width.
  - The generator grades them: a smooth cross-slope and rounded rolls. It lines them with trees and lets them merge and cross.
  - A run's rating comes from its measured steepest 20 m: green up to 14°, blue up to 25°, black up to 35°, double black beyond that or with exposure or chutes. The sign must be true, so compute it rather than labelling by hand. These are rules of thumb, not a standard.
  - **Signs** stand at the top of every run and at junctions, with the name and the symbol: green circle, blue square, black diamond, double black diamond.
- **Trees** are instanced. Running into a trunk is a fall, a game rule as in the flight build, until obstacles are part of the physics.
- **Rock** is contact geometry carrying a code. A hard impact with it is a fall. Leave out the flight build's "no control on rock" and its knock-downs at a touch: the user disliked them. Rock as a material in the physics comes later.
- **Moguls** are part of the height field: rounded bumps in staggered lines down the fall line, as skiers make them, not random noise.
  - Bumps 0.6–1 m high at 3–5 m spacing reach a curvature of 1–2 /m.
  - That needs a finer grid there, 0.25–0.5 m. Check `terrain.rs` and the contact's curvature bound.
- **Curvature bound.** The flight build took one per level, over snow only, so that walls and lips don't force the snow to be round.
- **Exposure** comes from cliffs below the lines. A cliff is steep height field. A fall off one hands over to the ragdoll.
- **Starts.** Every top station sits on a slope. In soft snow a flat start stops dead.
- **Size.** An area of about 0.4–0.8 × 1–1.5 km on a 1 m grid is about a million points, 4–8 MB. Draw it at coarser detail away from the skier.
- **Steep terrain waits for columns along the surface normal** (dependency 1). Until then, vertical columns overweight a ski edged 45° on a traverse: ×1.45 on a 20° slope, ×1.82 on 30° (HANDOFF Open 4). Build the green and blue areas first.

**The map.**
- An overview of the whole mountain: a hillshade baked at build time, runs coloured by rating, lifts as lines, names.
- The player's dot and heading, and the current area outlined.
- A small map in a corner, and the full map in the menu. The map only shows where things are: the player skis there.

**Falls.**
- A fall is the balance failing (the fall observer above), or an impact the snow and legs can't take: the legs' skeleton stops reached above a load to be set and recorded.
- After a fall, the client's ragdoll plays (drawn only), then the player restarts at the last station passed.

## The client
- **Structure:** the WebAssembly core runs in a worker, with three.js bundled for offline use, as in the flight build.
- **Install and offline.**
  - It is an installable web app: a cache-first service worker stamped with the build's hash, a manifest and icons.
  - It is served from the repository's GitHub Pages under a new path (e.g. `/ski/`), leaving the flight build's path alone.
  - The user opens it online once and adds it to the Home Screen; after that it plays in flight mode.
  - Check offline in headless Chromium, and have the user check on the phone before travelling.
- **The HUD:** speed, game speed, area and run name.
- **A debug page:** the edge tried for and reached, the skid, the balance error, each ski's pressure against its goal, and the binding loads.
- **A short recorder.** The flight build's logs took too many tokens to read. "Copy report" gives one compact text of at most about 30 lines:
  - game speed: mean, 95th percentile and the worst 0.25 s window;
  - spikes counted by cause, with their total milliseconds;
  - the five worst spikes, one line each, with fixed fields: time, cause, ms, solves, iterations, columns per ski, speed, edge, load.
  - Full rows stay on the device and are exported only when asked.
- **The cosmetic body is drawn only.**
  - The pelvis is at the centre of mass. The trunk leans along the legs' mean line.
  - The legs are drawn by two-bone IK to the boots, with the shin following the boot's roll (locked ankle). The arms follow the lean.
- **The camera.**
  - Third person follows the direction of travel, not the pelvis.
  - First person looks where the body faces, with a wide field of view: 80° landscape and 95° portrait (the flight build's quick fixes).
  - There is a rear view.
- **Draw the snow near the skier with the physics' own interpolation.** In the flight build the drawn surface lay above the physics surface in hollows, and the skis looked buried.

## Tests: is it good?
- **The supplied design's scenarios:**
  - **Stand:** the leg force equals the body's weight within 1%, with under 1 mm of drift in 10 s.
  - **Steady carve on a 20° slope:** the radius is within 10% of the ski's measured radius at the measured edge, and the lean matches the balance relation, with the slope's share of gravity included.
  - **Slow carve at 4 m/s:** the skier falls inward.
  - **Edge catch on a hard ridge:** the caps saturate, and above some ridge height the fall observer fires.
  - **Pivot, weighted against unweighted:** more counter-rotation when weighted.
  - **Ski swap:** a 13 m sidecut against a 30 m one changes the radius, with no change in this layer.
- **The binding table** from step one, and the same six components recorded in play. The play values must stay inside the table's ranges and the human caps.
- **Bumps:** each ski's pressure held within a band over a mogul line at speed. Air only when the bumps outrun the stroke.
- **Headless tests** use the exact client mapping, and player-like scripts with random holds of edge, triggers and legs (lesson 5).
- **Feel metrics:**
  - the latency from stick to edge: 63% within 80 ms on unloaded skis, and whatever the snow allows under load;
  - how far the edge reached is from the edge asked;
  - contact breaks per second, and the share of time with one or both skis off the snow;
  - the RMS balance error, and falls;
  - the carve radius against Howe's;
  - the skid deceleration;
  - the hockey stop's time and distance;
  - the time to pivot from a straight run at 10 m/s, with and without a pop.
- **The behaviour catalogue** (`SET=free`, `docs/behaviour.md`) with the driver in place of the carriage. Its checks should pass as they do now. They are detectors, not targets.
- **The order table:** four scripted tests, each producing its named outcome:
  - a skidded turn;
  - a flat sideslip, then a hockey stop;
  - a tighter carve;
  - a caught edge and a fall.
- **Free-yaw linked turns,** triggers released, on soft and average piste, for 30 s, with no spin-out. If they spin out, stop: it is a physics question for the snow thread (HANDOFF Open 1), never a case for a yaw reflex.
- **Golden, identity and clippy** as in `CLAUDE.md`. A core change made for the game, such as the collinear legs, must leave golden identical.
- **On the phone:** the cost probe and the recorder.

## Stages, each something to play or watch
0. **A cost probe on the phone.** This is a page on GitHub Pages that runs three or four short scenarios: a carve, a skid and a landing. It runs them at main's settings and at the soft-snow candidates, and reports milliseconds per game second. The user runs it online. It comes before anything else, because it decides the snow and the scope.
1. **Step one, then the driver, headless,** in the bench crate. First the binding table; then the effort-driven model and the goal-pressure legs, with their measurements and tests, compared against the carriage.
2. **Cheap settings that converge:** the gate run per snow, and the results in `docs/constants.md`.
3. **A playable slice.**
   - One green and blue area with its lift (the ride stubbed), pad and touch controls, the cosmetic body, the camera, the HUD, and the map for that one area.
   - It is installable and works offline from GitHub Pages: **ready to play**. If time is short, this is the plane build.
4. **The mountain:** every area, the lifts, signs, map and transitions. The steep areas come after columns along the normal land.
5. **Optional, only once stage 3 is in the user's hands:** visible snow depth, then progression.

## Later (optional)
**Visible snow depth.**
- The physics already keeps every column's crushed depth (its memory). Draw that:
  - write the crushed depth around the skier into a texture, drawn as a displaced surface or a normal-mapped decal, so tracks show;
  - show trenches in powder;
  - add spray from loaded skis by slide, load and speed (the flight build's graphics).
- Draw the skis at their true depth, with the surface around them displaced by the memory, so sinkage reads.
- Make the snow legible (README Principle 6): deep snow looks deep and ungroomed off the piste, and groomers show their corduroy.

**Progression.**
- **Achievements are measured from the physics,** not judged by eye. Each earns money:
  - the first descent of each run;
  - each rating skied without a fall;
  - the summit lines;
  - top speed and air time;
  - a clean carve: slip under 2° through a whole turn;
  - a mogul line top to bottom without a fall;
  - park jumps landed.
- **A ski shop.** Each ski is a real `SkiModel` built from its geometry: length, sidecut radius, waist and stiffness.
  - So each one changes the physics honestly:
    - the speed √(g·R_sc) above which the full sidecut can't be used, and the wider radius the ski gives above it;
    - the turn radius R_sc·cos θ;
    - float in powder, from width and length;
    - edge hold on firm snow, from torsional stiffness.
  - Examples, length / sidecut radius / waist: a starter all-mountain at 170 cm / 15 m / 85 mm, a slalom ski at 165 / 12 / 68, a GS ski at 185 / 30 / 70, a powder ski at 186 / 20 / 112, a park twin at 165 / 18 / 90. Source the values from published specifications into `docs/constants.md` when built.
- **Progress is saved on the device.**

## Snow work the tangent does itself
It is learning work, on its own branch. Each item goes in the departure ledger until it is converged and checked. Then it comes back to main through the snow thread.
1. **A soft snow that sinks 1–5 cm** (S7), and its cell and step convergence. This is the cost plan.
2. **Columns along the surface normal** (HANDOFF Open 4), or accept the error knowingly: ×1.2 on a 15° slope for a 30° edge on a traverse, ×1.45 on 20° for 45°.
3. **The binding table** from main's benches (step one).
4. **The angulation hold** (HANDOFF Open 2): it holds (measured below). Repeat it with the grip cap at the chosen cell, ring spacing and step.
5. **Free-yaw stability** of carving skis (Open 1).
6. **High-speed carving.** Above √(g·R_sc) racers carve wider than Howe's radius. Check that the ski does too, with the body balanced.
7. **Powder** (Open 6), only if the soft snow needs it. Landings without velocity cuts (Open 8).

## The angulation hold, measured (2026-12-11)
HANDOFF Open 2 asked whether the column contact holds a snow resultant inside the ski's base normal, that is, an edge greater than the lean, at play cells. The flight branch had concluded it cannot.

**The bench.** `cornering gs` with `DRIVE=path DEMAND=k`:
- one GS ski on a carriage, 462 N on the snow;
- 12 m/s, yaw free, edge held, h = 2 ms, 1.5 s.

**The readings.**
- β is the resultant's angle from the vertical: the snow's side force over its vertical force, averaged over the second half.
- The angulation is θ − β.
- A hold means R_path within 10% of R_e.
- Load cv and the slip spread over the second half measure chatter.

**Angulation holds at every cell tried but one** (20 mm at 60°, sinkage 14–18 mm).
- The edge is a 90° wedge. The base wall and the inside side face together support any resultant between their two normals, from θ down to −(90° − θ).
- A resultant inside the base normal loads the side face, and the edge digs in.

The largest angulation tried at each setting:

| Snow (sinkage) | Cell | Angulation, 45° / 60° edge | R_path/R_e | Load cv | Slip spread |
|---|---|---|---|---|---|
| Stuben, H_V 0.67 (1.2–1.4 mm) | 0.25 mm | 34° / 45° | 0.99 / 1.00 | 0.01 / 0.00 | 0.01° / 0.00° |
| | 2 mm | 33° / 42° | 0.99 / 1.01 | 0.10 / 0.07 | 0.07° / 0.13° |
| | 4 mm | 34° / 37° | 1.00 / 1.01 | 0.07 / 0.06 | 0.28° / 0.20° |
| | 6 mm | 43° / 60° | 0.95 / let go after 1.2 s | 0.17 / 0.16 | 0.37° / 0.53° |
| soft, H_V 0.003 (11–18 mm) | 2 mm | 54° / 50° | 1.06 / 1.00 | 0.00 / 0.01 | 0.01° / 0.02° |
| | 10 mm | 43° / 40° | 1.00 / 1.02 | 0.02 / 0.06 | 0.12° / 0.29° |
| | 20 mm | 36° / — | 1.02 / runs straight | 0.09 / 0.18–0.29 | 0.31° / 0.6–0.7° |
| soft, H_V 0.001 (17–25 mm) | 10 mm | 49° / 34° | 1.08 / 1.09 | 0.02 / 0.03 | 0.07° / 0.11° |
| | 20 mm | 39° / 21° | 1.09 / 1.26 | 0.05 / 0.06 | 0.36° / 0.88° |

- **Low edges.** At 15° and 25° with a near-vertical resultant (12–27° of angulation):
  - Stuben at 2 mm runs on the edge line.
  - Soft snow at 10 mm runs 6–9% tighter than the edge line, with a slip of +0.3°.
- **Static holds.** V = 0 at 45°, with the resultant 17–31° from the vertical. Every cell settles, with no creep:
  - 0.7–3.2 mm on Stuben at 0.25–6 mm cells;
  - 2.9–5 mm on soft snow at 10 mm;
  - 1.2–11 mm at 20 mm cells.
- **Not run:** a dynamic edge change. The bench holds a fixed edge.

**The flight branch's conclusion came from its cells, not the snow.**
- At its 6 mm cells on firm snow, the hold is there on average, with 43° of angulation at 45°.
- The load, though, swings with a cv of 0.15, and the slip by 0.4°. The extreme case (a 60° edge with a vertical resultant) lets go.
- A rider tuned against that load chatters, as the flight branch's notes say.

**The limit is on the other side: the grip cap.** A resultant on the base normal does not hold.
- Static, at 45° on Stuben:
  - 0.8·tan θ (6° inside the normal) settles after 5.5 mm;
  - 0.9 (3° inside) creeps 98 mm in 1 s;
  - 1.0 slides away.
- Moving, the ski holds:

| Snow | 45° edge | 60° edge |
|---|---|---|
| Stuben, 0.25 mm | β 29° at 1.08 (angulation ≥ 15°); 33° runs 1.2× wide | β 37° at 1.13 (≥ 23°); 41° runs 1.35–2× wide |
| soft H_V 0.003, 10 mm | β 19° at 1.05; 30° runs 1.18× wide | β 33° at 1.15 (2 mm cell); 39° runs 1.26× wide |
| hard H_V 10, 0.25 mm | β 25° already 1.15× wide | β 26° at 1.4× wide, with load cv 0.5 |

- **This is the snow's sideways limit, not a yaw spin-out.** With yaw locked to v/R_e, the ski skids out sideways instead, with slip of −17° to −50°.
- **The step changes nothing.** At h = 2, 1 and 0.5 ms the 45° Stuben reading moves by under 1°, and R_path stays at 31.3–31.7 m. Soft snow at 10 mm gives the same readings at all three steps.
- **The mechanism is 0010's "Why a cap".**
  - A wedge pushed straight into the columns gets no net sideways force.
  - A sideways force needs the side face to unload.
  - In a carve, that takes the ski drifting out of its own groove.
- **These caps are lower than 0010's table.** That table gives 0.79 at 45° on Stuben from FREE runs; this bench gives about 0.56. The benches differ: here the drive carries part of the turn. The two have not been reconciled.
- Real racers carry more sideways force with less angulation (0010; HANDOFF Open 5).

**What it means for the tangent.**
- **Angulation is a requirement, not a style.** In this snow the resultant must sit at least about 15° inside the base normal at 45°, and at least 23–27° inside at 60°. Otherwise the ski washes out.
  - The balance law ("The model") must keep the edge that far above the lean. Its ±35° limit allows it.
  - The outside ski carries about 0.35–0.75 g sideways per g of load: more at higher edges, and less in soft snow at 45°.
  - The carved radius is therefore at least about v²/(0.75·g): 20 m at 12 m/s, 54 m at 20 m/s. Tighter turns skid.
  - That is the model, not a tuning choice. Whether real soft snow carries more is Open 5.
- **The cell in soft snow should be at most about 0.7× the sinkage.**
  - 10 mm cells are clean from 11 mm of sinkage.
  - 20 mm cells lose the 60° carve at 14–18 mm of sinkage, and are noisy at 17–25 mm.
  - Firm snow holds on average up to 4× its sinkage, but chatters beyond about 1.5×.

## Reuse from the flight branch
**Never merge `claude/flight-game`.** Copy specific files only after reading them.
- **The client:**
  - the web-app pieces (`sw.js`, the manifest, icons, `offline.py`);
  - the gamepad and touch-stick code;
  - the spike recorder;
  - the ragdoll (drawn only);
  - the cameras;
  - the scenery (trees, far ranges, sky);
  - the venue code (gates, park) as a reference.
- **`play/`:**
  - the terrain ideas in `levels.rs`: lines of different consequence, speed signs from point-mass ballistics, landings shaped to return to the base slope;
  - `events.rs` for gates and timing.
- **Never port:**
  - the upright assist, the rider crate, `AUTO_SKID`;
  - the soft landing, the skating force;
  - Newton's effort levels (early acceptance), the 0.3 mm freeze margin, the 6 mm cell;
  - zeroed controls on rock, landings judged by tilt, falls decided by cost.

## Risks
- **The phone's gap may not close** at converged settings. Apply the stop rule.
- **Free skis may spin out** (Open 1). That is physics, not a case for a reflex.
- **Placing the centre of mass on the resultant could feed chatter back** (lesson 4). Perfect state helps, but the force itself chatters on firm snow. Smooth it over at most 30 ms, feed forward from the command, and measure.
- **The hip target in the ski's frame closes a loop through the contact,** because the snow's roll moves the target. Measure chatter, and soften the compliance before adding any filtering.
- **The point mass has no roll or pitch inertia,** so airs and spins need the rigid-body upgrade.
- **Moguls and cliffs strain the height field.**
- **Offline play** must be checked on the device before the flight.
- **The six-axis estimates may be off.** Source them before tuning caps to them.

## Build results (2026-12-11, branch `claude/stoic-allen-7311eq`)

The prototype is played at `/ski/` on GitHub Pages (`clients/ski`). Measured, native, on the 4-core VM unless stated.

- **Body: the two-ski platform** (the user's picture). One body carries the skier's mass. Each foot is the ski rod's body under the toe piece, on `skier::Legs`. An upper-body yaw inertia (1.8 kg·m²) takes the rotary effort's reaction.
  - The boot bodies and their bindings were the solve's stiffest part: dropping them took Newton iterations from about 7 to about 5.5 a step and halved the cost.
- **Balance hold (departure):** a capped torque on the platform, aimed at the specific force from the motion (yaw rate times speed across, the support's change of speed along).
  - Reading it from the platform's own acceleration fed its tipping back (lesson 3), and reading it from the boots' velocity was too noisy.
  - At the specified cap of 100 N·m the platform falls at turn changes at 7 m/s or more: the lean reaches 9° or more, and gravity's moment there equals the cap.
  - The game ships with 250 N·m. This is a help from outside, logged as the hold's work.
- **Crossover (in progress):** a width bar between the feet, with each leg's sideways axis a capped 600 N actuator aimed by the driver at the balance line. Not yet stable under a square-wave script.
  - The steer-into-the-fall edge term pumped the edge to 48° and is off (`KSTEER`).
- **Cost:** split per phase (`ski/examples/run.rs`). At default fidelity, line search was 2.3 s and residual plus Jacobian 2.4 s of 5.8 s per game second; retried steps were 121 of 3000. So the cost was solver work, not the contact.
  - The flight build's opt-in solver settings were ported to the core (off by default; golden identical): iteration budget, line-search c2, guess without extrapolation, frozen-column margins.
  - At tolerance 1e-3 (the flight build's), iterations fell from 5.6 to 1.9 a step and the cost to 2.5–3.0 s per game second on one core.
  - c2 = 0.9 broke the solve. Station spacing 150 mm cost more.
- **Not yet done:** the convergence gate at the game's settings against the reference (runner `SCRIPT=carve|stop`). WebAssembly threads (`coi-serviceworker`). Real-time play on the phone: the game runs in slow motion, and its HUD shows the factor.
