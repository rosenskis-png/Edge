# Edge

A big-mountain freeride ski game built on real ski–snow physics: a body standing on two flexible skis, on snow that behaves like a layered material. It is not a vehicle driving down a road.

**Status:** pre-Milestone 1. Nothing is built yet. This document is the vision and the rules everything gets measured against.

---

## Why this exists

Ski and snowboard games are often fun, but nearly all of them play like a gravity-powered racing game with a skiing skin. Judging by how they play, they share one model:

- **The skier is a vehicle.** It is a rigid body with a heading, and the stick steers it: it sets the turn rate, capped by a "grip" value.
- **The snow is a road.** It is a surface with a friction coefficient. "Powder", "ice" and "groomed" are just multipliers on grip and drag.
- **The body is decoration.** An animation plays on top of the vehicle, and falls happen when some number crosses a threshold.

So it always feels like driving a soapbox car down a road dressed up as a mountain.

Real skiing doesn't work that way. **You never steer a ski.**
- You tip it and move your weight, and the ski bends against the snow and carries you around an arc the snow allows.
- The snow is a material: it compresses, breaks, holds, floats you or throws you, and remembers where you've been.
- Your legs are the suspension, so every roller, compression and chunk of crud goes through your body.

## The thesis

Replace each piece of the soapbox car with the real thing:

| Arcade model | Edge |
|---|---|
| A rigid vehicle with a steering input | A body standing on two flexible skis, controlled by tipping, pressure, flexing/extending and rotating |
| A road with friction coefficients | Snow as a layered, uneven material that deforms, breaks and remembers |
| Animation over a vehicle; falls on thresholds | A physical rider whose balance can genuinely succeed or fail |

Racing simulators spend most of their compute on four tyre contact patches. Edge spends it on two skis and the half-metre of snow under them. The rest of the mountain is static geometry.

## What it should feel like

These are the acceptance targets. They are moments an arcade model cannot produce. Each must come out of the physics, never be scripted.

- **Firm morning corduroy.** The ski bends, locks into the arc and loads you up, then springs you into the next turn.
- **A shaded ice patch mid-turn.** The sound turns to a scrape, the edge chatters, and you have to soften.
- **Dropping into a powder bowl.** Your speed settles on its own and the skis rise and plane. Sit back and the tips come up; lean too far forward and they dive.
- **Afternoon chop.** Your tips get knocked around and you have to stay centred and strong.
- **Breakable crust.** It holds, then suddenly doesn't.
- **A compression at the bottom of a steep.** You feel it fold your legs.
- **A cliff landing.** Landing in deep snow and landing on hardpack are completely different events.
- **Spring corn.** It's buttery and smearable over a frozen base.

The terrain and atmosphere to aim for: Telluride, Aspen Highlands, Crested Butte extreme terrain, and Alaskan heli-skiing.

---

## Principles

These decide every argument. Any change that conflicts with them is wrong, even if it makes the game look better sooner.

1. **The physics is never bent.** Every external force on the skier comes from contact with snow, terrain or objects. There are no assists, no steering forces, no correction torques and no outcome-specific terms.
2. **Compromises live only in the interface.** A real skier's nervous system cannot be squeezed through a controller, so the link between the player and the simulated body has to be designed. Any unrealistic part must pass one test: *could a real expert's nervous system do exactly this, with the information it actually has?*
3. **Split control by speed.**
   - **The player is the conscious skier.** They make the slow, vision-based decisions: line choice, when to start a turn, how hard to commit the edge, fore/aft pressure, and anticipating pops and absorptions.
   - **The rider model is the trained nervous system.** It runs the fast loops: tracking the lean the player asked for, reflex absorption, ankle stiffness, catching slips.
   - Reaction times, strength and senses are all human-limited, so the rider can fail.
4. **Control the body, not the path.** Inputs are body movements: tip, pressure, extend, rotate. There is never a heading, a turn radius or an edge-angle target. The rider's goal is "carry out the commanded movement without falling", not "stay balanced". Moving across the skis into a new turn is a deliberate imbalance, so a controller that always balances takes over turn transitions and you're driving again.
5. **Put fidelity where it's felt.** Resolution goes to the ski–snow contact and the body. Everything the player cannot feel is simplified without guilt.
6. **Feel is perceived, not simulated.** If the player can't perceive the realism, it is indistinguishable from randomness. The camera, sound and visuals are driven by the physics and are part of the core, not polish.
7. **Honesty is checked, not promised.**
   - **List of unreal elements:** every unrealistic element is written down with its justification ([below](#list-of-unreal-elements)).
   - **Documented constants:** every physical constant records its source and its plausible range.
   - **Convergence:** results must not change when the time step or resolution is halved. Otherwise we are tuning numerical side effects, not physics.
   - **Limited senses:** the rider controller sees only what a human could sense, with human delays.
   - **Interface separation:** the controller can only output joint torques, and the physics only accepts external force from contact.
8. **The stop rule.** If a gate fails and the only available fix is a term that exists to produce an outcome, work stops and the failure is reported. Nothing gets patched to make a demo. A milestone that honestly fails beats one that is faked into passing.

---

## Platform and workflow

- **Final target:** a desktop PC (RTX 5080 class) played with a PS5 DualSense controller.
- **Development:** done from a phone until the game nears completion. Every build produces a URL that runs in a phone browser, and headless tests run in the cloud.
- **The gamepad is the reference controller from day one.** The DualSense pairs with phones over Bluetooth and works through the browser's standard Gamepad API, so the physics and controls are tuned on the controller the game ships with. Touch controls exist for quick checks but are never the tuning reference.
- **One physics core, two builds.** The core is Rust. It compiles to WebAssembly for the phone client and to native code for the desktop game and the test runner. Both builds must produce **bit-identical results**. That rules out the platform's own math library, since system `sin`/`cos` differ in the last bits between targets. Both builds use one software math library, and the builds are compared in CI.
- **Fidelity levels.** The phone may run a cheaper level, such as fewer contact points or a coarser time step, while the desktop runs the full one. This is only allowed because of the convergence rule: a lower level may lose detail, never change behaviour.
- **Replays.** A run is fully described by its starting state plus its input log. A run recorded on the phone can be replayed headless in the cloud, frame for frame, to find out what went wrong. This is the main troubleshooting tool.
- **Desktop-only features come later.** These include DualSense haptics and adaptive triggers (for example, trigger resistance following leg load) and high-end rendering. They need native APIs and arrive with the desktop client. They must stay driven by the physics.

---

## Architecture

```
core/          Rust library. Physics: skis, snow, rider body, contact, solver, rider senses.
               No engine, renderer or platform dependencies. Deterministic.
               Takes joint torques in; gives out simulation state and rider senses.
rider/         The rider's nervous system: player inputs + rider senses → joint torques.
               Isolated from core internals by the interface (see Principle 7).
bench/         Headless test fixtures and checks (native). Physics claims, convergence, replays.
clients/dev/   Phone-friendly web development viewer (WebAssembly core + a lightweight renderer):
               the test bench, debug overlays, telemetry, replay capture.
clients/game/  The desktop game client. Engine and renderer decision is open (see below).
docs/          Design notes, the documented-constants list, decision records.
```

The dev viewer is a permanent laboratory tool, not a prototype of the game renderer. The physics core never depends on either client.

## The physics model

### Skis
- Each ski is a free rigid body that can also flex. It is a chain of segments that bends in both directions and twists, so its natural vibration modes (roughly 10–100 Hz) emerge. That gives chatter, rebound, and the difference between a damp ski and a lively one.
- **A ski is defined only by how it's built:**
  - outline (tip, waist and tail widths and positions);
  - thickness profile;
  - laminate stiffness;
  - camber and tip/tail rocker;
  - mount point;
  - stand height;
  - edge bevel and edge radius.
- **Everything else is derived and never read by the physics:**
  - bending stiffness `EI(s) = E·w·t³/12`;
  - torsional stiffness `GJ(s) ≈ G·w·t³/3·(1 − 0.63·t/w)`;
  - mass, and the sidecut radius printed on the topsheet.
- Contact points sit along the length and across the width, on both edges, the sidewalls, the tip, the tail and the binding.
- **The edge geometry matters.** The roundness of the edge decides which way the snow pushes back. A shallow bite on ice with a dull edge pushes more upright, so it grips less. Sharp versus dull must matter on ice and barely matter on soft snow, as it does in reality.

### Snow
- **Snow is a material, not a surface.** Each snow patch is a small stack of layers, each with its own density, strength and stiffness. Its behaviour:
  - It springs back a little at first, then crushes permanently, and gets harder as it compacts.
  - It fails sideways in shear, which is how an edge platform blows out.
  - In loose snow, the momentum of the displaced snow adds resistance that grows with speed. This produces powder float, planing and tip dive.
- **Layers** produce breakable crust, dust on crust, corn over a frozen base, and powder over a firm base.
- **Unevenness at ski scale** (tens of centimetres) produces crud, chop and shaded icy patches. It comes from processes such as wind loading, sun by aspect, refreezing and skier traffic, never from hand-placed patches.
- **Memory has two scales:**
  - **Short-term, per ski.** The groove the tip cuts is what the tail rides in moments later. This makes the transition from carving to skidding happen below one degree of slip, and makes edge catches possible: a leading edge driven into uncut snow.
  - **Long-term, coarse.** Tracks in powder and terrain that stays changed.
- **Same law everywhere.** Ice is the same material law at very high hardness, and slush is the same law when wet. Rocks are non-penetrable, high-friction material in the same field.
- **True static friction.** A ski can stand still on a slope and an edge can hold. No speed-based smoothing is allowed to make things creep.

### Rider
- **About six bodies:** pelvis, torso and two legs (thigh and shank). Boots are fixed to the skis through bindings that release under realistic torques, and the boot's forward flex is a stiffness.
- **Joints are driven by torque motors** with human strength limits, adjustable muscle stiffness, and realistic delays: about 30–80 ms for reflexes and about 150 ms for voluntary movement.
- The difference between flexed and straight legs is a real mechanic: you get more edge control and more absorption when flexed.
- **The rider's nervous system** works from human senses: the inner ear (acceleration and lean), foot pressures and joint angles. It carries out the player's body commands with human limits and can genuinely fail.
- **Start with a hand-built controller** based on a few general balance principles, with nothing specific to any terrain or snow type. Revisit only if it demonstrably fails to generalise.

### Solver
- One coupled solve of the whole system: skis, rider, bindings and contacts. Subsystems never pass each other values from the previous step, and nothing quietly falls back when a solve fails.
- **The first candidate** is many small XPBD-style steps, a common simple and robust physics approach. **The alternative** is an implicit Newton solve. The Milestone 1 checks decide, and the decision gets recorded.
- Real masses everywhere. The step rate is around 1–2 kHz and must pass the convergence check.

### Feel channels
All of these are driven by the simulation:
- **Camera mounted on the simulated body.** The view is carried by the rider's head and stabilised the way human eyes stabilise, so compressions, chatter and crud hits come through. Any chase view rides with the body, not with a smoothed point.
- **Sound generated from contact.** It depends on slip speed, snow hardness and type, and edge vibration: squeaky cold, scraping ice, near-silent powder, slush hiss.
- **Visuals driven by snow state.** Tracks are the real groove, spray is the snow actually displaced, and the visible rider shows the real posture.

---

## Controls (initial mapping, to be tested)

| Input | Body movement |
|---|---|
| Right stick X | Tipping / edging: tip the feet and knees |
| Right stick Y | Fore/aft pressure: ankles and hips |
| Left stick Y | Flex / extend: absorb, load up, unweight; a quick extension pops |
| Left stick X | Rotary: steering effort from the hips against the upper body |
| Triggers, buttons | Reserved: tuck, pole plants (later) |

Every input is a body movement. None sets the state of the skis.

---

## Milestones

### Milestone 1 — one ski on a test bench
A carriage loads one ski through a binding. It is explicitly a test fixture, like a real ski-testing machine, and has no rider and no game. The ski runs on layered, uneven snow with short-term memory and true static friction. The dev viewer shows it running on a phone.

**Gate.** All of these must pass with zero unreal terms:
- Penetration depth falls within sourced ranges for each snow type.
- Bending and twisting match analytic beam results, and vibration frequencies are plausible.
- The ski holds still on a slope.
- A groove forms and the tail rides in it.
- The carving radius falls within the measured band around Howe's formula, the classic sidecut prediction (`R ≈ R_sidecut · cos θ`, where θ is the edge angle).
- The carving speed limit `v² ≲ g·R·tan θ` emerges on its own.
- The transition from carving to skidding emerges on its own.
- Breakable crust breaks under load and holds under less.
- Results don't change when the time step or resolution is halved.
- The native and WebAssembly builds give identical results.

### Milestone 2 — two skis and the rider in one test bowl
A single bowl containing every snow type. The six-body rider is driven by the hand-built controller, with player body commands coming from the DualSense, phone touch or keyboard. The three feel channels are included.

**Gate.** Using body commands only, with no assists:
- stand still
- traverse
- sideslip
- snowplough
- link carved turns
- catch an edge
- fall plausibly

Additionally, the snow types must be distinguishable with your eyes closed, by sound and by how the rider's body moves.

This is the make-or-break milestone. **There is no mountain until this bowl feels incredible.**

### After that, in order
1. Controls and feel tuning. Only the rider controller's settings, human limits, camera and sound get tuned, never the physics.
2. The mountain. A fictional big-mountain range built from public-domain US elevation data (USGS 3DEP lidar) plus small-scale detail. The skiable surface comes from snowpack processes acting on the ground shape: pillows, wind lips, cornices, rocks through thin cover, filled-in gullies, sastrugi (wind-carved ridges), sun crust. Snow-state data is streamed only near the player. No real resort is recreated or branded.
3. The desktop client: native rendering, DualSense haptics and adaptive triggers, high-end visuals.
4. Game layer: scouting a line from the air before dropping in, restarts, and a ragdoll once the physics decides you've fallen.

### Deliberately deferred
- Machine-learned controller (only if the hand-built one fails to generalise).
- Poles.
- Phone haptics and gyro controls.
- Sluff and avalanches.
- Fatigue.

---

## List of unreal elements

**Accepted.** These are explicit and bounded, and each passes the test from Principle 2:
- The rider's nervous system is an idealised trained expert. The player inherits that skill; their own skill lies in reading snow and terrain and in timing.
- The out-of-body camera view.
- Scouting a line from the air. This one is actually realistic: heli skiers choose lines from the helicopter.
- Smoothing of controller input noise.
- Restarts and checkpoints.
- A ragdoll after the physics has decided a fall.

**Omitted for now.** These are simplified away and listed so it's honest:
- poles and arms (arms are lumped into the torso)
- fatigue
- fear
- sluff and avalanches
- temperature-dependent glide

**Refused:**
- Any external force or torque not produced by contact.
- Any controller input a human couldn't sense.
- Direct targets for ski state (edge angle, heading, speed).
- Constants tuned to produce an outcome.
- Logic specific to a terrain or snow type.
- Fallback paths that hide a failed solve.

---

## Lessons from the first prototype

An earlier single-file browser prototype had a carefully derived contact law and an honest list of its own shortcuts. It failed in ways this design is built to avoid:

- **Detailed contact maths, but the parts that move were missing.**
  - The ski had no mass perpendicular to the snow and was pinned to the terrain.
  - The ski had no roll freedom.
  - The rider was a single point mass.
  - There was only one ski.
  - The snow had no memory.

  Every workaround it added patched one of those gaps.
- **It became an autopilot.** The player set the edge angle directly. A balance rig with no delay and unlimited strength held the rider upright, and a yaw reflex held the skid angle. With the reflex off, every ski spun out within seconds of ordinary turns.
- **The tests checked the workarounds, not the physics.** Its showcase carve was measured over a narrow window and broke into a skid just after it. Its robustness test counted 24 out of 24 spin-outs as a pass.
- **Speed-smoothed friction meant nothing could stand still.** Holding an edge until the ski stopped made it slowly rotate and slide backwards.
- **Menus and multiple skis were built before the core worked.**

**What carries over:**
- Describing skis purely by how they're built (formulas above).
- The shape of the snow's crush law, `p(δ) = min(kₑ·δ, p₀ + h·δ)` (δ = penetration depth), as the starting point for the new snow law.
- The idea that edge roundness decides the direction of the snow's push.
- The carving speed limit as a check.
- The habit of testing real-world physical claims, never designer outcomes.

---

## Open decisions

| Decision | How it gets decided |
|---|---|
| Solver: small XPBD-style steps vs an implicit Newton solve | Milestone 1 checks (accuracy, convergence, cost) |
| Desktop game client: one Rust/wgpu app for both web and native, or a native engine (e.g. Bevy, Godot, Unreal) hosting the core | After Milestone 2, when visuals start to matter |
| Lightweight renderer for the dev viewer | Simplest option that runs well in phone browsers; it is a tool, not the game |
| Where to host each build URL for phone testing | Milestone 1 setup |
| Whether the hand-built rider controller generalises across terrain | Milestone 2 gate and later terrain tests |
