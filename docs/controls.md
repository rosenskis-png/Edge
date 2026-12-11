# Controls: the intended PS5 scheme

**Status: reference for the game. Not built.** The bench drives the skier from code (decision 0017). This file records the control scheme the user described, so the skier's legs and balance get built toward it.

## The principle

- **Ski on snow is honest physics.** The snow, skis and bindings take no terms that exist to produce an outcome (README Principles).
- **The body is game-tuned.** The skier's "brain" sees the whole state, with no delay and no noise. It turns the player's inputs into leg targets and plays an expert who helps the player.
- **The body acts on the skis only through its legs.** These are internal forces between the body and the boots. The body's strengths and gains are game feel, not provenance items (0017).
- **No nervous system.** There is no inner-ear or reflex model. The body does what plays best, as long as it looks and feels like real skiing.

## The pad

| Input | What the player means | How it maps onto the skier |
|---|---|---|
| Left stick, left/right | Turn. Sets the edge angle; the torso follows. The simplest control: a beginner using only this turns competently on easier terrain. | A target edge angle in the skis' own frame. The balance controller picks the lean. At low speed, full stick asks for more edge than balance allows (catalogue 7.22), so the brain limits the edge to what it can balance. |
| Left trigger, 0–90° by depth | Rotate the skis counter-clockwise relative to the direction of travel: a sideslip angle. | With the right trigger, split into a common part (L − R) and a splay part (min(L, R)). Both act as leg yaw torques. |
| Right trigger | The same, clockwise. | |
| Both triggers | Fully pulled: snowplough. Other depths: the inside ski runs less parallel. | The splay part is the wedge. |
| R3 click | Reverse the camera to look over the back. | Camera only. |
| Right stick, untouched | The expert absorbs bumps as well as possible. | Leg mode Absorb (0017). |
| Right stick, up | Straighten and stiffen the legs. | Leg mode Stiff. |
| Right stick, down | Tuck. Going from neutral to down is not fast enough to lift the skis off the snow. | Leg mode Tuck. |
| Right stick, flick from down to up | Jump. | Leg mode Extend. The jump comes from the speed of the extension against the legs' force–velocity limit, not from a scripted impulse. |
| Left stick, in the air | Gentle fore/aft and up/down control. | Angular momentum is conserved in flight. Control only re-orients the skis relative to the body (and moves the body relative to the boots); it cannot add rotation. Rotation comes from the takeoff. |

## Stick and trigger: the order matters

"Left" and "right" in the stick mean the skis' own edges. With the skis turned 90° left of travel, their left edges trail and their right edges lead. That one convention lets three of the four combinations below come out of the physics with no rule.

| Order | What the player gets | Physics |
|---|---|---|
| 1. Stick left, then left trigger | A left turn that skids to bleed speed. | The skis rotate further into the turn than the path. The tails wash out toward the raised outside edges, and a skid's braking grows with sideslip and edge (3.34). This emerges. |
| 2. Left trigger fully, then stick left | The skis rotate 90° left of travel and sideslip with little braking. Then the left edges come on for a hockey stop, harder with more stick. | A flat ski at 90° slides on friction alone (3.35). The left edges are the trailing ones, so edging them is a hockey stop whose braking the edge angle sets (3.36). The brain holds a couple of degrees on the trailing edge while flat, because base friction acts below the centre of mass and rolls the skier over the leading edge. That roll is the mechanism of a catch. This emerges, with that one brain behaviour. |
| 3. Stick right, then left trigger | An aggressive right carve at speed: the slalom and GS trick for keeping turns tight at the highest speeds. | Rotating the tips out of an engaged carve would push the down edge sideways into the snow, which is a catch. An expert doesn't do that. While carving, the opposite trigger becomes a forward shift of the centre of mass that loads the shovel, and the ski's own bending tightens the arc. This is the brain's interpretation, not a snow term. |
| 4. Left trigger, then stick right | The skis go flat across the hill, then the downhill edges dig in: an edge catch that throws the skier over. | Edging the leading edges catches them (3.37, 4.05). This emerges; the brain doesn't prevent it. |

**The latch.** Orders 3 and 4 end with the same inputs and give opposite results, so the trigger's meaning latches at the moment it is pulled:

- If the skis are carving the other way (edged, loaded and turning), the trigger means forward pressure.
- Otherwise, it means rotation.

Open: what releases the latch, whether letting go of the trigger or the edge passing flat.

## What the physics will push back on

- **Rotation needs a reaction.** The legs' yaw torque is internal, so turning the skis turns the body the other way unless the snow anchors the skis.
  - Flat, sliding skis anchor little, so the body counter-rotates. Both skis and boots are about 1.2 kg·m² in yaw; the body is about 1–3 kg·m², more with the arms out.
  - Edged skis anchor yaw through the side force along the edge, and the body unwinds against them. This is the real wind-up and pivot mechanism.
  - The camera should follow the direction of travel, not the pelvis.
- **A pivot under full weight is slow.** Yaw resistance rises with load (catalogue 3.25); an unweighted ski yaws almost freely (3.24). For order 2 to feel fast from a straight run, the brain should unweight briefly as the trigger comes on. That is a quick flex and extend of the legs, which is an internal force. It must never be a torque applied to the skis from outside.
- **If a pivot still feels slow,** the levers are the body's yaw inertia and the legs' yaw strength. Both are game feel.

## Lessons from the flight prototype (for the skier rebuild)

The flight build (branch `claude/flight-game`, 2026-12-10 and 11, not merged; its record is `docs/functional-branch.md` there) put a playable skier on this snow model. The skis behaved like skiing, but the control layer made it play badly. Each failure below gives a rule.

1. **The player asked for an outcome.**
   - `tip` asked for a sideways acceleration. A rider brain turned that into a lean, held within 15–20° of the lean the measured turn already supported. The lean was filtered by a 50 ms delay, 40 ms of smoothing, τ 0.15 s twice, and a 3 rad/s cap.
   - The boots followed the trunk, so the edge came at the end of that chain, and the snow could veto it.
   - *Rule:* the sticks set what the snow consumes (edge, skid angle, leg load), in the snow's frame. The turn is the snow's answer.
2. **Edge = lean.**
   - The boot targets lived in the trunk frame, so the body's lean set the edge.
   - That removed angulation, and gave the play note "the lean drops you into the slope". It also closed a positive loop: lean from the felt turn, then more edge, then more turn. It was patched with a gain.
   - *Rule:* the edge is set against the snow. The brain splits it between inclination and angulation (knees and hips; the shin is locked to the boot) to stay balanced.
3. **An external torque held the trunk.** It was 30 kN·m/rad, later 6, plus a yaw hold to the direction of travel.
   - Swinging the leaned body upright about its pinned feet drove the feet into the snow at every transition: 2–3 g, then off the snow.
   - The yaw hold gave every pivot a free reaction, so pivots were too easy.
   - *Rule:* no external wrench on the body. Every actuator is internal, so every reaction goes through the snow.
4. **Setpoints came from the felt foot force.**
   - On firm snow its direction follows the edge, so following it is circular. In the air it is drag, about 0.1 g.
   - Delayed and smoothed, it fed chatter back as edge limit cycles of 35°↔62° at 3 Hz. A lagged airborne flag switched postures in mid-air.
   - *Rule:* the game brain uses model state and the terrain ahead, with no reflex delay. It blends by contact state, never by a lagged threshold.
5. **Inputs were coupled behind the player's back.**
   - The client added skid to every lean (`rotary` += 0.2·`tip`), so every default turn skidded. At each transition the edged feet were flipped about 28°, which dug in and hopped.
   - The headless tests ran without that coupling until the last pass.
   - *Rule:* one input, one physical quantity. Any coupling is a documented mechanic, like the order latch above. Tests drive the exact client mapping with player-like scripts.
6. **Cheats sat under the player.**
   - Velocity into the snow was cut to 15% before every landing, and the integrator reset. There was a skating force, zero control on rock, and thresholds that judged landings and falls.
   - Each cut the link from what the player does to what the snow does. The landing cheat also hid underdamped legs.
   - *Rule:* none in the snow, skis or body. A fall is the balance failing.
7. **Fidelity was bought below the edge's scale.**
   - The build ran:
     - 6 mm cells on piste, where this repository's play rule is 0.5–2 mm, cornering converges at 0.125–0.5 mm, and the steel edge is 2 mm;
     - Newton accepted after 3 iterations under a 3 m/s correction;
     - tolerance 1e-3 (1e-5 here);
     - column lists frozen within 0.3 mm.
   - It then concluded that firm snow gives no shear across the base, so angulation "can't be expressed", and rebuilt the rider around edge = lean.
   - Measured since (0018, "The angulation hold, measured"): the column contact holds 20–45° of angulation at 0.25–6 mm cells on firm snow.
     - At 6 mm the hold is there on average, but the load swings (cv 0.15) and the most extreme case lets go.
     - What the flight branch saw was chatter from its cells, not missing shear.
   - *Rule:* the snow runs at a converged cell. Cost is found elsewhere.
8. **Gains were tuned on a wrong structure.**
   - Three rider rewrites and their gains (`lead`, `lat_gain`, the assist's stiffness) traded hops against turning. The version kept held by turning timidly.
   - The metrics counted hops, not response.
   - *Rule:* measure the latency from input to edge, and how well the edge tracks, alongside the hops.

What it found that holds (physics; the numbers are on that branch):
- A flat ski barely resists a pivot or a slide. A 90° flat skid glides and speeds up, and braking comes from the edge. That is the trigger-first sideslip of the order table, for free.
- No lean balances a pure carve above v = √(g·R_sc), because sin φ = v²/(g·R_sc). That is about 12.5 m/s on a 16 m carver and 18 m/s on a 33 m GS ski. Above it, every turn ends in a high-side kick. The GS hopped on carvers and not on GS skis.
- A force–velocity limit on leg extension turned a saturated leg from a pogo into a damper: the landing peak went from 24 to 4.9 g.
- Legs that return the energy the plastic snow does not cause rebound hops. Absorption has to dissipate.
- At a fixed leg length, a transition from 60° to 0° of lean raises the centre of mass about 0.4 m in tenths of a second. The legs must shorten through it (cross-under).
- Landings are limited by stroke. Stopping 10.6 m/s into the snow over 0.29 m of powder takes about 19 g. Soft landings come from steep landing slopes and depth, not from soft snow alone.
- Snow state read from a force term (trench memory) must be read once per step and held through Newton, like the frozen column lists.
- Determinism held on an iPhone.
