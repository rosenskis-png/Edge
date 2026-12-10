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
