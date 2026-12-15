# 0023: Air drag on the skier, from the posture

**Status:** built and on by default for the skier on legs (2026-12-15; `skier::AirDrag`; `SkierSpec::drag`, `DRAG=0` in perfsuite turns it off). The rigid carriage stays without air drag, so its runs still read the snow alone. This is part of the standing request to keep improving the physics.

## Why
Air drag was the largest force on a skier that the physics left out. At 20 m/s a skier in an ordinary stance meets about 90 N of drag, 0.1 g, which is more than the snow's glide friction. The catalogue's 3.01 reads glide "less air drag", and its D.2 gives the field range of the drag area, C_dA 0.23–0.66 m². The game carried its own drag: the sledge's quadratic law at ½ρC_dA = 0.115 kg/m on the suspended mass, which is C_dA 0.23 m² at ρ 1.0, a tuck held all the time (HANDOFF, "The game: physics review"). Under `AGENTS.md`, air drag is physics.

## The law
F = −½ρ·C_dA·|u|·u, where u is the skier's velocity relative to the wind. |u| is smoothed at 1 mm/s so the Jacobian stays finite in still air.

- **The drag area follows the posture.** C_dA is linear in the legs' mean hip–ankle distance L. It is 0.23 m² at L = 0.50 m, the tuck's target, and 0.66 m² at 0.86 m, the straight leg's stop. Outside that range it is held at the ends. The ends are the catalogue's range. The linear form is Supej et al. (2013): in a wind tunnel, each of nine elite skiers had a C_dA linear in shoulder height (r > 0.94). The body is one rigid box that does not fold at the hip, so its shoulders stand at L plus a constant. Meyer et al. (2012) found the same thing on 15 recreational skiers in nine postures: posture is what moves drag. At the absorbing stance (L = 0.70 m) C_dA is 0.47 m².
- **The posture lags one step.** The posture is read at each accepted step (`commit`) and held through the next step. The Jacobian is then over velocities alone, and the clamp at the ends has no derivative to break. The area moves 0.0012 m² per millimetre of leg, and even a jump's extension moves the legs only a few millimetres in a 2 ms step.
- **Air density.** ρ = 1.0 kg/m³: the standard atmosphere gives 1.007 at 2000 m, and 1.05 at 2000 m and −10 °C. It is a field, so a game can set it from the altitude: 1.11 at 1000 m, 0.86 at 3500 m. The wind is a field too, zero by default.
- **Where it acts.** The drag acts at the centre of mass of the body and the boots, from that centre's velocity. It is shared among them by mass, so in the air it turns no one. On the snow it pitches the skier back about the feet, as a force at the centre of mass does, and the legs hold that moment. By estimate, from the legs' pitch stiffness, it pitches the body back by under 1° at 20 m/s.

### Where it acts: the one choice, measured
The wind tunnel data give C_dA, not the height of the centre of pressure. A first build put the whole force on the body's centre of mass. The body is pelvis and above, and its centre sits about 0.15 m above the skier's centre of mass, because the boots and skis are below. In the air that offset is a moment of about 0.15·F, 13 N·m at 20 m/s, and it pitches the skier back:

| Kicker at 20 m/s (`SET=skier`) | no drag | drag on the body | drag at the centre of mass (kept) |
|---|---|---|---|
| absorbing: air, landing peak | 0.68 s, 4.2 W | 0.67 s, 4.2 W | 0.69 s, 4.3 W |
| stiff legs: air, landing peak, outcome | 0.69 s, 4.6 W, falls at 1.20 s | 0.84 s, 4.9 W, **lands** | 0.70 s, 4.6 W, falls at 1.25 s |
| body pitched forward at touchdown (1.0 s), absorbing / stiff | 13° / 42° | not traced | 3° / 31° |

With the drag on the body, the stiff-legged skier stops falling. The 42° forward pitch that tipped it over (0017, "The stiff landing, examined") is cut by the moment, and it lands. So that fall turns on a moment of about 13 N·m over 0.7 s of flight. It is a marginal outcome, not a robust one.

Even at the centre of mass, the drag changes the take-off. On the ramp it pitches the skier back about the feet, so the skier leaves the lip spinning forward more slowly. At 0.3 s the body turns at 0.66 rad/s, against 0.78 without drag (stiff legs). The stiff skier lands pitched 31° forward instead of 42°, and still goes over. The absorbing skier lands at 3° instead of 13°. The body rises 0.76 m absorbing and 0.93 m stiff, against 0.77 and 0.94 without drag. This is the drag doing what it does on a real ramp, with no moment of its own in the air.

A rough frontal-area tally puts a skier's centre of pressure near the centre of mass. For a skier 1.8 m tall in a mid stance, take shins and boots, thighs, trunk with arms, and head: the area's centroid comes out about 0.86 m above the snow, against a centre of mass at about 0.9 m. That tally is an estimate, not a source. With nothing sourced to say otherwise, the centre of pressure goes at the centre of mass, which adds no parameter. It is the choice to revisit when the body gets a trunk, arms or a measured centre of pressure.

## Checks
- **Unit test** (`skier::tests::air_drag_follows_posture`):
  - the area at five leg lengths, clamped at both ends;
  - the force is ½ρC_dA|u|² against a headwind;
  - every body decelerates alike, the share by mass.
- **Golden:** only the skier's digest changes, `skier-tuck-8ms-0.2s`: 8.459 → 8.432 m/s after 0.2 s. It is identical across thread counts. The rig's native/WASM digest is untouched, because the rig builds no skier. The reference tier builds no skier either.
- **3.01 now subtracts the drag.** perfsuite adds back the speed the drag took: its force along the body's velocity, over every body's mass, summed over the steps. The fit of a then reads the snow alone. It reads μ 0.040 with drag, as without. The drag's own mean deceleration over the fit is 0.49 m/s², against the slope's 2.16.

## Results (`SET=skier`, 2026-12-15)
| Scenario | no drag | with drag |
|---|---|---|
| straight, 15°, 10 m/s, 4 s | 10 → 18.6 m/s, 57.3 m; μ 0.040 | 10 → 16.8 m/s, 54.2 m; μ 0.040 (drag 0.49 m/s²) |
| carve on the flat, 35°, 8 m/s | 8 → 5.4 m/s, R_path 22.6 m: pass | 8 → 5.0 m/s, R_path 21.3 m: **fail** (band 21.7–32.5) |
| held hockey stop, 30°, 15 m/s | 2.19 s, 0.70 g | 2.13 s, 0.72 g |
| crest 1.5 m at 6 / 11 m/s | stays on / 0.16 s off | stays on / 0.16 s off |
| dip 1 m at 7 m/s | 1.64 W | 1.62 W |
| kicker at 20 m/s, absorbing / stiff | 0.68 / 0.69 s; 20 → 18.0 m/s | 0.69 / 0.70 s; 20 → 15.8 m/s |
| jump on the flat at 10 m/s | 0.41 s | 0.40 s |

The set check 11.13 needs the free runs too, and still holds: absorbing flies shorter than stiff and than the rigid carriage, 0.69 s against 0.70 s and 2.08 s. The margin is 0.01 s, as it was before drag.

The checks read 6 pass and 1 fail, against 7 and 0. **The fail is 3.11 on the skier.** R_path is 21.3 m, below the band's lower end of 21.7 m (27.1 m ± 20 %). The edged ski's own line reads 21.2 m in every run, with drag or without. The slower skier follows that line more closely, and with drag on the body it read 22.1 m. A force of about 11 N moves R_path by 0.8–1.3 m. The check was already at the edge without drag, at 22.6 m. What it detects is the edge line, 22 % tighter than Howe's R_sc·cos θ under this skier, not the drag. The check is a detector, and nothing was tuned toward it.

The terminal speeds the law implies for 86 kg at μ 0.04, all checked by hand, none simulated:

| Slope | tuck (0.23 m²) | absorbing (0.47) | straight (0.66) |
|---|---|---|---|
| 15° | 40.2 m/s | 28.1 | 23.7 |
| 25° | 53.2 | 37.2 | 31.4 |
| 35° | 63.0 | 44.1 | 37.2 |

A recreational tuck at 0.23 m² is not a racer's. Downhill racers in suits reach C_dA of roughly 0.15–0.2, which would be a preset, not this default. The value is from general knowledge, not a source read here.

## Not modelled
- The trunk's own fold: the box does not bend at the hip, so a tuck is read from the legs alone.
- Arms.
- The centre of pressure's height (above).
- The body's yaw to the air: a skier side-on to the wind has a different area.
- Lift.
- Drag on a fallen skier lying on the snow.
- A single drag area for one or two legs. Several skiers would each carry their own.

## For the game
The game's `edge_bench::sledge::AirDrag { k: 0.115 }` is C_dA 0.23 m² at ρ 1.0, a held tuck, on its suspended mass. When its skier has legs, `edge_core::skier::AirDrag::skier` gives the drag that follows them. Until then, the sledge's constant law stands, and its k is C_dA times ρ/2.
