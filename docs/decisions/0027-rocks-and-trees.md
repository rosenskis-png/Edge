# 0027: Rocks and trees: rigid obstacles

**Status:** built and measured 2026-12-16 (`edge_core::obstacle`). Off unless a world has obstacles: with none, every result is bit-identical (golden unchanged). The law's values are estimates: no measurement of a ski on rock was found.

## Context
- **The user's request (2026-12-16):** ski performance on surfaces that are not snow. The game will have trees and rocks to run into. A big rock that sticks up is simply a crash. A low one can be skied over: the ski scrapes along it, maybe the skier falls and maybe not, with no control either way. "Just using actual data if you find it, but otherwise just your best guesses and implementations."
- **What the model had:** snow only. Terrain and relief (0025) are the snow's surface; anything under the ski is snow, crushed by the columns.

## Decision
**Obstacles are rigid shapes beside the snow, with their own contact law.** They are not terrain and not snow: the columns never see them.
- **Shapes,** by signed distance d(p) (negative inside) with its exact gradient:
  - a sphere;
  - a capsule, for a trunk or a branch (`Obstacle::tree`: vertical, from its foot up);
  - a box with rounded edges, for a rock or a ledge, in any orientation.
- **Rock and snow overlap without conflict.** A rock standing above the snow holds the ski above it, so the columns under that part of the ski go unloaded. A rock under a thin cover is reached once the ski has crushed the cover. The columns treat the cover as deep snow until then, so the stiffening of a thin layer on rock is not modelled.
- **The law at a contact point,** with penetration x = −d (`ObstacleContact::point`):
  - **Normal force:** f_n = k·x, rounded in over the onset ε = 0.1 mm (k·x²/2ε below it, so the force is C¹ at first touch). It is multiplied by Hunt–Crossley damping (1 + 1.5·α·ẋ), clamped at zero so a separating contact never pulls. The restitution is about 1 − α·v at low speed.
  - **Friction:** Coulomb, μ chosen by the pair of surfaces, regularized over v_ε = 1 cm/s.
  - **Stiffness:** the moving side's own compliance, the obstacle being rigid. For a ski it is per area of contact. For a body it is per collider sphere.
- **What the ski offers:** points per station, every 5 mm along each element:
  - across the base every ≤ 10 mm (P-Tex);
  - the two steel edges;
  - the sidewalls at half thickness and the top corners (plastic).

  The section's own vertices are not enough: the flat base between the bevels is one segment, and a rock under its middle would pass between them. Each point's force goes to the element's two nodes in the station's weights (1 − w, w), with the torques about each node, as in the bristle friction (0010).
- **What a body offers:** spheres fixed in its frame.
  - The skier's body is a chain of five spheres, r = 0.15 m, from the hips (15 cm below its centre) to the head.
  - Each boot gets three spheres (r = 7 cm) up the shank, since the boot's mass holds boot, foot and shank, plus one at the toe.
  - The knees, between shank top and hips, have no collider.
- **Broad phase:** each step, per term, the obstacles whose bounding sphere comes within the term's reach plus 2·v·h. A station whose centre is farther from the obstacle than its section can reach is skipped, which is exact because d is a true distance.
- **Reports, per term, of the accepted step** (`ObstacleContact::reports`):
  - normal force, friction, deepest penetration and points in contact;
  - the obstacle carrying the most.

  **The crash is the game's decision** from these reports and the body's state. The physics gives forces, not verdicts.

## Values (constants.md)
| Value | Used | Basis |
|---|---|---|
| Ski stiffness against rock, per area | 5·10¹⁰ Pa/m | Estimate. The base (UHMWPE, E ≈ 0.7–1 GPa, 1.2–1.5 mm thick) is in series with the core across its grain (wood, E ≈ 0.3–1 GPa over ~10 mm). The core dominates. This is the order of the stiffest snow's reload (Theile's 1.5·10¹⁰, 0022). |
| Ski damping α | 0.3 s/m | Estimate (restitution ≈ 0.7 at 1 m/s) |
| Onset ε, friction v_ε | 0.1 mm, 1 cm/s | Numerical |
| μ, base on rock | 0.30 | Estimate. UHMWPE on dry steel is ≈ 0.10, measured (Serbiatrib 2013); rock is far rougher and abrades the base. |
| μ, steel edge on rock | 0.50 | Estimate between dry steel on steel, 0.4–0.6 (handbooks), and rock on rock: granite on granite ≈ 0.95, corundum on granite ≈ 0.7, measured (arXiv 2512.01765) |
| μ, plastic or clothing on rock | 0.35, 0.50 | Estimate |
| μ on wood (bark) | base 0.25, steel 0.35, plastic 0.30, body 0.40 | Estimate |
| Body stiffness per sphere | 5·10⁴ N/m | Estimate. Order-of-magnitude check: on a 23 kg hub against a ~27 kg effective thorax at 6.7 m/s, the conditions of Kroell's blunt thorax tests, it gives ≈ 5 kN and ≈ 10 cm, the size of those tests' responses. Their corridors (Kroell et al. 1971, 1974; Lebarbé and Petit 2012) were not retrieved as numbers. |
| Body damping α | 0.5 s/m | Estimate (restitution ≈ 0.5 at 1 m/s, near 0 from 2 m/s) |
| Body and boot colliders | see above | Estimate, from the skier's dimensions (0017) |

A first run used body α = 1 s/m. At 6 m/s that put the Hunt–Crossley factor near 10, far outside the range the form is meant for (α·v ≪ 1), and gave 31 kN. With 0.5 it gives 26 kN, now set by the stiffness (below).

## Measured (2026-12-16)
All runs use `perfsuite SET=skier` (`ROCK`, `TREE`):
- the skier on legs (0017) in absorb mode, which has no balance control unless `SKIER=balance`;
- two GS skis (Mössner's, 5 cm shovel) 0.25 m apart, on Stuben snow, straight down 15°, from 10 m/s;
- the rock 400 × 400 mm in plan, rounded 20 mm, its front face about 1.8 m ahead of the skis' middle;
- steps of 2 ms (the default) unless stated.

"Stands" means the run went on to its end without the body tipping past 80°.

**Rocks under both skis:**
| Rock above the snow | Contact | Peak force on the skis | Peak friction | Speed | Outcome |
|---|---|---|---|---|---|
| 2 cm | 154 ms | 1.9 kN | 0.60 kN | 10.17 → 10.23 m/s | stands; 0.06 s in the air |
| 5 cm | 100 ms | 2.4 kN | 0.76 kN | 10.16 → 10.02 | stands; 0.05 s in the air |
| 10 cm | 120 ms | 5.4 kN (the tip strike, 10.3 kN converged) | 1.7 kN | 10.15 → 9.71 | stands; the body pitches up to 26° and recovers |
| 20 cm | 156 ms | 6.7 kN | 2.1 kN | 10.15 → 9.42 | **falls** at 0.42 s |
| 50 cm (1 × 1 m) | 182 ms | 6.8 kN | 2.1 kN | 10.09 → 5.82 | **falls** at 0.22 s: the face stops the skis and the body pitches over them before it reaches the rock |

At 2 ms the tip strike's peak is about half its converged value (convergence, below); contact, speed and outcome are converged. A run ends at a fall: the body has no contact with the snow, so the crash after it is the game's to animate.

- **What happens at 10 cm** (trace, `OBSTTRACE=1`):
  - **0.07 s:** the tips strike the rock's face, 5.4 kN in one step, while the snow load spikes to 5 kN.
  - **The climb:** the shovel's upward curve turns that horizontal blow into a nose-up moment on the forebody, and the tips climb the 10 cm within about 10 ms.
  - **0.10–0.21 s:** the skis ride on the rock with nothing on the snow, at about 2 kN, friction 0.31 of it (the base on rock).
  - **After:** the skier lands, pitched.

  A shovel exists to do this. A 20 cm face is above what the climb can absorb.
- **A rock under one ski** (300 × 150 mm, under the left ski's line):
  - 5 cm: 1.2 kN. The one-sided drag yaws the skier, who turns 211° and slides on, upright, on flat skis.
  - 10 cm: 4.9 kN, 467°.
  - With the balancing skier (`SKIER=balance`): 5 cm falls at 2.03 s, 10 cm at 0.73 s.
- **Buried rocks:**
  - On Stuben under 1 cm and 3 cm of cover: never touched. The ski sinks less than that on this piste.
  - In 10 cm of new snow (100 kg/m³), under 3 cm of cover: touched, 2.1 kN. Under 6 cm: 1.2 kN. The skier sinks that far.
- **A carving ski** (35°, 8 m/s, flat; the rock 300 × 300 mm on its line 1.5 m ahead):
  - 5 cm: rode over (1.7 kN), and the carve went on at R 22.2 m.
  - 10 cm: 3.8 kN, then the heading swung −126° and the skier spun out and stopped.

**Trees** (trunk r = 15 cm, 4 m ahead, centred between the skis):
| Speed at contact | Peak force: skis, boots, body | Body penetration | Outcome |
|---|---|---|---|
| 6.1 m/s | 2.8, 4.7, 25.9 kN | 75 mm | stopped, leaning on the trunk |
| 10.5 m/s | 7.8, 10.9, 56.5 kN | 111 mm | rebounds, **falls** at 1.42 s |
| 15.3 m/s | 16.6, 21.0, 95.7 kN | 141 mm | spun 180° by the ski tips, **falls** at 0.44 s |
| 10.5 m/s, glancing (25 cm off centre) | 3.7, 6.2, 15.4 kN | 30 mm | 50 ms of contact, 10.5 → 9.1 m/s, spun 473°, upright |

- **The body force is summed over its five spheres.** A vertical body against a vertical trunk touches with all of them, about 5 kN each at 6 m/s. That is the size of the blunt thorax responses (above).
- **The sum is what a rigid 73 kg body gives:** ½·m·v² against 2.5·10⁵ N/m stops it in 10 cm at 26 kN. A real body stops in parts (head, chest, pelvis, each with less mass behind it), so the sum is probably high by up to about 1.5×.
- **For a crash verdict,** use the force per sphere, or the body's deceleration.

**Convergence in the step** (runs of 4 s; H in ms):
| Case | H = 2 | H = 1 | H = 0.5 |
|---|---|---|---|
| 10 cm rock: peak force on the skis, impulse, contact, final speed | 5.4 kN, 208 N·s, 120 ms, 9.71 m/s | 9.6 kN, 203 N·s, 111 ms, 9.73 m/s | 10.3 kN, 201 N·s, 106 ms, 9.74 m/s |
| 5 cm rock under one ski: peak, contact, heading turned | 1.24 kN, 162 ms, 211° | 1.25 kN, 160 ms, 204° | 1.31 kN, 153 ms, 201° |
| Tree at 10.5 m/s: peak on the body, penetration, fall | 56.5 kN, 111 mm, 1.42 s | 57.4 kN, 110 mm, 1.43 s | 57.5 kN, 110 mm, 1.26 s |

The tip strike lasts about a millisecond, so its peak is not resolved at 2 ms (5.4 → 10.3 kN). What follows from it is converged: impulse, speed, contact time and outcome. The tree's fall time after the rebound moves (1.42 → 1.26 s), since what follows a rebound is sensitive; the impact itself is converged.

## Jagged rock against a smooth slab (2026-12-16)
**The user's question:** the skier kept its speed across a bare rock band (0028), which fits a perfectly smooth rock; does a jagged one stop the skis as they scrape along it?

**The bench** (`JAG=height,len[,at,width,size,tilt,seed]` in `perfsuite`): a strip 3 m long and 1.2 m wide, packed with blocks 3–9 cm across, each with a random yaw and tilted up to 35°. They are rounded 10 mm, twice the ski's sampling, and their highest points are scattered from 0.4 to 1 × the height above the snow. The slab (`ROCK`) has the same height, 3 m long. The skier is on legs, running straight on 15° Stuben. The effective μ is the retarding force over the contact (gravity along the slope plus the measured deceleration, less the air drag of a straight stance, C_dA 0.66 m²), over the mean normal force from the impulse. Mass 86.7 kg.

| Rock, entry speed | Speed across | Time on it | Effective μ | Heading turned |
|---|---|---|---|---|
| Slab 30 mm, 10 m/s | 10.10 → 10.01 m/s | 0.46 s | ≈ 0.28 (the law's 0.31 for the base) | 0° |
| Jagged 30 mm, 10 m/s, three seeds | 10.37 → 9.85 / 9.94 / 9.93 m/s | 0.37–0.38 s | ≈ 0.33–0.36 | 230–447° |
| Jagged 30 mm, tilts to 60° | 10.36 → 9.56 m/s | 0.39 s | ≈ 0.42 | 1071° |
| Jagged 30 mm, blocks 1.5–4.5 cm | 10.36 → 9.92 m/s | 0.37 s | ≈ 0.34 | 372° |
| Slab / jagged 60 mm, 10 m/s | 10.09 → 9.94 / 10.36 → 9.76 m/s | 0.46 / 0.39 s | ≈ 0.30 / 0.37 | 0° / 513° |
| Slab / jagged 30 mm, 5 m/s | 5.20 → 5.08 / 5.75 → 5.27 m/s | 0.97 / 0.89 s | ≈ 0.32 / 0.36 | 0° / 823° |

**Reading:**
- **The constant speed was not the rock's smoothness.** μ = 0.31 is already a rough-rock value (P-Tex on smooth steel is 0.10), and on 15° it nearly balances gravity (tan 15° = 0.27, plus drag). On flatter ground the same rock slows the skier, and on steeper ground it does not stop it.
- **Jaggedness adds 0.04–0.13 to the effective μ** (0.28–0.32 on the slab, 0.33–0.42 jagged). That comes from the faces the skis strike and the damping of each strike. The skis ride the highest points, and the upturned shovel lifts them over faces, so they do not drop into the gaps.
- **No run stops,** and friction alone would not stop one over 3 m. From 10 m/s at μ 0.45, stopping needs about 29 m of rock on 15°, or 11 m on the flat.
- **What a jagged rock does do is catch the skis unevenly.** Every jagged run spun the skier, 230–1071°, where the slab spun none. In reality that catch is what ends the run, as a fall. The absorb-mode skier has no balance and slides on upright (item 1 below). That is the gap, not the friction.
- **Not modelled, and would add braking on sharp rock:** the base gouged (ploughing; Bowden–Tabor's (2/π)·tan α would add about 0.1–0.4 for asperity flanks of 10–30°, part of which the 0.31 already holds) and the edges biting (item 5). No ski-on-rock measurement was found, so neither is added.

## Cost
- **Without obstacles:** nothing. Per term the candidate list is empty and the term returns at once.
- **With one in reach:** up to 13 points per station × ~340 stations per ski, only where a station is within reach. The runs above cost what the same runs cost without the rock, within the threaded timing's scatter (12–14 ms per 2 ms step against 12.2).

## What is not modelled
1. **The rider after a hit.** In absorb mode the skier has no balance. Knocked into a spin on flat skis it can turn 200–470° and slide on upright, because the 80° tilt is the only fall test (`corner::FALL_TILT`). A real skier would catch an edge or be thrown. For the game: count a spin, or the body's yaw rate after a hit, as a crash. The balancing skier falls in these cases.
2. **Bindings don't release.** No DIN release: the boot stays on the ski at any force.
3. **The body is one rigid mass.** Forces are summed over its spheres (above). The knees have no collider.
4. **Rock surface state.** Dry friction only. Wet, icy or snow-dusted rock is slicker; nothing here measures by how much.
5. **Ski damage.** The base gouging and the edge biting into rock (which would add a ploughing force and hold the edge) are absent.
6. **A thin snow layer on rock** is crushed as deep snow until the ski meets the rock.
7. **Branches and saplings** are rigid capsules if placed. Trees don't bend or break.
8. **The body has no contact with the snow.** A run therefore ends at a fall, and a tumble after a crash is not simulated: the game animates it.

## Provenance
- **Friction:**
  - Serbiatrib 2013: UHMWPE on dry steel ≈ 0.10.
  - RoyMech and hypertextbook tables: dry steel on steel.
  - arXiv 2512.01765: granite on granite and corundum on granite.
- **Thorax:**
  - Kroell et al. 1971 and 1974: blunt thorax impacts with a 23 kg, 152 mm hub at 4.3 and 6.7 m/s; their setup per the VIVA+ validation pages.
  - Lebarbé and Petit 2012: the updated corridors.
  - Lobdell 1973: a lumped thorax model, the form to use if the body is ever split (not retrieved).
- **Trees:** no force data was found. The ski-safety literature says collisions near 30 km/h are often fatal (second-hand; Patton 2020's review is the lead).
