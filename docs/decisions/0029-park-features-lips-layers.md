# 0029: Rails and boxes, skiing off a lip, and a second snow layer

**Status:** built and measured 2026-12-16.
- **Rails and boxes:** obstacles (0027) with two new surfaces, steel and polyethylene. Off without obstacles.
- **The lip:** a fault in the curved-terrain contact (0024) is fixed. A cornice run now goes over the lip and lands. On smooth terrain the fix changes nothing (golden identical; the curved-terrain scenarios identical, below).
- **The second layer:** a new-snow-on-any-base constructor and a powder-on-ice preset.

## Context
The user's request (2026-12-16), planning the terrain physics the game needs:
- **Boxes and rails.** "Rails are especially hard for a skier to balance on and are a major test of skill for the best players. Don't worry too much about getting a test for a rail grind working, as long as the metal surface behaves correctly."
- **Snow lips.** "Picture a small cornice/overhang over a double black bowl. Does our system work fine for skiing off the cornice and landing on the steep double black slope?"
- **Two snow layers,** such as powder on ice: how much work, or already done?

## Decision

### Rails and boxes are obstacles, with surfaces of their own
- **The shapes are 0027's,** and so is the law: penalty normal force from the ski's compliance, Hunt–Crossley damping, and Coulomb friction chosen by the pair of surfaces.
  - **A rail:** a steel capsule (`Obstacle::rail(a, b, r)`). A round pipe; a rising rail has its ends at different heights. A flat-bar rail or a ledge's coping is `Obstacle::steel(Shape::RoundedBox …)`.
  - **A box:** a rounded box with a polyethylene top (`Obstacle::park_box(shape)`). Box tops are UHMW-PE or HDPE sheet, often edged with steel coping.
- **Two new surfaces (`Material`):**
  - `Steel`: a rail or coping.
  - `Polyethylene`: a box's top sheet.
- **The game places features in `Snow::obstacles`.** It adds no collision forces of its own (`AGENTS.md`).
- **What the ski brings is 0027's sampling:** the P-Tex base across its width, the two 2 mm steel edge strips, and the sidewalls. A rail across the base therefore meets base and edges in proportion to where it bears. This matters, below.

### The lip: folded faces
A cornice is a height field (`perfsuite` `CORNICE=drop,angle`): flat to the lip, an 80° wall down the drop, then the slope. A real cornice overhangs; a height field cannot. Skiing off the lip never touches the overhang's underside, so the wall stands in for it. A collapse under the skier's weight, and skiing into the overhang from below, are not modelled.

Every first run failed (NoConvergence or Singular) as the ski tips passed the lip. The column contact of the tip elements read 10¹⁰–10¹⁵ N. The cause is in the curved-terrain contact of 0024, which assumes the surface smooth on the scale of one face.
- **Folded faces.**
  - A face's columns are found through its vertices' anchors: where each vertex's axis, along the element's normal, meets the surface. A column inside the anchors' plan triangle is taken to lie under the face, which holds while the map from anchor to frame is near affine across it.
  - At a lip it is not. An element past the lip takes the wall's normal, nearly horizontal. One vertex's axis passes the corner and meets the wall 32 cm down, while its neighbours' axes meet the corner.
  - The plan triangle then spans the wall. It held columns whose axes missed the face by up to a metre, read through the face's plane extrapolated: up to 438 m deep.
- **Fix:** a face is *folded* when an edge midpoint's anchor maps to a frame point more than `FOLD` = 1 cm from the edge's own midpoint.
  - In a folded face a column counts only if its frame point lies within a cell of the face. That is the definition of a column under a face; the plan triangle was its shortcut.
  - A folded face takes no blocks.
  - On smooth terrain the map departs from affine by about sin φ·κ·L²/8: 2 mm at a 60° frame, κ = 2 /m and a 10 cm plan edge. So the test never fires there.
- **A guard (`frame::NO_DEPTH`).** The Newton search for a vertex's depth along the axis now reports no answer when its last step exceeds 10 µm: the axis grazes or misses the surface. The vertex then reads 1 m out of the snow, never deep in it.
  - Before, the last iterate was used whatever it was.
  - On the 3 m/s drop it fires 4.7 million times. Every time is for a vertex more than 0.5 m in the air under a frame tilted past 25°, an axis running past the lip.
  - Whether the drops need it, with the fold fixed, was not tested on its own.
- **A wrong lead, dropped.** A first diagnosis blamed the frame: an element past the lip takes the wall's normal, and its rear vertices, still on top, would read deep along it. A rule giving lifted elements the normal under their nearer end was built (and before it, the normal at the surface point nearest the centre). The dump then showed the failing elements wholly past the lip, only about 2 cm long. With the fold fixed and the frame as in 0024, all six drops go through: Stuben bit for bit as with the rule, new snow within one retry and 0.1 W. The rule was removed.

### Two layers: the column law already stacks them
- **The column law is a stack of layers** (`ColumnLaw::with_envelope`). The new-snow preset of 0021 is 10 cm of new snow over a groomed base: the envelope of Abele and Gow's compaction over the base's hardness.
- **New: `Snowpack::new_snow_on(name, density, depth, base)`** puts new snow of any density and depth over a base of any hardness. Its preset `new_snow_10_on_ice` is 10 cm at 100 kg/m³ over a base of 9·10¹⁰ Pa/m, the ice preset's hardness.
- **The friction stays the new snow's.** When the ski presses through to the base, the base's own friction is not represented: one μ per snowpack.
  - **Standing (2026-12-17, branch `claude/snow-cover` only):** a top whose depth varies by location, with the friction going over to the base's where the ski presses the top thin, is built there: 0028, "Two layers".

## Values (constants.md)
| Value | Used | Basis |
|---|---|---|
| μ, base (P-Tex) on steel | 0.10 | UHMWPE on dry steel ≈ 0.10, measured (Serbiatrib 2013); manufacturers' dynamic 0.07–0.20 (Interstate Advanced Materials 0.10–0.20, Röchling Polystone M 0.07–0.10, TIVAR DrySlide 0.08) |
| μ, steel edge on steel | 0.45 | Dry steel on steel, 0.4–0.6 (handbooks, as 0027) |
| μ, sidewall or topsheet on steel | 0.30 | Estimate |
| μ, clothed body on steel | 0.25 | Estimate |
| μ, base on polyethylene | 0.25 | UHMW on UHMW 0.20–0.30 (Artek's Duravar guide, manufacturer). Self-mated plastics run high (Curbell). |
| μ, steel edge on polyethylene | 0.20 | UHMWPE on steel, the same pair reversed (0.10–0.20), at its upper end. The edge ploughs the softer plastic. |
| μ, sidewall, topsheet or body on polyethylene | 0.25 | Estimate |
| `FOLD` (columns.rs) | 0.01 m | Numerical: above the anchor map's departure from affine on smooth terrain (≤ 2 mm), below a lip's (tens of cm) |
| `NO_DEPTH` (frame.rs) | −1 m | Numerical: out of reach of any contact. Used when the depth search's last step exceeds 10 µm. |
| `new_snow_10_on_ice` | 10 cm, 100 kg/m³, base 9·10¹⁰ Pa/m, reload 9·10¹¹ Pa/m | The new-snow preset's layer (0021) over the ice preset's hardness. The reload is the base's (10×), because the law needs it above every loading slope. |

All friction is dry. Features in a real park carry wax, water and snow, which lower it.

## Measured (2026-12-16)

### Rails
**Bench:** the rigid carriage, pinned sideways to its path, sliding across a rising round rail at 5 m/s on flat Stuben: `SET=free EDGE=e V=5 RAIL=25,12,-5,0.3,0,-90,200 perfsuite "=free hockey-stop held slip90 e15 v15 stuben"`.
- The ski stands across the rail, a boardslide.
- The rail is 25 mm in radius (a 2" pipe), 12 m long, and rises from 5 mm under the snow to 200 mm above it.
- e is the edge angle held.

| Edge angle | Friction / normal on the rail | What happens |
|---|---|---|
| 0° | 0.20–0.22 | Rail friction, acting at the base below the ski's axis, rolls the ski onto its leading edge. The tilt grows to 6°, and the ski leaves the rail at 2.7 s. |
| 3° | 0.24–0.28 | More of the load on the edge. Stops after 5.6 m. |
| 10° | 0.45 | All on the steel edge, steel on steel. Stops after 3.0 m. |

A first rail, 15 mm high and level, under a ski flexing onto the snow beside it, read 0.12: the base's 0.10 plus the 2 mm edge strips at 0.45. The rail's end gave a 12.4 kN strike.

**Reading.** On a dry steel rail a flat base slides at μ ≈ 0.10–0.2. Any edge on the rail quadruples the friction, and the friction itself tips the ski toward its leading edge. That is the real mechanism of catching an edge on a rail. Staying flat over it is the balance the user describes, and it is the game's (the skier has no balance, 0017).

### Boxes
**Bench:** the skier on legs straight onto an 8 m box, 0.6 m wide, its top 15 mm above flat Stuben, at 6 m/s: `SET=skier SLOPE=0 V=6 BOX=8,0.6,15[,2,0,1] perfsuite "=skier straight e0 slope15 v10 stuben"`.

| Top | Friction / normal | Deceleration | Outcome |
|---|---|---|---|
| Polyethylene | 228/923 = 0.247 | ≈ 0.26 g | Stops on the box at 2.55 s, 8.5 m |
| Steel | 110/920 = 0.12 | ≈ 0.13 g | Leaves the far end at 2.7 m/s |
| Snow alone | | | 6 → 4.2 m/s over 4 s |

**Reading.** A dry plastic box is slow: holding speed on it would take a 14° downslope. Park boxes are set on a downslope and ridden with speed, and their tops are often waxed or wet, which this omits.

### The lip
**Bench:** the skier on legs runs straight off a cornice at speed V: `SET=skier SLOPE=0 V=… CORNICE=drop,angle perfsuite "=skier straight e0 slope15 v10 stuben"`.
- The lip is 4 m ahead, with an 80° wall, on a height field of 0.1 m spacing. Its C² B-spline rounds the lip over about two cells.
- The skier does not jump: it is carried off at its running speed.
- Peak load is in body weights (W). Air is the longest flight.
- "Fell" is the 80° tilt from vertical. The drive holds the body upright to the world (its normal is the start's level snow), so on a 40–50° landing it is the stand-in balance that loses, not the snow.

| Drop, landing | V | Snow | Air | Peak load | Fell | Retries | ms/step |
|---|---|---|---|---|---|---|---|
| 3 m onto 45° | 8 m/s | Stuben | 1.93 s | 7.5 W | no | 4 | 23.1 |
| | | new snow, 10 cm | 1.67 s | 5.8 W | 2.45 s | 3 | 10.9 |
| 2 m onto 50° | 3 m/s | Stuben | 0.50 s | 1.0 W | 2.36 s | 0 | 31.3 |
| | | new snow, 10 cm | 0.48 s | 1.1 W | 2.36 s | 1 | 21.1 |
| 1 m onto 40° | 5 m/s | Stuben | 0.77 s | 4.1 W | 2.09 s | 4 | 24.8 |
| | | new snow, 10 cm | 0.71 s | 3.6 W | 1.96 s | 0 | 14.2 |

Before the fix every run failed at the lip. Without frames on curved terrain (vertical columns, `NORMAL=0`), the 3 m/s Stuben run went through, identical to the table.

**Reading.**
- **8 m/s off 3 m onto 45°:** a 1.9 s flight lands with about 7.5 m/s into the slope, a flat drop of about 2.9 m. It reads 7.5 W on Stuben and 5.8 W on new snow, where the soft layer takes part of it.
- **3–5 m/s:** the skier tips over the lip rather than flying. The tails stay on the lip while the body goes over, and the skis go down the wall nose first, as a real skier carried off without a pop would.
- **What it shows:** the contact carries a ski across a lip and onto a steep landing on hard and soft snow. The falls belong to the missing balance.

### Two layers
**Bench:** the skier on legs, SNOW = 10 cm of new snow over the groomed base (`new10`), the same over ice (`new10ice`), or bare ice (`ice`, the glacier preset).
- A carve held at 35° at 8 m/s on flat snow: `=skier carve flat e35 v8`.
- A straight run at 10 m/s on 15°: `=skier straight e0 slope15 v10`.

| Snow | Carve: end speed, path radius, slip | Straight run: end speed |
|---|---|---|
| 10 cm over the groomed base | 4.6 m/s, 23.0 m, +1° | 15.4 m/s |
| 10 cm over ice | 4.5 m/s, 24.0 m, +1° | 15.4 m/s |
| Ice | 5.4 m/s, 22.8 m, +1° | 16.8 m/s |

**Reading.**
- **A flat ski never reaches the base:** the two straight runs are identical. Only the edge reaches it, and it moves the carve's radius by 1 m.
- **All three hold the carve.** On this model's ice a 35° carve at 8 m/s holds, so powder over it holds too. The powder's drag shows: 4.5 m/s at the end against 5.4 on bare ice.
- **What makes real powder on ice treacherous is not here.** That is grip that changes without warning where the cover thins, and the ice's own friction once the base is on it. It needs the top layer's depth to vary (0028's snow by location) and friction by layer (not built).
- **Cost:** the carve over ice costs 1.4× the one over the groomed base (Newton 5.9 iterations against 4.3), from the stiff base under the soft layer.
- **The reload over ice is the ice's.** The law needs its reload stiffness above every loading slope (`Snowpack::new`). Over a base stiffer than the compacted snow's own reload (3·10⁸ Pa/m), `new_snow_on` takes the base's, 10× its hardness: 9·10¹¹ Pa/m over ice. In reality the compacted layer springs back far more softly than that. Under an edge that springback lowers the grip cap (0019), so this preset may hold an edge better than real powder on ice.

## Cost
- **Rails and boxes:** as 0027's rocks.
- **The fold test:** three anchor maps per face that reaches the snow, on curved terrain only. The curved scenarios read the same, and cost within the timing scatter.

## What is not modelled
1. **A skier balancing on a rail.** The skier has no balance (0017). The physics gives the rail's friction and how it rolls the ski onto an edge; holding a slide is the game's.
2. **Wet, waxed or snowy features.** Dry μ only, constant: a polymer's friction depends on temperature, load and speed, and none of that is in.
3. **Edges cutting into a box's plastic, rail wear, flat-bar or kinked rails.** Kinks and flat bars are buildable from the shapes, but none was measured.
4. **An overhang.** The height field has one surface per point. The underside, a cornice's collapse, and the stress in a lip under load are absent.
5. **The base's friction under new snow,** and a compacted layer's soft springback over a hard base. One μ per snowpack: pressing through powder onto ice keeps powder's μ. Over ice the reload is the ice's (above).
6. **Where the top layer's depth varies.** One depth per preset. Snow by location (0028, on `claude/snow-cover`) steps between presets.
7. **A crust over softer snow,** as a layer that breaks (0011's plate): planned, not built.

## Provenance
- **Friction:**
  - Serbiatrib 2013: UHMWPE on steel.
  - Manufacturers' data: Interstate Advanced Materials, Röchling Polystone M Slide, Mitsubishi TIVAR DrySlide, and Artek's Duravar UHMW guide for UHMW on UHMW.
  - Curbell's white paper on self-mated plastics.
- **Box construction** (UHMW/HDPE tops, steel pipe coping, 2" pipe): park-building FAQs (paskiandride, newschoolers, kitesurfingmag). Anecdotal, for the shapes only.
- **The lip faults:** measured here, with the retry log and a dump of the tip elements' frames and columns.
