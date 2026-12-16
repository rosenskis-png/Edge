# 0025: Rough snow: surface relief

**Status:** stage 1 (relief separate from the terrain, in the pack's own snow) built and measured 2026-12-16. Stage 2 (other skiers' old tracks as a lasting memory) built and measured the same day. Stage 3 (loose snow on the surface) is open.

## Context
- **The user's question (2026-12-16),** with a photo of skied-up corduroy: how do the columns handle ski tracks, corduroy, corn, chunky snow, and rough, uneven surfaces in general?
- **What the model already had: the mechanics.**
  - Each column crushes on its own depth below its own surface (0010).
  - The memory keeps the crush. A track pressed during the run is a compacted bed that the tail and the other ski feel, aged as Theile's element says (0019, 0022).
  - At 0.5 mm the columns resolve millimetre features.
- **What it lacked: a way to describe a rough surface.** Relief could only be terrain (waves or a height field), and as terrain it is wrong three ways:
  1. **Frames.** Since 0024 each element computes in the frame of the normal under its centre. A 5 mm ridge on a 25 mm pitch has flanks near 45°, so the frames would tilt by up to ±45° depending on where each element's centre fell. Under a base that spans the ridges, compaction follows the base (Federolf et al. 2006: the plate, not the vertical). That is the terrain's normal, not the ridge flank's.
  2. **The plan cell.** Stage 4 of 0024 sets it from the steepest slope. Corduroy's flanks would shrink the world's cell to cos 45°, doubling the cost, for slopes nothing skis down.
  3. **The curvature bound.** A crest radius of about 5 mm makes every face within κL²/6 of the surface count as wet.
- **Old tracks from other skiers have no representation.** The memory is forgotten beyond the skis' reach (`snow::columns`: "Long-term tracks are not modelled").
- **Loose snow is not columns.** The berms and crumbs of fresh tracks, crud, chunks and corn's wet grains are snow that moves (HANDOFF, displaced snow).
- **The relief's own material.** Freshly tilled corduroy is weaker than corduroy that has set. All the presets are compacted race piste (behaviour.md, S7).

## Decision (stage 1)
- **`snow::Relief` on `Snow`, beside the terrain.** It is a height r(x, y) along the terrain's normal at each column's anchor, in the pack's own snow. The features are:
  - `Relief::ridges` (corduroy): a zero-mean smoothstep profile s(w) = w²(3 − 2w), C¹, within 0.6 % of a cosine;
  - `Relief::line`: a groove or a ridge;
  - `Relief::Sum`: a sum of features.
- **Where it enters:**
  - each column's surface (`col_pos`: r is added along the column's axis);
  - the memory a swept patch leaves (`Snow::surface` in every `swept_memory` closure);
  - the wet tests and the face culling, which take the relief's highest rise as slack (conservative);
  - the coarse blocks:
    - a block whose relief varies by more than the tolerance goes column by column;
    - the skip test adds the rise across the block;
    - the memory test adds the relief's span.
    
    All three use bounds over the block's box (`Relief::range_box`, a few evaluations per block).
- **What it does not touch:** the frames, the plan cell, the curvature bound and the terrain.
- **Why "the pack's own snow".** It fits relief that has set or refrozen with the snow under it: set or frozen corduroy, frozen ruts. Freshly tilled corduroy is a weaker material, and loose snow is not columns (Open).

## Checks
- **Without relief, nothing changes:** golden identical, clippy clean, workspace tests pass.
- **A uniform relief against raised terrain.** A line feature 2 km wide and 1 mm high, against the terrain raised 1 mm, on the standing ski:
  - the trajectory agrees to 6·10⁻¹¹ m over 500 steps;
  - Newton and line-search counts are the same;
  - the cost is the same: 24.7 against 25.1 ms/step on one thread.

  The first version evaluated the relief per column in the block tests and cost 66 % more on a flat ski; the box bounds replaced it.
- **Unit tests** (`snow::relief`):
  - the ridges' shape, zero mean, grade bound and origin shift;
  - the line feature and the sum;
  - `range_box` against dense sampling.

## Stage 1 results (2026-12-16)
**Setup:**
- `perfsuite`'s free scenarios: GS ski on the 43 kg carriage (no legs) unless named;
- one thread;
- 4 s runs (load statistics over the second half);
- corduroy 25 mm pitch, 5 mm from valley to crest, unless named. The geometry is chosen, because none is sourced (constants.md).

"Along", "45°" and "across" give the ridges' angle to the launch heading. On a groomed slope the corduroy runs down the fall line, so straight down is along the ridges and a traverse is across them.

**Straight run, flat ski, 15° slope, 10 → 18.6 m/s:**

| Snow | Relief | μ | Load rms (N, of 446) | Newton its / line searches per step | ms/step |
|---|---|---|---|---|---|
| Stuben | none | 0.040 | 0.85 | 3.61 / 0.08 | 21.1 |
| Stuben | along | 0.040 | 0.04 | 1.51 / 0.06 | 14.1 |
| Stuben | 45° | 0.041 | 0.85 | 3.84 / 0.06 | 25.7 |
| Stuben | across | 0.041 | 4.1 | 5.50 / 1.53 | 33.0 |
| Federolf soft | none | 0.041 | 0.45 | 3.68 / 0.15 | 6.0 |
| Federolf soft | along | 0.041 | 0.13 | 2.12 / 0.05 | 5.1 |
| Federolf soft | 45° | 0.042 | 0.49 | 3.44 / 0.06 | 7.4 |
| Federolf soft | across | 0.042 | 0.62 | 4.27 / 0.83 | 9.5 |
| hard (h 1.25 ms) | none | 0.040 | 0.09 | 3.44 / 0.07 | 26.8 |
| hard | along | 0.040 | 0.62 | 2.59 / 0.32 | 19.2 |
| hard | 45° | 0.040 | 2.3 | 5.26 / 0.96 | 26.8 |
| hard | across | 0.043 | 73, at 37 Hz | 7.21 / 4.56 | 34.6 |

**The bounce on hard snow across corduroy:**
- **Converged in the step and the cell.** At h = 1.25 / 0.625 / 0.3125 ms the load rms is 73 / 134 / 141 N, 95–97 % of it in one peak at 37 Hz, with μ 0.043 / 0.042 / 0.041. A 0.25 mm cell at 1.25 ms gives 76 N. The large step damps it, as BDF2 does.
- **Switches at h = 0.625 ms** (134 N with everything on):

  | Switch | Load rms (N) |
  |---|---|
  | crush-front momentum off | 132 |
  | crushing friction off | 137 |
  | the age rule in place of the series element | 117 |
  | a vertical damper of 2000 N·s/m on the carriage (about 10 % of critical at 37 Hz) | 15, no peak; what is left is the ridge passing at 578 Hz |
  | launched at 5 m/s | 15 |
- **Geometry** (h = 0.625 ms):
  - a 50 mm pitch: 36 N, μ 0.046;
  - ridges 2 mm high: 47 N at 39 Hz, μ 0.044;
  - ice: the carriage leaves the snow, for 0.85 s of the run in all. The peak load is 3.3 W and the solver retries 138 steps.
- **The skier on legs** (`SET=skier`, hard snow, across, at the snow's step): 12.5 N rms with no peak, against 0.1 N on smooth hard snow. Newton needs 7.5 iterations and 5.0 line searches per step, against 3.4 / 0.03, and a step costs 57.8 against 44.5 ms.

**What the bounce is.** It is self-excited and converged in h and the cell. It is not the crush-front momentum, the crushing friction or the series element. About 10 % of critical damping kills it, and it needs speed.

That fits regenerative chatter as in machining:
- the forebody crushes each crest to a depth set by the ski's height at that instant;
- the body rides over those crests 45–80 ms later (about 0.8 m back, at 10–18 m/s);
- the elastic reload of the crushed crests is a delayed spring, which can feed a vertical mode;
- the energy comes from the forward motion, through the shovel and tail faces.

This is inferred from the switches; the mechanism has not been isolated. Its amplitude rests on two things:
- the reload stiffness (k_e, unsourced, 0003 b);
- a carriage without damping.

Frozen corduroy is known to chatter, but that is only qualitative, and no data is in hand. In the model a skier's legs absorb the bounce.

**Carves on flat terrain** (e35, 8 m/s, 4 s; the heading turns 70°, so the edge sweeps across the ridges):

| Snow | Relief | R_path (edge line), m | Load rms (N) | Newton its / line searches |
|---|---|---|---|---|
| Stuben | none | 22.1 (22.2) | 2.0 | 2.82 / 0.03 |
| Stuben | along | 22.1 (22.3) | 3.0 | 4.82 / 0.54 |
| Stuben | across | 22.1 (22.3) | 2.8 | 4.56 / 0.37 |
| Stuben | along, 50 mm pitch | 22.1 (22.3) | 3.2 | 4.91 / 0.43 |
| hard | none | 22.6 (22.7) | 6.9 | 3.86 / 0.16 |
| hard | along | 22.1 (22.2) | 8.5 | 5.78 / 1.45 |
| hard | across | 22.1 (22.3) | 10.4 | 5.83 / 1.48 |
| ice | none | 22.5 (22.5) | 12.0 | 4.50 / 0.37 |
| ice | along | 22.5 (22.6) | 21.3 | 6.34 / 2.43, 2 retries |

The carves hold on corduroy as on smooth snow.

**Single features** (straight run on Stuben, crossed at 30° 1.2 m ahead):
- **A groove 70 mm wide and 3 mm deep, and ridges 40 mm wide and 3 or 8 mm high:** the heading is unchanged. The peak load is 1.0, 1.1 and 1.4 W, and the 8 mm ridge lifts the ski for under 0.01 s.
- **Standing on corduroy** (Stuben, along): the deepest column sinks 0.56 mm, against 0.12 mm on smooth snow. The crests carry the load.

## What this says
- **The columns already handled the mechanics of rough snow; the description of the surface was missing.** Stage 1 adds it for relief that is the pack's own snow.
- **Set corduroy on piste snow is nearly invisible to a long ski.** Drag rises 0–5 %, the load ripple is a few newtons, and carves are unchanged. A 1.7 m ski spans about 50 ridges, and their forces average out.

  By hand: on Stuben a flat ski crushes the crests about 0.13 mm. Crushing them costs about 0.02 N of drag, against 17 N of friction.
- **Frozen corduroy (hard snow and ice) is rough across the line.**
  - Drag rises 5–15 %.
  - The rigid carriage bounces or is thrown off the snow.
  - A skier's legs take it as a broadband ripple of about 3 % of the load.
  - Carves still hold.
- **Accuracy limits:**
  - no sourced corduroy geometry;
  - the relief is the pack's own snow (set or frozen only);
  - the unsourced reload stiffness sets the bounce;
  - the carriage has no damping.

## Decision (stage 2): old tracks
- **`Relief::track(a, b, width, depth, tilt)`:** a band from a to b, `width` wide.
  - Its pressed depth across the band is depth + tilt·v, with v the offset from its centre line and 0 outside. `Relief::pressed` gives the deepest of all tracks at a plan point.
  - A track adds no height. Its floor is the memory: a column swept to depth b keeps the law's own memory F(b) (`swept_memory`, as a swept patch does), so it crushes again only below that.
- **Read, not stored.** Every contact reader takes the larger of a column's own memory and the old tracks' at its centre (`Columns::reader_base`, `OldTracks`).
  - The old tracks' memory is stamped a ring before the newest step: older than any table, so its reload is aged and its Kelvin strain relaxed (0019, 0022).
  - Nothing is written to the tiles, so forgetting beyond the skis' reach loses nothing. A column the ski presses deeper keeps its own, deeper memory.
  - The reader caches the last depth and its memory: inside a track of even depth the law runs once.
- **Without tracks nothing changes:** the readers take no base (`Relief::has_tracks`). Golden identical, and a trace with tracks is bit-identical with and without the cache.
- **What it is:** one pass's compaction in the pack's own snow, aged as the series element ages any track. It is not the sintering that hardens an old track over hours, nor the berms beside it (Open).

## Stage 2 results (2026-12-16)
The scenario is the carriage running straight on a flat ski, 15° slope, Stuben, 10 m/s, 4 s (about 57 m). The track is 100 mm wide and 2 mm deep, 200 m long, centred 1.2 m ahead (perfsuite `OLD`). Without a track the heading holds at 0°.

| Run | Heading after 4 s | Yaw at 5 m | Yaw at 10 m |
|---|---|---|---|
| no track | 0° | 0° | 0° |
| along the line, centred under the ski | 0° | | |
| across the line at 30° | 0° | | |
| along, 30 mm off-centre (one edge over the rim) | −34° | −5.0° | −10.7° |
| mirror (30 mm to the other side) | +29° | +4.7° | +10.0° |
| the same, h = 1 ms | −42° | −5.6° | −12.1° |
| the same, cell 0.25 mm | −40° | −5.3° | −11.4° |
| a plain groove 1.8 mm deep, no compaction (`LINE`) | −24° | −3.7° | −8.3° |
| hard snow, track 0.5 mm deep | −14° | −2.0° | −4.0° |
| fresh snow (`fsoft`), track 5 mm deep (4 retries) | −2° | −3.9° | −7.5° |
| the skier on legs (`SET=skier`) | −21° | −1.3° | −3.1° |

- **An off-centre track pushes a flat ski out of it.** Within the first few metres the rim kicks the ski's yaw away from the track, and the ski is 60 mm to the side at 5 m. On the far side the ski runs on fresh snow and keeps turning slowly.
- **The early yaw is the measure.** It agrees within about 10 % across h and the cell and is mirror-symmetric within 6 %.
- **The heading after 4 s is not.** A flat ski has no yaw stiffness, so once kicked its heading drifts with no restoring moment: −34° at h = 2 ms, −42° at h = 1 ms.
- **It is mostly geometry.** A plain groove of the same depth gives about 75 % of the kick; the track's compacted floor gives the rest. A centred track and one crossed at 30° give nothing: the moment needs a rim under one side.
- **Legs take most of it.** The skier on legs yaws a quarter as much as the rigid carriage.
- **Accuracy limits.** The track's floor is the law's one-pass memory, which rests on the presets' unsourced k_e (as the bounce does). No one has measured a ski's response to a rut, so there is nothing to validate the size against. Skiers describe ruts both grabbing a ski and throwing it out, so experience does not settle even the direction. A carriage that cannot roll may also differ here from a ski that can tip toward the track.

## Cost
On rough snow Newton needs 1.3–2× the iterations and up to 5 line searches per step. Every crest puts the column law's onset corner under the ski, as the corner-straddling blocks do (0024, the blocks' Newton penalty). A step costs from 30 % less (along the ridges, where less of the base touches) to 60 % more (across). No fix has been tried.

Old tracks (stage 2), on one thread, against 21.4 ms/step with no relief:
- a track 1 µm deep, which pays every read and changes nothing: 25.0 ms. About 5 % of that is the relief's paths and about 12 % the reads;
- a 2 mm track centred under the ski: 26.7 ms;
- the threaded timings vary by ±15 % from run to run on this VM, too much to resolve these.

Before the depth cache the centred track cost 48 % more threaded (7.91 against 5.36 ms); with it, 7.09.

## Open
1. **Old tracks beyond one pass (stage 2 is built, above).** Still missing:
   - a track hardened by hours of sintering, or pressed by many skiers;
   - the berms beside it (stage 3);
   - a piste's worth of tracks from the game: `Relief::Sum` loops over its parts per read, so hundreds need a spatial index.

   The bench's older `TRACK` option, which seeds one band of memory within the memory's reach, stays for comparison.
2. **Loose snow on the surface (stage 3):** berms, crumbs, crud, chunks, corn. It needs snow that leaves the column (HANDOFF, displaced snow).
3. **The relief's own material.** Freshly tilled corduroy is weaker than the set pack under it. Resorts give a rule of thumb of about 8 h of sintering (unsourced). A relief layer with its own law needs a per-column layer depth. Sourced penetration data on fresh grooming is wanted.
4. **The cost of rough snow** (above).
5. **Validation:** chatter frequency or load on frozen corduroy, or a ski's vibration on piste, would test the bounce. None is in hand.
