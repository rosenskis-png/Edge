# 0030: Continuous snow: a state by place and by time, set by sliders

**Status:** proposed 2026-12-17, not built. The user chose the four sliders below as the first set (2026-12-17). Once built it takes over 0028 stage 2's palette (0028 then gets a Standing line). The values below are the laws' existing ones. Every new choice is marked as a judgment call or an open question.

## Context
- **The user (2026-12-17):** the end goal is smooth, natural transitions between snow states set by sliders, not snow presets. Asked whether snow should vary across the map or over time, the user answered both.
- **What 0028 stage 2 does:** a class map over a palette of snowpacks, read at the nearest node, with a column grid per class.
  - Boundaries are sharp, and a track's memory stops at them. 0028 accepted that because the snow really changes at a real boundary. Inside a smooth gradient there is no such boundary, so the loss would be an artefact.
  - A palette cannot move over time.
- **What the laws already have.** Every preset in use is a point in one family:
  - **The base:** Mössner et al. 2013's one linear layer, p = H_V·δ, over their measured range H_V = 0.04–90 N/mm³, from soft spring snow to the late-summer glacier. Reload k_e = 10·H_V.
  - **The top:** new snow of density ρ₀ and depth D over that base, on Abele & Gow's envelope (0021), with its own μ_k of 0.06 (Wolfsperger et al. 2021) going over to the base's where the compacted top thins to a film (0028, two layers).
  - **Theile's series element and reload, the same everywhere** (0022; a world's snows share `series`).
  - **D already varies by place:** `Snow::top_depth` with `Snowpack::at_depth` (0028, two layers).
  - **Nearly smooth as the top vanishes:** at D → 0⁺ the law keeps the envelope's onset σ_b(ρ₀), about 0.1 kPa at 100 kg/m³, against 10–100 kPa under a ski. At D = 0 it is the base.

## Proposal
1. **A state, not a class.** Each place has a snow state: H_V of the base, ρ₀ and D of the top, and μ_k of each. Temperature, wetness and crusts come later. They need sources (0028 plan, item 1).
2. **By place:** each state variable is a smooth field over the map, a bicubic B-spline like the cover's depth (0028), sampled at each ski element's centre at the step's guess. As today, an element takes one law per step. An element is at most 9 cm long, so a gradient is followed at that scale.
3. **Over time:** sliders move the fields, or later the weather that sets them (stage C). The fields are read at each step's start. A law changes between steps, never within one, so every solve sees one law.
4. **Tracks keep their compaction** (judgment call). A column's memory is a depth: its plastic sinkage δ_p and Kelvin strain (0022). When the snow changes under it, the depth stays and the new law reads it. A track pressed into firm snow that softens stays a track.
5. **Grids by cell band, with memory handed over** (new mechanism).
   - The cell follows the law (`Snowpack::plan_cell`: the depth to 1 MPa over 16, 0.5–2 mm, powers of two apart). 0028's grid per class becomes a grid per band (0.5, 1, 2 mm).
   - Where an element's band changes, because it crosses a gradient or because a slider changed the snow under it, the element first carries the memory it reaches into its new band. Fine to coarse takes the mean of the fine columns in a coarse cell; coarse to fine copies (judgment call). Measure the mean against a single fine-grid run.
   - A track then runs on across a band edge.
6. **The step and the cost.**
   - The step is taken from the hardest law an element can reach within a step, as the bench now takes the shorter of two snows' limits.
   - A blend is nonlinear. The linear law's fast path is left only on bare piste, so fresh snow's cost is the normal case (HANDOFF Cost: the commit is creep).
   - An element whose state changed builds its own law: a 145-entry table, an exp and a ln each, a few µs. Cache it by exact state. Measure.

## Sliders: the first set (chosen by the user, 2026-12-17)
Each is a physical variable within a measured range.

| Slider | Variable | Range | Note |
|---|---|---|---|
| Firmness | H_V of the base, log scale | 0.04–90 N/mm³ (Mössner 2013) | spring slush to glacier ice |
| New snow | D, the top's depth | 0 to about 10 cm | shallow snow only: the columns have vertical walls, so depth beyond about a ski's width is outside the law (0021) |
| New snow weight | ρ₀, the top's density | about 50 to below 500 kg/m³ | the envelope needs ρ₀ < 500; check the low end against Abele & Gow |
| Glide | μ_k per layer | measured ranges (docs/constants.md) | temperature and wetness need sources (0028 left out) |

Weather sliders (snowfall, temperature, sun, wind, time) that drive these through a model are stage C: 0028's snow-cover model, built on top of this.

## Stages
- **A. State by place:** the fields, a law per element, grids by band with memory handed over.
  - Measure a piste-to-new-snow gradient over 20 m: forces as smooth as the gradient, a track continuous across a band edge, and the cost against 0028's palette.
- **B. State over time:** sliders moving the fields during a run.
  - Tracks persist. Snowfall over a track (below).
  - Measure a run while firmness and new snow are swept.
- **C. Weather to state:** 0028 stage 3, the snow-cover model.

## Open
- **Snowfall over a track.** A column holds one memory (0022). New snow on a track is an uncompacted top over a compacted base, and real tracks are felt through it. That needs a memory per layer. Until then, either the track is forgotten under new snow or kept at the surface. To decide.
- **The fine-to-coarse rule** (mean or max), measured.
- **Deep snow** beyond the shallow-snow law.
- **Friction by temperature and wetness, and wet snow's mechanics,** which need sources.
- **The reload switch:** new snow's own constructor (`new_snow_on`) switches k_e between 3·10⁸ Pa/m and 10× the steepest slope. With the base's H_V varying, that switch must not become a jump; check it.
