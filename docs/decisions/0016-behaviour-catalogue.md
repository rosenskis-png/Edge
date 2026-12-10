# 0016: The behaviour catalogue as checks

**Status:** built 2026-12-10. Bench tooling; the physics is unchanged (golden identical).

## Context
0015 left Open 1: write down what a ski should do, as ranges, and test the model against it rather than against the numbers it was built from. On 2026-12-10 the user supplied two documents (`references.md`): a catalogue of expected ski behaviour (265 entries, with relations and measured field values in its Appendix D) and a description of big-mountain terrain and snow (ten sliders, 35 snow types as slider profiles, processes). The user's own reading of the replays came the same day. The physics looks real. The crashes after the driven airs look like what an unabsorbed landing does. An expert-skier model should solve much of what remains, so the catalogue should mostly confirm the fit and not require much new code.

## Choice
- **Read runs against the catalogue, skier-independent entries only.** A rigid carriage that holds its edge can show glide, stopping, carving on the edge line, skid braking, holding and slipping on a slope, lift-off, compression and sinkage. Entries that need a skier (balance, absorption, active pressure), air drag, displaced snow or snow state are listed as blocked, each with what blocks it (`docs/behaviour.md`).
- **The bands come from the catalogue.** Its relations, a = g(sin α − μ cos α), s = v²/(2μg), R ≈ R_sc cos θ, v² = g·r and W(1 + v²/(g·r)), with μ over its field range 0.023–0.139, give each band. Bands that I set myself are marked as mine. The S7 mapping from presets to snow types was fixed by the presets' names before the run.
- **In perfsuite.** `Sc::cat` holds the entries a scenario tests and `Check` its reading. Set checks compare scenarios: the edge order of hockey stops, ice against hardpack, tail against tip first, the flat glide-out against the slope glide, and radius against edge. 19 new free scenarios join the 12 of 0015, with the hockey stop at 30° shared. The driven holds on a slope carry the 4.03/4.04 checks. The viewer tags every scenario with its entries and shows the expectation, the measurement and the set checks.

## Results (first run)
The table is in `docs/behaviour.md`. 27 checks pass and 4 fail.
- **Pass:**
  - Glide: μ 0.040 tip first and 0.041 tail first; 0.041–0.042 on the flat, from distance and from time.
  - Uphill stall and back-slide: stops at 3.36 s against 3.43 s at μ 0.04, then runs straight tail first.
  - Carve radius against edge: 25.0, 22.3 and 19.7 m at 20, 35 and 50°, with no slip.
  - Hockey-stop rate against edge: 0.41, 0.66 and 0.96 g at 15, 30 and 45°.
  - Holding at 30° and sideslip on an under-edged ski.
  - Lift-off on both sides of its speed.
  - The dip: 1.58 W measured against 1.66 W.
  - Sinkage of the five hard presets.
- **Fail:**
  - Ice: a held skid brakes at 0.49 g, against 0.66 g on hardpack.
  - Sinkage: none of the three presets mapped to soft snow (fsoft and soft as E3 packed powder, groomed as E5 corduroy) sinks as those types do. They sink 3.8, 0.3 and 0.06 mm against 10–30 and 2–10 mm.

## Readings
1. **The skier-independent mechanics fit,** and they fit for the right reason: the contact adds nothing spurious. On a flat ski, glide returns μ_k = 0.04 unchanged, so the columns add no plowing drag on hard snow. The ballistic and compression relations hold. The hockey stop's edge dependence comes out of the crushing law and was not tuned in. These relations are simple: a pass says the model is consistent and in range, not that μ_k is right. μ_k is still an estimate, now known to sit inside the field range.
2. **The two failures are on the snow side, and no skier will hide them.**
   - **Ice:** the direction is right but the size is in question. The grip cap already falls with hardness (sideways over vertical at 45°: 0.79 on groomed, 0.51 on ice; HANDOFF), and a held skid on ice brakes at 0.74× hardpack. The catalogue says skids on ice are "long and fast" and the terrain and snow document says grip "falls steeply" at index 6. Both are qualitative, and the "under half" band is mine. The crushing friction `MU_CRUSH` (Tada, compacted snow) applies unchanged on ice, which is the likely reason the skid barely drops. The driven static hold on ice drifts only 5 mm under 170 N (0015). Settling it needs data on a steel edge scraping ice sideways, not a term (`references.md` Wanted).
   - **Soft pistes:** by sinkage, every preset is a firm piste, E4 to F2. The presets were measured on prepared pistes, and under a flat base a volume law p = H_V·δ sinks micrometres. The soft families need the loose-snow work of HANDOFF open 6.
3. **The carve sits inside its ideal radius.** It runs on its own edge line, but that line lies 7–19 % inside R_sc cos θ, most at low edge: the edge sinks deeper under the boot than at the tip and tail. The band was ±20 % and is met. The bias is worth a run on hard snow.
4. **Two lessons for test design.**
   - A 15 cm dip 5 m wide is bridged by a 1.97 m ski: about 1.1 W, against 1.72 W at its floor. The catalogue's relations assume terrain that curves over lengths much longer than the ski, so the dip test uses 1 m by 16 m.
   - The dip first ran on flat snow, because the terrain was set only for a positive roller. The check caught it: a peak of exactly 1 W.
5. **On the driven airs** (the user's reading): the crash itself is what an unabsorbed landing at an angle does. Two parts of the driven runs are the bench's doing:
   - **The speed gain in the air:** 20 → 28 m/s in `roller400 carve v20`. The drive pushes the carriage inward at about 1.5 g, and nothing resists that in flight, so it lands crabbed.
   - **The spin after landing:** the drive keeps holding the speed.

   The free airs, with no drive, land clean: 0.60 s of air at 11 m/s over a 15 cm ridge.

## Open
1. **Ice:** a sourced resistance for a steel edge scraping ice sideways.
2. **Soft snows:** a loose-snow law and presets for E3, E5 and the A family (HANDOFF open 6). The S7 checks stay red until then.
3. **The carve radius on hard snow and ice:** one cheap run each.
4. **Static friction at a crawl** (4.01, 4.16, 4.17). μ_s = 0.12 is unsourced, and the catalogue says only "a few degrees on groomed snow".
5. **The drive in the air** (0015 Open 2): release its side force and speed hold while the ski is off the snow. A bench change.
