# 0026: Validation sprint 1: the sledge gate's early radius is the skis' camber

**Status:** measured 2026-12-16. No physics change. The bench gains options: `KI` and `SERIES` on `sledge_turn`, `CAMBER` on `cornering`.

## Context
- **The check-in of 2026-12-16** found the model well verified but thinly validated. Its only whole-ski comparison with a measurement was Mössner's sledge (0007, 0019), parked with GS about 12 % too tight early and the sledge 13–15 % fast.
- **The plan:** use data in hand before sourcing new data:
  - reopen the sledge gate with the diagnostics 0019 named;
  - check Reid et al. 2020 against its tables;
  - look for whole-ski field data (Federolf; pressure profiles).

## 1. The sledge gate: what sets the early GS radius
**Settled against moving.** On the GS sledge (Table 1 mean H, μ_k 0.04, h 1 ms) the outer ski's edge line in the snow has a radius of:
- 28.5 m when settled at rest, where the inner ski reads 27.4 m and R_sc·cos θ is 27.1 m;
- 22.8 m at 0.5 s, then 22.2–22.5 m to 4 s.

The path's radius is 22.9–23.3 m over its first 13 m.

At rest the camber bridges: in 0.2 m bins, the tail and tip carry 37 and 50 N and the middle (1.0–1.2 m) 0. Moving, the ends drop to 0 and 13 N and the load moves under the binding, to 95–150 N per bin. The load centroid stays at the mount (0.83–0.86 m from the tail).

**What does not change it** (the edge radius at 1.5 s, first 1.5–4 s):

| Change | Moving edge radius, outer ski |
|---|---|
| none | 22.5 m |
| reload ratio `KI` = 1 / 3 / 10 (30 is the default; 1 is the age-free k_e = 10·H, about Mössner's own 10–12·H) | 22.2–24.0 / 22.2–23.4 / 22.2–22.9 m |
| H = 0.335 / 0.595 / 0.745 / 1.34 N/mm³ (×0.5 to ×2; Table 1 ± 1 SD inside) | 22.4 / 22.4 / 22.5 / 22.5 m |
| crushing friction off (`MU_CRUSH=0`) | 22.5 m |
| crush-front momentum off (`INERTIA=0`) | 22.5 m |
| step sweep off (`SWEEP=0`) | 22.5 m |
| base friction μ_k 0.001 | 22.5 m |

A fourfold change in hardness does nothing. So the tightening is not penetration geometry, where the waist sinking deeper than the ends would scale with 1/H.

**What does: the camber.** The GS ski's camber height (7 mm) is an estimate, copied from the race-GS preset. The path radius over the first 13 m of arc:

| Camber | GS path radius |
|---|---|
| 0 mm | 36.5–38.1 m |
| 2 mm | 31.3–32.1 m |
| 4 mm | 25.8–26.1 m |
| 7 mm | 22.9–23.3 m |

**The same on the cornering bench**, a steady carve with one GS ski: 43 kg, 35°, no side force, h 2 ms, second half of 2 s.

| Camber | v | R_e | R_path | ω/(v/R_e) |
|---|---|---|---|---|
| 7 mm | 3 m/s | 23.0 m | 22.4 m | 1.03 |
| 7 mm | 8 m/s | 22.4 m | 22.3 m | 1.01 |
| 0 | 3 m/s | 29.9 m | 34.8 m | 0.86 |
| 0 | 8 m/s | 28.8 m | 32.6 m | 0.88 |

At 0.3 m/s the ski has not yet passed its own length, so those rows are transients and are left out.

**The mechanism.** Without camber, a ski loaded at the binding settles into a bowl centred under the boot. Moving, its afterbody then rides shallower than the groove the forebody cut, and it holds nothing sideways. The ski yaws too slowly and the path opens past the edge line: the yaw deficit of 0007, now from the ski's shape rather than the contact.

Camber is a spring that presses tip and tail down. In motion it keeps the afterbody biting below the forebody's groove, so the whole edge carves. It also bends the ski into a deeper bowl, so the carve is tighter than R_sc·cos θ. Keeping tip and tail engaged is what camber is designed to do. Nothing in the snow law or the contact is special to it.

**The measured tracks, refitted.** Least-squares circles through the digitized points (±0.2 m reading error):
- **GS:** 27.8 / 27.0 / 27.0 m through the first 5 / 6 / 7 points (19 / 24 / 29 m of arc). 0019's "26 m over its first 20 m" is not reproduced. Three-point radii over about 10 m scatter between 22 and 37 m from the reading error alone.
- **CA:** 10.2 / 10.6 / 10.7 m over the first 12 / 17 / 21 m of arc.

**The carver** (path radius over the first 13 m; 4 mm is its current, default camber):

| Camber | CA path radius |
|---|---|
| 2 mm | 13.1–13.9 m |
| 4 mm | 12.2–12.7 m |
| 7 mm | 10.1–11.4 m |

**Reading.**
- **The early half of the gate measures the skis' camber** as much as the snow. Over 2–7 mm the model brackets both measured skis: GS 23–32 m against 27 m, CA 10–14 m against 10.4 m.
- **The measured radii imply about 4 mm for the GS ski and about 7 mm for the carver.** That is a prediction to check against the real skis, not a value to adopt. Adopting it would tune the ski to the gate. Mössner et al. 2014 may give the skis' camber (the full text is not in hand). One unvetted manufacturer's explainer gives 3–5 mm as typical (Salomon).
- **0019's "GS 12 % too tight early"** is the 7 mm guess. It is not evidence against the contact.
- **What the gate can test is unchanged:** the speed (13–15 % fast at μ_k 0.04) and the second half, where the sledge's unsourced geometry decides the tipping (0019).

**Both tracks at the implied cambers.** This is a fit, as Mössner's "H, S fitted" row is, run as a diagnostic (μ_k 0.04, h 1 ms, full track):

| Run | Δ | Time over the track | Path radius along the arc |
|---|---|---|---|
| GS, 7 mm (0019) | 2.46 m | −13 % | 22.8–23.6 m from the start |
| GS, 4 mm | 4.91 m | −16 % | 25.8–26.5 m to 23 m of arc; the inner ski lifts at 6 s and the sledge leaves the snow at 7 s |
| CA, 4 mm (0019) | 10.56 m | −15 % | 11.5–13.8 m to 17 m |
| CA, 7 mm | 8.26 m | −4 % | 10.1–12.0 m to 18 m, then 5.7–8.2 m past the fall line |

- **The early radius matches, but Δ does not follow.** Δ is the largest deviation, and it falls in the second half, where the sledge tips (0019).
- **GS gets worse.** With the looser early turn the sledge reaches the fall line faster and more of the track is run after the tipping.
- **The camber does not rescue the gate.** Its second half still turns on the sledge's unsourced geometry and on the speed.

## 2. Reid et al. 2020, checked against the text
Read in full, Methods to Conclusions; Figure 6 seen only as described in the text.
- Six Norwegian national-team skiers, 17–20 years old, April 2006, on hard, compact snow on a 19° slope. Gates 10 and 13 m apart, 12 turns per course.
- Four panning cameras at 50 Hz with DLT, digitising RMSE 2–5 mm. The ski is a 15-segment model of a 14 m sidecut slalom ski.
- Carving is counted where the attack angle is under 5°.
- **Turn radius against Howe's radius, carving points only:**
  - RMSE 27.2 / 44.5 m (10 / 13 m courses) overall;
  - above a 45° edge angle, 2.5 / 6.4 m;
  - below 45°, 42.0 / 71.5 m (references.md had "42–72 m").
- **Maxima and minima:**
  - edge angle up to 65.7 ± 1.7° (10 m course) and 70.2 ± 1.3° (13 m course; the abstract gives 71.0 ± 1.9°, an inconsistency in the paper);
  - minimum turn radius 3.96 ± 0.23 / 4.94 ± 0.59 m;
  - maximum attack angle early in the turn 15.1 ± 5.3° / 12.1 ± 4.9°.
- The formula of their Equation 1 is not in the fetched text, so R = R_sc·cos θ is assumed as Howe's.
- **0008's use stands:** the Howe band holds above 45°, and below it the field radii are not pure carves.

## 3. Federolf et al. 2004 (ISBS, Ottawa): field carving with force plates
- **Setup.** A high-level racer carved gates in the Neuss ski hall (November 2002) on Stöckli test skis with Kistler force plates under the toe and the heel. Two fixed high-speed cameras filmed the turns.
- **Measured:**
  - the outer ski's edge angle peaked at 60–74°, and the inner ski's was about 15° lower on average;
  - the normal force on the outer ski reached about 2500 N (read off Fig. 2), with the weight shifted clearly onto the outer ski.
- **The FE model's turn radius** agreed with the measured trace for the outer ski in the first turn, but not for the inner ski or in the transition. The agreement is shown only in a figure; no numbers are given.
- **The snow law measured there** (Eqs. 4–5): loading p = A·d + B with A = 6.5 kPa/mm below 40° of edge and 0.5 kPa/mm above, B = 65 kPa; unloading C = 15 MPa/mm. The page image was checked: "C = 15 MPa/mm", that is 1.5·10¹⁰ Pa/m.
  - This is independent support for the reload stiffness taken from Theile (`KE_SURFACE` 10¹⁰ Pa/m; Kelvin fit 1.3·10¹⁰).
  - It is 13–100× the plate unloading recorded from Federolf 2010 (0.15–1.15 GPa/m). The conflict is not resolved here; the two devices differ (constants.md).
  - It is a soft indoor snow (A near Federolf 2006's soft piste, 5 MPa/m), which makes it a candidate for an ordinary-snow preset.
- **Not usable yet:** the radii and forces are in figures, and the test needs a skier that edges and loads itself (balance, 0017 stage 2).

## 4. Leads found, not yet used
- **Scott et al. 2007** (*Sports Eng.*), snow-pressure profiles: sensors near the running edge of a carving ski read a mean of about 50 kPa with spikes to 300 kPa. The outside ski's contact was wider toward the rear. Abstract only, with no snow hardness, so not comparable yet.
- **Kröll et al.** (GS sidecut study): sidecuts of 30, 35 and 40 m gave different turn radii at the same edge angles. That needs a skier.

## Open
1. **The skis' camber:** from Mössner et al. 2014 or the skis' makers. Until then the sledge gate's early radius cannot be judged.
   **Standing 2026-12-16:** the user reports that Mössner et al. 2014 gives neither the skis' camber nor the sledge's geometry. No further data on the sledge is expected; the gate stays a detector at the assumed camber, and its early radius stays unjudged.
2. **Camber heights of every preset** are estimates (`ski::design`), and the carve depends on them at first order. A sourced camber range is wanted for the game's skis too.
3. **The pressure-profile check** (Scott 2007) needs the full text and a snow state.
4. **Neuss snow as a preset:** Federolf 2004's law is a sourced soft indoor snow. Mapping it onto L5 needs the same reading as 0006's Federolf mapping.
