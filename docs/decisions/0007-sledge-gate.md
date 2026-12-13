# 0007 — System gate: the Mössner 2014 sledge turn

**Status:** gate built, not passed. After the outline fix (2026-12-08) both runs follow the measured track until the sledge is too fast and tips over outward. Speed (friction) and the unknown sledge geometry now set the result. Before the fix, the skis yawed at about half their carving rate on hard snow.

**Standing (2026-12-09):** every result below was run on the station contact. The bench (`sledge_turn`) was ported to the column contact when the station contact was removed (2026-12-09). A 0.3 s smoke run settles without retries and steps at 3.7 ms per 1 ms step (366 ms on the station contact); the gate itself has not been re-run.

**Standing (2026-12-12):** re-run on the column contact with the aged reload in 0019 ("Open 7: the sledge gate on columns"). GS now carves at 23 m from the start (here 40–47 m), about 12 % tight against the track. Δ 2.46 m (GS) and 10.56 m (CA) with μ_k 0.04, 13–15 % fast; with μ_k fitted to the time, 3.64 m and 6.51 m. The second half is decided by tipping, which hinges on the unsourced sledge geometry.

## The test
Mössner et al. (2014) ran a rigid sledge on two skis, both edged 35°, on a 13° planar slope (Stuben, Mössner et al. 2001). It starts in a traverse and turns on its own, so the turn belongs to the skis and the snow alone. A theodolite surveyed the track of the loaded outer ski. Two runs:
- **GS:** giant-slalom skis, hard snow, H = 0.670 ± 0.075 N/mm³, track 66.9 m in 10.0 s.
- **CA:** carver skis, soft snow, H = 0.120 ± 0.046 N/mm³, track 41.7 m in 9.5 s.

The paper gives everything a forward simulation needs except the sledge's stance width, centre-of-mass height and lateral position, and frame inertia. Those are assumptions here (stance 0.45 m, centre of mass 0.40 m up, midway between the skis).

The measure is Δ, the largest distance from a track point to the simulated path of the outer ski's mount point. Their results:

| | GS hypoplastic | GS elastic | CA hypoplastic | CA elastic |
|---|---|---|---|---|
| Table 1 mean H, S | 0.85 m | 2.32 m | 0.70 m | 10.47 m |
| H, S fitted within ±1 SD | 0.44 m | 0.60 m | 0.14 m | 7.5 m |

In every case their μ(v) is fitted to light-barrier times: 0.096–0.118 (GS) and 0.080–0.096 (CA). That covers all along-track dissipation, compaction included. Our run is unfitted, so the fair comparison is the Table 1 row.

Bench: `cargo run --release -p edge-bench --example sledge_turn gs|ca`, h = 2 ms. A run takes 1–2 h. Diagnostics:
- `PROFILE`: station loads and sinkage, the edge line's radius in the snow, sideways velocity and force.
- `YAWLOG`: yaw rate against the carving rate, and the snow's sideways force and moment for forebody and afterbody.
- `STEPLOG`, `RETRY_LOG`.

## Inputs checked
- **Stiffness.** Their spring constants are per joint of a 19-segment chain with joints 0.1 m apart, so EI = C·0.1 m. The GS peak is 740 N·m², plausible for a 19 mm race ski. Our conversion, C·L/19, is within 4 % for GS and 13 % low for CA. That gap is negligible next to the effects below.
- **Binding.** In their model the boot sole joins the binding through spherical joints, with the toe bracketed and the heel on a slide. Our rig binding clamped the pitch at toe and heel, which locks the ski straight under the boot. Under 430 N that left a 0.6 m gap at the GS centre, and full edge contact would need ~700 N. `SledgeSpec::pitch_kr = 0` frees the pitch as theirs does: settled, the GS edge line in the snow then has a 27.4 m radius, the pure carve being 27.1 m.

## Results (μ_k 0.04, μ_c 0.15, Table 1 mean H)
- **CA, clamped:** Δ = 17.3 m. Track time 7.14 s.
- **CA, pitch free:** Δ = 14.9 m. Track time 6.97 s (−27 %, so too little friction).
  - The first 13 m follow the track within 0.4 m, at radius 10.8–12.1 m against 10.5 m measured (clamped: 13.4–13.9 m).
  - Past the fall line (v > 6 m/s, outer ski 600–700 N) the radius opens to ~58 m. The measured track keeps turning at ~10 m.
- **GS, both bindings:** radius 40–47 m from the start, against ~25 m measured and 27 m pure carve. Freeing the pitch does not change it.

## Diagnosis: a yaw deficit on hard snow
Moving GS skis are bent to an edge radius of 23 m in the snow, yet the sledge's path radius is ~45 m. Mean over 0.25–0.5 s:
- yaw rate 0.074 rad/s, against 0.146 rad/s for v/R_e;
- slip at the mount a steady 0.4°;
- net snow yaw moment ≈ 0 (−2.5 and +1.8 N·m on the two skis);
- snow's sideways force 89 N outward, which balances gravity's pull toward the fall line.

So this is an equilibrium, not a transient: the snow produces no restoring moment for a yaw rate half the carve's.

The forebody carries almost no sideways force, ±2 N per station on 114 N of load. The sideways force sits in the afterbody behind the boot, as a couple: inward at 0.1–0.45 m, outward at 0.49–0.73 m. The more load a ski takes, the wider the path. With the centre of mass over the outer ski (830 N on it) the radius reaches ~100 m.

**Ruled out:**
- stiffness conversion, binding pitch, camber (the ski reaches the carve shape);
- centre-of-mass position (it makes the path wider, not tighter);
- crushing friction (μ_c = 0: same yaw rate);
- the step sweep (`SWEEP=0`: same).

**Left: the base contact law.** *(Superseded by the cornering bench below: the cause was the section's extrusion frame, not the contact law.)* In a vertical-column world a station cutting fresh snow offers no resistance to a small slip angle, because its swept cross-section does not change. Sideways stiffness comes only from stations that follow a groove cut ahead of them. On hard snow the forebody penetrates ~1 mm under light load, and the loaded afterbody cuts below the forebody's groove. So the front of the ski steers weakly and the back cannot hold the line alone.

Mössner's model is different. It has an explicit wall-shear force S·ε per length on every subsegment moving into its wall, and its "hypoplastic" memory is one-dimensional: a follower is in reload whenever its edge is shallower than the deepest point ahead, wherever it sits sideways.

The data side of this is already open in [0006](0006-one-snow.md) P6, item 5. The sideways onset is wall shear τ·e (S_f ≈ 0.13 MPa), a property separate from crush onset, whereas vertical columns give H·e². The gate is now system-level evidence for that item: shear is what holds a carve on hard snow.

## Cornering bench and the outline fix (2026-12-08)
`cargo run --release -p edge-bench --example cornering gs|ca` (`bench/src/corner.rs`). One Mössner ski on a carriage on flat snow, at 3 m/s, 43 kg and a 35° edge. The drive holds the speed and the edge angle, and pitch unless `PITCH_FREE=1`. It pushes sideways with a set force F (+ toward the inside), standing in for gravity across a slope. Yaw is free, so the snow alone sets the path. R_e is a circle fit to the edge line in the snow. Means are over the second half of 1.5–2 s. A run takes minutes.

**Before the fix.** Every GS case under-rotated:

| GS case | R_path | R_e | ω/(v/R_e) |
|---|---|---|---|
| F = 0 | 70.0 m | 23.6 m | 0.33 |
| F = +50 N, +100 N | 47 m, 36 m | 23 m | 0.49, 0.62 (tighter by skidding, slip +0.4°) |
| memory cell 1 mm (0.5 mm partial) | 74.6 m | 23.5 m | 0.32 (0.31) |
| μ_k = μ_c = 0, no step sweep | 53.8 m | 23.2 m | 0.44 |
| F = −150 N | 400–1000 m | 23 m | ≈ 0.04 |

CA carved at F = 0 (10.0 m on 9.2 m, 0.92), but not at F = −150 N (49 m on 9.3 m, 0.19).

Two diagnostics:
- **Yaw locked to v/R_e (`LOCK=1`).** The ski then tracks its edge line laterally (R_path ≈ R_e, slip 0.1°). So the snow can hold the line. What it lacks is the moment: the lock had to supply +23 N·m into the turn (+16 N·m with friction and sweep off).
- **Fore-aft balance.** Freeing the carriage pitch (load centroid within 2 cm of the carriage) changed little.

**Cause: the section's extrusion frame.** A station is a cross-section. The code extruded it along the centreline tangent x̂ over its slab (±tributary/2) when imprinting facets, slid it along x̂ onto its reference line when building the swept hull and bridges, and measured μ_c's across-travel against x̂. A sidecut ski's outline at the edge runs along the edge line, which flares off x̂ by β = dy/ds (≈ s·cosθ/R_sc in a carve, up to ~2° near the GS tip). Three consequences:
1. Each station's groove widens inward by |β|·half (≈ 0.6 mm mid-forebody on GS), as a flat floor. On hard snow that slack is far wider than the reload band (30–150 µm), so followers get no lateral guidance from the groove.
2. A carving station appears to slip across its own section by β, so the sweep's D and μ_c push the tip out and the tail in, against the turn.
3. Slip signs are judged in the centreline frame, so the ski steers at the centreline curvature 1/R_cl = 1/R_e − cosθ/R_sc rather than at the edge line's. For GS (R_sc ≈ 33 m, R_e 23.4 m) that predicts ω/(v/R_e) ≈ 0.41, against 0.33–0.44 measured.

**Fix (`core/src/ski/contact.rs`, `outline`).** Each section vertex j carries (dy_j/ds, dz_j/ds) from its neighbouring sections. Its outline direction is t_j = x̂ + R·(0, dy_j/ds, dz_j/ds). Facets are extruded along t_j, hull and bridge points slide along t_j, facet and bridge planes contain the mean t of their two vertices, and D and μ_c act across the outline. It is pure geometry: no constant changed. A ski without sidecut (the machining tool) is unchanged.

**After the fix:**

| Case | R_path | R_e | ω/(v/R_e) | slip |
|---|---|---|---|---|
| GS, F = 0 | 27.3 m | 27.0 m | 0.97 | −0.11° |
| GS, F = −150 N, pitch free | 25.7 m | 24.7 m | 1.00 | −0.11° |
| GS, F = −280 N, pitch free | 25.3 m | 23.2 m | 0.92 | −0.42° |
| GS, F = +100 N | 28.7 m | 28.0 m | 0.98 | −0.03° |
| CA, F = −150 N, pitch free | 11.3 m | 9.9 m | 0.88 | −0.76° |

The GS ski now carves on hard snow from F = −280 N, where the snow holds 0.57·N near the base normal, to F = +100 N, where the edge is over-tilted for the load and the snow pushes outward through the side face. The CA ski on soft snow under 150 N of side force carves with some skid.

### Sledge with the fix (μ_k 0.04, μ_c 0.15, Table 1 mean H)

| | Δ | Deviations along the track | Radius at arc s | End |
|---|---|---|---|---|
| GS | 7.71 m | ≤ 1.36 m over the first 43 m, then 3.6, 7.7 m | 23, 22, 24, 28 m to s = 18 m (measured ~25 m), then 34–41 m | inner ski at 0 N from 5.5 s (11 m/s), tips at 6.7 s |
| CA | 12.61 m (was 14.9 m) | 0.15–3.3 m over the first 26 m, then 6.0, 9.2, 12.6 m | 11–15 m to s = 23 m (measured 10.5 m) | inner ski at 0 N at 5.5 s (7.5 m/s), outer at 6.0 s, tips |

- **The path now holds.** The early turn matches: GS deviates at most 1.4 m where it earlier ran at 40–47 m radius.
- **Both runs end tipped over.** The sledge rolls outward once lateral acceleration times centre-of-mass height beats half the stance against gravity. That depends on two assumptions (stance 0.45 m, centre of mass 0.40 m up) and on speed.
- **We are too fast.** GS covered 49.5 m in 6.75 s, reaching 11.7 m/s; the measured run took 10.0 s for 66.9 m. CA covered 33.6 m in 6.95 s, against 41.7 m in 9.5 s.
- **Their μ(v) of 0.08–0.12 includes all along-track dissipation.** Our μ_k of 0.04 plus what the contact dissipates is evidently well short of it.
- Before the fix the CA run never got fast enough to tip, because its radius opened to ~58 m.

Diagnostic in progress: both runs with μ_k set to their fitted μ (GS 0.107, CA 0.088), to test the path at their speeds. This is labelled a diagnostic: it double-counts our contact dissipation, and is not the model's prediction.

### Strip ends and run time (2026-12-08 b)

- **The outline fix left the step sweep's strip ends at constant u.**
  - Faces and the strip planes are slid along each vertex's outline, but the band test and the fixed end's jump line still used u = const.
  - That was exact only when everything slid along the centreline (β = 0). Now each end sat β·Δw off its vertex: tens of µm.
  - So the moving end fell inside the faces next to its vertex. δ_p jumped there by ~30 µm, with no breakpoint and no jump term: the force was not the exact gradient there.
  - Found when a per-piece plane lookup disagreed with the per-point one on ~19k Gauss points in 0.1 s of cornering.
  - The ends are now the lines through the vertices along their outlines. The remaining disagreements are on slivers ≤ 2·10⁻¹¹ of a face long.
  - Cornering at 8 m/s is within its step-to-step noise: R_path 28.7 → 28.3 m, ω/(v/R_e) 0.92 → 0.97, slip −0.17° → −0.19°.
- **Speed.** Changes other than the strip ends are bit-identical on the cornering bench: plan cache, imprint bucketing, envelope walk, hashed tiles, and δ_p looked up once per breakpoint window.
  - GS sledge settle: 254 s → 49 s.
  - First 100 run steps: 1386 → 393 ms/step.
  - Cornering at 8 m/s for 0.6 s: 80 s → 30 s.
- **The GS diagnostic at μ_k 0.107 (old binary) failed at t = 0.36 s.** Newton did not converge in 40 iterations, after 45 of 361 steps had been retried in half steps (6.1 s/step). It is to be rerun on the fixed contact.

## Next
*(Item 1 done, see above; item 2 reopened as a separate question, since the yaw deficit was not evidence for it. Item 3, friction, is now the blocker, together with the sledge geometry: stance and centre-of-mass height decide when it tips.)*
1. **Cornering bench, before any model change.** One ski on a carriage at a prescribed radius, speed, load and slip angle, on GS snow. It measures sideways force and yaw moment against slip: the ski's cornering characteristic.
   - It takes minutes, where the sledge takes hours.
   - It separates the contact law from the sledge.
   - Compare against Mössner's model, with and without its S·ε term.
2. **Then decide the wall-shear property (0006 P6.5).** This is a snow-model decision, not a sledge fix.
3. **Friction for the time comparison.** Their μ(v) lumps all along-track dissipation. Ours is μ_k plus what the contact dissipates, so compare times only once the path holds.
