# Brief 6d — One body on two legs

Physics review, 2026-12-17. The tested implementation is [98a9b82](https://github.com/rosenskis-png/Edge/commit/98a9b823eaad929ed87229b3a479c76d21a22e3b), based on merge b823e2f with main e1b865a. No core, solver, snow model, package, UI or Unreal changes.

**The skis no longer drift metres apart. The requested 10 mm spacing target still fails.** At the worst point of the strict 55° hold (1.24183 s), the plate centres are 361.386 mm apart. Subtract the rotated hip separation vector from the plate separation vector and resolve the remainder along and across the shared lean axis. Its axial component has magnitude **287.35 mm**, its transverse component **1.99 mm**. The soft axial law permits nearly the full differential travel of two legs with stops at ±150 mm. Tangential stiffness alone does not hold the distance at 220 mm. No additional restraint or correction was applied.

## Implementation and measurement

- One 72 kg B with local inertia (4.47, 3.60, 4.47) kg·m² begins at the midpoint of the plate centres, aligned to the slope and heading. The initial release angle banks the plates. The two 4 kg plates give an 80 kg skier. The ski mesh masses remain separate. Both legacy slider pose fields expose B.
- The guides measure rotating hip position and velocity at ±110 mm. Both forces in each pair act through its plate centre. The existing drive, swing, twist, roll and pitch laws are retained. Each axial target is half the body weight, removing the former edge bias. The two drag coefficients sum to 0.23 on B. Once per accepted solver leaf the summed reaction updates the common 50 ms, 65° lean filter using the normal under B.
- Spacing error is the maximum absolute difference between 3D plate-centre distance and 220 mm at accepted substeps, including settlement. All reported repeats and exact replays share the spacing figure unless separately listed. Test results below use Stuben at 8 threads and strict tolerance unless marked play.

## Airborne momentum

Isolate B and both plates, zero gravity, no snow or drag, drive each rotor directly at ±40 N·m for 1,500 steps of 2 ms. Peak change in total angular momentum from zero includes orbital and spin contributions about the world origin. Both signs gave the same maxima. The paired values exceed the old isolated single-mount test's 1e−10 threshold. That test still passes separately. The rotating-hip zero-force and instantaneous wrench balance checks pass.

| Bank | Drive per plate | Peak ΔL (kg·m²/s) | Max spacing error (mm) |
|---|---|---:|---:|
| 0° | −40 and +40 | 1.2101e−8 | 0.000414 |
| 30° | −40 and +40 | 8.0349e−9 | 0.002619 |

## Dynamics

The 55° request lasted 8.0005 s but lost nearly all speed. Peak edge was 65.684°, twist 43.813°, lean 53.266°, swing 3.332° and body spin 6.871 rad/s. There were 11,923 steps and 1,710 extra leaves, maximum depth 4. Maximum spacing error was 141.386 mm.

| Time (s, rounded) | Left speed (m/s) | Right speed (m/s) | Separation (mm) |
|---:|---:|---:|---:|
| 1 | 12.7392 | 13.0389 | 242.90 |
| 2 | 4.0413 | 3.2295 | 263.60 |
| 3 | 2.4673 | 2.3861 | 151.00 |
| 4 | 1.3335 | 1.3962 | 145.10 |
| 5 | 0.3194 | 0.3871 | 128.98 |
| 6 | 0.1522 | 0.0933 | 129.30 |
| 7 | 0.00891 | 0.01392 | 122.06 |
| 8 | 0.00082 | 0.00215 | 121.47 |

All four 8 m/s releases solved through step 101. All missed the 1° recovery criterion.

| Initial edge | Solver | Left / right edge at 101 (°) | Max spacing error (mm) |
|---|---|---:|---:|
| −15° | Strict | +4.681 / +4.804 | 27.157 |
| +15° | Strict | −4.750 / −4.628 | 26.920 |
| −15° | Play | +4.151 / +4.235 | 26.262 |
| +15° | Play | −4.718 / −4.690 | 26.748 |

| Other 6c trial | Outcome | Max spacing error (mm) |
|---|---|---:|
| 60° hold, flat | Completed 2 s, peak edge 64.852°, 3,640 steps | 159.018 |
| +60° to −60° at 0.75 s | Fell at 1.531833 s, edges −78.237° / −78.226° | 169.837 |
| 8° slope, 15 m/s, continuous 16° edge and 0.055 rotary | Fell at 2.698333 s, edges +78.229° / +78.002°, plate speeds 11.150 / 11.557 m/s | 78.535 |
| 12° slope, 25 m/s, same input after 16 s glide | Fell at 18.571500 s, edges −77.980° / −78.217° | 118.420 |
| 8° gentle replay, 2° and 0.005 | Completed 20 s and replayed exactly | 0.258 |

The mixed inputs use the existing sinusoidal edge, rotary and stance requests. Both failed replays matched through the rejected command. The falls above were triggered by the lack of a legal step. The release, reversal and two failed 20 s replay assertions remain in place.

## Matched steps and paired stop

Strict settlement and 15 m/s launch were common to all arms. Record strict inputs and each accepted substep, then replay strict, play, and strict with only B.x advanced one ULP (2.9387324147721823e−6 to 2.9387324147721827e−6 m). The strict replay and perturbed strict run both reproduced the reference trace digest in each case. The perturbation is very small at this coordinate. A zero denominator leaves the 3× sensitivity test inconclusive. All measured play deltas are tiny on the matched schedule. These numbers do not compare independent adaptive trajectories.

| Metric | Strict | Play minus strict | Perturbed strict minus strict |
|---|---:|---:|---:|
| 35° end speed (m/s) | 3.34657500478334 | +2.534e−12 | 0 |
| 35° radius (m) | 26.3709033162589 | +1.304e−11 | 0 |
| Stop distance (m) | 34.1863108395722 | +2.728e−12 | 0 |
| Stop time (s) | 4.436 | 0 | 0 |

The skier centre uses B and both plates. Radius fits the three centre positions at the first whole steps reaching 1, 2 and 3 s. Stop distance sums centre travel through the first whole step below 0.5 m/s. With full rotary and 35° requested from 0.45 s, that was step 3,171, with plate speeds 0.468744 and 0.533218 m/s and separation 178.678 mm. Both speeds individually fell below 0.5 at 4.472 s.

| Matched run | Duration (s) | Steps + extra leaves | Max spacing error (mm), reference / replay / play / one ULP |
|---|---:|---:|---|
| 35° | 4.000667 | 2957 + 336 | 54.439637 / 54.439637 / 54.439637 / 54.439637 |
| Stop including 2 s follow-up | 6.437333 | 4672 + 371 | 43.238720 / 43.238720 / 43.238720 / 43.238720 |

## Carver origin check

The 1 km, 12° carver test starts at 25 m/s. It preserves the 6c origin control (one ULP on **each** body's x at launch). This differs from the single-body tolerance control. The gap is the maximum world-position difference over all bodies sampled at baseline times, with interpolation only for comparison. End speeds use the existing whole-system metric including skis.

The shifted run peaked at 5.773889 mm versus 0.265202 mm for the perturbation, a ratio of **21.77**. This exceeds the retained limit of 10. The end-speed check passed with about 5.0 ppm relative difference. Integer-cell shifts and exact instantaneous reconstruction do not guarantee identical subsequent solves.

| Arm | End speed (m/s) | Max spacing error (mm) | Extra leaves in 20,604 steps |
|---|---:|---:|---:|
| Shifted | 24.767569 | 0.00006405 | 702 |
| Baseline | 24.767693 | 0.00006396 | 309 |
| Perturbed | 24.767704 | 0.00006593 | 292 |

The course stayed on class zero with a three-class test map. All three shifts at x = 256.02607, 512.06452 and 768.10644 m reconstructed all 55 positions bit-exactly. On every shift the x/y displacement equalled the integer cell counts multiplied back by each grid pitch exactly. The grids are planar. Height has no class cells.

| Grid | Pitch (mm) | x cells on each shift | y cells |
|---|---:|---:|---:|
| Stuben | 0.4890738004 | 523520 | 0 |
| Fresh | 1.9562952015 | 130880 | 0 |
| Hard piste | 0.4890738004 | 523520 | 0 |

## Play cost

Each timing pair gives **ms per whole step / wall seconds per simulated second**. Runs were serial, in release mode, on the 6c flat 15 m/s launch to at least 4 s, without timing settlement or final hashing. Both passes used 8 threads on Stuben and 16 on fresh snow. No concurrent test or build was scheduled. Background load was not independently measured. The 4 s stop case measures the opening only.

| Surface | Request | Steps | Extra leaves | Pass 1 | Pass 2 | Max spacing error, both (mm) |
|---|---|---:|---:|---:|---:|---:|
| Stuben | Glide | 2000 | 0 | 2.267 / 1.133x | 2.106 / 1.053x | 0.000116 |
| Stuben | 35° | 2957 | 0 | 1.731 / 1.279x | 1.696 / 1.254x | 54.701422 |
| Stuben | 55° | 6050 | 0 | 1.380 / 2.087x | 1.404 / 2.124x | 140.230141 |
| Stuben | Stop | 2844 | 0 | 2.115 / 1.504x | 2.091 / 1.487x | 41.265755 |
| Stuben | Tree band | 2000 | 0 | 2.250 / 1.125x | 3.021 / 1.510x | 0.000116 |
| Fresh | Glide | 2000 | 0 | 4.229 / 2.115x | 4.590 / 2.295x | 0.004209 |
| Fresh | 35° | 2971 | 1 | 5.625 / 4.177x | 6.299 / 4.678x | 58.306595 |
| Fresh | 55° | 6061 | 1 | 4.940 / 7.485x | 5.494 / 8.325x | 141.316938 |
| Fresh | Stop | 2844 | 0 | 6.304 / 4.482x | 6.883 / 4.894x | 41.971869 |
| Fresh | Tree band | 2000 | 0 | 4.262 / 2.131x | 4.665 / 2.333x | 0.004209 |

All ten repeats matched on every non-timing field, including solver work, spacing and endpoint digest. To reproduce, set EDGE_THREADS as above and run `cargo run --offline --release -p edge-sim --example cost -- SURFACE CASE 4 game` twice. SURFACE is stuben or new_snow_10. CASE is glide, carve35, carve55, stop or band. The final CSV field is the maximum absolute spacing error in metres.

## Reproduction

Use `EDGE_THREADS=8` and `cargo test --offline --release -p edge-sim --lib FILTER -- --nocapture --test-threads=1` with each of paired_air, rotating_hip, air_and_momentum, paired_geometry_and_stop, carve55, step_rule, ported_mount, replay, tolerance and tests::floating_origin. For the last filter add `--exact` after the separator to omit GS. The tests intentionally retain the 6c acceptance criteria. The measured cases above cover the requested fixtures, not the entire workspace suite.
