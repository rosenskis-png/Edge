# Cottonwood · Brief 6c and core speed review

2026-12-17. Physics review draft on `codex/world-sim`. The merge [ee1c9a8](https://github.com/rosenskis-png/Edge/commit/ee1c9a88b0171bd3bae45ffe4c56925c4b08e0dd) brought main 4cf8f0e into the existing 6c draft 69eab36. Measurements below are from [407d4b9](https://github.com/rosenskis-png/Edge/commit/407d4b9341360528308a813d4c062ee7f74c78f0). The protected paths match that main commit.

**Use 8 threads for Stuben and 16 for fresh snow when benchmarking.** These won all five cases on their respective surfaces at both tolerances. The runtime does not change thread counts on its own. No case reached real time. The 55° request on fresh snow is the most expensive. The existing two-mount fixture still lets the skis separate, so completing a timed run only establishes the cost of the specified inputs.

| Snow | Threads | Play wall / sim | Default wall / sim | Play wall time saved |
| --- | ---: | ---: | ---: | ---: |
| Stuben | 8 | 1.744× | 3.048× | 42.8% |
| Stuben | 16 | 2.016× | 3.246× | 37.9% |
| Fresh | 8 | 5.881× | 6.461× | 9.0% |
| Fresh | 16 | 4.610× | 5.359× | 14.0% |

Each row uses total measured wall time divided by total simulated time across the five cases. Both columns use the new core, so this measures the preset effect only. There is no uncontaminated pre-merge speed baseline here.

## 40-run cost table

Cells show **milliseconds per whole step / wall seconds per simulated second**. Lower is better. Whole steps include the cost of all Newton attempts and retry subdivisions. Cost excludes settlement, package loading and the final digest. Play means `NewtonSettings::game()`, velocity 1e-8 m/s and residual 1e-12. Default uses 1e-12 for both. Play is selected with `EdgeSimConfig.play = 1`. The C layout is unchanged.

| Snow | Request | Play 8 | Play 16 | Default 8 | Default 16 |
| --- | --- | ---: | ---: | ---: | ---: |
| Stuben | Glide | 2.400 / 1.200× | 2.815 / 1.407× | 3.935 / 1.968× | 4.261 / 2.131× |
| Stuben | 35° carve | 2.256 / 1.668× | 2.677 / 1.978× | 3.978 / 2.941× | 4.306 / 3.182× |
| Stuben | 55° carve | 2.115 / 3.057× | 2.426 / 3.506× | 3.823 / 5.541× | 4.129 / 5.984× |
| Stuben | Hockey stop | 2.191 / 1.558× | 2.546 / 1.810× | 3.882 / 2.760× | 4.068 / 2.893× |
| Stuben | Tree band | 2.478 / 1.239× | 2.752 / 1.376× | 4.058 / 2.029× | 4.083 / 2.042× |
| Fresh | Glide | 6.398 / 3.199× | 4.395 / 2.198× | 7.510 / 3.755× | 5.209 / 2.605× |
| Fresh | 35° carve | 7.767 / 5.741× | 5.680 / 4.198× | 9.121 / 6.741× | 6.105 / 4.512× |
| Fresh | 55° carve | 8.282 / 11.910× | 7.250 / 10.427× | 9.378 / 13.487× | 9.070 / 13.044× |
| Fresh | Hockey stop | 7.496 / 5.329× | 5.624 / 3.998× | 7.200 / 5.119× | 5.915 / 4.205× |
| Fresh | Tree band | 6.446 / 3.223× | 4.455 / 2.227× | 6.406 / 3.203× | 4.861 / 2.431× |

- Release build, two skis, flat surface, 15 m/s launch, running whole steps to at least 4 s. The five cases are glide, 35° and 55° edge requests, full rotary with 35° requested after 0.45 s, and glide through the streamed tree band. Fresh means `new_snow_10`. These use the existing flat fixture's plan cells. The next table isolates the effect of the survey cell sizes.
- All measurements ran serially. No concurrent build, test, profiling or other benchmark was scheduled. The thread order alternated by case. Each process waited for a two-second host CPU sample of at most 2%. A measurement was rejected if average host CPU outside the process exceeded 2.5%, computed from system CPU ticks less the process's CPU ticks as a fraction of total CPU capacity. Of 65 launches, 23 were rejected and rerun. The 40 accepted cases and two additional cell batches had 0.81–2.28% background CPU. The sandbox exposed aggregate CPU use only, so I could not rule out every unrelated process. There is one accepted sample per cell. Small differences in timing need repeat measurements.
- All 20 matched 8/16 pairs agreed on the digest, step counts, solver work and reported endpoint values. The digest includes time, step size, all body positions, rotations and velocities, targets, loads and sinkage. It does not hash private solver storage. The eight available pre-merge 8-thread strict cases also matched all comparable non-timing fields. The old executable had no endpoint digest.
- The one play-mode split was the fresh stop, at both thread counts. Per thread count this is one extra substep in 31,136 whole steps, versus 3,739 extra in 31,153 on default. No travel step in this table exceeded depth 5.

## Cottonwood grid cost

The start region at (−196, −3482) m with a 60 m query has a 17.801988° bound. Its class cells in Stuben, fresh, crust order are 0.476059, 1.904238 and 0.476059 mm. The persistent world caps the package slope at 45°, giving 0.353553, 1.414214 and 0.353553 mm. Each run uses one real grid size on the otherwise identical flat fixture. These isolate resolution costs without adding survey terrain or streaming.

| Snow | Request | Threads | Start ms / ratio | Package ms / ratio | Extra wall time |
| --- | --- | ---: | ---: | ---: | ---: |
| Stuben | Glide | 8 | 2.387 / 1.194× | 4.044 / 2.022× | +69.4% |
| Stuben | Glide | 16 | 3.038 / 1.519× | 4.501 / 2.250× | +48.1% |
| Stuben | 35° carve | 8 | 2.092 / 1.546× | 3.337 / 2.466× | +59.5% |
| Stuben | 35° carve | 16 | 2.510 / 1.855× | 3.899 / 2.882× | +55.3% |
| Fresh | Glide | 8 | 5.995 / 2.998× | 9.240 / 4.620× | +54.1% |
| Fresh | Glide | 16 | 4.379 / 2.190× | 6.570 / 3.285× | +50.0% |
| Fresh | 35° carve | 8 | 7.063 / 5.221× | 9.792 / 7.238× | +38.6% |
| Fresh | 35° carve | 16 | 5.664 / 4.187× | 7.331 / 5.419× | +29.4% |

All eight 8/16 grid pairs agreed on digest and work. In this separate set the start-grid Stuben 35° case split a step once. The package-grid cases had zero splits.

## Solver work

For each row the counts agree at 8 and 16 threads. Extra counts the additional accepted substeps beyond the whole-step count. Deep counts travel steps that exceeded depth 5. Settle deep is separate. The first slider's drag term counts Newton assemblies and line-search evaluations, including failed attempts. The normal full Newton solver has chord mode off.

| Snow | Request | Preset | Steps | Extra | Deep | Max depth | Settle deep | Iterations / step | Trials / iteration | End digest |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Stuben | Glide | game | 2000 | 0 | 0 | 0 | 0 | 3.279 | 1.167 | `974593668821e22f` |
| Stuben | Glide | default | 2000 | 239 | 0 | 5 | 1 | 7.571 | 2.526 | `9522ce2573cd8be2` |
| Stuben | 35° carve | game | 2957 | 0 | 0 | 0 | 0 | 4.804 | 1.138 | `59716ded899ff7bf` |
| Stuben | 35° carve | default | 2957 | 505 | 0 | 5 | 1 | 9.796 | 1.954 | `c221f0d009c6c86e` |
| Stuben | 55° carve | game | 5781 | 0 | 0 | 0 | 0 | 5.046 | 1.152 | `f7b21c4fa0a43939` |
| Stuben | 55° carve | default | 5798 | 1280 | 0 | 4 | 1 | 10.813 | 1.935 | `9a1f2f22370151ef` |
| Stuben | Hockey stop | game | 2844 | 0 | 0 | 0 | 0 | 4.307 | 1.126 | `6514d0d578808d72` |
| Stuben | Hockey stop | default | 2844 | 321 | 0 | 4 | 1 | 7.946 | 2.025 | `f989f8433ff77444` |
| Stuben | Tree band | game | 2000 | 0 | 0 | 0 | 0 | 3.279 | 1.167 | `974593668821e22f` |
| Stuben | Tree band | default | 2000 | 239 | 0 | 5 | 1 | 7.571 | 2.526 | `9522ce2573cd8be2` |
| Fresh | Glide | game | 2000 | 0 | 0 | 0 | 0 | 4.154 | 1.179 | `7b9366cd16e8053b` |
| Fresh | Glide | default | 2000 | 109 | 0 | 3 | 0 | 5.848 | 1.502 | `86017ef0f3660a88` |
| Fresh | 35° carve | game | 2957 | 0 | 0 | 0 | 0 | 4.672 | 1.095 | `62ea9027b73402d0` |
| Fresh | 35° carve | default | 2957 | 177 | 0 | 4 | 0 | 6.477 | 1.424 | `e0291314be2f268c` |
| Fresh | 55° carve | game | 5753 | 0 | 0 | 0 | 0 | 4.676 | 1.120 | `877b4d302db3a2ad` |
| Fresh | 55° carve | default | 5753 | 636 | 0 | 4 | 0 | 7.831 | 1.585 | `8520c7f2fa82e731` |
| Fresh | Hockey stop | game | 2844 | 1 | 0 | 1 | 0 | 4.685 | 1.099 | `960c47eb95ef0bc1` |
| Fresh | Hockey stop | default | 2844 | 124 | 0 | 3 | 0 | 6.131 | 1.320 | `f68f6d346deaa9f5` |
| Fresh | Tree band | game | 2000 | 0 | 0 | 0 | 0 | 4.154 | 1.179 | `7b9366cd16e8053b` |
| Fresh | Tree band | default | 2000 | 109 | 0 | 3 | 0 | 5.848 | 1.502 | `86017ef0f3660a88` |

### Reproduction

Build once with `cargo build --release -p edge-sim --example cost`. Set `EDGE_THREADS` to 8 or 16 and leave `POOLSTAT` unset. Run the built `cost` example with one snow name, one request, the duration and the preset. For example, `cost stuben carve35 4 game`. The other snow name is `new_snow_10`. Other requests are `glide`, `carve55`, `stop` and `band`. Use `default` for the strict comparison. With `EDGE_WORLD_PACKAGE` set, `cost cells game` runs the resolution check. The executable reports measured loop time independently of the launcher.

## Matched-step diagnostic after the merge

This compares play at 1e-8 to the strict 1e-12 default, a different comparison from the core team's 1e-7 and 1e-9 sensitivity check. The approved play preset stays in effect. In `tests::tolerance` the strict run recorded its entire sequence of accepted leaf sizes. Both forced runs used identical strict settlement, the same input tape and the same subdivisions with automatic splitting disabled. Every scheduled solve converged. Replaying strict reproduced both trajectory digests, including their values before the merge.

| 8 threads, Stuben | 35° end speed (m/s) | Radius (m) | Carve iterations / whole step | Stop distance (m) | Stop time (s) | Stop iterations / whole step |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Strict, recording | 1.166897 | 25.08619 | 9.796 | 72.11700 | 15.012 | 8.133 |
| Strict, forced | 1.166897 | 25.08619 | 6.737 | 72.11700 | 15.012 | 6.640 |
| Game, forced | 1.139556 | 24.15863 | 5.641 | 72.23025 | 14.980 | 5.742 |

Stop metrics end at the first crossing of the mean-velocity threshold. Over the full 17.012 s stop tape the iteration averages were 8.107, 6.703 and 5.825, respectively. The carve used 2,957 whole steps with 505 extra substeps. The full stop tape used 12,603 with 1,211 extra. Forced runs do not spend iterations discovering failed parent steps.

The matched carve ended 2.34% slower with a 3.70% smaller three-point path radius on game. This exceeds the old 0.1% carve criterion. Stop distance increased by 0.157%, inside the old 1% criterion. The test checks convergence and strict replay, and reports the historical criteria separately. The plate centres were already 2.652 m apart at carve end on game and 2.783 m apart on strict. At the game stop threshold they were 12.127 m apart. This fixture needs a physically meaningful stance constraint before interpreting the measurements as skier-level accuracy.

### Validation on 407d4b9

- The release library and timing example built. Formatting for edge-sim and workspace Clippy across all targets passed.
- The eight selected simulation tests covering preset selection, ABI handling and the mount passed. The additional matched-step test passed with the numerical differences above.
- The edge-world release suite passed 26 tests with one ignored. The real package was opened for both grid batches.
- The longer 6c runs below predate the merge. The timing refresh did not rerun the entire simulation suite.

## Brief 6c dynamics before the speed merge

These are the original non-timing checks on 69eab36 with core 1866b57. The tables above use the new core. None of the wall times from the interrupted benchmark campaign enter this report. The 1e-6 proposal was superseded by the physics team's game preset.

### Swing, lean and turning

- In the isolated airborne test the normal player drive gates off without load. The fixture therefore applied the full internal rotor couple in both directions for 3 s. From level, peak twist was 45.83556°, peak swing 0° and maximum angular momentum drift norm 1.67e-15 N·m·s. With both bodies banked 30°, peak twist was 39.70455°, peak swing 0.254551° and maximum drift norm 4.44e-13 N·m·s. Worst component magnitudes were 4.39e-13, 6.05e-14 and 3.76e-14 N·m·s. Undriven release from ±30° twist reduced energy monotonically from 6.853891945 J to 3.97e-9 J.
- The 55° Stuben hold completed 8.00017 s. Peak slider angular speed was 4.32421 rad/s, swing 1.12253°, lean 53.74631°, twist 24.54394° and edge 59.93148°. It took 11,798 whole steps and 3,761 extra substeps, depth at most 4. At 3 s the two plate speeds were already 0.0165 and 0.711 m/s. Their centres separated by up to 2.610 m. Completing the clock does not establish a sustained carve.
- The 20 s continuous 16° and 0.055 rotary input on 8° fell at 2.61317 s with edges +78.22° and +74.97°. The original replay with a 16 s opening glide fell at 18.36375 s with edges −78.26° and +26.59°. They reproduced through the terminal rejection, but failed the requested duration. Counts were respectively 1,621 and 9,449 whole steps, 215 and 434 extra substeps, maximum depth 5. A separate 2° and 0.005 control completed 20 s and replayed exactly, with 10,000 whole steps, 280 extra and maximum depth 4.
- The 60° hold passed. The linked reversal fell at 1.55175 s. Releases from ±15° converged but missed the old 1° recovery criterion at step 101.

### Distance and origin control

Both 1 km trials reconstructed all 56 body positions exactly at each of three shifts. The control perturbed each settled body's x coordinate by one ULP before resetting history. End speed stayed within 0.1% in both. The ratio limit is 10.

| Skis | Peak shifted vs baseline (mm) | Peak perturbed vs baseline (mm) | Ratio | End speeds shifted / baseline / perturbed (m/s) | Result |
| --- | ---: | ---: | ---: | --- | --- |
| Carver | 5.46604 | 0.341495 | 16.01 | 24.767582 / 24.767692 / 24.767684 | Ratio failed |
| GS | 3.00709 | 0.717197 | 4.19 | 25.172031 / 25.172092 / 25.172092 | Passed |

On GS at 12° the 3 km run took 121.892 simulated seconds with 11 shifts and no Newton failure. The active tile count grew from 288 to 498–504 at the 250 m checks and ended at its peak of 504. Four of 60,946 whole steps went beyond depth 5 (0.0066%, maximum 6), with 7,512 extra substeps. No other on-snow case described in this section went beyond depth 5 during travel. A strict carver launch also had one deep step during settlement.

### Stop interpretation

In the extended strict reference, the magnitude of mean plate velocity first fell below 0.5 m/s at 72.117 m and 15.012 s. Individual speeds were 0.00001 and 0.98922 m/s, and the gap was 12.263 m. Both speeds first dropped below 0.5 m/s at 72.737 m and 15.91867 s. The maximum gap was 16.220 m. The 4 s cost fixture measures the opening of the manoeuvre only.

**Physics requests.** Please specify how the two mounts should share stance or body constraints and what should count as a paired stop. Review the release and reversal failures and the carver's one-ULP ratio. There is no game-side restraint, reset, correction force or relaxed test threshold here. Unreal integration remains on hold.
