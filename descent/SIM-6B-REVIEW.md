# Edge simulation review, Brief 6b

Draft for physics review, 2026-12-17. Runtime commit [4995f02](https://github.com/rosenskis-png/Edge/commit/4995f020da21bc33a388036bd6e35ec0b98750c6), based on bce9054 and main 75f08f5 via merge e9990e0. The protected paths match 75f08f5. Unreal remains disconnected.

## What changed

The plate and slider exchange a 50 N·m/rad spring and 15 N·m·s/rad damper about the local normal. Departure 15 uses the projected heading and its derivative. The stop dissipates power at either sign. Roll saturation, the suspension stops, angular penetration and damping now join with continuous first derivatives. Values follow the physics brief dated 2026-12-17. The remaining clamps in the control requests operate on inputs held fixed during Newton.

The clock adds 4,000 and 6,000 Hz. If a forward axis lies within 25° of vertical relative to the local surface or no level satisfies both step bounds, the runtime latches `EDGE_SIM_FALLEN` (8), leaves the last whole state and clock in place, and requires a reset to resume. The C call delivers the flag with status OK. A solve failure still returns a separate error. Tests exercise both ways to fall, including repeat calls after the fall.

Two additional changes used the user's discretion to implement clear fixes.

- The maximum depth for the existing core step subdivision went from five to eight. Only failed solves split. No step is skipped, no level increased, and neither Newton tolerance changed. This can cost considerably more time on a difficult step. The original depth still failed both default releases after the mount changes alone.
- Keep the complete 60/120 m stream roster. During the solve, test track strips against the box containing every body and its one-step linear prediction, padded by 2 m on all sides. Pass all overlapping tracks to the core, then restore the roster in the new local frame, including on error. Tracks have zero geometric height and finite support for pressure history. Other relief takes the full path. The margin is conservative for the tested runs. It is not a formal swept-volume bound for arbitrary impact accelerations. A 225-step track crossing compared every digest with evaluation of the full list, including a window with no near track, then checked restoration across an origin shift.

## Mechanics

| Check | Observation |
|---|---|
| Airborne, 3 s, each sign | Peak relative yaw 45.835559864° for both signs. Maximum absolute angular momentum change about the normal 1.88738e-15 N·m·s for either sign. This isolates the actual plate and slider inertias in zero gravity. Full ±40 N·m is applied directly to the internal rotor because the normal Player controller gates its output to zero in air. This fixture does not reach the stop. |
| Stop dissipation | All 180 checks across both signs, multiple rates and depths gave damping power ≤ 0 W. At 95° outward at 2 rad/s the damping contribution is −2284.63 W. The heading derivative also passed a centred rotation check. |
| AD Jacobian | 48 comparisons beside and on both edges of each smoothing band. Max scaled error in roll 1.56e-8, axial stops 7.76e-8, yaw penetration 1.11e-8, damping gate 2.05e-9. Internal force and moment balance and zero external airborne torque passed. |
| Flat Stuben, 15 m/s, 3 s | With full negative rotary the peak was 45.74552° and end speed 12.29949 m/s. Positive gave 45.73942° and 12.30018 m/s. Peak edge stayed below 0.022°. |
| Requested 55° for 6 s | **Fell at 5.072167 s.** Peak relative yaw 93.26974°, peak edge 78.22183°. Edges at rejection were 71.24785° and 78.22183°. The 4 s benchmark therefore completes but does not establish that the hold is stable. |
| Legal steps | At 60° held for 2 s, first ski peak 59.1587° in 3,580 steps. With reversal at 0.75 s, peak 59.0690° in 2,828 steps. Maximum h / actual two-ski limit 1.000000 in each run. |
| Tree streaming | 2,500 identical state digests against the full 684-tree list over 5 s. Streamed membership went from 240 to 362. This corridor checks changing membership, with room to ski through without a collision. |

The hidden slider is free to tumble. Just before the 55° fall, at 5.0673 s, the sliders spun at 162.12 and 161.06 rad/s while plate spins were 3.92 and 5.69 rad/s. Their forward axes had signed normal components −0.957 and +0.954. This makes projected heading sensitive. The guide supplies a moment through the separation of the two centres. The evidence does not isolate the contribution of each term. A discarded experiment applied the follower's damping coefficient to transverse relative spin. It ran for 6 s but one ski nearly stopped and the pair separated by about 15 m. It also failed the continuous mixed run. There is no such torque in the submitted code.

## Release and tolerances

Each release starts at 8 m/s and is measured after 101 whole steps. Entries are the two final angles in degrees.

| Initial | Core default | 1e-3 |
|---|---:|---:|
| −15° | −0.009716, −0.011247 | −0.010351, −0.012387 |
| +15° | +0.011002, +0.008832 | +0.012221, +0.010190 |

The tolerance test starts at 15 m/s on flat Stuben. It measures the magnitude of mean plate velocity after 4.000667 s and the circle through the mass centre at the first steps reaching 1, 2 and 3 seconds. For the stop, hold positive rotary at full request, start flat and request 35° after 0.45 s. Integrate the mass-centre path to the first mean plate speed below 0.5 m/s. Both residual and velocity tolerances change together. Extra halves are the additional successful substeps in the timed interval, excluding settlement.

| Tolerance | 35° speed (m/s) | Δ | Radius (m) | Δ | Stop (m) | Δ | Time (s) | Extra halves, carve / stop |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Default | 9.976968 | 0.0000% | 23.081943 | 0.0000% | 37.010323 | 0.0000% | 7.153333 | 509 / 610 |
| 1e-3 | 10.008934 | 0.3204% | 23.212727 | 0.5666% | 36.973848 | -0.0986% | 7.148000 | 0 / 0 |
| 1e-4 | 10.013341 | 0.3646% | 23.229603 | 0.6397% | 36.957766 | -0.1420% | 7.146667 | 0 / 0 |
| 1e-6 | 10.011083 | 0.3419% | 23.219924 | 0.5978% | 36.952009 | -0.1576% | 7.141333 | 0 / 0 |

**None of the three candidates qualifies.** All pass the 1% stopping-distance gate. Each misses both 0.1% carve gates. The comparison includes substantially different subdivision histories. The runtime still offers the existing default and explicit play option. No new tolerance was adopted.

## Survey, replay and streaming

The survey C17 executable linked the release sim library, loaded the world through its exported world functions and closed the world handle before starting. On the real package at (−196, −3482) facing south at 8 m/s, the first 10 s took 5,000 whole steps. The final plate position was (−198.2228, −3552.4688) m with flags 0, h = 0.002 s, 26 nodes per ski and 444 changed track tiles. The test checked the short buffer, drained the tile queue, reset, took another 10 s and reproduced both ski structures byte for byte. The owner-thread, null, invalid state, ABI and stale-handle checks passed.

The uncropped survey and windowed survey agreed at the three printed 250 ms checkpoints through 750 ms to the displayed 0.1 mm precision. Accumulated wall lag there was roughly 415 and 70 seconds respectively. The original run was stopped after that comparison. Over the new 10 s run, lag reached 206 s. These are diagnostic times with concurrent jobs. They are not frame-time estimates.

| Replay fixture | Outcome |
|---|---|
| Original 12°, 25 m/s, 16 s coast then sinusoidal mixed input | **Fell at 17.649167 s.** Edges −37.99270° and −78.21649°. At one and eight threads all 8,964 committed steps, the frozen last state and the terminal rejection agreed with the cold replay. Both runs ended at `141e6b639f14a2c5` with trace `bb4f7304cc119db2`. |
| Continuous 8°, 15 m/s, 16° edge amplitude, 0.055 rotary | **Fell at 2.301250 s**, earlier than the 9.214667 s of Brief 6. The cold replay matched through the rejected command. 1,252 committed steps, end `112c14f359161adb`, trace `d874d50cab91cdc1`. The first ski at 2.30092 s had 9.28° requested, 78.07° measured, slip −62.60° and zero contact fraction. |
| Additional continuous 8°, 15 m/s, 2° edge amplitude, 0.005 rotary | Completed 20 s with no opening glide. One and eight threads and both cold replays matched at all 10,000 steps. End `6af8638dabbdd925`, trace `4d7eaa52835e9f87`. |

Each fixture uses sinusoidal stance amplitude 0.15. Replays check the exact step bit pattern and a digest each step covering the clock, positions, quaternions, velocities, targets, loads and maximum sinkages. This does not compare every private solver allocation. A terminal fall is also replayed and checked for a frozen state. The original duration assertions remain active and fail if the skier falls early.

## Recentring and distance

Each run has three independent instances, with shifts, without shifts, and without shifts after moving each settled world-space body x to its next representable value and resetting history. The start anchor is zero, where a one-ulp increment of just the anchor would disappear. The shift is bracketed before and after within the same committed step. All 56 positions reconstructed exactly at the three shifts in each fixture. Each shift is compared against its own pre-shift positions, with the first also checked against the unshifted world. The legal clocks can diverge. For comparison only, interpolate positions and speed of the other arms to the baseline's committed timestamps. No interpolated state enters the solver.

| 12°, 25 m/s | Max shifted gap | Max one-ulp gap | Shifted speed | Baseline speed | Perturbed speed |
|---|---:|---:|---:|---:|---:|
| Carver to 829.595 m, incomplete | 1.45847 m | 1.58008 m | 24.76337 | 24.83475 | 24.76731 |
| GS to 1 km | 4.56583 mm | 4.67308 mm | 25.172028 | 25.172091 | 25.172095 |

Speeds are mass-weighted m/s. The original carver baseline itself fell at 34.173417 s, with edges −66.77869° and −78.55735°. No 1 km result is available on that fixture. GS passed the requested ratio and speed gates. Its max gap ratio was 0.977 and the speed difference was about 0.00025%. Shifts occurred at 256.031, 512.057 and 768.071 m.

The continuous 12° GS test at default tolerance, starting at 25 m/s, **fell at 1,836.862 m** after 74.65083 s, 44.706 m beyond shift seven at 1,792.156 m. Rejected edges were 79.35898° and 42.80259°. There was no terminal Newton failure. The target was 3 km and the missing distance was not filled by restarting. The late spike in active tiles coincided with the loss of control. No eviction was added.

| x (m) | Active tiles | Peak tiles | Disturbed columns |
|---|---:|---:|---:|
| 0.0 | 295 | 295 | 880557 |
| 250.0 | 498 | 504 | 1609361 |
| 500.0 | 504 | 504 | 1624217 |
| 750.0 | 498 | 504 | 1614229 |
| 1000.0 | 498 | 504 | 1611598 |
| 1250.0 | 504 | 504 | 1626124 |
| 1500.0 | 498 | 504 | 1620742 |
| 1750.0 | 498 | 504 | 1621355 |
| 1836.86 | 1059 | 1059 | unrecorded |

## Plan cells

The package owns a single lazily initialized slope scan. Simulation creation primes it. The existing covered-patch search is applied to an enclosing disk, capped at 60°. Starts and resets reuse the result. A 60 m start-region query remains available for comparison. Cells below are the core's actual aligned grids.

| Bound | Degrees | Stuben mm | new_snow_10 mm | hard_piste mm |
|---|---:|---:|---:|---:|
| Start | 17.801988 | 0.476059 | 1.904238 | 0.476059 |
| Whole package | 55.973814 | 0.279786 | 1.119143 | 0.279786 |

These paired 4 s default-tolerance measurements use the same flat fixture at each of the two real class resolutions. They isolate the cell choice from the varying snow and geometry in the survey. Runs shared the host with validation. RTF is wall seconds divided by simulated seconds.

| 8 threads | Start ms/step | Package ms/step | Change | Start RTF | Package RTF |
|---|---:|---:|---:|---:|---:|
| Stuben glide | 9.374 | 20.597 | 119.7200% | 4.687 | 10.299 |
| Stuben 35° | 4.632 | 8.536 | 84.2914% | 3.424 | 6.309 |
| Fresh glide | 9.507 | 20.876 | 119.5875% | 4.753 | 10.438 |
| Fresh 35° | 10.513 | 19.400 | 84.5374% | 7.770 | 14.339 |

## Cost on the development PC

The 40 runs use the same flat two-ski fixture and control sequence as the earlier timing table, starting at 15 m/s with the core default tolerances, local flat plan cells and both skis solved. Fresh means `new_snow_10`. Trees means the streamed trunk corridor. Stop measures the first four seconds of the hockey-stop request. The stop distances and times above use a separate run to the speed threshold. The package-cell measurements above are separate too.

Each entry gives **wall ms per committed whole step / wall seconds per simulated second**. Lower is faster. Timing excludes initial settlement. Bold indicates the fastest sample in that row. All 40 cases completed. The best RTF was 2.362×. Eight threads led on Stuben. Sixteen led on fresh snow except at 55°, where eight led. No case met real time.

**Timing limitation.** The one-thread sweep overlapped separate validation jobs for most of its duration. Those entries overstate isolated cost and should not be used to infer scaling. The 4, 8 and 16 thread sweeps and both profiles ran after those jobs finished. The PC disconnected during an extra isolated one-thread sweep. One confirmed comparison was Stuben trees at 13.025 ms/step and 6.512× in isolation versus 23.424 ms/step and 11.712× in the first pass. The table preserves the complete first pass. Each entry is a single measurement.

| Case | 1 thread | 4 threads | 8 threads | 16 threads | Trials / iteration |
|---|---:|---:|---:|---:|---:|
| Stuben Glide | 23.648 / 11.824× | 5.808 / 2.904× | **4.967 / 2.483×** | 5.624 / 2.812× | 2.579 |
| Stuben 35° | 21.236 / 15.696× | 5.328 / 3.938× | **3.195 / 2.362×** | 3.480 / 2.572× | 1.994 |
| Stuben 55° | 17.914 / 25.762× | 4.593 / 6.606× | **2.700 / 3.883×** | 2.896 / 4.164× | 1.763 |
| Stuben Stop | 22.837 / 16.237× | 5.456 / 3.879× | **3.690 / 2.623×** | 4.045 / 2.876× | 1.884 |
| Stuben Trees | 23.424 / 11.712× | 5.871 / 2.935× | **5.075 / 2.538×** | 5.728 / 2.864× | 2.579 |
| Fresh Glide | 57.461 / 28.730× | 13.616 / 6.808× | 7.758 / 3.879× | **6.441 / 3.221×** | 1.503 |
| Fresh 35° | 61.970 / 45.803× | 15.474 / 11.437× | 8.669 / 6.407× | **7.355 / 5.437×** | 1.433 |
| Fresh 55° | 64.868 / 93.288× | 16.566 / 23.825× | **9.695 / 13.943×** | 11.281 / 16.224× | 1.492 |
| Fresh Stop | 49.228 / 35.001× | 14.596 / 10.378× | 8.403 / 5.974× | **7.564 / 5.378×** | 1.408 |
| Fresh Trees | 41.958 / 20.979× | 13.668 / 6.834× | 7.824 / 3.912× | **6.512 / 3.256×** | 1.503 |

Iteration and line-trial counts include discarded attempts and accepted subdivisions. A benchmark-only observer counts calls on the first slider drag term in the full Newton path. One dual evaluation corresponds to a Jacobian iteration. One scalar evaluation corresponds to a line-search trial. Chord mode, Newton tracing and diagnostic probes are off. The denominator includes iterations exiting on the initial residual. The counts, simulated duration, step count and reported peak yaw agree for each case across all four worker counts. A small ms/step can still accompany a large wall/sim ratio when the edge requires many short steps.

| Case | Sim s | Steps | Extra substeps | Iterations | Trials | Peak yaw ° |
|---|---:|---:|---:|---:|---:|---:|
| Stuben Glide | 4.000000 | 2000 | 259 | 15321 | 39516 | 0.0117 |
| Stuben 35° | 4.000667 | 2957 | 509 | 28180 | 56180 | 50.2923 |
| Stuben 55° | 4.000333 | 5753 | 650 | 46406 | 81815 | 92.5419 |
| Stuben Stop | 4.000000 | 2844 | 270 | 21326 | 40177 | 44.2850 |
| Stuben Trees | 4.000000 | 2000 | 259 | 15321 | 39516 | 0.0117 |
| Fresh Glide | 4.000000 | 2000 | 94 | 11490 | 17264 | 2.1480 |
| Fresh 35° | 4.000667 | 2957 | 180 | 19597 | 28079 | 49.7566 |
| Fresh 55° | 4.000333 | 5753 | 500 | 40427 | 60301 | 93.3065 |
| Fresh Stop | 4.000000 | 2844 | 66 | 16888 | 23771 | 50.6017 |
| Fresh Trees | 4.000000 | 2000 | 94 | 11490 | 17264 | 2.1480 |

### Fresh snow profiles

Both profiles use `POOLSTAT=1`, one thread and the four-second window above. Stop took 127.850 s wall for 4.0000 s simulated, or 31.962×. The 35° carve took 140.066 s for 4.000667 s, or 35.011×. Pool and parallel task times were zero. Phase counters can nest. The residual and Jacobian, line search and commit dominate. Line search took 30.0% and 25.7% of wall time respectively. Commit took 32.6% and 35.4%. Reducing line-search trials alone cannot bring either case to real time.

| ms/step | Fresh stop | Fresh 35° |
|---|---:|---:|
| Wall | 44.954199 | 47.367649 |
| predict | 0.004788 | 0.005190 |
| begin | 1.497687 | 1.098137 |
| residual+jacobian | 14.479453 | 16.459860 |
| factor | 0.081540 | 0.089079 |
| line search | 13.465810 | 12.168429 |
| commit | 14.663613 | 16.745596 |
| imprint | 0.435844 | 0.473861 |
| raise | 0.396380 | 0.441906 |
| forget | 0.008367 | 0.006851 |
| settle | 0.007079 | 0.000897 |

| Events per whole step | Fresh stop | Fresh 35° |
|---|---:|---:|
| record passes | 33.5 | 34.6 |
| frozen passes | 109.0 | 103.1 |
| plain passes | 0.0 | 0.0 |
| recorded columns | 50264.3 | 57245.3 |
| frozen columns | 61424.9 | 57407.8 |
| raster rows | 57209.8 | 57806.9 |
| raster visits | 24277.6 | 26180.8 |
| sweep visits | 3203.2 | 612.7 |
| sweep candidates | 3082.1 | 559.5 |

## Newton traces

At the two original failure points, compare the last ten rows appended to `World::newton_trace` as of the attempted whole step. Offset 0 is the last row. Rows include retries and may span subdivisions. The pre-change recording used bce9054 after the 75f08f5 merge with only the test instrumentation. The final recording includes the mount and retry changes. The before failures each exhausted 40 iterations on the last attempt. Smoothing and the follower got past those exact checkpoints even at the old depth, but then failed at 0.004 s on negative release and 0.044 s on positive settlement. At depth eight both finish. Probe columns are the core's normalized directional probes of squared residual at the indicated correction fractions. The probes are disabled during timing.

### −15° after launch, step starting at 0.002 s

| Offset | Initial residual | α | Final residual | Max correction | Probe 1e-4 | Probe 1e-8 |
|---|---:|---:|---:|---:|---:|---:|
| Before -9 | 1.569124e-10 | 1 | 1.123461e-10 | 9.755746e-9 | 0.3341039 | 0.0009421407 |
| Before -8 | 1.123461e-10 | 1 | 1.012698e-10 | 6.980773e-9 | 6.40866 | 0.005205556 |
| Before -7 | 1.012698e-10 | 0.0004882813 | 2.13784e-10 | 4.998804e-9 | 0.0499353 | -0.005407541 |
| Before -6 | 2.13784e-10 | 1 | 1.530701e-10 | 1.329e-8 | 0.2436226 | -0.003445158 |
| Before -5 | 1.530701e-10 | 0.5 | 1.889585e-10 | 9.511204e-9 | 0.1866876 | 0.0002014484 |
| Before -4 | 1.889585e-10 | 1 | 1.352879e-10 | 1.174817e-8 | 0.2805724 | 0.001837335 |
| Before -3 | 1.352879e-10 | 0.5 | 1.709064e-10 | 8.40642e-9 | 0.1634644 | 0.0002466055 |
| Before -2 | 1.709064e-10 | 1 | 1.223602e-10 | 1.062605e-8 | 0.159031 | -0.0001988353 |
| Before -1 | 1.223602e-10 | 1 | 1.707988e-10 | 7.603344e-9 | 0.2527899 | 0.002981552 |
| Before 0 | 1.707988e-10 | 1 | 1.222935e-10 | 1.061935e-8 | 1.016768 | 0.005393713 |
| After -9 | 1.185191e-7 | 1 | 2.274997e-9 | 5.757874e-8 | -49.63439 | 0.09629717 |
| After -8 | 2.274997e-9 | 1 | 1.928946e-9 | 1.434061e-9 | -16.64714 | -0.003241836 |
| After -7 | 1.928946e-9 | 1 | 5.903165e-10 | 8.546356e-11 | 10.43474 | 0.006529451 |
| After -6 | 5.903165e-10 | 1 | 1.332949e-9 | 5.940741e-11 | -18.32652 | -0.007945744 |
| After -5 | 1.332949e-9 | 0.8577375 | 1.028856e-9 | 4.307734e-11 | 3.544598 | -0.004999428 |
| After -4 | 1.028856e-9 | 0.7313748 | 6.012826e-10 | 3.345499e-11 | 2.004963 | 0.002746486 |
| After -3 | 6.012826e-10 | 1 | 1.004486e-9 | 2.717314e-11 | -9.917803 | 0.0002680682 |
| After -2 | 1.004486e-9 | 0.6960279 | 7.860846e-10 | 2.041929e-11 | 0.0002705212 | -0.03062472 |
| After -1 | 7.860846e-10 | 1 | 8.937819e-10 | 1.701625e-11 | 0.0004513239 | 0.02938709 |
| After 0 | 8.937819e-10 | 0.3628275 | 5.857478e-10 | 1.285702e-11 | -0.0005034084 | -0.0254635 |

### +15° during settlement, step starting at 0.034 s

| Offset | Initial residual | α | Final residual | Max correction | Probe 1e-4 | Probe 1e-8 |
|---|---:|---:|---:|---:|---:|---:|
| Before -9 | 1.206212e-10 | 1 | 9.731649e-11 | 9.84186e-9 | 0.2472863 | 0.04298001 |
| Before -8 | 9.731649e-11 | 1 | 6.167619e-11 | 1.062845e-8 | 0.281323 | 0.07907642 |
| Before -7 | 6.167619e-11 | 0.115928 | 1.181806e-10 | 6.200266e-9 | 0.1950729 | 0.04553602 |
| Before -6 | 1.181806e-10 | 1 | 8.188528e-11 | 9.666366e-9 | 0.2345205 | 0.05646045 |
| Before -5 | 8.188528e-11 | 1 | 5.97773e-11 | 6.453321e-9 | -27.99187 | 0.0461784 |
| Before -4 | 5.97773e-11 | 0.0004882813 | 1.454809e-10 | 4.308341e-9 | 0.1494451 | 0.06750076 |
| Before -3 | 1.454809e-10 | 1 | 9.7062e-11 | 1.191663e-8 | 0.3078217 | 0.7482554 |
| Before -2 | 9.7062e-11 | 0.125 | 1.038332e-10 | 7.956456e-9 | 0.2100729 | 0.04900498 |
| Before -1 | 1.038332e-10 | 1 | 9.461112e-11 | 8.515466e-9 | 0.2283767 | 0.3198214 |
| Before 0 | 9.461112e-11 | 0.0004882813 | 1.028983e-10 | 5.685894e-9 | 0.1330668 | 0.04488173 |
| After -9 | 1.237364e-8 | 1 | 4.55357e-10 | 6.440945e-9 | -2.006595 | 0.153863 |
| After -8 | 4.55357e-10 | 1 | 4.491956e-10 | 4.954483e-11 | 54.80136 | 0.003920993 |
| After -7 | 4.491956e-10 | 1 | 8.32337e-10 | 3.895755e-11 | 0.009367528 | 0.00007106587 |
| After -6 | 8.32337e-10 | 1 | 6.789983e-10 | 2.849604e-11 | 1.965927 | 0.0009348596 |
| After -5 | 6.789983e-10 | 0.8412574 | 6.46279e-10 | 2.073533e-11 | 0.009063867 | -0.001502742 |
| After -4 | 0.004437894 | 1 | 0.00003420034 | 0.03756806 | 0.9998035 | 0.7549599 |
| After -3 | 0.00003420034 | 1 | 7.445076e-8 | 0.0003316612 | 0.9942078 | 2.356031 |
| After -2 | 7.445076e-8 | 1 | 3.747144e-10 | 6.878566e-7 | 0.4939909 | 0.07871256 |
| After -1 | 3.747144e-10 | 1 | 3.648592e-10 | 1.433976e-10 | 2.173575 | -0.008000161 |
| After 0 | 3.648592e-10 | 1 | 3.603492e-10 | 3.175955e-11 | 0.01401019 | -0.01246979 |

## Test status

The individual release test binaries were run by case, with separate processes for different thread counts. Across 19 cases, 14 passed and five duration or distance assertions failed. The failures are `carve55`, `replay`, `replay_stress`, `memory_3km` and `floating_origin`. The added `floating_origin_gs` and `replay_gentle` comparisons leave the original checks intact. The C survey passed separately. The edge-world release suite had 26 passes and one ignored real-package test. Workspace Clippy across all targets and formatting checks for both packages were clean. The physics files, core settings and golden baselines match the merged main tree.

### Reproduction

Use separate processes for each worker count. Set `EDGE_WORLD_PACKAGE` to the Cottonwood World directory for the survey and cell comparison. Keep `EDGE_RELEASE_TRACE` and `POOLSTAT` unset during timing unless a diagnostic run is requested. The release trace opt-in is intended only for the specified unit test.

```powershell
cargo test --release -p edge-world
cargo clippy --workspace --all-targets
cargo test --release -p edge-sim -- --nocapture --test-threads=1
$env:EDGE_RELEASE_TRACE='1'
cargo test --release -p edge-sim --lib tests::ported_mount -- --exact --nocapture
Remove-Item Env:EDGE_RELEASE_TRACE
cargo build --release -p edge-sim --example cost
$env:EDGE_THREADS='8'
.\target\release\examples\cost.exe cells
```

The C test in `sim/tests/smoke.c` accepts the package path and optionally duration in seconds. Its default is 10 s. Compile as C17 against the release import library, with the sim DLL next to the executable. The [original setup](SIM-REVIEW.md) describes the load order.

To reproduce the timing matrix and profiles from PowerShell, run the following after the release build above. Leave other CPU-intensive jobs idle.

```powershell
foreach ($threads in 1,4,8,16) {
    $env:EDGE_THREADS = "$threads"
    foreach ($pack in 'stuben','new_snow_10') {
        foreach ($case in 'glide','carve35','carve55','stop','band') {
            .\target\release\examples\cost.exe $pack $case 4
        }
    }
}
$env:EDGE_THREADS='1'
$env:POOLSTAT='1'
.\target\release\examples\cost.exe new_snow_10 stop 4
.\target\release\examples\cost.exe new_snow_10 carve35 4
Remove-Item Env:POOLSTAT
```
