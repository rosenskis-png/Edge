<!-- Brief 6 physics review draft. Mount from descent/src/single.rs 7071c29, survey ABI 15d993d, core and bench fixtures from cf01b4e. -->
# Paired runtime review

**Hold the Unreal hookup.** The package opens, the two-ski simulation advances, changing column memory reaches a C caller and the replay checks pass. The yaw limit, braking, strict-tolerance launches and recentring still need decisions. See [Requests](REQUESTS.md) and the [full C header](../sim/include/edge_sim.h).

## How to reproduce

Run from the repository root on `codex/world-sim` with the release profile. All timing and stress tests use core column defaults, the pack's plan cell, the six approved step sizes and core retry depth 5 from the sledge. The main measurements use the default Newton settings. The explicit play comparisons set both Newton tolerances to 1e-3. Chord iteration stays at the core default in both.

```powershell
cargo clippy --workspace --all-targets
cargo build --release -p edge-sim
$env:EDGE_THREADS = '4'
cargo test --release -p edge-sim -- --nocapture --test-threads=1
foreach ($n in 1,8) {
    $env:EDGE_THREADS = "$n"
    cargo test --release -p edge-sim -- --exact tests::replay --nocapture
}
cargo build --release -p edge-sim --example cost
foreach ($snow in 'stuben','new_snow_10') {
    foreach ($case in 'glide','carve35','carve55','stop','band') {
        foreach ($n in 8,4,16,1) {
            $env:EDGE_THREADS = "$n"
            & target/release/examples/cost.exe $snow $case 4
        }
    }
}
```

These are acceptance tests. They intentionally fail on rule violations and unresolved solver errors. The measurements below use the same release harness, with individual cases isolated by test name and thread count. Long additional scenarios can be run with `cargo test --release -p edge-sim -- --ignored --exact tests::memory_gs --nocapture`, substituting `memory_gs_play`, `memory_12_deg`, `memory_gs_15`, `memory_symmetric`, `memory_gs_reference` or `replay_stress` for the last name. The initial across-slope geometry in `across` comes from the free braking fixture in `bench/examples/perfsuite.rs`. It has no yaw restraint.

## What runs

* The historical Direct / Player pair uses the CA carver by default and GS on request. The binding, inertia, measured skis, goal bias, suspension, slider drag, feedback and roll and pitch controls come from the listed revisions. The external couples, yaw rotor, suspension and drag are marked departures 1–5. No Servo or game grid overrides. β and rate are read at the last sample at or before the requested time. Startup uses the oldest available sample until the delay fills.
* The stop uses signed projected azimuth of the slider relative to the plate and its instantaneous derivative about the frozen local normal. The AD Jacobian goes through the same term. The power diagnostic checks the two signs at ±95° and outward speed 2 rad/s. It measures +139.626 W at negative yaw and −139.626 W at positive yaw from the specified damping term. The internal torques sum to zero. No sign correction has been imposed.
* Each ski samples its class at the binding centre. For each candidate step the target is the slew-limited one for that candidate. Both current edge and the larger absolute angle plus 5° must permit the step. A longer step needs 50 ms of continuous eligibility. A smaller step takes effect immediately. An empty set returns a solver error.
* A start builds a single world, sets normal gravity for 300 settling steps, switches to vertical gravity and launches along the tangent. It resets body histories, column-contact histories and the feedback buffer. An explicit reset starts a fresh replay. The Snow, class grids and 60 m starting-region plan slope stay fixed for the duration of each run. The core recentres in whole coarsest-grid tiles once a mass-centre component exceeds 256 m. The ABI always returns absolute ENU metres.
* The package index is queried between steps. Objects and tracks enter at 60 m and stay through 120 m using reach overlap. The entire membership is held fixed during any reported obstacle load. `ObstacleContact` maintains **no persistent per-obstacle contact state**. It refreshes candidates in prepare and reports in commit. Its per-object force accumulator is local to commit. The sidecar follows the new list order. Ground alone does not block streaming. The corridor test compares membership changes without striking a trunk.
* The owner thread opens the package and creates a simulation. Import both symbol families from **edge_sim.dll**. A separate edge_world.dll would have its own registry. The runtime retains a shared reference after the caller closes the world handle. Snapshot fields include both plates, sliders, all nodes, load split by station halves, edge and slip, stable IDs, normal load and penetration by reporting term, cumulative counters and wall debt. Contacts use the dominant object per term. Only the last successful subsolve's iterations are available per scheduled step. Retries count extra accepted subsolves. A terminal error returns the last whole snapshot with STALLED and requires reset. Time never skips a solve.
* Track deltas sample committed plastic sinkage on an absolute 2 cm lattice in 16×16 tiles. The 9×9 window is read at advances and after 25 cm of motion along either horizontal axis. Unread changes stay queued. A short buffer reports the count and consumes nothing. A reader must clear its display cache on reset. There is no display write-back.

## Acceptance evidence

| Test | Observation |
| --- | --- |
| Internal forces, air gating and release | Internal force and moment balance and zero airborne external torque passed. At 8 m/s with edge ±15° the strict run failed at 2 ms after launch on the negative side and at 34 ms of settling on the positive side. Both hit 40 iterations. At 1e-3 the two final angles after 101 steps were −0.019188° and −0.022436° for negative release, +0.021652° and +0.018433° for positive release. |
| Yaw | Full +1 on flat Stuben at 15 m/s reached 123.84326° before Newton failed at 0.514 s. Full −1 completed 3 s but reached 96.03609°. Both exceed 95°. The projected angular momentum check below also fails. |
| Step legality | At 60° request and 15 m/s, 3,580 scheduled steps in 2 s. With a reversal through flat at 0.75 s, 2,827 steps. Peaks 58.9244° and 58.9257° respectively. Maximum scheduled h divided by the actual-edge bound was 1.000000 in both runs. No overrun. |
| Replay | At 1 and 8 threads, 10,000 steps each over 20 s matched their cold replay at every step. Both produced final digest `8a465a738cfc1f20` and trace `c6b32dff22cb06a6`. The 12° descent starts at 25 m/s with 16 s of coasting, then 4 s of sinusoidal edge, rotary and stance together. Each digest covers time, h, all body positions, orientations and velocities, targets, loads and sinkages. The digest excludes private solver storage. The additional continuous mixed-input stress run, with no opening glide on an 8° plane, lost the legal step at 9.214667 s. |
| Streaming | 2500 consecutive step digests matched over 5 s and 63.8960 m. 684 trees in the reference, 240 then 362 in the streamed set. The test checks additions and removals on a clear corridor. |
| Origin | On a 12° plane at 25 m/s initial speed the maximum absolute body-position difference was 8.245811 mm and the maximum velocity difference 0.0713564 m/s. The final centre-of-mass difference was 6.83014 mm. The first 243 m matched exactly. This fails the 1e-10 m and 1e-8 m/s thresholds from the short test in bench/tests/origin.rs. |
| Tolerance | A 35° carve reached 10.3618359 vs 10.3701316 m/s, radius 21.5986492 vs 21.5851289 m and distance 50.2951794 vs 50.3131249 m. Play minus default gives +0.0082957 m/s, −0.0135203 m radius and +0.0179455 m distance. Radius uses mass-centre positions near 1, 2 and 3 s. The braking comparison could not measure a stopping distance. |

At positive and negative rotary the last whole-step vertical angular momentum changes were +0.144646 and −22.404061 N·m·s. Corresponding estimates from the snow report centroids were +1.017635 and −24.590592 N·m·s. Contributions estimated from the external mount couples and slider drag were −0.029776 and +1.320552 N·m·s. These are endpoint sums over reported steps. Exact integration would need the missing friction moment and substep telemetry. The residuals of −0.843214 and +0.865979 N·m·s do not establish an internal torque error.

For the stop, full positive rotary is held with zero edge for 450 ms, then a 35° request. No permitted step remained at 0.52250 s and 0.52400 s. Speeds were still 11.95834 and 11.54199 m/s after 7.71067 and 7.73233 m respectively. **Neither distance is a stop distance.** In the independent 90° slip, 30° edge launch, the strict case failed during settling at 0.04333 s and the play case ran out of allowed steps at 3.6535 s after 32.8363 m, still going 10.2371 m/s. No tolerance is selected here.

The C17 test `sim/tests/smoke.c` links only edge_sim and takes the package directory. On the Cottonwood survey at (−196, −3482), heading south at 8 m/s, it confirmed 18,000-byte snapshots, two sets of 26 nodes, five changed tiles, buffer negotiation, empty read after draining, wrong-thread rejection, stale handle handling and identical ski data after reset. A request through 5 ms finished at 6 ms. A subsequent 25 ms request failed at 6 ms with 40 iterations and a last correction of 4.77250e−9. The stalled snapshot matched the previous whole frame exactly. This passes the error-handling test and fails the longer skiing trial.

## Distance and column storage

These straight-slope tests use the same two-ski runtime with Stuben, vertical gravity, no input and no mid-run reinitialisation. Distance is the east coordinate, so reaching 3,000 m requires slightly more travel along the slope. The GS ski and the CA ski are the two measured designs from the port. The table lists active tiles, not the process heap.

| Ski | Slope | Initial speed | Newton | Travel m | Tiles at launch | Peak tiles | End tiles | End |
| --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | --- |
| CA | 20° | 35 | default | 950.19 | 269 | 1,408 | 833 | step envelope |
| CA | 12° | 25 | default | 1,136.71 | 244 | 1,148 | 712 | step envelope |
| GS | 12° | 25 | default | 2,560.71 | 294 | 1,713 | 574 | Newton limit |
| GS | 12° | 25 | 1e-3 | 2,611.47 | 294 | 1,646 | 819 | step envelope |
| GS | 15° | 25 | default | 1,284.39 | 296 | 1,783 | 573 | Newton limit |
| GS | 12.10149° | 25 | default | 2,304.45 | 294 | 896 | 492 | Newton limit |
| GS, no shifts | 12° | 25 | default | 2,618.84 | 294 | 1,646 | 729 | step envelope |

On the 12.10149° synthetic plane each ski starts 225 plan cells from the centre. The incline puts the ski axes on cell boundaries for a symmetry check. The grid and all other physics inputs follow the same rules. The default GS runs on the two near-12° slopes failed close to multiples of 256 m. Proximity alone does not prove a cause. Disabling recentring on the 12° GS launch allowed 58.14 m more travel before it ran out of allowed steps. This changed the failure mode and did not eliminate failure. **No uninterrupted run reached 3 km.** No runs were spliced together. The longest shifted run reached 2,611.47 m. It had 294 tiles at rest, 504 at 1 km, 498 at 2 km, 525 at 2.5 km and 819 at failure. At full allocation that corresponds to 22.97 MiB initially, 128.59 MiB peak and 63.98 MiB at failure.

Each active tile covers 64×64 columns. The three optional arrays would total 80 KiB per tile if all were allocated. This excludes patches, allocator overhead, spare capacity, indices, display deltas and replay data. Some tiles allocate only a subset. The public tile count cannot establish exact bytes. Core calls `Columns::forget` based on the swept footprint and reach. There is no runtime eviction. Growth is non-monotonic, including large transient peaks. The replay log intentionally grows by one record per step. Track deltas accumulate if a caller never drains them.

## Cost on the test PC

Two solved CA skis. Flat homogeneous terrain, 15 m/s launch, default Newton tolerances, no rendering. A single process per case times whole input and solve steps, including retries and tree-band streaming, after settling. The timer excludes package loading, C snapshots and track delivery. This is an optimistic solver budget for the resort. The release runs were serial. Measurements that overlapped other tests were repeated separately. Each result is one trial. No changes to physics resolution, allowable step sizes, iteration limits or thread affinity.

Each timing cell gives **milliseconds per scheduled step / wall seconds per simulated second**. Lower is better. 1× is real time. The elapsed simulation time and step counts were the same across the four thread counts. The four-second target allows a final whole step.

| Snow | Request | Sim s | Steps | 1 thread | 4 threads | 8 threads | 16 threads |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| stuben | Glide | 4.0000 | 2000 | 12.645 / 6.32× | 4.186 / 2.09× | 4.075 / 2.04× | 5.137 / 2.57× |
| stuben | 35° | 4.0007 | 2957 | 17.759 / 13.13× | 5.222 / 3.86× | 3.221 / 2.38× | 4.211 / 3.11× |
| stuben | 55° | 3.4357 † | 4908 | 12.743 / 18.20× | 3.739 / 5.34× | 2.333 / 3.33× | 2.953 / 4.22× |
| stuben | Hockey stop | 0.5225 † | 265 | 80.480 / 40.82× | 26.895 / 13.64× | 26.294 / 13.34× | 30.574 / 15.51× |
| stuben | Tree band | 4.0000 | 2000 | 12.806 / 6.40× | 4.244 / 2.12× | 4.160 / 2.08× | 5.357 / 2.68× |
| new_snow_10 | Glide | 4.0000 | 2000 | 43.092 / 21.55× | 11.530 / 5.77× | 6.818 / 3.41× | 6.241 / 3.12× |
| new_snow_10 | 35° | 4.0007 | 2957 | 48.367 / 35.75× | 13.006 / 9.61× | 7.566 / 5.59× | 7.124 / 5.27× |
| new_snow_10 | 55° | 3.1643 † | 4501 | 57.704 / 82.08× | 15.566 / 22.14× | 9.273 / 13.19× | 9.016 / 12.82× |
| new_snow_10 | Hockey stop | 0.5203 † | 263 | 176.124 / 89.02× | 48.574 / 24.55× | 36.395 / 18.40× | 37.067 / 18.74× |
| new_snow_10 | Tree band | 4.0000 | 2000 | 43.182 / 21.59× | 11.589 / 5.79× | 6.901 / 3.45× | 6.298 / 3.15× |

† Partial attempts. Wall time includes the failed attempt and the denominator uses successfully completed scheduled steps or simulation time. These are not four-second extrapolations. The two 55° carves and the Stuben hockey stop exceeded the permitted step envelope. The fresh-snow stop hit Newton's limit. Peak absolute relative yaw was 174.87° and 166.08° in the 55° trials, 155.47° and 169.47° in the stops. At this setting sustained 55° itself can trigger a stall. All 24 other runs completed. The best completed ratio was 2.04×. The tree-band timings include obstacle indexing, with no impacts. Full-solve performance is the immediate constraint.

### Profiles

Run `$env:POOLSTAT='1'` and `$env:EDGE_THREADS='1'`, then `target/release/examples/cost.exe new_snow_10 stop 4` and repeat with `carve35`. This is a separate measurement of the worst attempted and worst completed case. Single-thread execution has zero pool time. Core phase counters can nest, so the child phases should not be added to the top-level total.

| Per scheduled step | Fresh-snow stop, partial | Fresh-snow 35°, complete |
| --- | ---: | ---: |
| Wall ms | 173.135 | 48.418 |
| Wall / simulation | 87.51× | 35.79× |
| Begin ms | 5.329 | 1.102 |
| Residual and Jacobian ms | 30.800 | 17.013 |
| Factor ms | 0.285 | 0.090 |
| Line search ms | 114.354 | 12.940 |
| Commit ms | 21.337 | 16.535 |
| Recorded columns | 280,276 | 59,332 |
| Frozen columns | 239,423 | 60,611 |
| Sweep visits | 23,392 | 626 |

Line search accounted for 66.0% of time in the failed stop. The successful carve spent 35.1% in residual and Jacobian evaluation, 34.2% in commit, and 26.7% in line search. Fixing the unstable motion alone would still leave a large real-time deficit.

## Test transcript summary

```text
cargo clippy --workspace --all-targets
Finished with no warnings

cargo test --release -p edge-sim
passed   abi::tests::bounds_and_unwind
passed   mount::tests::signed_stop_and_heading_rate
passed   tests::air_and_momentum
passed   tests::replay
passed   tests::step_rule
passed   tests::streaming
FAILED   tests::floating_origin
FAILED   tests::memory_3km
FAILED   tests::ported_mount
FAILED   tests::tolerance
FAILED   tests::yaw_stop
test result: FAILED. 6 passed; 5 failed; 5 ignored; 0 measured; 0 filtered out
```

That full command ran on 7c9fd91. Two later distance controls are marked ignored and run separately. Failure diagnostics are summarized above. The C smoke test checks ABI behavior, including a failing solve. It does not certify a working descent. The protected paths are identical to the merged main revision, and the historical DLLs and Unreal solver path were left alone.
