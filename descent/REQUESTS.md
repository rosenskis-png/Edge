<!-- Brief 6b review at 4995f02 against main 75f08f5, 2026-12-17. -->
# Runtime follow-up after Brief 6b

See [the measurements and reproductions](SIM-6B-REVIEW.md). The items below supersede the earlier mount, plan-cell and recentering requests. The earlier review remains for provenance.

1. **Reaction body and guide.** Review transverse angular momentum and how to define heading when the slider's forward axis approaches the surface normal. In `tests::carve55` the hidden bodies exceeded 160 rad/s before the 5.072 s fall. The simple transverse damper tested separately allowed metre-scale ski separation and was discarded. Please specify a passive guide and body representation that keeps both the angular momentum balance and a usable heading.
2. **Paired stability.** Run `tests::replay_stress`, `tests::replay`, `tests::floating_origin` and `tests::memory_3km`. They fall before the requested endpoints. The no-shift baseline can fail on its own. A separate GS comparison passes the 1 km shift check, and a gentler 20 s input replays exactly. Determine whether the requested edge reversals at large slip should catch and how the independent skis are meant to stay together. Keep the original regressions.
3. **Solver cost and tolerance.** No alternate tolerance tested satisfied both 35° carve gates, even though all satisfied the stop-distance gate. Measure the influence of subdivision history before choosing a tolerance. Eight levels of retry subdivision recovered both releases and the real survey without coarsening. The core's last-subsolve counters conceal earlier work. Aggregated iteration, line-trial and split counts on the full step would remove the need for a benchmark observer.

<!-- Brief 6 review of 7071c29 on edge-core cf01b4e and world ABI 15d993d. Prior world requests retained below. -->
# Simulation review, 2026-12-17

These are requests for the physics owner. The draft uses the specified laws. See [SIM-REVIEW.md](SIM-REVIEW.md) for the measurements.

1. **Yaw stop.** Please confirm whether the rate in the parentheses should be the outward penetration rate `de/dt = sign(phi) * dphi/dt`. With the signed yaw rate as written the damping power on aligned axes is `-sign(phi) * 400 * e * rate²`. At −95° and −2 rad/s that adds 139.626 W. The mirrored case removes 139.626 W. See `signed_stop_and_heading_rate` and `yaw_stop`. Even the dissipative side exceeds 95°. The projected-heading definition is singular when a forward axis is normal to the surface and wraps at ±π. Please specify crash or continuation policy for extreme angles.
2. **Convergence and step envelope.** `ported_mount` fails under the core default Newton tolerance on both signs. The C test on the real survey returns a solver failure 6 ms after release. In `tolerance` the requested 5° look-ahead makes every allowed step too long in the braking case. Please choose a recovery policy. The draft stalls at the last whole step and needs a reset. It never selects a larger step.
3. **Impulse and iteration telemetry.** `World::step_retry` returns the final accepted subsolve's stats and a count. Please expose total Newton iterations across attempts and the integrated contact wrench about a specified origin for every accepted substep. A pressure centroid times total force cannot measure the complete friction moment. External roll, pitch and slider drag can contribute to vertical angular momentum even on a horizontal plane.
4. **Obstacle reporting.** `ObstacleReport` exposes a dominant obstacle ID and aggregate force and depth for a term. A list of per-ID loads and penetrations would allow exact simultaneous-contact attribution. The mount attaches both skis with core defaults. Please supply any required plate, slider or rider collision shapes and calibration.
5. **Persistent grids.** Confirm whether a fixed starting-region grade bound is intended when skiing on into steeper terrain. Please specify an approved whole-route bound or a memory-preserving regrid policy. The draft never rebuilds the active grids. Core automatically retires column tiles. A live allocated-byte counter by class would make precise memory accounting possible.
6. **Recentering.** Specify the long-distance acceptance envelope. The existing short origin regression thresholds fail over 1 km on a paired run. See `floating_origin` for the complete comparison. The default 12° GS run hits a Newton failure at 2,560.71 m with shifting. Without shifts it runs out of legal steps at 2,618.84 m. Please evaluate both failures before a 3 km memory trial can be certified.

# World review, 2026-12-17

The physics review resolved the initial four requests. The loader omits groom ridges during assembly, maps painted shapes using the approved crash classification, preserves stable IDs by list index and uses Stuben for class zero. Frozen corduroy remains a future finite-patch request under decision 0025. See [the ledger](LEDGER.md).

## Survey findings

The unmodified direct control net fails the existing 20 cm route threshold by 25.2 mm on North Light. Please review that section as an authoring issue. The bivariate control net also produces stationary points absent from the immediate authored neighbourhood. The measurements and classification appear in [the survey audit](CLIFF-REVIEW.md). No core or snow law was changed.

## Two-ski runtime review, 2026-12-17

The [6c results](SIM-6C-REVIEW.md) show the two plate centres separating by metres on a held edge and during a stop. Please specify the shared body or stance model and a paired stop criterion. The release, linked reversal, sustained input and carver recentring ratio also need review. The approved game preset is active. On the strict recorded step sequence, game differs from strict by 2.34% in 35° end speed and 3.70% in radius, with both runs already far outside a plausible stance. The game side has left the physics and original test thresholds intact.
