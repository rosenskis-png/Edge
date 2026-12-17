# Historical game branch physics review

Scope runs from ab4189f (exclusive) through 23c01e3 on codex/pc-launch. The same protected-path history is inherited by codex/world-prep. The audit covers every commit touching core, bench, wasm, docs, README.md, CLAUDE.md or AGENTS.md. The two initial changes altered the solved trajectory. All later entries matched both checks on their immediate predecessor. This evidence covers the tested scenarios only.

## Measurements

Windows x86-64, rustc 1.100.1, locked release builds, one physics thread. From each Git archive build the unmodified examples with `cargo build --locked --release -p edge-bench -p edge-wasm --example golden --example identity --example perfsuite`. Use `EDGE_THREADS=1`, `SET=all`, `T=0.5` and the perfsuite filter `roller150 carve v15`. This is a 150 mm roller, 15 m/s, 35 degrees on Stuben, 2 ms steps. After the 0.3 s settle the benchmark times 0.5 s. The behaviour diagnostic flags this stress case. It completed without a failed step.

Values are fresh wall-time measurements on this machine, median of five runs in alternating revision order, rounded by perfsuite to 0.01 ms. Identical core, bench and wasm trees reuse one measurement. Other work ran on the machine during the sweep. Small differences, including apparent slowdowns on diagnostic-only commits, are timing noise candidates. Positive gain means faster. The total change for this workload is 2.72 to 2.47 ms/step, about 9%. No per-commit speedup is a claim of statistical significance.

| Commit and title | ms/step before → after | Gain | Bit-identical on both checks | Scope and solve impact |
| --- | ---: | ---: | --- | --- |
| `b1a52385b518b85e5dfc2f69bea20949cf60a9e4` Build First Descent desktop skiing slice with single-ski dynamics, WebGL and gamepad controls | 2.72 → 2.66 | 0.06 | No, A → B | Imported an earlier snow law without aged reload ratios, including ski, column and bench changes. Replaced references, golden data and decision notes alongside the game slice. **Changes solved states.** |
| `4b6e0795cec466aa5132f476daf1e5a17940d3de` Restore ab4189f snow and benchmarks exactly and validate the playable slice on the pinned revision | 2.66 → 2.72 | -0.06 | No, B → A | Restored the original column, pack, benchmark, golden and decision files. Retained the game handoff and game notes. **Changes solved states back to A.** |
| `c507219fb0a1d304f712a362b6d290a4db1a6bf3` Steepen Larkspur to 17°, add optional slip-based edging and shorten transition batches | 2.72 → 2.72 | 0.00 | Yes, A | Records the 17-degree course and gameplay input assist in handoff, constants and provenance. The game input changed. The bench solve did not. |
| `94387603130b22b907142a12fe6d476f102aa0b1` Set Larkspur GS with 26 degree pitch, race skis, 62 degree edging and 22 gates | 2.72 → 2.72 | 0.00 | Yes, A | Documents the GS configuration and race gates in the README, handoff, constants, provenance and references. Game configuration only. |
| `05998c79452c4bf4725561c5e9077263ceffcf45` Reuse contact scratch buffers and defer scalar crease geometry | 2.72 → 2.68 | 0.04 | Yes, A | Reuses scratch space across contact calls and delays scalar crease work until needed. Same equations. |
| `517ed2b324d8da6e67ca42f7e8a5a409c9cb40a5` Precompute sweep connectivity, share relative rotations and recycle clipping buffers | 2.68 → 2.63 | 0.05 | Yes, A | Builds sweep adjacency once, shares relative rotations and recycles clip buffers. Same equations. |
| `73bdcd4162b062d9e90dd719b47784556480b434` Carry exact accepted geometry into commit and skip unused diagnostics | 2.63 → 2.61 | 0.02 | Yes, A | Retains the accepted geometry for the commit pass and suppresses unrequested diagnostics. Same accepted state. |
| `6b273260fa7b9144a41741c9e06d2d0ccd87a520` Skip empty Newton terms and build filtered geometry only on demand | 2.61 → 2.63 | -0.02 | Yes, A | Skips empty Newton contributions and constructs filtered data lazily. No convergence criterion change. |
| `a50b150aa0fefbe90f5b4554e646e7d83ad9bd65` Use one orientation pass for both recording and contact triangles | 2.63 → 2.58 | 0.05 | Yes, A | Uses one orientation calculation for contact and recording. Same equations. |
| `d6a85dc367d9f1863147b95aaa76a721fec94349` Reuse scalar ski geometry only for bit-identical nodal poses | 2.58 → 2.58 | 0.00 | Yes, A | Checks exact nodal pose equality before scalar geometry reuse. No approximate tolerance. |
| `f87b1bbf48932bdebd687571af8dce877770f232` Share immutable recovery ratios across skis for one exact evaluation time | 2.58 → 2.56 | 0.02 | Yes, A | Shares an immutable table for recovery at the same evaluation time. No change to the reload law. |
| `abed2bcc88503afd25e050921968e5a901291437` Reuse Newton state and term buffers and defer the regularization matrix | 2.56 → 2.54 | 0.02 | Yes, A | Reuses solver storage and materializes the regularization matrix only on demand. No change to regularization policy. |
| `954f3fd0b503fbb67a37095a36a7fcc6fdea5fe6` Avoid projecting contact forces to the nodes when only committing or diagnosing | 2.54 → 2.57 | -0.03 | Yes, A | Omits node-force projection when the consumer only records or commits the contact. The force evaluation path remains. |
| `6036b6bb3f87ad7cd2ec96943f2dcc0caa248ac2` Share exact predicted ski geometry across sweep and solve, skip unused lower planes | 2.57 → 2.52 | 0.05 | Yes, A | Reuses predicted geometry on exact match, skipping lower planes when unnecessary. No new predictor. |
| `1c65a050ce345b464148a1e2003633ed0e0e92f8` Capture impact load, prediction error, state digests and phase timing per step | 2.52 → 2.48 | 0.04 | Yes, A | Adds benchmark output of loads, prediction error, hashes and phase timings. Observation only. |
| `926587310f31d937acae81faee442d65bf99d707` Index dense sweeps directly with a bounded grid and lossless sparse fallback | 2.48 → 2.48 | 0.00 | Yes, A | Looks up dense sweep cells in a bounded array, keeping a sparse fallback. No truncation of the active set. |
| `9a29bc2ce4e666874d049f30191c816f681d812f` Keep stray rejection active when tracing a failed step before subdivision | 2.48 → 2.53 | -0.05 | Yes, A | Restores split_left during diagnostic replay after a strayed step. This changes the exceptional trace path, which previously could commit and panic. Includes an integrator regression test. No nominal solve change. |
| `a0506fa4c28e6f5b808bf7cf1fb72c1cee0a5602` Profile all column passes including split steps and allow unscored impact prefixes | 2.53 → 2.47 | 0.06 | Yes, A | Includes split passes in profiling and enables truncated impact diagnostics. Can shorten the benchmark, with no change to the step. |
| `d7f3b211176d1ee423b9e64fab7db2f123bf99c1` Forecast each ski’s touchdown from the first unloaded step without changing the solve | 2.47 → 2.47 | 0.00 | Yes, A | Adds optional flight observation after a step through an immutable reference. No writeback. See the impact replay below. |
| `04e7f3e2e9be672b5a50992491b9edab44d619f6` Refresh forecasts by remaining flight time and withhold conflicting short estimates | 2.47 → 2.47 | 0.00 | Yes, A | Adjusts forecast cadence using step duration and suppresses conflicting predictions. No solver inputs change. See impact replay. |

## Digest key

The full golden outputs matched each revision's own recorded file. The comparison in the table is against the preceding implementation, independently of that file. Native identity used `identity 1000`. No WASM target was installed for this historical run. No baselines were blessed.

| Set | Rig | Carve | Skid | Tuck | Native identity at 1000 |
| --- | --- | --- | --- | --- | --- |
| A | 031408f74a4c5946 | 87fb9887a9bb4bc5 | fab2876faeef9654 | 5b2a1509a7153fc7 | 9dda74c3be7d7325 |
| B | 1c78851c9ce9dcc6 | d0f8d91592ba1dcb | a9c8231e015c7941 | 276a93442e93795f | 8a726eca6f0d4f83 |

## Forecast isolation

Ran the exact scenario filter `=skier roller400 straight e0 v20 stuben` with SET=skier, EDGE_THREADS=4, IMPACT_STEPS=470 and IMPACT_CSV set. Tested a0506fa without forecasts, then both d7f3b21 and 04e7f3e with FLIGHT unset and with FLIGHT=1. All 470 state hashes matched in all five traces. SHA-256 of the LF-terminated hash column was `5c3699496aad23c31203de8e6ac0f32a8a57a45c58970ac22215d9ded6e6f10d`. The forecast receives a shared reference. It changes diagnostics and timing only. Single traced passes averaged 10.163, 9.820, 10.618, 9.931 and 10.010 ms/step respectively, in the order above. These include profiling overhead and are separate from the median series.

## Ownership at integration

A disposable build placed descent from 7071c29 into the unmodified origin/main 0dd0e8e workspace, adding only the workspace member. Both cargo check and cargo build --release -p edge-descent --lib succeeded without a missing API. This did not merge either branch. The historical DLLs remain pinned by descent/BUILD-DLLS.md.

When the merge is authorized take the complete main trees for core, bench, wasm, docs, README.md, CLAUDE.md and AGENTS.md. Check each tree against the main parent even where Git auto-merged. Keep game notes inside descent. The physics maintainer decides what to reimplement and validate. Cottonwood uses the separate world-abi branch based directly on main.
