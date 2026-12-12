# 0019 Single ski control lab

Experimental branch off a94f1c6. The question is whether one ski can recover from roll, turn both ways, pivot and brake without solving body balance. This is a native headless test. It leaves the two-ski session, client, flexible ski and snow law untouched.

## Second pass on the invisible skier

**Standing.** This section supersedes the runner and controls at e0f6234. The original experiment is retained below as history. The cosmetic skier is the intended design. No dynamic torso, automatic balance feedback or client change. The authoritative code is ski/src/single.rs. See [constants](../constants.md) for geometry, inertia and test choices.

### Reproduce

```sh
python3 ski/compare_single.py
python3 ski/compare_single.py --report
python3 ski/compare_single.py --time
cargo run --release -p edge-ski --example single -- direct pivot 8 6 servo nospring > stop.csv
cargo test --release -p edge-ski --lib
bash wasm/identity.sh 1000 single
bash bench/golden.sh
```

The first command writes CSV histories and solver status to target/single-v2. Run timing separately on an idle machine. The example takes roll mode (direct, pads, free), script, launch speed in m/s, pitch in degrees, yaw mode (servo, effort, free), then comma-separated flags. See ski/compare_single.py for every case. Rollers uses the actual seed 1 Meadow field instead of the plane grade. Flags include cold, instant, tight, fine, nospring, rigid, pair, traverse and pitch. The original lab's drag argument is gone.

### What a binding actually transmits

The old 38 Nm was a controller demand about the carriage centre. Treating it as the moment transmitted at the binding was incorrect. We sum the forces on the ski from the two Joint6 terms. Each node moment is transported to the midpoint of the toe and heel attachment locations on the plate before summing. The plate axes are forward, left and up. A downward push has negative Fz. The reference point is 100 mm below the plate centre. Side force and the lever arm matter.

The linked run peaks at 39.27 Nm controller roll and 8.52 Nm transmitted roll. Those peaks can occur at different times. This invalidates using the old number to validate the 30–120 Nm human estimate. Compare reference points before comparing to a force plate. The full table below includes independent unsigned maxima for all six channels, one row per ski and script. CSV files retain simultaneous signed values at 500 Hz.

### Yaw, pivot and suspension

At 8 m/s on 6°, give full trigger from 0.3 s, then +27° edge from 1.1 s. The internal rotary element exchanges equal and opposite moments. With the proposed 120 Nm/rad return spring, a 60 Nm effort balances the spring at only 0.5 rad of relative twist. Neither mode made a hockey stop. While slip error exceeds one radian the servo is also requesting full effort, explaining identical results here.

| Trigger and spring | Slip just before edging | Speed at 3 s |
|---|---:|---:|
| Servo or effort, 120 | 18.8° | 8.47 m/s |
| Effort, zero | 178.0° | 8.72 m/s |
| Servo, zero | 87.2° | 0.04 m/s |

The flat rotate script omits edging. After 3 s the same three cases give 12.6°, −121.3° (wrapped) and 87.6°. The zero spring cases retain the flywheel and relative damping. The successful stop reaches 2.62 rad of relative twist. That is a large excursion. Do not interpret it as demonstrated human range. A useful next experiment is to make the spring rest angle move with trigger intent and measure unwinding.

For a matched stop use that successful configuration on both mounts. From 1.1 to 3 s, rigid guide peak normal load 860 N, population CV 0.411, suspended 605 N and 0.086. First speed below 0.5 m/s occurs at 2.672 and 2.622 s respectively. This is a stiff-guide comparison, distinct from the old 936 N external servo experiment. The regulator applies a goal plus spring, damper and stops. It has no preview, anatomical model or force–velocity curve.

After two turns and 0.9 s of neutral, slip remains −33.65° with the spring, −35.90° with all yaw effort disconnected. The settled free case reproduces HANDOFF Open 1 without an active yaw controller. The snow and ski system is sufficient for this drift. Residual angular momentum, geometry and contact discretization still need separation before assigning cause to the snow law.

### Recovery and airborne authority

Release from a 15° initial pose after 0.6 s of settling. The rate-limited target gives peak binding roll rates of 181°/s direct and 183°/s pads, inside the proposed 150–300°/s comparison range. Abruptly zeroing the target instead gives 441 and 364°/s. Neither settled version loses load. Cold starts lose 12 ms in both versions and both modes. The previous 20–26 ms cannot be attributed solely to launch because the mount and cap changed too.

External roll and pitch authority uses the last committed load. The cap can lag takeoff or landing by one 2 ms step. With zero capacity the internal rotary and guide wrenches conserve net angular momentum at force evaluation, including the guide offset. This does not assert exact integrator conservation. A free rotor can still change ski attitude internally.

### Refinement

Pointwise relative L2 error of Mx over 4600 aligned samples, mean speed loss per second from 1.1 to 2.5 s in the successful stop, signed slip at 3 s after two turns. All other settings fixed.

| Tolerance and cell/ring mm | Mx history error | Deceleration m/s² | Slip |
|---|---:|---:|---:|
| 1e−3, 10/40 | reference | 5.2849 | −33.647° |
| 1e−6, 10/40 | 14.87% | 5.2842 | −33.414° |
| 1e−3, 5/20 | 14.63% | 5.2852 | −32.739° |
| 1e−6, 5/20 | 14.89% | 5.2859 | −32.685° |

Only the last two metrics pass the 5% change test. The binding timeline is provisional. This is sensitivity to four settings, not a continuum reference.

### Terrain, control limits and falls

From 1 to 3 s at 45° request compare horizontal arc length in plane coordinates divided by course change against median loaded-edge radius from the corner bench. This comparison catches a wide skid even with small slip. At 20 m/s the 15° and 30° runs reach path radii of 58.4 and 109.3 m versus edge radii of 8.23 and 8.59 m. Neither saturates roll. Both run wide. The table also includes 70° off-fall-line launches on 15°. The soft game snow differs from the specific snow and driven bench in 0018. The quoted 15–27° grip margin cannot be assumed universal.

In the 7 m/s, 6° run, four of five non-overlapping 400 ms windows starting at 1 s meet the 10% radius criterion. Their angulation range is 8.93° to 13.02°, inside the proposed feasibility band and below the separate driven test's margin. In the final 400 ms of each linked edge command all samples were within the feasibility band (1.0° to 37.0°). This is edge tracking, not proof of ten clean carves.

On Bluebird, launch from x=455 m at the y of the first roller centre at x=470 m. Compare zero pitch effort with +15 Nm for 4 s. At 12 m/s there is no air time in either case. The forward half's share of integrated station load increases from 26.0% to 28.8%. At 20 m/s it rises from 26.0% to 28.3%, but unloaded time is 788 vs 786 ms, peak pitch magnitude 41.2° vs 40.6° and peak normal load 2743 vs 2716 N. The binding alone crosses these rollers at 12 m/s. The higher-speed case needs more work on takeoff, attitude and landing. A constant pitch command helps redistribute load without curing the landing. Peak transient My above 500 Nm warrants inspection.

### Feasibility checks are observations only

The main check filters the acceleration of the plate and slider combined, subtracts gravity and resolves across travel and normal to the terrain. The signed atan2 of those components estimates lean. We also log dv/dt along travel and the requested speed times yaw proxy with the same gravity and normal correction. Both are motion-based. Left/right angulation is mirrored. Entry counts are independent rising edges without debounce except for the continuous 300 ms cap rule. No check changes input, solver, or run length. Near zero speed or in flight these lean estimates can be meaningless.

The successful stop peaks at 73.8° proxy lean versus 34.6° with translation. The proxy alone would call a lean fall. Linked turns cross the angulation limit ten times during transitions. Do not ship these raw flags as crashes. In particular, the friction and angulation checks answer different questions.

### Cost and verification

Three alternating single-thread runs on this native host, in wall seconds per game second, timing step and row construction only. CSV formatting, optional edge fit, settle, rendering and startup excluded. The 2 ms game step uses 40 mm ring spacing, 10 mm cells, 0.30 m elements and tolerance 1e−3.

| Skis | Trial 1 | Trial 2 | Trial 3 | Median |
|---|---:|---:|---:|---:|
| One | 0.908 | 0.903 | 0.880 | 0.903 |
| Two | 2.443 | 2.454 | 2.469 | 2.454 |

The pair uses two separate suspensions on shared snow with complementary pressure goals. Without a stance constraint their horizontal separation changes from 22 to 13 cm. This measures cost, not a finished two-ski controller. One physical ski drawn twice is the first phone candidate. Neither WebAssembly timing on an iPhone nor a frame budget was verified.

The optional 1000-step identity gate hashes every in-solver lab readout in the default single-ski script with both edges and trigger input. It excludes the CSV-only edge fit. Native and wasm32 matched at `7515336974b9551e`. All three lab tests and four golden scenarios passed. Its result does not guarantee identity for other scripts. The original gate is still the default.

### Measurement tables

Peak absolute values in N and Nm. Load is normal snow load in N, CV its population standard deviation over mean. For pivot runs these two and unloaded milliseconds cover the braking window after 1.1 s. Wrench peaks cover the entire script. The stop and rigidstop rows are the spring-free servo comparison. The loose suffix removes the return spring. Free means disconnected yaw. Pair indices are left then right.

| Run | Fx | Fy | Fz | Mx | My | Mz | Load | CV | Unloaded-ms |
|---|---|---|---|---|---|---|---|---|---|
| linked | 42.1 | 285.5 | 501.2 | 8.5 | 16.6 | 29.4 | 666 | 0.155 | 0 |
| turns | 42.1 | 194.8 | 472.6 | 8.8 | 16.6 | 29.4 | 533 | 0.09 | 0 |
| stop | 42.1 | 237.7 | 555.4 | 10.7 | 21.6 | 38.4 | 605 | 0.086 | 0 |
| linkedtight | 42.1 | 276.9 | 483.1 | 8.8 | 16.6 | 29.8 | 653 | 0.155 | 0 |
| turnstight | 42.1 | 200.1 | 476.4 | 8.6 | 16.6 | 29.8 | 540 | 0.092 | 0 |
| stoptight | 42.1 | 225.6 | 552.7 | 10.7 | 21.2 | 38.4 | 605 | 0.085 | 0 |
| linkedfine | 42.1 | 251.4 | 484.0 | 8.2 | 14.9 | 16.9 | 614 | 0.15 | 0 |
| turnsfine | 42.1 | 199.0 | 461.3 | 7.9 | 14.9 | 11.8 | 532 | 0.09 | 0 |
| stopfine | 42.1 | 213.4 | 552.0 | 10.5 | 20.1 | 38.5 | 599 | 0.091 | 0 |
| linkedfine_tight | 42.0 | 257.7 | 484.6 | 8.2 | 14.9 | 17.2 | 617 | 0.152 | 0 |
| turnsfine_tight | 42.0 | 201.5 | 462.3 | 8.0 | 14.9 | 12.4 | 533 | 0.09 | 0 |
| stopfine_tight | 42.0 | 216.9 | 552.5 | 10.5 | 20.2 | 38.3 | 600 | 0.091 | 0 |
| directrelease | 49.2 | 205.9 | 430.0 | 11.6 | 20.1 | 28.6 | 585 | 0.057 | 0 |
| directinstant | 50.7 | 309.4 | 467.6 | 13.4 | 20.1 | 8.4 | 648 | 0.06 | 0 |
| directcoldinstant | 36.0 | 180.4 | 542.0 | 5.9 | 13.7 | 10.6 | 608 | 0.188 | 12 |
| directcold | 34.7 | 168.2 | 556.7 | 8.3 | 13.2 | 17.4 | 698 | 0.194 | 12 |
| padsrelease | 48.8 | 205.8 | 429.5 | 11.3 | 20.1 | 24.3 | 585 | 0.058 | 0 |
| padsinstant | 48.9 | 224.9 | 460.6 | 12.0 | 20.2 | 14.9 | 564 | 0.053 | 0 |
| padscoldinstant | 36.7 | 202.9 | 564.5 | 7.8 | 15.2 | 8.6 | 681 | 0.193 | 12 |
| padscold | 36.0 | 164.4 | 563.1 | 8.5 | 14.2 | 8.7 | 709 | 0.196 | 12 |
| pads | 42.1 | 297.5 | 497.2 | 8.7 | 16.8 | 35.8 | 674 | 0.159 | 0 |
| free | 42.1 | 167.7 | 468.3 | 8.0 | 16.6 | 22.7 | 513 | 0.086 | 0 |
| rigidstop | 58.7 | 237.6 | 791.1 | 12.2 | 28.7 | 38.4 | 860 | 0.411 | 0 |
| effortpivot | 42.1 | 64.9 | 536.0 | 9.5 | 16.6 | 38.1 | 575 | 0.064 | 0 |
| effortpivotloose | 58.4 | 553.9 | 836.6 | 19.9 | 27.8 | 54.2 | 932 | 0.303 | 0 |
| effortrotate | 42.1 | 27.3 | 428.6 | 0.8 | 16.6 | 38.1 | 460 | 0.01 | 0 |
| effortrotateloose | 42.1 | 26.9 | 428.6 | 1.5 | 16.6 | 38.4 | 460 | 0.02 | 0 |
| servopivot | 42.1 | 64.9 | 536.0 | 9.5 | 16.6 | 38.1 | 575 | 0.064 | 0 |
| servopivotloose | 42.1 | 237.7 | 555.4 | 10.7 | 21.6 | 38.4 | 605 | 0.086 | 0 |
| servorotate | 42.1 | 27.3 | 428.6 | 0.8 | 16.6 | 38.1 | 460 | 0.01 | 0 |
| servorotateloose | 42.1 | 26.9 | 428.6 | 1.0 | 16.6 | 38.4 | 460 | 0.011 | 0 |
| carve5_6 | 40.8 | 324.2 | 418.0 | 8.1 | 13.3 | 22.9 | 618 | 0.097 | 0 |
| carve6_6 | 40.2 | 295.0 | 430.2 | 7.6 | 14.5 | 20.6 | 603 | 0.089 | 0 |
| carve7_6 | 41.1 | 269.5 | 487.1 | 7.4 | 15.6 | 12.0 | 588 | 0.097 | 0 |
| carve8_6 | 42.1 | 250.8 | 518.0 | 7.9 | 16.6 | 12.1 | 573 | 0.103 | 0 |
| carve12_15 | 42.8 | 61.4 | 689.7 | 11.4 | 18.6 | 11.8 | 736 | 0.145 | 0 |
| carve12_30 | 37.0 | 69.2 | 646.1 | 11.2 | 16.9 | 11.4 | 688 | 0.151 | 0 |
| traverse12 | 44.5 | 80.8 | 715.0 | 11.8 | 20.8 | 10.2 | 761 | 0.144 | 0 |
| rollers12 | 41.7 | 9.1 | 900.3 | 0.9 | 17.2 | 3.2 | 956 | 0.508 | 0 |
| rollers12pitch | 43.8 | 12.8 | 882.6 | 0.9 | 26.3 | 4.8 | 940 | 0.507 | 0 |
| carve20_15 | 44.0 | 45.6 | 724.2 | 11.7 | 23.8 | 12.4 | 775 | 0.148 | 0 |
| carve20_30 | 38.7 | 51.2 | 671.3 | 11.7 | 19.5 | 12.2 | 711 | 0.152 | 0 |
| traverse20 | 43.6 | 50.5 | 731.3 | 11.7 | 23.1 | 9.7 | 778 | 0.148 | 0 |
| rollers20 | 688.1 | 34.7 | 2386.5 | 3.4 | 539.3 | 21.7 | 2743 | 1.191 | 788 |
| rollers20pitch | 670.7 | 35.7 | 2400.8 | 3.5 | 520.4 | 24.8 | 2716 | 1.19 | 786 |
| pair0 | 42.1 | 309.8 | 539.1 | 10.0 | 25.1 | 35.5 | 669 | 0.158 | 0 |
| pair1 | 42.1 | 289.4 | 594.4 | 10.0 | 29.6 | 42.7 | 697 | 0.152 | 0 |

Peak absolute roll rate in degrees/s, percentage of steps at the roll limit and feasibility event counts. Last two columns use the alternative yaw estimate.

| Run | Rate | Cap-% | Angulation | Lean | Sustained-cap | Roll | Yaw-angulation | Yaw-lean |
|---|---|---|---|---|---|---|---|---|
| linked | 194 | 0.0 | 10 | 0 | 0 | 0 | 24 | 0 |
| turns | 192 | 0.0 | 2 | 0 | 0 | 0 | 3 | 0 |
| stop | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| linkedtight | 193 | 0.0 | 10 | 0 | 0 | 0 | 22 | 0 |
| turnstight | 194 | 0.0 | 2 | 0 | 0 | 0 | 2 | 0 |
| stoptight | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| linkedfine | 192 | 0.0 | 10 | 0 | 0 | 0 | 17 | 0 |
| turnsfine | 192 | 0.0 | 2 | 0 | 0 | 0 | 3 | 0 |
| stopfine | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| linkedfine_tight | 193 | 0.0 | 10 | 0 | 0 | 0 | 18 | 0 |
| turnsfine_tight | 192 | 0.0 | 2 | 0 | 0 | 0 | 3 | 0 |
| stopfine_tight | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| directrelease | 181 | 0.0 | 0 | 0 | 0 | 0 | 2 | 0 |
| directinstant | 441 | 1.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| directcoldinstant | 421 | 3.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| directcold | 256 | 2.17 | 0 | 0 | 0 | 0 | 0 | 0 |
| padsrelease | 183 | 0.0 | 0 | 0 | 0 | 0 | 2 | 0 |
| padsinstant | 364 | 2.67 | 0 | 0 | 0 | 0 | 1 | 0 |
| padscoldinstant | 372 | 4.33 | 0 | 0 | 0 | 0 | 0 | 0 |
| padscold | 284 | 3.5 | 0 | 0 | 0 | 0 | 0 | 0 |
| pads | 195 | 0.02 | 10 | 0 | 0 | 0 | 24 | 0 |
| free | 195 | 0.0 | 2 | 0 | 0 | 0 | 3 | 0 |
| rigidstop | 174 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| effortpivot | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| effortpivotloose | 193 | 0.0 | 1 | 0 | 0 | 0 | 3 | 2 |
| effortrotate | 3 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| effortrotateloose | 4 | 0.0 | 0 | 0 | 0 | 0 | 1 | 1 |
| servopivot | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| servopivotloose | 173 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| servorotate | 3 | 0.0 | 0 | 0 | 0 | 0 | 2 | 1 |
| servorotateloose | 4 | 0.0 | 0 | 0 | 0 | 0 | 1 | 1 |
| carve5_6 | 193 | 0.0 | 0 | 0 | 0 | 0 | 5 | 0 |
| carve6_6 | 191 | 0.0 | 0 | 0 | 0 | 0 | 2 | 0 |
| carve7_6 | 186 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| carve8_6 | 182 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| carve12_15 | 175 | 0.0 | 0 | 0 | 0 | 0 | 1 | 0 |
| carve12_30 | 181 | 0.0 | 0 | 0 | 0 | 0 | 1 | 1 |
| traverse12 | 173 | 0.0 | 1 | 0 | 0 | 0 | 2 | 0 |
| rollers12 | 3 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| rollers12pitch | 3 | 0.0 | 0 | 0 | 0 | 0 | 2 | 0 |
| carve20_15 | 180 | 0.0 | 0 | 0 | 0 | 0 | 3 | 1 |
| carve20_30 | 178 | 0.0 | 0 | 0 | 0 | 0 | 3 | 1 |
| traverse20 | 173 | 0.0 | 1 | 0 | 0 | 0 | 3 | 1 |
| rollers20 | 22 | 0.25 | 1 | 0 | 0 | 0 | 10 | 1 |
| rollers20pitch | 20 | 0.3 | 1 | 0 | 0 | 0 | 16 | 2 |
| pair0 | 195 | 0.0 | 12 | 0 | 0 | 0 | 47 | 0 |
| pair1 | 193 | 0.0 | 10 | 0 | 0 | 0 | 32 | 0 |

Full edge runs from 1 to 3 s. Path and edge radii in metres, mean absolute slip and angulation in degrees.

| Run | Path | Edge | Slip | Min | Median | Max |
|---|---|---|---|---|---|---|
| carve5_6 | 13.89 | 9.84 | 1.68 | 29.69 | 31.02 | 33.61 |
| carve6_6 | 15.96 | 10.04 | 1.45 | 26.35 | 28.45 | 30.22 |
| carve7_6 | 8.79 | 7.89 | 0.06 | 8.93 | 10.83 | 27.47 |
| carve8_6 | 9.23 | 8.02 | 0.14 | 5.24 | 6.08 | 23.18 |
| carve12_15 | 24.64 | 8.18 | 2.8 | -2.81 | -2.74 | -1.6 |
| carve12_30 | 58.02 | 8.55 | 3.51 | -2.98 | -2.56 | -1.86 |
| traverse12 | 13.53 | 8.23 | 1.45 | -2.66 | -1.57 | 7.33 |
| carve20_15 | 58.4 | 8.23 | 3.42 | -2.65 | -2.55 | -2.0 |
| carve20_30 | 109.31 | 8.59 | 3.59 | -2.46 | -2.3 | -1.91 |
| traverse20 | 43.43 | 8.21 | 3.26 | -2.78 | -2.69 | -1.96 |


## Original lab at e0f6234

### Original commands


From the repository root, with Rust and Python 3 installed, run

```sh
python3 ski/compare_single.py
cargo test --release -p edge-ski --lib
```

The comparison writes every 2 ms sample to target/single. To change one run, supply mode, script, launch speed in m/s, slope in degrees and optional yaw damping.

```sh
cargo run --release -p edge-ski --example single -- pads linked 8 6 0 > linked.csv
```

Modes are free, direct and pads. Scripts are glide, release, turns, linked and pivot. Free release intentionally exits with an error at 85 degrees. For live controls later, Single::step takes signed stick and L2 minus R2. Positive means left. The target uses the ski's own edges. Trigger depth requests a signed heading relative to travel. The released trigger leaves yaw free by default. At less than 1 m/s along the plane the trigger target is disabled. Ignore course and slip readings close to rest.

## What holds the ski flat?

One 40 kg low carriage spreads the representative load through the existing toe and heel joints. Gravity is tilted in slope coordinates. The bench speed, side force, yaw, roll and pitch drives are all inactive. We give the carriage an external roll couple, representing whatever is above the binding. There is no reaction body. Pitch, translation and the ski's flex respond to the solve.

* Free leaves the roll axis alone.
* Direct uses a torsional spring whose rest angle follows the stick. At neutral a tilted binding winds up the spring. A damper resists rotation. The torque is capped.
* Pads uses a virtual transverse beam. Each end has a spring and damper. Moving the stick changes the difference in their rest heights. The higher end gets more downward pressure at neutral. The two virtual pressures sum to the static normal component of the carriage weight and neither can go negative. Only the roll component of their difference enters the solve. The common force is already in gravity.

These are two ways of generating a roll moment. They have the same small-angle stiffness by design. Pads has a shorter projected lever arm at high edge and a lower, load-based limit. It adds no second snow footprint. A bar connecting two actual skis can resist separation without providing any restoring moment for common roll. Neither experiment models the human cost of holding that moment. Both can exert torque when unloaded. This is unsuitable for evaluating aerial tricks.

## Native results

Carver on game snow 0 at 8 m/s on a 6 degree pitch, from launch without pre-settling. The release test starts at +15 degrees with an immediate zero target. This stresses the mechanism much harder than a rate-limited stick release.

| Measurement | Free | Direct | Pads |
|---|---:|---:|---:|
| Edge at 100 ms in release | 14.96° | −0.09° | −0.20° |
| Peak release torque magnitude | 0 | 120 Nm | 57.50 Nm |
| Total zero-load time in release | 20 ms before termination | 26 ms | 20 ms |
| Largest edge error in second half of each linked command | — | 1.28° | 1.93° |
| Peak linked torque magnitude | — | 37.69 Nm | 37.60 Nm |
| Slip immediately before edging in pivot | — | 90.66° | 90.69° |
| Time from edging to first speed below 0.5 m/s | — | 1.592 s | 1.600 s |

Free release crossed −85° at 1.098 s. In linked, ten alternating ±27° commands of 0.8 s each changed course in the requested direction each time. Neither controlled run had a zero-load step. The pivot script holds full L2 from 0.3 s and adds left edge at 1.1 s. Braking load fluctuates strongly, peaking near 0.94 and 0.96 kN respectively. No stop force is programmed.

**Flat does not mean straight.** In turns, the stick returns to neutral at 2.1 s. At 3 s the binding is within 0.1° of flat but absolute slip reaches 34.60° direct and 35.07° pads. Optional passive yaw damping of 3 Nm s/rad reduces those figures to 13.12° and 13.06°. It also changes the turns. It never targets a heading and is off by default.

Start with direct for simplicity. Compare yaw damping during release and deliberate sideslips before choosing a default. Test the abrupt unloading against a settled launch and check convergence before drawing conclusions about real skiing. These results show controllability on one plane with game tolerances. They do not validate body dynamics, uneven terrain, different snow, sustained carve quality, gamepad feel or phone performance.
