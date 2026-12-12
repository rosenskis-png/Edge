# 0019 Single ski control lab

Experimental branch off a94f1c6. The question is whether one ski can recover from roll, turn both ways, pivot and brake without solving body balance. This is a native headless test. It leaves the two-ski session, client, flexible ski and snow law untouched.

## Reproduce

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
