//! Cost and behaviour suite: one GS ski on the cornering carriage (0007)
//! across speeds, edge angles, snows, slopes, headings to the fall line,
//! uneven snow, skids and static holds. Per scenario: wall time per step
//! against simulated time (real-time factor, mean and worst 60 Hz frame),
//! Newton iterations, retries and failures, and behaviour readings that a
//! real ski fixes: a carve runs on its edge line (R_path ≈ R_e, no slip), a
//! skid keeps its slip and drags, a ski on edge holds a traverse (mm of
//! drift), and the snow load does not chatter (load cv).
//!
//! A slope tilts gravity by `slope` with the fall line `fall` degrees left
//! of the launch heading, so the ski meets the fall line at every heading
//! as it turns. Uneven snow: a 4 m wave of `wave` mm amplitude across the
//! launch heading and a 2.3 m one of 0.3·`wave` at 40°. The carriage has no
//! legs to absorb them, so at speed the ski leaves the snow and lands: a
//! stress case for contact loss, not a skiing one. A roller: a smooth ridge
//! of `roller` mm across the launch heading, 4 m ahead, a height field
//! (`Terrain::Field`) whose crest is convex enough that the ski flies off
//! it and lands on its far side: an air off curved terrain.
//!
//! Usage: perfsuite [filter…] (scenarios whose name contains any filter;
//! `=name` matches the whole name).
//! Env: EDGE_THREADS, T (s run after launch; 1; T_RUN also overrides a scenario's own), H (ms; default 2 up to
//! 20 m/s, 1 above, and at most `Snowpack::step_limit`), STRAY (contact widths a
//! step may stray from its guess before it is split; 4, 0: never), CELL (mm, the plan cell; default `Snowpack::plan_cell` at the terrain's steepest, 0024 stage 4), RING (mm), ROUND (µm), TOL, CHORD (0/1),
//! FILTER (crease filter, cells), FDEPTH, INERTIA=0 (no crush-front momentum, 0021), NORMAL=0 (vertical columns on real slopes and curved terrain, as before 0024), KI (the reload's instantaneous ratio, 0019), SERIES=0 (the age rule, 0019, in place of Theile's series element per column, 0022), MUC and MUK (crushing and kinetic friction), V (m/s, overrides the speed; `bal` sets the speed
//! whose centripetal demand the snow carries alone, v² = DEMAND·g·tan θ·R_e, after the settle),
//! DEMAND (a carve's lateral demand as a share of g·tan θ; 0.5), EDGE (deg), SLOPE (deg), LOAD (kg per ski), ERAD (µm, edge radius), FREE (no lateral drive force: the snow alone turns the ski), CN (N·s/m, a vertical damper
//! on the carriage), DY (µm lateral offset of the
//! rig against the grid), TRACK (mm: an old track's memory, a band 70 mm
//! wide at 30° across the launch line, TRACK_AT m ahead; 1.2), CORD and LINE
//! (surface relief, 0025: corduroy `pitch,height[,angle]` and a groove or
//! ridge `width,height,angle[,at]`, mm, mm, deg, m; OLD an old track
//! `width,depth,angle[,at,dy,tilt]`, mm, mm, deg, m, mm, mm/mm), COARSE (the
//! coarse blocks' largest stride; 5, 1: off), COARSE_N, COL_SPREAD=0 (the
//! blocks without their memory test, to compare), ORIGIN (m: the rig moved by this in x and y,
//! flat terrain only), RECENTRE (m: `World::recentre`), PAIR (m: two skis
//! this far apart, `Corner::build_pair`). TRACE=i prints the Newton trace of
//! steps i ± 2; RETRYLOG=1 the first failed solves. LIST=1 prints names only.
//! POOLSTAT=1 prints per-step phase times and the serial / pool split
//! (`edge_core::stats`). STATIONLOG=1 prints per-station means (load,
//! sideways and vertical force); PREDLOG=1 how far each accepted step lay
//! from the solver's guess (`StepStats::guess_dev`). TOPTRACE=1 the distance, speed and base share under a top every 10 ms. LOADTRACE=1 prints the summed load of every
//! sampled step (second half) to stderr; STEPTRACE=1 the carriage's x, y,
//! z, v_z and ω_z after every step, to stderr (to find where two builds part);
//! MARK=path touches path when a scenario's settle ends, or at run step
//! MARK_STEP, for starting a profiler there (`callgrind_control -i on`).
//! BODYTRACE=1 the body's height, tilt, spin, energy and step, and each leg's
//! wrench, length and twist from its target, after every step, to stderr. A
//! fall (the body's up axis past `corner::FALL_TILT` from the snow normal)
//! ends a run: the drive lets go and the line reads "fell at".
//! ROCK=height,length,width[,at,dy,yaw,round], JAG=height,len[,at,width,size,tilt,seed] (a strip of
//! jagged rock: tilted blocks), CORNICE=drop,angle[,at] (a lip over a steep face, 0029), RAIL=radius,len,height[,at,dy,yaw,height2] (a round steel rail, 0029),
//! BOX=len,width,height[,at,dy,steel] (a park box) and TREE=radius[,at,dy] add
//! rigid obstacles (0027; `obstacles`), and the line then reads the
//! contact; OBSTTRACE=1 prints it every 5 steps to stderr. COVER=mm and
//! BAND=depth,at,len[,width,dy] give the snow a depth over rock (0028;
//! `obstacles`), and the ground's force reads with the obstacles'.
//! SNOWMAP=name,at[,len,width,dy] puts another snow ahead (0028 stage 2;
//! `snow_map`), on a grid of its own cell; the step takes the shorter.
//! TOP=d0[,d1,at,len] sets the depth (cm) of a top layer of new snow by
//! location ("topice", "topstuben"; 0028, two layers; `top_depth`).
//! STATE=a[;b;at;len] gives the snow a state by place (0030, continuous snow;
//! `state_spec`): state `a` everywhere, or `a` to `at` m ahead and a ramp to
//! `b` over `len` m. The cell and the step are the hardest state's.
//! STATE_CARRY=max carries the deepest fine column into a coarser band (the
//! mean by default); STATE_BANDS=0 keeps every element on one fine grid.
//! STATETRACE=1 prints every step's distance, speed and snow load (W) and the
//! state's depth under the skier, to stderr.
//!
//! SET=free runs the free-running scenarios instead (`free_scenarios`:
//! gravity and the edge hold alone, each for its own time), SET=all both.
//! RECORD=dir writes each scenario's motion at 60 Hz to `dir/<slug>.bin`
//! and an index to `dir/index.json`, for the replay viewer
//! (`bench/viewer.sh`, `bench/viewer/index.html`).
use edge_bench::corner::{Corner, CornerSpec, SkierSpec};
use edge_core::skier::{AirDrag, Balance, LegMode, Legs, Sense};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Quat, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, SkiModel};
use edge_core::world::SystemId;
use edge_core::snow::{Columns, Relief, Snowpack, Terrain, Wave};
use edge_core::snow::state::State;
use std::io::Write;
use std::time::Instant;

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

/// A comma-separated list of numbers.
fn envs(k: &str) -> Option<Vec<f64>> {
    std::env::var(k).ok().map(|s| s.split(',').map(|v| v.trim().parse().expect("a number")).collect())
}

#[derive(Clone, Copy)]
enum Mode {
    /// Lateral demand on the snow k·tan θ of the vertical load (a carve
    /// for k < 1).
    Carve(f64),
    /// Heading held at this slip (deg, the report's sign) from the path.
    Skid(f64),
    /// Speed 0, this side force (N, + toward the inside).
    Hold(f64),
    /// Launched with the velocity this far (deg, the report's sign) from
    /// the heading, then no drive but the edge hold: gravity and the snow
    /// alone set the speed and the path, and the yaw unless it is held
    /// (`true`: the yaw lock holds the launch heading, as a skier holds
    /// the skis across in a hockey stop).
    Free(f64, bool),
}

#[derive(Clone)]
struct Sc {
    name: String,
    snow: &'static str,
    v: f64,
    edge: f64,
    mode: Mode,
    slope: f64,
    fall: f64,
    wave: f64,
    roller: f64,
    load: f64,
    /// Two skis this far apart (m; 0: one ski). PAIR overrides.
    pair: f64,
    /// Run time after launch (s; 0: T).
    t: f64,
    /// The behaviour catalogue's entries this scenario tests
    /// (docs/behaviour.md), and how its run is read against them.
    cat: &'static str,
    check: Check,
    /// Who rides the skis. SKIER=absorb|stiff|tuck puts a skier on every
    /// scenario's skis.
    rider: Rider,
}

/// Who rides the skis.
#[derive(Clone, Copy, PartialEq)]
enum Rider {
    /// The rigid carriage (0010).
    Carriage,
    /// A skier on legs (0017) holding this mode, two skis PAIR (default
    /// 0.25 m) apart.
    Legs(LegMode),
    /// A skier who tucks at launch and extends at this time (s): a jump.
    Jump(f64),
    /// A skier on legs who balances (0017 stage 2): the bench's roll hold
    /// lets go at launch, and the brain keeps the body over the edges and
    /// the skis at the scenario's edge angle.
    Balanced(LegMode),
}

/// How a run is read against the behaviour catalogue (docs/behaviour.md).
/// μ_lo…μ_hi is the catalogue's field range of base friction.
#[derive(Clone, Copy, PartialEq)]
enum Check {
    None,
    /// A straight glide: the speed gained over t ≥ 0.5 s gives
    /// μ = (g sin α − a)/(g cos α), within the field range.
    Glide,
    /// Glide-out on the flat: stops, with μ from the distance
    /// (v²/2gs) and from the time (v/gt) in range and equal (a Coulomb
    /// deceleration).
    GlideOut,
    /// Launched straight up the fall line: stops within the time the
    /// field μ range allows, then slides back with μ in range.
    Backslide,
    /// A carve on the flat: R_path within 20 % of R_sc·cos θ, no slip.
    Radius,
    /// Skidded across (a hockey stop): stops within the run.
    Brake,
    /// The braking rate only, for a set check (no reading of its own).
    Rate,
    /// The time off the snow only, for a set check.
    Air,
    /// Over a crest (roller > 0) the ski leaves the snow exactly when
    /// v² > g·r; in a dip (roller < 0) the peak load is W(1 + v²κ/g)
    /// within 25 %.
    Crest,
    /// Standing on the flat: sinks within the snow type's S7 band (mm),
    /// the type named by its code in the terrain and snow document.
    Sink(&'static str, f64, f64),
    /// At rest across a slope: holds (drift < 5 mm) or side-slips
    /// (drift > 20 mm).
    Hold(bool),
}

/// The catalogue's field range of base friction (Appendix D.2).
const MU_FIELD: (f64, f64) = (0.023, 0.139);

/// A step straying more than this many contact widths from its guess is
/// split (`World::max_stray`, 0010 "A step per snow").
const STRAY_WIDTHS: f64 = 4.0;

fn snowpack(k: &str) -> Snowpack {
    match k {
        "stuben" => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        "soft" => Snowpack::soft_piste(),
        "groomed" => Snowpack::groomed(),
        "hard" => Snowpack::hard_piste(),
        "ice" => Snowpack::glacier(),
        "fsoft" => Snowpack::federolf_soft(),
        "favg" => Snowpack::federolf_average(),
        "fhard" => Snowpack::federolf_hard(),
        "new10" => Snowpack::new_snow_10(),
        "new10ice" => Snowpack::new_snow_10_on_ice(),
        // New snow as a top over a base (0028, two layers), 10 cm as built;
        // TOP sets its depth by location.
        "topice" => Snowpack::new_snow_over("New snow over ice (top)", &Snowpack::glacier(), 100.0, 0.10),
        "topstuben" => Snowpack::new_snow_over("New snow over Stuben (top)", &snowpack("stuben"), 100.0, 0.10),
        _ => panic!("snow {k}"),
    }
}

/// A ridge `a` (m) high across +x, its crest 4 m ahead of the origin:
/// a(1 − u²)³ with u = (x − 4)/w, w = 2.5 m for a ≤ 0.2 m and 3 m above
/// (crest curvature 6a/w²: 0.14/m at 0.15 m, 0.27/m at 0.4 m; the ski
/// leaves the snow where v²κ > g). Control heights every 0.25 m over
/// x −10…30 m, y −20…20 m.
fn roller(a: f64) -> Terrain {
    use edge_core::snow::HeightField;
    let (d, x0, y0) = (0.25, -10.0, -20.0);
    let (nx, ny) = (161, 161);
    let (w, xc) = (roller_w(a), roller_x(a));
    let z: Vec<f64> = (0..nx * ny)
        .map(|k| {
            let u = (x0 + (k % nx) as f64 * d - xc) / w;
            let b = (1.0 - u * u).max(0.0);
            a * b * b * b
        })
        .collect();
    Terrain::field(Vec3::new(x0, y0, 0.0), std::sync::Arc::new(HeightField::new(nx, ny, d, z)))
}

/// A cornice over a steep face (0029): flat snow to the lip `at` m ahead,
/// an 80° wall down `drop` m below it (a height field holds no overhang;
/// the skier leaves from the top, so only the lip and the landing count),
/// then a slope of `angle` (rad) down. Control heights every `d` m over
/// x −10…80 m, y −5…5 m: the spline rounds the lip over about 2d.
fn cornice(drop: f64, angle: f64, at: f64, d: f64) -> Terrain {
    use edge_core::snow::HeightField;
    let (x0, y0) = (-10.0, -5.0);
    let (nx, ny) = ((90.0 / d) as usize + 1, (10.0 / d) as usize + 1);
    let tw = det::tan(80f64.to_radians());
    let wall = drop / tw;
    let ta = det::tan(angle);
    let z: Vec<f64> = (0..nx * ny)
        .map(|k| {
            let x = x0 + (k % nx) as f64 * d;
            if x <= at { 0.0 } else if x <= at + wall { -(x - at) * tw } else { -drop - (x - at - wall) * ta }
        })
        .collect();
    Terrain::field(Vec3::new(x0, y0, 0.0), std::sync::Arc::new(HeightField::new(nx, ny, d, z)))
}

/// The roller's half-width w (m); a < 0 makes a dip of the same shape,
/// its floor's curvature 6|a|/w².
fn roller_w(a: f64) -> f64 {
    if a.abs() <= 0.2 {
        2.5
    } else if a.abs() <= 0.5 {
        3.0
    } else {
        8.0
    }
}

/// The roller's centre ahead of the launch (m): 4, or clear of a wide one.
fn roller_x(a: f64) -> f64 {
    let w = roller_w(a);
    if w > 3.0 { w + 2.0 } else { 4.0 }
}

fn scenarios() -> Vec<Sc> {
    let base = Sc { name: String::new(), snow: "stuben", v: 15.0, edge: 35.0, mode: Mode::Carve(0.5), slope: 0.0, fall: 0.0, wave: 0.0, roller: 0.0, load: 43.0, pair: 0.0, t: 0.0, cat: "", check: Check::None, rider: Rider::Carriage };
    let mut out = Vec::new();
    let mut add = |name: String, s: Sc| out.push(Sc { name, ..s });
    for v in [5.0, 10.0, 15.0, 20.0, 30.0, 45.0] {
        add(format!("carve v{v} e35 stuben"), Sc { v, ..base.clone() });
    }
    for edge in [15.0, 50.0, 65.0] {
        add(format!("carve v15 e{edge} stuben"), Sc { edge, ..base.clone() });
    }
    add("carve v30 e15 stuben".into(), Sc { v: 30.0, edge: 15.0, ..base.clone() });
    add("carve v20 e50 stuben load90".into(), Sc { v: 20.0, edge: 50.0, load: 90.0, ..base.clone() });
    for snow in ["soft", "groomed", "hard", "ice", "fsoft", "favg", "fhard"] {
        add(format!("carve v15 e35 {snow}"), Sc { snow, ..base.clone() });
    }
    add("carve v30 e50 hard".into(), Sc { v: 30.0, edge: 50.0, snow: "hard", ..base.clone() });
    add("carve v45 e35 ice".into(), Sc { v: 45.0, snow: "ice", ..base.clone() });
    for fall in [0.0, 90.0, 180.0, 270.0] {
        add(format!("slope25 fall{fall} carve v15 e35 stuben"), Sc { slope: 25.0, fall, ..base.clone() });
    }
    for (v, wave) in [(15.0, 5.0), (30.0, 5.0), (15.0, 15.0)] {
        add(format!("wave{wave} carve v{v} e35 stuben"), Sc { v, wave, ..base.clone() });
    }
    for (v, roller) in [(15.0, 150.0), (20.0, 400.0)] {
        add(format!("roller{roller} carve v{v} e35 stuben"), Sc { v, roller, ..base.clone() });
    }
    for slip in [5.0, 20.0, 45.0, 80.0] {
        add(format!("skid v10 slip{slip} e35 stuben"), Sc { v: 10.0, mode: Mode::Skid(-slip), ..base.clone() });
    }
    add("skid v30 slip30 e35 stuben".into(), Sc { v: 30.0, mode: Mode::Skid(-30.0), ..base.clone() });
    add("skid v45 slip30 e35 stuben".into(), Sc { v: 45.0, mode: Mode::Skid(-30.0), ..base.clone() });
    add("skid v10 slip30 e20 hard".into(), Sc { v: 10.0, edge: 20.0, snow: "hard", mode: Mode::Skid(-30.0), ..base.clone() });
    add("skid v10 slip30 e20 ice".into(), Sc { v: 10.0, edge: 20.0, snow: "ice", mode: Mode::Skid(-30.0), ..base.clone() });
    add("skid v10 slip30 e35 fsoft".into(), Sc { v: 10.0, snow: "fsoft", mode: Mode::Skid(-30.0), ..base.clone() });
    add("hold e35 stuben F-170".into(), Sc { v: 0.0, mode: Mode::Hold(-170.0), ..base.clone() });
    add("hold e35 ice F-170".into(), Sc { v: 0.0, snow: "ice", mode: Mode::Hold(-170.0), ..base.clone() });
    add("slope30 traverse hold e35 stuben".into(), Sc { v: 0.0, slope: 30.0, fall: -90.0, mode: Mode::Hold(0.0), cat: "4.03", check: Check::Hold(true), ..base.clone() });
    add("slope30 traverse hold e40 hard".into(), Sc { v: 0.0, edge: 40.0, snow: "hard", slope: 30.0, fall: -90.0, mode: Mode::Hold(0.0), cat: "4.03", check: Check::Hold(true), ..base.clone() });
    // Edged less than the slope is steep, the base tips downhill: a ski on
    // hard snow side-slips.
    add("slope30 sideslip e20 hard".into(), Sc { v: 0.0, edge: 20.0, snow: "hard", slope: 30.0, fall: -90.0, mode: Mode::Hold(0.0), cat: "4.04", check: Check::Hold(false), ..base.clone() });
    out
}

/// Free running (SET=free): gravity, the snow and the edge hold alone,
/// each run for its own time and read against the behaviour catalogue
/// (`Sc::cat`, `Check`; docs/behaviour.md): glides (3.01, 3.38, 4.12–4.15),
/// carves on the flat (3.11–3.12), hockey stops with the yaw held as a
/// skier holds the skis across (3.36, 9.03), a crest and a dip (10.05,
/// 10.06), and a standing ski on every snow (its sinkage against the snow
/// type's S7). Others are for the eye: a ski launched off its path, carves
/// that speed up, a free skid, a pair, a large air. The carriage is a rigid
/// 43 kg block per ski holding the edge angle to the snow: no legs, small
/// yaw inertia.
fn free_scenarios() -> Vec<Sc> {
    let base = Sc { name: String::new(), snow: "stuben", v: 10.0, edge: 0.0, mode: Mode::Free(0.0, false), slope: 15.0, fall: 0.0, wave: 0.0, roller: 0.0, load: 43.0, pair: 0.0, t: 4.0, cat: "", check: Check::None, rider: Rider::Carriage };
    let f = |name: &str, s: Sc| Sc { name: name.into(), ..s };
    let held = Mode::Free(-90.0, true);
    let brake = Sc { edge: 30.0, slope: 0.0, v: 15.0, mode: held, cat: "3.36", check: Check::Brake, ..base.clone() };
    let mut out = vec![
        f("free straight e0 slope15 v10 stuben", Sc { cat: "3.01", check: Check::Glide, ..base.clone() }),
        f("free straight slip5 e0 slope15 v10 stuben", Sc { mode: Mode::Free(-5.0, false), cat: "3.02", ..base.clone() }),
        f("free tail-first slip175 e0 slope15 v10 stuben", Sc { mode: Mode::Free(-175.0, false), fall: 180.0, cat: "3.38", check: Check::Glide, ..base.clone() }),
        f("free uphill stall e0 slope15 v10 stuben", Sc { fall: 180.0, t: 6.0, cat: "4.12 4.14", check: Check::Backslide, ..base.clone() }),
        f("free glide-out e0 v5 stuben", Sc { slope: 0.0, v: 5.0, t: 14.0, cat: "4.15", check: Check::GlideOut, ..base.clone() }),
    ];
    for e in [20.0, 35.0, 50.0] {
        out.push(f(&format!("free carve flat e{e} v8 stuben"), Sc { edge: e, slope: 0.0, v: 8.0, cat: if e < 45.0 { "3.11" } else { "3.12" }, check: Check::Radius, ..base.clone() }));
    }
    out.extend([
        f("free carve e35 slope20 v10 stuben", Sc { edge: 35.0, slope: 20.0, t: 5.0, cat: "7.23", ..base.clone() }),
        f("free carve traverse e35 slope20 v15 stuben", Sc { edge: 35.0, slope: 20.0, fall: -90.0, v: 15.0, ..base.clone() }),
        f("free pair carve e35 slope20 v10 stuben", Sc { edge: 35.0, slope: 20.0, pair: 0.25, t: 5.0, ..base.clone() }),
        f("free hockey-stop held slip90 e15 v15 stuben", Sc { edge: 15.0, t: 6.0, ..brake.clone() }),
        f("free hockey-stop held slip90 e30 v15 stuben", brake.clone()),
        f("free hockey-stop held slip90 e45 v15 stuben", Sc { edge: 45.0, ..brake.clone() }),
        f("free hockey-stop held slip90 e30 v15 fsoft", Sc { snow: "fsoft", ..brake.clone() }),
        f("free hockey-stop held slip90 e30 v15 ice", Sc { snow: "ice", t: 6.0, cat: "9.03", check: Check::Rate, ..brake.clone() }),
        f("free hockey-stop held slip90 e40 slope20 v20 hard", Sc { edge: 40.0, slope: 20.0, fall: -90.0, v: 20.0, snow: "hard", mode: held, ..base.clone() }),
        f("free hockey-stop slip90 e30 v15 stuben", Sc { edge: 30.0, slope: 0.0, v: 15.0, mode: Mode::Free(-90.0, false), ..base.clone() }),
        f("free skid slip45 e30 v15 stuben", Sc { edge: 30.0, slope: 0.0, v: 15.0, mode: Mode::Free(-45.0, false), ..base.clone() }),
        f("free roller150 straight e0 v6 stuben", Sc { slope: 0.0, v: 6.0, roller: 150.0, t: 2.5, cat: "10.05", check: Check::Crest, ..base.clone() }),
        f("free roller150 straight e0 v11 stuben", Sc { slope: 0.0, v: 11.0, roller: 150.0, t: 2.5, cat: "10.05", check: Check::Crest, ..base.clone() }),
        f("free dip1000 straight e0 v7 stuben", Sc { slope: 0.0, v: 7.0, roller: -1000.0, t: 3.0, cat: "10.06", check: Check::Crest, ..base.clone() }),
        f("free roller400 straight e0 v20 stuben", Sc { slope: 0.0, v: 20.0, roller: 400.0, t: 3.0, cat: "11.19", check: Check::Air, ..base.clone() }),
    ]);
    // Standing on each snow: its sinkage against the S7 band of the snow
    // type it stands for (docs/behaviour.md, "Snow presets").
    for (snow, code, lo, hi) in [("fsoft", "E3", 10.0, 30.0), ("soft", "E3", 10.0, 30.0), ("groomed", "E5", 2.0, 10.0), ("favg", "E4", 0.0, 10.0), ("stuben", "E4", 0.0, 10.0), ("fhard", "E4", 0.0, 10.0), ("hard", "E6", 0.0, 1.0), ("ice", "F2", 0.0, 1.0)] {
        out.push(f(&format!("free stand e0 {snow}"), Sc { snow, slope: 0.0, v: 0.0, t: 1.0, cat: "S7", check: Check::Sink(code, lo, hi), ..base.clone() }));
    }
    out
}

/// The skier on legs (0017), absorbing as an expert: free runs to read
/// against their carriage twins, and a jump.
/// What a run's obstacle contact did (ROCK, TREE).
#[derive(Default)]
struct ObsStat {
    first: Option<(f64, f64)>,
    last: (f64, f64),
    time: f64,
    peak: [f64; 3],
    friction: f64,
    depth: f64,
    impulse: f64,
    ground: f64,
}

/// ROCK and TREE (see the header): the obstacles and their contact.
fn obstacles(c: &mut Corner) -> Option<SystemId> {
    use edge_core::math::Mat3;
    use edge_core::obstacle::{Collider, Obstacle, ObstacleContact, ObstacleLaw, Shape, SkiSampling, chain};
    // Placed from the skis' middle at the start (the body leans off it).
    let nodes: Vec<usize> = skis(c).iter().flat_map(|(m, _)| m.bodies.iter().copied()).collect();
    let p = nodes.iter().fold(Vec3::ZERO, |a, &b| a + c.world.bodies[b].x) * (1.0 / nodes.len() as f64);
    if let Some(v) = envs("ROCK") {
        let (at, dy) = (v.get(3).copied().unwrap_or(2.0), v.get(4).copied().unwrap_or(0.0) * 1e-3);
        let (yaw, r) = (v.get(5).copied().unwrap_or(0.0).to_radians(), v.get(6).copied().unwrap_or(20.0) * 1e-3);
        let (x, y) = (p.x + at, p.y + dy);
        let top = c.world.snow.surface(x, y) + v[0] * 1e-3;
        let half = Vec3::new(0.5 * v[1] * 1e-3 - r, 0.5 * v[2] * 1e-3 - r, 0.5 - r);
        assert!(half.x > 0.0 && half.y > 0.0, "ROCK: length and width must exceed twice the rounding");
        let rot = Mat3::exp_rot(Vec3::new(0.0, 0.0, yaw));
        c.world.snow.obstacles.push(Obstacle::rock(Shape::RoundedBox { c: Vec3::new(x, y, top - 0.5), rot, half, r }));
    }
    // JAG=height,len[,at,width,size,tilt,seed] (mm; m; m ahead, 3; m
    // across, 1.2; mm, 60; degrees, 35; 1): a strip of jagged rock, blocks
    // of random size (0.5–1.5 × size across, 8 cm half-depth), yaw and tilt
    // (up to `tilt`), rounded 10 mm (twice the ski's sampling), the highest point of each scattered from
    // 0.4 to 1 × height above the snow, packed 1.2 to the strip's area.
    if let Some(v) = envs("JAG") {
        let (h, len) = (v[0] * 1e-3, v[1]);
        let (at, wid) = (v.get(2).copied().unwrap_or(3.0), v.get(3).copied().unwrap_or(1.2));
        let (size, tilt, seed) = (v.get(4).copied().unwrap_or(60.0) * 1e-3, v.get(5).copied().unwrap_or(35.0).to_radians(), v.get(6).copied().unwrap_or(1.0) as u64);
        let mut st = 0x9e37_79b9_7f4a_7c15u64 ^ seed.wrapping_mul(0xbf58_476d_1ce4_e5b9);
        let mut u = move || {
            st ^= st << 13;
            st ^= st >> 7;
            st ^= st << 17;
            (st >> 11) as f64 / (1u64 << 53) as f64
        };
        let r = 10e-3;
        let n = (1.2 * len * wid / (size * size)).ceil() as usize;
        for _ in 0..n {
            let (x, y) = (p.x + at + u() * len, p.y + (u() - 0.5) * wid);
            let half = Vec3::new(0.5 * size * (0.5 + u()) - r, 0.5 * size * (0.5 + u()) - r, 0.08 - r);
            let (az, ph, yaw) = (u() * std::f64::consts::TAU, u() * tilt, u() * std::f64::consts::TAU);
            let rot = Mat3::exp_rot(Vec3::new(ph * edge_core::math::det::cos(az), ph * edge_core::math::det::sin(az), 0.0)).mul(&Mat3::exp_rot(Vec3::new(0.0, 0.0, yaw)));
            // The highest point of the rotated box, above its centre.
            let up = (0..3).map(|i| rot.m[2][i].abs() * [half.x, half.y, half.z][i]).sum::<f64>() + r;
            let top = c.world.snow.surface(x, y) + h * (0.4 + 0.6 * u());
            c.world.snow.obstacles.push(Obstacle::rock(Shape::RoundedBox { c: Vec3::new(x, y, top - up), rot, half, r }));
        }
    }
    // Park features (0029). RAIL=radius,len,height[,at,dy,yaw,height2]
    // (mm; m; mm of its top above the snow; m along its axis from the skis'
    // middle to its near end, 0.3; mm across, 0; degrees from +x, 0; mm at
    // its far end, the same): a round steel rail, rising if height2 > height
    // (a ride-on rail starts below the snow). BOX=len,width,height[,at,dy,steel] (m; m; mm; m ahead to its
    // near end, 2; mm across, 0; 1 for a steel top): a box, polyethylene
    // topped, rounded 10 mm.
    if let Some(v) = envs("RAIL") {
        let (r, len, h) = (v[0] * 1e-3, v[1], v[2] * 1e-3);
        let (at, dy, yaw) = (v.get(3).copied().unwrap_or(0.3), v.get(4).copied().unwrap_or(0.0) * 1e-3, v.get(5).copied().unwrap_or(0.0).to_radians());
        let (u, w) = (Vec3::new(edge_core::math::det::cos(yaw), edge_core::math::det::sin(yaw), 0.0), Vec3::new(-edge_core::math::det::sin(yaw), edge_core::math::det::cos(yaw), 0.0));
        let h2 = v.get(6).copied().map_or(h, |x| x * 1e-3);
        let (a, b) = (p + u * (at + r) + w * dy, p + u * (at + len - r) + w * dy);
        let (za, zb) = (c.world.snow.surface(a.x, a.y) + h - r, c.world.snow.surface(b.x, b.y) + h2 - r);
        c.world.snow.obstacles.push(Obstacle::rail(Vec3::new(a.x, a.y, za), Vec3::new(b.x, b.y, zb), r));
    }
    if let Some(v) = envs("BOX") {
        let (len, wid, h) = (v[0], v[1], v[2] * 1e-3);
        let (at, dy, steel) = (v.get(3).copied().unwrap_or(2.0), v.get(4).copied().unwrap_or(0.0) * 1e-3, v.get(5).copied().unwrap_or(0.0) > 0.0);
        let (x, y) = (p.x + at + 0.5 * len, p.y + dy);
        let r = 10e-3;
        let sh = Shape::RoundedBox { c: Vec3::new(x, y, c.world.snow.surface(x, y) + h - 0.25), rot: Mat3::identity(), half: Vec3::new(0.5 * len - r, 0.5 * wid - r, 0.25 - r), r };
        c.world.snow.obstacles.push(if steel { Obstacle::steel(sh) } else { Obstacle::park_box(sh) });
    }
    if let Some(v) = envs("TREE") {
        let (x, y) = (p.x + v.get(1).copied().unwrap_or(4.0), p.y + v.get(2).copied().unwrap_or(0.0) * 1e-3);
        c.world.snow.obstacles.push(Obstacle::tree(Vec3::new(x, y, c.world.snow.surface(x, y) - 0.5), 10.0, v[0] * 1e-3));
    }
    // The snow's depth over rock (0028): COVER=mm everywhere (2 m without
    // it), BAND=depth,at,len[,width,dy] (mm; m ahead of the skis' middle,
    // 3; m along the run, 1; m across, 20; mm to the left, 0) a strip of
    // that depth on it, 0 for bare rock. Depth along the surface normal.
    let deep = env("COVER").map(|d| d * 1e-3);
    let band = envs("BAND");
    if deep.is_some() || band.is_some() {
        let d0 = deep.unwrap_or(2.0);
        c.world.snow.cover = Some(match band {
            None => edge_core::snow::cover::Cover::uniform(d0),
            Some(v) => {
                let (at, len) = (v.get(1).copied().unwrap_or(3.0), v.get(2).copied().unwrap_or(1.0));
                let (wid, dy) = (v.get(3).copied().unwrap_or(20.0), v.get(4).copied().unwrap_or(0.0) * 1e-3);
                // A field 0.1 m apart from 5 m behind to 120 m ahead and
                // 15 m either side (flat from its edge beyond).
                let sp = 0.1;
                let (x0, y0) = (p.x - 5.0, p.y - 15.0);
                let (nx, ny) = (1251, 301);
                let z = (0..nx * ny).map(|k| {
                    let (x, y) = (x0 + (k % nx) as f64 * sp, y0 + (k / nx) as f64 * sp);
                    let inside = x >= p.x + at && x < p.x + at + len && (y - p.y - dy).abs() < 0.5 * wid;
                    if inside { v[0] * 1e-3 } else { d0 }
                });
                edge_core::snow::cover::Cover::new([x0, y0], std::sync::Arc::new(edge_core::snow::HeightField::new(nx, ny, sp, z.collect())))
            }
        });
    }
    if c.world.snow.obstacles.is_empty() && c.world.snow.cover.is_none() {
        return None;
    }
    let mut oc = ObstacleContact::new("obstacles", ObstacleLaw::default());
    for (ski, _) in skis(c) {
        oc.add_ski(ski, SkiSampling::default());
    }
    if c.legs.is_some() {
        // The body from the hips (15 cm below its centre) to the head; each
        // boot with its shank (the boot's mass holds boot, foot and shank).
        oc.add_body("body", c.carriage, chain(-0.15, 0.65, 0.15, 5), BODY_K, BODY_ALPHA);
        for &b in &c.boots.clone() {
            oc.add_body("boot", b, chain(0.0, 0.30, 0.07, 3).into_iter().chain([Collider { centre: Vec3::new(0.08, 0.0, -0.02), r: 0.06 }]).collect(), BODY_K, BODY_ALPHA);
        }
    }
    Some(c.world.add_system(Box::new(oc)))
}

/// SNOWMAP=name,at[,len,width,dy] (0028 stage 2): another snow (a preset
/// name) from `at` m ahead of the skis' middle, `len` m along the run (to
/// the end), `width` m across (all of it), `dy` mm to the left (0), on a
/// class grid 0.5 m apart (nearest node: the edge falls half way between
/// nodes). The world's own snow everywhere else.
fn snow_map(c: &mut Corner) {
    let Ok(spec) = std::env::var("SNOWMAP") else { return };
    let mut it = spec.split(',');
    let name = it.next().expect("SNOWMAP: a snow");
    let v: Vec<f64> = it.map(|x| x.parse().expect("SNOWMAP: numbers after the snow")).collect();
    let (at, len) = (v.first().copied().unwrap_or(3.0), v.get(1).copied().unwrap_or(1.0e4));
    let (wid, dy) = (v.get(2).copied().unwrap_or(1.0e4), v.get(3).copied().unwrap_or(0.0) * 1e-3);
    let nodes: Vec<usize> = skis(c).iter().flat_map(|(m, _)| m.bodies.iter().copied()).collect();
    let p = nodes.iter().fold(Vec3::ZERO, |a, &b| a + c.world.bodies[b].x) * (1.0 / nodes.len() as f64);
    let (sp, x0, y0, nx, ny) = (0.5, p.x - 10.0, p.y - 25.0, 321, 101);
    let class = (0..nx * ny).map(|k| {
        let (x, y) = (x0 + (k % nx) as f64 * sp, y0 + (k / nx) as f64 * sp);
        u8::from(x >= p.x + at && x < p.x + at + len && (y - p.y - dy).abs() < 0.5 * wid)
    });
    let slope = c.world.snow.terrain.max_slope();
    c.world.snow.set_map(edge_core::snow::cover::SnowMap::new([x0, y0], sp, nx, ny, class.collect(), vec![snowpack(name)]), slope);
    println!("  snow map: {name} on a {} mm grid (the world's {} mm)", c.world.snow.grids[0].cell() * 1e3, c.world.snow.columns.cell() * 1e3);
}

/// A state, or a ramp from it to a second state (b, at, len).
type StateSpec = (State, Option<(State, f64, f64)>);

/// STATE=a[;b;at;len] (0030): a state `hv,d,rho,mub,mut` (H_V N/mm³, the
/// top's depth cm, its density kg/m³, the base's and the top's μ_k) or a
/// name ("stuben": 0.67,0,100,0.04,0.06; "new10": new snow 10 cm at
/// 100 kg/m³ over Stuben, 0.67,10,100,0.04,0.06; "ice", "soft"); with `b`,
/// a ramp from `a` to `b` starting `at` m ahead of the skis' middle (3) over
/// `len` m (20).
fn state_spec() -> Option<StateSpec> {
    let spec = std::env::var("STATE").ok()?;
    let one = |t: &str| -> State {
        let st = |hv: f64, d: f64, rho: f64, mub: f64, mut_: f64| State { hv: hv * 1e9, depth: d * 1e-2, density: rho, mu_base: mub, mu_top: mut_ };
        match t.trim() {
            "stuben" => st(0.670, 0.0, 100.0, 0.04, 0.06),
            "new10" => st(0.670, 10.0, 100.0, 0.04, 0.06),
            "ice" => st(90.0, 0.0, 100.0, 0.04, 0.06),
            "soft" => st(0.2, 0.0, 100.0, 0.04, 0.06),
            v => {
                let n: Vec<f64> = v.split(',').map(|x| x.trim().parse().expect("STATE: hv,d,rho,mub,mut")).collect();
                st(n[0], n[1], n[2], n[3], n[4])
            }
        }
    };
    let parts: Vec<&str> = spec.split(';').collect();
    let a = one(parts[0]);
    let b = parts.get(1).map(|t| (one(t), parts.get(2).map_or(3.0, |v| v.trim().parse().expect("STATE: at")), parts.get(3).map_or(20.0, |v| v.trim().parse().expect("STATE: len"))));
    Some((a, b))
}

/// The hardest state STATE holds anywhere (0030): it sets the cell and the step.
fn state_hardest(spec: &StateSpec) -> State {
    match spec.1 {
        None => spec.0,
        Some((b, ..)) => State { hv: spec.0.hv.max(b.hv), depth: spec.0.depth.min(b.depth), density: spec.0.density.max(b.density), ..spec.0 },
    }
}

/// Put STATE's fields on the world (0030), each on a grid 0.5 m apart: the
/// firmness ramps on its log scale, the rest linearly.
fn state_fields(c: &mut Corner, spec: &StateSpec) {
    use edge_core::snow::state::{Carry, Field, StateFields, firmness_of};
    let nodes: Vec<usize> = skis(c).iter().flat_map(|(m, _)| m.bodies.iter().copied()).collect();
    let p = nodes.iter().fold(Vec3::ZERO, |a, &b| a + c.world.bodies[b].x) * (1.0 / nodes.len() as f64);
    let (sp, x0, y0, nx, ny) = (0.5, p.x - 10.0, p.y - 25.0, 321, 101);
    let field = |f: &dyn Fn(&State) -> f64| -> Field {
        match spec.1 {
            None => Field::uniform(f(&spec.0)),
            Some((b, at, len)) => {
                let (fa, fb) = (f(&spec.0), f(&b));
                let z = (0..nx * ny).map(|k| {
                    let x = x0 + (k % nx) as f64 * sp - p.x;
                    let u = ((x - at) / len).clamp(0.0, 1.0);
                    if u == 0.0 { fa } else if u == 1.0 { fb } else { fa + (fb - fa) * u }
                });
                Field::new([x0, y0], std::sync::Arc::new(edge_core::snow::HeightField::new(nx, ny, sp, z.collect())))
            }
        }
    };
    let mut fields = StateFields::new(field(&|s| firmness_of(s.hv)), field(&|s| s.depth), field(&|s| s.density), field(&|s| s.mu_base), field(&|s| s.mu_top));
    if std::env::var("STATE_CARRY").as_deref() == Ok("max") {
        fields.carry = Carry::Max;
    }
    fields.bands = std::env::var("STATE_BANDS").as_deref() != Ok("0");
    let slope = c.world.snow.terrain.max_slope();
    c.world.snow.set_state(fields, slope);
    let cells: Vec<String> = std::iter::once(&c.world.snow.columns).chain(&c.world.snow.grids).map(|g| format!("{:.3}", g.cell() * 1e3)).collect();
    println!("  snow state: {} (bands {} mm, carry {})", std::env::var("STATE").unwrap_or_default(), cells.join(", "), if c.world.snow.state.as_ref().is_some_and(|f| f.carry == Carry::Max) { "max" } else { "mean" });
}

/// A snow with a top at the least depth TOP gives it (0028, two layers); the
/// snow itself without a top or without TOP.
fn top_thinnest(pack: &Snowpack) -> Snowpack {
    match envs("TOP") {
        Some(v) if pack.top.is_some() => pack.at_depth(v.iter().take(2).fold(f64::INFINITY, |m, &d| m.min(d)) * 1e-2),
        _ => pack.clone(),
    }
}

/// TOP=d0[,d1,at,len] (cm; 0028, two layers): the depth of a snow's top layer
/// ("topice", "topstuben"): d0 everywhere, or d0 to `at` m ahead of the
/// skis' middle and from there in a straight ramp to d1 over `len` m (5),
/// d1 beyond, on a field 0.1 m apart.
fn top_depth(c: &mut Corner) {
    let Some(v) = envs("TOP") else { return };
    let d0 = v[0] * 1e-2;
    c.world.snow.top_depth = Some(match v.get(1) {
        None => edge_core::snow::cover::Cover::uniform(d0),
        Some(&d1) => {
            let d1 = d1 * 1e-2;
            let (at, len) = (v.get(2).copied().unwrap_or(3.0), v.get(3).copied().unwrap_or(5.0));
            let nodes: Vec<usize> = skis(c).iter().flat_map(|(m, _)| m.bodies.iter().copied()).collect();
            let p = nodes.iter().fold(Vec3::ZERO, |a, &b| a + c.world.bodies[b].x) * (1.0 / nodes.len() as f64);
            let (sp, x0, y0, nx, ny) = (0.1, p.x - 5.0, p.y - 15.0, 1251, 301);
            let z = (0..nx * ny).map(|k| {
                let x = x0 + (k % nx) as f64 * sp - p.x;
                d0 + (d1 - d0) * ((x - at) / len).clamp(0.0, 1.0)
            });
            edge_core::snow::cover::Cover::new([x0, y0], std::sync::Arc::new(edge_core::snow::HeightField::new(nx, ny, sp, z.collect())))
        }
    });
    println!("  top depth: {}", std::env::var("TOP").unwrap_or_default());
}

/// A skier's body against rigid obstacles, per collider sphere: stiffness
/// (N/m) and Hunt–Crossley damping (s/m). Estimates (0027).
const BODY_K: f64 = 5.0e4;
const BODY_ALPHA: f64 = 0.5;

fn skier_scenarios() -> Vec<Sc> {
    let base = Sc { name: String::new(), snow: "stuben", v: 10.0, edge: 0.0, mode: Mode::Free(0.0, false), slope: 15.0, fall: 0.0, wave: 0.0, roller: 0.0, load: 43.0, pair: 0.25, t: 4.0, cat: "", check: Check::None, rider: Rider::Legs(LegMode::Absorb) };
    let f = |name: &str, s: Sc| Sc { name: name.into(), ..s };
    vec![
        f("skier straight e0 slope15 v10 stuben", Sc { cat: "3.01", check: Check::Glide, ..base.clone() }),
        f("skier stand e0 stuben", Sc { slope: 0.0, v: 0.0, t: 1.0, cat: "S7", check: Check::Sink("E4", 0.0, 10.0), ..base.clone() }),
        f("skier carve flat e35 v8 stuben", Sc { edge: 35.0, slope: 0.0, v: 8.0, cat: "3.11", check: Check::Radius, ..base.clone() }),
        f("skier hockey-stop held slip90 e30 v15 stuben", Sc { edge: 30.0, slope: 0.0, v: 15.0, mode: Mode::Free(-90.0, true), cat: "3.36", check: Check::Brake, ..base.clone() }),
        f("skier roller150 straight e0 v6 stuben", Sc { slope: 0.0, v: 6.0, roller: 150.0, t: 2.5, cat: "10.05", check: Check::Crest, ..base.clone() }),
        f("skier roller150 straight e0 v11 stuben", Sc { slope: 0.0, v: 11.0, roller: 150.0, t: 2.5, cat: "10.05", check: Check::Crest, ..base.clone() }),
        f("skier dip1000 straight e0 v7 stuben", Sc { slope: 0.0, v: 7.0, roller: -1000.0, t: 3.0, cat: "10.06", check: Check::Crest, ..base.clone() }),
        f("skier roller400 straight e0 v20 stuben", Sc { slope: 0.0, v: 20.0, roller: 400.0, t: 3.0, cat: "11.13 11.19", check: Check::Air, ..base.clone() }),
        f("skier stiff roller400 straight e0 v20 stuben", Sc { slope: 0.0, v: 20.0, roller: 400.0, t: 3.0, cat: "11.19", check: Check::Air, rider: Rider::Legs(LegMode::Stiff), ..base.clone() }),
        f("skier jump flat e0 v10 stuben", Sc { slope: 0.0, t: 3.0, rider: Rider::Jump(1.0), ..base.clone() }),
    ]
}

/// RECORD: rings per recorded station (6 cm at the default ring spacing).
const REC_GROUP: usize = 6;

/// The skis of `c` with their contacts.
fn skis(c: &Corner) -> Vec<(&SkiModel, SystemId)> {
    std::iter::once((&c.ski, c.contact)).chain(c.second.as_ref().map(|(s, id)| (s, *id))).collect()
}

/// RECORD: one frame (f32): t, the carriage's position, orientation
/// (w, x, y, z) and velocity; then per ski, per group of REC_GROUP rings,
/// the middle ring's pose (position, orientation), the group's load (N),
/// its load-weighted pressure centroid and its largest sinkage (m); then,
/// with a skier, per leg the hip and the ankle (the carriage pose is then
/// the skier's body).
fn record(c: &Corner, out: &mut Vec<f32>) {
    let o = c.world.origin;
    let b = &c.world.bodies[c.carriage];
    let (p, q) = (o + b.x, Quat::from_mat(&b.rot()));
    out.extend([c.world.t, p.x, p.y, p.z, q.w, q.x, q.y, q.z, b.v.x, b.v.y, b.v.z].map(|v| v as f32));
    let states = c.world.states();
    for (ski, id) in skis(c) {
        let cc = c.world.system::<ColumnContact>(id);
        let (st, rep) = (cc.stations(), cc.reports());
        for g in (0..st.len()).step_by(REC_GROUP) {
            let k = (g + REC_GROUP / 2).min(st.len() - 1);
            let (pk, rk) = st[k].pose(&states[ski.bodies[st[k].node]], &states[ski.bodies[st[k].node + 1]]);
            let (pk, qk) = (o + pk, Quat::from_mat(&rk));
            let r = &rep[g.min(rep.len())..(g + REC_GROUP).min(rep.len())];
            let load: f64 = r.iter().map(|r| r.load).sum();
            let cen = if load > 0.0 { o + r.iter().fold(Vec3::ZERO, |a, r| a + r.centroid * r.load) * (1.0 / load) } else { Vec3::ZERO };
            let sink = r.iter().fold(0.0f64, |a, r| a.max(r.max_sinkage));
            out.extend([pk.x, pk.y, pk.z, qk.w, qk.x, qk.y, qk.z, load, cen.x, cen.y, cen.z, sink].map(|v| v as f32));
        }
    }
    // A skier: per leg, the hip and the ankle.
    if let Some(id) = c.legs {
        for leg in &c.world.system::<Legs>(id).legs {
            let (hp, an) = leg.ends(&states[leg.body], &states[leg.boot]);
            let (hp, an) = (o + hp, o + an);
            out.extend([hp.x, hp.y, hp.z, an.x, an.y, an.z].map(|v| v as f32));
        }
    }
}

/// RECORD: the scenario's static part as JSON (per ski, per recorded
/// station: s and the section's y and z extent), the terrain sampled over
/// the path's plan bounds `lo`, `hi` (± 10 m), and `bin`'s frames written
/// to `dir/<slug>.bin` after the frames as f32 heights, row by row.
fn record_finish(c: &Corner, dir: &str, slug: &str, mut bin: Vec<f32>, frame_len: usize, lo: [f64; 2], hi: [f64; 2]) -> String {
    let frames = bin.len() / frame_len.max(1);
    let mut skis_json = Vec::new();
    for (_, id) in skis(c) {
        let cc = c.world.system::<ColumnContact>(id);
        let (st, se) = (cc.stations(), cc.sections());
        let rows: Vec<String> = (0..st.len())
            .step_by(REC_GROUP)
            .map(|g| {
                let k = (g + REC_GROUP / 2).min(st.len() - 1);
                let v = &se[k].verts;
                let (y0, y1) = v.iter().fold((f64::MAX, f64::MIN), |a, p| (a.0.min(p[0]), a.1.max(p[0])));
                let (z0, z1) = v.iter().fold((f64::MAX, f64::MIN), |a, p| (a.0.min(p[1]), a.1.max(p[1])));
                format!("[{:.4},{:.5},{:.5},{:.5},{:.5}]", st[k].s, y0, y1, z0, z1)
            })
            .collect();
        skis_json.push(format!("[{}]", rows.join(",")));
    }
    let (x0, y0) = (lo[0] - 10.0, lo[1] - 10.0);
    let (w, h) = (hi[0] - lo[0] + 20.0, hi[1] - lo[1] + 20.0);
    let d = (w * h / 40000.0).sqrt().max(0.25);
    let (nx, ny) = ((w / d).ceil() as usize + 1, (h / d).ceil() as usize + 1);
    let o = c.world.origin;
    for j in 0..ny {
        for i in 0..nx {
            let (x, y) = (x0 + i as f64 * d, y0 + j as f64 * d);
            bin.push((o.z + c.world.snow.terrain.height(x - o.x, y - o.y)) as f32);
        }
    }
    let bytes: Vec<u8> = bin.iter().flat_map(|v| v.to_le_bytes()).collect();
    std::fs::write(format!("{dir}/{slug}.bin"), bytes).expect("RECORD: write");
    let g = c.world.gravity;
    format!(
        "\"file\":\"{slug}.bin\",\"frames\":{frames},\"frame_len\":{frame_len},\"gravity\":[{:.5},{:.5},{:.5}],\"mass\":{:.3},\"skis\":[{}],\"legs\":{},\"grid\":{{\"x0\":{x0:.3},\"y0\":{y0:.3},\"d\":{d:.4},\"nx\":{nx},\"ny\":{ny}}}",
        g.x,
        g.y,
        g.z,
        c.world.bodies[c.carriage].mass + c.boots.iter().map(|&b| c.world.bodies[b].mass).sum::<f64>(),
        skis_json.join(","),
        c.legs.map_or(0, |id| c.world.system::<Legs>(id).legs.len())
    )
}

fn slug(name: &str) -> String {
    let s: String = name.chars().map(|ch| if ch.is_ascii_alphanumeric() { ch.to_ascii_lowercase() } else { '-' }).collect();
    s.split('-').filter(|p| !p.is_empty()).collect::<Vec<_>>().join("-")
}

struct Out {
    steps: usize,
    sim: f64,
    wall: f64,
    worst_frame: f64,
    iters: f64,
    line: f64,
    retries: usize,
    failed: Option<String>,
    behaviour: String,
    flag: bool,
    /// RECORD: the scenario's JSON fields (`record_finish`).
    rec: Option<String>,
    /// The catalogue check: what it expects, what was measured, and
    /// whether that passes; `val` the reading the set checks compare.
    check: Option<(String, String, bool)>,
    val: f64,
}

/// The snow's load on all the skis (N).
fn snow_load(c: &Corner) -> f64 {
    skis(c).iter().map(|(_, id)| c.world.system::<ColumnContact>(*id).reports().iter().map(|r| r.load).sum::<f64>()).sum()
}

/// The deepest sinkage under any ski (m).
fn deepest(c: &Corner) -> f64 {
    skis(c).iter().flat_map(|(_, id)| c.world.system::<ColumnContact>(*id).reports().iter().map(|r| r.max_sinkage)).fold(0.0, f64::max)
}

/// Least-squares slope of y over t for the samples with t in [ta, tb].
fn fit_slope(s: &[(f64, f64)], ta: f64, tb: f64) -> f64 {
    let w: Vec<&(f64, f64)> = s.iter().filter(|p| p.0 >= ta && p.0 <= tb).collect();
    let n = w.len() as f64;
    if n < 3.0 {
        return f64::NAN;
    }
    let (mt, my) = (w.iter().map(|p| p.0).sum::<f64>() / n, w.iter().map(|p| p.1).sum::<f64>() / n);
    let (sty, stt) = w.iter().fold((0.0, 0.0), |a, p| (a.0 + (p.0 - mt) * (p.1 - my), a.1 + (p.0 - mt) * (p.0 - mt)));
    sty / stt
}

fn run(sc: &Sc, t_run: f64) -> Out {
    // V (m/s) overrides the scenario's speed (the time step stays its own).
    let h_speed: f64 = if sc.v > 20.0 { 1e-3 } else { 2e-3 };
    let sc = &Sc { v: env("V").unwrap_or(sc.v), edge: env("EDGE").unwrap_or(sc.edge), slope: env("SLOPE").unwrap_or(sc.slope), load: env("LOAD").unwrap_or(sc.load), mode: match (sc.mode, env("DEMAND")) { (Mode::Carve(_), Some(k)) => Mode::Carve(k), (m, _) => m }, ..sc.clone() };
    let ski = {
        // ERAD (µm): the edge radius, for the edge-sharpness study (0010).
        let mut d = mossner_ski("gs");
        if let Some(r) = env("ERAD") {
            d.edge.radius = r * 1e-6;
        }
        d
    };
    // SNOW (a preset name) or HV (N/mm³: a Mössner snow) overrides the
    // scenario's snow, for the cell calibration (0010).
    let pack = match (std::env::var("SNOW"), env("HV")) {
        (_, Some(hv)) => Snowpack::mossner("H_V", hv * 1e9),
        (Ok(k), None) => snowpack(&k),
        _ => snowpack(sc.snow),
    };
    // KI: the reload's instantaneous ratio (decision 0019; 1 is 0010's
    // age-free law).
    let mut pack = pack;
    if let Some(k) = env("KI") {
        pack.reload_instant = k;
    }
    // SERIES=0: the age rule (0019) in place of Theile's series element
    // per column (decision 0022); SERIES=1 the element.
    if let Ok(v) = std::env::var("SERIES") {
        pack.series = v != "0";
    }
    // MUC, MUK: the crushing friction μ_c and the base's kinetic friction
    // (diagnostics: which term drives a cycle).
    if let Some(m) = env("MUC") {
        pack.mu_crush = m;
    }
    if let Some(m) = env("MUK") {
        (pack.mu_kinetic, pack.mu_static) = (m, pack.mu_static.max(m));
    }
    // The step: 1 ms above 20 m/s, and no longer than the snow and edge
    // resolve (`Snowpack::step_limit`, 0010).
    // And split a step wherever the solve strays more than STRAY (κ; 4,
    // 0: never) contact widths from its guess (`World::max_stray`).
    // A top whose depth varies (TOP, 0028, two layers): the step, cell and
    // stray its thinnest place needs.
    // STATE (0030): the step, cell and stray of the hardest state anywhere.
    let state = state_spec();
    let thin = match &state {
        Some(sp) => edge_core::snow::state::law(&state_hardest(sp), &pack, None),
        None => top_thinnest(&pack),
    };
    let stray = Some(env("STRAY").unwrap_or(STRAY_WIDTHS)).filter(|&k| k > 0.0).map(|k| k * thin.contact_width(ski.edge.radius, sc.edge.to_radians()));
    let mut h_snow = thin.step_limit(ski.edge.radius, sc.edge.to_radians());
    // SNOWMAP: the step its other snow needs too (0028).
    if let Some(name) = std::env::var("SNOWMAP").ok().and_then(|v| v.split(',').next().map(String::from)) {
        h_snow = h_snow.min(snowpack(&name).step_limit(ski.edge.radius, sc.edge.to_radians()));
    }
    let h = env("H").map_or(h_speed.min(h_snow), |x| x * 1e-3);
    let spec = CornerSpec {
        ski,
        pack,
        load: sc.load,
        edge_angle: -sc.edge.to_radians(),
        pitch_kr: 0.0,
        h,
        disc: Discretization::default(),
        columns: ColumnSettings { ring_spacing: env("RING").map_or(0.01, |r| r * 1e-3), round: env("ROUND").map_or(edge_core::ski::COLUMN_ROUND, |r| r * 1e-6), crease_filter: env("FILTER").unwrap_or(0.0), filter_depth: std::env::var("FDEPTH").is_ok(), inertia: std::env::var("INERTIA").as_deref() != Ok("0"), coarse: env("COARSE").map_or(ColumnSettings::default().coarse, |k| k as u8), coarse_res: env("COARSE_N").unwrap_or(ColumnSettings::default().coarse_res), slope_frame: env("NORMAL").is_none_or(|v| v != 0.0), ..ColumnSettings::default() },
    };
    // Two skis (stance m apart) on a carriage of twice the load: the side
    // force doubles with it.
    let pair = env("PAIR").or(Some(sc.pair).filter(|&p| p > 0.0));
    let rider = match std::env::var("SKIER").as_deref() {
        Ok("absorb") => Rider::Legs(LegMode::Absorb),
        Ok("stiff") => Rider::Legs(LegMode::Stiff),
        Ok("tuck") => Rider::Legs(LegMode::Tuck),
        Ok("balance") => Rider::Balanced(LegMode::Absorb),
        _ => sc.rider,
    };
    // A balanced skier is built leaning as a carve at the launch speed
    // needs (tan φ = v²/(g·R), R = R_sc cos θ); its edge beyond is angulation.
    let g_slope = 9.81 * det::cos(sc.slope.to_radians());
    let r_sc = edge_core::ski::SkiProfile::new(spec.ski.clone()).sidecut_radius();
    let lean = match (rider, sc.mode) {
        (Rider::Balanced(_), Mode::Free(..)) if sc.edge > 0.0 => -det::atan(sc.v * sc.v / (g_slope * r_sc * det::cos(sc.edge.to_radians()))),
        (Rider::Balanced(_), _) => 0.0,
        _ => spec.edge_angle,
    };
    let pair = if rider == Rider::Carriage { pair } else { Some(pair.unwrap_or(0.25)) };
    let mut c = match (rider, pair) {
        (Rider::Carriage, Some(st)) => Corner::build_pair(&spec, st),
        (Rider::Carriage, None) => Corner::build(&spec),
        (_, st) => Corner::build_skier(&spec, st.unwrap_or(0.0), &SkierSpec { lean: Some(lean), drag: std::env::var("DRAG").as_deref() != Ok("0"), ..SkierSpec::default() }),
    };
    let nski = if pair.is_some() { 2.0 } else { 1.0 };
    if sc.wave > 0.0 {
        let a = sc.wave * 1e-3;
        let k1 = std::f64::consts::TAU / 4.0;
        let k2 = std::f64::consts::TAU / 2.3;
        let (s, co) = (det::sin(40f64.to_radians()), det::cos(40f64.to_radians()));
        let waves = vec![Wave { amplitude: a, kx: 0.0, ky: k1, phase: 0.0 }, Wave { amplitude: 0.3 * a, kx: k2 * co, ky: k2 * s, phase: 0.0 }];
        c.world.snow.terrain = Terrain::slope(Vec3::ZERO, 0.0, waves);
        // Start clear of the highest crest; the settle lets it down.
        for b in c.world.bodies.iter_mut() {
            b.x.z += 1.5 * a;
        }
    }
    if sc.roller != 0.0 {
        c.world.snow.terrain = roller(sc.roller * 1e-3);
    }
    // CORNICE=drop,angle[,at,spacing] (m, degrees, m ahead: 4, m between
    // control heights: 0.1, which rounds the lip over about 2×): a lip over a steep
    // face (`cornice`), on level snow (SLOPE=0).
    let corn = envs("CORNICE");
    if let Some(v) = &corn {
        c.world.snow.terrain = cornice(v[0], v[1].to_radians(), v.get(2).copied().unwrap_or(4.0), v.get(3).copied().unwrap_or(0.1));
    }
    // A lateral offset (µm) of the whole rig against the column grid: at
    // launch the ski lies along the grid's rows, so this probes how its
    // edge line meets the cells.
    if let Some(dy) = env("DY") {
        for b in c.world.bodies.iter_mut() {
            b.x.y += dy * 1e-6;
        }
    }
    // The whole rig moved (m) from the world origin, on flat terrain: the
    // results should not depend on where the skier is, nor the cost.
    if let Some(o) = env("ORIGIN") {
        assert!(sc.wave == 0.0 && sc.roller == 0.0, "ORIGIN on flat terrain only");
        for b in c.world.bodies.iter_mut() {
            b.x.x += o;
            b.x.y += o;
        }
    }
    if let Some(r) = env("RECENTRE") {
        c.world.recentre = Some(r);
    }
    if let Some(cell) = env("CELL") {
        c.world.snow.columns = Columns::new(cell * 1e-3);
    } else {
        // A cornice's wall holds no snow anyone skis: its landing slope
        // sets the cell (0024 stage 4).
        let steepest = corn.as_ref().map_or(c.world.snow.terrain.max_slope(), |v| v[1].to_radians());
        let cell = match &state {
            Some(sp) => edge_core::snow::state::law(&state_hardest(sp), &c.world.snow.pack, None).plan_cell(steepest),
            None => top_thinnest(&c.world.snow.pack).plan_cell(steepest),
        };
        c.world.snow.columns = Columns::new(cell);
    }
    snow_map(&mut c);
    top_depth(&mut c);
    if let Some(sp) = &state {
        state_fields(&mut c, sp);
    }
    // An old track across the path (the coarse blocks' memory test, 0024):
    // a band 70 mm wide of memory TRACK mm deep, at 30° to the launch
    // heading (+x), crossing the line TRACK_AT m (1.2) ahead of the body,
    // inside the memory's reach so that the first commit keeps it.
    if let Some(d) = env("TRACK") {
        let p = c.world.bodies[0].x;
        let (cx, cy) = (p.x + env("TRACK_AT").unwrap_or(1.2), p.y);
        let (s, co) = (det::sin(30f64.to_radians()), det::cos(30f64.to_radians()));
        let cols = &mut c.world.snow.columns;
        let cell = cols.cell();
        let (half_w, half_l) = (0.035, 0.5);
        let r = half_l + half_w;
        let (i0, i1) = (((cx - r) / cell).floor() as i64, ((cx + r) / cell).ceil() as i64);
        let (j0, j1) = (((cy - r) / cell).floor() as i64, ((cy + r) / cell).ceil() as i64);
        for j in j0..=j1 {
            for i in i0..=i1 {
                let (x, y) = ((i as f64 + 0.5) * cell - cx, (j as f64 + 0.5) * cell - cy);
                // Along the band and across it.
                let (a, b) = (x * co + y * s, -x * s + y * co);
                if a.abs() <= half_l && b.abs() <= half_w {
                    cols.raise(i, j, d * 1e-3);
                }
            }
        }
    }
    // Surface relief (0025), in the pack's own snow: CORD=pitch,height[,angle]
    // (mm, mm valley to crest, deg of the ridges from the launch heading,
    // 0: along it), a crest through the body's start; LINE=width,height,
    // angle[,at,dy] (mm, mm with < 0 a groove, deg from the launch heading,
    // m ahead of the body, 1.2; mm to the left of its start, 0).
    let mut parts = Vec::new();
    if let Some(v) = envs("CORD") {
        let p = c.world.bodies[0].x;
        parts.push(Relief::ridges([p.x, p.y], v.get(2).copied().unwrap_or(0.0).to_radians(), v[0] * 1e-3, v[1] * 1e-3));
    }
    if let Some(v) = envs("LINE") {
        let p = c.world.bodies[0].x;
        parts.push(Relief::line([p.x + v.get(3).copied().unwrap_or(1.2), p.y + v.get(4).copied().unwrap_or(0.0) * 1e-3], v[2].to_radians(), v[0] * 1e-3, v[1] * 1e-3));
    }
    // OLD=width,depth,angle[,at,dy,tilt] (mm, mm, deg from the launch
    // heading, m ahead, mm across, mm per mm): an old track 200 m long
    // centred `at` ahead and `dy` to the left of the body's start, pressed
    // `depth` below the surface (its columns keep the law's memory of it,
    // aged; 0025 stage 2).
    if let Some(v) = envs("OLD") {
        let p = c.world.bodies[0].x;
        let (at, dy) = (v.get(3).copied().unwrap_or(1.2), v.get(4).copied().unwrap_or(0.0) * 1e-3);
        let (s, co) = (det::sin(v[2].to_radians()), det::cos(v[2].to_radians()));
        let (cx, cy) = (p.x + at, p.y + dy);
        parts.push(Relief::track([cx - 100.0 * co, cy - 100.0 * s], [cx + 100.0 * co, cy + 100.0 * s], v[0] * 1e-3, v[1] * 1e-3, v.get(5).copied().unwrap_or(0.0)));
    }
    if !parts.is_empty() {
        c.world.snow.relief = if parts.len() == 1 { parts.pop().unwrap() } else { Relief::Sum(parts) };
    }
    // TZ (mm): the terrain raised, to check a uniform relief against it.
    if let Some(tz) = env("TZ") {
        c.world.snow.terrain.shift(Vec3::new(0.0, 0.0, -tz * 1e-3));
    }
    // Obstacles (0027): ROCK=height,length,width[,at,dy,yaw,round] (mm of
    // rock above the snow, < 0 buried under that much cover; mm along and
    // across the launch heading before the yaw; m ahead of the skis'
    // middle at the start, 2; mm to its left, 0; deg; mm of rounding, 20),
    // a rounded box 1 m deep. TREE=radius,at,dy (mm, m ahead, 4; mm left,
    // 0): a trunk 10 m tall. Either adds the obstacle contact for the skis and, with a
    // skier, the body and the boots.
    let obst = obstacles(&mut c);
    if let Some(tol) = env("TOL") {
        c.world.newton.tol_velocity = tol;
        c.world.newton.tol_residual = tol;
    }
    if let Some(m) = stray
        && m.is_finite()
    {
        c.world.max_stray = Some(m);
    }
    if let Some(ch) = env("CHORD") {
        c.world.newton.chord = ch != 0.0;
    }
    let (sa, ca) = (det::sin(sc.slope.to_radians()), det::cos(sc.slope.to_radians()));
    let (sf, cf) = (det::sin(sc.fall.to_radians()), det::cos(sc.fall.to_radians()));
    c.world.gravity = Vec3::new(9.81 * sa * cf, 9.81 * sa * sf, -9.81 * ca);
    let g_n = 9.81 * ca;
    // The skier's legs each carry their share of the body's weight.
    let set_legs = |c: &mut Corner, mode: LegMode| {
        if let Some(id) = c.legs {
            let w = c.world.bodies[c.carriage].mass * g_n / c.boots.len() as f64;
            for leg in &mut c.world.system_mut::<Legs>(id).legs {
                leg.set_mode(mode, w);
            }
        }
    };
    match rider {
        Rider::Legs(m) | Rider::Balanced(m) => set_legs(&mut c, m),
        Rider::Jump(_) => set_legs(&mut c, LegMode::Absorb),
        Rider::Carriage => {}
    }
    let mut out = Out { steps: 0, sim: 0.0, wall: 0.0, worst_frame: 0.0, iters: 0.0, line: 0.0, retries: 0, failed: None, behaviour: String::new(), flag: false, rec: None, check: None, val: f64::NAN };
    for i in 0..(0.3 / h).round() as usize {
        if let Err(e) = c.world.step_retry(RETRY_DEPTH) {
            out.failed = Some(format!("settle step {i}: {e:?}"));
            return out;
        }
    }
    // MARK=path: touched when the run reaches step MARK_STEP (0: the
    // settle is done), for a profiler to start there.
    let mark = |i: usize| {
        if let Ok(p) = std::env::var("MARK")
            && env("MARK_STEP").unwrap_or(0.0) as usize == i
        {
            std::fs::write(p, "").expect("MARK");
        }
    };
    mark(0);
    let r0 = c.edge_radius();
    let tan_e = det::tan(sc.edge.to_radians());
    // V=bal: the speed at which the snow carries the whole centripetal
    // demand (the drive's lateral force is zero).
    let sc = &match (sc.mode, std::env::var("V").as_deref()) {
        (Mode::Carve(k), Ok("bal")) => Sc { v: (k * g_n * tan_e * r0).sqrt(), ..sc.clone() },
        _ => sc.clone(),
    };
    {
        let d = c.drive_mut();
        d.c_lat = 0.0;
        if let Some(c) = env("CN") {
            d.c_n = c;
        }
        d.pitch_free = true;
        d.speed = sc.v;
        match sc.mode {
            Mode::Carve(_) if std::env::var("FREE").is_ok() => d.lateral = 0.0,
            Mode::Carve(k) => d.lateral = nski * sc.load * (sc.v * sc.v / r0 - k * g_n * tan_e),
            Mode::Skid(b) => {
                d.lateral = 0.0;
                d.path = true;
                d.slip = Some(b.to_radians());
                (d.yaw_k, d.yaw_c) = (2.0e4, 300.0);
            }
            Mode::Hold(f) => {
                d.lateral = nski * f;
                d.c_v = 0.0;
            }
            Mode::Free(_, held) => {
                d.lateral = 0.0;
                d.c_v = 0.0;
                if held {
                    // The launch heading (the carriage's x axis is +x).
                    (d.yaw_k, d.yaw_c, d.yaw_dir, d.yaw_rate) = (2.0e4 * nski, 300.0 * nski, Vec3::X, 0.0);
                }
            }
        }
        if let Rider::Balanced(_) = rider {
            (d.k_r, d.c_r) = (0.0, 0.0);
        }
    }
    match sc.mode {
        Mode::Skid(b) => c.launch_at(sc.v, 0.0, b.to_radians()),
        Mode::Carve(_) => c.launch(sc.v, sc.v / r0),
        Mode::Hold(_) => c.launch(0.0, 0.0),
        // A balanced carve starts turning on its edge line.
        Mode::Free(b, _) if matches!(rider, Rider::Balanced(_)) && sc.edge > 0.0 => c.launch_at(sc.v, sc.v / r0, b.to_radians()),
        Mode::Free(b, _) => c.launch_at(sc.v, 0.0, b.to_radians()),
    }
    c.world.t = 0.0;
    let mut brain = match (rider, c.legs) {
        (Rider::Balanced(_), Some(id)) => {
            let mut b = Balance::expert(spec.edge_angle, c.world.system::<Legs>(id).legs.iter().map(|l| l.target_pos).collect());
            // BAL=kp,ki,kd,k_lean,d_lean overrides the brain's gains (tuning).
            if let Ok(g) = std::env::var("BAL") {
                let g: Vec<f64> = g.split(',').map(|x| x.parse().expect("BAL")).collect();
                (b.kp, b.ki, b.kd, b.k_lean, b.d_lean) = (g[0], g[1], g[2], g[3], g[4]);
                if g.len() > 5 {
                    b.tau_force = g[5];
                }
                if g.len() > 7 {
                    b.probe = (g[6] * 1e-3, g[7].to_radians());
                }
            }
            // The force a carve on the edge line asks at launch.
            let m: f64 = c.world.bodies.iter().map(|b| b.mass).sum();
            let a_c = if sc.edge > 0.0 { sc.v * sc.v / r0 } else { 0.0 };
            b.prime(Vec3::new(0.0, a_c, g_n) * m);
            Some(b)
        }
        _ => None,
    };
    let (mut b_lean, mut b_ang, mut b_edge, mut b_off, mut b_n) = (0.0, 0.0, 0.0, 0.0, 0.0);
    if let Rider::Jump(_) = rider {
        set_legs(&mut c, LegMode::Tuck);
    }
    if std::env::var("RETRYLOG").is_ok() {
        c.world.retry_log = Some(Vec::new());
    }
    let load_trace = std::env::var("LOADTRACE").is_ok();
    // TOPTRACE=1: every 10 ms, the distance from the start (m), the speed
    // (m/s) and the base's share of the friction under a top (0028, two
    // layers), to stderr.
    let top_trace = std::env::var("TOPTRACE").is_ok();
    let state_trace = std::env::var("STATETRACE").is_ok();
    let n = (t_run / h).round() as usize;
    let stats0 = edge_core::stats::snapshot();
    let per_frame = ((1.0 / 60.0) / h).round() as usize;
    let start = c.world.origin + c.world.bodies[c.carriage].x;
    let heading = |c: &Corner| {
        let v = c.world.bodies[c.carriage].v;
        det::atan2(v.y, v.x)
    };
    let (mut last_head, mut last_pos) = (heading(&c), start);
    let every = (0.05 / h).round() as usize;
    // Second-half samples: (1/R_path, R_e, slip) and snow load per step.
    let (mut curv, mut re_sum, mut slip_sum, mut ns) = (0.0, 0.0, 0.0, 0.0);
    // STATIONLOG=1: per-station means over the second half (along-ski position from the carriage, load, sideways and vertical force, sinkage).
    let station_log = std::env::var("STATIONLOG").is_ok();
    // PREDLOG=1: the accepted pose's distance from the solver's guess per step (`StepStats::guess_dev`).
    let pred_log = std::env::var("PREDLOG").is_ok();
    let mut devs: Vec<f64> = Vec::new();
    let (mut st_acc, mut st_n): (Vec<[f64; 6]>, f64) = (Vec::new(), 0.0);
    let (mut l1, mut l2, mut nl) = (0.0, 0.0, 0.0);
    // Second half: the load, and the part of it on the base's friction
    // under a top (0028, two layers).
    let mut base_load = (0.0, 0.0);
    let mut path_f = [0.0; 3];
    let (mut frame_wall, mut frame_n) = (0.0, 0);
    // RECORD: frames at 60 Hz from launch, and the path's plan bounds.
    let rec_dir = std::env::var("RECORD").ok();
    let mut rec: Vec<f32> = Vec::new();
    let mut rec_len = 0;
    let (mut lo, mut hi) = ([start.x, start.y], [start.x, start.y]);
    if rec_dir.is_some() {
        record(&c, &mut rec);
        rec_len = rec.len();
    }
    // Free: distance run, the time the carriage stopped and the distance
    // to there, the heading's total turn; the speed every 50 ms; the
    // weight across the snow (W), the time off the snow (load < 1 % W) and
    // the largest load over any 0.1 s.
    let (mut run_len, mut stop_t, mut stop_s, mut turn) = (0.0, None, f64::NAN, 0.0);
    let mut speeds: Vec<(f64, f64)> = Vec::new();
    // The speed the skier's air drag has taken (m/s): its force along the
    // body's velocity over every body's mass, summed over the steps. The
    // glides add it back, so their μ reads the snow alone.
    let m_all = c.world.bodies.iter().map(|b| b.mass).sum::<f64>();
    let (mut drag_lost, mut drag_pts): (f64, Vec<(f64, f64)>) = (0.0, Vec::new());
    // The weight across the snow: every body's mass at g cos α.
    let w0 = m_all * g_n;
    let (mut air, mut peak) = (0.0, 0.0f64);
    let kw = ((0.1 / h).round() as usize).max(1);
    let (mut win, mut win_sum) = (std::collections::VecDeque::with_capacity(kw + 1), 0.0);
    let mut free_head = c.world.bodies[c.carriage].rot().col(0);
    let mut os = ObsStat::default();
    for i in 1..=n {
        mark(i);
        let trace = env("TRACE").is_some_and(|k| (i as f64 - k).abs() < 3.0);
        if trace {
            c.world.newton_trace = Some(Vec::new());
        }
        // The jump: extend at tj, then absorb for the landing.
        if let Rider::Jump(tj) = rider {
            let t = c.world.t;
            if t < tj && t + h >= tj {
                set_legs(&mut c, LegMode::Extend);
            } else if t < tj + 0.3 && t + h >= tj + 0.3 {
                set_legs(&mut c, LegMode::Absorb);
            }
        }
        // The balanced skier's brain sets the legs for the step (on the snow).
        if let (Some(br), Some(id)) = (brain.as_mut(), c.legs) {
            // The support's middle: under each boot, the ski's running edge
            // (the base's lowest side, 3.5 cm out and 12 cm down in the
            // boot's frame), with its velocity.
            let (mut f, mut load) = (Vec3::ZERO, 0.0);
            for (_, cid) in skis(&c) {
                for r in c.world.system::<ColumnContact>(cid).reports() {
                    f += r.force;
                    load += r.load;
                }
            }
            let nb = c.boots.len() as f64;
            let (mut sup, mut sup_v) = (Vec3::ZERO, Vec3::ZERO);
            for &bb in &c.boots {
                let bo = &c.world.bodies[bb];
                let rb = bo.rot();
                let tilt = -rb.col(2).dot(rb.col(1).cross(Vec3::Z).cross(Vec3::Z));
                let e = rb.mul_vec(Vec3::new(0.0, 0.035 * (tilt / 0.05).clamp(-1.0, 1.0), -0.12));
                sup += (bo.x + e) * (1.0 / nb);
                sup_v += (bo.v + bo.w.cross(e)) * (1.0 / nb);
            }
            if load > 0.01 * w0 {
                let m: f64 = c.world.bodies.iter().map(|b| b.mass).sum();
                let com = c.world.bodies.iter().fold(Vec3::ZERO, |a, b| a + b.x * b.mass) * (1.0 / m);
                let com_v = c.world.bodies.iter().fold(Vec3::ZERO, |a, b| a + b.v * b.mass) * (1.0 / m);
                let b = &c.world.bodies[c.carriage];
                let heading = if b.v.norm() > 0.3 { b.v } else { b.rot().col(0) };
                let heading = Vec3::new(heading.x, heading.y, heading.z);
                let st = c.world.states();
                let sense = Sense { com, com_v, snow_force: f, support: sup, support_v: sup_v, normal: Vec3::Z, heading };
                br.control(h, &st[c.carriage], &sense, &mut c.world.system_mut::<Legs>(id).legs);
                if std::env::var("BALTRACE").is_ok() && i % 10 == 0 {
                    let fl = det::atan2(f.dot(Vec3::Z.cross(Vec3::new(heading.x, heading.y, 0.0) * (1.0 / (heading.x * heading.x + heading.y * heading.y).sqrt()))), f.z).to_degrees();
                    let ed: Vec<String> = c.boots.iter().map(|&bb| { let zb = c.world.bodies[bb].rot().col(2); let t = Vec3::new(heading.x, heading.y, 0.0); let lat = Vec3::Z.cross(t * (1.0 / t.norm())); format!("{:+.1}", -det::atan2(-zb.dot(lat), zb.z).to_degrees()) }).collect();
                    let ls: Vec<String> = skis(&c).iter().map(|(_, cid)| format!("{:.0}", c.world.system::<ColumnContact>(*cid).reports().iter().map(|r| r.load).sum::<f64>())).collect();
                    let b = &c.world.bodies[c.carriage];
                    let lg = &c.world.system::<Legs>(id).legs;
                    let stt = c.world.states();
                    let act: Vec<String> = lg.iter().map(|l| { let (hp, an) = l.ends(&stt[l.body], &stt[l.boot]); let d = stt[l.body].r.tmul_vec(an - hp); format!("{:+.0}/{:+.0}", d.y * 1e3, l.target_pos.y * 1e3) }).collect();
                    eprint!("legs y act/target mm {} ", act.join(" "));
                    eprintln!("t {:.2} v {:.2} lean {:+.1} ang {:+.1} edges {} F {:+.1} off {:+.0} mm shift {:+.0} mm loads {}", c.world.t, b.v.norm(), -br.lean.to_degrees(), -br.angulation.to_degrees(), ed.join("/"), fl, br.offset * 1e3, br.shift * 1e3, ls.join("/"));
                }
                if i > n / 2 {
                    let bt = &c.world.bodies[c.boots[0]];
                    let zb = bt.rot().col(2);
                    let t = Vec3::new(heading.x, heading.y, 0.0);
                    let lat = Vec3::Z.cross(t * (1.0 / t.norm()));
                    b_edge += det::atan2(-zb.dot(lat), zb.z);
                    (b_lean, b_ang, b_off, b_n) = (b_lean + br.lean, b_ang + br.angulation, b_off + br.offset.abs(), b_n + 1.0);
                }
            }
        }
        let t0 = Instant::now();
        let res = c.world.step_retry(RETRY_DEPTH);
        if let (true, Some(t)) = (trace, c.world.newton_trace.take()) {
            println!("  step {i}:");
            for r in &t {
                println!("    |G| {:.3e}  α {:.3}  |G'| {:.3e}  |d| {:.3e}  probe {:+.3} {:+.3}", r[0], r[1], r[2], r[3], r[4], r[5]);
            }
        }
        let dt = t0.elapsed().as_secs_f64();
        if std::env::var("STEPTRACE").is_ok() {
            let b = &c.world.bodies[c.carriage];
            eprintln!("{i} {:e} {:e} {:e} {:e} {:e}", b.x.x, b.x.y, b.x.z, b.v.z, b.w.z);
        }
        if std::env::var("BODYTRACE").is_ok() {
            let b = &c.world.bodies[c.carriage];
            let up = b.rot().col(2);
            let wb = c.boots.iter().map(|&k| c.world.bodies[k].w.norm()).fold(0.0f64, f64::max);
            eprintln!("{:.4} z {:.3} tilt {:.1} |w| {:.2} w ({:.2} {:.2} {:.2}) boots |w| {:.2} KE {:.1} E {:.1} h {:.2e} res {:?}", c.world.t, b.x.z, det::acos(up.z.clamp(-1.0, 1.0)).to_degrees(), b.w.norm(), b.w.x, b.w.y, b.w.z, wb, b.kinetic_energy(), c.world.energy(), c.world.h(), res.as_ref().map(|r| r.1).ok());
            if let Some(id) = c.legs {
                let states = c.world.states();
                for leg in &c.world.system::<Legs>(id).legs {
                    let (sa, sb) = (&states[leg.body], &states[leg.boot]);
                    let (wa, _) = leg.wrench(sa, sb);
                    let (hp, an) = leg.ends(sa, sb);
                    let rel = sa.r.transpose().mul(&sb.r.mul(&leg.target_rot.transpose())).log_rot();
                    eprintln!("   leg |f| {:.0} |t| {:.0} len {:.3} |phi| {:.1}°", wa.f.norm(), wa.t.norm(), (an - hp).norm(), rel.norm().to_degrees());
                }
            }
        }
        out.wall += dt;
        frame_wall += dt;
        frame_n += 1;
        if frame_n == per_frame {
            out.worst_frame = out.worst_frame.max(frame_wall / (per_frame as f64 * h));
            (frame_wall, frame_n) = (0.0, 0);
        }
        match res {
            Ok((st, solves)) => {
                out.iters += st.iterations as f64;
                if pred_log {
                    devs.push(st.guess_dev);
                }
                out.line += st.line_evals as f64;
                out.retries += solves - 1;
            }
            Err(e) => {
                out.failed = Some(format!("step {i}: {e:?}"));
                break;
            }
        }
        out.steps = i;
        if let Some(id) = obst {
            let oc = c.world.system::<edge_core::obstacle::ObstacleContact>(id);
            let (mut f, mut fr, mut dep, mut gr) = ([0.0; 3], 0.0, 0.0f64, 0.0);
            for (r, l) in oc.reports().iter().zip(oc.labels()) {
                gr += r.ground;
                f[match l.as_str() { "body" => 2, "boot" => 1, _ => 0 }] += r.normal;
                fr += r.friction;
                dep = dep.max(r.depth);
            }
            let v = c.world.bodies[c.carriage].v.norm();
            let tot = f[0] + f[1] + f[2];
            if tot > 0.0 {
                if os.first.is_none() {
                    os.first = Some((c.world.t, v));
                }
                os.last = (c.world.t, v);
                os.time += h;
                for k in 0..3 {
                    os.peak[k] = os.peak[k].max(f[k]);
                }
                os.friction = os.friction.max(fr);
                os.depth = os.depth.max(dep);
                os.impulse += tot * h;
                os.ground = os.ground.max(gr);
            }
            if std::env::var("OBSTTRACE").is_ok() && i % 5 == 0 {
                let b = &c.world.bodies[c.carriage];
                eprintln!("{:.3} x {:.2} v {:.2} tilt {:.1} ski {:.0} (ground {:.0}) boot {:.0} body {:.0} fric {:.0} depth {:.2} mm snow {:.0}", c.world.t, b.x.x, v, det::acos(b.rot().col(2).z.clamp(-1.0, 1.0)).to_degrees(), f[0], gr, f[1], f[2], fr, dep * 1e3, snow_load(&c));
            }
        }
        if rec_dir.is_some() && i % per_frame == 0 {
            record(&c, &mut rec);
            let p = c.world.origin + c.world.bodies[c.carriage].x;
            (lo, hi) = ([lo[0].min(p.x), lo[1].min(p.y)], [hi[0].max(p.x), hi[1].max(p.y)]);
        }
        if let Mode::Free(..) = sc.mode {
            let b = &c.world.bodies[c.carriage];
            let vh = (b.v.x * b.v.x + b.v.y * b.v.y).sqrt();
            run_len += vh * h;
            if stop_t.is_none() && vh < 0.2 && sc.v > 1.0 {
                (stop_t, stop_s) = (Some(c.world.t), run_len);
            }
            if let Some(id) = c.drag {
                let vn = b.v.norm().max(1e-9);
                let d = c.world.system::<AirDrag>(id);
                let vd = d.velocity(&d.on.iter().map(|o| c.world.bodies[o.0].state()).collect::<Vec<_>>());
                drag_lost -= d.force(vd).dot(b.v) / vn / m_all * h;
            }
            if i % every == 0 {
                speeds.push((c.world.t, b.v.norm() + drag_lost));
                drag_pts.push((c.world.t, drag_lost));
            }
            let load = snow_load(&c);
            if load < 0.01 * w0 {
                air += h;
            }
            win.push_back(load);
            win_sum += load;
            if win.len() > kw {
                win_sum -= win.pop_front().unwrap_or(0.0);
            }
            if win.len() == kw {
                peak = peak.max(win_sum / kw as f64 / w0);
            }
            let x = b.rot().col(0);
            turn += det::atan2(free_head.x * x.y - free_head.y * x.x, free_head.x * x.x + free_head.y * x.y);
            free_head = x;
        }
        // A fall ends the run: the body has no contact with the snow, so
        // what follows is not skiing (`Drive::fallen`).
        if c.drive_mut().fallen.is_some() {
            break;
        }
        if state_trace {
            let bd = &c.world.bodies[c.carriage];
            let d = c.world.origin + bd.x - start;
            let dep = c.world.snow.state.as_ref().map_or(f64::NAN, |f| f.at(bd.x.x, bd.x.y).depth);
            let carried: (usize, usize) = skis(&c).iter().fold((0, 0), |a, (_, cid)| {
                let cc = c.world.system::<ColumnContact>(*cid);
                (a.0 + cc.carried.0, a.1 + cc.carried.1.load(std::sync::atomic::Ordering::Relaxed))
            });
            eprintln!("STATE {:.4} {:.4} {:.4} {:.5} {:.5} {} {}", c.world.t, (d.x * d.x + d.y * d.y).sqrt(), bd.v.norm(), snow_load(&c) / w0, dep * 1e2, carried.0, carried.1);
        }
        if top_trace && i % ((0.01 / h).round() as usize).max(1) == 0 {
            let (mut a, mut b) = (0.0, 0.0);
            for (_, cid) in skis(&c) {
                let l = c.world.system::<ColumnContact>(cid).last_load;
                a += l.0;
                b += l.1;
            }
            let bd = &c.world.bodies[c.carriage];
            let d = c.world.origin + bd.x - start;
            eprintln!("TOP {:.3} {:.3} {:.3} {:.3}", c.world.t, (d.x * d.x + d.y * d.y).sqrt(), bd.v.norm(), if a > 0.0 { b / a } else { f64::NAN });
        }
        if i > n / 2 {
            let reps = c.contact().reports();
            let load: f64 = reps.iter().map(|r| r.load).sum();
            if load_trace {
                eprintln!("LOAD {} {:.5} {load:.3}", sc.name, c.world.t);
            }
            l1 += load;
            l2 += load * load;
            nl += 1.0;
            for (_, cid) in skis(&c) {
                let (a, b) = c.world.system::<ColumnContact>(cid).last_load;
                base_load.0 += a;
                base_load.1 += b;
            }
            let v = c.world.bodies[c.carriage].v;
            let vh = (v.x * v.x + v.y * v.y).sqrt();
            if vh > 0.1 {
                let ph = Vec3::new(v.x, v.y, 0.0) * (1.0 / vh);
                let f = reps.iter().fold(Vec3::ZERO, |a, r| a + r.force + r.friction);
                path_f[0] -= f.dot(ph);
                path_f[1] += f.dot(Vec3::Z.cross(ph));
                path_f[2] += f.z;
                if station_log {
                    let b = &c.world.bodies[c.carriage];
                    let ax = b.rot().col(0);
                    let left = Vec3::Z.cross(ph);
                    if st_acc.is_empty() {
                        st_acc = vec![[0.0; 6]; reps.len()];
                    }
                    for (a, r) in st_acc.iter_mut().zip(reps) {
                        let fr = r.force;
                        a[0] += (r.centroid - b.x).dot(ax) * (r.load > 0.5) as u8 as f64;
                        a[1] += (r.load > 0.5) as u8 as f64;
                        a[2] += r.load;
                        a[3] += fr.dot(left);
                        a[4] += fr.z;
                        a[5] += r.max_sinkage;
                    }
                    st_n += 1.0;
                }
            }
        }
        if i % every == 0 && sc.v > 0.0 {
            let b = &c.world.bodies[c.carriage];
            let (v, x) = (b.v, c.world.origin + b.x);
            let hd = heading(&c);
            if i > n / 2 {
                let (ex, ey) = (x.x - last_pos.x, x.y - last_pos.y);
                let ds = (ex * ex + ey * ey).sqrt();
                let vh = (v.x * v.x + v.y * v.y).sqrt();
                let ax = b.rot().col(0);
                // The heading's change, wrapped into (−π, π]: a long run
                // turns past ±180°.
                let dh = hd - last_head;
                curv += det::atan2(det::sin(dh), det::cos(dh)) / ds;
                re_sum += c.edge_radius();
                slip_sum += det::asin((ax.x * v.y - ax.y * v.x) / ((ax.x * ax.x + ax.y * ax.y).sqrt() * vh)).to_degrees();
                ns += 1.0;
            }
            last_head = hd;
            last_pos = x;
        }
    }
    out.sim = out.steps as f64 * h;
    if std::env::var("POOLSTAT").is_ok() {
        // Per step (ms): each phase, and how much of the wall time ran on
        // the pool (task time over pool time: the parallelism achieved).
        let d = edge_core::stats::snapshot().since(&stats0);
        let (st, ms) = (out.steps.max(1) as f64, |ns: u64| ns as f64 * 1e-6);
        let wall = out.wall * 1e3 / st;
        let ph: Vec<String> = edge_core::stats::PHASES.iter().zip(d.phase_ns).map(|(n, t)| format!("{n} {:.3}", ms(t) / st)).collect();
        eprintln!("PHASES {}: {}", sc.name, ph.join(", "));
        let se: Vec<String> = edge_core::stats::PHASES.iter().zip(d.phase_serial_ns).map(|(n, t)| format!("{n} {:.3}", ms(t) / st)).collect();
        eprintln!("SERIAL {}: {}", sc.name, se.join(", "));
        let s16: Vec<String> = edge_core::stats::PHASES.iter().zip(d.phase_sim16_ns).map(|(n, t)| format!("{n} {:.3}", ms(t) / st)).collect();
        eprintln!("SIM16 {}: {}", sc.name, s16.join(", "));
        let tk: Vec<String> = edge_core::stats::PHASES.iter().zip(d.phase_task_ns).map(|(n, t)| format!("{n} {:.3}/{:.3}", ms(t[0]) / st, ms(t[1]) / st)).collect();
        eprintln!("TASKS {} (sum/longest): {}", sc.name, tk.join(", "));
        let cn: Vec<String> = edge_core::stats::COUNTS.iter().zip(d.counts).map(|(n, c)| format!("{n} {:.1}", c as f64 / st)).collect();
        eprintln!("COUNTS {}: {}", sc.name, cn.join(", "));
        eprintln!("POOL {}: wall {wall:.3}, in pool {:.3}, serial {:.3}, task sum {:.3}, jobs {:.1}, sim4 {:.3}, sim16 {:.3}", sc.name, ms(d.pool_run_ns) / st, wall - ms(d.pool_run_ns) / st, ms(d.pool_task_ns) / st, d.pool_runs as f64 / st, ms(d.pool_sim_ns[0]) / st, ms(d.pool_sim_ns[1]) / st);
    }
    if let Some(log) = c.world.retry_log.take() {
        for l in log.iter().take(3) {
            println!("  retry: {l}");
        }
    }
    if c.world.snow.pack.top.is_some() && base_load.0 > 0.0 {
        println!("  base's share of the friction (second half, load-weighted): {:.3}", base_load.1 / base_load.0);
    }
    if pred_log && !devs.is_empty() {
        let n = devs.len();
        let (a, b) = devs.split_at(n / 2);
        let q = |v: &[f64], f: f64| {
            let mut w = v.to_vec();
            w.sort_by(f64::total_cmp);
            w[((w.len() - 1) as f64 * f) as usize] * 1e6
        };
        eprintln!("PRED {}: guess dev µm, first half median {:.2} p99 {:.2} max {:.2}; second half median {:.2} p99 {:.2} max {:.2}", sc.name, q(a, 0.5), q(a, 0.99), q(a, 1.0), q(b, 0.5), q(b, 0.99), q(b, 1.0));
    }
    if station_log && st_n > 0.0 {
        eprintln!("STATION {}: s(m) load(N) F_left(N) F_z(N) sink(mm), means over {st_n} samples", sc.name);
        for a in &st_acc {
            if a[1] > 0.0 {
                eprintln!("  {:+.3} {:7.1} {:+7.1} {:+7.1} {:.3}", a[0] / a[1], a[2] / st_n, a[3] / st_n, a[4] / st_n, a[5] / st_n * 1e3);
            }
        }
    }
    let cv = if nl > 0.0 { ((l2 / nl - (l1 / nl) * (l1 / nl)).max(0.0)).sqrt() / (l1 / nl) } else { f64::NAN };
    let x = c.world.origin + c.world.bodies[c.carriage].x;
    let (ex, ey) = (x.x - start.x, x.y - start.y);
    let drift = (ex * ex + ey * ey).sqrt() * 1e3;
    out.behaviour = match sc.mode {
        Mode::Carve(_) if ns > 0.0 => {
            let (rp, re, slip) = (ns / curv, re_sum / ns, slip_sum / ns);
            out.flag = sc.slope == 0.0 && sc.wave == 0.0 && (!((0.85..=1.15).contains(&(rp / re))) || slip.abs() > 1.5);
            format!("R_path {rp:6.1} R_e {re:6.1} slip {slip:+5.2}° load cv {cv:.3}")
        }
        Mode::Skid(_) if ns > 0.0 => {
            let slip = slip_sum / ns;
            out.flag = !(path_f[0] > 0.0 && path_f[2] > 0.0) || !slip.is_finite();
            format!("drag {:.3} side {:+.3} per vertical, slip {slip:+5.1}° load cv {cv:.3}", path_f[0] / path_f[2], path_f[1] / path_f[2])
        }
        Mode::Hold(_) => {
            out.flag = if sc.name.contains("sideslip") { drift < 20.0 } else { drift > 5.0 };
            format!("drift {drift:.2} mm in {:.1} s load cv {cv:.3}", out.sim)
        }
        Mode::Free(..) => {
            let b = &c.world.bodies[c.carriage];
            let v1 = b.v.norm();
            let ax = b.rot().col(0);
            let vh = (b.v.x * b.v.x + b.v.y * b.v.y).sqrt();
            let slip = if vh > 0.2 { det::atan2(ax.x * b.v.y - ax.y * b.v.x, ax.x * b.v.x + ax.y * b.v.y).to_degrees() } else { f64::NAN };
            let stop = stop_t.map_or(String::new(), |t| format!(", stopped at {t:.2} s"));
            let slip = if slip.is_finite() { format!(", slip {slip:+.0}°") } else { String::new() };
            let rp = if ns > 0.0 && turn.abs() > 0.2 { format!(", R_path {:.1} m", ns / curv) } else { String::new() };
            let air_s = if air > 0.0 { format!(", air {air:.2} s") } else { String::new() };
            // A balanced skier: its lean, angulation and edge (into the
            // turn asked for), and the centre of mass's distance off the
            // snow force's line, second-half means.
            let bal = if b_n > 0.0 { format!(", lean {:.1}°, angulation {:.1}°, edge {:.1}°, off {:.0} mm", -b_lean / b_n * 57.2958, -b_ang / b_n * 57.2958, -b_edge / b_n * 57.2958, b_off / b_n * 1e3) } else { String::new() };
            format!("v {:.1} -> {v1:.1} m/s, run {run_len:.1} m, heading turned {:+.0}°{slip}{rp}{stop}, peak load {peak:.1} W{air_s}{bal}", sc.v, turn.to_degrees())
        }
        _ => String::new(),
    };
    // STATE (0030): the band carries made and the columns they wrote.
    if c.world.snow.state.is_some() {
        let (n, cols) = skis(&c).iter().fold((0, 0), |a, (_, cid)| {
            let cc = c.world.system::<ColumnContact>(*cid);
            (a.0 + cc.carried.0, a.1 + cc.carried.1.load(std::sync::atomic::Ordering::Relaxed))
        });
        out.behaviour += &format!(", {n} band carries ({cols} columns)");
    }
    // A fall: the drive let the body go (`Drive::fallen`) and the run ended.
    if let Some(t) = c.drive_mut().fallen {
        out.behaviour += &format!(", fell at {t:.2} s");
        out.flag |= !matches!(sc.mode, Mode::Free(..));
    }
    // Obstacles: first and last touch (s, and the body's speed), the time
    // in contact, peak normal force on the skis, the boots and the body,
    // peak friction, the deepest penetration and the normal impulse.
    if obst.is_some() {
        out.behaviour += &match os.first {
            None => ", obstacle not touched".into(),
            Some((t0, v0)) => format!(
                ", obstacle {t0:.3}-{:.3} s ({:.0} ms in contact), v {v0:.2} -> {:.2} m/s, peak N skis {:.0} boots {:.0} body {:.0} (on the ground {:.0}), friction {:.0} N, depth {:.1} mm, impulse {:.0} N·s",
                os.last.0, os.time * 1e3, os.last.1, os.peak[0], os.peak[1], os.peak[2], os.ground, os.friction, os.depth * 1e3, os.impulse
            ),
        };
    }
    // The catalogue check (docs/behaviour.md).
    let g = 9.81;
    let (sa, ca) = (det::sin(sc.slope.to_radians()), det::cos(sc.slope.to_radians()));
    let in_mu = |m: f64| m >= MU_FIELD.0 && m <= MU_FIELD.1;
    let mu_txt = format!("μ in the field range {}–{}", MU_FIELD.0, MU_FIELD.1);
    let t_end = out.sim;
    out.check = match sc.check {
        Check::None => None,
        Check::Glide => {
            let a = fit_slope(&speeds, 0.5, t_end);
            let mu = (g * sa - a) / (g * ca);
            out.val = mu;
            match c.drag {
                Some(_) => {
                    let ad = fit_slope(&drag_pts, 0.5, t_end);
                    Some((format!("a = g(sin α − μ cos α), less air drag, {mu_txt}"), format!("a {:.2} m/s² (air drag {ad:.2}), μ {mu:.3}", a - ad), in_mu(mu)))
                }
                None => Some((format!("a = g(sin α − μ cos α), {mu_txt} (no air drag here)"), format!("a {a:.2} m/s², μ {mu:.3}"), in_mu(mu))),
            }
        }
        Check::GlideOut => {
            let (ms, mt) = stop_t.map_or((f64::NAN, f64::NAN), |t| (sc.v * sc.v / (2.0 * g * stop_s), sc.v / (g * t)));
            out.val = ms;
            let ok = in_mu(ms) && in_mu(mt) && (ms / mt - 1.0).abs() < 0.15;
            Some((format!("stops in s = v²/(2μg), t = v/(μg) with one μ, {mu_txt}"), stop_t.map_or("did not stop".into(), |t| format!("s {stop_s:.1} m → μ {ms:.3}; t {t:.2} s → μ {mt:.3}")), ok))
        }
        Check::Backslide => {
            let band = |m: f64| sc.v / (g * (sa + m * ca));
            let (t_lo, t_hi) = (band(MU_FIELD.1), band(MU_FIELD.0));
            let ts = stop_t.unwrap_or(f64::NAN);
            let a = fit_slope(&speeds, ts + 0.5, t_end);
            let mu = (g * sa - a) / (g * ca);
            out.val = mu;
            let ok = ts >= t_lo && ts <= t_hi && in_mu(mu);
            Some((format!("stops after {t_lo:.2}–{t_hi:.2} s (v/(g(sin α + μ cos α))), then slides back with {mu_txt}"), format!("stopped at {ts:.2} s, back at a {a:.2} m/s², μ {mu:.3}"), ok))
        }
        Check::Radius => {
            let r_cat = c.ski.profile.sidecut_radius() * det::cos(sc.edge.to_radians());
            let (rp, re, sl) = (ns / curv, re_sum / ns, slip_sum / ns);
            out.val = rp;
            let ok = (rp / r_cat - 1.0).abs() <= 0.2 && sl.abs() <= 2.0;
            Some((format!("R ≈ R_sc cos θ = {r_cat:.1} m (± 20 %), no slip"), format!("R_path {rp:.1} m (edge line {re:.1}), slip {sl:+.1}°"), ok))
        }
        Check::Air => {
            out.val = air;
            None
        }
        Check::Brake | Check::Rate => {
            let v1 = c.world.bodies[c.carriage].v.norm();
            let dec = stop_t.map_or((sc.v - v1) / t_end, |t| sc.v / t) / g;
            out.val = dec;
            (sc.check == Check::Brake).then(|| ("stops behind a spray of snow; the edge angle sets the rate".into(), stop_t.map_or(format!("not stopped: {v1:.1} m/s after {t_end:.1} s, {dec:.2} g"), |t| format!("stopped in {t:.2} s over {stop_s:.1} m, {dec:.2} g")), stop_t.is_some()))
        }
        Check::Crest => {
            let a = sc.roller * 1e-3;
            // The speed at the crest or the floor, v² − 2ga.
            let kappa = 6.0 * a.abs() / (roller_w(a) * roller_w(a));
            let r = (sc.v * sc.v - 2.0 * g * a) * kappa / g;
            if a > 0.0 {
                let fly = r > 1.0;
                out.val = air;
                let vl = (g / kappa + 2.0 * g * a).sqrt();
                Some((format!("leaves the snow at the crest only if launched above {vl:.1} m/s (v² > g·r there, r = {:.1} m): {}", 1.0 / kappa, if fly { "flies" } else { "stays on" }), format!("off the snow {air:.2} s"), (air > 0.02) == fly))
            } else {
                out.val = peak;
                Some((format!("pressed into the dip's floor (r = {:.1} m) to W(1 + v²/(g·r)) = {:.2} W (± 25 %)", 1.0 / kappa, 1.0 + r), format!("peak load {peak:.2} W over 0.1 s"), (peak / (1.0 + r) - 1.0).abs() <= 0.25))
            }
        }
        Check::Sink(code, lo, hi) => {
            let d = deepest(&c) * 1e3;
            out.val = d;
            Some((format!("{code}: sinks {lo}–{hi} mm under a standing skier (S7)"), format!("sinks {d:.2} mm"), d >= lo && d <= hi))
        }
        Check::Hold(holds) => {
            out.val = drift;
            Some((if holds { "holds: the edge's platform carries the skier (drift < 5 mm)".into() } else { "side-slips: the base tips downhill (drift > 20 mm)".to_string() }, format!("drift {drift:.1} mm in {t_end:.1} s"), if holds { drift < 5.0 } else { drift > 20.0 }))
        }
    };
    if let Some(dir) = rec_dir {
        out.rec = Some(record_finish(&c, &dir, &slug(&sc.name), rec, rec_len, lo, hi));
    }
    out
}

fn main() {
    let filters: Vec<String> = std::env::args().skip(1).collect();
    let set = match std::env::var("SET").as_deref() {
        Ok("free") => free_scenarios(),
        Ok("skier") => skier_scenarios(),
        Ok("all") => free_scenarios().into_iter().chain(skier_scenarios()).chain(scenarios()).collect(),
        _ => scenarios(),
    };
    let list: Vec<Sc> = set.into_iter().filter(|s| filters.is_empty() || filters.iter().any(|f| f.strip_prefix('=').map_or(s.name.contains(f.as_str()), |x| s.name == x))).collect();
    if std::env::var("LIST").is_ok() {
        for s in &list {
            println!("{}", s.name);
        }
        return;
    }
    let t_run = env("T").unwrap_or(1.0);
    let threads = std::env::var("EDGE_THREADS").unwrap_or("auto".into());
    println!("perfsuite: {} scenarios, {t_run} s each after a 0.3 s settle, threads {threads}", list.len());
    println!("{:<40} {:>4} {:>7} {:>6} {:>6} {:>5} {:>5} {:>3}  behaviour", "scenario", "h", "ms/step", "RT", "frame", "its", "line", "rty");
    let (mut sum_rt, mut worst_rt, mut nflag, mut nfail) = (0.0, 0.0f64, 0, 0);
    let (mut npass, mut ncfail) = (0, 0);
    let mut vals: Vec<(String, f64)> = Vec::new();
    let rec_dir = std::env::var("RECORD").ok();
    if let Some(d) = &rec_dir {
        std::fs::create_dir_all(d).expect("RECORD: directory");
    }
    // RECORD: each scenario's place in the full set orders the index.
    let order: Vec<String> = free_scenarios().into_iter().chain(skier_scenarios()).chain(scenarios()).map(|s| s.name).collect();
    for sc in &list {
        // T_RUN (s) overrides a scenario's own run time too.
        let o = run(sc, env("T_RUN").unwrap_or(if sc.t > 0.0 { sc.t } else { t_run }));
        let h = if o.steps > 0 { o.sim / o.steps as f64 } else { 0.0 };
        let rt = o.wall / o.sim.max(1e-12);
        sum_rt += rt;
        worst_rt = worst_rt.max(o.worst_frame);
        nflag += usize::from(o.flag);
        nfail += usize::from(o.failed.is_some());
        let k = o.steps.max(1) as f64;
        println!(
            "{:<40} {:>4.1} {:>7.2} {:>6.2} {:>6.2} {:>5.2} {:>5.2} {:>3}  {}{}{}",
            sc.name,
            h * 1e3,
            o.wall * 1e3 / k,
            rt,
            o.worst_frame,
            o.iters / k,
            o.line / k,
            o.retries,
            o.behaviour,
            if o.flag { "  <-- CHECK" } else { "" },
            o.failed.as_ref().map_or(String::new(), |f| format!("  FAILED {f}"))
        );
        if let Some((e, m, ok)) = &o.check {
            println!("    catalogue {}: {}  expected: {e}; measured: {m}", sc.cat, if *ok { "PASS" } else { "FAIL" });
            if *ok { npass += 1 } else { ncfail += 1 }
        }
        vals.push((sc.name.clone(), o.val));
        std::io::stdout().flush().ok();
        if let (Some(d), Some(r)) = (&rec_dir, &o.rec) {
            // Each scenario's entry in its own file, and the index rebuilt
            // from all of them after every scenario: a partial run can be
            // watched, and a re-run of some scenarios replaces only theirs.
            let esc = |s: &str| s.replace('\\', "\\\\").replace('"', "\\\"");
            let free = matches!(sc.mode, Mode::Free(..));
            let seq = order.iter().position(|n| *n == sc.name).unwrap_or(order.len());
            let entry = format!(
                "{{\"name\":\"{}\",\"slug\":\"{}\",\"seq\":{seq},\"free\":{free},\"snow\":\"{}\",\"h\":{:.4},\"rt\":{rt:.3},\"behaviour\":\"{}\",\"failed\":\"{}\",\"cat\":\"{}\",{}{r}}}",
                esc(&sc.name),
                slug(&sc.name),
                sc.snow,
                h * 1e3,
                esc(&o.behaviour),
                esc(o.failed.as_deref().unwrap_or("")),
                sc.cat,
                o.check.as_ref().map_or(String::new(), |(e, m, ok)| format!("\"expect\":\"{}\",\"measured\":\"{}\",\"pass\":{ok},", esc(e), esc(m)))
            );
            std::fs::write(format!("{d}/{}.json", slug(&sc.name)), &entry).expect("RECORD: entry");
            let mut entries: Vec<(usize, String)> = std::fs::read_dir(d)
                .expect("RECORD: directory")
                .filter_map(|e| e.ok().map(|e| e.path()))
                .filter(|p| p.extension().is_some_and(|x| x == "json") && p.file_name().is_some_and(|n| n != "index.json"))
                .filter_map(|p| std::fs::read_to_string(p).ok())
                .map(|e| (e.split("\"seq\":").nth(1).and_then(|r| r.split(',').next()).and_then(|n| n.parse().ok()).unwrap_or(usize::MAX), e))
                .collect();
            entries.sort();
            let note = std::env::var("RECORD_NOTE").unwrap_or_default();
            let all: Vec<String> = entries.into_iter().map(|e| e.1).collect();
            std::fs::write(format!("{d}/index.json"), format!("{{\"note\":\"{}\",\"scenarios\":[\n{}\n]}}\n", esc(&note), all.join(",\n"))).expect("RECORD: index");
        }
    }
    // Set checks: catalogue relations between scenarios, read when all
    // their scenarios ran.
    let val = |n: &str| vals.iter().find(|v| v.0 == n).map(|v| v.1);
    let mut sets: Vec<(&str, String, String, bool)> = Vec::new();
    let hs = |e: u32, snow: &str| format!("free hockey-stop held slip90 e{e} v15 {snow}");
    if let (Some(a), Some(b), Some(c)) = (val(&hs(15, "stuben")), val(&hs(30, "stuben")), val(&hs(45, "stuben"))) {
        sets.push(("3.36", "the edge angle sets the braking rate: more edge, harder stop".into(), format!("e15 {a:.2} g, e30 {b:.2} g, e45 {c:.2} g"), a < b && b < c));
    }
    if let (Some(a), Some(b)) = (val(&hs(30, "ice")), val(&hs(30, "stuben"))) {
        sets.push(("9.03", "on ice the edge barely penetrates: skids are long, braking far less than on hardpack".into(), format!("ice {a:.2} g, hardpack {b:.2} g"), a < 0.5 * b));
    }
    if let (Some(a), Some(b)) = (val("free tail-first slip175 e0 slope15 v10 stuben"), val("free straight e0 slope15 v10 stuben")) {
        sets.push(("3.38", "tail first is the same glide with tip and tail swapped (μ within 15 %)".into(), format!("μ {a:.3} tail first, {b:.3} tip first"), (a / b - 1.0).abs() < 0.15));
    }
    if let (Some(a), Some(b)) = (val("free glide-out e0 v5 stuben"), val("free straight e0 slope15 v10 stuben")) {
        sets.push(("4.15", "the glide-out on the flat and the glide down the slope share one μ (within 15 %)".into(), format!("μ {a:.3} flat, {b:.3} slope"), (a / b - 1.0).abs() < 0.15));
    }
    if let (Some(a), Some(b), Some(c)) = (val("free carve flat e20 v8 stuben"), val("free carve flat e35 v8 stuben"), val("free carve flat e50 v8 stuben")) {
        sets.push(("3.11", "more edge, tighter carve".into(), format!("R_path e20 {a:.1} m, e35 {b:.1} m, e50 {c:.1} m"), a > b && b > c));
    }
    let kick = |who: &str| val(&format!("{who} roller400 straight e0 v20 stuben"));
    if let (Some(a), Some(b), Some(c)) = (kick("skier"), kick("skier stiff"), kick("free")) {
        sets.push(("11.13", "absorbing over the crest, the skier leaves lower and flies shorter".into(), format!("off the snow: absorbing {a:.2} s, stiff {b:.2} s, rigid carriage {c:.2} s"), a < b && a < c));
    }
    for (cat, e, m, ok) in &sets {
        println!("set {cat}: {}  expected: {e}; measured: {m}", if *ok { "PASS" } else { "FAIL" });
        if *ok { npass += 1 } else { ncfail += 1 }
    }
    if let (Some(d), false) = (&rec_dir, sets.is_empty()) {
        let esc = |s: &str| s.replace('\\', "\\\\").replace('"', "\\\"");
        let rows: Vec<String> = sets.iter().map(|(cat, e, m, ok)| format!("{{\"cat\":\"{cat}\",\"expect\":\"{}\",\"measured\":\"{}\",\"pass\":{ok}}}", esc(e), esc(m))).collect();
        std::fs::write(format!("{d}/sets.json"), format!("[\n{}\n]\n", rows.join(",\n"))).expect("RECORD: sets");
    }
    println!("mean RT {:.2}, worst frame RT {:.2}, {nflag} behaviour flags, {nfail} failures; catalogue checks {npass} pass, {ncfail} fail", sum_rt / list.len() as f64, worst_rt);
}
