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
//! Env: EDGE_THREADS, T (s run after launch; 1), H (ms; default 2 up to
//! 20 m/s, 1 above, and at most `Snowpack::step_limit`), STRAY (contact widths a
//! step may stray from its guess before it is split; 4, 0: never), CELL (mm; default `Snowpack::column_cell`), RING (mm), ROUND (µm), TOL, CHORD (0/1),
//! FILTER (crease filter, cells), FDEPTH, V (m/s, overrides the speed; `bal` sets the speed
//! whose centripetal demand the snow carries alone, v² = DEMAND·g·tan θ·R_e, after the settle),
//! DEMAND (a carve's lateral demand as a share of g·tan θ; 0.5), EDGE (deg), LOAD (kg per ski), ERAD (µm, edge radius), FREE (no lateral drive force: the snow alone turns the ski), CN (N·s/m, a vertical damper
//! on the carriage), DY (µm lateral offset of the
//! rig against the grid), ORIGIN (m: the rig moved by this in x and y,
//! flat terrain only), RECENTRE (m: `World::recentre`), PAIR (m: two skis
//! this far apart, `Corner::build_pair`). TRACE=i prints the Newton trace of
//! steps i ± 2; RETRYLOG=1 the first failed solves. LIST=1 prints names only.
//! POOLSTAT=1 prints per-step phase times and the serial / pool split
//! (`edge_core::stats`). STATIONLOG=1 prints per-station means (load,
//! sideways and vertical force); PREDLOG=1 how far each accepted step lay
//! from the solver's guess (`StepStats::guess_dev`). LOADTRACE=1 prints the summed load of every
//! sampled step (second half) to stderr; STEPTRACE=1 the carriage's x, y,
//! z, v_z and ω_z after every step, to stderr (to find where two builds part).
use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Vec3, det};
use edge_core::ski::{ColumnSettings, Discretization};
use edge_core::snow::{Columns, Snowpack, Terrain, Wave};
use std::io::Write;
use std::time::Instant;

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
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
}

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
    let w = if a <= 0.2 { 2.5 } else { 3.0 };
    let z: Vec<f64> = (0..nx * ny)
        .map(|k| {
            let u = (x0 + (k % nx) as f64 * d - 4.0) / w;
            let b = (1.0 - u * u).max(0.0);
            a * b * b * b
        })
        .collect();
    Terrain::field(Vec3::new(x0, y0, 0.0), std::sync::Arc::new(HeightField::new(nx, ny, d, z)))
}

fn scenarios() -> Vec<Sc> {
    let base = Sc { name: String::new(), snow: "stuben", v: 15.0, edge: 35.0, mode: Mode::Carve(0.5), slope: 0.0, fall: 0.0, wave: 0.0, roller: 0.0, load: 43.0 };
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
    add("slope30 traverse hold e35 stuben".into(), Sc { v: 0.0, slope: 30.0, fall: -90.0, mode: Mode::Hold(0.0), ..base.clone() });
    add("slope30 traverse hold e40 hard".into(), Sc { v: 0.0, edge: 40.0, snow: "hard", slope: 30.0, fall: -90.0, mode: Mode::Hold(0.0), ..base.clone() });
    // Edged less than the slope is steep, the base tips downhill: a ski on
    // hard snow side-slips.
    add("slope30 sideslip e20 hard".into(), Sc { v: 0.0, edge: 20.0, snow: "hard", slope: 30.0, fall: -90.0, mode: Mode::Hold(0.0), ..base.clone() });
    out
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
}

fn run(sc: &Sc, t_run: f64) -> Out {
    // V (m/s) overrides the scenario's speed (the time step stays its own).
    let h_speed: f64 = if sc.v > 20.0 { 1e-3 } else { 2e-3 };
    let sc = &Sc { v: env("V").unwrap_or(sc.v), edge: env("EDGE").unwrap_or(sc.edge), load: env("LOAD").unwrap_or(sc.load), mode: match (sc.mode, env("DEMAND")) { (Mode::Carve(_), Some(k)) => Mode::Carve(k), (m, _) => m }, ..sc.clone() };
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
    // The step: 1 ms above 20 m/s, and no longer than the snow and edge
    // resolve (`Snowpack::step_limit`, 0010).
    // And split a step wherever the solve strays more than STRAY (κ; 4,
    // 0: never) contact widths from its guess (`World::max_stray`).
    let stray = Some(env("STRAY").unwrap_or(STRAY_WIDTHS)).filter(|&k| k > 0.0).map(|k| k * pack.contact_width(ski.edge.radius, sc.edge.to_radians()));
    let h = env("H").map_or(h_speed.min(pack.step_limit(ski.edge.radius, sc.edge.to_radians())), |x| x * 1e-3);
    let spec = CornerSpec {
        ski,
        pack,
        load: sc.load,
        edge_angle: -sc.edge.to_radians(),
        pitch_kr: 0.0,
        h,
        disc: Discretization::default(),
        columns: ColumnSettings { ring_spacing: env("RING").map_or(0.01, |r| r * 1e-3), round: env("ROUND").map_or(edge_core::ski::COLUMN_ROUND, |r| r * 1e-6), crease_filter: env("FILTER").unwrap_or(0.0), filter_depth: std::env::var("FDEPTH").is_ok(), ..ColumnSettings::default() },
    };
    // Two skis (stance m apart) on a carriage of twice the load: the side
    // force doubles with it.
    let pair = env("PAIR");
    let mut c = match pair {
        Some(st) => Corner::build_pair(&spec, st),
        None => Corner::build(&spec),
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
    if sc.roller > 0.0 {
        c.world.snow.terrain = roller(sc.roller * 1e-3);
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
        let cell = c.world.snow.pack.column_cell();
        c.world.snow.columns = Columns::new(cell);
    }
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
    let mut out = Out { steps: 0, sim: 0.0, wall: 0.0, worst_frame: 0.0, iters: 0.0, line: 0.0, retries: 0, failed: None, behaviour: String::new(), flag: false };
    for i in 0..(0.3 / h).round() as usize {
        if let Err(e) = c.world.step_retry(RETRY_DEPTH) {
            out.failed = Some(format!("settle step {i}: {e:?}"));
            return out;
        }
    }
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
        }
    }
    match sc.mode {
        Mode::Skid(b) => c.launch_at(sc.v, 0.0, b.to_radians()),
        Mode::Carve(_) => c.launch(sc.v, sc.v / r0),
        Mode::Hold(_) => c.launch(0.0, 0.0),
    }
    c.world.t = 0.0;
    if std::env::var("RETRYLOG").is_ok() {
        c.world.retry_log = Some(Vec::new());
    }
    let load_trace = std::env::var("LOADTRACE").is_ok();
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
    let mut path_f = [0.0; 3];
    let (mut frame_wall, mut frame_n) = (0.0, 0);
    for i in 1..=n {
        let trace = env("TRACE").is_some_and(|k| (i as f64 - k).abs() < 3.0);
        if trace {
            c.world.newton_trace = Some(Vec::new());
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
        if i > n / 2 {
            let reps = c.contact().reports();
            let load: f64 = reps.iter().map(|r| r.load).sum();
            if load_trace {
                eprintln!("LOAD {} {:.5} {load:.3}", sc.name, c.world.t);
            }
            l1 += load;
            l2 += load * load;
            nl += 1.0;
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
                curv += (hd - last_head) / ds;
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
        _ => String::new(),
    };
    out
}

fn main() {
    let filters: Vec<String> = std::env::args().skip(1).collect();
    let list: Vec<Sc> = scenarios().into_iter().filter(|s| filters.is_empty() || filters.iter().any(|f| f.strip_prefix('=').map_or(s.name.contains(f.as_str()), |x| s.name == x))).collect();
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
    for sc in &list {
        let o = run(sc, t_run);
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
            o.failed.map_or(String::new(), |f| format!("  FAILED {f}"))
        );
        std::io::stdout().flush().ok();
    }
    println!("mean RT {:.2}, worst frame RT {:.2}, {nflag} behaviour flags, {nfail} failures", sum_rt / list.len() as f64, worst_rt);
}
