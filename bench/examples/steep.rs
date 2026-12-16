//! Steep terrain: one ski on a real slope against the same ski on flat snow
//! under tilted gravity (decision 0024).
//!
//! Gravity's own stress in the snow (ρgh ≈ 300 Pa at 0.1 m) is three or more
//! orders below a ski's, so a ski on a uniform slope must behave as on flat
//! snow with gravity tilted by the slope. The benches use that frame and it
//! is exact. Here the same carriage is also built with the slope in the
//! terrain: the whole rig is rotated so that gravity is vertical and the snow
//! is the plane `Terrain::slope`, and every reading is taken back in the
//! snow's frame. Any difference is the contact's dependence on which way is
//! down: vertical columns until 0024, now columns along the snow's normal.
//! What remains is the lattice: the plan grid spaces the columns c/cos α
//! apart along the fall line, so the terrain frame lays it out at the
//! plan cell c·cos α (`Snowpack::plan_cell`, 0024 stage 4), α the
//! terrain's steepest.
//!
//! Usage: steep [filter…]. Each scenario runs in both frames ("grav", the
//! reference, and "terrain") and prints the drift (a hold), the glide μ (a
//! run), the settle depth along the snow normal (relative to the
//! reference's) and the cost. The rollover (30° into 50°, curved terrain)
//! has no reference and runs in the terrain frame only: it prints the snow
//! force's largest change in one step and the solves retried.
//! Env: EDGE_THREADS, T (s after a 0.3 s settle), CELL (mm), FRAME (grav or
//! terrain: only that one), SWEEP=0 (no step sweep), TCELL (mm: the
//! terrain frame's plan cell itself; by default c·cos α, which matches
//! the reference's spacing across a held edge),
//! NORMAL=0 (vertical columns on the slope, as before 0024).

use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Mat3, Quat, Vec3, det};
use edge_core::ski::{ColumnSettings, Discretization};
use edge_core::snow::{Columns, HeightField, Snowpack, Terrain};
use std::sync::Arc;
use std::time::Instant;

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    /// At rest across the slope, edged into the hill.
    Hold,
    /// Straight down the fall line, flat, launched at 10 m/s.
    Run,
    /// Heading down the fall line, launched at 10 m/s at this slip angle
    /// (deg) toward the downhill-facing base: a skid, the heading held.
    Skid(f64),
    /// Flat down the fall line from 30° over a rollover into 50° (curved
    /// terrain, 0024 stage 3), launched at 6 m/s. No exact reference: the
    /// terrain frame alone, read for smoothness.
    Rollover,
}

struct Sc {
    name: String,
    snow: &'static str,
    slope: f64,
    edge: f64,
    kind: Kind,
}

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().map(|v| v.parse().unwrap_or_else(|_| panic!("{k}={v}")))
}

fn scenarios() -> Vec<Sc> {
    let mut v = Vec::new();
    for (slope, edges) in [(15.0, vec![30.0]), (30.0, vec![35.0, 45.0]), (45.0, vec![50.0, 60.0]), (60.0, vec![65.0]), (70.0, vec![75.0])] {
        for &e in &edges {
            for snow in ["stuben", "hard"] {
                v.push(Sc { name: format!("hold slope{slope} e{e} {snow}"), snow, slope, edge: e, kind: Kind::Hold });
            }
        }
    }
    for slope in [15.0, 30.0, 45.0, 60.0] {
        v.push(Sc { name: format!("run slope{slope} e0 stuben"), snow: "stuben", slope, edge: 0.0, kind: Kind::Run });
    }
    for snow in ["stuben", "hard"] {
        v.push(Sc { name: format!("rollover 30to50 e0 {snow}"), snow, slope: 30.0, edge: 0.0, kind: Kind::Rollover });
    }
    // Sideslips (edged below the hold) and skids: the sweep at work.
    for (slope, e) in [(30.0, 20.0), (45.0, 30.0), (60.0, 40.0), (70.0, 50.0)] {
        for snow in ["stuben", "hard"] {
            v.push(Sc { name: format!("slip slope{slope} e{e} {snow}"), snow, slope, edge: e, kind: Kind::Hold });
            v.push(Sc { name: format!("skid slope{slope} s45 e{e} {snow}"), snow, slope, edge: e, kind: Kind::Skid(45.0) });
        }
    }
    v
}

struct Out {
    /// Snow-frame drift (mm) over the run, the glide μ, or a skid's speed
    /// at the end (m/s).
    val: f64,
    /// The carriage's height along the snow normal after the settle (mm).
    z_settle: f64,
    ms_step: f64,
    failed: Option<String>,
}

/// The rollover: 30° down to u₀ = 3 m along the fall line (u = −x), then
/// the pitch eases to 50° over 6 m (smoothstep in u), then 50°. A cubic
/// B-spline field at 0.1 m (it reproduces the plane exactly), z = 0 at the
/// start as `Terrain::slope` has it. The crest's radius is about 22 m.
fn rollover() -> Terrain {
    let (u0, l) = (3.0, 6.0);
    let theta = |u: f64| {
        let s = ((u - u0) / l).clamp(0.0, 1.0);
        (30.0 + 20.0 * s * s * (3.0 - 2.0 * s)).to_radians()
    };
    let (sp, x0, x1, y0, y1) = (0.1, -45.0, 3.0, -3.0, 3.0);
    let (nx, ny) = (((x1 - x0) / sp) as usize + 1, ((y1 - y0) / sp) as usize + 1);
    // h(u) = −∫₀ᵘ tan θ, by the midpoint rule at 1 mm.
    let h = |u: f64| {
        if u <= 0.0 {
            return -u * det::tan(theta(0.0));
        }
        let n = (u / 1e-3).ceil() as usize;
        let du = u / n as f64;
        -(0..n).map(|k| det::tan(theta((k as f64 + 0.5) * du)) * du).sum::<f64>()
    };
    let row: Vec<f64> = (0..nx).map(|i| h(-(x0 + i as f64 * sp))).collect();
    let z: Vec<f64> = (0..ny).flat_map(|_| row.iter().copied()).collect();
    Terrain::field(Vec3::new(x0, y0, 0.0), Arc::new(HeightField::new(nx, ny, sp, z)))
}

/// The rotation taking the reference frame (flat snow, downhill along +x)
/// to the terrain frame (`Terrain::slope`: gravity −z, downhill along −x).
fn frame(slope: f64) -> Mat3 {
    let (s, c) = (det::sin(slope), det::cos(slope));
    Mat3::from_cols(Vec3::new(-c, 0.0, -s), Vec3::new(0.0, -1.0, 0.0), Vec3::new(-s, 0.0, c))
}

fn run(sc: &Sc, tilt_terrain: bool) -> Out {
    let pack = match sc.snow {
        "hard" => Snowpack::hard_piste(),
        _ => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
    };
    let ski = mossner_ski("gs");
    let e = sc.edge.to_radians();
    let h = 2e-3_f64.min(pack.step_limit(ski.edge.radius, e));
    let spec = CornerSpec { ski, pack, load: 43.0, edge_angle: -e, pitch_kr: 0.0, h, disc: Discretization::default(), columns: ColumnSettings { coarse: env("COARSE").map_or(ColumnSettings::default().coarse, |k| k as u8), coarse_res: env("COARSE_N").unwrap_or(ColumnSettings::default().coarse_res), step_sweep: env("SWEEP").is_none_or(|v| v != 0.0), slope_frame: env("NORMAL").is_none_or(|v| v != 0.0), ..ColumnSettings::default() } };
    let mut c = Corner::build(&spec);
    // The snow's cell (CELL, or the snow's own), laid out in plan at
    // c·cos α for the steepest terrain (0024 stage 4): the same spacing
    // in the snow along the fall line as the reference's. TCELL sets the
    // terrain frame's plan cell itself.
    let steepest = if !tilt_terrain { 0.0 } else if sc.kind == Kind::Rollover { rollover().max_slope() } else { sc.slope.to_radians() };
    let cell = env("CELL").map_or(c.world.snow.pack.plan_cell(steepest), |x| x * 1e-3 * det::cos(steepest));
    let cell = if tilt_terrain { env("TCELL").map_or(cell, |x| x * 1e-3) } else { cell };
    c.world.snow.columns = Columns::new(cell);
    // Downhill: −y in the reference frame for a hold (the carriage heads
    // +x, its left edge uphill), +x for a run.
    let fall = if sc.kind == Kind::Hold { -90f64.to_radians() } else { 0.0 };
    let skid = match sc.kind {
        Kind::Skid(s) => Some(s.to_radians()),
        _ => None,
    };
    let (sa, ca) = (det::sin(sc.slope.to_radians()), det::cos(sc.slope.to_radians()));
    let g_ref = Vec3::new(9.81 * sa * det::cos(fall), 9.81 * sa * det::sin(fall), -9.81 * ca);
    // Reference → world: R0·Rz(−fall).
    let r = if tilt_terrain { frame(sc.slope.to_radians()).mul(&Mat3::exp_rot(Vec3::new(0.0, 0.0, -fall))) } else { Mat3::identity() };
    let rq = Quat::from_mat(&r);
    if tilt_terrain {
        for b in c.world.bodies.iter_mut() {
            b.x = r.mul_vec(b.x);
            b.q = (rq * b.q).normalized();
            b.v = r.mul_vec(b.v);
            b.w = r.mul_vec(b.w);
            b.reset_history();
        }
        c.world.snow.terrain = if sc.kind == Kind::Rollover { rollover() } else { Terrain::slope(Vec3::ZERO, sc.slope.to_radians(), vec![]) };
        c.world.gravity = r.mul_vec(g_ref);
        let d = c.drive_mut();
        d.n = r.mul_vec(d.n);
        d.yaw_dir = r.mul_vec(d.yaw_dir);
    } else {
        c.world.gravity = g_ref;
    }
    // Readings in the reference frame.
    let back = |v: Vec3| r.tmul_vec(v);
    {
        let d = c.drive_mut();
        d.c_lat = 0.0;
        d.pitch_free = true;
        d.speed = 0.0;
        d.lateral = 0.0;
        d.c_v = 0.0;
    }
    let mut out = Out { val: f64::NAN, z_settle: f64::NAN, ms_step: f64::NAN, failed: None };
    for i in 0..(0.3 / h).round() as usize {
        if let Err(e) = c.world.step_retry(RETRY_DEPTH) {
            out.failed = Some(format!("settle step {i}: {e:?}"));
            return out;
        }
    }
    out.z_settle = back(c.world.bodies[c.carriage].x).z * 1e3;
    if sc.kind != Kind::Hold {
        // Launch along the fall line in the reference frame, or at the
        // slip angle from it toward −y (the uphill edge, +y, trailing).
        let s = skid.unwrap_or(0.0);
        let v = if sc.kind == Kind::Rollover { 6.0 } else { 10.0 };
        let v0 = r.mul_vec(Vec3::new(v * det::cos(s), -v * det::sin(s), 0.0));
        for b in c.world.bodies.iter_mut() {
            b.v = v0;
            b.w = Vec3::ZERO;
            b.reset_history();
        }
    }
    c.world.t = 0.0;
    let t_end = env("T").unwrap_or(1.0);
    let n = (t_end / h).round() as usize;
    let x0 = back(c.world.bodies[c.carriage].x);
    let mut speeds = Vec::new();
    // The rollover: the snow force's largest change in a step after the
    // launch's first 0.1 s, and where; its mean; the solves past one a step.
    let (mut f_prev, mut df_max, mut u_max, mut f_sum, mut retries) = (None::<Vec3>, 0.0f64, 0.0, 0.0, 0usize);
    let wall = Instant::now();
    for i in 0..n {
        match c.world.step_retry(RETRY_DEPTH) {
            Err(e) => {
                out.failed = Some(format!("step {i} (t {:.3}): {e:?}", c.world.t));
                return out;
            }
            Ok((_, solves)) => retries += solves.saturating_sub(1),
        }
        if sc.kind == Kind::Rollover {
            let f = c.contact().reports().iter().fold(Vec3::ZERO, |a, r| a + r.force);
            if let Some(p) = f_prev
                && c.world.t > 0.1
                && (f - p).norm() > df_max
            {
                df_max = (f - p).norm();
                u_max = -c.world.bodies[c.carriage].x.x;
            }
            f_sum += f.norm();
            f_prev = Some(f);
        }
        if sc.kind == Kind::Run && i % 10 == 0 {
            speeds.push((c.world.t, back(c.world.bodies[c.carriage].v).x));
        }
    }
    out.ms_step = wall.elapsed().as_secs_f64() * 1e3 / n as f64;
    let x1 = back(c.world.bodies[c.carriage].x);
    out.val = match sc.kind {
        Kind::Hold => ((x1.x - x0.x) * (x1.x - x0.x) + (x1.y - x0.y) * (x1.y - x0.y)).sqrt() * 1e3,
        Kind::Skid(_) => back(c.world.bodies[c.carriage].v).norm(),
        Kind::Rollover => {
            println!("  {}: snow force mean {:.1} N, largest change in a step {:.2} N (at u = {:.2} m), {} extra solves, carriage at u = {:.1} m", sc.name, f_sum / n as f64, df_max, u_max, retries, -c.world.bodies[c.carriage].x.x);
            c.world.bodies[c.carriage].v.norm()
        }
        Kind::Run => {
            // a = g(sin α − μ cos α), fitted over the second half.
            let pts: Vec<&(f64, f64)> = speeds.iter().filter(|p| p.0 >= 0.5 * t_end).collect();
            let k = pts.len() as f64;
            let (st, sv) = pts.iter().fold((0.0, 0.0), |a, p| (a.0 + p.0, a.1 + p.1));
            let (mt, mv) = (st / k, sv / k);
            let (num, den) = pts.iter().fold((0.0, 0.0), |a, p| (a.0 + (p.0 - mt) * (p.1 - mv), a.1 + (p.0 - mt) * (p.0 - mt)));
            let a = num / den;
            (9.81 * sa - a) / (9.81 * ca)
        }
    };
    out
}

fn main() {
    let filters: Vec<String> = std::env::args().skip(1).collect();
    let only = std::env::var("FRAME").ok();
    println!("{:<30} {:>8} {:>10} {:>10} {:>9}  {:>8} {:>10} {:>10} {:>9}", "scenario", "grav", "z mm", "ms/step", "", "terrain", "Δz mm", "ms/step", "");
    for sc in scenarios().into_iter().filter(|s| filters.is_empty() || filters.iter().any(|f| s.name.contains(f.as_str()))) {
        let what = match sc.kind {
            Kind::Hold => "drift mm",
            Kind::Run => "μ",
            Kind::Skid(_) | Kind::Rollover => "v m/s",
        };
        // Curved terrain has no tilted-gravity reference: the rollover runs
        // in the terrain frame only.
        let g = (only.as_deref() != Some("terrain") && sc.kind != Kind::Rollover).then(|| run(&sc, false));
        let t = (only.as_deref() != Some("grav")).then(|| run(&sc, true));
        let show = |o: &Option<Out>, z0: f64| match o {
            None => format!("{:>8} {:>10} {:>10}", "-", "-", "-"),
            Some(Out { failed: Some(f), .. }) => format!("FAILED {}", &f[..f.len().min(60)]),
            Some(o) => format!("{:>8.3} {:>10.3} {:>10.2}", o.val, o.z_settle - z0, o.ms_step),
        };
        let z0 = g.as_ref().map_or(0.0, |o| o.z_settle);
        println!("{:<30} {}  {:<9} {}  {}", sc.name, show(&g, 0.0), what, show(&t, z0), what);
    }
}
