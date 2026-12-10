//! The rider (decision 0018) driven by scripted pad inputs: normal skiing
//! must not crash; extremes may. Per scenario: whether and when the rider
//! fell, the speed at the end, the largest edge and lean, the hand's
//! torque (its meter), the peak snow load and the cost.
//!
//! Usage: ride [filter…]. Env: EDGE_THREADS, HAND (N·m: the balance
//! hand's limit; 0), TRACE (s: print the brain's readings every TRACE s),
//! RECORD (a directory: frames for the replay viewer, as perfsuite).
use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Quat, Vec3, det};
use edge_core::rider::{RiderInput, RiderLegs};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization};
use edge_core::snow::{Columns, HeightField, Snowpack, Terrain};
use std::io::Write;
use std::time::Instant;

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

fn snowpack(k: &str) -> Snowpack {
    match k {
        "stuben" => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        "soft" => Snowpack::soft_piste(),
        "groomed" => Snowpack::groomed(),
        "hard" => Snowpack::hard_piste(),
        "ice" => Snowpack::glacier(),
        _ => panic!("snow {k}"),
    }
}

#[derive(Clone, Copy)]
enum Ground {
    Flat,
    /// A ridge across the launch heading (m high, m half-width, m ahead).
    Ridge(f64, f64, f64),
    /// A kicker: a ramp up `h` m over `l` m starting `x0` m ahead, then a
    /// drop back to the base over 1 m.
    Kicker(f64, f64, f64),
}

fn terrain(g: Ground) -> Terrain {
    let (d, x0, y0) = (0.25, -10.0, -40.0);
    let (nx, ny) = (281, 321);
    let f = |x: f64| -> f64 {
        match g {
            Ground::Flat => 0.0,
            Ground::Ridge(a, w, xc) => {
                let u = (x - xc) / w;
                let b = (1.0 - u * u).max(0.0);
                a * b * b * b
            }
            Ground::Kicker(h, l, s) => {
                let u = (x - s) / l;
                if u <= 0.0 {
                    0.0
                } else if u <= 1.0 {
                    // A circular-ish transition: h·u², steepening to the lip.
                    h * u * u
                } else {
                    (h * (1.0 - (x - s - l) / 1.0)).max(0.0)
                }
            }
        }
    };
    let z: Vec<f64> = (0..nx * ny).map(|k| f(x0 + (k % nx) as f64 * d)).collect();
    Terrain::field(Vec3::new(x0, y0, 0.0), std::sync::Arc::new(HeightField::new(nx, ny, d, z)))
}

type Script = fn(f64) -> RiderInput;

#[derive(Clone)]
struct Sc {
    name: &'static str,
    snow: &'static str,
    /// Slope (deg) and the fall line's angle left of the launch heading.
    slope: f64,
    fall: f64,
    v: f64,
    ground: Ground,
    t: f64,
    /// Expected to fall (an extreme).
    falls: bool,
    input: Script,
}

fn none(_: f64) -> RiderInput {
    RiderInput::default()
}

/// A stick held between t0 and t1.
fn stick(t: f64, t0: f64, t1: f64, x: f64) -> f64 {
    if t >= t0 && t < t1 { x } else { 0.0 }
}

/// Linked turns: the stick swings ±`a` every `p` s from t = 0.4 s.
fn linked(t: f64, a: f64, p: f64) -> f64 {
    if t < 0.4 {
        return 0.0;
    }
    let k = ((t - 0.4) / p) as i64;
    if k % 2 == 0 { a } else { -a }
}

fn scenarios() -> Vec<Sc> {
    let b = Sc { name: "", snow: "stuben", slope: 0.0, fall: 0.0, v: 0.0, ground: Ground::Flat, t: 3.0, falls: false, input: none };
    vec![
        Sc { name: "stand", t: 1.5, ..b.clone() },
        Sc { name: "straight slope15 v10", slope: 15.0, v: 10.0, ..b.clone() },
        Sc { name: "turn-in left flat v12", v: 12.0, input: |t| RiderInput { turn: stick(t, 0.4, 9.0, 0.6), ..Default::default() }, ..b.clone() },
        Sc { name: "turn-in right flat v12 full", v: 12.0, input: |t| RiderInput { turn: stick(t, 0.4, 9.0, -1.0), ..Default::default() }, ..b.clone() },
        Sc { name: "linked slope15 v12", slope: 15.0, v: 12.0, t: 6.0, input: |t| RiderInput { turn: linked(t, 0.6, 1.4), ..Default::default() }, ..b.clone() },
        Sc { name: "linked slope25 v14 full", slope: 25.0, v: 14.0, t: 6.0, input: |t| RiderInput { turn: linked(t, 1.0, 1.2), ..Default::default() }, ..b.clone() },
        Sc { name: "hockey stop left flat v12", v: 12.0, input: |t| RiderInput { rot_left: stick(t, 0.4, 9.0, 1.0), turn: stick(t, 0.7, 9.0, 0.7), ..Default::default() }, ..b.clone() },
        Sc { name: "skid turn left flat v12", v: 12.0, input: |t| RiderInput { turn: stick(t, 0.4, 9.0, 0.5), rot_left: stick(t, 1.0, 9.0, 0.4), ..Default::default() }, ..b.clone() },
        Sc { name: "pressed carve right flat v14", v: 14.0, input: |t| RiderInput { turn: stick(t, 0.4, 9.0, -0.7), rot_left: stick(t, 1.2, 9.0, 1.0), ..Default::default() }, ..b.clone() },
        Sc { name: "wedge slope10 v3", slope: 10.0, v: 3.0, input: |t| RiderInput { rot_left: stick(t, 0.2, 9.0, 0.5), rot_right: stick(t, 0.2, 9.0, 0.5), ..Default::default() }, ..b.clone() },
        Sc { name: "tuck straight slope15 v12", slope: 15.0, v: 12.0, input: |t| RiderInput { legs: stick(t, 0.3, 9.0, -1.0), ..Default::default() }, ..b.clone() },
        Sc { name: "jump flat v10", v: 10.0, input: |t| RiderInput { legs: if t < 0.5 { 0.0 } else if t < 0.9 { -1.0 } else if t < 1.4 { 1.0 } else { 0.0 }, ..Default::default() }, ..b.clone() },
        Sc { name: "roller400 v12", v: 12.0, ground: Ground::Ridge(0.4, 3.0, 6.0), ..b.clone() },
        Sc { name: "kicker0.5 v12", v: 12.0, ground: Ground::Kicker(0.5, 3.0, 6.0), t: 3.5, ..b.clone() },
        Sc { name: "turn ice slope20 v12", snow: "ice", slope: 20.0, v: 12.0, t: 4.0, input: |t| RiderInput { turn: linked(t, 0.7, 1.4), ..Default::default() }, ..b.clone() },
        // Extremes: expected to throw the rider.
        Sc { name: "edge catch (trigger then stick right) v12", v: 12.0, falls: true, input: |t| RiderInput { rot_left: stick(t, 0.4, 9.0, 1.0), turn: stick(t, 0.9, 9.0, -1.0), ..Default::default() }, ..b.clone() },
        Sc { name: "kicker1.5 v16 stiff no landing", v: 16.0, ground: Ground::Kicker(1.5, 3.0, 6.0), t: 4.0, falls: true, input: |t| RiderInput { legs: stick(t, 0.0, 9.0, 1.0), fore: stick(t, 0.0, 9.0, -1.0), ..Default::default() }, ..b.clone() },
    ]
}

struct Out {
    fell: Option<f64>,
    failed: Option<String>,
    v_end: f64,
    edge_max: f64,
    lean_max: f64,
    hand_max: f64,
    load_max: f64,
    air_max: f64,
    /// The snow's force along the normal, time-averaged over the run, over
    /// the weight's normal part m·g·cos(slope): 1 when the loads come from
    /// the body's weight alone (the drive released, the hand off).
    n_over_w: f64,
    ms_step: f64,
    rt: f64,
}

fn run(sc: &Sc) -> Out {
    let ski = mossner_ski("gs");
    let pack = snowpack(sc.snow);
    // The step and the stray for the hardest edge the rider uses (60°).
    let e_ref = 60f64.to_radians();
    let h = 2e-3f64.min(pack.step_limit(ski.edge.radius, e_ref));
    let stray = 4.0 * pack.contact_width(ski.edge.radius, e_ref);
    let spec = CornerSpec { ski, pack, load: 43.0, edge_angle: 0.0, pitch_kr: 0.0, h, disc: Discretization::default(), columns: ColumnSettings { ring_spacing: 0.01, ..ColumnSettings::default() } };
    let (mut c, mut rider) = Corner::build_rider(&spec, 0.0);
    rider.hand_max = env("HAND").unwrap_or(rider.hand_max);
    // STEER=1: the body balances by steering alone (no skis-first cheat).
    if std::env::var("STEER").is_ok() {
        (rider.skis_first, rider.hand_max) = (false, env("HAND").unwrap_or(0.0));
    }
    // Tuning overrides: OMEGA, ZETA, LRATE (deg/s), LACC (deg/s²), AMAX (deg).
    rider.omega = env("OMEGA").unwrap_or(rider.omega);
    rider.zeta = env("ZETA").unwrap_or(rider.zeta);
    rider.lean_rate_max = env("LRATE").map_or(rider.lean_rate_max, f64::to_radians);
    rider.lean_acc_max = env("LACC").map_or(rider.lean_acc_max, f64::to_radians);
    rider.alpha_max = env("AMAX").map_or(rider.alpha_max, f64::to_radians);
    rider.predict = env("PRED").unwrap_or(rider.predict);
    // Leg overrides: KXY, CXY (N/m, N·s/m: fore-aft and across the boot),
    // KR, CR (N·m/rad, N·m·s/rad: roll and pitch).
    if let Some(legs) = c.rider.map(|r| r.legs) {
        for leg in &mut c.world.system_mut::<RiderLegs>(legs).legs {
            if let Some(k) = env("KXY") {
                (leg.p.k[0], leg.p.k[1]) = (k, k);
            }
            if let Some(cc) = env("CXY") {
                (leg.p.c[0], leg.p.c[1]) = (cc, cc);
            }
            if let Some(k) = env("KR") {
                (leg.p.k[3], leg.p.k[4]) = (k, k);
            }
            if let Some(cc) = env("CR") {
                (leg.p.c[3], leg.p.c[4]) = (cc, cc);
            }
        }
    }
    if !matches!(sc.ground, Ground::Flat) {
        c.world.snow.terrain = terrain(sc.ground);
    }
    let cell = c.world.snow.pack.column_cell();
    c.world.snow.columns = Columns::new(cell);
    if stray.is_finite() {
        c.world.max_stray = Some(stray);
    }
    let (sa, ca) = (det::sin(sc.slope.to_radians()), det::cos(sc.slope.to_radians()));
    let (sf, cf) = (det::sin(sc.fall.to_radians()), det::cos(sc.fall.to_radians()));
    println!("  h {:.2} ms", h * 1e3);
    let mut out = Out { fell: None, failed: None, v_end: 0.0, edge_max: 0.0, lean_max: 0.0, hand_max: 0.0, load_max: 0.0, air_max: 0.0, n_over_w: 0.0, ms_step: 0.0, rt: 0.0 };
    // Settle on the flat with the roll held, then tilt and go.
    for i in 0..(0.3 / h).round() as usize {
        if let Err(e) = c.world.step_retry(RETRY_DEPTH) {
            out.failed = Some(format!("settle step {i}: {e:?}"));
            return out;
        }
    }
    c.world.gravity = Vec3::new(9.81 * sa * cf, 9.81 * sa * sf, -9.81 * ca);
    {
        let d = c.drive_mut();
        (d.k_r, d.c_r, d.c_v, d.c_lat, d.lateral, d.speed) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    c.launch(sc.v, 0.0);
    c.world.t = 0.0;
    let trace = env("TRACE");
    let rec_dir = std::env::var("RECORD").ok();
    let mut rec: Vec<f32> = Vec::new();
    let per_frame = ((1.0 / 60.0) / h).round() as usize;
    let n = (sc.t / h).round() as usize;
    let mut next_trace = env("TFROM").unwrap_or(0.0);
    let mut wall = 0.0;
    let mut steps = 0;
    let (mut n_sum, mut w_sum) = (0.0, 0.0);
    for i in 0..n {
        let t = c.world.t;
        let inp = (sc.input)(t);
        let s = c.rider_sense();
        let tg = rider.control(h, &inp, &s);
        let hand = rider.hand;
        c.rider_apply(&tg, hand);
        let load = s.load[0] + s.load[1];
        out.load_max = out.load_max.max(load / (s.mass * 9.81));
        n_sum += s.snow_force.dot(s.normal);
        w_sum += -s.mass * s.gravity.dot(s.normal);
        out.edge_max = out.edge_max.max(rider.edge_actual.abs());
        out.lean_max = out.lean_max.max(rider.lean.abs());
        out.hand_max = out.hand_max.max(hand.norm());
        out.air_max = out.air_max.max(rider.air);
        if rider.fallen && out.fell.is_none() {
            out.fell = Some(t);
        }
        if let Some(dt) = trace
            && t >= next_trace
        {
            next_trace += dt;
            let v = s.com_v.norm();
            // TLEGS=1: per leg [left, right] the hip–ankle length, its
            // target, and the hip's target across the boot.
            if std::env::var("TLEGS").is_ok()
                && let Some(id) = c.rider.map(|r| r.legs)
            {
                let st = c.world.states();
                let mut line = String::from("      legs");
                for leg in &c.world.system::<RiderLegs>(id).legs {
                    let (hp, an) = leg.ends(&st[leg.boot], &st[leg.trunk]);
                    line += &format!("  len {:.3} tgt {:.3} y {:+.3} pre {:4.0}", (hp - an).norm(), leg.target_hip.norm(), leg.target_hip.y, leg.preload);
                }
                println!("{line}");
            }
            println!(
                "    t {t:5.2} v {v:5.2} edge {:+5.1}/{:+5.1} lean {:+5.1} tgt {:+5.1} f {:+5.1} ang {:+5.1} hc {:.2} κ {:.2} load {:.2}/{:.2} g skid {:.2} mode {:?} hand {:5.0}{}",
                rider.edge.to_degrees(),
                rider.edge_actual.to_degrees(),
                rider.lean.to_degrees(),
                rider.lean_target.to_degrees(),
                rider.lean_force.to_degrees(),
                rider.angulation.to_degrees(),
                rider.height,
                rider.kappa_read,
                s.load[0] / (s.mass * 9.81),
                s.load[1] / (s.mass * 9.81),
                rider.skid,
                rider.mode(),
                hand.norm(),
                if rider.fallen { " FALLEN" } else { "" }
            );
        }
        let t0 = Instant::now();
        let res = c.world.step_retry(RETRY_DEPTH);
        wall += t0.elapsed().as_secs_f64();
        steps += 1;
        if let Err(e) = res {
            out.failed = Some(format!("step {i} (t {t:.3}): {e:?}"));
            break;
        }
        if rec_dir.is_some() && i % per_frame == 0 {
            record(&c, &mut rec);
        }
    }
    let s = c.rider_sense();
    out.v_end = s.com_v.norm();
    out.n_over_w = n_sum / w_sum.max(1e-9);
    out.ms_step = wall * 1e3 / steps.max(1) as f64;
    out.rt = wall / (steps.max(1) as f64 * h);
    if let Some(d) = rec_dir {
        let _ = (d, rec);
    }
    out
}

/// RECORD: placeholder (the rider's frames for the viewer; see perfsuite).
fn record(c: &Corner, out: &mut Vec<f32>) {
    let b = &c.world.bodies[c.carriage];
    let q = Quat::from_mat(&b.rot());
    out.extend([c.world.t, b.x.x, b.x.y, b.x.z, q.w, q.x, q.y, q.z].map(|v| v as f32));
    let st = c.world.states();
    if let Some(id) = c.rider.map(|r| r.legs) {
        for leg in &c.world.system::<RiderLegs>(id).legs {
            let (hp, an) = leg.ends(&st[leg.boot], &st[leg.trunk]);
            out.extend([hp.x, hp.y, hp.z, an.x, an.y, an.z].map(|v| v as f32));
        }
    }
    let _ = c.world.system::<ColumnContact>(c.contact);
}

fn main() {
    let filters: Vec<String> = std::env::args().skip(1).collect();
    let list: Vec<Sc> = scenarios().into_iter().filter(|s| filters.is_empty() || filters.iter().any(|f| s.name.contains(f.as_str()))).collect();
    println!("ride: {} scenarios, {}, threads {}", list.len(), if std::env::var("STEER").is_ok() { "balance by steering" } else { "skis first" }, std::env::var("EDGE_THREADS").unwrap_or("auto".into()));
    let (mut ok, mut bad) = (0, 0);
    for sc in &list {
        println!("{}", sc.name);
        std::io::stdout().flush().ok();
        let o = run(sc);
        let verdict = match (o.fell, sc.falls) {
            _ if o.failed.is_some() => "SOLVE FAILED",
            (None, false) => "ok: skied it",
            (Some(_), true) => "ok: fell as expected",
            (Some(_), false) => "FELL",
            (None, true) => "survived an extreme",
        };
        if verdict.starts_with("ok") { ok += 1 } else { bad += 1 }
        println!(
            "  {verdict}{}  v_end {:.1} m/s  edge≤{:.0}° lean≤{:.0}°  load≤{:.2} g  air≤{:.2} s  N̄/W {:.3}  hand≤{:.0} N·m  {:.2} ms/step RT {:.2}{}",
            o.fell.map_or(String::new(), |t| format!(" at {t:.2} s")),
            o.v_end,
            o.edge_max.to_degrees(),
            o.lean_max.to_degrees(),
            o.load_max,
            o.air_max,
            o.n_over_w,
            o.hand_max,
            o.ms_step,
            o.rt,
            o.failed.map_or(String::new(), |f| format!("  {f}"))
        );
        std::io::stdout().flush().ok();
    }
    println!("{ok} as expected, {bad} not");
}
