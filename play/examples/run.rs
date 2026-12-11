//! Headless run of the prototype's session with scripted commands, for
//! tuning and cost (decision 0013).
//!
//! Usage: run [script] — script is `none` (default), `carve`, `linked`,
//! `flex`, `rotary`. Env: SEED, SNOW (index into `SNOWS`), SKI (gs|ca),
//! V (launch speed, m/s), T (game seconds, default 6), EVERY (s between
//! printed rows, default 0.1), EDGE_THREADS.
use edge_play::session::SNOWS;
use edge_play::{Config, Session};
use edge_rider::Commands;
use std::time::Instant;

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

fn script(name: &str, t: f64) -> Commands {
    let mut c = Commands::default();
    match name {
        "carve" => c.tip = if t > 0.6 { 0.6 } else { 0.0 },
        "linked" => {
            let t0 = env("T0").unwrap_or(0.6);
            if t > t0 {
                let per = env("PERIOD").unwrap_or(1.6);
                let k = ((t - t0) / per).floor() as i64;
                let a = env("TIP").unwrap_or(0.7);
                c.tip = if k % 2 == 0 { a } else { -a };
                c.rotary = env("ROT").unwrap_or(0.0) * c.tip;
            }
        }
        // A player-like stick: tip held at a random level for 0.4–1.5 s at
        // a time (deterministic, PSEED).
        "player" if t > 0.6 => {
            let mut x = env("PSEED").unwrap_or(1.0) as u64 * 2654435761 + 12345;
            let mut lcg = || { x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); (x >> 33) as f64 / (1u64 << 31) as f64 };
            let mut t1 = 0.6;
            let mut tip = 0.0;
            while t1 <= t {
                tip = [-1.0, -0.5, 0.0, 0.5, 1.0][(lcg() * 5.0) as usize % 5];
                t1 += 0.4 + 1.1 * lcg();
            }
            c.tip = tip;
            c.rotary = env("ROT").unwrap_or(0.2) * tip;
        }
        "flex" => c.flex = if (t * 1.5).floor() as i64 % 2 == 0 { -1.0 } else { 1.0 },
        "rotary" if t > 0.6 => {
            c.rotary = 1.0;
            c.tip = 0.2;
        }
        // Flight branch: "skate" pushes are taken in main().
        // Flight branch: CMD="tip,fore_aft,flex,rotary" held from 0.6 s;
        // "stop" skids the skis 90° across the motion from 1.5 s.
        "stop" if t > 1.5 => { c.rotary = 1.0; c.tip = env("STOPTIP").unwrap_or(0.0); }
        // "popstop": crouch, then extend (unweight) and pivot at once.
        "popstop" if t > 0.9 => { c.flex = if t < 1.5 { -1.0 } else { 1.0 }; if t > 1.5 { c.rotary = 1.0; } }
        // Flight branch: the browser check's keys, right 2.5 s then left.
        "keys" if t > 0.6 => {
            c.tip = if t < 3.1 { 1.0 } else { -1.0 };
            c.rotary = 0.2 * c.tip;
        }
        "cmd" if t > 0.6 => {
            let v: Vec<f64> = std::env::var("CMD").unwrap_or_default().split(',').filter_map(|x| x.trim().parse().ok()).collect();
            let g = |k: usize| v.get(k).copied().unwrap_or(0.0);
            c = Commands { tip: g(0), fore_aft: g(1), flex: g(2), rotary: g(3) };
        }
        _ => {}
    }
    c
}

fn main() {
    let name = std::env::args().nth(1).unwrap_or_else(|| "none".into());
    let ski: &'static str = if std::env::var("SKI").as_deref() == Ok("gs") { "gs" } else { "ca" };
    let cfg = Config { fid: edge_play::session::Fidelity::from_env(), seed: env("SEED").map_or(1, |s| s as u64), snow: env("SNOW").map_or(3, |s| s as u32), ski, speed: env("V").unwrap_or(3.0), level: env("LEVEL").map_or(0, |l| l as u32), start: env("SX").map(|x| (x, env("SY").unwrap_or(0.0), env("SH").unwrap_or(0.0).to_radians())) };
    let tmax = env("T").unwrap_or(6.0);
    let every = env("EVERY").unwrap_or(0.1);
    let t0 = Instant::now();
    let mut s = Session::new(cfg.clone());
    println!("script {name}, snow {}, ski {ski}, cell {:.2} mm, build {:.2} s, curvature bound {:.3} /m", SNOWS[cfg.snow as usize], s.world.snow.columns.cell() * 1e3, t0.elapsed().as_secs_f64(), s.field.curvature_bound());
    println!("{:>6} {:>5} {:>6} {:>7} {:>7} {:>6} {:>6} {:>5} {:>4} {:>4} {:>5} {:>6} {:>6} {:>6} {:>5} {:>5} {:>5}", "t", "h ms", "v m/s", "edgeL", "edgeR", "loadL", "loadR", "g", "its", "slv", "trH", "RT", "roll", "pitch", "air", "dL cm", "dR cm");
    let (mut next, mut wall, mut game) = (0.0, 0.0, 0.0);
    let (mut tot_wall, mut tot_game) = (0.0, 0.0);
    let launch_t = 0.4;
    if std::env::var("RETRYLOG").is_ok() {
        s.world.retry_log = Some(Vec::new());
    }
    let (mut win, mut worst) = ((0.0, 0.0), 0.0f64);
    // Wobble metrics (flight build): after 1 s, hops (both skis off the
    // snow for over 20 ms), peak and >3 g time, RMS edge and trunk roll rates.
    let (mut breaks, mut air_t, mut one_t, mut h_prev, mut bounce2) = (0u32, 0.0f64, 0.0f64, f64::NAN, 0.0f64);
    let (mut hops, mut off_t, mut peak_g, mut hi_g, mut e_prev, mut e_rate2, mut roll2, mut nm, mut mt) = (0u32, 0.0f64, 0.0f64, 0.0f64, f64::NAN, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    // GOV=1: the client's effort governor (clients/play/worker.js).
    let gov = std::env::var("GOV").is_ok();
    let (mut gw, mut gg, mut level, mut levels) = (0.0, 0.0, 2u32, [0.0f64; 3]);
    if gov {
        s.set_effort(2);
    }
    if let Some(l) = std::env::var("EFFORT").ok().and_then(|v| v.parse().ok()) {
        s.set_effort(l);
    }
    loop {
        let t = s.world.t;
        if t > tmax {
            break;
        }
        s.cmd = script(&name, t - launch_t);
        if name == "skate" && t - launch_t > 0.6 {
            let k = ((t - launch_t - 0.6) / env("TAP").unwrap_or(0.5)).floor() as i64;
            s.skate(if k % 2 == 0 { -1.0 } else { 1.0 });
        }
        let trace = std::env::var("TRACE").is_ok() && t > 2.0 && t < 2.2;
        if trace {
            s.world.newton_trace = Some(Vec::new());
        }
        let w0 = Instant::now();
        let row = match s.step() {
            Ok(r) => r,
            Err(e) => {
                println!("FAILED: {e}");
                break;
            }
        };
        let dw = w0.elapsed().as_secs_f64();
        if let Some(tr) = s.world.newton_trace.take().filter(|tr| tr.len() >= 10) {
            println!("trace t {:.3}: (r0, alpha, r, corr)", row.t);
            for r in tr {
                println!("   {:.2e} {:.3} {:.2e} {:.2e}", r[0], r[1], r[2], r[3]);
            }
        }
        wall += dw;
        game += row.h;
        tot_wall += dw;
        if gov {
            gw += dw;
            gg += row.h;
            if gg >= 0.25 {
                let load = gw / gg;
                if load > 0.8 && level < 2 {
                    level += 1;
                } else if load < 0.35 && level > 0 {
                    level -= 1;
                }
                s.set_effort(level);
                levels[level as usize] += gg;
                (gw, gg) = (0.0, 0.0);
            }
        }
        if std::env::var("SLOW").is_ok() && dw / row.h > 4.0 {
            println!("  slow step t {:.3}: RT {:.1}, its {}, line evals {}, solves {}, cols {:?}, v {:.1}, air {}", row.t, dw / row.h, row.iters, row.line, row.solves, row.columns, row.speed, row.airborne);
        }
        win.0 += dw;
        win.1 += row.h;
        if win.1 >= 0.25 {
            worst = worst.max(win.0 / win.1);
            win = (0.0, 0.0);
        }
        tot_game += row.h;
        if row.t > 1.0 + launch_t {
            mt += row.h;
            if row.columns == [0, 0] {
                if off_t == 0.0 {
                    breaks += 1;
                }
                off_t += row.h;
                air_t += row.h;
            } else {
                if row.columns[0] == 0 || row.columns[1] == 0 {
                    one_t += row.h;
                }
                if off_t > 0.02 {
                    hops += 1;
                }
                off_t = 0.0;
            }
            peak_g = peak_g.max(row.g);
            if row.g > 3.0 {
                hi_g += row.h;
            }
            let e = 0.5 * (row.edge[0] + row.edge[1]);
            if e_prev.is_finite() {
                e_rate2 += ((e - e_prev) / row.h) * ((e - e_prev) / row.h);
            }
            e_prev = e;
            let tr = &s.world.bodies[s.skier.trunk];
            let vh = tr.v * (1.0 / tr.v.norm().max(1e-6));
            roll2 += tr.w.dot(vh) * tr.w.dot(vh);
            let hh = s.trunk_height();
            if h_prev.is_finite() {
                bounce2 += ((hh - h_prev) / row.h) * ((hh - h_prev) / row.h);
            }
            h_prev = hh;
            nm += 1.0;
        }
        if row.t >= next {
            next += every;
            let st = &s.rider.state;
            println!("{:6.2} {:5.2} {:6.2} {:7.1} {:7.1} {:6.0} {:6.0} {:5.2} {:4} {:4} {:5.2} {:6.2} {:6.1} {:6.1} {:>5} skid {:6.1}", row.t, row.h * 1e3, row.speed, row.edge[0], row.edge[1], row.load[0], row.load[1], row.g, row.iters, row.solves, s.trunk_height(), wall / game, st.felt_roll.to_degrees(), st.felt_pitch.to_degrees(), if row.airborne { "air" } else { "" }, s.skid_deg());
            if std::env::var("DBG_TRUNK").is_ok() {
                let tr = &s.world.bodies[s.skier.trunk];
                let th = s.world.snow.terrain.height(tr.x.x, tr.x.y);
                let n = s.world.snow.terrain.normal(tr.x.x, tr.x.y);
                let legs = s.skier.legs(&s.world);
                let rd = [0, 1].map(|k| legs.legs[k].reading(&s.world.bodies[s.skier.trunk].state(), &s.world.bodies[s.skier.boots[k]].state()));
                let bm: f64 = s.skier.boots.iter().map(|&b| s.world.bodies[b].mass).sum();
                println!("        trunk z-ground {:.3} vn {:+.2} | leg dz cm {:+5.1} {:+5.1}, leg Fz {:6.0} {:6.0} | tgt z {:.3} | trunk mass {:.0} boots+skis? {:.0} landings {}", tr.x.z - th, tr.v.dot(n), rd[0].delta.z * 100.0, rd[1].delta.z * 100.0, -rd[0].force.z, -rd[1].force.z, legs.legs[0].target.pos.z, tr.mass, bm, s.landings);
            }
            let d = s.ski_depth();
            println!("        depth L {:5.1} R {:5.1} cm, cols {:?}; rider w {:.2} lean want {:+5.1} felt {:+5.1} lean {:+5.1} turn {:+5.1}/{:+5.1}", d[0] * 100.0, d[1] * 100.0, row.columns, st.contact, st.lean_want.to_degrees(), st.lean_felt.to_degrees(), st.lean.to_degrees(), st.turn_want, st.turn_felt);
            wall = 0.0;
            if std::env::var("MEMSTAT").is_ok() {
                let c = &s.world.snow.columns;
                println!("    tiles {} disturbed {} unsettled {}", c.tile_count(), c.disturbed(), c.unsettled());
            }
            game = 0.0;
        }
        if s.fallen() {
            let p = s.to_field(s.world.bodies[s.trunk()].x);
            println!("FALLEN at t {:.2} (crash {}, at field {:.1}, {:.1}; last landing {:.1?}, landings {})", row.t, s.crash, p.x, p.y, s.last_landing, s.landings);
            break;
        }
    }
    if std::env::var("POOLSTAT").is_ok() {
        let sn = edge_core::stats::snapshot();
        let tot: u64 = sn.phase_ns.iter().sum();
        for (k, n) in edge_core::stats::PHASES.iter().zip(sn.phase_ns) {
            println!("  {k:20} {:5.1}%", 100.0 * n as f64 / tot.max(1) as f64);
        }
        for (k, n) in edge_core::stats::COUNTS.iter().zip(sn.counts) {
            println!("  {k:20} {n}");
        }
    }
    if let Some(l) = s.world.retry_log.as_ref() {
        for m in l.iter().take(3) {
            println!("RETRY {}", m.lines().take(14).collect::<Vec<_>>().join("\n      "));
        }
    }
    println!("BOUNCE: contact breaks {:.2}/s, both off {:.1}%, one off {:.1}%, trunk height rate rms {:.2} m/s", breaks as f64 / mt.max(1e-9), 100.0 * air_t / mt.max(1e-9), 100.0 * one_t / mt.max(1e-9), (bounce2 / nm.max(1.0)).sqrt());
    println!("WOBBLE over {mt:.1} s: hops {:.2}/s, peak g {peak_g:.1}, >3 g {:.1}%, edge rate rms {:.0} deg/s, trunk roll rate rms {:.0} deg/s", hops as f64 / mt.max(1e-9), 100.0 * hi_g / mt.max(1e-9), (e_rate2 / nm.max(1.0)).sqrt(), (roll2 / nm.max(1.0)).sqrt().to_degrees());
    println!("worst 0.25 s window RT {worst:.2}");
    if gov {
        println!("game s at effort 0-2: {levels:.1?}");
    }
    println!("mean RT {:.2} over {:.2} s game", tot_wall / tot_game, tot_game);
}
