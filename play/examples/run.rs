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
            if t > 0.6 {
                let k = ((t - 0.6) / 1.6).floor() as i64;
                c.tip = if k % 2 == 0 { 0.7 } else { -0.7 };
            }
        }
        "flex" => c.flex = if (t * 1.5).floor() as i64 % 2 == 0 { -1.0 } else { 1.0 },
        "rotary" => {
            if t > 0.6 {
                c.rotary = 1.0;
                c.tip = 0.2;
            }
        }
        _ => {}
    }
    c
}

fn main() {
    let name = std::env::args().nth(1).unwrap_or_else(|| "none".into());
    let ski: &'static str = if std::env::var("SKI").as_deref() == Ok("gs") { "gs" } else { "ca" };
    let cfg = Config { fid: edge_play::session::Fidelity::from_env(), seed: env("SEED").map_or(1, |s| s as u64), snow: env("SNOW").map_or(3, |s| s as u32), ski, speed: env("V").unwrap_or(10.0) };
    let tmax = env("T").unwrap_or(6.0);
    let every = env("EVERY").unwrap_or(0.1);
    let t0 = Instant::now();
    let mut s = Session::new(cfg.clone());
    println!("script {name}, snow {}, ski {ski}, cell {:.2} mm, build {:.2} s, curvature bound {:.3} /m", SNOWS[cfg.snow as usize], s.world.snow.columns.cell() * 1e3, t0.elapsed().as_secs_f64(), s.field.curvature_bound());
    println!("{:>6} {:>5} {:>6} {:>7} {:>7} {:>6} {:>6} {:>5} {:>4} {:>4} {:>5} {:>6} {:>6} {:>6} {:>5}", "t", "h ms", "v m/s", "edgeL", "edgeR", "loadL", "loadR", "g", "its", "slv", "trH", "RT", "roll", "pitch", "air");
    let (mut next, mut wall, mut game) = (0.0, 0.0, 0.0);
    let (mut tot_wall, mut tot_game) = (0.0, 0.0);
    let launch_t = 0.4;
    loop {
        let t = s.world.t;
        if t > tmax {
            break;
        }
        s.cmd = script(&name, t - launch_t);
        let w0 = Instant::now();
        let row = match s.step() {
            Ok(r) => r,
            Err(e) => {
                println!("FAILED: {e}");
                break;
            }
        };
        let dw = w0.elapsed().as_secs_f64();
        wall += dw;
        game += row.h;
        tot_wall += dw;
        tot_game += row.h;
        if row.t >= next {
            next += every;
            let st = &s.rider.state;
            println!("{:6.2} {:5.2} {:6.2} {:7.1} {:7.1} {:6.0} {:6.0} {:5.2} {:4} {:4} {:5.2} {:6.2} {:6.1} {:6.1} {:>5}", row.t, row.h * 1e3, row.speed, row.edge[0], row.edge[1], row.load[0], row.load[1], row.g, row.iters, row.solves, s.trunk_height(), wall / game, st.felt_roll.to_degrees(), st.felt_pitch.to_degrees(), if row.airborne { "air" } else { "" });
            wall = 0.0;
            game = 0.0;
        }
        if s.fallen() {
            println!("FALLEN at t {:.2}", row.t);
            break;
        }
    }
    println!("mean RT {:.2} over {:.2} s game", tot_wall / tot_game, tot_game);
}
