//! Headless run of the ski-first session (0018). `T` seconds (default 12);
//! `SCRIPT`: "turns" (default: linked turns from 2 s, edge ±`EDGE`, period
//! `PER` s), "straight", "skid" (a hockey stop at 6 s); `SNOW`, `CELL` (mm),
//! `RING` (mm), `ELEM` (m), `H` (ms). Prints a line every 0.5 s.
use std::sync::Arc;
use std::time::Instant;

use edge_ski::session::{Fidelity, Session};
use edge_ski::terrain::meadow;

fn env(k: &str, d: f64) -> f64 {
    std::env::var(k).map_or(d, |v| v.parse().unwrap())
}

fn main() {
    let area = Arc::new(meadow(env("SEED", 1.0) as u64));
    let fid = Fidelity { cell: env("CELL", 10.0) * 1e-3, ring: env("RING", 40.0) * 1e-3, element: env("ELEM", 0.3), h: env("H", 2.0) * 1e-3 };
    let ski = std::env::var("SKI").unwrap_or("ca".into());
    let mut s = Session::new(area, env("SNOW", 0.0) as u32, &ski, fid);
    let script = std::env::var("SCRIPT").unwrap_or("turns".into());
    let (t_end, edge, per) = (env("T", 12.0), env("EDGE", 0.5), env("PER", 3.0));
    let wall = Instant::now();
    let s0 = edge_core::stats::snapshot();
    let mut retries = 0u64;
    let mut gate = (0.0, 0.0, 0.0);
    let mut v_at: Option<(f64, f64)> = None;
    let mut stop_t: Option<f64> = None;
    let mut worst = 0u32;
    let mut next = 0.0;
    let mut its = 0u64;
    let mut n = 0u64;
    while s.world.t < t_end {
        let t = s.world.t;
        s.input.edge = 0.0;
        s.input.skid = 0.0;
        match script.as_str() {
            "turns" if t > 2.0 => s.input.edge = if ((t - 2.0) / per) as i64 % 2 == 0 { edge } else { -edge },
            // The gate's readings (0001): a held carve and a hockey stop.
            "carve" if t > 1.0 => s.input.edge = edge,
            "stop" if t > env("AT", 4.0) => { s.input.skid = 1.0; s.input.edge = if t > env("AT", 4.0) + 0.3 { -edge } else { 0.0 } }
            "skid" if t > 6.0 => { s.input.skid = 1.0; s.input.edge = if t > 6.4 { -0.6 } else { 0.0 } }
            _ => {}
        }
        if !s.step() {
            println!("step failed at t {:.3}", s.world.t);
            break;
        }
        if t > t_end - env("WIN", 2.0) {
            let st = &s.world.states()[s.body];
            let sp = s.speed();
            gate.0 += sp;
            gate.1 += st.w.z;
            gate.2 += 1.0;
        }
        if script == "stop" && t > env("AT", 4.0) {
            if v_at.is_none() {
                v_at = Some((s.speed(), t));
            }
            if stop_t.is_none() && s.speed() < 0.5 {
                stop_t = Some(t);
            }
        }
        its += s.last.iters as u64;
        retries += s.last.solves.saturating_sub(1) as u64;
        worst = worst.max(s.last.iters);
        n += 1;
        if s.world.t >= next {
            next += env("DT", 0.5);
            let o = &s.brain.out;
            let b = &s.world.bodies[s.body];
            let hz = |p: edge_core::math::Vec3| p.z - s.area.field.height(p.x, p.y);
            let (b0, b1) = (s.world.bodies[s.boots[0]].x, s.world.bodies[s.boots[1]].x);
            let lg = &s.log;
            let tilt = { let z = s.world.states()[s.body].r.col(2); z.y.atan2(z.z).to_degrees() };
            println!("   body {:+.3} boots {:+.3} {:+.3} sep {:.3} tilt {:+5.1} hold {:+4.0}/{:+4.0} (raw {:+5.0}) work {:.0} J  roll {:+4.0}/{:+4.0} side {:+5.0}/{:+5.0} pitch {:+4.0}/{:+4.0} width {:+5.0}",
                hz(b.x), hz(b0), hz(b1), (b0 - b1).norm(), tilt, lg.hold[0], lg.hold[1], lg.hold_raw[0], s.hold_work, lg.roll[0], lg.roll[1], lg.side[0], lg.side[1], lg.pitch[0], lg.pitch[1], lg.width);
            println!("t {:5.2} v {:5.2} x {:6.1} y {:6.1} φbal {:+5.1} φcmd {:+5.1} edge {:+5.1}/{:+5.1} load {:4.0}/{:4.0} goal {:4.0}/{:4.0} cols {}/{} it {:.1}{}",
                s.world.t, s.speed(), b.x.x, b.x.y, o.phi_bal.to_degrees(), o.phi_cmd.to_degrees(), o.edge[0].to_degrees(), o.edge[1].to_degrees(), s.load(0), s.load(1), o.goal[0], o.goal[1], s.last.columns[0], s.last.columns[1], its as f64 / n as f64,
                s.fallen.map_or(String::new(), |f| format!("  FALLEN {f}")));
        }
    }
    let w = wall.elapsed().as_secs_f64();
    let d = edge_core::stats::snapshot().since(&s0);
    let ph: Vec<String> = edge_core::stats::PHASES.iter().zip(d.phase_ns).filter(|(_, t)| *t > 0).map(|(nm, t)| format!("{nm} {:.0}", t as f64 * 1e-6 / s.world.t.max(1e-9))).collect();
    if gate.2 > 0.0 {
        let (v, w) = (gate.0 / gate.2, gate.1 / gate.2);
        println!("gate: last {:.1} s mean speed {v:.2} m/s, yaw rate {w:+.3} rad/s, radius {:.1} m, lateral {:.2} g", env("WIN", 2.0), v / w.abs().max(1e-6), v * w.abs() / 9.81);
    }
    if let Some((v0, t0)) = v_at {
        match stop_t {
            Some(t1) => println!("gate: stop from {v0:.2} m/s in {:.2} s: {:.2} g", t1 - t0, (v0 - 0.5) / (t1 - t0) / 9.81),
            None => println!("gate: no stop from {v0:.2} m/s (now {:.2})", s.speed()),
        }
    }
    println!("ms per game s by phase: {}; retried steps {retries}, most iters {worst}", ph.join(", "));
    println!("game {:.2} s in {:.2} s wall: {:.0} ms per game s, {:.2} iters/step", s.world.t, w, w * 1e3 / s.world.t.max(1e-9), its as f64 / n.max(1) as f64);
}
