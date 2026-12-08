//! Cornering bench (0007): one Mössner ski on a carriage on flat snow, yaw
//! free, edge angle held, speed held, a set side force toward the inside
//! of the turn. Reports the path radius against the ski's own edge line in
//! the snow (R_e), and the yaw rate against v/R_e. A carving ski runs at
//! R_path ≈ R_e and ω ≈ v/R_e for any side force the snow can hold.
//!
//! Usage: cornering gs|ca
//! Env: F (side force toward the inside, N; default 0), V (m/s, 3), LOAD
//! (kg, 43), HV (N/mm³, Table 1), EDGE (deg, 35), T (s after launch, 2),
//! H (ms, 2), PITCH_KR (N·m/rad, 0), CELL (memory cell, mm; 2), MU_K,
//! MU_CRUSH, SWEEP.
use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::det;
use edge_core::ski::{ContactSettings, Discretization};
use edge_core::snow::{Memory, Snowpack};

/// Per report row: path radius, ω/(v/R_e), slip, R_e.
type Row = (f64, f64, f64, f64);

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

fn main() {
    let which = std::env::args().nth(1).unwrap_or("gs".into());
    let hv = env("HV").unwrap_or(if which == "gs" { 0.670 } else { 0.120 });
    let mut pack = Snowpack::mossner("Stuben (Mössner 2014 Table 1)", hv * 1e9);
    if let Some(m) = env("MU_K") {
        pack.mu_kinetic = m;
        pack.mu_static = pack.mu_static.max(m);
    }
    if let Some(m) = env("MU_CRUSH") {
        pack.mu_crush = m;
    }
    let (f_side, speed, load, edge) = (env("F").unwrap_or(0.0), env("V").unwrap_or(3.0), env("LOAD").unwrap_or(43.0), env("EDGE").unwrap_or(35.0));
    let h = env("H").unwrap_or(2.0) * 1e-3;
    let spec = CornerSpec {
        ski: mossner_ski(&which),
        pack,
        load,
        edge_angle: -edge.to_radians(),
        pitch_kr: env("PITCH_KR").unwrap_or(0.0),
        h,
        disc: Discretization::default(),
        contact: ContactSettings { step_sweep: std::env::var("SWEEP").as_deref() != Ok("0"), ..ContactSettings::default() },
    };
    let mut c = Corner::build(&spec);
    if let Some(cell) = env("CELL") {
        c.world.snow.memory = Memory::new(cell * 1e-3);
    }
    println!("cornering {which}: H {hv} N/mm³, load {load} kg, edge {edge}°, v {speed} m/s, side force {f_side:+} N, h {} ms", h * 1e3);
    let wall = std::time::Instant::now();
    for i in 0..(0.3 / h).round() as usize {
        if let Err(e) = c.world.step_retry(RETRY_DEPTH) {
            println!("  settle step {i} failed: {e:?}");
            return;
        }
    }
    let r0 = c.edge_radius();
    let load_n = |c: &Corner| c.contact().reports().iter().map(|s| s.load).sum::<f64>();
    println!("  settled in {:.0} s: load {:.0} N, edge line radius {r0:.1} m", wall.elapsed().as_secs_f64(), load_n(&c));
    {
        let d = c.drive_mut();
        d.c_lat = 0.0;
        d.lateral = f_side;
        d.speed = speed;
    }
    c.launch(speed, speed / r0);
    c.world.t = 0.0;
    let heading = |c: &Corner| {
        let v = c.world.bodies[c.carriage].v;
        det::atan2(v.y, v.x)
    };
    let every = (0.1 / h).round() as usize;
    let n = (env("T").unwrap_or(2.0) / h).round() as usize;
    let (mut last_head, mut last_pos) = (heading(&c), c.world.bodies[c.carriage].x);
    let mut rows = Vec::new();
    println!("     t(s)   v(m/s)  R_path(m)  R_e(m)  ω/(v/R_e)  slip(°)  load(N)  F_snow,side(N)");
    for i in 1..=n {
        if let Err(e) = c.world.step_retry(RETRY_DEPTH) {
            println!("  step {i} failed: {e:?}");
            break;
        }
        if i % every == 0 {
            let b = &c.world.bodies[c.carriage];
            let (v, x, w) = (b.v, b.x, b.w.z);
            let hd = heading(&c);
            let ds = ((x.x - last_pos.x) * (x.x - last_pos.x) + (x.y - last_pos.y) * (x.y - last_pos.y)).sqrt();
            let r_path = ds / (hd - last_head);
            let re = c.edge_radius();
            let vh = (v.x * v.x + v.y * v.y).sqrt();
            let ax = b.rot().col(0);
            let slip = det::asin((ax.x * v.y - ax.y * v.x) / ((ax.x * ax.x + ax.y * ax.y).sqrt() * vh)).to_degrees();
            let y = b.rot().col(1);
            let yh = {
                let l = (y.x * y.x + y.y * y.y).sqrt();
                (y.x / l, y.y / l)
            };
            let side: f64 = c.contact().reports().iter().map(|s| s.force.x * yh.0 + s.force.y * yh.1).sum();
            let ratio = w / (vh / re);
            println!("  {:7.2} {vh:8.2} {r_path:10.1} {re:7.1} {ratio:10.2} {slip:8.2} {:8.0} {side:+11.0}", i as f64 * h, load_n(&c));
            rows.push((r_path, ratio, slip, re));
            last_head = hd;
            last_pos = x;
        }
    }
    let half = &rows[rows.len() / 2..];
    let m = half.len() as f64;
    let mean = |f: &dyn Fn(&Row) -> f64| half.iter().map(f).sum::<f64>() / m;
    println!(
        "  second half: R_path {:.1} m, R_e {:.1} m, ω/(v/R_e) {:.2}, slip {:.2}°  ({:.0} s wall)",
        m / half.iter().map(|r| 1.0 / r.0).sum::<f64>(),
        mean(&|r| r.3),
        mean(&|r| r.1),
        mean(&|r| r.2),
        wall.elapsed().as_secs_f64()
    );
}
