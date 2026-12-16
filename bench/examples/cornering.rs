//! Cornering bench (0007): one Mössner ski on a carriage on flat snow, yaw
//! free, edge angle held, speed held, a set side force toward the inside
//! of the turn. Reports the path radius against the ski's own edge line in
//! the snow (R_e), and the yaw rate against v/R_e. A carving ski runs at
//! R_path ≈ R_e and ω ≈ v/R_e for any side force the snow can hold.
//!
//! Usage: cornering gs|ca
//! Env: F (side force toward the inside, N; default 0), V (m/s, 3), LOAD
//! (kg, 43), HV (N/mm³, Table 1), EDGE (deg, 35), CAMBER (m, the ski's own),
//! T (s after launch, 2),
//! EVERY (s between report rows, 0.1),
//! H (ms, 2), PITCH_KR (N·m/rad, 0), CELL (column cell, mm; 0.25), MU_K,
//! MU_CRUSH, SWEEP, LOCK (1: yaw locked to rotate at v/R_e, a forced pure
//! carve; τ_lock is then the yaw torque the snow fails to supply, + into
//! the turn). Snow yaw moment (M) and side force (F) about the carriage,
//! split fore/aft of it, + into the turn. PITCH_FREE=1: the drive holds
//! roll only. x_N, x_F: load and side-force centroids ahead of the
//! carriage (m). drift: horizontal distance from the launch point (mm);
//! with V=0 this is the static-hold test (no speed damper along the heading).
//! Column contact (0010): RING is its ring spacing (mm), FILTER its crease
//! filter; Newton tolerance 10⁻⁶ unless TOL (m/s and N·s;
//! `COLUMN_NEWTON_TOL`). EDGE_R: steel edge corner radius (mm; 0.05).
//! ROUND: the column law's corner rounding ε (µm; `COLUMN_ROUND`).
//! CRUSH=onset,hardening (Pa, Pa/m): a crush-front snow instead, reload
//! KE_SURFACE. KE: the elastic reload in units of the virgin stiffness.
//! CN (N·s/m, diagnostic): damps the carriage's vertical velocity.
//! W0 (rad/s), B0 (deg): launch yaw rate and slip, not held. RELEASE=t0,
//! rate,edge2 (s, deg/s, deg): the held edge moves to edge2 from t0.
//! DEMAND=k: replaces F by the push that makes the lateral demand on the
//! snow k·tan θ of the vertical load (a carve needs k < 1).
//! DRIVE=path: the drive holds the speed along the path and pushes across it
//! (not along and across the heading), so a skid keeps its speed. With
//! SLIP (deg, the report's sign) the heading is held at that slip from the
//! path: a steady skid.
use edge_bench::corner::{Corner, CornerSpec, Drive};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Vec3, det};
use edge_core::ski::{ColumnSettings, Discretization};
use edge_core::snow::{Columns, Snowpack};

/// Per report row: path radius, ω/(v/R_e), slip, R_e.
type Row = (f64, f64, f64, f64);

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

fn main() {
    let which = std::env::args().nth(1).unwrap_or("gs".into());
    let hv = env("HV").unwrap_or(if which == "gs" { 0.670 } else { 0.120 });
    let mut pack = Snowpack::mossner("Stuben (Mössner 2014 Table 1)", hv * 1e9);
    // CRUSH=onset_Pa,hardening_Pa_per_m: a crush-front snow with the
    // near-surface reload (the ski-first game's soft snows: 1.5e3,2e5 sinks
    // about 1 cm under a standing skier). KE: the elastic reload, in units
    // of the virgin stiffness (H_V, or the hardening for CRUSH).
    if let Ok(c) = std::env::var("CRUSH") {
        let v: Vec<f64> = c.split(',').map(|x| x.parse().unwrap()).collect();
        pack = Snowpack::crush("crush-front (CRUSH)", v[0], v[1], edge_core::snow::KE_SURFACE);
        if let Some(k) = env("KE") {
            pack.ke = k * v[1];
        }
    } else if let Some(k) = env("KE") {
        pack.ke = k * hv * 1e9;
    }
    // KI: the reload's instantaneous ratio (decision 0019; 1 is 0010's
    // age-free law).
    if let Some(k) = env("KI") {
        pack.reload_instant = k;
    }
    if let Some(m) = env("MU_K") {
        pack.mu_kinetic = m;
        pack.mu_static = pack.mu_static.max(m);
    }
    if let Some(m) = env("MU_CRUSH") {
        pack.mu_crush = m;
    }
    let (f_side, speed, load, edge) = (env("F").unwrap_or(0.0), env("V").unwrap_or(3.0), env("LOAD").unwrap_or(43.0), env("EDGE").unwrap_or(35.0));
    let h = env("H").unwrap_or(2.0) * 1e-3;
    let mut ski = mossner_ski(&which);
    if let Some(c) = std::env::var("CAMBER").ok().and_then(|v| v.parse::<f64>().ok()) {
        ski.camber = c;
    }
    if let Some(r) = env("EDGE_R") {
        ski.edge.radius = r * 1e-3;
    }
    let spec = CornerSpec {
        ski,
        pack,
        load,
        edge_angle: -edge.to_radians(),
        pitch_kr: env("PITCH_KR").unwrap_or(0.0),
        h,
        disc: Discretization::default(),
        columns: ColumnSettings { step_sweep: std::env::var("SWEEP").as_deref() != Ok("0"), ring_spacing: env("RING").map_or(0.01, |r| r * 1e-3), crease_filter: env("FILTER").unwrap_or(0.0), filter_depth: std::env::var("FDEPTH").is_ok(), round: env("ROUND").map_or(edge_core::ski::COLUMN_ROUND, |r| r * 1e-6), inertia: std::env::var("INERTIA").as_deref() != Ok("0"), coarse: env("COARSE").map_or(ColumnSettings::default().coarse, |k| k as u8), coarse_res: env("COARSE_N").unwrap_or(ColumnSettings::default().coarse_res), slope_frame: std::env::var("NORMAL").as_deref() != Ok("0") },
    };
    let mut c = Corner::build(&spec);
    if let Some(cell) = env("CELL") {
        c.world.snow.columns = Columns::new(cell * 1e-3);
    }
    if let Some(tol) = env("TOL") {
        c.world.newton.tol_velocity = tol;
        c.world.newton.tol_residual = tol;
    }
    println!("  column contact: cell {} mm, {} rings", c.world.snow.columns.cell() * 1e3, c.contact().stations().len());
    println!("cornering {which}: H {hv} N/mm³, load {load} kg, edge {edge}°, v {speed} m/s, side force {f_side:+} N, h {} ms", h * 1e3);
    let r_sc = edge_core::ski::SkiProfile::new(spec.ski.clone()).sidecut_radius();
    println!(
        "  sidecut radius {r_sc:.1} m, Howe R_sc·cos θ {:.1} m; carving limit v² = g·R·tan θ at R = Howe: {:.1} m/s",
        r_sc * det::cos(edge.to_radians()),
        (9.81 * r_sc * det::cos(edge.to_radians()) * det::tan(edge.to_radians())).sqrt()
    );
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
    // DEMAND = k: the push that makes the lateral demand on the snow,
    // (m·v²/R − F)/(m·g), equal to k·tan θ at the settled edge-line radius.
    let f_side = match env("DEMAND") {
        Some(k) => {
            let f = load * (speed * speed / r0 - k * 9.81 * det::tan(edge.to_radians()));
            println!("  DEMAND {k}·tan θ: side force {f:+.1} N");
            f
        }
        None => f_side,
    };
    {
        let d = c.drive_mut();
        d.c_lat = 0.0;
        d.lateral = f_side;
        d.speed = speed;
        // At V = 0 (static hold) nothing holds the carriage along its
        // heading but the snow.
        if speed == 0.0 {
            d.c_v = 0.0;
        }
        d.pitch_free = env("PITCH_FREE") == Some(1.0);
        // CN (N·s/m, diagnostic): damps the carriage's vertical velocity.
        d.c_n = env("CN").unwrap_or(0.0);
        d.path = speed > 0.0 && std::env::var("DRIVE").as_deref() == Ok("path");
        if let (Some(b), true) = (env("SLIP"), d.path) {
            d.slip = Some(b.to_radians());
            (d.yaw_k, d.yaw_c) = (2.0e4, 300.0);
        }
    }
    match c.drive_mut().slip {
        Some(b) => c.launch_at(speed, 0.0, b),
        // W0 (rad/s) and B0 (deg, the report's sign): launch with this yaw
        // rate and slip instead of the carve's, neither held afterwards.
        None if env("W0").is_some() || env("B0").is_some() => c.launch_at(speed, env("W0").unwrap_or(0.0), env("B0").unwrap_or(0.0).to_radians()),
        None => c.launch(speed, speed / r0),
    }
    // RELEASE=t0,rate,edge2 (s, deg/s, deg): from t0 the drive's held edge
    // moves to edge2 at rate (an edge change or release under a free yaw).
    let release: Option<Vec<f64>> = std::env::var("RELEASE").ok().map(|s| s.split(',').map(|x| x.parse().unwrap()).collect());
    let (edge0_field, mut edge_now) = (c.drive_mut().edge, edge);
    c.world.t = 0.0;
    let lock = env("LOCK") == Some(1.0);
    if lock {
        let st = c.world.bodies[c.carriage].state();
        let d = c.drive_mut();
        let x = st.r.col(0);
        d.yaw_dir = Vec3::new(x.x, x.y, 0.0) * (1.0 / (x.x * x.x + x.y * x.y).sqrt());
        (d.yaw_k, d.yaw_c, d.yaw_rate) = (2.0e4, 300.0, speed / r0);
    }
    let heading = |c: &Corner| {
        let v = c.world.bodies[c.carriage].v;
        det::atan2(v.y, v.x)
    };
    let every = ((env("EVERY").unwrap_or(0.1) / h).round() as usize).max(1);
    let n = (env("T").unwrap_or(2.0) / h).round() as usize;
    let (mut last_head, mut last_pos) = (heading(&c), c.world.bodies[c.carriage].x);
    let (mut n_it, mut n_line, mut n_solves, mut n_reg) = (0usize, 0usize, 0usize, 0usize);
    let run_wall = std::time::Instant::now();
    let start = last_pos;
    let mut rows = Vec::new();
    let path = c.drive_mut().path;
    let mut path_f = [0.0; 4];
    println!("     t(s)   v(m/s)  R_path(m)  R_e(m)  ω/(v/R_e)  slip(°)  load(N)  F_fore  F_aft   M_fore  M_aft  τ_lock (N, N·m)  x_N   x_F (m)  drift (mm)");
    for i in 1..=n {
        if let Some(r) = &release
            && i as f64 * h > r[0]
            && edge != 0.0
        {
            let step = r[1] * h;
            edge_now += (r[2] - edge_now).clamp(-step, step);
            c.drive_mut().edge = edge0_field * edge_now / edge;
        }
        if lock {
            let d = c.drive_mut();
            let a = d.yaw_rate * h;
            let u = d.yaw_dir;
            d.yaw_dir = Vec3::new(u.x * det::cos(a) - u.y * det::sin(a), u.x * det::sin(a) + u.y * det::cos(a), 0.0);
        }
        if std::env::var("NTRACE").is_ok() {
            c.world.newton_trace = Some(Vec::new());
            c.world.jump_report = Some(Vec::new());
        }
        let res = c.world.step_retry(RETRY_DEPTH);
        if let Ok((st, ns)) = &res {
            n_it += st.iterations;
            n_line += st.line_evals;
            n_solves += ns;
            n_reg += st.regularized;
        }
        if let Err(e) = res {
            println!("  step {i} failed: {e:?}");
            if let Some(t) = c.world.newton_trace.take() {
                for r in t.iter().take(60) {
                    println!("    |G| {:.3e}  α {:.3}  |G'| {:.3e}  |d| {:.3e}  probe {:+.3} {:+.3}", r[0], r[1], r[2], r[3], r[4], r[5]);
                }
            }
            if let Some(j) = c.world.jump_report.take() {
                for l in j {
                    println!("    {l}");
                }
            }
            break;
        }
        if path && i > n / 2 {
            // The snow's force (pressure and friction) in the path frame, summed
            // over the second half.
            let v = c.world.bodies[c.carriage].v;
            let ph = Vec3::new(v.x, v.y, 0.0) * (1.0 / (v.x * v.x + v.y * v.y).sqrt());
            let f = c.contact().reports().iter().fold(Vec3::ZERO, |a, r| a + r.force + r.friction);
            path_f[0] -= f.dot(ph);
            path_f[1] += f.dot(Vec3::Z.cross(ph));
            path_f[2] += f.z;
            path_f[3] += 1.0;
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
            let (mut f2, mut m2, mut xn) = ([0.0; 2], [0.0; 2], 0.0);
            for s in c.contact().reports() {
                let r = s.centroid - x;
                xn += s.load * (r.x * ax.x + r.y * ax.y);
                let k = usize::from(r.x * ax.x + r.y * ax.y < 0.0);
                f2[k] += s.force.x * yh.0 + s.force.y * yh.1;
                m2[k] += r.x * s.force.y - r.y * s.force.x;
            }
            let ratio = w / (vh / re);
            let tau = c.world.system::<Drive>(c.drive).yaw_torque(&b.state());
            println!(
                "  {:7.2} {vh:8.2} {r_path:10.1} {re:7.1} {ratio:10.2} {slip:8.2} {:8.0} {:+7.0} {:+6.0} {:+7.1} {:+6.1} {tau:+7.1}  {:+6.3} {:+6.3} {:9.3}",
                i as f64 * h,
                load_n(&c),
                f2[0],
                f2[1],
                m2[0],
                m2[1],
                xn / load_n(&c),
                (m2[0] + m2[1]) / (f2[0] + f2[1]),
                ((x.x - start.x) * (x.x - start.x) + (x.y - start.y) * (x.y - start.y)).sqrt() * 1e3
            );
            if lock {
                c.drive_mut().yaw_rate = vh / re;
            }
            rows.push((r_path, ratio, slip, re));
            last_head = hd;
            last_pos = x;
        }
    }
    let half = &rows[rows.len() / 2..];
    let m = half.len() as f64;
    let mean = |f: &dyn Fn(&Row) -> f64| half.iter().map(f).sum::<f64>() / m;
    println!(
        "  run: {} steps, {:.1} ms/step wall, {} solves, Newton its (last solve) {:.2}/step, line evals {:.2}/step, regularized {}",
        n, run_wall.elapsed().as_secs_f64() * 1e3 / n as f64, n_solves, n_it as f64 / n as f64, n_line as f64 / n as f64, n_reg
    );
    if path {
        println!("  snow force over the second half, per its vertical: drag {:.3}, side {:+.3} (+ left of the path); vertical {:.0} N", path_f[0] / path_f[2], path_f[1] / path_f[2], path_f[2] / path_f[3]);
    }
    println!("  max sinkage {:.2} mm", c.contact().reports().iter().map(|r| r.max_sinkage).fold(0.0, f64::max) * 1e3);
    println!(
        "  second half: R_path {:.1} m, R_e {:.1} m, ω/(v/R_e) {:.2}, slip {:.2}°  ({:.0} s wall)",
        m / half.iter().map(|r| 1.0 / r.0).sum::<f64>(),
        mean(&|r| r.3),
        mean(&|r| r.1),
        mean(&|r| r.2),
        wall.elapsed().as_secs_f64()
    );
    println!("  columns: {} disturbed in {} tiles, {} in contact", c.world.snow.columns.disturbed(), c.world.snow.columns.tile_count(), c.column_count());
}
