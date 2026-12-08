//! System gate: the sledge turn of Mössner et al. (2014). A rigid sledge on
//! two skis edged 35° on a 13° planar slope starts in a traverse and turns
//! on its own; the measured track of the loaded outer ski (theodolite,
//! digitized here from their Fig. 7) is compared with the simulated path of
//! that ski's mount point. Their deviation measure:
//! Δ = max over track points of the distance to the simulated path.
//!
//! The snow is a linear column at their measured hardness H (Table 1)
//! through our contact law (column work, facet memory, crushing friction):
//! nothing is fitted. Their Δ at the Table 1 means: hypoplastic 0.85 m (GS),
//! 0.70 m (CA); elastic 2.32 m, 10.47 m. With H, S fitted: 0.44, 0.14; 0.60,
//! 7.5 m. Their μ(v) is fitted to light-barrier times in every case.
//!
//! Usage: sledge_turn gs|ca
//! Env: H (ms, default 1), HV (N/mm³, overrides Table 1), MU_K (bristle
//! μ_k), MU_CRUSH, STANCE, COM_H (m), COM_LAT (fraction), PITCH_KR
//! (binding pitch stiffness, N·m/rad), CAMBER (m), T_MAX (s), TRACE (path CSV to this
//! file), PROFILE (station loads), STEPLOG, RETRY_LOG.
use edge_bench::sledge::{RETRY_DEPTH, Sledge, SledgeSpec};
use edge_core::math::{Vec3, det};
use edge_core::ski::{ContactSettings, Discretization, EdgeTune, Plate, SkiDesign, SkiProfile, base};
use edge_core::snow::Snowpack;
use std::io::Write;

/// Spring constants C_B, C_T (kN·m/rad) at ξ (m from the tail) read from
/// their Fig. 6, GS ski. C_T at 0.2 m interpolated (not plotted).
const GS_C: [(f64, f64, f64); 18] = [
    (0.1, 0.5, 0.5),
    (0.2, 0.8, 0.65),
    (0.3, 1.3, 0.8),
    (0.4, 2.2, 1.5),
    (0.5, 3.5, 2.8),
    (0.6, 5.0, 3.2),
    (0.7, 6.3, 3.5),
    (0.8, 7.0, 3.7),
    (0.9, 7.4, 3.9),
    (1.0, 7.1, 4.1),
    (1.1, 6.0, 4.3),
    (1.2, 4.8, 3.6),
    (1.3, 3.3, 2.3),
    (1.4, 2.0, 1.3),
    (1.5, 1.3, 0.9),
    (1.6, 0.8, 0.6),
    (1.7, 0.6, 0.5),
    (1.8, 0.5, 0.4),
];
/// Carver ski. C_T at 0.2 m interpolated, at 1.45 m extrapolated.
const CA_C: [(f64, f64, f64); 15] = [
    (0.1, 0.6, 0.6),
    (0.2, 1.0, 1.05),
    (0.3, 1.6, 1.5),
    (0.4, 3.2, 2.0),
    (0.5, 3.8, 2.4),
    (0.6, 4.2, 2.5),
    (0.7, 4.5, 2.5),
    (0.8, 4.0, 2.5),
    (0.9, 3.5, 2.3),
    (1.0, 2.8, 2.0),
    (1.1, 2.0, 1.6),
    (1.2, 1.5, 1.2),
    (1.3, 1.0, 0.9),
    (1.4, 0.7, 0.6),
    (1.45, 0.5, 0.5),
];

/// Track points (m) in the slope plane, x across, y down the fall line,
/// digitized from their Fig. 7 (reading uncertainty ≈ ±0.2 m).
const GS_TRACK: [(f64, f64); 14] = [
    (0.0, 0.0),
    (-2.65, 3.15),
    (-4.96, 7.39),
    (-6.71, 12.32),
    (-7.50, 17.48),
    (-7.22, 22.12),
    (-6.15, 26.93),
    (-4.06, 31.52),
    (-1.75, 35.24),
    (1.18, 38.40),
    (3.95, 40.80),
    (6.94, 42.69),
    (10.15, 44.24),
    (14.10, 45.67),
];
const CA_TRACK: [(f64, f64); 10] = [
    (0.0, 0.0),
    (-2.87, 1.34),
    (-6.02, 4.67),
    (-7.35, 8.82),
    (-7.07, 13.21),
    (-4.93, 17.15),
    (-1.58, 19.92),
    (2.34, 21.42),
    (6.06, 21.50),
    (9.41, 20.45),
];

struct Run {
    ski: SkiDesign,
    /// Table 1 hardness (N/mm³) and its standard deviation.
    hv: (f64, f64),
    /// Their best-fit μ(v) = μ0 + μ1·v, for reference only.
    mu_fit: (f64, f64),
    beta_deg: f64,
    v0: f64,
    s_track: f64,
    t_run: f64,
    track: &'static [(f64, f64)],
    /// Their Δ (m) with the best-fit snow (hypoplastic, elastic), and with
    /// the Table 1 means, the fair comparison for this unfitted run.
    delta_paper: (f64, f64),
    delta_mean: (f64, f64),
}

/// EI, GJ (N·m²) from spring constants: C = EI/L_seg with L_seg = L/19.
fn table(c: &[(f64, f64, f64)], length: f64) -> &'static [(f64, f64, f64)] {
    let l_seg = length / 19.0;
    Box::leak(c.iter().map(|&(x, cb, ct)| (x, cb * 1e3 * l_seg, ct * 1e3 * l_seg)).collect::<Vec<_>>().into_boxed_slice())
}

fn run(name: &str) -> Run {
    match name {
        "gs" => {
            let length = 1.97;
            Run {
                ski: SkiDesign {
                    length,
                    tail_width: 0.086,
                    tail_at: 0.012,
                    waist_width: 0.066,
                    waist_at: 0.43,
                    tip_width: 0.096,
                    tip_at: 0.93,
                    thickness: [0.0065, 0.019, 0.0055],
                    camber: 0.007,
                    shovel: 0.05,
                    kick: 0.012,
                    mount: 0.84 - 0.5 * length,
                    stand_height: 0.052,
                    plate: Plate { length: 0.40, ei_add: 0.0, mass: 0.6 },
                    binding_mass: 1.4,
                    edge: EdgeTune::NORMAL,
                    measured_stiffness: Some(table(&GS_C, length)),
                    ..base("Mössner 2014 GS")
                },
                hv: (0.670, 0.075),
                mu_fit: (0.084, 0.005),
                beta_deg: 44.0,
                v0: 2.50,
                s_track: 66.9,
                t_run: 10.0,
                track: &GS_TRACK,
                delta_paper: (0.44, 0.60),
                delta_mean: (0.85, 2.32),
            }
        }
        "ca" => {
            let length = 1.65;
            Run {
                ski: SkiDesign {
                    length,
                    tail_width: 0.100,
                    tail_at: 0.012,
                    waist_width: 0.062,
                    waist_at: 0.41,
                    tip_width: 0.110,
                    tip_at: 0.91,
                    mount: 0.70 - 0.5 * length,
                    edge: EdgeTune::NORMAL,
                    measured_stiffness: Some(table(&CA_C, length)),
                    ..base("Mössner 2014 carver")
                },
                hv: (0.120, 0.046),
                mu_fit: (0.071, 0.004),
                beta_deg: 72.0,
                v0: 2.22,
                s_track: 41.7,
                t_run: 9.5,
                track: &CA_TRACK,
                delta_paper: (0.14, 7.5),
                delta_mean: (0.70, 10.47),
            }
        }
        _ => panic!("run: gs or ca"),
    }
}

fn env(k: &str) -> Option<f64> {
    std::env::var(k).ok().and_then(|s| s.parse().ok())
}

/// Distance between two points (m).
fn dist(p: (f64, f64), q: (f64, f64)) -> f64 {
    let (dx, dy) = (p.0 - q.0, p.1 - q.1);
    (dx * dx + dy * dy).sqrt()
}

/// Distance from p to the polyline.
fn dist_to_path(p: (f64, f64), path: &[(f64, f64)]) -> f64 {
    path.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            dist((p.0 - a.0 - t * dx, p.1 - a.1 - t * dy), (0.0, 0.0))
        })
        .fold(f64::INFINITY, f64::min)
}

/// Radius of the circle through three points (m).
fn radius3(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    let d = dist;
    let area2 = ((b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)).abs();
    d(a, b) * d(b, c) * d(c, a) / (2.0 * area2)
}

fn main() {
    let which = std::env::args().nth(1).unwrap_or("gs".into());
    let mut r = run(&which);
    if let Some(c) = env("CAMBER") {
        r.ski.camber = c;
    }
    let hv = env("HV").unwrap_or(r.hv.0);
    let mut pack = Snowpack::mossner("Stuben (Mössner 2014 Table 1)", hv * 1e9);
    if let Some(m) = env("MU_K") {
        pack.mu_kinetic = m;
        pack.mu_static = pack.mu_static.max(m);
    }
    if let Some(m) = env("MU_S") {
        pack.mu_static = m;
    }
    if let Some(m) = env("MU_CRUSH") {
        pack.mu_crush = m;
    }
    let h = env("H").unwrap_or(1.0) * 1e-3;
    let spec = SledgeSpec {
        ski: r.ski.clone(),
        pack,
        slope: 13f64.to_radians(),
        mass: 76.2,
        edge_angle: -35f64.to_radians(),
        heading: std::f64::consts::PI - r.beta_deg.to_radians(),
        stance: env("STANCE").unwrap_or(0.45),
        com_height: env("COM_H").unwrap_or(0.40),
        com_lateral: env("COM_LAT").unwrap_or(0.5),
        drag: 0.5 * 1.064 * 0.7 * 0.187,
        pitch_kr: env("PITCH_KR").unwrap_or(0.0),
        h,
        disc: Discretization::default(),
        contact: ContactSettings { step_sweep: std::env::var("SWEEP").as_deref() != Ok("0"), ..ContactSettings::default() },
    };
    let prof = SkiProfile::new(r.ski.clone());
    let mut sl = Sledge::build(&spec);
    println!(
        "sledge turn {which}: sidecut radius {:.1} m (pure carve r·cos35 = {:.1} m), H {hv:.3} N/mm³ (Table 1 {:.3} ± {:.3}), μ_k {}, μ_c {}, h {} ms",
        prof.sidecut_radius(),
        prof.sidecut_radius() * det::cos(35f64.to_radians()),
        r.hv.0,
        r.hv.1,
        sl.world.snow.pack.mu_kinetic,
        sl.world.snow.pack.mu_crush,
        h * 1e3
    );
    println!("  their μ(v) fit {:.3} + {:.3}v; their Δ hypoplastic {:.2} m, elastic {:.2} m; track {:.1} m in {:.1} s", r.mu_fit.0, r.mu_fit.1, r.delta_paper.0, r.delta_paper.1, r.s_track, r.t_run);
    // Settle under the frame damper, then launch along the heading.
    let wall = std::time::Instant::now();
    let settle_t = env("SETTLE").unwrap_or(0.4);
    let chunk = 0.05f64.min(settle_t);
    let mut settle_retries = 0;
    let lat = sl.normal.cross(sl.forward);
    for k in 0..(settle_t / chunk).round() as usize {
        match sl.settle(chunk, env("DAMP").unwrap_or(5.0e3), 500.0) {
            Ok(r) => settle_retries += r,
            Err(e) => {
                println!("  {e}");
                return;
            }
        }
        let vf = sl.world.bodies[sl.frame].v;
        let mut row = format!("    settle t {:.2} s: frame v_n {:+.1} mm/s", (k + 1) as f64 * chunk, vf.dot(sl.normal) * 1e3);
        for i in 0..2 {
            let rep = sl.contact(i).reports();
            let f = rep.iter().fold(Vec3::ZERO, |a, s| a + s.force);
            let dmax = rep.iter().map(|s| s.max_sinkage).fold(0.0f64, f64::max);
            let (q, _) = sl.mount_pose(i);
            let vm = sl.world.bodies[sl.skis[i].bodies[sl.skis[i].bodies.len() / 2]].v;
            let _ = q;
            row += &format!("  | ski {i}: F_n {:.0} F_down {:+.0} F_lat {:+.0} N, δ_max {:.2} mm, v_n(mid) {:+.1} mm/s", f.dot(sl.normal), f.dot(sl.downhill), f.dot(lat), dmax * 1e3, vm.dot(sl.normal) * 1e3);
        }
        println!("{row}");
    }
    let load = |sl: &Sledge, k: usize| sl.contact(k).reports().iter().map(|s| s.load).sum::<f64>();
    println!("  settle: {settle_retries} steps retried in half steps");
    println!("  settled in {:.0} s wall: N_out {:.0} N, N_in {:.0} N (weight {:.0} N), facets {}", wall.elapsed().as_secs_f64(), load(&sl, 0), load(&sl, 1), 76.2 * 9.81 * det::cos(13f64.to_radians()), sl.world.snow.memory.facet_count());
    {
        let v = sl.world.bodies[sl.frame].v;
        let lat = sl.normal.cross(sl.forward);
        println!("  frame velocity after settle (mm/s): along {:+.2}, left {:+.2}, normal {:+.2}", v.dot(sl.forward) * 1e3, v.dot(lat) * 1e3, v.dot(sl.normal) * 1e3);
    }
    profile(&sl);
    if env("SETTLE_ONLY").is_some() {
        return;
    }
    sl.launch(env("V0").unwrap_or(r.v0));
    sl.world.t = 0.0;
    let (q0, _) = sl.mount_pose(0);
    let (dn, nz) = (sl.downhill, sl.normal);
    let plane = |q: Vec3| {
        let d = q - q0;
        let d = d - nz * d.dot(nz);
        (-d.y, d.dot(dn))
    };
    let mut trace = std::env::var("TRACE").ok().map(|f| std::fs::File::create(f).unwrap());
    let mut path = vec![(0.0, 0.0)];
    let mut times = vec![0.0];
    let mut arc = 0.0;
    let mut t_arc = None;
    let t_max = env("T_MAX").unwrap_or(1.6 * r.t_run);
    let n = (t_max / h) as usize;
    let every = ((0.5 / h) as usize).max(1);
    let wall = std::time::Instant::now();
    let (mut newton, mut steps, mut retried) = (0usize, 0usize, 0usize);
    println!("     t(s)   x(m)    y(m)   v(m/s)  head(°)  slip(°)  N_out(N)  N_in(N)  δ_mount(mm)  δ_max(mm)");
    for i in 1..=n {
        let step = sl.world.step_retry(RETRY_DEPTH);
        sl.print_retries();
        match step {
            Ok((st, k)) => {
                newton += st.iterations;
                retried += usize::from(k > 1);
                if std::env::var("STEPLOG").is_ok() {
                    let load = |k: usize| sl.contact(k).reports().iter().map(|s| s.load).sum::<f64>();
                    println!("    step {i}: it {} line {} reg {} nd {} corr {:.1e} N_out {:.0} N_in {:.0} facets {}", st.iterations, st.line_evals, st.regularized, st.non_descent, st.last_correction, load(0), load(1), sl.world.snow.memory.facet_count());
                }
            }
            Err(e) => {
                println!("  step {i} (t = {:.3} s) failed: {e:?}{}", i as f64 * h, sl.retrace());
                break;
            }
        }
        steps += 1;
        let t = i as f64 * h;
        let (q, rot) = sl.mount_pose(0);
        let p = plane(q);
        let last = *path.last().unwrap();
        let ds = dist(p, last);
        if ds >= 0.05 {
            arc += ds;
            path.push(p);
            times.push(t);
            if t_arc.is_none() && arc >= r.s_track {
                t_arc = Some(t);
            }
        }
        if i % every == 0 || (t_arc.is_some() && t_arc == Some(t)) {
            let v = sl.world.bodies[sl.frame].v;
            let vp = v - nz * v.dot(nz);
            let ax = rot.col(0);
            let ax = ax - nz * ax.dot(nz);
            let head = det::acos((vp.dot(dn) / vp.norm()).clamp(-1.0, 1.0)).to_degrees() * if -vp.y < 0.0 { -1.0 } else { 1.0 };
            let slip = det::asin(ax.cross(vp).dot(nz) / (ax.norm() * vp.norm())).to_degrees();
            let load = |k: usize| sl.contact(k).reports().iter().map(|s| s.load).sum::<f64>();
            let rep = sl.contact(0).reports();
            let sm = sl.skis[0].profile.s_mount();
            let km = sl.contact(0).stations().iter().enumerate().min_by(|a, b| (a.1.s - sm).abs().total_cmp(&(b.1.s - sm).abs())).unwrap().0;
            let dmax = rep.iter().map(|s| s.max_sinkage).fold(0.0, f64::max);
            println!(
                "  {t:7.2} {:7.2} {:7.2} {:7.2} {head:8.1} {slip:8.2} {:9.0} {:8.0} {:11.2} {:10.2}",
                p.0,
                p.1,
                v.norm(),
                load(0),
                load(1),
                rep[km].max_sinkage * 1e3,
                dmax * 1e3
            );
        }
        if i % every == 0 {
            profile(&sl);
        }
        if std::env::var("YAWLOG").is_ok() && i % 10 == 0 {
            yaw_row(&sl, t);
        }
        if let Some(f) = trace.as_mut().filter(|_| i % 10 == 0) {
            writeln!(f, "{t:.3},{:.4},{:.4}", p.0, p.1).unwrap();
        }
        if t_arc.is_some() && arc >= r.s_track + 2.0 {
            break;
        }
    }
    let secs = wall.elapsed().as_secs_f64();
    println!("  {steps} steps in {secs:.0} s wall ({:.1} ms/step), Newton {:.2} it/step, {retried} retried in half steps", secs / steps as f64 * 1e3, newton as f64 / steps.max(1) as f64);
    // Deviation from the measured track over the part of the path up to
    // the track length (plus a margin for the end point).
    let dev: Vec<f64> = r.track.iter().map(|&p| dist_to_path(p, &path)).collect();
    let delta = dev.iter().cloned().fold(0.0, f64::max);
    println!("  deviations per track point (m): {}", dev.iter().map(|d| format!("{d:.2}")).collect::<Vec<_>>().join(" "));
    println!("  Δ = {delta:.2} m (theirs at the Table 1 means: hypoplastic {:.2}, elastic {:.2}; best fit {:.2}, {:.2})", r.delta_mean.0, r.delta_mean.1, r.delta_paper.0, r.delta_paper.1);
    match t_arc {
        Some(t) => println!("  time to cover {:.1} m: {t:.2} s (measured {:.1} s, {:+.0}%)", r.s_track, r.t_run, (t / r.t_run - 1.0) * 100.0),
        None => println!("  covered {arc:.1} m of {:.1} m in {:.2} s", r.s_track, times.last().unwrap()),
    }
    // Turn radius along the path: circle through points ±3 m of arc apart.
    let mut cum = vec![0.0];
    for w in path.windows(2) {
        cum.push(cum.last().unwrap() + dist(w[1], w[0]));
    }
    let at = |s: f64| path[cum.partition_point(|&c| c < s).min(path.len() - 1)];
    let mut rs = Vec::new();
    let mut s = 3.0;
    while s + 3.0 <= cum.last().copied().unwrap_or(0.0).min(r.s_track) {
        rs.push((s, radius3(at(s - 3.0), at(s), at(s + 3.0))));
        s += 5.0;
    }
    println!("  turn radius (m) at arc s: {}", rs.iter().map(|(s, r)| format!("{s:.0}:{r:.1}")).collect::<Vec<_>>().join(" "));
}

/// With env PROFILE: load (N) and sinkage (mm) per contact station, both skis.
fn profile(sl: &Sledge) {
    if std::env::var("PROFILE").is_err() {
        return;
    }
    println!("      edge radius in the snow (m): ski 0 {:.1}, ski 1 {:.1}", edge_radius(sl, 0), edge_radius(sl, 1));
    for i in 0..2 {
        let c = sl.contact(i);
        let row: Vec<String> = c.stations().iter().zip(c.reports()).filter(|(_, r)| r.load > 0.5 || r.max_sinkage > 0.0).map(|(st, r)| format!("{:.2}:{:.0}/{:.2}", st.s, r.load, r.max_sinkage * 1e3)).collect();
        println!("      ski {i} s:N/δmm  {}", row.join(" "));
        // Station velocity across the ski in the slope plane (mm/s, + toward
        // the base's open side, away from the engaged edge... sign as the
        // section's +y), every fourth station.
        let states = sl.world.states();
        let lat: Vec<String> = c
            .stations()
            .iter()
            .step_by(4)
            .map(|st| {
                let (_, r) = st.pose(&states[sl.skis[i].bodies[st.node]], &states[sl.skis[i].bodies[st.node + 1]]);
                let v = (states[sl.skis[i].bodies[st.node]].v + states[sl.skis[i].bodies[st.node + 1]].v) * 0.5;
                let y = r.col(1);
                let y = y - sl.normal * y.dot(sl.normal);
                format!("{:.2}:{:+.1}", st.s, v.dot(y) / y.norm() * 1e3)
            })
            .collect();
        println!("      ski {i} s:v_lat(mm/s)  {}", lat.join(" "));
        // Lateral force per station (N, same axis), total and its friction part.
        let fl: Vec<String> = c
            .stations()
            .iter()
            .zip(c.reports())
            .filter(|(_, r)| r.load > 0.5)
            .map(|(st, r)| {
                let (_, rot) = st.pose(&states[sl.skis[i].bodies[st.node]], &states[sl.skis[i].bodies[st.node + 1]]);
                let y = rot.col(1);
                let y = (y - sl.normal * y.dot(sl.normal)) * (1.0 / (y - sl.normal * y.dot(sl.normal)).norm());
                format!("{:.2}:{:+.0}/{:+.0}", st.s, r.force.dot(y), r.friction.dot(y))
            })
            .collect();
        println!("      ski {i} s:F_lat/fric(N)  {}", fl.join(" "));
    }
}

/// Radius (m) of the circle through the lowest section vertex of each
/// loaded station of ski `i`, in the slope plane (least squares, Kåsa):
/// the ski's own edge line as it lies in the snow.
fn edge_radius(sl: &Sledge, i: usize) -> f64 {
    let c = sl.contact(i);
    let states = sl.world.states();
    let (n, d) = (sl.normal, sl.downhill);
    let a = n.cross(d);
    let mut pts = Vec::new();
    for (k, (st, rep)) in c.stations().iter().zip(c.reports()).enumerate() {
        if rep.load <= 0.5 {
            continue;
        }
        let (p, r) = st.pose(&states[sl.skis[i].bodies[st.node]], &states[sl.skis[i].bodies[st.node + 1]]);
        let q = c.sections()[k].verts.iter().map(|v| p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).min_by(|x, y| x.dot(n).total_cmp(&y.dot(n))).unwrap();
        pts.push((q.dot(a), q.dot(d)));
    }
    if pts.len() < 3 {
        return f64::NAN;
    }
    let m = pts.len() as f64;
    let (cx, cy) = (pts.iter().map(|p| p.0).sum::<f64>() / m, pts.iter().map(|p| p.1).sum::<f64>() / m);
    // Normal equations of x² + y² + D x + E y + F = 0 in centred coordinates.
    let mut a3 = [[0.0f64; 3]; 3];
    let mut b3 = [0.0f64; 3];
    for &(x, y) in &pts {
        let (x, y) = (x - cx, y - cy);
        let row = [x, y, 1.0];
        let rhs = -(x * x + y * y);
        for r in 0..3 {
            for cc in 0..3 {
                a3[r][cc] += row[r] * row[cc];
            }
            b3[r] += row[r] * rhs;
        }
    }
    let det3 = |m: &[[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let dt = det3(&a3);
    let mut sol = [0.0; 3];
    for (j, x) in sol.iter_mut().enumerate() {
        let mut mj = a3;
        for r in 0..3 {
            mj[r][j] = b3[r];
        }
        *x = det3(&mj) / dt;
    }
    // Centre (−D/2, −E/2) in centred coordinates; + when it lies on the
    // side of ski 1 (the turn's inside).
    let inside = {
        let (q0, _) = sl.mount_pose(0);
        let (q1, _) = sl.mount_pose(1);
        let w = q1 - q0;
        (w.dot(a), w.dot(d))
    };
    let side = (-0.5 * sol[0]) * inside.0 + (-0.5 * sol[1]) * inside.1;
    (0.25 * (sol[0] * sol[0] + sol[1] * sol[1]) - sol[2]).sqrt() * side.signum()
}

/// With env YAWLOG: frame yaw rate, path rate v_n/|v|... per 20 ms, and for
/// each ski the snow's lateral force and its moment about the mount (+ into
/// the turn), forebody and afterbody apart.
fn yaw_row(sl: &Sledge, t: f64) {
    let fb = &sl.world.bodies[sl.frame];
    let n = sl.normal;
    let v = fb.v - n * fb.v.dot(n);
    // Path rate: lateral acceleration is not stored, so report v/R_e and ω.
    let w = fb.w.dot(n);
    let mut row = format!("    yaw t {t:.3}: ω {w:+.4} rad/s, v {:.2}", v.norm());
    let states = sl.world.states();
    for i in 0..2 {
        let c = sl.contact(i);
        let sm = sl.skis[i].profile.s_mount();
        let (qm, _) = sl.mount_pose(i);
        let (mut f_fore, mut f_aft, mut m_fore, mut m_aft) = (0.0, 0.0, 0.0, 0.0);
        let mut inward = Vec3::ZERO;
        for (st, r) in c.stations().iter().zip(c.reports()) {
            let (p, rot) = st.pose(&states[sl.skis[i].bodies[st.node]], &states[sl.skis[i].bodies[st.node + 1]]);
            let y = rot.col(1);
            let y = y - n * y.dot(n);
            let y = y * (1.0 / y.norm());
            inward = y;
            let fl = r.force.dot(y);
            let mz = (r.centroid - qm).cross(r.force).dot(n);
            let _ = p;
            if st.s > sm {
                f_fore += fl;
                m_fore += mz;
            } else {
                f_aft += fl;
                m_aft += mz;
            }
        }
        // + moment: about the slope normal toward the inside (ski y).
        let sgn = sl.forward.cross(inward).dot(n).signum();
        row += &format!(" | ski {i}: R_e {:.1} v/R_e {:.3}, F_lat fore {:+.0} aft {:+.0} N, M fore {:+.1} aft {:+.1} N·m", edge_radius(sl, i), v.norm() / edge_radius(sl, i), f_fore, f_aft, m_fore * sgn, m_aft * sgn);
    }
    println!("{row}");
}
