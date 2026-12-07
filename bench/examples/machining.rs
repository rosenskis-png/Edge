//! Load-controlled sideways machining: the setup of skiing, where the normal
//! load is given and the depth is a response (Komissarov 2021, Sports Eng.
//! 24:4). Contrast `lateral_shear`, which prescribes the depth as an
//! industrial cutting machine does.
//!
//! An edged tool carries a fixed vertical load per unit length and is pushed
//! sideways (the way its base faces) through flat snow, imprinting as it
//! goes. At each position the depth is solved so the vertical snow force
//! equals the load. Reported: F_c/N, the sideways over the vertical snow
//! force, against measured machining of snow and ice:
//! - frictionless rake face: F_c/N = tan Ψ (Komissarov 2021, from Lieu &
//!   Mote's ice machining: resultant almost normal to the rake face);
//! - compacted snow 383 kg/m³, 0.07 m/s: F_c/N ≈ 1.45 tan Ψ (Tada & Hirano,
//!   as digitised by Komissarov);
//! - compacted snow 550 kg/m³, 2–5 m/s: F_c/N ≈ tan Ψ + 0.2, independent of
//!   the angle of attack (Tada & Kobayashi, as digitised by Komissarov).
//!
//! Friction excluded. Repeated over memory cell sizes.
//!
//! Usage: machining [load_N_per_m] [conv | ke]
//! - conv: memory-cell sweep at 45° for groomed and hard piste;
//! - ke: sensitivity to the elastic reload stiffness (groomed, H_V = 1 N/mm³).

use edge_core::body::BodyState;
use edge_core::math::{Mat3, Vec3, det};
use edge_core::ski::{ContactSettings, Discretization, Placement, SkiContact, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Memory, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

const LENGTH: f64 = 0.3;
const WIDTH: f64 = 0.07;

fn main() {
    let load: f64 = std::env::args().nth(1).map(|s| s.parse().unwrap()).unwrap_or(700.0);
    if std::env::args().nth(2).as_deref() == Some("ke") {
        // Sensitivity to the unsourced elastic reload stiffness k_e.
        println!("k_e sensitivity at 45°, groomed, cell 0.125 mm (tan Ψ = 1)");
        for f in [2.0, 10.0, 100.0] {
            // Groomed H_V is 1 N/mm³ = 1e9 Pa/m, so k_e = f·H_V.
            let g = Snowpack::groomed();
            let pack = Snowpack::new("groomed", g.column.clone(), f * 1.0e9, g.mu_static, g.mu_kinetic, g.z_ref);
            let (e, ratio) = run(&pack, 0.125e-3, 45f64.to_radians(), load * LENGTH);
            println!("  k_e = {f:5.0}·H_V  depth {:6.3} mm  F_c/N {ratio:6.3}", e * 1e3);
        }
        return;
    }
    let mode = std::env::args().nth(2);
    if mode.as_deref() == Some("crushdiag") {
        // crushdiag <ke factor> <cell mm>: average piste with k_e scaled.
        let f: f64 = std::env::args().nth(3).map(|s| s.parse().unwrap()).unwrap_or(1.0);
        let cell: f64 = std::env::args().nth(4).map(|s| s.parse().unwrap()).unwrap_or(2.0) * 1e-3;
        let a = Snowpack::federolf_average();
        let pack = Snowpack::crush("avg", a.onset, 0.05e9, a.ke * f);
        let (e, ratio) = run(&pack, cell, 45f64.to_radians(), load * LENGTH);
        println!("k_e ×{f} cell {:.3} mm: δ_e {:.3} mm depth {:.3} mm F_c/N {ratio:.3}", cell * 1e3, pack.elastic_limit() * 1e3, e * 1e3);
        return;
    }
    if mode.as_deref() == Some("crush") {
        // Crush-front snow (0006 P6, L5) at the game raster: prediction is
        // F_c/N → tan Ψ (face normal), friction excluded.
        let deg: f64 = std::env::args().nth(3).map(|s| s.parse().unwrap()).unwrap_or(45.0);
        let t = det::tan(deg.to_radians());
        println!("crush-front snow, {deg}°, load {load} N/m, cell 2 mm: F_c/N (tan Ψ = {t:.3}, 1.45 tan Ψ = {:.3})", 1.45 * t);
        for pack in [Snowpack::federolf_average(), Snowpack::federolf_hard()] {
            let (e, ratio) = run(&pack, 2e-3, deg.to_radians(), load * LENGTH);
            println!("  {:<26} depth {:6.3} mm  F_c/N {ratio:6.3}  ({:.2} tan Ψ)", pack.name, e * 1e3, ratio / t);
        }
        return;
    }
    if matches!(mode.as_deref(), Some("conv") | Some("game")) {
        println!("convergence at 45°, load {load} N/m: F_c/N vs memory cell (tan Ψ = 1)");
        for pack in [Snowpack::groomed(), Snowpack::hard_piste()] {
            let cells: &[f64] = if mode.as_deref() == Some("game") { &[2e-3, 1e-3] } else { &[2e-3, 1e-3, 0.5e-3, 0.25e-3, 0.125e-3, 0.0625e-3] };
            for &cell in cells {
                let (e, ratio) = run(&pack, cell, 45f64.to_radians(), load * LENGTH);
                println!("  {:<12} cell {:7.4} mm  depth {:6.3} mm  cell/depth {:6.3}  F_c/N {ratio:6.3}", pack.name, cell * 1e3, e * 1e3, cell / e);
            }
        }
        return;
    }
    println!("tool {LENGTH} m × {WIDTH} m, vertical load {load} N/m, friction excluded");
    println!("  snow                 Ψ    cell(mm)  depth(mm)  F_c/N   tanΨ   1.45tanΨ  tanΨ+0.2");
    for pack in [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::hard_piste(), Snowpack::glacier()] {
        for deg in [15.0f64, 30.0, 45.0, 60.0] {
            for cell in [2e-3, 0.5e-3] {
                let (e, ratio) = run(&pack, cell, deg.to_radians(), load * LENGTH);
                let t = det::tan(deg.to_radians());
                println!(
                    "  {:<20} {deg:3.0}°  {:6.2}   {:8.3}   {ratio:6.3}  {t:5.3}  {:6.3}    {:6.3}",
                    pack.name,
                    cell * 1e3,
                    e * 1e3,
                    1.45 * t,
                    t + 0.2
                );
            }
        }
    }
}

/// Returns (depth at the end, mean F_c/N over the last half of the travel).
fn run(pack: &Snowpack, cell: f64, theta: f64, n_total: f64) -> (f64, f64) {
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(theta, 0.0, 0.0));
    let place = Placement { origin: Vec3::ZERO, rot };
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(LENGTH, WIDTH, 0.014)), Discretization::default(), place, None);
    let mut c = SkiContact::new(&m, ContactSettings::default());
    let base = w.states();
    let lowest = (0..c.stations().len())
        .flat_map(|k| {
            let st = &c.stations()[k];
            let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
            c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min);
    let mut snow = Snow::new(Terrain::flat(0.0), pack.clone());
    snow.memory = Memory::new(cell);
    let at = |dy: f64, depth: f64| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, dy, -lowest - depth);
        }
        s
    };
    let force = |c: &SkiContact, s: &[BodyState<f64>], snow: &Snow| -> Vec3 {
        (0..c.stations().len()).map(|k| c.station_wrench(k, snow, s).1).fold(Vec3::ZERO, |a, b| a + b)
    };
    // Depth carrying the load at sideways position y (bisection; the
    // vertical force grows monotonically with depth).
    let solve = |c: &SkiContact, snow: &Snow, y: f64| -> f64 {
        let (mut lo, mut hi) = (0.0, 1e-4);
        while force(c, &at(y, hi), snow).z < n_total {
            hi *= 2.0;
            assert!(hi < 0.5, "load not carried");
        }
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if force(c, &at(y, mid), snow).z < n_total {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        hi
    };
    // Settle in place, then travel sideways ~12 contact widths (at least 5 mm).
    let mut e = 0.0;
    for _ in 0..20 {
        e = solve(&c, &snow, 0.0);
        let s = at(0.0, e);
        c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &s);
        c.imprint(&s, &mut snow);
    }
    let travel = (12.0 * e / det::tan(theta)).max(5e-3);
    let n = 240;
    let (mut sum, mut cnt) = (0.0, 0);
    for i in 1..=n {
        let y = travel * i as f64 / n as f64;
        e = solve(&c, &snow, y);
        let s = at(y, e);
        let f = force(&c, &s, &snow);
        if i > n / 2 {
            sum += -f.y / f.z;
            cnt += 1;
        }
        if std::env::var("TRACE").is_ok() && i % 20 == 0 {
            println!("    y {:6.2} mm  depth {:.3} mm  F_c/N {:.3}", y * 1e3, e * 1e3, -f.y / f.z);
        }
        c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow: &snow }, &s);
        c.imprint(&s, &mut snow);
    }
    if std::env::var("PROFILE").is_ok() {
        // Plastic sinkage across the groove at mid-tool, against the edge.
        let s = at(travel, e);
        let k = (0..c.stations().len()).min_by(|&i, &j| c.stations()[i].pose(&s[m.bodies[c.stations()[i].node]], &s[m.bodies[c.stations()[i].node + 1]]).0.x.abs().total_cmp(&c.stations()[j].pose(&s[m.bodies[c.stations()[j].node]], &s[m.bodies[c.stations()[j].node + 1]]).0.x.abs())).unwrap();
        let st = &c.stations()[k];
        let (p, r) = st.pose(&s[m.bodies[st.node]], &s[m.bodies[st.node + 1]]);
        let edge = c.sections()[k].verts.iter().map(|v| p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).min_by(|a, b| a.z.total_cmp(&b.z)).unwrap();
        println!("    profile (cell {:.4} mm, depth {:.3} mm, facets {}): y − y_edge [mm], δ_p [mm]", cell * 1e3, e * 1e3, snow.memory.facet_count());
        for i in -20..=20 {
            let dy = i as f64 * 0.1e-3;
            print!(" {:+.1}:{:.3}", dy * 1e3, snow.memory.at(p.x, edge.y + dy) * 1e3);
            if (i + 21) % 8 == 0 {
                println!();
            }
        }
        println!();
    }
    (e, sum / cnt as f64)
}
