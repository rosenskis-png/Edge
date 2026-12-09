//! Mössner's lateral shear test, replicated with prescribed motion.
//!
//! An edged tool (a uniform ski segment) is pressed into flat snow until its
//! lowest corner is `e` deep, imprinting the snow at each increment, then
//! pushed sideways (the direction its tilted base faces) at constant depth.
//! The snow's sideways resistance per unit length, divided by the depth, is
//! compared with the measured failure stress S_f = F_t/(L·e) =
//! 0.04–0.40 N/mm² (Mössner et al. 2013, J. Glaciol. 59(218)). Friction is
//! excluded: this is the snow's own resistance. Repeated over memory cell
//! sizes to show how the column model's answer depends on resolution.
//!
//! Usage: lateral_shear [e_mm] [edge_deg]

use edge_core::body::BodyState;
use edge_core::math::{Mat3, Vec3};
use edge_core::ski::{ContactSettings, Discretization, Placement, SkiContact, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Memory, Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

const LENGTH: f64 = 0.3;
const WIDTH: f64 = 0.07;

fn main() {
    let e: f64 = std::env::args().nth(1).map(|s| s.parse::<f64>().unwrap() * 1e-3).unwrap_or(1e-3);
    let theta: f64 = std::env::args().nth(2).map(|s| s.parse::<f64>().unwrap().to_radians()).unwrap_or(45f64.to_radians());
    println!("tool {LENGTH} m × {WIDTH} m, edge angle {:.0}°, depth e = {:.2} mm; measured S_f 0.04–0.40 N/mm²", theta.to_degrees(), e * 1e3);
    for pack in [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::hard_piste(), Snowpack::glacier()] {
        for cell in [2e-3, 1e-3, 0.5e-3, 0.25e-3] {
            let (peak, at_1mm) = run(&pack, cell, e, theta);
            println!(
                "{:<20} cell {:.2} mm: peak F/L {:7.1} N/m → S_f {:6.3} N/mm²; at 1 mm travel {:6.3} N/mm²",
                pack.name,
                cell * 1e3,
                peak,
                peak / e * 1e-6,
                at_1mm / e * 1e-6
            );
        }
    }
}

/// Returns (peak, value after 1 mm travel) of the sideways resistance per
/// unit length (N/m).
fn run(pack: &Snowpack, cell: f64, e: f64, theta: f64) -> (f64, f64) {
    let mut w = World::new(1e-3);
    let rot = Mat3::exp_rot(Vec3::new(theta, 0.0, 0.0));
    let place = Placement { origin: Vec3::ZERO, rot };
    let m = SkiModel::build(&mut w, SkiProfile::new(uniform_test_beam(LENGTH, WIDTH, 0.014)), Discretization::default(), place, None);
    let mut c = SkiContact::new(&m, ContactSettings::default());
    let base = w.states();
    // Lowest section point with the tool at the origin.
    let lowest = (0..c.stations().len())
        .flat_map(|k| {
            let st = &c.stations()[k];
            let (p, r) = st.pose(&base[m.bodies[st.node]], &base[m.bodies[st.node + 1]]);
            c.sections()[k].verts.iter().map(move |v| (p + r.mul_vec(Vec3::new(0.0, v[0], v[1]))).z).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min);
    // Snow surface at z = 0; the tool starts just touching it.
    let mut snow = Snow::new(Terrain::flat(0.0), pack.clone());
    snow.memory = Memory::new(cell);
    let at = |dy: f64, depth: f64| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, dy, -lowest - depth);
        }
        s
    };
    let step = |c: &mut SkiContact, s: &[BodyState<f64>], snow: &mut Snow| -> Vec3 {
        let f = (0..c.stations().len()).map(|k| c.station_wrench(k, snow, s).1).fold(Vec3::ZERO, |a, b| a + b);
        c.commit(&EvalCtx { t: 0.0, h: 1e-3, snow }, s);
        c.imprint(s, snow);
        snow.finish_step();
        f
    };
    // Press to depth e in 50 increments.
    for i in 1..=50 {
        step(&mut c, &at(0.0, e * i as f64 / 50.0), &mut snow);
    }
    // Push sideways (+y: the way the base faces) at constant depth.
    let (mut peak, mut at_1mm) = (0.0f64, 0.0);
    let dy = 0.01e-3;
    for i in 1..=300 {
        let y = dy * i as f64;
        let f = step(&mut c, &at(y, e), &mut snow);
        let res = -f.y / LENGTH;
        peak = peak.max(res);
        if i == 100 {
            at_1mm = res;
        }
    }
    (peak, at_1mm)
}
