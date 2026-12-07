//! Mössner's lateral shear test, replicated with prescribed motion
//! (decision 0003 gate).
//!
//! An edged tool (a uniform ski segment) is pressed into flat snow until its
//! lowest point is `e` deep, imprinting the snow at each increment. It is
//! then pushed sideways (the direction its base faces) at constant depth,
//! with the matching velocity, committing and imprinting every increment as
//! the world does. The snow's sideways resistance per unit length, divided
//! by the depth, is compared with the preset's S_f. Mössner et al. 2013
//! (J. Glaciol. 59(218)) measured S_f = F_t/(L·e) = 0.04–0.40 N/mm² with a
//! vertical blade (edge angle 90°, the default here). Friction is excluded:
//! this is the snow's own resistance. Repeated over memory cell sizes: the
//! result must not depend on them.
//!
//! Prints, per snow and cell size: the peak and the value after 1 mm of
//! travel of the implied S_f; the compaction part of the sideways force (the
//! old plowing mechanism, now absent in translation); which mechanism sets
//! the yield; and the removed depth left behind.
//!
//! Usage: lateral_shear [e_mm] [edge_deg]

use edge_core::body::BodyState;
use edge_core::math::{Mat3, Vec3};
use edge_core::ski::{ContactSettings, Discretization, Placement, SkiContact, SkiModel, SkiProfile, uniform_test_beam};
use edge_core::snow::{Snow, Snowpack, Terrain};
use edge_core::system::{EvalCtx, ForceSystem};
use edge_core::world::World;

const LENGTH: f64 = 0.3;
const WIDTH: f64 = 0.07;
const H: f64 = 1e-3;

fn main() {
    let e: f64 = std::env::args().nth(1).map(|s| s.parse::<f64>().unwrap() * 1e-3).unwrap_or(1e-3);
    let theta: f64 = std::env::args().nth(2).map(|s| s.parse::<f64>().unwrap().to_radians()).unwrap_or(90f64.to_radians());
    println!("tool {LENGTH} m × {WIDTH} m, edge angle {:.0}°, depth e = {:.2} mm; measured S_f 0.04–0.40 N/mm²", theta.to_degrees(), e * 1e3);
    for pack in [Snowpack::soft_piste(), Snowpack::groomed(), Snowpack::hard_piste(), Snowpack::glacier()] {
        println!("{} (H_V {} N/mm³, preset S_f {:.3} N/mm²):", pack.name, (pack.column.initial_hardness() * 1e-9 * 1e3).round() / 1e3, pack.s_f * 1e-6);
        for cell in [2e-3, 1e-3, 0.5e-3, 0.25e-3] {
            let r = run(&pack, cell, e, theta);
            println!(
                "  cell {:.2} mm: S_f peak {:6.3}, at 1 mm {:6.3} N/mm²; compaction part {:+.2e} N/m; {}; removed to {:.3} mm",
                cell * 1e3,
                r.peak / e * 1e-6,
                r.at_1mm / e * 1e-6,
                r.compaction_lateral,
                if r.governs { "shear-off governs" } else { "plowing governs" },
                r.removed * 1e3
            );
        }
    }
}

struct Outcome {
    peak: f64,
    at_1mm: f64,
    compaction_lateral: f64,
    governs: bool,
    removed: f64,
}

/// Sideways resistance per unit length (N/m) and what produced it.
fn run(pack: &Snowpack, cell: f64, e: f64, theta: f64) -> Outcome {
    let mut w = World::new(H);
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
    let mut snow = Snow::new(Terrain::flat(0.0), pack.clone()).with_cell(cell);
    let at = |dy: f64, depth: f64, v: Vec3| -> Vec<BodyState<f64>> {
        let mut s = base.clone();
        for &b in &m.bodies {
            s[b].x += Vec3::new(0.0, dy, -lowest - depth);
            s[b].v = v;
        }
        s
    };
    c.anchor_unset(&at(0.0, 0.0, Vec3::ZERO));
    // Sideways force per unit length: total snow force (no friction) and
    // its compaction part.
    let step = |c: &mut SkiContact, s: &[BodyState<f64>], snow: &mut Snow| -> (f64, f64, bool) {
        let (mut snow_y, mut comp_y, mut governs) = (0.0, 0.0, false);
        for k in 0..c.stations().len() {
            let wr = c.station_wrenches(k, snow, s, H);
            snow_y += wr.compaction.0.y + wr.shear.0.y;
            comp_y += wr.compaction.0.y;
            governs |= wr.shear_governs;
        }
        c.commit(&EvalCtx { t: 0.0, h: H, snow }, s);
        c.imprint(s, snow);
        (-snow_y / LENGTH, -comp_y / LENGTH, governs)
    };
    // Press to depth e in 50 increments.
    for i in 1..=50 {
        step(&mut c, &at(0.0, e * i as f64 / 50.0, Vec3::new(0.0, 0.0, -e / 50.0 / H)), &mut snow);
    }
    // Push sideways (+y: the way the base faces) at constant depth.
    let mut out = Outcome { peak: 0.0, at_1mm: 0.0, compaction_lateral: 0.0, governs: false, removed: 0.0 };
    let dy = 0.01e-3;
    for i in 1..=300 {
        let y = dy * i as f64;
        let (res, comp, governs) = step(&mut c, &at(y, e, Vec3::new(0.0, dy / H, 0.0)), &mut snow);
        out.peak = out.peak.max(res);
        out.compaction_lateral = if comp.abs() > out.compaction_lateral.abs() { comp } else { out.compaction_lateral };
        out.governs = governs;
        if i == 100 {
            out.at_1mm = res;
        }
    }
    // Deepest removal anywhere across the tool's path at mid-length.
    out.removed = (-500..=500).map(|i| snow.memory.removed_at(0.0, i as f64 * 1e-4)).fold(0.0, f64::max);
    out
}
