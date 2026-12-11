//! The ski-first game's exports (0018). The page's worker owns one session
//! and steps it against the wall clock; the frame is what it draws.

use std::cell::RefCell;
use std::sync::Arc;

use edge_core::math::{Mat3, Vec3};
use edge_ski::session::{Fidelity, Session};
use edge_ski::terrain::{Area, meadow};

thread_local! {
    static S: RefCell<Option<Session>> = const { RefCell::new(None) };
    static A: RefCell<Option<Arc<Area>>> = const { RefCell::new(None) };
    static BUF: RefCell<Vec<f64>> = const { RefCell::new(Vec::new()) };
    static BUF32: RefCell<Vec<f32>> = const { RefCell::new(Vec::new()) };
    static CFG: RefCell<Option<(u32, u32, Fidelity)>> = const { RefCell::new(None) };
}

/// Floats in the frame's header.
pub const HEADER: usize = 24;
/// Floats per ski station.
pub const PER_STATION: usize = 11;

fn area(seed: u32) -> Arc<Area> {
    A.with(|a| {
        let mut a = a.borrow_mut();
        if a.as_ref().is_none_or(|x| x.seed != seed as u64) {
            *a = Some(Arc::new(meadow(seed as u64)));
        }
        a.as_ref().unwrap().clone()
    })
}

fn out(v: Vec<f64>) -> *const f64 {
    BUF.with(|b| {
        *b.borrow_mut() = v;
        b.borrow().as_ptr()
    })
}

/// Length of the last buffer returned.
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_len() -> u32 {
    BUF.with(|b| b.borrow().len() as u32)
}

/// A new run: area seed, snow (`session::snow`), ski (0 GS, 1 carver),
/// cell (mm), ring spacing (mm), element (m), step (ms).
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_new(seed: u32, snow: u32, ski: u32, cell_mm: f64, ring_mm: f64, elem: f64, h_ms: f64) {
    let a = area(seed);
    let fid = Fidelity { cell: cell_mm * 1e-3, ring: ring_mm * 1e-3, element: elem, h: h_ms * 1e-3 };
    let s = Session::new_at(a.clone(), snow, if ski == 0 { "gs" } else { "ca" }, fid, (a.start.0, a.start.1), 30f64.to_radians());
    CFG.with(|c| *c.borrow_mut() = Some((snow, ski, fid)));
    S.with(|x| *x.borrow_mut() = Some(s));
}

/// A new run of the last `edge_ski_new`'s settings at (x, y), `angle`
/// (deg) off the fall line: the respawn after a fall.
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_respawn(seed: u32, x: f64, y: f64, angle: f64) {
    let a = area(seed);
    let Some((snow, ski, fid)) = CFG.with(|c| *c.borrow()) else { return };
    let s = Session::new_at(a, snow, if ski == 0 { "gs" } else { "ca" }, fid, (x, y), angle.to_radians());
    S.with(|x| *x.borrow_mut() = Some(s));
}

/// The player's intent, each −1…1: edge, rotary effort, pressure, fore–aft.
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_input(edge: f64, skid: f64, press: f64, fore: f64) {
    S.with(|x| {
        if let Some(s) = x.borrow_mut().as_mut() {
            s.input = edge_ski::brain::Input { edge, skid, press, fore };
        }
    });
}

/// One physics step; 1 if taken.
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_step() -> i32 {
    S.with(|x| x.borrow_mut().as_mut().map_or(0, |s| s.step() as i32))
}

/// Game time (s) and step (s).
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_time() -> f64 {
    S.with(|x| x.borrow().as_ref().map_or(0.0, |s| s.world.t))
}

fn push_pose(f: &mut Vec<f64>, x: Vec3, r: &Mat3) {
    f.extend_from_slice(&[x.x, x.y, x.z]);
    for j in 0..3 {
        let c = r.col(j);
        f.extend_from_slice(&[c.x, c.y, c.z]);
    }
}

/// The frame: header, platform and feet (position, rotation columns), ankles,
/// then each ski's station count and stations (position, y, z, half
/// width, load).
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_frame() -> *const f64 {
    S.with(|x| {
        let b = x.borrow();
        let Some(s) = b.as_ref() else { return out(Vec::new()) };
        let w = &s.world;
        let o = &s.brain.out;
        let bd = &w.bodies[s.body];
        let fallen = match s.fallen {
            None => 0.0,
            Some("down") => 1.0,
            Some("thrown") => 2.0,
            Some("tree") => 3.0,
            Some("off balance") => 4.0,
            Some(_) => 5.0,
        };
        let mut f = vec![
            w.t, w.h(), s.speed(), fallen, s.failed as u8 as f64, s.last.iters as f64, s.last.solves as f64, s.last.columns[0] as f64, s.last.columns[1] as f64,
            o.phi_bal, s.log.hold[0], o.phi_cmd, o.edge[0], o.edge[1], s.log.hold[1], s.load(0), s.load(1), o.goal[0], o.goal[1], o.contact, bd.v.x, bd.v.y, bd.v.z, w.snow.columns.cell(),
        ];
        debug_assert_eq!(f.len(), HEADER);
        push_pose(&mut f, bd.x, &bd.rot());
        for &bt in &s.boots {
            let b = &w.bodies[bt];
            push_pose(&mut f, b.x, &b.rot());
        }
        let st = w.system::<edge_core::skier::Legs>(s.stance);
        for leg in &st.legs {
            let p = w.bodies[leg.boot].point(leg.ankle);
            f.extend_from_slice(&[p.x, p.y, p.z]);
        }
        let states = w.states();
        for k in 0..2 {
            let c = s.contact(k);
            let reps = c.reports();
            let stations = c.stations();
            f.push(stations.len() as f64);
            for (i, sta) in stations.iter().enumerate() {
                let ski = &s.skis[k];
                let (p, rr) = sta.pose(&states[ski.bodies[sta.node]], &states[ski.bodies[sta.node + 1]]);
                let half = c.sections()[i].verts.iter().fold(0.0_f64, |m, v| m.max(v[0].abs()));
                let (y, z) = (rr.col(1), rr.col(2));
                f.extend_from_slice(&[p.x, p.y, p.z, y.x, y.y, y.z, z.x, z.y, z.z, half, reps.get(i).map_or(0.0, |r| r.load)]);
            }
        }
        out(f)
    })
}

/// The surface every `every` control points, as f32 heights (x fastest);
/// then `edge_ski_dims` gives nx, ny, spacing.
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_surface(seed: u32, every: u32) -> *const f32 {
    let a = area(seed);
    let e = every.max(1) as usize;
    let f = &a.field;
    let (nx, ny) = ((f.nx - 1) / e + 1, (f.ny - 1) / e + 1);
    let mut v = Vec::with_capacity(nx * ny);
    for j in 0..ny {
        for i in 0..nx {
            v.push(f.height((i * e) as f64 * f.spacing, (j * e) as f64 * f.spacing) as f32);
        }
    }
    BUF.with(|b| *b.borrow_mut() = vec![nx as f64, ny as f64, e as f64 * f.spacing]);
    BUF32.with(|b| {
        *b.borrow_mut() = v;
        b.borrow().as_ptr()
    })
}

/// The last surface's dimensions: [nx, ny, spacing].
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_dims() -> *const f64 {
    BUF.with(|b| b.borrow().as_ptr())
}

/// Trees and runs: [n_trees, (x, y, h)…, n_runs, per run (rating, half,
/// x0, x1, start sign x, start sign y, n, centre y every 10 m…)].
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_scene(seed: u32) -> *const f64 {
    let a = area(seed);
    let mut v = vec![a.trees.len() as f64];
    for t in &a.trees {
        v.extend_from_slice(t);
    }
    v.push(a.runs.len() as f64);
    for r in &a.runs {
        let xs: Vec<f64> = (0..r.centre.len()).step_by(10).map(|i| r.centre[i]).collect();
        v.extend_from_slice(&[r.rating as f64, r.half, r.x0, r.x1, r.x0 + 5.0, r.centre[(r.x0 + 5.0) as usize] + r.half + 2.0, xs.len() as f64]);
        v.extend(xs);
    }
    out(v)
}

/// The run names, joined by '\n', as bytes (pointer; length via
/// `edge_ski_len` counts f64s, so use `edge_ski_names_len`).
#[unsafe(no_mangle)]
pub extern "C" fn edge_ski_start(seed: u32) -> *const f64 {
    let a = area(seed);
    out(vec![a.start.0, a.start.1, a.start.2])
}
