//! The dev-playable prototype's session for the browser (decision 0013):
//! one `edge_play::Session` stepped from a web worker, with flat arrays
//! of numbers the page reads (row, frame, surface). Nothing here feeds
//! back into the physics.

use std::cell::RefCell;

use edge_core::math::Vec3;
use edge_play::{Config, Session};
use edge_rider::Commands;

/// Floats in a step row.
pub const ROW: usize = 20;
/// Floats in the frame header.
pub const HEADER: usize = 36;
/// Floats per ski station in the frame.
pub const PER_STATION: usize = 11;

struct State {
    s: Session,
    row: [f64; ROW],
    frame: Vec<f64>,
    surface: Vec<f32>,
    lines: Vec<f64>,
}

thread_local! {
    static S: RefCell<Option<State>> = const { RefCell::new(None) };
    static START: core::cell::Cell<Option<(f64, f64, f64)>> = const { core::cell::Cell::new(None) };
}

/// Flight build: the next run starts at field (x, y) heading `h` (deg),
/// once; for looking at a spot.
pub fn set_start(x: f64, y: f64, h: f64) {
    START.with(|s| s.set(Some((x, y, h.to_radians()))));
}

/// New run: seed, snow index (`session::SNOWS`), ski (0 GS, 1 carver),
/// launch speed (m/s).
pub fn new_session(seed: u32, snow: u32, ski: u32, speed: f64, level: u32) {
    let cfg = Config { fid: Default::default(), seed: u64::from(seed), snow, ski: if ski == 0 { "gs" } else { "ca" }, speed, level, start: START.with(|s| s.take()) };
    let s = Session::new(cfg);
    S.with(|st| *st.borrow_mut() = Some(State { s, row: [0.0; ROW], frame: Vec::new(), surface: Vec::new(), lines: Vec::new() }));
}

pub fn set_cmd(tip: f64, fore_aft: f64, flex: f64, rotary: f64) {
    S.with(|st| {
        if let Some(x) = st.borrow_mut().as_mut() {
            x.s.cmd = Commands { tip, fore_aft, flex, rotary };
        }
    });
}

/// Flight build: a skating push off foot `side` (−1 left, +1 right).
pub fn skate(side: f64) {
    S.with(|st| {
        if let Some(x) = st.borrow_mut().as_mut() {
            x.s.skate(side);
        }
    });
}

/// Solver effort level (see `Session::set_effort`).
pub fn set_effort(level: u32) {
    S.with(|st| {
        if let Some(x) = st.borrow_mut().as_mut() {
            x.s.set_effort(level);
        }
    });
}

/// One step; 1 if it was taken, 0 if the session has failed.
pub fn step() -> i32 {
    S.with(|st| {
        let mut b = st.borrow_mut();
        let Some(x) = b.as_mut() else { return 0 };
        match x.s.step() {
            Ok(r) => {
                x.row = [
                    r.step as f64,
                    r.t,
                    r.h,
                    f64::from(r.iters),
                    f64::from(r.line),
                    f64::from(r.solves),
                    f64::from(r.columns[0]),
                    f64::from(r.columns[1]),
                    r.speed,
                    r.edge[0],
                    r.edge[1],
                    r.load[0],
                    r.load[1],
                    r.g,
                    if r.airborne { 1.0 } else { 0.0 },
                    r.cmd.tip,
                    r.cmd.fore_aft,
                    r.cmd.flex,
                    r.cmd.rotary,
                    if x.s.fallen() { f64::from(x.s.crash.max(1)) } else { 0.0 },
                ];
                1
            }
            Err(_) => 0,
        }
    })
}

pub fn row() -> *const f64 {
    S.with(|st| st.borrow().as_ref().map_or(core::ptr::null(), |x| x.row.as_ptr()))
}

fn push_rot(f: &mut Vec<f64>, r: &edge_core::math::Mat3) {
    for j in 0..3 {
        let c = r.col(j);
        f.extend_from_slice(&[c.x, c.y, c.z]);
    }
}

/// The frame the page draws, in the field's coordinates (pointer, length).
pub fn frame() -> (*const f64, usize) {
    S.with(|st| {
        let mut b = st.borrow_mut();
        let Some(x) = b.as_mut() else { return (core::ptr::null(), 0) };
        let s = &x.s;
        let w = &s.world;
        let r = &s.last;
        let tr = &w.bodies[s.skier.trunk];
        let states = w.states();
        let nst = s.contact(0).stations().len();
        let mut f = Vec::with_capacity(HEADER + 48 + 2 * (nst * PER_STATION + 4));
        // Sideways grip used: the feet's force across the skis over its
        // part along the snow normal.
        let ff: Vec3 = (0..2).flat_map(|k| s.contact(k).reports().iter().map(|rep| rep.force)).fold(Vec3::ZERO, |a, b| a + b);
        let boot = w.bodies[s.skier.boots[0]].rot();
        let n = w.snow.terrain.normal(tr.x.x, tr.x.y);
        let grip = if ff.dot(n) > 1.0 { ff.dot(boot.col(1)).abs() / ff.dot(n) } else { 0.0 };
        let mv = s.rider.moving();
        let st = &s.rider.state;
        f.extend_from_slice(&[
            w.t,
            w.h(),
            tr.v.norm(),
            r.edge[0],
            r.edge[1],
            r.load[0],
            r.load[1],
            r.g,
            if st.airborne { 1.0 } else { 0.0 },
            if s.fallen() { f64::from(s.crash.max(1)) } else { 0.0 },
            if s.failed.is_some() { 1.0 } else { 0.0 },
            if s.launched { 1.0 } else { 0.0 },
            f64::from(r.iters),
            f64::from(r.solves),
            f64::from(r.columns[0]),
            f64::from(r.columns[1]),
            s.trunk_height(),
            s.skis[0].profile.sidecut_radius(),
            nst as f64,
            st.felt_roll,
            st.felt_pitch,
            mv.tip,
            mv.fore_aft,
            mv.flex,
            mv.rotary,
            grip,
            s.steps as f64,
            f64::from(r.line),
            w.snow.columns.cell(),
            // Flight build: the trunk's velocity and spin (for the ragdoll
            // that takes over at a fall), and the share of ski on rock.
            tr.v.x,
            tr.v.y,
            tr.v.z,
            s.on_rock,
            tr.w.x,
            tr.w.y,
            tr.w.z,
        ]);
        // Trunk and boots: position and orientation columns.
        for b in [s.skier.trunk, s.skier.boots[0], s.skier.boots[1]] {
            let bd = &w.bodies[b];
            let p = s.to_field(bd.x);
            f.extend_from_slice(&[p.x, p.y, p.z]);
            push_rot(&mut f, &bd.rot());
        }
        // Hips and ankles.
        let legs = s.skier.legs(w);
        for leg in &legs.legs {
            let h = s.to_field(w.bodies[leg.trunk].point(leg.hip));
            let a = s.to_field(w.bodies[leg.boot].point(leg.ankle));
            f.extend_from_slice(&[h.x, h.y, h.z, a.x, a.y, a.z]);
        }
        // Skis: stations (pose, half width, load), then the lowest edge
        // point under the boot and its load, for the track.
        for k in 0..2 {
            let c = s.contact(k);
            let ski = &s.skis[k];
            let reps = c.reports();
            let mut low = (Vec3::ZERO, f64::INFINITY);
            let mid = nst / 2;
            for (i, sta) in c.stations().iter().enumerate() {
                let (p, rr) = sta.pose(&states[ski.bodies[sta.node]], &states[ski.bodies[sta.node + 1]]);
                let half = c.sections()[i].verts.iter().fold(0.0_f64, |m, v| m.max(v[0].abs()));
                let q = s.to_field(p);
                let (y, z) = (rr.col(1), rr.col(2));
                f.extend_from_slice(&[q.x, q.y, q.z, y.x, y.y, y.z, z.x, z.y, z.z, half, reps.get(i).map_or(0.0, |r| r.load)]);
                if i == mid {
                    for v in &c.sections()[i].verts {
                        let e = p + rr.mul_vec(Vec3::new(0.0, v[0], v[1]));
                        if e.z < low.1 {
                            low = (e, e.z);
                        }
                    }
                }
            }
            let q = s.to_field(low.0);
            let load: f64 = reps.iter().map(|r| r.load).sum();
            f.extend_from_slice(&[q.x, q.y, q.z, load]);
        }
        x.frame = f;
        (x.frame.as_ptr(), x.frame.len())
    })
}

/// The undisturbed surface sampled every `every` control spacings (f32
/// heights, row-major, x fastest). Dimensions via [`surface_dims`].
pub fn surface(every: u32) -> (*const f32, usize) {
    S.with(|st| {
        let mut b = st.borrow_mut();
        let Some(x) = b.as_mut() else { return (core::ptr::null(), 0) };
        let f = &x.s.field;
        let (nx, ny) = surface_dims_of(f, every);
        let d = f.spacing * f64::from(every);
        let mut out = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            for i in 0..nx {
                out.push(f.height(i as f64 * d, j as f64 * d) as f32);
            }
        }
        x.surface = out;
        (x.surface.as_ptr(), x.surface.len())
    })
}

/// Flight build: the level's mask (0 snow, 1 rock, 2 cornice or crevasse
/// face) at the points of [`surface`] at `every`, as f32s.
pub fn mask(every: u32) -> (*const f32, usize) {
    S.with(|st| {
        let mut b = st.borrow_mut();
        let Some(x) = b.as_mut() else { return (core::ptr::null(), 0) };
        let f = &x.s.field;
        let (nx, ny) = surface_dims_of(f, every);
        let e = every as usize;
        let mut out = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            for i in 0..nx {
                out.push(f32::from(x.s.run.mask[(j * e) * f.nx + i * e]));
            }
        }
        x.surface = out;
        (x.surface.as_ptr(), x.surface.len())
    })
}

fn surface_dims_of(f: &edge_core::snow::HeightField, every: u32) -> (usize, usize) {
    let e = every as usize;
    ((f.nx - 1) / e + 1, (f.ny - 1) / e + 1)
}

/// (nx, ny, spacing in m) of [`surface`] at `every`.
pub fn surface_dims(every: u32) -> [f64; 3] {
    S.with(|st| {
        st.borrow().as_ref().map_or([0.0; 3], |x| {
            let (nx, ny) = surface_dims_of(&x.s.field, every);
            [nx as f64, ny as f64, x.s.field.spacing * f64::from(every)]
        })
    })
}

/// The trail: its centre (field y) and half-width at every control
/// column along x, then the rollers' x. Layout: n, centres…, widths…,
/// m, rollers…, k, trees (x, y, height)…, c, cornices (x, y, dx, dy,
/// length, height)….
pub fn lines() -> (*const f64, usize) {
    S.with(|st| {
        let mut b = st.borrow_mut();
        let Some(x) = b.as_mut() else { return (core::ptr::null(), 0) };
        let run = &x.s.run;
        let half = 0.5 * (run.field.ny - 1) as f64 * run.field.spacing;
        let mut v = vec![run.centre.len() as f64];
        v.extend(run.centre.iter().map(|c| c + half));
        v.extend_from_slice(&run.half_width);
        v.push(run.rollers.len() as f64);
        v.extend_from_slice(&run.rollers);
        v.push(run.trees.len() as f64);
        v.extend(run.trees.iter().flatten());
        v.push(run.cornices.len() as f64);
        v.extend(run.cornices.iter().flatten());
        v.push(run.gates.len() as f64);
        v.extend(run.gates.iter().flatten());
        v.push(run.decor.len() as f64);
        v.extend(run.decor.iter().flatten());
        x.lines = v;
        (x.lines.as_ptr(), x.lines.len())
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn play_session_runs() {
        super::new_session(1, 2, 1, 8.0, 3);
        for _ in 0..30 {
            assert_eq!(super::step(), 1);
        }
        let (_, n) = super::frame();
        assert!(n > super::HEADER + 48);
        let (_, m) = super::surface(2);
        let d = super::surface_dims(2);
        assert_eq!(m, (d[0] * d[1]) as usize);
    }
}
