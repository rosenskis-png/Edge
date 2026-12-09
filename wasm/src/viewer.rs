//! The dev viewer's session (README, Milestone 1: "the dev viewer shows it
//! running on a phone"): the cornering bench of 0008 — the GS ski under a
//! 43 kg carriage, carving on flat snow — stepped from the page, with a
//! frame of numbers the page draws. Nothing here feeds back into the
//! physics; the session is the bench's own setup (`golden::corner_run`).

use std::cell::RefCell;

use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Vec3, det};
use edge_core::ski::{ColumnSettings, ContactSettings, Discretization};
use edge_core::snow::{Columns, Memory, Snowpack};

/// Longest time step (s; `Snowpack::step_limit` may shorten it) and
/// column cell (m) of the bench.
const H: f64 = 2e-3;
const CELL: f64 = 0.5e-3;
/// Time (s) the carriage settles before launch.
const SETTLE: f64 = 0.3;
/// Load (kg) on the ski.
const LOAD: f64 = 43.0;
/// Cross-sections drawn, as fractions of the stations (tail → tip).
const CUTS: [f64; 3] = [0.15, 0.5, 0.85];
/// Groove samples per cross-section, spacing (m).
const SAMPLES: usize = 161;
const SAMPLE_DX: f64 = 1e-3;
/// Section vertices sent per cross-section (padded).
const MAXV: usize = 24;
/// Floats per station in the frame.
pub const PER_STATION: usize = 11;
/// Header floats.
pub const HEADER: usize = 20;

struct Session {
    c: Corner,
    steps: u32,
    settle: u32,
    speed: f64,
    edge: f64,
    failed: bool,
    last_iters: u32,
    retries: u32,
    frame: Vec<f64>,
}

thread_local! {
    static S: RefCell<Option<Session>> = const { RefCell::new(None) };
}

/// The snow states the viewer offers: Mössner's Stuben piste (the bench's
/// own), then Federolf's soft, average and hard pistes.
fn pack(snow: u32) -> Snowpack {
    match snow {
        1 => Snowpack::federolf_soft(),
        2 => Snowpack::federolf_average(),
        3 => Snowpack::federolf_hard(),
        _ => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
    }
}

/// Builds the bench: speed (m/s), edge angle (degrees), snow state.
pub fn new_session(speed: f64, edge_deg: f64, snow: u32) {
    let edge = edge_deg.to_radians();
    let (ski, pack) = (mossner_ski("gs"), pack(snow));
    let h = H.min(pack.step_limit(ski.edge.radius, edge));
    let stray = 4.0 * pack.contact_width(ski.edge.radius, edge);
    let spec = CornerSpec {
        ski,
        pack,
        load: LOAD,
        edge_angle: -edge,
        pitch_kr: 0.0,
        h,
        disc: Discretization::default(),
        contact: ContactSettings::default(),
        columns: Some(ColumnSettings::default()),
    };
    let mut c = Corner::build(&spec);
    c.world.max_stray = stray.is_finite().then_some(stray);
    c.world.snow.memory = Memory::new(CELL);
    c.world.snow.columns = Columns::new(CELL);
    S.with(|s| *s.borrow_mut() = Some(Session { c, steps: 0, settle: (SETTLE / h).round() as u32, speed, edge, failed: false, last_iters: 0, retries: 0, frame: Vec::new() }));
}

/// Advances `n` steps (settling first, then launch at the set speed on a
/// carve of half the edge's demand, as `corner_run`). Returns the Newton
/// iterations taken, or −1 once a step has failed.
pub fn step(n: u32) -> i32 {
    S.with(|s| {
        let mut b = s.borrow_mut();
        let Some(ss) = b.as_mut() else { return -1 };
        if ss.failed {
            return -1;
        }
        let mut iters = 0;
        for _ in 0..n {
            if ss.steps == ss.settle {
                let r0 = ss.c.edge_radius();
                let (v, e) = (ss.speed, ss.edge);
                let dr = ss.c.drive_mut();
                dr.c_lat = 0.0;
                dr.speed = v;
                dr.lateral = LOAD * (v * v / r0 - 0.5 * 9.81 * det::tan(e));
                ss.c.launch(v, v / r0);
                ss.c.world.t = 0.0;
            }
            match ss.c.world.step_retry(RETRY_DEPTH) {
                Ok((st, retried)) => {
                    iters += st.iterations;
                    ss.last_iters = st.iterations as u32;
                    ss.retries += (retried - 1) as u32;
                    ss.steps += 1;
                }
                Err(_) => {
                    ss.failed = true;
                    return -1;
                }
            }
        }
        iters as i32
    })
}

/// Fills the frame and returns it (pointer, length) for the page to read.
pub fn frame() -> (*const f64, usize) {
    S.with(|s| {
        let mut b = s.borrow_mut();
        let Some(ss) = b.as_mut() else { return (core::ptr::null(), 0) };
        let c = &ss.c;
        let w = &c.world;
        let cv = c.contact();
        let states = w.states();
        let car = &w.bodies[c.carriage];
        let head = car.rot().col(0);
        let reports = cv.reports();
        let stations = cv.stations();
        let sections = cv.sections();
        let mut f = Vec::with_capacity(HEADER + stations.len() * PER_STATION + CUTS.len() * (1 + 2 * MAXV + SAMPLES));
        let load: f64 = reports.iter().map(|r| r.load).sum();
        f.extend_from_slice(&[
            w.t,
            if ss.steps < ss.settle { 0.0 } else { 1.0 },
            (car.v.x * car.v.x + car.v.y * car.v.y).sqrt(),
            if ss.steps > ss.settle { c.edge_radius() } else { f64::NAN },
            c.ski.profile.sidecut_radius() * det::cos(ss.edge),
            f64::from(ss.last_iters),
            stations.len() as f64,
            car.x.x,
            car.x.y,
            car.x.z,
            det::atan2(head.y, head.x),
            c.column_count() as f64,
            CUTS.len() as f64,
            SAMPLES as f64,
            load,
            if ss.failed { 1.0 } else { 0.0 },
            f64::from(ss.retries),
            ss.speed,
            ss.edge.to_degrees(),
            MAXV as f64,
        ]);
        let mut poses = Vec::with_capacity(stations.len());
        for (k, st) in stations.iter().enumerate() {
            let (p, r) = st.pose(&states[c.ski.bodies[st.node]], &states[c.ski.bodies[st.node + 1]]);
            let half = sections[k].verts.iter().fold(0.0_f64, |m, v| m.max(v[0].abs()));
            let (y, z) = (r.col(1), r.col(2));
            f.extend_from_slice(&[p.x, p.y, p.z, y.x, y.y, y.z, z.x, z.y, z.z, half, reports.get(k).map_or(0.0, |r| r.load)]);
            poses.push((p, r));
        }
        // Cross-sections: the section polygon and the groove (the columns'
        // plastic sinkage) in the vertical plane through the station across
        // its heading, as (u, z) with u horizontal, positive to the ski's +y.
        let cols = &w.snow.columns;
        let cell = cols.cell();
        for frac in CUTS {
            let k = ((stations.len() - 1) as f64 * frac).round() as usize;
            let (p, r) = poses[k];
            let y = r.col(1);
            let yh = Vec3::new(y.x, y.y, 0.0) * (1.0 / (y.x * y.x + y.y * y.y).sqrt().max(1e-12));
            f.push(stations[k].s);
            let verts = &sections[k].verts;
            for i in 0..MAXV {
                match verts.get(i) {
                    Some(v) => {
                        let q = r.mul_vec(Vec3::new(0.0, v[0], v[1]));
                        f.extend_from_slice(&[q.x * yh.x + q.y * yh.y, p.z + q.z]);
                    }
                    None => f.extend_from_slice(&[f64::NAN, f64::NAN]),
                }
            }
            for i in 0..SAMPLES {
                let u = (i as f64 - (SAMPLES / 2) as f64) * SAMPLE_DX;
                let (x, yy) = (p.x + u * yh.x, p.y + u * yh.y);
                let dp = cols.get((x / cell).floor() as i64, (yy / cell).floor() as i64);
                f.push(-dp);
            }
        }
        ss.frame = f;
        (ss.frame.as_ptr(), ss.frame.len())
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn session_runs() {
        super::new_session(8.0, 35.0, 0);
        assert!(super::step(160) > 0);
        let (_, n) = super::frame();
        assert!(n > super::HEADER);
    }
}
