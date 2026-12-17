// Game solver preset, from world-sim 69eab36 and core 4cf8f0e (2026-12-17).
// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
//! Owner-thread runtime registry. All lengths are element counts.
//! Pointer spans, alignment and lifetime requirements are in edge_sim.h.
use super::*;
use crate::tracks::{Tile, Tracks};
use std::{
    cell::RefCell,
    collections::HashMap,
    panic::{AssertUnwindSafe, catch_unwind},
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::Instant,
};
type Outcome<T> = Result<T, (i32, String)>;
const BAD: i32 = 1;
const HANDLE: i32 = 2;
const SHORT: i32 = 3;
const SOLVE: i32 = 4;
const PANIC: i32 = 5;
const NODES: usize = 64;
const CONTACTS: usize = 128;
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CConfig {
    pub version: u32,
    pub play: u32,
    pub race: u32,
    pub reserved: u32,
    pub delay_s: f64,
    pub pitch_nm: f64,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Pose {
    pub position: [f64; 3],
    pub rotation: [f64; 4],
    pub velocity: [f64; 3],
    pub angular: [f64; 3],
}
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Ski {
    pub plate: Pose,
    pub slider: Pose,
    pub nodes: [Pose; NODES],
    pub node_count: u32,
    pub reserved: u32,
    pub edge: f64,
    pub slip: f64,
    pub load: f64,
    pub tip: f64,
    pub tail: f64,
    pub yaw: f64,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Contact {
    pub id: u64,
    pub force: f64,
    pub penetration: f64,
    pub term: u32,
    pub reserved: u32,
}
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Snapshot {
    pub version: u32,
    pub flags: u32,
    pub time: f64,
    pub h: f64,
    pub lag: f64,
    pub skis: [Ski; 2],
    pub iterations: u64,
    pub retries: u64,
    pub steps: u64,
    pub contact_count: u32,
    pub reserved: u32,
    pub contacts: [Contact; CONTACTS],
}
impl Runtime {
    fn pose(&self, id: usize) -> Pose {
        let b = &self.w.bodies[id];
        Pose {
            position: (b.x + self.w.origin).to_array(),
            rotation: [b.q.w, b.q.x, b.q.y, b.q.z],
            velocity: b.v.to_array(),
            angular: b.w.to_array(),
        }
    }
    fn snapshot(&self, lag: f64, stalled: bool) -> Snapshot {
        let mut flags = if self.fallen {
            8
        } else if stalled {
            2
        } else {
            0
        };
        let skis = std::array::from_fn(|i| {
            let u = &self.units[i];
            let m = self.w.system::<Mount>(u.mount);
            let mut nodes = [Pose::default(); NODES];
            for (&id, p) in u.ski.bodies.iter().zip(&mut nodes) {
                *p = self.pose(id);
            }
            let reports = self.w.system::<ColumnContact>(u.contact).reports();
            let (rear, front) = reports.split_at(reports.len() / 2);
            let tail: f64 = rear.iter().map(|r| r.load).sum();
            let tip: f64 = front.iter().map(|r| r.load).sum();
            let (edge, slip) = u.measurements(&self.w);
            if edge.abs() > 70f64.to_radians() {
                flags |= 1
            }
            Ski {
                plate: self.pose(m.a),
                slider: self.pose(m.b),
                nodes,
                node_count: u.ski.bodies.len() as u32,
                reserved: 0,
                edge,
                slip,
                load: tail + tip,
                tip,
                tail,
                yaw: u.phi(&self.w),
            }
        });
        let mut contacts = [Contact::default(); CONTACTS];
        let mut count = 0;
        for rep in self.w.system::<ObstacleContact>(self.obs).reports() {
            if let Some(i) = rep.obstacle {
                flags |= 4;
                contacts[count] = Contact {
                    id: self.ids[i as usize],
                    force: rep.normal - rep.ground,
                    penetration: rep.depth,
                    term: rep.term,
                    reserved: 0,
                };
                count += 1;
            }
        }
        Snapshot {
            version: 1,
            flags,
            time: self.time,
            h: self.w.h(),
            lag,
            skis,
            iterations: self.iterations as u64,
            retries: self.retries as u64,
            steps: self.log.len() as u64,
            contact_count: count as u32,
            reserved: 0,
            contacts,
        }
    }
}
struct Instance {
    package: Arc<edge_world::World>,
    config: Config,
    start: Option<Start>,
    run: Option<Runtime>,
    tracks: Tracks,
    lag: f64,
    stalled: bool,
}
impl Instance {
    fn begin(&mut self, start: Start) -> Outcome<()> {
        if ![start.x, start.y, start.heading, start.speed, start.stance]
            .iter()
            .all(|n| n.is_finite())
            || start.speed < 0.
            || start.stance.abs() > 1.
        {
            return Err((BAD, "invalid start".into()));
        }
        let w = &self.package;
        let field = &w.surface;
        if [start.x, start.y].iter().enumerate().any(|(i, x)| {
            let u = (x - w.origin[i]) / field.spacing;
            u < 1. || u > ([field.nx, field.ny][i] - 2) as f64
        }) {
            return Err((BAD, "start outside authored terrain".into()));
        }
        let run =
            Runtime::start(self.package.clone(), self.config, start).map_err(|s| (SOLVE, s))?;
        if run.units.iter().any(|u| u.ski.bodies.len() > NODES)
            || run.w.system::<ObstacleContact>(run.obs).reports().len() > CONTACTS
        {
            return Err((SHORT, "snapshot layout cannot hold this model".into()));
        }
        self.start = Some(start);
        self.run = Some(run);
        self.tracks = Tracks::default();
        self.lag = 0.;
        self.stalled = false;
        Ok(())
    }
}
static NEXT: AtomicU64 = AtomicU64::new(1);
thread_local! {
 static SIMS:RefCell<HashMap<u64,Instance>>=RefCell::new(HashMap::new());
 static ERROR:RefCell<(u64,String)>=const{RefCell::new((0,String::new()))};
}
fn guard(h: u64, f: impl FnOnce() -> Outcome<()>) -> i32 {
    let (code, why) = match catch_unwind(AssertUnwindSafe(f)) {
        Ok(Ok(())) => return 0,
        Ok(Err(e)) => e,
        Err(_) => (
            PANIC,
            String::from("caught simulation panic, reset required"),
        ),
    };
    if code == PANIC {
        let _ = SIMS.try_with(|s| {
            if let Ok(mut a) = s.try_borrow_mut()
                && let Some(i) = a.get_mut(&h)
            {
                i.stalled = true
            }
        });
    }
    let _ = ERROR.try_with(|s| {
        if let Ok(mut a) = s.try_borrow_mut() {
            *a = (h, why)
        }
    });
    code
}
fn with(h: u64, f: impl FnOnce(&mut Instance) -> Outcome<()>) -> Outcome<()> {
    SIMS.with(|s| {
        f(s.borrow_mut()
            .get_mut(&h)
            .ok_or_else(|| (HANDLE, "wrong thread or stale sim handle".into()))?)
    })
}
fn check<T>(p: *const T, n: usize) -> Outcome<()> {
    if n > 0 && (p.is_null() || !p.is_aligned() || n > isize::MAX as usize / size_of::<T>()) {
        Err((BAD, "invalid pointer or length".into()))
    } else {
        Ok(())
    }
}
#[unsafe(no_mangle)]
pub extern "C" fn edge_sim_abi_version() -> i32 {
    catch_unwind(|| 1).unwrap_or(-1)
}
/// # Safety
/// buf must have cap writable bytes, or cap is zero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_sim_last_error(h: u64, buf: *mut u8, cap: usize) -> i32 {
    catch_unwind(|| {
        ERROR.with(|s| {
            if check(buf, cap).is_err() {
                return -1;
            }
            let e = s.borrow();
            let msg = if e.0 == h { e.1.as_bytes() } else { &[] };
            if cap > 0 {
                let n = msg.len().min(cap - 1);
                unsafe {
                    std::ptr::copy_nonoverlapping(msg.as_ptr(), buf, n);
                    buf.add(n).write(0);
                }
            }
            msg.len() as i32
        })
    })
    .unwrap_or(-1)
}
/// # Safety
/// Supply one valid config and a separate writable handle.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_sim_create(world: u64, cfg: *const CConfig, out: *mut u64) -> i32 {
    guard(0, || {
        check(out, 1)?;
        unsafe { out.write(0) };
        check(cfg, 1)?;
        let c = unsafe { cfg.read() };
        if c.version != 1
            || c.reserved != 0
            || c.race > 1
            || c.play > 1
            || !c.delay_s.is_finite()
            || c.delay_s < 0.
            || !c.pitch_nm.is_finite()
        {
            return Err((BAD, "invalid v1 configuration".into()));
        }
        let package = edge_world::abi::acquire(world).map_err(|s| (HANDLE, s))?;
        package.package_slope();
        let config = Config {
            play: c.play != 0,
            race: c.race != 0,
            delay: c.delay_s,
            pitch: c.pitch_nm,
        };
        let id = NEXT
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| n.checked_add(1))
            .map_err(|_| (HANDLE, "handles exhausted".into()))?;
        SIMS.with(|s| {
            s.borrow_mut().insert(
                id,
                Instance {
                    package,
                    config,
                    start: None,
                    run: None,
                    tracks: Tracks::default(),
                    lag: 0.,
                    stalled: false,
                },
            )
        });
        unsafe { out.write(id) };
        Ok(())
    })
}
#[unsafe(no_mangle)]
pub extern "C" fn edge_sim_destroy(h: u64) -> i32 {
    guard(h, || {
        if h != 0 && SIMS.with(|s| s.borrow_mut().remove(&h).is_none()) {
            return Err((HANDLE, "wrong thread or stale sim handle".into()));
        }
        Ok(())
    })
}
/// # Safety
/// pose must point to one initialized EdgeSimStart.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_sim_start(h: u64, pose: *const Start) -> i32 {
    guard(h, || {
        check(pose, 1)?;
        with(h, |s| s.begin(unsafe { pose.read() }))
    })
}
#[unsafe(no_mangle)]
pub extern "C" fn edge_sim_reset(h: u64) -> i32 {
    guard(h, || {
        with(h, |s| {
            s.begin(s.start.ok_or_else(|| (BAD, "start first".into()))?)
        })
    })
}
/// # Safety
/// Input and output must be separate valid spans for one struct each.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_sim_advance(
    h: u64,
    until: f64,
    input: *const Input,
    out: *mut Snapshot,
) -> i32 {
    guard(h, || {
        check(input, 1)?;
        check(out, 1)?;
        let cmd = unsafe { input.read() };
        if !until.is_finite()
            || until < 0.
            || ![cmd.edge, cmd.rotary, cmd.stance]
                .iter()
                .all(|v| v.is_finite() && v.abs() <= 1.)
        {
            return Err((BAD, "invalid time or request".into()));
        }
        with(h, |s| {
            let r = s.run.as_mut().ok_or_else(|| (BAD, "start first".into()))?;
            if s.stalled {
                return Err((SOLVE, "reset required".into()));
            }
            let now = Instant::now();
            let t = r.time;
            while !r.fallen && r.time < until {
                // A split can accept its first half before the second half
                // fails. Expose only the last whole committed frame to C.
                let mut prior = r.snapshot(s.lag, true);
                if let Err(why) = r.step(cmd) {
                    if r.fallen {
                        break;
                    }
                    s.stalled = true;
                    s.lag = (s.lag + now.elapsed().as_secs_f64() - (r.time - t)).max(0.);
                    prior.lag = s.lag;
                    unsafe { out.write(prior) };
                    return Err((SOLVE, why));
                }
                s.tracks.update(r, false);
            }
            s.tracks.update(r, true);
            s.lag = (s.lag + now.elapsed().as_secs_f64() - (r.time - t)).max(0.);
            unsafe { out.write(r.snapshot(s.lag, false)) };
            Ok(())
        })
    })
}
/// # Safety
/// count is a writable size_t. buf is a separate span of cap tile records.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_sim_track_tiles(
    h: u64,
    buf: *mut Tile,
    cap: usize,
    count: *mut usize,
) -> i32 {
    guard(h, || {
        check(count, 1)?;
        unsafe { count.write(0) };
        with(h, |s| {
            let n = s.tracks.count();
            unsafe { count.write(n) };
            if cap < n {
                return Err((SHORT, "tile buffer too small".into()));
            }
            check(buf, cap)?;
            for (i, t) in s.tracks.drain().enumerate() {
                unsafe {
                    buf.add(i).write(t);
                }
            }
            Ok(())
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ptr::{null, null_mut};
    #[test]
    fn bounds_and_unwind() {
        assert_eq!(size_of::<Snapshot>(), 18000);
        assert_eq!(size_of::<Tile>(), 1040);
        assert_eq!(edge_sim_destroy(0), 0);
        assert_eq!(edge_sim_reset(u64::MAX), HANDLE);
        let mut id = 7;
        unsafe {
            assert_eq!(edge_sim_create(0, null(), &mut id), BAD);
            assert_eq!(id, 0);
            assert_eq!(edge_sim_start(0, null()), BAD);
            assert_eq!(edge_sim_advance(0, 0., null(), null_mut()), BAD);
            assert_eq!(edge_sim_track_tiles(0, null_mut(), 0, null_mut()), BAD);
            assert_eq!(edge_sim_last_error(0, null_mut(), 2), -1);
        }
        assert_eq!(guard(19, || panic!("forced error")), PANIC);
        let mut b = [255; 5];
        unsafe {
            let n = edge_sim_last_error(19, null_mut(), 0);
            assert!(n > 4);
            assert_eq!(edge_sim_last_error(19, b.as_mut_ptr(), b.len()), n);
        }
        assert_eq!(&b, b"caug\0");
    }
}
