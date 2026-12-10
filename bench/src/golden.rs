//! Golden digests: short runs at fast settings, hashed bit for bit.
//!
//! The quick validation tier (`bench/golden.sh`). A change meant to leave
//! the physics alone (a speed-up, a refactor, threading) must leave every
//! digest unchanged, and then needs no slower check. A change to the
//! physics changes them by design: it goes to the reference tier
//! (`bench/reference.sh`: fine cells, short steps, the reference sweep,
//! the gates) and the digests are re-recorded (`bench/golden.sh bless`).

use crate::corner::{Corner, CornerSpec};
use crate::rig::{Rig, RigSpec};
use crate::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::math::{Vec3, det};
use edge_core::ski::{ColumnSettings, ContactView, Discretization};
use edge_core::snow::{Columns, Snowpack};
use edge_core::world::{StepStats, World};

/// FNV-1a over the bit patterns of f64 values.
pub struct Digest(pub u64);

impl Default for Digest {
    fn default() -> Self {
        Self::new()
    }
}

impl Digest {
    pub fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    pub fn f(&mut self, x: f64) {
        for b in x.to_bits().to_le_bytes() {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }
    fn step(&mut self, st: &StepStats, retried: usize) {
        self.f(st.iterations as f64);
        self.f(retried as f64);
        self.f(st.last_correction);
        self.f(st.residual);
    }
    /// Every body's state and every contact report.
    fn world(&mut self, w: &World, c: &dyn ContactView) {
        for b in &w.bodies {
            for v in [b.x, b.v, b.w] {
                self.f(v.x);
                self.f(v.y);
                self.f(v.z);
            }
            self.f(b.q.w);
            self.f(b.q.x);
            self.f(b.q.y);
            self.f(b.q.z);
        }
        for r in c.reports() {
            self.f(r.load);
            self.f(r.force.x);
            self.f(r.force.y);
            self.f(r.force.z);
            self.f(r.max_sinkage);
        }
    }
    /// Every 7th column over ±`reach` m around `p`.
    fn columns(&mut self, cols: &Columns, p: Vec3, reach: f64) {
        let cell = cols.cell();
        let (i0, j0) = ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64);
        let n = (reach / cell) as i64;
        for j in (j0 - n..=j0 + n).step_by(7) {
            for i in (i0 - n..=i0 + n).step_by(7) {
                self.f(cols.get(i, j));
            }
        }
    }
}

/// The Milestone 1 rig sliding down a 12° slope on hard snow, edged 30°
/// with the ski 60° off the fall line: Newton, the rod, the binding
/// joints, contact with the step sweep and friction, and the snow memory
/// all take part. `steps` steps of 1 ms (each retried in half steps if
/// Newton fails), digesting the step statistics, every body's final
/// state, the contact reports and the columns' depths over the track.
/// Returns the digest and a one-line summary. This is the native/WASM identity scenario
/// (`wasm/identity.sh`).
pub fn identity_run(steps: u32) -> (u64, String) {
    let mut spec = RigSpec::new("GS race", Snowpack::federolf_hard());
    spec.slope = 12f64.to_radians();
    spec.edge_angle = 30f64.to_radians();
    spec.heading = 60f64.to_radians();
    spec.h = 1e-3;
    let mut rig = Rig::build(&spec);
    let mut d = Digest::new();
    let (mut iters, mut solves, mut failed) = (0, 0, false);
    for _ in 0..steps {
        match rig.world.step_retry(5) {
            Ok((st, retried)) => {
                iters += st.iterations;
                solves += retried;
                d.step(&st, retried);
            }
            Err(_) => {
                failed = true;
                d.f(-1.0);
                break;
            }
        }
    }
    d.world(&rig.world, rig.view());
    let c = rig.carriage;
    let p = rig.world.bodies[c].x;
    d.columns(&rig.world.snow.columns, p, 1.0);
    let load: f64 = rig.view().reports().iter().map(|r| r.load).sum();
    let summary = format!(
        "{steps} steps{}, {iters} Newton iterations, {solves} solves accepted, load {load:.0} N, carriage v ({:+.3}, {:+.3}, {:+.3}) m/s",
        if failed { " (failed)" } else { "" },
        rig.world.bodies[c].v.x,
        rig.world.bodies[c].v.y,
        rig.world.bodies[c].v.z,
    );
    (d.0, summary)
}

/// A cornering-bench run (`cornering gs`, decision 0008) on the column
/// contact: GS ski, Stuben hard snow (H 0.67 N/mm³), 43 kg, edge 35°,
/// 0.5 mm cells, h = 2 ms; settled for 0.3 s, then launched at `speed`
/// for `t` s. `slip`: None carves (DEMAND 0.5: the push that makes the
/// lateral demand 0.5·tan θ); Some(β°) holds the speed along the path and
/// the heading at β from it, pitch free (the steady skid, 0010).
pub fn corner_run(speed: f64, t: f64, slip: Option<f64>) -> (u64, String) {
    let edge = 35f64.to_radians();
    let load = 43.0;
    let spec = CornerSpec {
        ski: mossner_ski("gs"),
        pack: Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        load,
        edge_angle: -edge,
        pitch_kr: 0.0,
        h: 2e-3,
        disc: Discretization::default(),
        columns: ColumnSettings::default(),
    };
    let mut c = Corner::build(&spec);
    c.world.snow.columns = Columns::new(0.5e-3);
    let mut d = Digest::new();
    let (mut iters, mut failed) = (0, false);
    let mut step = |c: &mut Corner, d: &mut Digest| match c.world.step_retry(RETRY_DEPTH) {
        Ok((st, retried)) => {
            iters += st.iterations;
            d.step(&st, retried);
            true
        }
        Err(_) => {
            d.f(-1.0);
            false
        }
    };
    for _ in 0..150 {
        if !step(&mut c, &mut d) {
            failed = true;
            break;
        }
    }
    let r0 = c.edge_radius();
    {
        let dr = c.drive_mut();
        dr.c_lat = 0.0;
        dr.speed = speed;
        match slip {
            None => dr.lateral = load * (speed * speed / r0 - 0.5 * 9.81 * det::tan(edge)),
            Some(b) => {
                dr.pitch_free = true;
                dr.path = true;
                dr.slip = Some(b.to_radians());
                (dr.yaw_k, dr.yaw_c) = (2.0e4, 300.0);
            }
        }
    }
    match slip {
        Some(b) => c.launch_at(speed, 0.0, b.to_radians()),
        None => c.launch(speed, speed / r0),
    }
    c.world.t = 0.0;
    if !failed {
        for _ in 0..(t / 2e-3).round() as usize {
            if !step(&mut c, &mut d) {
                failed = true;
                break;
            }
        }
    }
    d.world(&c.world, c.contact());
    let p = c.world.bodies[c.carriage].x;
    d.columns(&c.world.snow.columns, p, 1.0);
    let v = c.world.bodies[c.carriage].v;
    let load_n: f64 = c.contact().reports().iter().map(|r| r.load).sum();
    let summary = format!(
        "{}{iters} Newton iterations, load {load_n:.0} N, carriage v ({:+.3}, {:+.3}, {:+.3}) m/s, edge line radius {:.2} m",
        if failed { "failed, " } else { "" },
        v.x,
        v.y,
        v.z,
        c.edge_radius()
    );
    (d.0, summary)
}

/// A skier on legs (0017): the cornering bench's snow and ski, two skis
/// 0.25 m apart, flat, on a 15° slope; settled 0.2 s absorbing, then
/// launched at 8 m/s straight down and tucking for `t` s.
pub fn skier_run(t: f64) -> (u64, String) {
    use crate::corner::SkierSpec;
    use edge_core::skier::{LegMode, Legs};
    let spec = CornerSpec {
        ski: mossner_ski("gs"),
        pack: Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        load: 43.0,
        edge_angle: 0.0,
        pitch_kr: 0.0,
        h: 2e-3,
        disc: Discretization::default(),
        columns: ColumnSettings::default(),
    };
    let mut c = Corner::build_skier(&spec, 0.25, &SkierSpec::default());
    c.world.snow.columns = Columns::new(0.5e-3);
    let a = 15f64.to_radians();
    c.world.gravity = Vec3::new(9.81 * det::sin(a), 0.0, -9.81 * det::cos(a));
    let legs = c.legs.expect("legs");
    let set = |c: &mut Corner, mode: LegMode| {
        let w = c.world.bodies[c.carriage].mass * 9.81 * det::cos(a) / 2.0;
        for leg in &mut c.world.system_mut::<Legs>(legs).legs {
            leg.set_mode(mode, w);
        }
    };
    set(&mut c, LegMode::Absorb);
    let mut d = Digest::new();
    let (mut iters, mut failed) = (0, false);
    let mut run = |c: &mut Corner, d: &mut Digest, n: usize| {
        for _ in 0..n {
            match c.world.step_retry(RETRY_DEPTH) {
                Ok((st, retried)) => {
                    iters += st.iterations;
                    d.step(&st, retried);
                }
                Err(_) => {
                    d.f(-1.0);
                    return false;
                }
            }
        }
        true
    };
    if !run(&mut c, &mut d, 100) {
        failed = true;
    }
    {
        let dr = c.drive_mut();
        (dr.c_lat, dr.c_v, dr.pitch_free) = (0.0, 0.0, true);
    }
    c.launch(8.0, 0.0);
    c.world.t = 0.0;
    set(&mut c, LegMode::Tuck);
    if !failed && !run(&mut c, &mut d, (t / 2e-3).round() as usize) {
        failed = true;
    }
    d.world(&c.world, c.contact());
    let (b, f) = (&c.world.bodies[c.carriage], &c.world.bodies[c.boots[0]]);
    let summary = format!(
        "{}{iters} Newton iterations, body v ({:+.3}, {:+.3}, {:+.3}) m/s, body {:.3} m above the boot",
        if failed { "failed, " } else { "" },
        b.v.x,
        b.v.y,
        b.v.z,
        b.rot().col(2).dot(b.x - f.x)
    );
    (d.0, summary)
}

/// The quick tier's scenarios: (name, digest, summary).
pub fn all() -> Vec<(&'static str, u64, String)> {
    let mut out = Vec::new();
    let mut add = |name, (d, s): (u64, String)| out.push((name, d, s));
    add("rig-columns-300", identity_run(300));
    add("carve-8ms-35deg-0.2s", corner_run(8.0, 0.2, None));
    add("skid-45ms-slip-30-0.1s", corner_run(45.0, 0.1, Some(-30.0)));
    add("skier-tuck-8ms-0.2s", skier_run(0.2));
    out
}
