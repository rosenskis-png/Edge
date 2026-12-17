// Game solver preset, from world-sim 69eab36 and core 4cf8f0e (2026-12-17).
// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
pub mod abi;
mod mount;
mod step;
mod stream;
pub mod tracks;
use edge_core::{
    math::{Vec3, det},
    obstacle::{ObstacleContact, ObstacleLaw},
    ski::ColumnContact,
    snow::{Columns, Snow, Snowpack, Terrain},
    world::{NewtonSettings, SystemId, World},
};
use mount::{Unit, build};
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Input {
    pub edge: f64,
    pub rotary: f64,
    pub stance: f64,
}
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Start {
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    pub speed: f64,
    pub stance: f64,
}
#[derive(Clone, Copy, Default)]
pub struct Config {
    pub play: bool,
    pub race: bool,
    pub delay: f64,
    pub pitch: f64,
}
pub struct Runtime {
    scene: Option<stream::Scene>,
    track_ids: Vec<u32>,
    pub w: World,
    units: [Unit; 2],
    obs: SystemId,
    config: Config,
    clock: step::Clock,
    pub time: f64,
    pub actual_limit: f64,
    pub log: Vec<(Input, f64)>,
    pub iterations: usize,
    pub extra_trials: usize,
    pub fallen: bool,
    pub retries: usize,
    pub deep_steps: usize,
    pub max_depth: u32,
    pub settle_deep: usize,
    #[cfg(test)]
    forced: Option<Vec<f64>>,
    pub ids: Vec<u64>,
}
impl Runtime {
    /// End-state parity check for the timing example and replay tests.
    /// Includes body kinematics, targets and contact reports, not private solver storage.
    pub fn state_digest(&self) -> u64 {
        let mut h = 14695981039346656037u64;
        let mut add = |x: f64| {
            h = (h ^ x.to_bits()).wrapping_mul(1099511628211);
        };
        add(self.time);
        add(self.w.h());
        for b in &self.w.bodies {
            for v in [b.x + self.w.origin, b.v, b.w] {
                for x in v.to_array() {
                    add(x)
                }
            }
            for x in [b.q.w, b.q.x, b.q.y, b.q.z] {
                add(x)
            }
        }
        for u in &self.units {
            add(u.target);
            for a in self.w.system::<ColumnContact>(u.contact).reports() {
                add(a.load);
                add(a.max_sinkage);
            }
        }
        h
    }
    /// For an untraced, full Newton benchmark only. This counter observes
    /// the first slider drag evaluation. No forces or solver inputs change.
    pub fn count_work(&mut self) {
        assert!(
            !self.w.newton.chord
                && self.w.newton_trace.is_none()
                && self.w.retry_log.is_none()
                && self.w.jump_report.is_none()
        );
        self.w
            .system_mut::<mount::AirDrag>(self.units[0].drag)
            .counts = Some(Default::default());
    }
    pub fn work(&self) -> Option<(u64, u64)> {
        use std::sync::atomic::Ordering::Relaxed;
        let c = self
            .w
            .system::<mount::AirDrag>(self.units[0].drag)
            .counts
            .as_ref()?;
        Some((c.iterations.load(Relaxed), c.trials.load(Relaxed)))
    }
    pub fn flat(pack: Snowpack, config: Config, start: Start) -> Result<Self, String> {
        let mut snow = Snow::new(Terrain::slope(Vec3::ZERO, 0., vec![]), pack);
        snow.columns = Columns::new(snow.pack.plan_cell(0.));
        Self::spawn(snow, vec![], config, start, 0.)
    }
    /// Extra test launch geometry from the free skid in
    /// bench/examples/perfsuite.rs cf01b4e (15 m/s, slip 90, edge 30).
    /// Uses the same Player mount, with no yaw constraint or external hold.
    pub fn across(pack: Snowpack, config: Config) -> Result<Self, String> {
        let mut snow = Snow::new(Terrain::flat(0.), pack);
        snow.columns = Columns::new(snow.pack.plan_cell(0.));
        let mut r = Self::spawn(snow, vec![], config, Start::default(), 30_f64.to_radians())?;
        r.launch(Vec3::new(0., -15., 0.));
        Ok(r)
    }
    pub fn spawn(
        snow: Snow,
        ids: Vec<u64>,
        config: Config,
        start: Start,
        initial: f64,
    ) -> Result<Self, String> {
        let mut w = World::new(1. / 750.);
        if config.play {
            w.newton = NewtonSettings::game();
        }
        w.recentre = Some(256.);
        w.snow = snow;
        let p = Vec3::new(start.x, start.y, w.snow.terrain.height(start.x, start.y));
        let mut obs = ObstacleContact::new("both skis", ObstacleLaw::default());
        let units = build(&mut w, start, p, initial, config.race, &mut obs);
        let obs = w.add_system(Box::new(obs));
        let n = w.snow.terrain.normal(p.x, p.y);
        let g = Vec3::new(0., 0., -9.81);
        w.gravity = n * g.dot(n);
        let mut sim = Self {
            scene: None,
            track_ids: vec![],
            w,
            units,
            obs,
            config,
            clock: Default::default(),
            time: 0.,
            actual_limit: 0.,
            log: vec![],
            iterations: 0,
            extra_trials: 0,
            fallen: false,
            retries: 0,
            deep_steps: 0,
            max_depth: 0,
            settle_deep: 0,
            #[cfg(test)]
            forced: None,
            ids,
        };
        for _ in 0..300 {
            sim.advance(
                Input {
                    stance: start.stance,
                    ..Default::default()
                },
                true,
            )?;
        }
        sim.w.gravity = g;
        let x = Vec3::new(det::cos(start.heading), det::sin(start.heading), 0.);
        let v = (x - n * x.dot(n)).normalized() * start.speed;
        sim.launch(v);
        Ok(sim)
    }
    fn launch(&mut self, v: Vec3) {
        for b in &mut self.w.bodies {
            b.v = v;
            b.w = Vec3::ZERO;
            b.reset_history();
        }
        for u in &mut self.units {
            self.w
                .system_mut::<ColumnContact>(u.contact)
                .reset_history();
            let b = u.leg(&self.w).b;
            let x = self.w.bodies[b].x;
            let normal = self.w.snow.terrain.normal(x.x, x.y);
            u.leg_mut(&mut self.w).lean = normal;
            u.prime(v);
        }
        self.time = 0.;
        self.iterations = 0;
        self.extra_trials = 0;
        self.retries = 0;
        self.settle_deep = self.deep_steps;
        self.deep_steps = 0;
        self.max_depth = 0;
    }
    fn leaves(&self) -> &[f64] {
        &self
            .w
            .system::<mount::AirDrag>(self.units[0].drag)
            .committed
    }
    fn solve(
        &mut self,
    ) -> Result<(edge_core::world::StepStats, usize), edge_core::world::SolveError> {
        #[cfg(test)]
        if let Some(hs) = self.forced.take() {
            return tests::scheduled_step(&mut self.w, &hs);
        }
        self.w.step_retry(8)
    }
    /// Magnitude of the velocity of the 80 kg skier including both plates.
    pub fn skier_speed(&self) -> f64 {
        let b = &self.w.bodies[self.units[0].leg(&self.w).b];
        let l = self.plate(0);
        let r = self.plate(1);
        (b.v * b.mass + l.v * l.mass + r.v * r.mass).norm() / (b.mass + l.mass + r.mass)
    }
    pub fn paired_stop(&self) -> bool {
        self.skier_speed() < 0.5
    }
    /// Maximum absolute error in metres across accepted leaves including settlement.
    pub fn max_spacing_error(&self) -> f64 {
        self.units[0].gap(&self.w)
    }
    pub fn position(&self) -> Vec3 {
        self.w.mass_centre() + self.w.origin
    }
    pub fn plate(&self, i: usize) -> &edge_core::body::Body {
        &self.w.bodies[self.units[i].leg(&self.w).a]
    }
    pub fn edge(&self, i: usize) -> f64 {
        self.units[i].measurements(&self.w).0
    }
    pub fn yaw(&self, i: usize) -> f64 {
        self.units[i].phi(&self.w)
    }
    pub fn step(&mut self, input: Input) -> Result<(), String> {
        self.advance(input, false)
    }
    fn advance(&mut self, input: Input, settle: bool) -> Result<(), String> {
        let h = self.choose(input, settle)?;
        self.stream()?;
        for u in &mut self.units {
            u.request(
                &mut self.w,
                input,
                settle,
                self.config.pitch,
                self.config.delay,
            );
        }
        // Brief 6b, 75f08f5. Trace only in explicit diagnostic runs.
        #[cfg(test)]
        let trace = !self.config.play && std::env::var_os("EDGE_RELEASE_TRACE").is_some();
        #[cfg(test)]
        if trace && self.w.newton_trace.is_none() {
            self.w.newton_trace = Some(vec![]);
            self.w.jump_report = Some(vec![]);
        }
        // The core only subdivides failed solves. A deeper fallback leaves
        // all already-converging steps and both tolerances unchanged.
        let all = self.narrow_tracks();
        self.w
            .system_mut::<mount::AirDrag>(self.units[0].drag)
            .committed
            .clear();
        let result = self.solve();
        self.restore_tracks(all);
        #[cfg(test)]
        if trace && result.is_err() {
            eprintln!("jumps {:?}", self.w.jump_report);
        }
        #[cfg(test)]
        if trace
            && (result.is_err()
                || (settle && (self.time - 0.034).abs() < 1e-10)
                || (!settle && ((self.time - 0.002).abs() < 1e-10 || self.log.len() == 100)))
        {
            let rows = self.w.newton_trace.as_ref().unwrap();
            eprintln!(
                "TRACE settle={settle} t={} target={} ok={} rows={}",
                self.time,
                self.units[0].target,
                result.is_ok(),
                rows.len()
            );
            for row in &rows[rows.len().saturating_sub(10)..] {
                eprintln!(
                    "ITER {:.10e} {:.10e} {:.10e} {:.10e} {:.10e} {:.10e}",
                    row[0], row[1], row[2], row[3], row[4], row[5]
                );
            }
        }
        let (stats, count) = result.map_err(|e| format!("at {} ({settle}) {e:?}", self.time))?;
        let leaves = self.leaves();
        debug_assert_eq!(count, leaves.len());
        let shortest = leaves.iter().copied().fold(h, f64::min);
        let depth = (h / shortest) as u32;
        self.max_depth = self.max_depth.max(depth.ilog2());
        self.deep_steps += usize::from(depth > 32);
        self.time += h;
        self.iterations += stats.iterations;
        self.extra_trials += stats.line_evals;
        self.retries += count - 1;
        for u in &mut self.units {
            u.update(&self.w, h);
        }
        if !settle {
            self.log.push((input, h));
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests;
