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
    world::{SystemId, World},
};
use mount::{Mount, Unit, build};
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
    pub retries: usize,
    pub ids: Vec<u64>,
}
impl Runtime {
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
            w.newton.tol_velocity = 1e-3;
            w.newton.tol_residual = 1e-3;
        }
        w.recentre = Some(256.);
        w.snow = snow;
        let p = Vec3::new(start.x, start.y, w.snow.terrain.height(start.x, start.y));
        let mut obs = ObstacleContact::new("both skis", ObstacleLaw::default());
        let units =
            [0.11, -0.11].map(|side| build(&mut w, start, p, side, initial, config.race, &mut obs));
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
            retries: 0,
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
            u.prime(v);
        }
        self.time = 0.;
        self.iterations = 0;
        self.retries = 0;
    }
    pub fn position(&self) -> Vec3 {
        self.w.mass_centre() + self.w.origin
    }
    pub fn plate(&self, i: usize) -> &edge_core::body::Body {
        &self.w.bodies[self.w.system::<Mount>(self.units[i].mount).a]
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
        self.stream()?;
        let h = self.choose(input, settle)?;
        for (k, u) in self.units.iter_mut().enumerate() {
            u.request(
                &mut self.w,
                k,
                input,
                settle,
                self.config.pitch,
                self.config.delay,
            );
        }
        let (stats, count) = self
            .w
            .step_retry(5)
            .map_err(|e| format!("at {} ({settle}) {e:?}", self.time))?;
        self.time += h;
        self.iterations += stats.iterations;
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
