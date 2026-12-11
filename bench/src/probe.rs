//! Stage 0 of the ski-first build (decision 0018): the cost probe. Short
//! runs of the two-ski carriage at main's settings and at the soft-snow
//! candidates, so the phone's cost per game second can be read for each.
//! The same code runs natively (`examples/probe`) and in the browser
//! (`edge_probe_*` in the wasm crate); the caller times it.

use edge_core::math::det;
use edge_core::ski::{ColumnSettings, Discretization};
use edge_core::snow::{Columns, Snowpack};

use crate::corner::{Corner, CornerSpec};
use crate::sledge::{RETRY_DEPTH, mossner_ski};

/// The soft snows of the ski-first build: crush-front snows that sink
/// about 1, 2.5 and 5 cm under a standing skier (86 kg on two skis,
/// ≈ 3.2 kPa over the bases). Unsourced (0018 departure ledger, item 1):
/// σ_b and h are chosen for the sinkage, not measured.
pub fn soft_snow(k: u32) -> Snowpack {
    match k {
        0 => Snowpack::crush("Soft 1 cm (ski-first, unsourced)", 1.5e3, 2.0e5, edge_core::snow::KE_SURFACE),
        1 => Snowpack::crush("Soft 2.5 cm (ski-first, unsourced)", 1.0e3, 1.0e5, edge_core::snow::KE_SURFACE),
        _ => Snowpack::crush("Soft 5 cm (ski-first, unsourced)", 0.5e3, 0.5e5, edge_core::snow::KE_SURFACE),
    }
}

/// The probe's snows: 0 Stuben (the benches' own), 1 Federolf soft piste,
/// 2–4 the soft candidates of [`soft_snow`].
pub fn probe_snow(k: u32) -> Snowpack {
    match k {
        0 => Snowpack::mossner("Stuben (Mössner 2014 Table 1)", 0.670e9),
        1 => Snowpack::federolf_soft(),
        k => soft_snow(k - 2),
    }
}

/// Scenarios: 0 carve 35° at 15 m/s, 1 carve 50° at 20 m/s, 2 skid 30°
/// at 12 m/s, 3 a drop: launched 2 m/s into the snow at 10 m/s.
pub const SCENARIOS: [&str; 4] = ["carve 35° 15 m/s", "carve 50° 20 m/s", "skid 30° 12 m/s", "drop 2 m/s at 10 m/s"];

pub struct Probe {
    pub c: Corner,
    pub settle: u32,
    pub steps: u32,
    pub iters: u32,
    pub retries: u32,
    pub failed: bool,
    scenario: u32,
    speed: f64,
    edge: f64,
    load: f64,
}

impl Probe {
    /// Two GS skis 0.25 m apart under an 86 kg carriage, on `snow`
    /// ([`probe_snow`]), columns `cell` (m), step `h` (s).
    pub fn new(scenario: u32, snow: u32, cell: f64, h: f64) -> Self {
        Self::with_disc(scenario, snow, cell, h, Discretization::default(), ColumnSettings::default().ring_spacing)
    }

    /// [`Probe::new`] with the ski's discretization given.
    pub fn with_disc(scenario: u32, snow: u32, cell: f64, h: f64, disc: Discretization, ring: f64) -> Self {
        let (speed, edge): (f64, f64) = match scenario {
            0 => (15.0, 35.0),
            1 => (20.0, 50.0),
            2 => (12.0, 30.0),
            _ => (10.0, 5.0),
        };
        let load = 43.0;
        let spec = CornerSpec { ski: mossner_ski("gs"), pack: probe_snow(snow), load, edge_angle: -edge.to_radians(), pitch_kr: 0.0, h, disc, columns: ColumnSettings { ring_spacing: ring, ..ColumnSettings::default() } };
        let mut c = Corner::build_pair(&spec, 0.25);
        c.world.snow.columns = Columns::new(cell);
        let settle = (0.3 / h).round() as u32;
        Self { c, settle, steps: 0, iters: 0, retries: 0, failed: false, scenario, speed, edge: edge.to_radians(), load: 2.0 * load }
    }

    fn launch(&mut self) {
        let r0 = self.c.edge_radius();
        let (speed, edge, load) = (self.speed, self.edge, self.load);
        let dr = self.c.drive_mut();
        dr.c_lat = 0.0;
        dr.speed = speed;
        match self.scenario {
            2 => {
                dr.pitch_free = true;
                dr.path = true;
                dr.slip = Some(30f64.to_radians());
                (dr.yaw_k, dr.yaw_c) = (2.0e4, 300.0);
                self.c.launch_at(speed, 0.0, 30f64.to_radians());
            }
            3 => {
                self.c.launch(speed, 0.0);
                for b in self.c.world.bodies.iter_mut() {
                    b.v.z -= 2.0;
                    b.x.z += 0.05;
                    b.reset_history();
                }
            }
            _ => {
                dr.lateral = load * (speed * speed / r0 - 0.5 * 9.81 * det::tan(edge));
                self.c.launch(speed, speed / r0);
            }
        }
        self.c.world.t = 0.0;
    }

    /// Step `n` times (settling first); false once a step has failed.
    pub fn run(&mut self, n: u32) -> bool {
        for _ in 0..n {
            if self.failed {
                return false;
            }
            if self.steps == self.settle {
                self.launch();
            }
            match self.c.world.step_retry(RETRY_DEPTH) {
                Ok((st, retried)) => {
                    self.iters += st.iterations as u32;
                    self.retries += retried.saturating_sub(1) as u32;
                }
                Err(_) => self.failed = true,
            }
            self.steps += 1;
        }
        !self.failed
    }

    /// Columns in contact under both skis.
    pub fn columns(&self) -> usize {
        let second = self.c.second.as_ref().map_or(0, |(_, id)| self.c.world.system::<edge_core::ski::ColumnContact>(*id).last_columns);
        self.c.column_count() + second
    }

    /// The carriage's sinkage proxy: its height above the snow surface (m).
    pub fn bodies(&self) -> usize {
        self.c.world.bodies.len()
    }

    pub fn height(&self) -> f64 {
        self.c.world.bodies[self.c.carriage].x.z
    }
}
