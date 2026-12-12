//! One representative ski on a uniform plane. Coordinates follow the slope,
//! +x downhill, +y left. Only the direction of gravity changes with grade.
use edge_bench::corner::{Corner, CornerSpec};
use edge_bench::rig::BINDING_KR;
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::body::{BodyId, BodyState, Wrench};
use edge_core::forward_terms;
use edge_core::math::{Real, Vec3, det};
use edge_core::ski::{ColumnSettings, Discretization};
use edge_core::snow::Columns;
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::SystemId;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode { Free, Direct, Pads }

const MASS: f64 = 40.0;
const ARM: f64 = 0.15;
const LIMIT: f64 = 120.0;
const K: f64 = 1200.0;
const C: f64 = 24.0;

struct Control {
    body: BodyId,
    mode: Mode,
    target: f64,
    weight: f64,
    yaw: f64,
}

fn clamp<T: Real>(v: T, cap: f64) -> T {
    v.max_r(T::cst(-cap)).min_r(T::cst(cap))
}

// Positive edge means left edge down. Positive mechanical roll raises it.
fn edge<T: Real>(s: &BodyState<T>) -> T {
    (-s.r.col(1).z).atan2(s.r.col(2).z)
}

impl Control {
    fn roll<T: Real>(&self, s: &BodyState<T>) -> T {
        let rate = s.w.dot(s.r.col(0));
        match self.mode {
            Mode::Free => T::zero(),
            Mode::Direct => clamp((edge(s) - self.target) * K - rate * C, LIMIT),
            Mode::Pads => {
                // Two virtual pads on the binding's transverse beam. Their
                // relative travel compresses one while relaxing the other.
                // Only the load difference acts here. Gravity already supplies
                // the common load, so adding it again would double the weight.
                let y = s.r.col(1);
                let dz = (y.z + det::sin(self.target)) * ARM;
                let vz = s.w.cross(y).z * ARM;
                let transfer = clamp((dz * K + vz * C) / (2.0 * ARM * ARM), self.weight * 0.5);
                -transfer * (2.0 * ARM) * s.r.col(2).z
            }
        }
    }

    fn term<T: Real>(&self, _: usize, _: &EvalCtx, states: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let s = &states[0];
        let t = s.r.col(0) * self.roll(s) + Vec3::new(T::zero(), T::zero(), T::cst(self.yaw));
        out[0] = Wrench { f: Vec3::zero(), t };
    }
}

impl ForceSystem for Control {
    fn name(&self) -> &str { "single ski control" }
    fn term_count(&self) -> usize { 1 }
    fn term_bodies(&self, _: usize) -> TermBodies { TermBodies::one(self.body) }
    forward_terms!();
}

pub struct Single {
    pub rig: Corner,
    control: SystemId,
    /// Optional external yaw drag with triggers released (N m s/rad).
    pub yaw_drag: f64,
}

impl Single {
    pub fn new(mode: Mode, slope: f64, speed: f64) -> Self {
        Self::with_edge(mode, slope, speed, 0.0)
    }

    /// All angles in radians. Start on an edge to test recovery at neutral.
    pub fn with_edge(mode: Mode, slope: f64, speed: f64, initial: f64) -> Self {
        let mut rig = Corner::build(&CornerSpec {
            ski: mossner_ski("ca"), pack: crate::session::snow(0), load: MASS,
            edge_angle: -initial, pitch_kr: BINDING_KR, h: 0.002,
            disc: Discretization { element_length: 0.3, max_turn: 0.08, station_spacing: 0.04 },
            columns: ColumnSettings { ring_spacing: 0.04, ..Default::default() },
        });
        rig.world.snow.columns = Columns::new(0.01);
        rig.world.gravity = Vec3::new(9.81 * det::sin(slope), 0.0, -9.81 * det::cos(slope));
        rig.world.newton.tol_velocity = 1e-3;
        rig.world.newton.tol_residual = 1e-3;
        // Disable every assistance from the flat cornering bench.
        let d = rig.drive_mut();
        d.k_r = 0.0;
        d.c_r = 0.0;
        d.c_v = 0.0;
        d.c_lat = 0.0;
        let control = rig.world.add_system(Box::new(Control {
            body: rig.carriage, mode, target: 0.0, weight: -MASS * rig.world.gravity.z, yaw: 0.0,
        }));
        rig.launch(speed, 0.0);
        Self { rig, control, yaw_drag: 0.0 }
    }

    pub fn slip(&self) -> f64 {
        let b = &self.rig.world.bodies[self.rig.carriage];
        let x = b.rot().col(0);
        det::atan2(b.v.x * x.y - b.v.y * x.x, b.v.x * x.x + b.v.y * x.y)
    }

    /// Stick and L2 minus R2 in [-1,1]. Released triggers default to free yaw.
    pub fn step(&mut self, stick: f64, trigger: f64) -> Result<(), String> {
        let w = &self.rig.world;
        let b = &w.bodies[self.rig.carriage];
        let wanted = stick.clamp(-1.0, 1.0) * 45_f64.to_radians();
        let rate = 3.0 * w.h();
        let yaw = if trigger.abs() < 0.01 || b.v.x * b.v.x + b.v.y * b.v.y < 1.0 {
            (-self.yaw_drag * b.w.z).clamp(-30.0, 30.0)
        } else {
            let err = trigger.clamp(-1.0, 1.0) * std::f64::consts::FRAC_PI_2 - self.slip();
            (60.0 * det::atan2(det::sin(err), det::cos(err)) - 10.0 * b.w.z).clamp(-30.0, 30.0)
        };
        let c = self.rig.world.system_mut::<Control>(self.control);
        c.target += (wanted - c.target).clamp(-rate, rate);
        c.yaw = yaw;
        self.rig.world.step_retry(RETRY_DEPTH).map(|_| ()).map_err(|e| format!("{e:?}"))
    }

    /// Target, measured binding edge (radians), roll and yaw effort (N m).
    pub fn read(&self) -> [f64; 4] {
        let w = &self.rig.world;
        let c = w.system::<Control>(self.control);
        let b = &w.bodies[self.rig.carriage].state();
        [c.target, edge(b), c.roll(b), c.yaw]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neutral_recovers_both_edges_without_steering() {
        for mode in [Mode::Direct, Mode::Pads] {
            for sign in [-1.0, 1.0] {
                let mut sim = Single::with_edge(mode, 6_f64.to_radians(), 8.0, sign * 15_f64.to_radians());
                assert!(sim.rig.second.is_none() && sim.rig.legs.is_none());
                let limit = if mode == Mode::Pads { MASS * 9.81 * ARM } else { LIMIT };
                assert!(sim.read()[2] * sign > 0.0);
                for _ in 0..100 {
                    sim.step(0.0, 0.0).unwrap();
                    let [_, _, roll, yaw] = sim.read();
                    assert!(roll.abs() <= limit && yaw == 0.0);
                }
                assert!(sim.read()[1].abs() < 1_f64.to_radians());
            }
        }
    }

    #[test]
    fn free_has_no_hidden_hold() {
        let mut sim = Single::new(Mode::Free, 0.0, 8.0);
        for _ in 0..10 {
            sim.step(1.0, 0.0).unwrap();
            let [target, _, roll, yaw] = sim.read();
            assert!(target > 0.0 && roll == 0.0 && yaw == 0.0);
        }
    }
}
