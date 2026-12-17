// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
use crate::{Input, Runtime};
const RATES: [f64; 8] = [500., 750., 1000., 1500., 2000., 3000., 4000., 6000.]; // interim, unsourced (physics, 2026-12-17)
const FALL_ANGLE: f64 = 25f64.to_radians(); // interim, unsourced (physics, 2026-12-17)
#[derive(Default)]
pub(crate) struct Clock {
    legal: [f64; RATES.len()],
    started: bool,
}
impl Runtime {
    pub(crate) fn choose(&mut self, input: Input, settle: bool) -> Result<f64, String> {
        if self.fallen {
            return Err("FALLEN: reset required".into());
        }
        let w = &self.w;
        let mut choices = [true; RATES.len()];
        let mut actual = f64::INFINITY;
        for u in &self.units {
            let m = w.system::<crate::mount::Mount>(u.mount);
            let plate = &w.bodies[m.a];
            let n = w.snow.terrain.normal(plate.x.x, plate.x.y);
            if plate.rot().col(0).dot(n).abs() >= edge_core::math::det::cos(FALL_ANGLE) {
                self.fallen = true;
                return Err(format!("FALLEN: near-vertical ski at {}", self.time));
            }
            let centre = plate.x - plate.rot().col(2) * 0.1;
            let class = w.snow.class_at(centre.x, centre.y);
            let pack = w.snow.pack_of(class);
            let theta = u.measurements(w).0.abs();
            actual = actual.min(pack.step_limit(u.radius, theta));
            for (i, &freq) in RATES.iter().enumerate() {
                let h = 1. / freq;
                let target = if settle {
                    u.target
                } else {
                    u.target
                        + (input.edge.clamp(-1., 1.) * 62_f64.to_radians() - u.target)
                            .clamp(-3. * h, 3. * h)
                };
                let limit = pack.step_limit(u.radius, theta.max(target.abs()) + 5_f64.to_radians());
                choices[i] &= h <= limit && h <= actual;
            }
        }
        self.actual_limit = actual;
        if !choices.iter().any(|&b| b) {
            self.fallen = true;
            return Err(format!(
                "FALLEN: no legal step at {} s, edges {:.6}/{:.6} deg",
                self.time,
                self.edge(0).to_degrees(),
                self.edge(1).to_degrees()
            ));
        }
        let mut selected = None;
        for (i, &ok) in choices.iter().enumerate() {
            if !ok {
                self.clock.legal[i] = 0.;
                continue;
            }
            let h = 1. / RATES[i];
            if !self.clock.started || h <= w.h() || self.clock.legal[i] >= 0.05 {
                selected.get_or_insert(h);
            }
        }
        let h = selected
            .ok_or_else(|| format!("no legal step at t={} s (actual limit {actual}, edge deg [{:.5},{:.5}], slider yaw deg [{:.5},{:.5}])", self.time,self.edge(0).to_degrees(), self.edge(1).to_degrees(), self.yaw(0).to_degrees(), self.yaw(1).to_degrees()))?;
        #[cfg(test)]
        let h = if let Some(leaves) = &self.forced {
            let total = leaves.iter().sum::<f64>();
            let i = RATES
                .iter()
                .position(|f| (total - 1. / f).abs() < 1e-14)
                .expect("invalid step schedule");
            if !choices[i] {
                return Err(format!(
                    "recorded h={} illegal at t={}",
                    1. / RATES[i],
                    self.time
                ));
            }
            1. / RATES[i]
        } else {
            h
        };
        for (i, &ok) in choices.iter().enumerate() {
            if ok {
                self.clock.legal[i] += h;
            }
        }
        self.clock.started = true;
        if h != w.h() {
            self.w.set_h(h);
        }
        Ok(h)
    }
}
