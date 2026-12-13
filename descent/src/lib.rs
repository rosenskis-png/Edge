pub mod single;
use single::{Config, Single, Yaw};
pub const SIZE: usize = 37+4*15;
pub struct Run {
    sim: Single,
    pub frame: [f64; SIZE],
}
impl Run {
    pub fn start() -> Result<Self,String> {
        let sim = Single::new(Config {
            slope: 10_f64.to_radians(), speed: 8., yaw: Yaw::Player, spring: 45.,
            ..Config::default()
        })?;
        Ok(Self {sim, frame: [0.; SIZE]})
    }
    pub fn tick(&mut self, steps: usize, edge: f64, rotary: f64, stance: f64) -> Result<(),String> {
        self.sim.cfg.stance = stance.clamp(-1.,1.);
        for _ in 0..steps {
            let row = self.sim.step(edge.clamp(-1.,1.)*0.89, rotary.clamp(-1.,1.))?[0];
            if !row.iter().all(|x|x.is_finite()) {return Err("Non-finite pose".into())}
            self.frame[..37].copy_from_slice(&row);
            if row[27] != 0. {break}
        }
        self.sim.shape(&mut self.frame[37..]);
        Ok(())
    }
}

#[cfg(target_arch="wasm32")]
mod browser {
    use super::*;
    use std::cell::RefCell;
    thread_local! { static RUN: RefCell<Option<Run>> = const {RefCell::new(None)}; }
    #[unsafe(no_mangle)]
    pub extern "C" fn advance(n: usize, e: f64, y: f64, s: f64) -> *const f64 {
        RUN.with_borrow_mut(|slot| {
            if n==0 { *slot = Run::start().ok(); }
            let Some(run) = slot else {return std::ptr::null()};
            if run.tick(n.clamp(1,24),e,y,s).is_err() {return std::ptr::null()}
            run.frame.as_ptr()
        })
    }
}
