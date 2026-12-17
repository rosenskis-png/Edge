pub mod single;
#[cfg(not(target_arch="wasm32"))]
mod bridge;
#[cfg(not(target_arch="wasm32"))]
mod course;
use single::{Config, Single, Yaw};
pub const SIZE: usize = 37+4*15;
pub struct Run {
    sim: Single,
    pub assist: bool,
    pub frame: [f64; SIZE],
}
impl Run {
    pub fn start() -> Result<Self,String> {
        let sim = Single::new(Config {
            race_ski:true, slope: 26_f64.to_radians(), speed: 8., yaw: Yaw::Player, spring: 45.,
            ..Config::default()
        })?;
        Ok(Self {sim, assist:true, frame: [0.; SIZE]})
    }
    /// Willow's mean fall line. The Unreal course transform maps this fixed plane
    /// into the glade. Use the shorter carver and a rolling, traversing start.
    pub fn willow() -> Result<Self, String> {
        let sim = Single::new(Config {
            race_ski: false,
            slope: 0.137_f64.atan(),
            speed: 5.65,
            traverse: (-32_f64).to_radians(),
            yaw: Yaw::Player,
            spring: 45.,
            ..Config::default()
        })?;
        Ok(Self {sim, assist: true, frame: [0.; SIZE]})
    }
    pub fn tick(&mut self, steps: usize, edge: f64, rotary: f64, stance: f64) -> Result<(),String> {
        self.sim.cfg.stance = stance.clamp(-1.,1.);
        for _ in 0..steps {
            let manual = edge.clamp(-1.,1.);
            let extra = if self.assist {
                slip_edge(self.frame[10],self.frame[8],manual*62.)/62.
            } else {0.};
            let row = self.sim.step(manual+extra, rotary.clamp(-1.,1.))?[0];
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
    pub extern "C" fn advance(n: usize, e: f64, y: f64, s: f64, assist: i32) -> *const f64 {
        RUN.with_borrow_mut(|slot| {
            if n==0 { *slot = Run::start().ok(); }
            let Some(run) = slot else {return std::ptr::null()};
            run.assist = assist != 0;
            if run.tick(n.clamp(1,24),e,y,s).is_err() {return std::ptr::null()}
            run.frame.as_ptr()
        })
    }
}

// Small uphill edge from measured slip. Sin keeps the leading edge clear
// in either direction and naturally fades if the ski is running backwards.
fn slip_edge(beta_deg:f64, speed:f64, manual_deg:f64)->f64 {
    let lateral=edge_core::math::det::sin(beta_deg.to_radians());
    let amount=((lateral.abs()-0.087)/0.78).clamp(0.,1.);
    let fade=(1.-manual_deg.abs()/12.).max(0.);
    5.*lateral.signum()*amount*fade*((speed-1.)/2.).clamp(0.,1.)
}

#[test]
fn sideslip_assist_is_signed_bounded_and_yields_to_manual_edge(){
    assert_eq!(slip_edge(4.,10.,0.),0.);
    assert_eq!(slip_edge(-75.,10.,0.),-5.);
    assert_eq!(slip_edge(90.,10.,0.),5.);
    assert_eq!(slip_edge(80.,10.,-12.),0.);
    assert_eq!(slip_edge(90.,0.,0.),0.);
    assert!(slip_edge(45.,10.,-5.)<5.);
}
