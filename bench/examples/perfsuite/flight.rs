//! Passive forecast. Contact, substeps and acceptance stay with the solver.
//! The forecast has no access to future frames or prescribed jump times.
use super::*;
use std::io::BufWriter;
use std::fs::File;

pub struct Flight {
    log: BufWriter<File>,
    air: Vec<usize>,
}

fn crossing(gap: impl Fn(f64) -> f64) -> Option<f64> {
    // An unloading edge may still be inside the undeformed surface.
    // Only bracket a downward crossing after positive clearance.
    let mut a = 0.;
    let mut above = gap(a) > 0.;
    for j in 1..=154 {
        let mut b = if j <= 4 { j as f64 * 0.002 } else { (j-3) as f64 * 0.008 };
        let d = gap(b);
        if above && d <= 0. {
            for _ in 0..8 {
                let m = (a+b)*0.5;
                if gap(m) > 0. { a = m; } else { b = m; }
            }
            return Some(b);
        }
        above = d > 0.;
        a = b;
    }
    None
}

impl Flight {
    pub fn new(path: &str, n: usize) -> Self {
        let mut log = BufWriter::new(File::create(format!("{path}.air")).unwrap());
        writeln!(log,"step,ski,load_fraction,air_steps,com_s,linear_s,blend_s,compute_ns").unwrap();
        Self {log, air: vec![0;n]}
    }

    pub fn observe(&mut self, c: &Corner, step: usize, weight: f64) {
        let w = &c.world;
        for (index,(ski,id)) in skis(c).into_iter().enumerate() {
            let cc = w.system::<ColumnContact>(id);
            let load = cc.reports().iter().map(|r|r.load).sum::<f64>() * self.air.len() as f64 / weight;
            if load >= 0.01 {
                self.air[index] = 0;
                writeln!(self.log,"{step},{index},{load},0,,,,0").unwrap();
                continue;
            }
            self.air[index] += 1;
            let start = Instant::now();
            let states = w.states();
            let mut mass = 0.;
            let mut momentum = Vec3::ZERO;
            for body in w.bodies.iter().filter(|b| b.is_dynamic()) {
                mass += body.mass;
                momentum += body.v * body.mass;
            }
            let com = momentum * (1. / mass);
            let mut points = Vec::with_capacity(75);
            let stations = cc.stations();
            for j in 0..=24 {
                let k = j*(stations.len()-1)/24;
                let s = &stations[k];
                let (a,b) = (&states[ski.bodies[s.node]],&states[ski.bodies[s.node+1]]);
                let (p,r) = s.pose(a,b);
                // Base midpoint and the two low corners. The force calculation
                // always retains the complete mesh, including bevels.
                for side in [-1.,0.,1.] {
                    let q = p + r.col(1)*(s.half_width*side);
                    let va = a.v + a.w.cross(q-a.x);
                    let vb = b.v + b.w.cross(q-b.x);
                    let local = va*(1.-s.w) + vb*s.w;
                    points.push((q,local-com));
                }
            }
            let estimates = [0,1,2].map(|mode| crossing(|t| {
                let shift = com*t + w.gravity*(0.5*t*t);
                // Limit the duration of the current relative motion. The
                // ski can flex and the rider can retract or extend a leg.
                let dt = match mode { 0 => 0., 1 => t, _ => t/(1.+t/0.03) };
                points.iter().map(|&(p,dv)| {
                    let q = p + shift + dv*dt;
                    q.z - w.snow.terrain.height(q.x,q.y)
                }).fold(f64::INFINITY,f64::min)
            }));
            let ns = start.elapsed().as_nanos();
            let [a,b,d] = estimates.map(|v|v.map(|t|t.to_string()).unwrap_or_default());
            writeln!(self.log,"{step},{index},{load},{},{a},{b},{d},{ns}",self.air[index]).unwrap();
        }
    }
    pub fn finish(&mut self) { self.log.flush().unwrap(); }
}

#[test]
fn forecast_requires_clearance_and_descent() {
    assert!(crossing(|_|-0.1).is_none());
    assert!(crossing(|t| 1.0+t).is_none());
    assert!((crossing(|t| 0.001-t).unwrap()-0.001).abs() < 1e-5);
    assert!((crossing(|t| t*(0.373-t)).unwrap()-0.373).abs() < 4e-5);
}
