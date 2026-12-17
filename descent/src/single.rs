//! One or two representative skis. External roll and pitch, internal yaw.
//! See the First Descent README for dimensions, conventions and limitations.
use edge_bench::rig::{BINDING_BETA, BINDING_K, BINDING_KR, BOOT_SOLE, HEEL_K_LONG};
use edge_bench::sledge::{RETRY_DEPTH, mossner_ski};
use edge_core::body::{Body, BodyId, BodyState, Wrench};
use edge_core::forward_terms;
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Real, Vec3, det};
use edge_core::ski::{ColumnContact, ColumnSettings, Discretization, Placement, SkiModel, SkiProfile};
use edge_core::snow::{Columns, Snow, Terrain};
use edge_core::system::{EvalCtx, ForceSystem, TermBodies};
use edge_core::world::{SystemId, World};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    Free,
    Direct,
    Pads,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Yaw {
    Free,
    Servo,
    Effort,
    Player,
}

#[derive(Clone, Copy)]
pub struct Config {
    pub race_ski: bool,
    pub mode: Mode,
    pub yaw: Yaw,
    pub rigid: bool,
    pub pair: bool,
    pub fine: bool,
    pub tol: f64,
    pub speed: f64,
    pub slope: f64,
    pub traverse: f64,
    pub stance: f64,
    pub pitch: f64,
    pub initial: f64,
    pub settle: bool,
    pub spring: f64,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            race_ski: false,
            mode: Mode::Direct,
            yaw: Yaw::Servo,
            rigid: false,
            pair: false,
            fine: false,
            tol: 1e-3,
            speed: 8.,
            slope: 6_f64.to_radians(),
            traverse: 0.,
            stance: 0.,
            pitch: 0.,
            initial: 0.,
            settle: true,
            spring: 120.,
        }
    }
}
pub const H: f64 = 1. / 750.;
const MASS: f64 = 40.;
const PLATE: f64 = 4.;
const ARM: f64 = 0.15;
fn clamp<T: Real>(x: T, limit: f64) -> T {
    x.max_r(T::cst(-limit)).min_r(T::cst(limit))
}
fn edge<T: Real>(s: &BodyState<T>, n: Vec3<T>) -> T {
    (-s.r.col(1).dot(n)).atan2(s.r.col(2).dot(n))
}

// The sprung mass doubles as a spherical reaction inertia. The tangential
// guide acts through the plate centre, including its moment on the slider.
struct Mount {
    a: BodyId,
    b: BodyId,
    n: Vec3,
    mode: Mode,
    stance: f64,
    rigid: bool,
    weight: f64,
    goal: f64,
    target: f64,
    contact: f64,
    pitch: f64,
    drive: f64,
    spring: f64,
    damping: f64,
    twist: f64,
}
impl Mount {
    fn roll<T: Real>(&self, a: &BodyState<T>) -> (T, T) {
        let n = Vec3::cst(self.n);
        match self.mode {
            Mode::Free => (T::zero(), T::zero()),
            Mode::Direct => (
                (edge(a, n) - self.target) * 1200. - a.w.dot(a.r.col(0)) * 24.,
                T::cst(120. * self.contact),
            ),
            Mode::Pads => {
                let y = a.r.col(1);
                let dz = (y.dot(n) + det::sin(self.target)) * ARM;
                let vz = a.w.cross(y).dot(n) * ARM;
                let lever = a.r.col(2).dot(n);
                (
                    -(dz * 1200. + vz * 24.) / ARM * lever,
                    lever.abs() * (ARM * self.weight * self.contact),
                )
            }
        }
    }
    fn rotary<T: Real>(&self, a: &BodyState<T>, b: &BodyState<T>) -> T {
        let rate = (b.w - a.w).dot(Vec3::cst(self.n));
        clamp(
            T::cst(self.drive + self.twist * self.spring) + rate * (self.damping + H * self.spring),
            60.,
        )
    }
    fn term<T: Real>(&self, _: usize, _: &EvalCtx, s: &[BodyState<T>], out: &mut [Wrench<T>]) {
        let (a, b) = (&s[0], &s[1]);
        let n = Vec3::cst(self.n);
        let d = b.x - a.x;
        let v = b.v - a.v;
        let (z, u) = (d.dot(n), v.dot(n));
        let tangential = (d - n * z).scale(2e5) + (v - n * u).scale(1400.);
        let axial = if self.rigid {
            z * 2e6 + u * 2500.
        } else {
            let mut f = (z + 0.10 * self.stance.min(0.)) * (1500. + self.stance.max(0.) * 6000.) + u * (600. + self.stance.max(0.) * 400.) - self.goal;
            for sign in [-1., 1.] {
                let x = (z * sign - 0.15).max_r(T::zero());
                f += x * (x * 5e6 + u * (sign * 2e4)) * sign;
            }
            f
        };
        let force = tangential + n * axial;
        let yaw = n * self.rotary(a, b);
        let (raw, cap) = self.roll(a);
        let external = a.r.col(0) * raw.max_r(-cap).min_r(cap) + a.r.col(1).scale(self.pitch * self.contact);
        out[0] = Wrench {
            f: force,
            t: external + yaw,
        };
        out[1] = Wrench {
            f: -force,
            t: d.cross(force) - yaw,
        };
    }
}
impl ForceSystem for Mount {
    fn name(&self) -> &str {
        "suspended mount"
    }
    fn term_count(&self) -> usize {
        1
    }
    fn term_bodies(&self, _: usize) -> TermBodies {
        TermBodies::two(self.a, self.b)
    }
    forward_terms!();
}

struct Unit {
    ski: SkiModel,
    mount: SystemId,
    contact: SystemId,
    binding: SystemId,
    base: f64,
    mass: f64,
    last: Vec3,
    accel: Vec3,
    sat: f64,
    target: f64,
}
pub struct Single {
    pub world: World,
    units: Vec<Unit>,
    pub cfg: Config,
    pub t: f64,
}
pub const HEADER: &str = "t,ski,target_deg,edge_deg,rate,roll_Nm,yaw_Nm,load_N,speed,course_deg,slip_deg,x,y,fx,fy,fz,mx,my,mz,stroke,goal,cap,bal,alpha,ang_fall,lean_fall,sat_fall,roll_fall,saturated,tip,tail,base_height,pitch_deg,contact,dvdt,yaw_proxy,twist";
pub type Row = [f64; 37];

fn build(w: &mut World, c: Config, p: Vec3, side: f64) -> Unit {
    let n = w.snow.terrain.normal(p.x, p.y);
    let f = Vec3::new(det::cos(c.traverse), det::sin(c.traverse), 0.);
    let x = (f - n * f.dot(n)).normalized();
    let y = n.cross(x);
    let r = Mat3::from_cols(x, y, n).mul(&Mat3::exp_rot(Vec3::new(-c.initial, 0., 0.)));
    let profile = SkiProfile::new(mossner_ski(if c.race_ski {"gs"} else {"ca"}));
    let sm = profile.s_mount();
    let origin = p + y * side - x * sm;
    let ski = SkiModel::build(
        w,
        profile,
        Discretization {
            element_length: 0.3,
            max_turn: 0.08,
            station_spacing: 0.04,
        },
        Placement { origin, rot: r },
        Some(BOOT_SOLE),
    );
    let contact = ColumnContact::new(
        &ski,
        ColumnSettings {
            ring_spacing: if c.fine { 0.02 } else { 0.04 },
            ..Default::default()
        },
    );
    let st = w.states();
    let mut gap = f64::INFINITY;
    for (i, k) in contact.stations().iter().enumerate() {
        let (q, m) = k.pose(&st[ski.bodies[k.node]], &st[ski.bodies[k.node + 1]]);
        for v in &contact.sections()[i].verts {
            let a = q + m.mul_vec(Vec3::new(0., v[0], v[1]));
            gap = gap.min(a.z - w.snow.terrain.height(a.x, a.y));
        }
    }
    let shift = Vec3::Z * (1e-5 - gap);
    for &id in &ski.bodies {
        w.bodies[id].x += shift;
    }
    let ends = [ski.toe.unwrap(), ski.heel.unwrap()].map(|k| {
        let id = ski.bodies[k.node];
        (id, w.bodies[id].point(k.local))
    });
    let centre = (ends[0].1 + ends[1].1) * 0.5 + r.col(2) * 0.1;
    let base = (centre - (origin + shift + r.mul_vec(ski.rest_base_point(sm)))).dot(r.col(2));
    let q = Quat::from_mat(&r);
    let i = Vec3::new(0.12 * 0.12 + 0.04, 0.09 + 0.04, 0.09 + 0.12 * 0.12) * (MASS / 12.);
    let a = w.add_body(Body::new("plate", PLATE, Mat3::diag(i), centre, q));
    let b = w.add_body(Body::new(
        "slider",
        MASS - PLATE,
        Mat3::diag(Vec3::new(1.8, 1.8, 1.8)),
        centre,
        q,
    ));
    let st = w.states();
    if c.yaw == Yaw::Player {
        w.add_system(Box::new(edge_bench::sledge::AirDrag {body:b, k:0.115}));
    }
    let joints = ends
        .iter()
        .enumerate()
        .map(|(j, &(id, pos))| {
            let k = [
                if j == 0 { BINDING_K } else { HEEL_K_LONG },
                BINDING_K,
                BINDING_K,
                BINDING_KR,
                BINDING_KR,
                BINDING_KR,
            ];
            Joint6::at_rest(a, &st[a], id, &st[id], pos, &r, k, k.map(|v| v * BINDING_BETA))
        })
        .collect();
    let binding = w.add_system(Box::new(Joints::new("binding", joints)));
    let contact = w.add_system(Box::new(contact));
    let mount = w.add_system(Box::new(Mount {
        a,
        b,
        n,
        mode: c.mode,
        stance: 0.,
        rigid: c.rigid,
        weight: 0.,
        goal: 0.,
        target: c.initial,
        contact: 0.,
        pitch: 0.,
        drive: 0.,
        spring: 0.,
        damping: 0.,
        twist: 0.,
    }));
    Unit {
        mount,
        contact,
        binding,
        base,
        mass: MASS + ski.mass(w),
        ski,
        last: Vec3::ZERO,
        accel: Vec3::ZERO,
        sat: 0.,
        target: c.initial,
    }
}
fn slip(a: &BodyState<f64>, n: Vec3) -> f64 {
    let x = a.r.col(0);
    det::atan2(n.dot(a.v.cross(x)), a.v.dot(x) - a.v.dot(n) * x.dot(n))
}
fn velocity(w: &World, m: &Mount) -> Vec3 {
    (w.bodies[m.a].v * PLATE + w.bodies[m.b].v * (MASS - PLATE)) * (1. / MASS)
}
impl Single {
    pub fn new(cfg: Config) -> Result<Self, String> {
        Self::on_terrain(cfg, Terrain::slope(Vec3::ZERO, 0., vec![]))
    }
    /// Build on an existing snow surface. For elevations in world metres
    /// use a zero gravity tilt so the downhill force is counted once.
    pub fn on_terrain(cfg: Config, terrain: Terrain) -> Result<Self, String> {
        let mut w = World::new(H);
        w.newton.tol_velocity = cfg.tol;
        w.newton.tol_residual = cfg.tol;
        w.newton.chord = true;
        let p = Vec3::new(0., 0., terrain.height(0., 0.));
        let pack = edge_core::snow::Snowpack::crush("Soft 1 cm", 1.5e3, 2.0e5, edge_core::snow::KE_SURFACE);
        w.snow = Snow::new(terrain, pack);
        w.snow.columns = Columns::new(if cfg.fine { 0.005 } else { 0.01 });
        let units = if cfg.pair {
            vec![build(&mut w, cfg, p, 0.11), build(&mut w, cfg, p, -0.11)]
        } else {
            vec![build(&mut w, cfg, p, 0.)]
        };
        let n = w.snow.terrain.normal(p.x, p.y);
        let g = Vec3::new(9.81 * det::sin(cfg.slope), 0., -9.81 * det::cos(cfg.slope));
        w.gravity = n * g.dot(n);
        let mut sim = Self {
            world: w,
            units,
            cfg,
            t: 0.,
        };
        if cfg.settle {
            for _ in 0..300 {
                sim.advance(0., 0., true)?;
            }
        }
        let w = &mut sim.world;
        w.gravity = g;
        let x = Vec3::new(det::cos(cfg.traverse), det::sin(cfg.traverse), 0.);
        let v = (x - n * x.dot(n)).normalized() * cfg.speed;
        for b in &mut w.bodies {
            b.v = v;
            b.w = Vec3::ZERO;
            b.reset_history();
        }
        for u in &mut sim.units {
            u.last = v;
            u.accel = Vec3::ZERO;
            u.sat = 0.;
        }
        sim.t = 0.;
        Ok(sim)
    }

    /// Bypass the slew limiter only for the abrupt neutral recovery test.
    pub fn drop_target(&mut self) {
        for u in &mut self.units {
            u.target = 0.;
        }
    }

    /// Fit the loaded edge on the benchmark plane. Undefined when no arc can be fit.
    pub fn edge_radius(&self, index: usize) -> f64 {
        let u = &self.units[index];
        let m = self.world.system::<Mount>(u.mount);
        let inside = self.world.bodies[m.a].rot().col(1);
        edge_bench::corner::edge_line_radius(
            &self.world,
            &u.ski,
            self.world.system::<ColumnContact>(u.contact),
            m.n,
            inside,
        )
    }

    pub fn shape(&self, out: &mut [f64]) {
        let u = &self.units[0];
        let st = self.world.states();
        let rings = self.world.system::<ColumnContact>(u.contact).stations();
        let n = out.len()/4;
        for (i, dst) in out.chunks_exact_mut(4).enumerate() {
            let k = &rings[i*(rings.len()-1)/(n-1)];
            let (p, r) = k.pose(&st[u.ski.bodies[k.node]], &st[u.ski.bodies[k.node+1]]);
            dst.copy_from_slice(&[p.x, p.y, p.z, r.col(1).z]);
        }
    }
    pub fn step(&mut self, stick: f64, trigger: f64) -> Result<Vec<Row>, String> {
        self.advance(stick, trigger, false)
    }
    fn advance(&mut self, stick: f64, trigger: f64, settle: bool) -> Result<Vec<Row>, String> {
        let w = &mut self.world;
        let c = self.cfg;
        // Discrete step changes avoid resetting the BDF history every frame.
        let high = c.yaw == Yaw::Player && self.units.iter().any(|u| {
            let angle = u.target.abs().to_degrees();
            angle >= 43. || (w.h() < H && angle > 37.)
        });
        let h = if high { 1./1500. } else { H };
        if w.h() != h { w.set_h(h); }
        for (k, u) in self.units.iter_mut().enumerate() {
            let id = w.system::<Mount>(u.mount).a;
            let a = w.bodies[id].state();
            let n = w.snow.terrain.normal(a.x.x, a.x.y);
            let load: f64 = w.system::<ColumnContact>(u.contact).reports().iter().map(|r| r.load).sum();
            let g = -w.gravity.dot(n);
            let velocity_now = velocity(w, w.system::<Mount>(u.mount));
            let m = w.system_mut::<Mount>(u.mount);
            m.contact = (load / (u.mass * g)).clamp(0., 1.);
            m.stance += (c.stance - m.stance).clamp(-3. * h, 3. * h);
            m.weight = MASS * g;
            m.n = n;
            let wanted = stick.clamp(-1., 1.) * 62_f64.to_radians();
            if !settle {
                u.target += (wanted - u.target).clamp(-3. * h, 3. * h);
            }
            m.target = u.target;
            // Equal and opposite changes in goal pressure, left ski inside on positive edge.
            let bias = if c.pair {
                0.4 * u.target / 45_f64.to_radians() * if k == 0 { -1. } else { 1. }
            } else {
                0.
            };
            m.goal = (MASS - PLATE) * g * (1. + bias);
            m.pitch = if settle { 0. } else { c.pitch.clamp(-80., 80.) };
            let tr = trigger.clamp(-1., 1.);
            m.drive = match c.yaw {
                Yaw::Servo if tr.abs() > 0.01 && (a.v - n * a.v.dot(n)).norm() > 1. => {
                    let err = tr * std::f64::consts::FRAC_PI_2 - slip(&a, n);
                    (det::atan2(det::sin(err), det::cos(err)) * 60.).clamp(-60., 60.)
                }
                Yaw::Player => {
                    // Feed back slip and its rate through the internal actuator only.
                    // The snow remains the sole source of horizontal force.
                    let v = velocity_now - n * velocity_now.dot(n);
                    let speed = v.norm();
                    let heading = a.r.col(0);
                    let beta = det::atan2(n.dot(v.cross(heading)), v.dot(heading));
                    let rate = a.w.dot(n) - n.dot(v.cross(u.accel)) / v.dot(v).max(4.);
                    let flat = (1. - u.target.abs()/0.40).clamp(0.,1.);
                    let k = 18. + 28.*flat.max(tr.abs());
                    let moment = 60.*tr - k*beta - 12.*rate;
                    moment.clamp(-40.,40.) * m.contact * (speed/2.).min(1.)
                }
                Yaw::Effort => 60. * tr,
                _ => 0.,
            };
            m.spring = if matches!(c.yaw,Yaw::Free|Yaw::Player) { 0. } else { c.spring };
            m.damping = if matches!(c.yaw,Yaw::Free|Yaw::Player) { 0. } else { 10. };
        }
        w.step_retry(RETRY_DEPTH).map_err(|e| format!("at {} {e:?}", self.t))?;
        self.t += h;
        let mut rows = Vec::new();
        for (k, u) in self.units.iter_mut().enumerate() {
            let m = w.system::<Mount>(u.mount);
            let a = w.bodies[m.a].state();
            let b = w.bodies[m.b].state();
            let n = m.n;
            let v = velocity(w, m);
            let vt = v - n * v.dot(n);
            let x = if vt.norm() > 0.5 { vt.normalized() } else { a.r.col(0) };
            let lat = n.cross(x);
            u.accel += ((v - u.last) * (1. / h) - u.accel) * (h / (0.15 + h));
            u.last = v;
            let f = u.accel - w.gravity;
            let bal = det::atan2(f.dot(lat), f.dot(n).max(0.1)).to_degrees();
            let e = edge(&a, n).to_degrees();
            let alpha = (e - bal) * if e < -0.5 || (e.abs() <= 0.5 && bal < 0.) { -1. } else { 1. };
            let (raw, cap) = m.roll(&a);
            let sat = cap > 0. && raw.abs() >= cap;
            u.sat = if sat { u.sat + h } else { 0. };
            let mut force = Vec3::ZERO;
            let mut torque = Vec3::ZERO;
            // Sum the wrenches on the ski nodes, transported to the midpoint of the binding.
            let refpoint = a.x - a.r.col(2) * 0.1;
            for j in &w.system::<Joints>(u.binding).joints {
                let node = w.bodies[j.b].state();
                let (_, wb) = j.wrench(&a, &node);
                force += wb.f;
                torque += wb.t + (node.x - refpoint).cross(wb.f);
            }
            let [fx, fy, fz] = a.r.tmul_vec(force).to_array();
            let [mx, my, mz] = a.r.tmul_vec(torque).to_array();
            let reports = w.system::<ColumnContact>(u.contact).reports();
            let (rear, front) = reports.split_at(reports.len() / 2);
            let tip: f64 = front.iter().map(|r| r.load).sum();
            let tail: f64 = rear.iter().map(|r| r.load).sum();
            let twist = m.twist + h * (b.w - a.w).dot(n);
            rows.push([
                self.t,
                k as f64,
                m.target.to_degrees(),
                e,
                -a.w.dot(a.r.col(0)).to_degrees(),
                clamp(raw, cap),
                m.rotary(&a, &b),
                tip + tail,
                v.norm(),
                det::atan2(v.y, v.x).to_degrees(),
                slip(&a, n).to_degrees(),
                a.x.x,
                a.x.y,
                fx,
                fy,
                fz,
                mx,
                my,
                mz,
                (b.x - a.x).dot(n),
                m.goal,
                cap,
                bal,
                alpha,
                (!(-10.0..=40.).contains(&alpha)) as u8 as f64,
                (bal.abs() > 65.) as u8 as f64,
                (u.sat >= 0.3) as u8 as f64,
                (e.abs() > 70.) as u8 as f64,
                sat as u8 as f64,
                tip,
                tail,
                u.base,
                det::asin(a.r.col(0).dot(n).clamp(-1., 1.)).to_degrees(),
                m.contact,
                u.accel.dot(x),
                det::atan2(vt.norm() * a.w.dot(n) - w.gravity.dot(lat), f.dot(n).max(0.1)).to_degrees(),
                twist,
            ]);
            w.system_mut::<Mount>(u.mount).twist = twist;
        }
        Ok(rows)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn air_gates_external_moments_and_internal_pair_conserves_momentum() {
        for mode in [Mode::Direct, Mode::Pads] {
            let mut sim = Single::new(Config {
                mode,
                settle: false,
                ..Default::default()
            })
            .unwrap();
            let w = &mut sim.world;
            let id = sim.units[0].mount;
            let m = w.system_mut::<Mount>(id);
            m.target = 0.4;
            m.drive = 45.;
            m.pitch = 15.;
            m.weight = 390.;
            let m = w.system::<Mount>(id);
            let a = w.bodies[m.a].state();
            let mut b = w.bodies[m.b].state();
            b.x += Vec3::new(0.01, 0., 0.05);
            let mut out = [Wrench {
                f: Vec3::ZERO,
                t: Vec3::ZERO,
            }; 2];
            m.term(
                0,
                &EvalCtx {
                    h: H,
                    t: H,
                    snow: &w.snow,
                },
                &[a, b],
                &mut out,
            );
            assert_eq!(m.roll(&a).1, 0.);
            assert!((out[0].f + out[1].f).norm() < 1e-8);
            assert!((out[0].t + out[1].t + (b.x - a.x).cross(out[1].f)).norm() < 1e-8);
            assert_eq!(out[0].t.z, 45.);
        }
    }
    #[test]
    fn release_from_either_edge() {
        for (mode, initial) in [(Mode::Direct, 15_f64), (Mode::Pads, -15_f64)] {
            let mut sim = Single::new(Config {
                mode,
                initial: initial.to_radians(),
                ..Default::default()
            })
            .unwrap();
            for _ in 0..100 {
                let r = sim.step(0., 0.).unwrap()[0];
                assert_eq!(r.len(), HEADER.split(',').count());
                assert!(r[5].abs() <= r[21] && r[7] > 0.);
            }
            assert!(sim.step(0., 0.).unwrap()[0][3].abs() < 1.);
        }
    }
    #[test]
    fn goals_redistribute_without_adding_weight() {
        let mut sim = Single::new(Config {
            pair: true,
            settle: false,
            ..Default::default()
        })
        .unwrap();
        let rows = sim.step(1., 0.).unwrap();
        assert!(rows[0][20] < rows[1][20]);
        assert!((rows[0][20] + rows[1][20] + 2. * (MASS - PLATE) * sim.world.gravity.z).abs() < 1e-8);
    }
}
