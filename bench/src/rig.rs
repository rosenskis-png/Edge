//! The Milestone 1 test rig: a carriage loads one ski through a binding.
//!
//! Explicitly a test fixture, like a ski-testing machine. The carriage is a
//! rigid mass; the binding is two stiff six-DOF joints (toe, heel) between
//! the carriage and the ski's toe and heel nodes, the heel softer along the
//! ski (forward-pressure spring) so the ski can bend under the boot. A guide
//! (rotational spring to the ground) holds the carriage's orientation, as a
//! testing machine's frame would; translation is free. Binding and guide
//! constants are fixture properties, provisional (docs/constants.md).

use edge_core::body::{Body, BodyId};
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Vec3};
use edge_core::ski::{ColumnContact, ColumnSettings, ContactSettings, ContactView, Discretization, Placement, SkiContact, SkiModel, SkiProfile, preset};
use edge_core::snow::{Snow, Snowpack, Terrain};
use edge_core::world::{SystemId, World};

/// Boot sole length (m), a mid-size adult boot.
pub const BOOT_SOLE: f64 = 0.31;
/// Binding toe/heel translational stiffness (N/m) and the heel's
/// forward-pressure spring along the ski (N/m). Provisional.
pub const BINDING_K: f64 = 2.0e6;
pub const HEEL_K_LONG: f64 = 1.0e5;
/// Binding rotational stiffness at each piece (N·m/rad). Provisional.
pub const BINDING_KR: f64 = 2.0e4;
/// Binding damping time constant β = c/k (s). Provisional.
pub const BINDING_BETA: f64 = 2.0e-4;
/// Guide rotational stiffness (N·m/rad) and damping time constant (s).
pub const GUIDE_KR: f64 = 2.0e5;
pub const GUIDE_BETA: f64 = 2.0e-3;

/// Newton tolerance (m/s and N·s) on the column contact. Its force
/// changes stepwise as columns change faces, so Newton stalls near
/// 10⁻⁹ m/s and the default 10⁻¹² only buys retries. 10⁻⁶ matched 10⁻¹²
/// on the 8 m/s carve but not on ice (15 m/s carve R_path 25.8 m against
/// 25.0 at 10⁻⁷ and 10⁻⁸); 10⁻⁷ with [`COLUMN_CHORD`] costs less than
/// 10⁻⁶ without it (0010).
pub const COLUMN_NEWTON_TOL: f64 = 1e-7;
/// Chord iterations on the column contact: every pass is within
/// `FREEZE_MOVE` of its lists, so a chord iterate sees what a full one
/// would (0010).
pub const COLUMN_CHORD: bool = true;

#[derive(Clone, Debug)]
pub struct RigSpec {
    pub ski: &'static str,
    pub pack: Snowpack,
    /// Slope of the snow (rad); the fall line is −x.
    pub slope: f64,
    /// Carriage mass (kg).
    pub load: f64,
    /// Edge angle of the ski relative to the snow surface (rad), held by the guide.
    pub edge_angle: f64,
    /// Heading: angle of the ski axis from the fall line's horizontal (rad);
    /// π/2 puts the ski across the slope.
    pub heading: f64,
    pub h: f64,
    pub disc: Discretization,
    /// The station contact's settings, used when `columns` is `None`.
    pub contact: ContactSettings,
    /// The column contact (0010), the default; `None` selects the station
    /// contact (0002, 0003, 0009).
    pub columns: Option<ColumnSettings>,
}

impl RigSpec {
    /// The step sweep on or off, in whichever contact is selected.
    pub fn set_step_sweep(&mut self, on: bool) {
        self.contact.step_sweep = on;
        if let Some(c) = self.columns.as_mut() {
            c.step_sweep = on;
        }
    }

    pub fn new(ski: &'static str, pack: Snowpack) -> Self {
        Self { ski, pack, slope: 0.0, load: 40.0, edge_angle: 0.0, heading: 0.0, h: 5e-4, disc: Discretization::default(), contact: ContactSettings::default(), columns: Some(ColumnSettings::default()) }
    }
}

pub struct Rig {
    pub world: World,
    pub ski: SkiModel,
    pub contact: SystemId,
    pub carriage: BodyId,
    pub columns: bool,
}

impl Rig {
    /// Build the rig with the ski's lowest point just touching the snow.
    pub fn build(spec: &RigSpec) -> Self {
        let mut world = World::new(spec.h);
        if spec.columns.is_some() {
            world.newton.tol_velocity = COLUMN_NEWTON_TOL;
            world.newton.tol_residual = COLUMN_NEWTON_TOL;
            world.newton.chord = COLUMN_CHORD;
        }
        // Snow plane through the origin, fall line −x.
        let terrain = Terrain::slope(Vec3::ZERO, spec.slope, vec![]);
        // Ski frame: along the heading in the slope plane, rolled by the
        // edge angle about its own axis.
        let tilt = Mat3::exp_rot(Vec3::new(0.0, -spec.slope, 0.0));
        let rot = tilt.mul(&Mat3::exp_rot(Vec3::new(0.0, 0.0, spec.heading))).mul(&Mat3::exp_rot(Vec3::new(spec.edge_angle, 0.0, 0.0)));
        let profile = SkiProfile::new(preset(spec.ski).expect("ski preset"));
        let half = 0.5 * profile.length();
        // Centre the ski chord over the origin, then lift it clear.
        let origin = rot.mul_vec(Vec3::new(-half, 0.0, 0.0)) + tilt.mul_vec(Vec3::new(0.0, 0.0, 0.05));
        let ski = SkiModel::build(&mut world, profile, spec.disc, Placement { origin, rot }, Some(BOOT_SOLE));
        let contact_sys = SkiContact::new(&ski, spec.contact);
        // Lower the ski until its lowest section vertex is 10 µm above the
        // snow (measured normal to the slope).
        let normal = tilt.mul_vec(Vec3::Z);
        let states = world.states();
        let mut gap = f64::INFINITY;
        for (k, st) in contact_sys.stations().iter().enumerate() {
            let (p, r) = st.pose(&states[ski.bodies[st.node]], &states[ski.bodies[st.node + 1]]);
            for v in &contact_sys.sections()[k].verts {
                let q = p + r.mul_vec(Vec3::new(0.0, v[0], v[1]));
                gap = gap.min((q.z - terrain.height(q.x, q.y)) * normal.z);
            }
        }
        let shift = normal * (-(gap - 1e-5));
        for &b in &ski.bodies {
            world.bodies[b].x += shift;
        }
        let placement = Placement { origin: origin + shift, rot };
        // Carriage over the boot centre, CoM 0.1 m above the boot sole.
        let (toe, heel) = (ski.toe.expect("binding"), ski.heel.expect("binding"));
        let toe_w = world.bodies[ski.bodies[toe.node]].point(toe.local);
        let heel_w = world.bodies[ski.bodies[heel.node]].point(heel.local);
        let centre = (toe_w + heel_w) * 0.5 + rot.mul_vec(Vec3::new(0.0, 0.0, 0.1));
        let m = spec.load;
        let (lx, ly, lz) = (0.3, 0.12, 0.2);
        let inertia = Mat3::diag(Vec3::new(m * (ly * ly + lz * lz) / 12.0, m * (lx * lx + lz * lz) / 12.0, m * (lx * lx + ly * ly) / 12.0));
        let carriage = world.add_body(Body::new("carriage", m, inertia, centre, Quat::from_mat(&rot)));
        let ground = world.add_body(Body::fixed("ground", centre, Quat::from_mat(&rot)));
        let states = world.states();
        let kb = |kx: f64| [kx, BINDING_K, BINDING_K, BINDING_KR, BINDING_KR, BINDING_KR];
        let cb = |k: [f64; 6]| k.map(|x| x * BINDING_BETA);
        let toe_k = kb(BINDING_K);
        let heel_k = kb(HEEL_K_LONG);
        let binding = vec![
            Joint6::at_rest(carriage, &states[carriage], ski.bodies[toe.node], &states[ski.bodies[toe.node]], toe_w, &rot, toe_k, cb(toe_k)),
            Joint6::at_rest(carriage, &states[carriage], ski.bodies[heel.node], &states[ski.bodies[heel.node]], heel_w, &rot, heel_k, cb(heel_k)),
        ];
        world.add_system(Box::new(Joints::new("binding", binding)));
        let gk = [0.0, 0.0, 0.0, GUIDE_KR, GUIDE_KR, GUIDE_KR];
        let guide = Joint6::at_rest(ground, &states[ground], carriage, &states[carriage], centre, &rot, gk, gk.map(|x| x * GUIDE_BETA));
        world.add_system(Box::new(Joints::new("guide", vec![guide])));
        let contact = match spec.columns {
            Some(cs) => world.add_system(Box::new(ColumnContact::new(&ski, cs))),
            None => world.add_system(Box::new(contact_sys)),
        };
        world.snow = Snow::new(terrain, spec.pack.clone());
        let mut ski = ski;
        ski.placement = placement;
        Self { world, ski, contact, carriage, columns: spec.columns.is_some() }
    }

    /// The station contact (panics on a column rig: use [`Rig::view`]).
    pub fn contact(&self) -> &SkiContact {
        self.world.system::<SkiContact>(self.contact)
    }

    /// Either contact's stations, sections and reports.
    pub fn view(&self) -> &dyn ContactView {
        if self.columns { self.world.system::<ColumnContact>(self.contact) } else { self.contact() }
    }

    /// Kinetic + gravitational + elastic energy including the elastic
    /// energy stored in the snow (memory as it stands). Station contact
    /// only (the column contact does not report its work yet).
    pub fn energy(&self) -> f64 {
        assert!(!self.columns, "Rig::energy: station contact only (set RigSpec::columns = None)");
        let states = self.world.states();
        let c = self.contact();
        let snow_e: f64 = (0..c.stations().len()).map(|k| c.station_work(k, &self.world.snow, &states)).sum();
        self.world.energy() + snow_e
    }
}
