//! What the contact model shares with benches and viewers: the friction
//! bristle, per-station reports, the crushing-friction gates and the
//! station map's Jacobian. The contact itself is [`super::columns`]
//! (decision 0010).
//!
//! History: this module held the station contact (decisions 0002, 0003,
//! 0009: one force term per station over a memory on grid edges) until
//! 2026-12-09, when the column contact had replaced it everywhere. Its
//! last version is in git at the commit tagged in docs/HANDOFF.md
//! ("Archive points").

use super::model::Station;
use super::section::Section;
use crate::body::BodyState;
use crate::math::{Mat3, Real, Vec3};

/// What benches and viewers read from the contact.
pub trait ContactView {
    fn stations(&self) -> &[Station];
    fn sections(&self) -> &[Section];
    fn reports(&self) -> &[StationReport];
}


/// Friction state of a station.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bristle {
    /// Tangential displacement of the snow anchor relative to the ski (m, world).
    pub z: Vec3,
    pub sliding: bool,
}

/// What a station did in the last committed step (diagnostics, viewers).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StationReport {
    /// Normal load N = ∫p dA (N).
    pub load: f64,
    /// Total contact force on the ski (N).
    pub force: Vec3,
    /// Friction part of `force` (N).
    pub friction: Vec3,
    /// Pressure centroid (world).
    pub centroid: Vec3,
    /// Largest sinkage δ below the undisturbed surface (m).
    pub max_sinkage: f64,
    pub sliding: bool,
}

/// Sideways travel of a vertex within a step over which crushing friction
/// blends in (m): off below SWEEP_RAMP, full above twice it. Rate-independent
/// cutting resists sideways motion like dry friction (set-valued at rest),
/// which stalls Newton at rest or nearly so. A numerical regularisation like
/// the bristle's z_ref; assumption, ≪ any contact width.
pub(crate) const SWEEP_RAMP: f64 = 1e-5;

/// Face slope (rise per unit across travel, ahead of the motion) from which
/// crushing friction acts in full: tan 15°, the lowest edge angle Tada
/// (2014) measured. A flat face crushes nothing as it slides across, so
/// μ_c is off there; between the two it blends in (an assumption).
pub(crate) const CRUSH_SLOPE: f64 = 0.267_949_192_431_122_7;

/// C² gate 0 → 1 on the face slope s over [0, CRUSH_SLOPE].
pub(crate) fn slope_gate<T: Real>(s: T) -> T {
    let x = s.val() / CRUSH_SLOPE;
    if x <= 0.0 {
        T::zero()
    } else if x >= 1.0 {
        T::cst(1.0)
    } else {
        let t = s * (1.0 / CRUSH_SLOPE);
        t.sq() * t * (t * (t * 6.0 - 15.0) + 10.0)
    }
}


/// Blend-in of crushing friction over the travel [`SWEEP_RAMP`]…2·SWEEP_RAMP,
/// C²: smootherstep 6t⁵ − 15t⁴ + 10t³.
pub(crate) fn crush_weight<T: Real>(du: T) -> T {
    let x = du.val().abs() / SWEEP_RAMP - 1.0;
    if x <= 0.0 {
        T::zero()
    } else if x >= 1.0 {
        T::cst(1.0)
    } else {
        let t = du * (du.val().signum() / SWEEP_RAMP) - 1.0;
        t.sq() * t * (t * (t * 6.0 - 15.0) + 10.0)
    }
}


/// What the Jacobians of all stations of an element share: the nodes'
/// states, their relative rotation's log φ = log(R_aᵀ R_b), and
/// J_l⁻¹(φ)·R_aᵀ, which maps the nodes' world-frame rotation increments'
/// difference δθ_b − δθ_a to φ's.
pub(crate) struct JacobianSeeds {
    a: BodyState<f64>,
    b: BodyState<f64>,
    phi: Vec3,
    g: Mat3,
}

impl JacobianSeeds {
    pub(crate) fn new(a: &BodyState<f64>, b: &BodyState<f64>) -> Self {
        let phi = Station::rel_log(a, b);
        Self { a: *a, b: *b, phi, g: crate::math::rot::jl_inv(phi).mul(&a.r.transpose()) }
    }
}

/// Jacobian of the station map at the current configuration (rows: the
/// station point velocity and angular velocity; columns: v_a, ω_a, v_b, ω_b)
/// from an element's [`JacobianSeeds`], in closed
/// form. With δ the nodes' increments (positions, then world-frame
/// rotations, a before b): the interpolated frame R_w = R_a·exp(wφ) turns
/// by δθ_w = (I − A)·δθ_a + A·δθ_b, A = w·R_a·J_l(wφ)·J_l⁻¹(φ)·R_aᵀ (the
/// station's frame with it, its rest correction being fixed). Its point,
/// the Hermite blend of the nodes' points and tangents plus R_w·c_off,
/// moves by the blend of their increments (δx − [R l]×δθ for a point,
/// −[t]×δθ for a tangent) less [R_w·c_off]×δθ_w. Agrees with the pose map
/// differentiated over duals to roundoff (`station_jacobian_dual`).
pub(crate) fn station_jacobian_with(st: &Station, sd: &JacobianSeeds) -> [[f64; 12]; 6] {
    use crate::math::rot::{exp_rot, jl, skew};
    let (ra, rb) = (&sd.a.r, &sd.b.r);
    let w = st.w;
    let (w2, w3) = (w * w, w * w * w);
    let (h00, h10, h01, h11) = (2.0 * w3 - 3.0 * w2 + 1.0, w3 - 2.0 * w2 + w, -2.0 * w3 + 3.0 * w2, w3 - w2);
    let (ta, tb) = (ra.col(0) * st.arc, rb.col(0) * st.arc);
    let (qa, qb) = (ra.mul_vec(st.la), rb.mul_vec(st.lb));
    let psi = sd.phi * w;
    let rw = ra.mul(&exp_rot(psi));
    let o = skew(rw.mul_vec(st.c_off));
    let am = ra.mul(&jl(psi)).mul(&sd.g);
    let mut ia = Mat3::identity();
    let mut a_ = am;
    for i in 0..3 {
        for k in 0..3 {
            a_.m[i][k] *= w;
            ia.m[i][k] -= a_.m[i][k];
        }
    }
    let (oa, ob) = (o.mul(&ia), o.mul(&a_));
    let (sqa, sta, sqb, stb) = (skew(qa), skew(ta), skew(qb), skew(tb));
    let mut j = [[0.0; 12]; 6];
    for i in 0..3 {
        j[i][i] = h00;
        j[i][6 + i] = h01;
        for k in 0..3 {
            j[i][3 + k] = -h00 * sqa.m[i][k] - h10 * sta.m[i][k] - oa.m[i][k];
            j[i][9 + k] = -h01 * sqb.m[i][k] - h11 * stb.m[i][k] - ob.m[i][k];
            j[3 + i][3 + k] = ia.m[i][k];
            j[3 + i][9 + k] = a_.m[i][k];
        }
    }
    j
}

/// The station Jacobian by differentiating the pose map over duals (the
/// reference the closed form is tested against).
#[cfg(test)]
pub(crate) fn station_jacobian_dual(st: &Station, a: &BodyState<f64>, b: &BodyState<f64>) -> [[f64; 12]; 6] {
    use crate::math::{Dual, perturb_rot};
    let var = |k: usize| Dual::<12>::var(0.0, k);
    let seed = |s: &BodyState<f64>, o: usize| BodyState::<Dual<12>> {
        x: Vec3::cst(s.x) + Vec3::new(var(o), var(o + 1), var(o + 2)),
        r: perturb_rot(&s.r, Vec3::new(var(o + 3), var(o + 4), var(o + 5))),
        v: Vec3::cst(s.v),
        w: Vec3::cst(s.w),
    };
    let (sa, sb) = (seed(a, 0), seed(b, 6));
    let (p, r) = st.pose(&sa, &sb);
    let rv = r.val();
    let mut j = [[0.0; 12]; 6];
    for k in 0..12 {
        j[0][k] = p.x.d[k];
        j[1][k] = p.y.d[k];
        j[2][k] = p.z.d[k];
        // dR = [δθ]× R  ⇒  [δθ]× = dR Rᵀ.
        let mut s = [[0.0; 3]; 3];
        for i in 0..3 {
            for jj in 0..3 {
                s[i][jj] = (0..3).map(|l| r.m[i][l].d[k] * rv.m[jj][l]).sum();
            }
        }
        j[3][k] = 0.5 * (s[2][1] - s[1][2]);
        j[4][k] = 0.5 * (s[0][2] - s[2][0]);
        j[5][k] = 0.5 * (s[1][0] - s[0][1]);
    }
    j
}

#[cfg(test)]
mod jacobian_tests {
    use super::*;
    use crate::math::rot::exp_rot;

    /// The closed-form station Jacobian against the pose map over duals,
    /// for bent and twisted elements (relative rotations up to ~0.6 rad,
    /// and below the series threshold) and stations along them.
    #[test]
    fn station_jacobian_closed_form_matches_duals() {
        let mut worst = 0.0f64;
        let rots = [Vec3::new(0.3, -0.2, 0.5), Vec3::new(1e-4, 2e-3, -3e-3), Vec3::new(0.0, 0.0, 0.0), Vec3::new(-0.1, 0.05, 0.02)];
        for (n, rel) in rots.iter().enumerate() {
            let ra = exp_rot(Vec3::new(0.2, 0.4 - 0.1 * n as f64, -0.7));
            let rb = ra.mul(&exp_rot(*rel));
            let a = BodyState { x: Vec3::new(1.0, -2.0, 0.3), r: ra, v: Vec3::ZERO, w: Vec3::ZERO };
            let b = BodyState { x: Vec3::new(1.06, -1.98, 0.31), r: rb, v: Vec3::ZERO, w: Vec3::ZERO };
            let sd = JacobianSeeds::new(&a, &b);
            for &w in &[0.0, 0.13, 0.5, 0.91, 1.0] {
                let st = Station {
                    s: 0.0,
                    tributary: 0.01,
                    node: 0,
                    w,
                    la: Vec3::new(0.002, 0.0, -0.004),
                    lb: Vec3::new(-0.001, 0.0, -0.003),
                    arc: 0.061,
                    c_off: Vec3::new(0.0003, 0.001, -0.006),
                    c_rot: exp_rot(Vec3::new(0.01, -0.02, 0.005)),
                    half_width: 0.035,
                    thickness: 0.012,
                };
                let (jc, jd) = (station_jacobian_with(&st, &sd), station_jacobian_dual(&st, &a, &b));
                for i in 0..6 {
                    for k in 0..12 {
                        worst = worst.max((jc[i][k] - jd[i][k]).abs());
                    }
                }
            }
        }
        assert!(worst < 1e-12, "closed form vs duals: {worst:e}");
    }
}
