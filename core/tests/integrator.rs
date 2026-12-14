//! Integrator properties that the physics relies on.

use edge_core::body::Body;
use edge_core::joint::{Joint6, Joints};
use edge_core::math::{Mat3, Quat, Vec3, det};
use edge_core::world::World;

fn tumbling_world(h: f64) -> World {
    let mut w = World::new(h);
    w.gravity = Vec3::ZERO;
    let mut b = Body::new("box", 2.0, Mat3::diag(Vec3::new(0.05, 0.11, 0.16)), Vec3::ZERO, Quat::exp(Vec3::new(0.3, -0.2, 0.5)));
    // Spin mostly about the unstable intermediate axis.
    b.w = b.q.rotate(Vec3::new(0.05, 8.0, 0.02));
    b.v = Vec3::new(1.0, 0.0, 2.0);
    w.add_body(b);
    w
}

/// Free flight: world angular and linear momentum are conserved to round-off
/// (momentum-form BDF2), even through the intermediate-axis flip.
#[test]
fn free_rigid_body_conserves_momentum() {
    let mut w = tumbling_world(1e-3);
    let (p0, l0) = w.bodies[0].momentum();
    let e0 = w.bodies[0].kinetic_energy();
    for _ in 0..3000 {
        w.step().unwrap();
    }
    let (p1, l1) = w.bodies[0].momentum();
    let e1 = w.bodies[0].kinetic_energy();
    assert!((p1 - p0).norm() < 1e-12, "linear momentum drift {:?}", p1 - p0);
    // Angular momentum: conserved up to the Newton tolerance.
    assert!((l1 - l0).norm() < 1e-9 * l0.norm(), "angular momentum drift {:?}", l1 - l0);
    // Energy: BDF2 is dissipative only at high ωh; here ωh ≈ 0.01.
    assert!(((e1 - e0) / e0).abs() < 1e-3, "energy drift {}", (e1 - e0) / e0);
}

/// A mass on a spring. BDF2's known dispersion: frequency error ≈ −(ωh)²/3
/// and numerical damping ratio ≈ (ωh)³/3. Halving the step must cut them
/// ~4× and ~8×. (These numbers set the step size the ski's 50–150 Hz modes
/// need; see docs/decisions/0001-solver.md.)
#[test]
fn oscillator_order_and_damping() {
    let k: f64 = 4.0e4;
    let m: f64 = 1.0;
    let omega = (k / m).sqrt(); // 200 rad/s ≈ 32 Hz
    let run = |h: f64| -> (f64, f64) {
        let mut w = World::new(h);
        w.gravity = Vec3::ZERO;
        let anchor = w.add_body(Body::fixed("anchor", Vec3::ZERO, Quat::IDENTITY));
        let mut b = Body::new("mass", m, Mat3::diag(Vec3::new(1e-3, 1e-3, 1e-3)), Vec3::ZERO, Quat::IDENTITY);
        b.v = Vec3::new(0.0, 0.0, 1.0);
        let id = w.add_body(b);
        let s = w.states();
        let j = Joint6::at_rest(anchor, &s[anchor], id, &s[id], Vec3::ZERO, &Mat3::identity(), [k, k, k, 10.0, 10.0, 10.0], [0.0; 6]);
        w.add_system(Box::new(Joints::new("spring", vec![j])));
        let n = (1.0 / h) as usize;
        let mut prev = 0.0;
        let mut crossings = Vec::new();
        for i in 0..n {
            w.step().unwrap();
            let z = w.bodies[id].x.z;
            if prev > 0.0 && z <= 0.0 {
                crossings.push((i as f64 + prev / (prev - z)) * h);
            }
            prev = z;
        }
        let period = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
        let freq_err = 2.0 * core::f64::consts::PI / period / omega - 1.0;
        let b = &w.bodies[id];
        let e = 0.5 * m * b.v.z * b.v.z + 0.5 * k * b.x.z * b.x.z;
        let amp = (e / 0.5).sqrt();
        let zeta = -det::ln(amp) / (omega * n as f64 * h);
        (freq_err, zeta)
    };
    let (f1, z1) = run(1e-3);
    let (f2, z2) = run(5e-4);
    let wh = omega * 1e-3;
    assert!(f1 < 0.0 && (f1 / (wh * wh) + 1.0 / 3.0).abs() < 0.05, "frequency error {f1} at ωh = {wh}");
    assert!(z1 > 0.0 && z1 < wh * wh * wh / 3.0, "numerical damping {z1} at ωh = {wh}");
    assert!((f1 / f2 - 4.0).abs() < 0.3, "frequency error must fall as h²: {f1} → {f2}");
    assert!(z1 / z2 > 6.0, "damping must fall roughly as h³: {z1} → {z2}");
}

/// Two bodies on an elastic joint, no damping, no gravity. Linear momentum
/// and each body's spin are handled exactly; the orbital part of angular
/// momentum is integrated by BDF2 like any other quantity, so the total
/// drifts at O(h²) and must converge. Energy can only decrease.
#[test]
fn jointed_pair_momentum() {
    let run = |h: f64| -> (f64, f64, f64, f64) {
        let mut w = World::new(h);
        w.gravity = Vec3::ZERO;
        let i = Mat3::diag(Vec3::new(2e-4, 3e-3, 3e-3));
        let a = w.add_body(Body::new("a", 0.3, i, Vec3::new(-0.05, 0.0, 0.0), Quat::IDENTITY));
        let b = w.add_body(Body::new("b", 0.4, i, Vec3::new(0.05, 0.0, 0.0), Quat::IDENTITY));
        let s = w.states();
        let j = Joint6::at_rest(a, &s[a], b, &s[b], Vec3::ZERO, &Mat3::identity(), [1e6, 2e5, 2e5, 30.0, 300.0, 3000.0], [0.0; 6]);
        w.add_system(Box::new(Joints::new("j", vec![j])));
        w.bodies[a].w = Vec3::new(5.0, -3.0, 1.0);
        w.bodies[b].v = Vec3::new(0.2, 0.5, -0.3);
        w.bodies[b].w = Vec3::new(-2.0, 4.0, 0.0);
        let mom = |w: &World| {
            let mut p = Vec3::ZERO;
            let mut l = Vec3::ZERO;
            for b in &w.bodies {
                let (pb, lb) = b.momentum();
                p += pb;
                l += lb + b.x.cross(pb);
            }
            (p, l)
        };
        let (p0, l0) = mom(&w);
        let e0 = w.energy();
        let mut emax: f64 = e0;
        for _ in 0..(0.5 / h) as usize {
            w.step().unwrap();
            emax = emax.max(w.energy());
        }
        let (p1, l1) = mom(&w);
        ((p1 - p0).norm(), (l1 - l0).norm() / l0.norm(), emax, e0)
    };
    let (dp1, dl1, emax1, e0) = run(5e-4);
    let (dp2, dl2, emax2, _) = run(2.5e-4);
    assert!(dp1 < 1e-12 && dp2 < 1e-12, "linear momentum {dp1} {dp2}");
    assert!(dl1 < 1e-3 && dl1 / dl2 > 3.0, "angular momentum drift {dl1} → {dl2} must converge at second order");
    assert!(emax1 <= e0 * (1.0 + 1e-6) && emax2 <= e0 * (1.0 + 1e-6), "energy grew");
}

#[test]
fn logging_a_strayed_step_preserves_the_split_and_state() {
    let run = |logging: bool| {
        let mut w = World::new(0.01);
        w.add_body(Body::new("free fall", 1.0, Mat3::identity(), Vec3::ZERO, Quat::IDENTITY));
        // Gravity moves this body 0.981 mm in one implicit Euler step.
        // Two half steps stay inside the threshold on the first half.
        w.max_stray = Some(0.0005);
        w.retry_log = logging.then(Vec::new);
        let (_, count) = w.step_retry(1).unwrap();
        assert_eq!(count, 2);
        assert_eq!(w.t, 0.01);
        if let Some(log) = w.retry_log {
            assert_eq!(log.len(), 1);
            assert!(log[0].contains("Strayed"));
        }
        (w.bodies[0].x.z.to_bits(), w.bodies[0].v.z.to_bits())
    };
    assert_eq!(run(false), run(true));
}
