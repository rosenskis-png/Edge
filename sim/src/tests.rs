// Game solver preset, from world-sim 69eab36 and core 4cf8f0e (2026-12-17).
// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
//! Ported invariants and Brief 6 measurements. No imposed kinematics after launch.
use super::*;
use edge_core::body::Wrench;
use edge_core::system::{EvalCtx, ForceSystem};
use edge_world::palette::stuben;
// Reproduce the dyadic tree from accepted leaf sizes. Entering and
// exiting a split resets BDF history via set_h, as in 1866b57 step_split.
// Each leaf uses step(), with adaptive splitting completely disabled.
pub(super) fn scheduled_step(
    w: &mut World,
    leaves: &[f64],
) -> Result<(edge_core::world::StepStats, usize), edge_core::world::SolveError> {
    fn visit(
        w: &mut World,
        leaves: &[f64],
        pos: &mut usize,
    ) -> Result<edge_core::world::StepStats, edge_core::world::SolveError> {
        let h = w.h();
        if leaves[*pos] == h {
            let result = w.step();
            if result.is_err() {
                eprintln!("scheduled leaf {} failed, h={h}, clock={}", *pos, w.t);
            }
            *pos += 1;
            return result;
        }
        assert!(leaves[*pos] < h);
        w.set_h(0.5 * h);
        let sub = visit(w, leaves, pos).and_then(|_| visit(w, leaves, pos));
        w.set_h(h);
        sub
    }
    let mut pos = 0;
    // Both tolerance fixtures stay inside one tile.
    let origin = w.origin;
    let last = visit(w, leaves, &mut pos)?;
    assert_eq!(w.origin, origin);
    assert_eq!(pos, leaves.len());
    Ok((last, pos))
}
fn counts(r: &Runtime) {
    eprintln!("spacing error {} m", r.max_spacing_error());
    eprintln!(
        "whole={} extra={} deep={} max_depth={} settle_deep={}",
        r.log.len(),
        r.retries,
        r.deep_steps,
        r.max_depth,
        r.settle_deep
    );
}
fn start(speed: f64) -> Start {
    Start {
        speed,
        ..Start::default()
    }
}
fn input(deg: f64, rotary: f64) -> Input {
    Input {
        edge: deg / 62.,
        rotary,
        stance: 0.,
    }
}
fn flat(speed: f64, play: bool) -> Runtime {
    Runtime::flat(
        stuben(),
        Config {
            play,
            ..Config::default()
        },
        start(speed),
    )
    .unwrap()
}
fn incline(deg: f64, speed: f64) -> Runtime {
    ramp(deg, speed, Config::default())
}
fn ramp(deg: f64, speed: f64, config: Config) -> Runtime {
    let angle = deg.to_radians();
    let mut snow = Snow::new(Terrain::slope(Vec3::ZERO, -angle, vec![]), stuben());
    snow.columns = Columns::new(snow.pack.plan_cell(angle));
    Runtime::spawn(snow, vec![], config, start(speed), 0.).unwrap()
}
fn digest(r: &Runtime) -> u64 {
    r.state_digest()
}
#[test]
fn game_preset_only_changes_velocity_tolerance() {
    let reference = flat(15., false);
    let mut expected = NewtonSettings::default();
    assert_eq!(reference.w.newton, expected);
    expected.tol_velocity = 1e-8;
    let game = flat(15., true);
    assert_eq!(game.w.newton, expected);
    assert_eq!(game.w.newton, NewtonSettings::game());
}
#[test]
fn paired_geometry_and_stop() {
    let mut r = flat(0., false);
    let [l, h] = r.units.each_ref().map(|u| u.leg(&r.w));
    assert_eq!(l.b, h.b);
    assert_ne!(l.a, h.a);
    assert_eq!(l.lean, h.lean);
    let (b, a, c) = (l.b, l.a, h.a);
    assert_eq!([b, a, c].map(|i| r.w.bodies[i].mass), [72., 4., 4.]);
    r.w.bodies[b].v = Vec3::X;
    assert!(!r.paired_stop());
    r.w.bodies[b].v = Vec3::ZERO;
    r.w.bodies[a].v = Vec3::X * 10.;
    assert!(!r.paired_stop());
    r.w.bodies[c].v = -Vec3::X * 10.;
    assert!(r.paired_stop());
}
#[test]
fn air_and_momentum() {
    {
        let mut r = flat(8., false);
        let w = &mut r.w;

        let m = r.units[0].leg_mut(w);
        m.target = 0.4;
        m.drive = 45.;
        m.pitch = 15.;
        m.contact = 0.;
        let m = r.units[0].leg(w);
        let a = w.bodies[m.a].state();
        let mut b = w.bodies[m.b].state();
        // Isolate the rotor from the settling pose's residual follower torque.
        b.r = a.r;
        b.w = a.w;
        b.x += Vec3::new(0.01, 0., 0.05);
        let mut out = [Wrench::zero(); 2];
        m.eval_f64(
            0,
            &EvalCtx {
                h: w.h(),
                t: w.t,
                snow: &w.snow,
            },
            &[a, b],
            &mut out,
        );
        assert!((out[0].f + out[1].f).norm() < 1e-8);
        assert!((out[0].t + out[1].t + (b.x - a.x).cross(out[1].f)).norm() < 1e-8);
        assert!((out[0].t - m.n * 45.).norm() < 1e-8);
    }
}
#[test]
fn ported_mount() {
    let mut ok = true;
    for (sign, play) in [(-1., false), (1., false), (-1., true), (1., true)] {
        let mut r = match Runtime::spawn(
            {
                let mut s = Snow::new(Terrain::slope(Vec3::ZERO, 0., vec![]), stuben());
                s.columns = Columns::new(s.pack.plan_cell(0.));
                s
            },
            vec![],
            Config {
                play,
                ..Default::default()
            },
            start(8.),
            sign * 15_f64.to_radians(),
        ) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("release {sign} play {play} settle failed: {e}");
                ok = false;
                continue;
            }
        };
        for _ in 0..101 {
            if let Err(e) = r.step(input(0., 0.)) {
                eprintln!("release {sign} play {play} failed: {e}");
                ok = false;
                break;
            }
        }
        eprintln!(
            "release {sign} play {play}: {:.6} {:.6} deg",
            r.edge(0).to_degrees(),
            r.edge(1).to_degrees()
        );
        counts(&r);
        ok &= (0..2).all(|k| r.edge(k).abs().to_degrees() < 1.);
    }
    assert!(ok);
}
#[test]
fn yaw_on_snow() {
    for sign in [-1., 1.] {
        motion(0., sign, 3.)
    }
}
#[test]
fn carve55() {
    motion(55., 0., 8.)
}
fn motion(edge: f64, rotary: f64, duration: f64) {
    let mut r = flat(15., false);
    let mut yaw = 0f64;
    let mut actual = 0f64;
    let (mut spin, mut swing, mut lean, mut gap) = (0f64, 0f64, 0f64, 0f64);
    let mut furthest = (0., 0., 0., 0., 0.);
    let mut checkpoint = 1.;
    let mut worst = (0f64, 0., 0., 0., 0.);
    while r.time < duration - 1e-10 {
        if let Err(e) = r.step(input(edge, rotary)) {
            counts(&r);
            panic!(
                "{e} peak yaw {yaw} edge {actual} spin {spin} swing {swing} lean {lean} separation {gap}"
            );
        }
        let d = r.plate(1).x - r.plate(0).x;
        let m = r.units[0].leg(&r.w);
        let err = (d.norm() - 0.22).abs();
        if err > worst.0 {
            let delta = d + r.w.bodies[m.b].rot().col(1) * 0.22;
            let axial = delta.dot(m.lean);
            worst = (
                err,
                r.time,
                d.norm(),
                axial,
                (delta - m.lean * axial).norm(),
            );
        }
        let lengths = (r.plate(0).v.norm(), r.plate(1).v.norm());
        if d.norm() > gap {
            gap = d.norm();
            let f = r.plate(0).rot().col(0);
            furthest = (
                r.time,
                lengths.0,
                lengths.1,
                d.dot(f),
                d.dot(Vec3::Z.cross(f)),
            );
        }
        if r.time >= checkpoint - 1e-10 {
            eprintln!("at {} separation {} speeds {:?}", r.time, d.norm(), lengths);
            checkpoint += 1.;
        }
        for i in 0..2 {
            let m = r.units[i].leg(&r.w);
            let b = &r.w.bodies[m.b];
            spin = spin.max(b.w.norm());
            swing = swing.max(
                det::acos(b.rot().col(2).dot(r.plate(i).rot().col(2)).clamp(-1., 1.)).to_degrees(),
            );
            lean = lean.max(det::acos(m.lean.dot(m.n).clamp(-1., 1.)).to_degrees());
            yaw = yaw.max(r.yaw(i).abs().to_degrees());
            actual = actual.max(r.edge(i).abs().to_degrees());
        }
    }
    eprintln!("worst err t distance axial transverse {worst:?}");
    eprintln!("farthest (t,speeds,along,across) {furthest:?}");
    eprintln!("peak spin {spin} swing {swing} lean {lean} separation {gap}");
    counts(&r);
    eprintln!(
        "request {edge} rotary {rotary} t={} peak yaw {yaw} peak edge {actual} n={} speed={}",
        r.time,
        r.log.len(),
        speed(&r)
    );
}
#[test]
fn fallen() {
    // Isolated pose fixture, no solve is permitted after either change.
    for (axis, angle) in [(Vec3::Y, 66_f64), (Vec3::X, 84.)] {
        let mut r = flat(15., false);
        let a = r.units[0].leg(&r.w).a;
        r.w.bodies[a].q = edge_core::math::Quat::from_mat(&edge_core::math::Mat3::exp_rot(
            axis * angle.to_radians(),
        ));
        r.w.bodies[a].reset_history();
        for u in &r.units {
            r.w.system_mut::<ColumnContact>(u.contact).reset_history();
        }
        let before = digest(&r);
        for _ in 0..2 {
            assert!(r.step(Input::default()).is_err() && r.fallen);
            assert_eq!(digest(&r), before);
            assert!(r.log.is_empty());
        }
    }
}
#[test]
fn step_rule() {
    for linked in [false, true] {
        let mut r = flat(15., false);
        let mut peak = 0_f64;
        let mut ratio = 0_f64;
        while r.time < 2. - 1e-10 {
            let target = if linked && r.time >= 0.75 { -60. } else { 60. };
            if let Err(e) = r.step(input(target, 0.)) {
                counts(&r);
                panic!(
                    "{e} at {} edges {:?} peak {peak}",
                    r.time,
                    [r.edge(0).to_degrees(), r.edge(1).to_degrees()]
                )
            }
            peak = peak.max(r.edge(0).abs().to_degrees());
            ratio = ratio.max(r.w.h() / r.actual_limit);
            assert!(r.w.h() <= r.actual_limit);
        }
        counts(&r);
        eprintln!(
            "linked {linked} peak {peak:.4} deg max h/limit {ratio:.6} steps {}",
            r.log.len()
        );
    }
}
#[test]
fn replay() {
    mixed_replay(12., 25., 16., 16., 0.055);
}
#[test]
fn replay_gentle() {
    // Additional continuous input check. Keep both original fixtures.
    mixed_replay(8., 15., 0., 2., 0.005)
}
#[test]
fn replay_stress() {
    mixed_replay(8., 15., 0., 16., 0.055)
}
fn mixed_replay(slope: f64, speed: f64, lead: f64, edge: f64, rot: f64) {
    let mut r = incline(slope, speed);
    let mut trace = vec![];
    let mut terminal = None;
    while r.time < 20. - 1e-10 {
        let t = (r.time - lead).max(0.);
        let mut cmd = input(edge * det::sin(3. * t), rot * det::sin(t * 2.));
        cmd.stance = 0.15 * det::sin(t * 5.);
        if let Err(e) = r.step(cmd) {
            // Replay through the rejected command as well. A fall is a
            // terminal game event, never a committed step or a skipped solve.
            assert!(r.fallen, "{e}");
            eprintln!(
                "terminal {e} edges {:?} speeds {:?}",
                [r.edge(0).to_degrees(), r.edge(1).to_degrees()],
                [r.plate(0).v.norm(), r.plate(1).v.norm()]
            );
            terminal = Some(cmd);
            break;
        }
        trace.push(digest(&r));
        if trace.len().is_multiple_of(2500) {
            eprintln!("record {}s hash {:016x}", r.time, digest(&r));
        }
    }
    let n = r.log.len();
    counts(&r);
    let mut replay = incline(slope, speed);
    for (i, (cmd, h)) in r.log.into_iter().enumerate() {
        replay.step(cmd).unwrap();
        assert_eq!(replay.w.h().to_bits(), h.to_bits());
        assert_eq!(trace[i], digest(&replay), "step {i}");
    }
    if let Some(cmd) = terminal {
        assert!(replay.step(cmd).is_err() && replay.fallen);
        assert_eq!(trace[n - 1], digest(&replay));
    }
    eprintln!(
        "replay n={n} end={:016x} trace={:016x}",
        trace[n - 1],
        trace
            .iter()
            .copied()
            .fold(0u64, |a, v| a.rotate_left(7) ^ v)
    );
    assert!(
        terminal.is_none(),
        "deterministic fall before the requested 20 s"
    );
}
#[test]
fn track_view_parity() {
    use edge_core::snow::Relief;
    let mut a = flat(15., false);
    let mut b = flat(15., false);
    let all = Relief::Sum(vec![
        Relief::track([1.4, -4.], [1.4, 3.], 0.12, 0.006, 0.02),
        Relief::track([10., -12.], [10., 10.], 0.1, 0.01, 0.),
        Relief::track([20., 2.], [25., -2.], 0.16, 0.01, 0.),
    ]);
    a.w.snow.relief = all.clone();
    // A nested Sum cannot be culled and evaluates every track.
    b.w.snow.relief = Relief::Sum(vec![all.clone()]);
    let old = a.narrow_tracks();
    assert!(matches!(a.w.snow.relief, Relief::Track { .. }));
    a.restore_tracks(old);
    assert!(b.narrow_tracks().is_none());
    for _ in 0..225 {
        a.step(Input::default()).unwrap();
        b.step(Input::default()).unwrap();
        assert_eq!(a.w.snow.relief, all);
        assert_eq!(digest(&a), digest(&b));
    }
    // Rebase while the view is installed, including previously distant tracks.
    let old = a.narrow_tracks();
    let shift = a.w.shift_origin(Vec3::new(256., 0., 0.));
    a.restore_tracks(old);
    let mut expected = all;
    expected.shift(shift);
    assert_eq!(a.w.snow.relief, expected);
}
#[test]
fn streaming() {
    let mut a = flat(15., false);
    let mut b = flat(15., false);
    a.tree_band(false).unwrap();
    b.tree_band(true).unwrap();
    let initial = a.ids.clone();
    while a.time < 5. - 1e-10 {
        a.step(Input::default()).unwrap();
        b.step(Input::default()).unwrap();
        assert_eq!(digest(&a), digest(&b));
    }
    eprintln!(
        "streaming stable {} steps, {} loaded at start, {} at end, {} total, x {:.4}",
        a.log.len(),
        initial.len(),
        a.ids.len(),
        b.ids.len(),
        a.position().x
    );
    assert!(a.ids != initial && a.ids.len() < b.ids.len() && !a.ids.contains(&initial[0]));
}
fn speed(r: &Runtime) -> f64 {
    let mut m = 0.;
    let mut p = Vec3::ZERO;
    for b in &r.w.bodies {
        m += b.mass;
        p += b.v * b.mass;
    }
    p.norm() / m
}
#[test]
fn floating_origin() {
    compare_origins(false);
}
#[test]
fn floating_origin_gs() {
    // The original carver baseline falls before 1 km. Run all three arms
    // on the 3 km GS fixture as a second, independent shift comparison.
    compare_origins(true);
}
fn compare_origins(race: bool) {
    let fixture = || {
        ramp(
            12.,
            25.,
            Config {
                race,
                ..Default::default()
            },
        )
    };
    let mut a = fixture();
    let mut b = fixture();
    let mut c = fixture();
    // Keep the course entirely Stuben, with both other class grids present.
    for r in [&mut a, &mut b, &mut c] {
        use edge_core::snow::{Snowpack, cover::SnowMap};
        r.w.snow.set_map(
            SnowMap::new(
                [0., 0.],
                4.,
                1,
                1,
                vec![0],
                vec![Snowpack::new_snow_10(), Snowpack::hard_piste()],
            ),
            12f64.to_radians(),
        );
    }
    // Manually call the same core shift at its normal trigger to bracket
    // the coordinate change itself with exact pre- and post-shift checks.
    for r in [&mut a, &mut b, &mut c] {
        r.w.recentre = None;
    }
    // One representable increment per world-space x, following settle.
    // The start anchor is 0, so perturbing the anchor alone would vanish.
    for body in &mut c.w.bodies {
        body.x.x = body.x.x.next_up();
        body.reset_history();
    }
    for u in &c.units {
        c.w.system_mut::<ColumnContact>(u.contact).reset_history();
    }
    // Sample all three trajectories at the baseline's committed times.
    // An ulp perturbation can change which h is legal. Interpolation is
    // strictly for comparison, never a step or an input to the solver.
    let mut gaps = [0_f64; 2];
    let mut count = 0;
    let mut prior = [vec![], vec![]];
    let mut times = [0.; 2];
    let mut last_speed = [0.; 2];
    let mut end = [0.; 2];
    let mut incomplete = [false; 2];
    while b.position().x < 1000. {
        assert!(b.time < 100.);
        if let Err(e) = b.step(Input::default()) {
            panic!(
                "baseline at x={} gaps={gaps:?}, speeds {:?}: {e}",
                b.position().x,
                [end[0], speed(&b), end[1]]
            );
        }
        for (k, r) in [&mut a, &mut c].into_iter().enumerate() {
            if incomplete[k] {
                continue;
            }
            while r.time < b.time {
                prior[k].clear();
                prior[k].extend(r.w.bodies.iter().map(|q| q.x + r.w.origin));
                times[k] = r.time;
                last_speed[k] = speed(r);
                if let Err(e) = r.step(Input::default()) {
                    eprintln!(
                        "arm {k} at x={} speed={} gaps={gaps:?}: {e}",
                        r.position().x,
                        speed(r)
                    );
                    incomplete[k] = true;
                    break;
                }
                let p = r.w.mass_centre();
                if k == 0 && p.x.abs().max(p.y.abs()).max(p.z.abs()) > 256. {
                    let before: Vec<_> = r.w.bodies.iter().map(|q| q.x).collect();
                    let d = r.w.shift_origin(p);
                    for k in 0..r.w.snow.classes() {
                        let cell = r.w.snow.columns_of(k as u8).cell();
                        let cells = [d.x, d.y].map(|x| (x / cell).round());
                        eprintln!("grid {k} cell {cell} shift {cells:?}");
                        assert_eq!(cells.map(|v| v * cell), [d.x, d.y]);
                    }
                    count += 1;
                    for (i, (body, old)) in r.w.bodies.iter().zip(before).enumerate() {
                        assert_eq!(
                            (body.x + d).to_array(),
                            old.to_array(),
                            "shift {count} body {i}"
                        );
                        if count == 1 {
                            assert_eq!(r.time, b.time);
                            assert_eq!(
                                (body.x + r.w.origin).to_array(),
                                b.w.bodies[i].x.to_array()
                            );
                        }
                    }
                    eprintln!(
                        "shift {count} at {:.5} all {} positions exact",
                        r.position().x,
                        r.w.bodies.len()
                    );
                }
            }
            if incomplete[k] {
                continue;
            }
            let t = (b.time - times[k]) / (r.time - times[k]);
            assert!((0.0..=1.).contains(&t));
            for ((x, y), old) in r.w.bodies.iter().zip(&b.w.bodies).zip(&prior[k]) {
                let pos = x.x + r.w.origin;
                let at = if t == 1. {
                    pos
                } else {
                    *old + (pos - *old) * t
                };
                gaps[k] = gaps[k].max((at - y.x).norm());
            }
            end[k] = last_speed[k] * (1. - t) + speed(r) * t;
        }
    }
    counts(&a);
    counts(&b);
    counts(&c);
    let speeds = [end[0], speed(&b), end[1]];
    eprintln!(
        "1km shifts {count} max shifted,perturbed {gaps:?} speeds shifted,base,perturbed {speeds:?} incomplete={incomplete:?}"
    );
    assert!(
        !incomplete.contains(&true)
            && count > 0
            && gaps[0] <= 10. * gaps[1]
            && (speeds[0] / speeds[1] - 1.).abs() <= 0.001
    );
}
fn circle(p: [Vec3; 3]) -> f64 {
    let [a, b, c] = p;
    let u = b - a;
    let v = c - a;
    u.norm() * v.norm() * (v - u).norm() / (2. * u.cross(v).norm())
}
#[test]
fn tolerance() {
    let mut pass = true;
    let skier_position = |r: &Runtime| {
        let b = &r.w.bodies[r.units[0].leg(&r.w).b];
        (b.x * b.mass + r.plate(0).x * r.plate(0).mass + r.plate(1).x * r.plate(1).mass)
            * (1. / 80.)
            + r.w.origin
    };
    for stop in [false, true] {
        let mut baseline = None::<[f64; 3]>;
        let mut tape = Vec::<(Input, Vec<f64>)>::new();
        let mut reference = None;
        let mut initial = None;
        // Identical strict settlement. Vary tolerance or B.x alone at launch. The strict forced
        // control verifies the BDF history at every recorded split.
        for label in ["reference", "check", "game", "ulp"] {
            let mut r = flat(15., false);
            let hash = digest(&r);
            assert_eq!(*initial.get_or_insert(hash), hash);
            if label == "game" {
                r.w.newton = NewtonSettings::game();
            }
            if label == "ulp" {
                let id = r.units[0].leg(&r.w).b;
                let x = &mut r.w.bodies[id].x.x;
                eprintln!("B.x {} -> {}", *x, x.next_up());
                *x = x.next_up();
            }
            r.count_work();
            let mut path = [Vec3::ZERO; 3];
            let mut k = 0;
            let mut distance = 0.;
            let mut speed = 15.;
            let mut hit = None;
            let mut seq = 0u64;
            let mut longest = 0f64;
            let mut checkpoint = 2.;
            let mut both = None;
            let mut reached = None;
            loop {
                let i = r.log.len();
                let cmd = if label == "reference" {
                    // Add two seconds past the reference threshold so a later
                    // trial crossing still has an identical step schedule.
                    if r.time >= (if stop { 30. } else { 4. }) - 1e-10
                        || hit.is_some_and(|(_, t): (f64, f64)| r.time >= t + 2.)
                    {
                        break;
                    }
                    if stop {
                        input(if r.time < 0.45 { 0. } else { 35. }, 1.)
                    } else {
                        input(35., 0.)
                    }
                } else {
                    if i == tape.len() {
                        break;
                    }
                    r.forced = Some(tape[i].1.clone());
                    tape[i].0
                };
                let prev = skier_position(&r);
                if let Err(e) = r.step(cmd) {
                    eprintln!("FAIL {label} stop={stop} i={i} t={} {e}", r.time);
                    pass = false;
                    break;
                }
                if label == "reference" {
                    tape.push((cmd, r.leaves().to_vec()));
                } else {
                    assert_eq!(r.leaves(), tape[i].1);
                }
                let p = skier_position(&r);
                distance += (p - prev).norm();
                if k < 3 && r.time >= (k + 1) as f64 {
                    path[k] = p;
                    k += 1;
                }
                speed = r.skier_speed();
                let sep = (r.plate(0).x - r.plate(1).x).norm();
                longest = longest.max(sep);
                let v = [r.plate(0).v.norm(), r.plate(1).v.norm()];
                if stop && r.paired_stop() && hit.is_none() {
                    hit = Some((distance, r.time));
                    reached = Some((r.log.len(), r.retries, r.work().unwrap().0, v, sep));
                }
                if stop && v.iter().all(|s| *s < 0.5) && both.is_none() {
                    both = Some((distance, r.time));
                }
                if r.time >= checkpoint - 1e-10 {
                    eprintln!(
                        "{label} t={} speed={speed} speeds={v:?} dist={distance} separation={sep}",
                        r.time
                    );
                    checkpoint += 2.;
                }
                seq = seq.rotate_left(7) ^ digest(&r);
            }
            let (its, _) = r.work().unwrap();
            let radius = if k == 3 { circle(path) } else { 0. };
            eprintln!(
                "tol={label} stop={stop} t={:.10} speed={speed:.17} s={distance:.17} hit={hit:?} radius={radius:.17} iterations={its} trace={seq:016x}",
                r.time
            );
            counts(&r);
            eprintln!(
                "max separation {longest}, threshold (steps,extra,iterations,speeds,gap) {reached:?}, both under 0.5 {both:?}"
            );
            let metrics = [speed, radius, hit.map_or(f64::NAN, |v| v.0)];
            if label == "reference" {
                baseline = Some(metrics);
            }
            if label == "game" || label == "ulp" {
                let reference = baseline.unwrap();
                let error = |i: usize| (metrics[i] / reference[i] - 1.).abs();
                let qualifies = if stop {
                    error(2) <= 0.01
                } else {
                    error(0) <= 0.001 && error(1) <= 0.001
                };
                eprintln!("stop={stop} historical 6c comparison {qualifies}");
            }
            if stop && hit.is_none() {
                pass = false;
            }
            if label == "reference" {
                reference = Some(seq);
            }
            if label == "check" {
                assert_eq!(
                    Some(seq),
                    reference,
                    "failed to reproduce strict trajectory"
                );
            }
        }
    }
    assert!(pass);
}
#[test]
fn memory_3km() {
    let mut r = ramp(
        12.,
        25.,
        Config {
            race: true,
            ..Default::default()
        },
    );
    let mut last = 0.;
    let mut shifts = 0;
    let mut origin = r.w.origin;
    let mut peak = 0;
    let mut next = 0.;
    while r.position().x < 3000. {
        assert!(r.time < 300.);
        let n = r.w.snow.columns.tile_count();
        peak = peak.max(n);
        if r.position().x >= next {
            eprintln!(
                "memory x={:.1} t={:.2} tiles={n} peak={peak} disturbed={}",
                r.position().x,
                r.time,
                r.w.snow.columns.disturbed()
            );
            next += 250.;
        }
        r.step(Input::default()).unwrap_or_else(|e| {
            counts(&r);
            panic!(
                "at x={} {} m past shift {shifts} tiles={n} peak={peak}: {e}",
                r.position().x,
                r.position().x - last
            )
        });
        if origin.to_array() != r.w.origin.to_array() {
            origin = r.w.origin;
            last = r.position().x;
            shifts += 1;
            eprintln!("shift {shifts} x={last}");
        }
    }
    counts(&r);
    eprintln!(
        "memory 3000m t={} tiles={} peak={peak} shifts={shifts}",
        r.time,
        r.w.snow.columns.tile_count()
    );
}
