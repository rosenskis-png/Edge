// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
//! Ported invariants and Brief 6 measurements. No imposed kinematics after launch.
use super::*;
use edge_core::body::Wrench;
use edge_core::system::{EvalCtx, ForceSystem};
use edge_world::palette::stuben;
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
fn momentum(r: &Runtime) -> f64 {
    r.w.bodies
        .iter()
        .map(|b| {
            let (p, l) = b.momentum();
            (l + (b.x + r.w.origin).cross(p)).z
        })
        .sum()
}
fn digest(r: &Runtime) -> u64 {
    let mut h = 14695981039346656037u64;
    let mut add = |x: f64| {
        h = (h ^ x.to_bits()).wrapping_mul(1099511628211);
    };
    add(r.time);
    add(r.w.h());
    for b in &r.w.bodies {
        for v in [b.x + r.w.origin, b.v, b.w] {
            for x in v.to_array() {
                add(x)
            }
        }
        for x in [b.q.w, b.q.x, b.q.y, b.q.z] {
            add(x)
        }
    }
    for u in &r.units {
        add(u.target);
        for a in r.w.system::<ColumnContact>(u.contact).reports() {
            add(a.load);
            add(a.max_sinkage);
        }
    }
    h
}
#[test]
fn air_and_momentum() {
    {
        let mut r = flat(8., false);
        let w = &mut r.w;
        let k = r.units[0].mount;
        let m = w.system_mut::<Mount>(k);
        m.target = 0.4;
        m.drive = 45.;
        m.pitch = 15.;
        m.contact = 0.;
        let m = w.system::<Mount>(k);
        let a = w.bodies[m.a].state();
        let mut b = w.bodies[m.b].state();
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
        ok &= (0..2).all(|k| r.edge(k).abs().to_degrees() < 1.);
    }
    assert!(ok);
}
#[test]
fn yaw_stop() {
    let mut ok = true;
    for rotary in [1., -1.] {
        let mut r = flat(15., false);
        let l0 = momentum(&r);
        let mut last = l0;
        let mut snow = 0.;
        let mut other = 0.;
        let mut peak = 0_f64;
        let mut balance = 0_f64;
        while r.time < 3. - 1e-10 {
            if let Err(e) = r.step(input(0., rotary)) {
                eprintln!("rotary {rotary} failed: {e}");
                ok = false;
                break;
            }
            last = momentum(&r);
            for (j, u) in r.units.iter().enumerate() {
                peak = peak.max(r.yaw(j).abs().to_degrees());
                let m = r.w.system::<Mount>(u.mount);
                let a = r.w.bodies[m.a].state();
                let b = r.w.bodies[m.b].state();
                let mut out = [Wrench::zero(); 2];
                m.eval_f64(
                    0,
                    &EvalCtx {
                        h: r.w.h(),
                        t: r.w.t,
                        snow: &r.w.snow,
                    },
                    &[a, b],
                    &mut out,
                );
                let pair = out[0].t + out[1].t + (b.x - a.x).cross(out[1].f);
                let drag = b.v * (-0.115 * (b.v.norm2() + 1e-6).sqrt());
                other += (pair + (b.x + r.w.origin).cross(drag)).z * r.w.h();
                for report in r.w.system::<ColumnContact>(u.contact).reports() {
                    snow += (report.centroid + r.w.origin).cross(report.force).z * r.w.h();
                }
                balance = balance.max((out[0].f + out[1].f).norm());
            }
        }
        let change = last - l0;
        eprintln!(
            "rotary {rotary} yaw peak {peak:.8} deg dL {change:.9} centroid snow impulse {snow:.9} other external impulse {other:.9} residual {:.9} Ns m internal force {balance}",
            change - snow - other
        );
        ok &= peak < 95.;
        // A nonzero external impulse on Z invalidates a snow-only balance.
        ok &= other.abs() < 1e-8 && (change - snow).abs() < 1e-6;
    }
    assert!(ok);
}
#[test]
fn step_rule() {
    for linked in [false, true] {
        let mut r = flat(15., false);
        let mut peak = 0_f64;
        let mut ratio = 0_f64;
        while r.time < 2. - 1e-10 {
            let target = if linked && r.time >= 0.75 { -60. } else { 60. };
            r.step(input(target, 0.)).unwrap();
            peak = peak.max(r.edge(0).abs().to_degrees());
            ratio = ratio.max(r.w.h() / r.actual_limit);
            assert!(r.w.h() <= r.actual_limit);
        }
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
#[ignore = "extended rotary stress, see SIM-REVIEW"]
fn replay_stress() {
    mixed_replay(8., 15., 0., 16., 0.055)
}
fn mixed_replay(slope: f64, speed: f64, lead: f64, edge: f64, rot: f64) {
    let mut r = incline(slope, speed);
    let mut trace = vec![];
    while r.time < 20. - 1e-10 {
        let t = (r.time - lead).max(0.);
        let mut cmd = input(edge * det::sin(3. * t), rot * det::sin(t * 2.));
        cmd.stance = 0.15 * det::sin(t * 5.);
        r.step(cmd).unwrap();
        trace.push(digest(&r));
        if trace.len().is_multiple_of(2500) {
            eprintln!("record {}s hash {:016x}", r.time, digest(&r));
        }
    }
    let n = r.log.len();
    let mut replay = incline(slope, speed);
    for (i, (cmd, h)) in r.log.into_iter().enumerate() {
        replay.step(cmd).unwrap();
        assert_eq!(replay.w.h().to_bits(), h.to_bits());
        assert_eq!(trace[i], digest(&replay), "step {i}");
    }
    eprintln!(
        "replay n={n} end={:016x} trace={:016x}",
        trace[n - 1],
        trace
            .iter()
            .copied()
            .fold(0u64, |a, v| a.rotate_left(7) ^ v)
    );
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
#[test]
fn floating_origin() {
    let mut a = incline(12., 25.);
    let mut b = incline(12., 25.);
    b.w.recentre = None;
    let mut gap = 0_f64;
    let mut dv = 0_f64;
    while a.position().x < 1000. {
        if a.time > 100. {
            panic!("did not reach 1 km")
        }
        a.step(Input::default()).unwrap();
        b.step(Input::default()).unwrap();
        for (x, y) in a.w.bodies.iter().zip(&b.w.bodies) {
            gap = gap.max(((x.x + a.w.origin) - (y.x + b.w.origin)).norm());
            dv = dv.max((x.v - y.v).norm());
        }
        if a.log.len().is_multiple_of(2500) {
            eprintln!("origin x={} dx={gap:e} dv={dv:e}", a.position().x);
        }
    }
    eprintln!(
        "1 km peak dx={gap:e} m dv={dv:e} m/s, final CoM gap={} m",
        (a.position() - b.position()).norm()
    );
    assert!(gap < 1e-10 && dv < 1e-8);
}
fn circle(p: [Vec3; 3]) -> f64 {
    let [a, b, c] = p;
    let u = b - a;
    let v = c - a;
    u.norm() * v.norm() * (v - u).norm() / (2. * u.cross(v).norm())
}
#[test]
fn tolerance() {
    let mut ok = true;
    for case in ["carve", "stop", "across"] {
        for play in [false, true] {
            let stop = case != "carve";
            let mut r = if case == "across" {
                match Runtime::across(
                    stuben(),
                    Config {
                        play,
                        ..Config::default()
                    },
                ) {
                    Ok(r) => r,
                    Err(e) => {
                        eprintln!("across play {play} settle failed: {e}");
                        ok = false;
                        continue;
                    }
                }
            } else {
                flat(15., play)
            };
            let mut path = [Vec3::ZERO; 3];
            let mut k = 0;
            let mut dist = 0.;
            let mut speed = 15.;
            while r.time < (if stop { 10. } else { 4. }) - 1e-10 {
                let prev = r.position();
                let cmd = if case == "across" {
                    input(30., 0.)
                } else if stop {
                    input(if r.time < 0.45 { 0. } else { 35. }, 1.)
                } else {
                    input(35., 0.)
                };
                if let Err(e) = r.step(cmd) {
                    eprintln!("{case} play {play} failed: {e}");
                    ok = false;
                    break;
                }
                let p = r.position();
                dist += (p - prev).norm();
                if k < 3 && r.time >= (k + 1) as f64 {
                    path[k] = p;
                    k += 1;
                }
                speed = (r.plate(0).v + r.plate(1).v).norm() * 0.5;
                if stop && speed < 0.5 {
                    break;
                }
            }
            eprintln!(
                "{case} play {play} duration {:.5} speed {speed:.7} distance {dist:.7} radius {:.7} stopped {}",
                r.time,
                if k == 3 { circle(path) } else { f64::NAN },
                speed < 0.5
            );
            ok &= !stop || speed < 0.5;
        }
    }
    assert!(ok);
}
#[test]
fn memory_3km() {
    memory(20., 35., Config::default());
}
#[test]
#[ignore = "additional long run on a gentler slope"]
fn memory_12_deg() {
    memory(12., 25., Config::default())
}
#[test]
#[ignore = "GS distance diagnostic on 12 degree slope"]
fn memory_gs() {
    memory(
        12.,
        25.,
        Config {
            race: true,
            ..Default::default()
        },
    )
}
#[test]
#[ignore = "long GS tolerance comparison"]
fn memory_gs_play() {
    memory(
        12.,
        25.,
        Config {
            race: true,
            play: true,
            ..Default::default()
        },
    )
}
#[test]
#[ignore = "GS on the 15 degree glide slope"]
fn memory_gs_15() {
    memory(
        15.,
        25.,
        Config {
            race: true,
            ..Default::default()
        },
    )
}
#[test]
#[ignore = "symmetric straight descent control for memory accounting"]
fn memory_symmetric() {
    // Reproduce the 12 degree GS descent on the nearest constant incline
    // that puts both ski axes on cell boundaries. Change the terrain only,
    // never plan_cell, station spacing, h, input or Newton settings.
    let nominal = 12_f64.to_radians();
    let half_stance = 0.11;
    let count = (half_stance / stuben().plan_cell(nominal)).round();
    let angle = det::acos(half_stance / (count * stuben().column_cell()));
    eprintln!("incline {} deg cells {}", angle.to_degrees(), count);
    memory(
        angle.to_degrees(),
        25.,
        Config {
            race: true,
            ..Default::default()
        },
    )
}
#[test]
#[ignore = "origin-off control for the 12 degree GS distance test"]
fn memory_gs_reference() {
    // The shifted 12 degree GS case failed at 2560.7 m. Compare the
    // identical launch with an absolute origin, as for floating_origin.
    let mut r = ramp(
        12.,
        25.,
        Config {
            race: true,
            ..Default::default()
        },
    );
    r.w.recentre = None;
    measure_tiles(r);
}
fn memory(angle: f64, speed: f64, config: Config) {
    measure_tiles(ramp(angle, speed, config));
}
fn measure_tiles(mut r: Runtime) {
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
        r.step(Input::default())
            .unwrap_or_else(|e| panic!("at x={} tiles={n} peak={peak}: {e}", r.position().x));
    }
    eprintln!(
        "memory 3000m t={} tiles={} peak={peak}",
        r.time,
        r.w.snow.columns.tile_count()
    );
}
