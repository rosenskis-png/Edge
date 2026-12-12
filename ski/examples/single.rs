//! single direct turns 8 6 servo [rigid,pair,fine,tight,cold,traverse,nospring,pitch]
use edge_ski::single::{Config, HEADER, Mode, Single, Yaw};

fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().collect();
    let arg = |i, default| args.get(i).map(String::as_str).unwrap_or(default);
    let mode = match arg(1, "direct") {
        "direct" => Mode::Direct,
        "pads" => Mode::Pads,
        "free" => Mode::Free,
        _ => return Err("invalid roll mode".into()),
    };
    let yaw = match arg(5, "servo") {
        "servo" => Yaw::Servo,
        "effort" => Yaw::Effort,
        "free" => Yaw::Free,
        _ => return Err("invalid yaw mode".into()),
    };
    let script = arg(2, "turns");
    let speed = arg(3, "8").parse::<f64>().map_err(|_| "speed")?;
    let grade = arg(4, "6").parse::<f64>().map_err(|_| "grade")?;
    let flags = arg(6, "");
    let has = |k| flags.split(',').any(|x| x == k);
    let cfg = Config {
        mode,
        yaw,
        speed,
        slope: grade.to_radians(),
        traverse: if has("traverse") { 70_f64.to_radians() } else { 0. },
        initial: if script == "release" { 15_f64.to_radians() } else { 0. },
        settle: !has("cold"),
        rigid: has("rigid"),
        pair: has("pair"),
        fine: has("fine"),
        tol: if has("tight") { 1e-6 } else { 1e-3 },
        spring: if has("nospring") { 0. } else { 120. },
        rollers: script == "rollers",
        pitch: if has("pitch") { 15. } else { 0. },
    };
    let mut sim = Single::new(cfg)?;
    if has("instant") {
        sim.drop_target();
    }
    println!("{HEADER},edge_radius");
    let steps = match script {
        "linked" => 4600,
        "release" => 600,
        "rollers" => 2000,
        _ => 1500,
    };
    let mut elapsed = std::time::Duration::ZERO;
    for i in 0..steps {
        let (stick, trigger) = match script {
            "turns" => (
                match i {
                    150..550 => 0.6,
                    550..1050 => -0.6,
                    _ => 0.,
                },
                0.,
            ),
            "linked" => (
                match i {
                    150..4150 if (i - 150) / 400 % 2 == 0 => 0.6,
                    150..4150 => -0.6,
                    _ => 0.,
                },
                0.,
            ),
            "pivot" | "rotate" => (
                if script == "pivot" && i >= 550 { 0.6 } else { 0. },
                if i >= 150 { 1. } else { 0. },
            ),
            "carve" => (if i >= 150 { 1. } else { 0. }, 0.),
            "glide" | "rollers" | "release" => (0., 0.),
            _ => return Err("invalid script".into()),
        };
        let start = std::time::Instant::now();
        let rows = sim.step(stick, trigger)?;
        elapsed += start.elapsed();
        for row in rows {
            let radius = if script == "carve" || script == "linked" {
                sim.edge_radius(row[1] as usize)
            } else {
                f64::NAN
            };
            println!(
                "{},{radius:.8}",
                row.iter().map(|v| format!("{v:.8}")).collect::<Vec<_>>().join(",")
            );
            if !row.iter().all(|x| x.is_finite()) || row[3].abs() > 85. {
                return Err(format!("invalid or rollover at {}", sim.t));
            }
        }
    }
    eprintln!("cost {}", elapsed.as_secs_f64() / sim.t);
    Ok(())
}
