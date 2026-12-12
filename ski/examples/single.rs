//! cargo run --release -p edge-ski --example single -- direct turns 8 6
use edge_ski::single::{Mode, Single};
use edge_core::math::det;

fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().collect();
    let arg = |i, default| args.get(i).map(String::as_str).unwrap_or(default);
    let mode = match arg(1,"direct") {
        "free" => Mode::Free, "direct" => Mode::Direct, "pads" => Mode::Pads,
        _ => return Err("expected free, direct or pads".into()),
    };
    let speed = arg(3,"8").parse::<f64>().map_err(|_| "speed")?;
    let grade = arg(4,"6").parse::<f64>().map_err(|_| "slope")?;
    let script = arg(2,"turns");
    let tilt = if script == "release" {15_f64.to_radians()} else {0.0};
    let drag = arg(5,"0").parse::<f64>().map_err(|_| "yaw drag")?;
    if !(0.0..90.0).contains(&grade) || !speed.is_finite() || speed < 0.0 || !drag.is_finite() || drag < 0.0 {
        return Err("expected slope in [0,90) and nonnegative speed and drag".into());
    }
    let mut sim = Single::with_edge(mode, grade.to_radians(), speed, tilt);
    sim.yaw_drag = drag;
    println!("t,stick,trigger,target_deg,edge_deg,roll_Nm,yaw_Nm,load_N,speed,course_deg,slip_deg,x,y");
    let steps = if script == "linked" {4600} else {1500};
    for i in 0..steps {
        let (stick,trigger) = match script {
            "turns" => (match i { 150..550 => 0.6, 550..1050 => -0.6, _ => 0.0 },0.0),
            "pivot" => (if i >= 550 {0.6} else {0.0}, if i >= 150 {1.0} else {0.0}),
            "linked" => (match i {150..4150 if (i - 150) / 400 % 2 == 0 => 0.6, 150..4150 => -0.6, _ => 0.0},0.0),
            "glide" | "release" => (0.0,0.0),
            _ => return Err("expected glide, release, turns, linked or pivot".into()),
        };
        sim.step(stick,trigger)?;
        let [target,edge,roll,yaw] = sim.read();
        let b = &sim.rig.world.bodies[sim.rig.carriage];
        let load: f64 = sim.rig.contact().reports().iter().map(|r| r.load).sum();
        println!("{:.3},{stick},{trigger},{:.3},{:.3},{roll:.3},{yaw:.3},{load:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
            sim.rig.world.t,target.to_degrees(),edge.to_degrees(),b.v.norm(),det::atan2(b.v.y,b.v.x).to_degrees(),sim.slip().to_degrees(),b.x.x,b.x.y);
        if !edge.is_finite() || edge.abs() > 85_f64.to_radians() {return Err("rolled over".into());}
    }
    Ok(())
}
