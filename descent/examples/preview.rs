//! Read-only presentation sample. 25 Hz output using simulation time at either physics rate.
use edge_descent::Run;
fn main() {
    let mut run = Run::start().unwrap();
    print!("seconds,heading_deg");
    for i in 0..15 { print!(",x{i},y{i},z{i},tilt{i}"); }
    println!();
    for frame in 0..125 {
        let edge = match frame { 0..=54 => 0., 55..=84 => 1., _ => -1. };
        let target = (frame+1) as f64/25.;
        while run.frame[0] + 1e-9 < target {
            run.tick(1, edge, 0., 0.).unwrap();
            assert_eq!(run.frame[27], 0.);
        }
        let f = run.frame;
        assert!((f[0] - (frame+1) as f64/25.).abs() < 0.000667);
        print!("{},{}", f[0], f[9]+f[10]);
        for x in &f[37..] { print!(",{x}"); }
        println!();
    }
}
