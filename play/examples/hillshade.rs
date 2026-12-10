//! Writes a hillshade of the mountain for SEED as a PGM (stdout), with
//! slopes over 45° dark: a look at the generator without the client.
use edge_play::terrain::{SPACING, generate};

fn main() {
    let seed = std::env::var("SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
    let run = generate(seed, 0);
    let f = &run.field;
    let (nx, ny) = (f.nx, f.ny);
    let mut out = format!("P2\n{ny} {nx}\n255\n");
    let sun = [0.3f64, 0.78, 0.42];
    for i in 0..nx {
        for j in 0..ny {
            let (gx, gy) = f.gradient(i as f64 * SPACING, j as f64 * SPACING);
            let n = [-gx, -gy, 1.0];
            let l = (n[0] * n[0] + n[1] * n[1] + 1.0).sqrt();
            let mut v = ((n[0] * sun[0] + n[1] * sun[1] + n[2] * sun[2]) / l).max(0.0) * 230.0;
            if (gx * gx + gy * gy).sqrt() > 1.0 {
                v *= 0.35;
            }
            out += &format!("{} ", v as u8);
        }
        out.push('\n');
    }
    print!("{out}");
}
