// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
use edge_core::snow::Snowpack;
use edge_sim::{Config, Input, Runtime, Start};
fn run() -> Result<(), String> {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    if args.len() != 3 {
        return Err(
            "usage: cost stuben|new_snow_10 glide|carve35|carve55|stop|mirror|across|band seconds"
                .into(),
        );
    }
    let pack = match &*args[0] {
        "stuben" => edge_world::palette::stuben(),
        "new_snow_10" => Snowpack::new_snow_10(),
        _ => return Err("unknown surface".into()),
    };
    let duration: f64 = args[2].parse().map_err(|_| "invalid duration")?;
    if !duration.is_finite() || duration <= 0. {
        return Err("expected a positive duration".into());
    }
    let config = Config::default();
    let mut r = if args[1] == "across" {
        Runtime::across(pack, config)?
    } else {
        Runtime::flat(
            pack,
            config,
            Start {
                speed: 15.,
                ..Default::default()
            },
        )?
    };
    if args[1] == "band" {
        r.tree_band(false)?;
    }
    let start_stats = edge_core::stats::snapshot();
    let mut peak = 0.0f64;
    let mut outcome = Ok(());
    let now = std::time::Instant::now();
    while r.time < duration - 1e-10 {
        let (edge, rotary) = match &*args[1] {
            "carve35" => (35. / 62., 0.),
            "carve55" => (55. / 62., 0.),
            "stop" => (if r.time < 0.45 { 0. } else { 35. / 62. }, 1.),
            "across" => (30. / 62., 0.),
            "mirror" => (if r.time < 0.45 { 0. } else { -35. / 62. }, -1.),
            "glide" | "band" => (0., 0.),
            _ => return Err("unknown case".into()),
        };
        if let Err(e) = r.step(Input {
            edge,
            rotary,
            stance: 0.,
        }) {
            outcome = Err(format!(
                "{} steps {}s peak yaw {}deg {e}",
                r.log.len(),
                r.time,
                peak.to_degrees()
            ));
            break;
        }
        peak = peak.max(r.yaw(0).abs()).max(r.yaw(1).abs());
    }
    if r.log.is_empty() {
        return outcome;
    }
    let secs = now.elapsed().as_secs_f64();
    println!(
        "{},{},{},{:.6},{},{:.6},{:.6},{:.6},{},{},{:.4},{:.4},{},{:.4},{}",
        args[0],
        args[1],
        std::env::var("EDGE_THREADS").unwrap_or_else(|_| "auto".to_owned()),
        r.time,
        r.log.len(),
        secs,
        1000. * secs / r.log.len() as f64,
        secs / r.time,
        r.iterations,
        r.retries,
        r.plate(0).v.norm(),
        r.position().x,
        r.w.snow.columns.tile_count(),
        peak.to_degrees(),
        if outcome.is_ok() {
            "complete"
        } else {
            "partial"
        }
    );
    if std::env::var_os("POOLSTAT").is_some() {
        let stats = edge_core::stats::snapshot().since(&start_stats);
        let factor = 1e-6 / r.log.len() as f64;
        for (i, n) in edge_core::stats::PHASES.iter().enumerate() {
            println!(
                "{n} {:.6} ms/step serial {:.6} task {:.6} sim16 {:.6}",
                stats.phase_ns[i] as f64 * factor,
                stats.phase_serial_ns[i] as f64 * factor,
                stats.phase_task_ns[i][0] as f64 * factor,
                stats.phase_sim16_ns[i] as f64 * factor
            );
        }
        for (name, n) in edge_core::stats::COUNTS.iter().zip(stats.counts) {
            println!("{} {:.1}/step", name, n as f64 / r.log.len() as f64);
        }
        println!(
            "pool_ms={} task_ms={}",
            stats.pool_run_ns as f64 * factor,
            stats.pool_task_ns as f64 * factor
        );
    }
    outcome
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1)
    }
}
