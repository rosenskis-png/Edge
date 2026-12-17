//! Continuous snow (decision 0030, stage A): what a law per element costs,
//! and whether the family is continuous where the sliders meet its edges.
//!
//! - **Cost:** the time to sample the state fields, to build a state's law
//!   cold (a new top density: the envelope's 145-entry table), from a
//!   neighbour's (same density, new H_V or depth: the table shared), and to
//!   keep it (the same state bit for bit), against 0028's scaled top
//!   (`Snowpack::at_depth`) and the band rule.
//! - **D → 0:** the virgin pressure at a few sinkages with the top 0 and
//!   1 nm deep, over the density slider's range: the jump the envelope's
//!   onset leaves.
//! - **The reload switch:** k_e of `new_snow_on` and of a state's law as the
//!   base's H_V passes 3·10⁸ Pa/m.
//!
//! Usage: statelaw (single-threaded; a timing job, run alone).
use edge_core::snow::state::{self, Field, State, StateFields, firmness_of};
use edge_core::snow::{HeightField, NEW_SNOW_KE, Snow, Snowpack, Terrain};
use std::hint::black_box;
use std::time::Instant;

fn time(name: &str, n: usize, mut f: impl FnMut(usize)) {
    let t0 = Instant::now();
    for i in 0..n {
        f(i);
    }
    println!("  {name:<58} {:>9.3} µs", t0.elapsed().as_secs_f64() * 1e6 / n as f64);
}

fn main() {
    let stuben = Snowpack::mossner("Stuben", 0.670e9);
    let s = |hv: f64, d: f64, rho: f64| State { hv, depth: d, density: rho, mu_base: 0.04, mu_top: 0.06 };
    let n = 20_000;
    println!("Cost per call (one thread):");
    time("sample the five fields (a ramp, 0.5 m grid)", n * 10, |i| {
        thread_local! {
            static F: StateFields = {
                let (nx, ny) = (321, 101);
                let ramp = |a: f64, b: f64| Field::new([0.0, 0.0], std::sync::Arc::new(HeightField::new(nx, ny, 0.5, (0..nx * ny).map(|k| a + (b - a) * ((k % nx) as f64 / nx as f64)).collect())));
                StateFields::new(ramp(firmness_of(0.2e9), firmness_of(5e9)), ramp(0.0, 0.1), ramp(80.0, 300.0), ramp(0.03, 0.05), ramp(0.05, 0.07))
            };
        }
        F.with(|f| black_box(f.at(black_box(30.0 + 1e-4 * i as f64), 20.0)));
    });
    time("build cold: a new top density (table of 145)", n, |i| {
        black_box(state::law(&s(0.67e9, 0.05, 100.0 + 1e-9 * i as f64), &stuben, None));
    });
    let a = s(0.67e9, 0.05, 100.0);
    let la = state::law(&a, &stuben, None);
    time("from a neighbour: same density, new H_V and depth", n, |i| {
        black_box(state::law(&s(0.67e9 + i as f64, 0.05 + 1e-9 * i as f64, 100.0), &stuben, Some((&a, &la))));
    });
    time("from a neighbour: same density and H_V, new depth", n, |i| {
        black_box(state::law(&s(0.67e9, 0.05 + 1e-9 * i as f64, 100.0), &stuben, Some((&a, &la))));
    });
    time("kept: the same state bit for bit", n, |_| {
        black_box(state::law(black_box(&a), &stuben, Some((&a, &la))));
    });
    time("the base alone (D = 0)", n, |i| {
        black_box(state::law(&s(0.67e9 + i as f64, 0.0, 100.0), &stuben, None));
    });
    let top = Snowpack::new_snow_over("top", &stuben, 100.0, 0.10);
    time("0028's scaled top (Snowpack::at_depth)", n, |i| {
        black_box(top.at_depth(0.05 + 1e-9 * i as f64));
    });
    let mut snow = Snow::new(Terrain::flat(0.0), stuben.clone());
    snow.columns = edge_core::snow::Columns::new(stuben.plan_cell(0.0));
    snow.set_state(StateFields::uniform(a), 0.0);
    time("the band rule (closed-form cell)", n, |_| {
        black_box(snow.band_of(black_box(&la)));
    });
    time("the cell by bisection (Snowpack::column_cell)", n / 20, |_| {
        black_box(black_box(&la).column_cell());
    });

    println!("\nD → 0: virgin pressure (kPa) at sinkage δ, top 0 and 1 nm deep, base Stuben (0.67 N/mm³); onset σ_b(ρ₀):");
    println!("  {:>6} {:>9} {:>9}   {:>22} {:>22} {:>22}", "ρ₀", "σ_b kPa", "ρ* kg/m³", "δ = 5 µm", "δ = 20 µm", "δ = 100 µm");
    for rho in [50.0, 100.0, 200.0, 250.0, 280.0, 300.0, 310.0] {
        let zero = state::law(&s(0.67e9, 0.0, rho), &stuben, None);
        let tiny = state::law(&s(0.67e9, 1e-9, rho), &stuben, None);
        let cells: Vec<String> = [5e-6, 20e-6, 100e-6].iter().map(|&d| format!("{:>8.2} → {:>8.2}", zero.virgin_f64(d) * 1e-3, tiny.virgin_f64(d) * 1e-3)).collect();
        println!("  {rho:>6.0} {:>9.3} {:>9.0}   {}", tiny.onset * 1e-3, tiny.front_density(), cells.join("   "));
    }
    println!("  The densest top a state holds: {:.1} kg/m³ (state::density_max). Beyond it the onset alone would be:", state::density_max());
    for rho in [400.0, 450.0, 490.0] {
        println!("    ρ₀ {rho:.0}: σ_b {:.1} kPa", edge_core::snow::AG_SIGMA * edge_core::math::det::exp(edge_core::snow::AG_RATE * (rho - edge_core::snow::AG_RHO)) * 1e-3);
    }
    println!("  Sinkage (µm) under 10 kPa and 30 kPa, top 0 → 1 nm:");
    for rho in [100.0, 200.0, 300.0] {
        let zero = state::law(&s(0.67e9, 0.0, rho), &stuben, None);
        let tiny = state::law(&s(0.67e9, 1e-9, rho), &stuben, None);
        let soft0 = state::law(&s(0.04e9, 0.0, rho), &stuben, None);
        let soft1 = state::law(&s(0.04e9, 1e-9, rho), &stuben, None);
        println!("    ρ₀ {rho:>3.0}: Stuben {:.2} → {:.2} and {:.2} → {:.2}; soft 0.04 N/mm³ {:.1} → {:.1} and {:.1} → {:.1}", zero.depth_to(1e4) * 1e6, tiny.depth_to(1e4) * 1e6, zero.depth_to(3e4) * 1e6, tiny.depth_to(3e4) * 1e6, soft0.depth_to(1e4) * 1e6, soft1.depth_to(1e4) * 1e6, soft0.depth_to(3e4) * 1e6, soft1.depth_to(3e4) * 1e6);
    }

    println!("\nThe reload switch: k_e (Pa/m) as the base's slope passes 3·10⁸ Pa/m");
    for f in [0.5, 0.99, 1.01, 2.0] {
        let hv = f * NEW_SNOW_KE;
        let on = Snowpack::new_snow_on("x", 100.0, 0.10, hv);
        let st = state::law(&s(hv, 0.10, 100.0), &stuben, None);
        println!("  base {:.3e}: new_snow_on {:.3e}, state's law {:.3e}", hv, on.ke, st.ke);
    }
}
