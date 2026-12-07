//! Structural checks of the discretized ski against beam theory.

use crate::linalg::{backward_t, cholesky, forward, sym_eigen};
use crate::{Check, Criterion};
use edge_core::body::Motion;
use edge_core::joint::{PointLoad, PointLoads};
use edge_core::math::{Mat3, Vec3, det};
use edge_core::ski::{Discretization, Placement, SkiDesign, SkiModel, SkiProfile, preset, uniform_test_beam};
use edge_core::world::World;

const TAU: f64 = 2.0 * core::f64::consts::PI;

fn identity_placement() -> Placement {
    Placement { origin: Vec3::ZERO, rot: Mat3::identity() }
}

/// Uniform beam used for closed-form comparisons: 1.6 m × 80 mm × 14 mm.
pub fn test_beam() -> SkiDesign {
    uniform_test_beam(1.6, 0.08, 0.014)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TipLoad {
    /// Force (N) normal to the base at the tip, beam clamped at the tail.
    Flap(f64),
    /// Force (N) across the ski at the tip.
    Edge(f64),
    /// Torque (N·m) about the ski axis at the tip.
    Torsion(f64),
}

/// Static cantilever: clamp node 0, load the tip node's neutral point.
/// Returns the tip displacement along the load (m) or twist (rad).
pub fn cantilever(design: &SkiDesign, disc: Discretization, load: TipLoad) -> f64 {
    let mut w = World::new(1e-3);
    w.gravity = Vec3::ZERO;
    let m = SkiModel::build(&mut w, SkiProfile::new(design.clone()), disc, identity_placement(), None);
    let root = m.bodies[0];
    w.bodies[root].motion = Motion::Fixed;
    w.invalidate_topology();
    let tip = *m.bodies.last().expect("nodes");
    let local = *m.node_point.last().expect("nodes");
    let (force, torque) = match load {
        TipLoad::Flap(p) => (Vec3::new(0.0, 0.0, p), Vec3::ZERO),
        TipLoad::Edge(p) => (Vec3::new(0.0, p, 0.0), Vec3::ZERO),
        TipLoad::Torsion(t) => (Vec3::ZERO, Vec3::new(t, 0.0, 0.0)),
    };
    w.add_system(Box::new(PointLoads::new("tip load", vec![PointLoad { body: tip, local, force, torque }])));
    let p0 = w.bodies[tip].point(local);
    let q0 = w.bodies[tip].q;
    w.solve_static(1e-14, 20).expect("static solve");
    let d = w.bodies[tip].point(local) - p0;
    match load {
        TipLoad::Flap(_) => d.z,
        TipLoad::Edge(_) => d.y,
        TipLoad::Torsion(_) => (w.bodies[tip].q * q0.conj()).log().x,
    }
}

/// Reference cantilever response from the continuum by the unit-load method
/// (exact for small deflections, including the curved rest shape for flap
/// loads): δ = ∫ (M m/EI + N n/EA + V v/κGA) ds_arc.
pub fn cantilever_reference(design: &SkiDesign, load: TipLoad) -> f64 {
    let p = SkiProfile::new(design.clone());
    let l = p.length();
    match load {
        TipLoad::Flap(f) => p.integrate(0.0, l, |s| {
            let sec = p.section(s);
            let m = p.neutral_slope(s);
            let n2 = 1.0 + m * m;
            let (sin2, cos2) = (m * m / n2, 1.0 / n2);
            f * ((l - s) * (l - s) / sec.ei_flap + sin2 / sec.ea + cos2 / sec.ga_flap) * p.arc_factor(s)
        }),
        TipLoad::Edge(f) => p.integrate(0.0, l, |s| {
            let sec = p.section(s);
            f * ((l - s) * (l - s) / sec.ei_edge + 1.0 / sec.ga_edge)
        }),
        // A torque about the chord axis is torsion where the ski is level
        // and partly edgewise bending where the rest shape is tilted
        // (shovel, kick): T·cosα twists, T·sinα bends about the local z.
        TipLoad::Torsion(t) => p.integrate(0.0, l, |s| {
            let sec = p.section(s);
            let m = p.neutral_slope(s);
            let n2 = 1.0 + m * m;
            t * (1.0 / (n2 * sec.gj) + m * m / (n2 * sec.ei_edge)) * p.arc_factor(s)
        }),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    Rigid,
    Flap,
    Edge,
    Torsion,
    Axial,
}

#[derive(Clone, Debug)]
pub struct Mode {
    pub freq: f64,
    pub family: Family,
    /// Mode shape: (δx, δθ) per dynamic body, world frame.
    pub shape: Vec<f64>,
}

/// Free-free modal analysis of a world (linearized at its current state).
pub fn modal(w: &mut World) -> Vec<Mode> {
    let (bov, mut k) = w.stiffness_dense();
    let n = k.len();
    let scale = k.iter().flatten().fold(0.0f64, |m, x| m.max(x.abs()));
    let mut asym: f64 = 0.0;
    for i in 0..n {
        for j in 0..i {
            asym = asym.max((k[i][j] - k[j][i]).abs());
            let s = 0.5 * (k[i][j] + k[j][i]);
            k[i][j] = s;
            k[j][i] = s;
        }
    }
    assert!(asym <= 1e-8 * scale, "stiffness at rest must be symmetric (asymmetry {asym:e} of {scale:e})");
    // Block-diagonal mass and its Cholesky factor.
    let mut lmat = vec![vec![0.0; n]; n];
    let mut mass_diag = Vec::with_capacity(bov.len());
    for (v, &b) in bov.iter().enumerate() {
        let body = &w.bodies[b];
        let iw = body.world_inertia();
        let mut mb = vec![vec![0.0; 6]; 6];
        for i in 0..3 {
            mb[i][i] = body.mass;
            for j in 0..3 {
                mb[3 + i][3 + j] = iw.m[i][j];
            }
        }
        let lb = cholesky(&mb);
        for i in 0..6 {
            for j in 0..6 {
                lmat[6 * v + i][6 * v + j] = lb[i][j];
            }
        }
        mass_diag.push((body.mass, iw));
    }
    // A = L⁻¹ K L⁻ᵀ.
    let mut bcols: Vec<Vec<f64>> = (0..n).map(|j| (0..n).map(|i| k[i][j]).collect()).collect();
    for c in bcols.iter_mut() {
        forward(&lmat, c);
    }
    // bcols[j] = column j of L⁻¹K; A = L⁻¹ (L⁻¹K)ᵀ: columns of (L⁻¹K)ᵀ are rows of L⁻¹K.
    let mut acols: Vec<Vec<f64>> = (0..n).map(|j| (0..n).map(|i| bcols[i][j]).collect()).collect();
    for c in acols.iter_mut() {
        forward(&lmat, c);
    }
    let a: Vec<Vec<f64>> = (0..n).map(|i| (0..n).map(|j| 0.5 * (acols[j][i] + acols[i][j])).collect()).collect();
    let (vals, vecs) = sym_eigen(&a);
    let mut modes = Vec::with_capacity(n);
    for (m, &lam) in vals.iter().enumerate() {
        let mut y: Vec<f64> = (0..n).map(|i| vecs[i][m]).collect();
        backward_t(&lmat, &mut y);
        let freq = lam.max(0.0).sqrt() / TAU;
        // Kinetic-energy share per direction (world axes; the ski lies along x).
        let mut e = [0.0; 6];
        for (v, (mass, iw)) in mass_diag.iter().enumerate() {
            for d in 0..3 {
                e[d] += mass * y[6 * v + d] * y[6 * v + d];
                e[3 + d] += iw.m[d][d] * y[6 * v + 3 + d] * y[6 * v + 3 + d];
            }
        }
        let flap = e[2] + e[4];
        let edge = e[1] + e[5];
        let tors = e[3];
        let axial = e[0];
        let family = if freq < 1.0 {
            Family::Rigid
        } else if flap >= edge && flap >= tors && flap >= axial {
            Family::Flap
        } else if edge >= tors && edge >= axial {
            Family::Edge
        } else if tors >= axial {
            Family::Torsion
        } else {
            Family::Axial
        };
        modes.push(Mode { freq, family, shape: y });
    }
    modes
}

/// Free-free modes of a design.
pub fn free_modes(design: &SkiDesign, disc: Discretization) -> (World, SkiModel, Vec<Mode>) {
    let mut w = World::new(1e-3);
    w.gravity = Vec3::ZERO;
    let m = SkiModel::build(&mut w, SkiProfile::new(design.clone()), disc, identity_placement(), None);
    let modes = modal(&mut w);
    (w, m, modes)
}

pub fn first_of(modes: &[Mode], fam: Family, k: usize) -> Option<&Mode> {
    modes.iter().filter(|m| m.family == fam).nth(k)
}

/// Excite the first flap mode of a free-free ski and measure the damping
/// ratio of the free decay from the tip's motion (log decrement over
/// `cycles` periods after one settling period). Returns (ζ, frequency).
pub fn flap_decay(design: &SkiDesign, disc: Discretization, h: f64, cycles: usize) -> (f64, f64) {
    let (mut w, m, modes) = free_modes(design, disc);
    let mode = first_of(&modes, Family::Flap, 0).expect("flap mode").clone();
    w.set_h(h);
    let tip = *m.bodies.last().expect("nodes");
    let local = *m.node_point.last().expect("nodes");
    // Tip amplitude ≈ 1 mm.
    let tip_z = mode.shape[6 * (m.bodies.len() - 1) + 2];
    let omega = mode.freq * TAU;
    let eps = 1e-3 * omega / tip_z.abs();
    for (v, &b) in m.bodies.iter().enumerate() {
        let s = &mode.shape[6 * v..6 * v + 6];
        w.bodies[b].v = Vec3::new(s[0], s[1], s[2]) * eps;
        w.bodies[b].w = Vec3::new(s[3], s[4], s[5]) * eps;
    }
    let period = 1.0 / mode.freq;
    let n = ((cycles as f64 + 1.5) * period / h).ceil() as usize;
    let z0 = w.bodies[tip].point(local).z;
    let mut zs = Vec::with_capacity(n);
    for _ in 0..n {
        w.step().expect("step");
        zs.push(w.bodies[tip].point(local).z - z0);
    }
    // Positive peaks by parabolic interpolation.
    let mut peaks = Vec::new();
    for i in 1..zs.len() - 1 {
        if zs[i] > zs[i - 1] && zs[i] >= zs[i + 1] && zs[i] > 0.0 {
            let (a, b, c) = (zs[i - 1], zs[i], zs[i + 1]);
            let off = 0.5 * (a - c) / (a - 2.0 * b + c);
            peaks.push(((i as f64 + off) * h, b - 0.25 * (a - c) * off));
        }
    }
    let skip = peaks.iter().position(|p| p.0 > period).unwrap_or(0);
    let p = &peaks[skip..];
    let k = p.len() - 1;
    let delta = det::ln(p[0].1 / p[k].1) / k as f64;
    let zeta = delta / (TAU * (1.0 + (delta / TAU) * (delta / TAU)).sqrt());
    let freq = k as f64 / (p[k].0 - p[0].0);
    (zeta, freq)
}

/// Euler–Bernoulli free-free bending frequencies of a uniform beam:
/// f = (βL)² / (2π L²) · sqrt(EI/μ).
pub fn ebb_free_free(n: usize, l: f64, ei: f64, mu: f64) -> f64 {
    const BL: [f64; 4] = [4.730_040_745, 7.853_204_624, 10.995_607_838, 14.137_165_491];
    BL[n] * BL[n] / (TAU * l * l) * (ei / mu).sqrt()
}

/// All structural checks.
pub fn checks() -> Vec<Check> {
    let mut out = Vec::new();
    let disc = Discretization::default();

    // Cantilever, uniform beam: closed forms.
    let beam = test_beam();
    let prof = SkiProfile::new(beam.clone());
    let sec = prof.section(0.8);
    let l = beam.length;
    // Loads small enough that deflections are ~1 mm (linear regime).
    let p = 0.1;
    let closed_flap = p * l * l * l / (3.0 * sec.ei_flap) + p * l / sec.ga_flap;
    let closed_edge = p * l * l * l / (3.0 * sec.ei_edge) + p * l / sec.ga_edge;
    let tq = 0.02;
    let closed_tors = tq * l / sec.gj;
    out.push(Check::new("uniform cantilever, flap: PL³/3EI + PL/κGA", cantilever(&beam, disc, TipLoad::Flap(p)), closed_flap, Criterion::Rel(5e-3), "m"));
    out.push(Check::new("uniform cantilever, edge: PL³/3EI + PL/κGA", cantilever(&beam, disc, TipLoad::Edge(1.0)), closed_edge * 10.0, Criterion::Rel(5e-3), "m"));
    out.push(Check::new("uniform cantilever, torsion: TL/GJ", cantilever(&beam, disc, TipLoad::Torsion(tq)), closed_tors, Criterion::Rel(1e-6), "rad"));

    // Convergence of the cantilever with element length (second order).
    let err = |el: f64| (cantilever(&beam, Discretization { element_length: el, max_turn: 1.0, ..disc }, TipLoad::Flap(p)) - closed_flap).abs();
    let (e1, e2) = (err(0.16), err(0.08));
    out.push(Check::new("cantilever error ratio on halving elements (2nd order → 4)", e1 / e2, 4.0, Criterion::Rel(0.1), ""));

    // Real skis: non-uniform sections, plates, curved rest shape.
    for name in ["Slalom race", "All-mountain", "Freeride"] {
        let d = preset(name).expect("preset");
        let r = cantilever_reference(&d, TipLoad::Flap(0.05));
        out.push(Check::new(format!("{name}: cantilever flap vs continuum unit-load"), cantilever(&d, disc, TipLoad::Flap(0.05)), r, Criterion::Rel(1e-2), "m"));
        let r = cantilever_reference(&d, TipLoad::Torsion(0.02));
        out.push(Check::new(format!("{name}: cantilever torsion vs continuum"), cantilever(&d, disc, TipLoad::Torsion(0.02)), r, Criterion::Rel(1e-2), "rad"));
    }

    // Free-free frequencies, uniform beam made shear-rigid so Euler–Bernoulli
    // is the exact reference.
    let mut stiff = beam.clone();
    stiff.g_core = 1e13;
    let (_, _, modes) = free_modes(&stiff, disc);
    let sp = SkiProfile::new(stiff.clone());
    let s = sp.section(0.8);
    let sm = sp.section_mass(0.8);
    for k in 0..3 {
        let f = first_of(&modes, Family::Flap, k).map_or(f64::NAN, |m| m.freq);
        out.push(Check::new(format!("uniform free-free flap mode {}: Euler–Bernoulli", k + 1), f, ebb_free_free(k, l, s.ei_flap, sm.total()), Criterion::Rel(2e-2), "Hz"));
    }
    for k in 0..2 {
        let f = first_of(&modes, Family::Torsion, k).map_or(f64::NAN, |m| m.freq);
        let exact = (k + 1) as f64 / (2.0 * l) * (s.gj / sm.polar()).sqrt();
        out.push(Check::new(format!("uniform free-free torsion mode {}: (n/2L)·√(GJ/Iₚ)", k + 1), f, exact, Criterion::Rel(2e-2), "Hz"));
    }
    let rigid = modes.iter().filter(|m| m.family == Family::Rigid).count();
    out.push(Check::new("free-free rigid-body modes", rigid as f64, 6.0, Criterion::Rel(0.0), ""));

    // Real skis: first bending and torsion frequencies in measured ranges.
    for d in edge_core::ski::presets() {
        let (_, _, modes) = free_modes(&d, disc);
        let f1 = first_of(&modes, Family::Flap, 0).map_or(f64::NAN, |m| m.freq);
        let t1 = first_of(&modes, Family::Torsion, 0).map_or(f64::NAN, |m| m.freq);
        out.push(Check::new(format!("{}: first free-free bending", d.name), f1, 20.0, Criterion::Range(12.0, 40.0), "Hz"));
        out.push(Check::new(format!("{}: first free-free torsion", d.name), t1, 100.0, Criterion::Range(50.0, 250.0), "Hz"));
    }

    // Damping: the design loss factor appears at the first bending mode;
    // with zero loss the integrator's own damping is negligible.
    let am = preset("All-mountain").expect("preset");
    let (zeta, _) = flap_decay(&am, disc, 1e-3, 8);
    out.push(Check::new("All-mountain: first-bending damping ratio = η/2", zeta, 0.5 * am.loss_factor, Criterion::Rel(0.1), ""));
    let mut lossless = am.clone();
    lossless.loss_factor = 0.0;
    let (zeta0, f) = flap_decay(&lossless, disc, 1e-3, 8);
    let wh = TAU * f * 1e-3;
    out.push(Check::new("lossless ski: numerical damping at h = 1 ms (≤ (ωh)³/3)", zeta0, wh * wh * wh / 3.0, Criterion::AtMost, ""));
    out
}
