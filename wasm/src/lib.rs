//! C-ABI WebAssembly exports of the Edge physics core, for the dev viewer
//! and the native/WASM identity gate (README, Milestone 1).
//!
//! `identity_digest` runs the Milestone 1 rig and hashes everything the run
//! produced, bit for bit. The same function compiled natively and to
//! wasm32 must return the same value (`wasm/identity.sh`).

pub use edge_bench::golden::identity_run;

pub mod probe;
pub mod ski;
pub mod viewer;

/// The Milestone 1 rig ([`identity_run`]): its digest. The same function
/// compiled natively and to wasm32 must return the same value.
pub fn identity_digest(steps: u32) -> u64 {
    identity_run(steps).0
}

/// Wasm export of [`identity_digest`].
#[unsafe(no_mangle)]
pub extern "C" fn edge_identity(steps: u32) -> u64 {
    identity_digest(steps)
}

/// Dev viewer: builds the cornering bench (speed m/s, edge angle degrees,
/// snow 0 Stuben, 1–3 Federolf soft/average/hard).
#[unsafe(no_mangle)]
pub extern "C" fn edge_viewer_new(speed: f64, edge_deg: f64, snow: u32) {
    viewer::new_session(speed, edge_deg, snow);
}

/// Dev viewer: advances `n` steps; Newton iterations, or −1 after a failure.
#[unsafe(no_mangle)]
pub extern "C" fn edge_viewer_step(n: u32) -> i32 {
    viewer::step(n)
}

/// Dev viewer: fills the frame and returns its address (f64s).
#[unsafe(no_mangle)]
pub extern "C" fn edge_viewer_frame() -> *const f64 {
    let (p, n) = viewer::frame();
    S_LEN.with(|l| l.set(n as u32));
    p
}

/// Dev viewer: length (f64s) of the frame last filled.
#[unsafe(no_mangle)]
pub extern "C" fn edge_viewer_frame_len() -> u32 {
    S_LEN.with(|l| l.get())
}

thread_local! {
    static S_LEN: core::cell::Cell<u32> = const { core::cell::Cell::new(0) };
}

/// Optional single-ski gate. Hash every logged channel after each accepted step.
#[unsafe(no_mangle)]
pub extern "C" fn edge_single_identity(steps: u32) -> u64 {
    let mut lab = edge_ski::single::Single::new(Default::default()).expect("lab settle");
    let mut hash = 0xcbf29ce484222325_u64;
    for i in 0..steps {
        let stick = match i { 100..350 => 0.6, 350..650 => -0.6, _ => 0.0 };
        let trigger = if i >= 750 { 0.7 } else { 0.0 };
        for row in lab.step(stick, trigger).expect("lab step") {
            for v in row {
                hash = (hash ^ v.to_bits()).wrapping_mul(0x100000001b3);
            }
        }
    }
    hash
}
