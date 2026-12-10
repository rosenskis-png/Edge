//! C-ABI WebAssembly exports of the Edge physics core, for the dev viewer
//! and the native/WASM identity gate (README, Milestone 1).
//!
//! `identity_digest` runs the Milestone 1 rig and hashes everything the run
//! produced, bit for bit. The same function compiled natively and to
//! wasm32 must return the same value (`wasm/identity.sh`).

pub use edge_bench::golden::identity_run;

pub mod play;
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

/// Prototype: new run (seed, snow index, ski 0 GS / 1 carver, launch
/// speed m/s).
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_new(seed: u32, snow: u32, ski: u32, speed: f64, level: u32) {
    play::new_session(seed, snow, ski, speed, level);
}

/// Flight build: the next run starts at field (x, y) m heading `h` deg.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_set_start(x: f64, y: f64, h: f64) {
    play::set_start(x, y, h);
}

/// Prototype: the player's commands (each −1…1), from the next step on.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_cmd(tip: f64, fore_aft: f64, flex: f64, rotary: f64) {
    play::set_cmd(tip, fore_aft, flex, rotary);
}

/// Flight build: a skating push off foot `side` (−1 left, +1 right).
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_skate(side: f64) {
    play::skate(side);
}

/// Prototype: solver effort level, 0 (converge fully) to 3 (fewest
/// iterations); the client lowers it when the physics falls behind.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_effort(level: u32) {
    play::set_effort(level);
}

/// Prototype: one step; 1 taken, 0 failed.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_step() -> i32 {
    play::step()
}

/// Prototype: the last step's row (`play::ROW` f64s).
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_row() -> *const f64 {
    play::row()
}

/// Prototype: fills the frame and returns its address (f64s); its length
/// via `edge_play_len`.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_frame() -> *const f64 {
    let (p, n) = play::frame();
    S_LEN.with(|l| l.set(n as u32));
    p
}

/// Prototype: the surface every `every` spacings (f32s); length via
/// `edge_play_len`, dimensions via `edge_play_dims`.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_surface(every: u32) -> *const f32 {
    let (p, n) = play::surface(every);
    S_LEN.with(|l| l.set(n as u32));
    p
}

/// Flight build: the level's mask at the surface's points (f32s, 0 snow,
/// 1 rock, 2 cornice or crevasse face); length via `edge_play_len`.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_mask(every: u32) -> *const f32 {
    let (p, n) = play::mask(every);
    S_LEN.with(|l| l.set(n as u32));
    p
}

/// Prototype: surface dimension `k` (0 nx, 1 ny, 2 spacing m) at `every`.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_dims(every: u32, k: u32) -> f64 {
    play::surface_dims(every)[k.min(2) as usize]
}

/// Prototype: the trail's centre, widths and rollers (f64s); length via
/// `edge_play_len`.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_lines() -> *const f64 {
    let (p, n) = play::lines();
    S_LEN.with(|l| l.set(n as u32));
    p
}

/// Prototype: length of the array last returned.
#[unsafe(no_mangle)]
pub extern "C" fn edge_play_len() -> u32 {
    S_LEN.with(|l| l.get())
}
