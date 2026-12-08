//! C-ABI WebAssembly exports of the Edge physics core, for the dev viewer
//! and the native/WASM identity gate (README, Milestone 1).
//!
//! `identity_digest` runs the Milestone 1 rig and hashes everything the run
//! produced, bit for bit. The same function compiled natively and to
//! wasm32 must return the same value (`wasm/identity.sh`).

pub use edge_bench::golden::identity_run;

/// The Milestone 1 rig ([`identity_run`]) on the column contact (0010, the
/// default): its digest. The same function compiled natively and to
/// wasm32 must return the same value.
pub fn identity_digest(steps: u32) -> u64 {
    identity_run(steps, true).0
}

/// [`identity_digest`] on the station contact (0002, 0003, 0009).
pub fn identity_digest_stations(steps: u32) -> u64 {
    identity_run(steps, false).0
}

/// Wasm export of [`identity_digest`].
#[unsafe(no_mangle)]
pub extern "C" fn edge_identity(steps: u32) -> u64 {
    identity_digest(steps)
}

/// Wasm export of [`identity_digest_stations`].
#[unsafe(no_mangle)]
pub extern "C" fn edge_identity_stations(steps: u32) -> u64 {
    identity_digest_stations(steps)
}
