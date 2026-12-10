# Validation tiers (2026-12-08; updated 2026-12-09)

The checks that keep the physics honest are slow: the reference settings (cells of 0.125 mm, steps of 0.5 ms, the `all` sweep) cost 10–30× the defaults. Most changes don't need them, so validation runs in two tiers, chosen by what a change is meant to do.

| Tier | Command | Time | Run it |
|---|---|---|---|
| Quick | `cargo test --release --workspace` and `bench/golden.sh` | ~15 s plus the build (`threads`: ~35 s) | after every change |
| Reference | `bench/reference.sh [out-dir]` | ~10 min (585 s), in the background | after a physics change, and at milestones |

## Quick: golden digests
`bench/golden.sh` runs four short scenarios at fast settings (the rig, a carve, a skid and a skier on legs, 0017) (`edge_bench::golden`) and hashes them bit for bit: every step's Newton statistics, every body's final state, the contact reports, and the snow columns over the track. It compares the result with `bench/golden.txt`.

| Scenario | What it exercises |
|---|---|
| `rig-columns-300` | the identity rig (`wasm/identity.sh`): 300 steps of 1 ms, GS ski sliding on a 12° slope edged 30° |
| `carve-8ms-35deg-0.2s` | the cornering bench: 0.3 s settle, then 0.2 s of carving at 8 m/s, 0.5 mm cells, h = 2 ms |
| `skid-45ms-slip-30-0.1s` | the steady skid: 45 m/s, slip held at −30°, pitch free |

Read the result by what the change was meant to do:
- **Meant to leave the physics alone** (a speed-up, a refactor, threading): the digests must not change. If they don't, nothing slower is needed: bit-identical output can't move any gate. If they do, the change has a bug or adds nondeterminism.
- **Changes the physics by design:** the digests change. Run the reference tier, record what it shows, then re-record with `bench/golden.sh bless`, in the same commit as the change.
- **Touches threading or the parallel passes:** use `bench/golden.sh threads`, which also runs single-threaded; the two must match.
- **Touches anything that could differ between platforms** (the `det` math, f64 operation order): also run `wasm/identity.sh 300`.

**What a bit-identical pass can't cover:**
- **Code the four scenarios don't run.** These are reference-only paths (`SWEEP_EDGES=all`, fine cells, `max_stray` splits) and benches outside the cornering bench and the rig. To optimise one of those paths, compare the golden example's output under the same environment at the old and new commits.
- **Rare branches that 0.2 s doesn't reach**, such as tile boundaries far from the start or deep Newton retries. The reference tier's longer runs reach them.

## Reference: convergence and the gates
The defaults are fast because they have converged: 0.5 mm cells against 0.25 and 0.125 mm, h = 2 ms against 1 and 0.5 ms, `sil-lines` against `all`, Newton tolerance 10⁻⁷ (with gated chord) against 10⁻⁸ and 10⁻¹² (0008, 0010, constants). These are convergent, not bit-identical. A physics change can move them, so the reference tier reruns them.

`bench/reference.sh` runs:
- native/WASM identity over 1000 steps;
- the 8 m/s carve's cell and step ladders and the `all` sweep;
- the 40 m/s carve;
- the 0008 speed-limit points and static hold;
- the steady skid's cell and step ladders and the `all` sweep;
- machining with crushing friction against Tada;
- the rig skid bench.

Each run's output goes to `<out-dir>/<name>.txt`. `<out-dir>/report.txt` sets each run's summary lines beside the value recorded in the docs. Comparison is by eye against the recorded spread. A change in a converged quantity beyond that spread is a finding; record it in the decision it belongs to.

## First full run (2026-12-08)
The run took 585 s on this machine; `carve40-sweep-all` was 200 s of it. Everything matched its record except three things, all now in the docs:
- **The 40 m/s carve had been recorded at the bench tolerance `TOL=1e-4`, which isn't converged there.** At that tolerance R_path is 27.1 m; from 10⁻⁵ to 10⁻¹² it is 27.7 m (0010, constants).
- **`sil-lines` drifts from the reference sweep at 40 m/s with 2 ms steps.** It gives 27.7 m against 27.1 m. The edges it skips cut ≈ 10 µm at 80 mm per step (0010 Open).
- **The static hold drifts 3 % more at the column Newton tolerance:** 1.328 against 1.290 mm (constants).

The 8 m/s carve ladders, the speed limit, the steady skid ladders, Tada, the rig skid bench and native/WASM identity all matched. (A later run, 2026-12-09, misread a Tada departure as a match: the machining bench had broken. Read each line of the report against its record, not the overall shape; 0010.) One record was missing a setting, not wrong: the Howe table was measured pitch free, which its header didn't say.
