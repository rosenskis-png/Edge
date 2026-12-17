# Edge: notes for Claude sessions

Edge is a ski game built on real ski–snow physics. Read `docs/HANDOFF.md` first: the current state, open items and the next step. The game is planned in decision 0018 (ski-first, offline on a phone); it changes some README principles for the skier side, at the user's request. `README.md` holds the vision and the principles every change is judged against.

## Division of work (the user, 2026-12-15)
Two agents work here. Claude owns the physics and realism and keeps `main` clean. Codex (ChatGPT) owns the game: graphics, Blender, Unreal, gameplay. `AGENTS.md` sets the boundary, and the game agent reads it. In short:
- Claude's area is `core/`, `bench/`, `wasm/`, `clients/dev/`, `docs/`, `README.md`, `CLAUDE.md` and `AGENTS.md`, on `main` and `claude/*`. Codex's area is `descent/` and the off-repo Unreal project, on `codex/*`.
- The game decides what the skier asks for, and the physics decides what that does. Code that turns a request into force (the game's mount, roll couple, yaw rotor, suspension, air drag), snow and ski parameters, the tolerance and the step are physics. When they sit in game code, review them; don't leave them to the game.
- Don't edit `descent/` or push to `codex/*`. Read the game branches to review physics departures, and record the review in `docs/HANDOFF.md` ("The game: physics review"). Answer requests in `descent/REQUESTS.md` on `main`.
- Physics flows one way: the game merges `main`. Nothing merges from a game branch into `main`. A piece of game code that becomes physics is rewritten or moved here, with provenance.
- When the boundary moves, update `AGENTS.md` in the same commit.

## Build and check
- `cargo build --release` and `cargo test --release --workspace`. A full release build takes ~1–2 min on 4 cores.
- **Quick tier, after every change:** `bench/golden.sh`. These are bit-identical digests of four short runs. A change meant to leave the physics alone must leave them unchanged. Use `bench/golden.sh threads` when touching threading.
- **Native/WASM identity:** `wasm/identity.sh 1000`. It needs `rustup target add wasm32-unknown-unknown` and `node`. The recorded digest is in `bench/reference.sh`.
- **Reference tier, after a physics change:** `bench/reference.sh target/<dir>`. It takes ~10 min; run it in the background and compare its report by eye.
- **After a physics change, in the same commit:** run `bench/golden.sh bless`, and update the identity digest in `bench/reference.sh`.
- **Replay viewer:** `bench/viewer.sh` (~15 min, background) records every scenario for watching at real speed (decision 0015). After a physics change, re-run it and re-publish the "Edge replay" artifact so the user can watch the change.
- **Behaviour catalogue:** `SET=free target/release/examples/perfsuite` (and `SET=skier`, the skier on legs, 0017) reads the free runs against the user-supplied catalogue of expected behaviour (`docs/behaviour.md`, decision 0016). After a physics change, compare its PASS/FAIL lines. A check is a detector, never a target to tune toward.
- **Cost:** `bench/perf.sh` (43 scenarios). For the desktop estimate, `POOLSTAT=1 PAIR=0.25 bench/perf.sh > run.txt; python3 bench/tools/desktop_rt.py run.txt`.
- **One timing run at a time.** The VM has 4 cores and 15 GB. Don't build while timing. Set `EDGE_THREADS=1` per job when running several jobs at once.
- `cargo clippy --workspace --all-targets` should be clean. It enforces deterministic math: use `edge_core::math::det` (libm), never `f64::sin` and friends.

## Rules of the project
- **Physics first.** No terms that exist to produce an outcome, no special cases per snow or terrain, no assists in the snow or skis (README Principles). If the only available fix is such a term, stop and report.
- **Provenance in the same commit.** Values go in `docs/constants.md` with their source. Mechanisms go in `docs/provenance.md`. Analysis and results go in the decision record. The current state goes in `docs/HANDOFF.md`. Sources go in `docs/references.md`.
- **Decision records are history.** Don't rewrite old results; add a **Standing** line when a later decision supersedes part of one.
- **Don't run `cargo fmt`.** The code is formatted by hand, with long lines, and a format pass rewrites every file.
- **Report results as measured,** including failures. Prefer "behaves like real skiing" over micrometre accuracy, and avoid open-ended rabbit holes.
- **The repository is public.** Commit no papers (PDFs) and no personal data. `docs/references.md` says where the full texts are.

## Branches
- Work happens on `claude/column-contact` and is pushed to `main` as well (`git push origin claude/column-contact:main`), as the user has asked.
- Live branches: `main`, `claude/column-contact`, `claude/snow-cover` (decision 0028, merged into `main` 2026-12-16; its judgment calls stay marked), `claude/continuous-snow` (decision 0030 stage A, merged into `main` 2026-12-17), `codex/edge-replay` (the game's), `gh-pages`, `archive`. Retired branches are kept on `archive`. Its one commit has each retired tip as a parent, and `docs/HANDOFF.md` ("Archive points") says what each held. Among them, `claude/archive-2026-12-09-before-cleanup` (d07e816) has the removed station contact and grid memory. Never merge `claude/confident-carson-fyu2wi` (on `archive`).
- This proxy refuses deleting branches and pushing tags. The user deletes branches on GitHub.
