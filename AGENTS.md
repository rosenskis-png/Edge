# Edge: notes for agents working on the game

Two agents work in this repository, in separate areas. This file says which area is whose and how work crosses between them. It applies to every branch. If a branch's own notes disagree with it, this file wins.

| Area | Owner | Paths | Branches |
| --- | --- | --- | --- |
| **Physics and realism:** snow, skis, contact, solver, the step, anything that puts a force or torque on a simulated body, the benches and checks, provenance | Claude (physics) | `core/`, `bench/`, `wasm/`, `clients/dev/`, `docs/`, `README.md`, `CLAUDE.md`, `AGENTS.md` | `main`, `claude/*` |
| **Game:** rendering, Blender and Unreal, camera, sound, UI, input devices and mapping, course layout, scoring, packaging | Codex (game) | `descent/` and any later game directory; the Unreal project off the repository | `codex/*` |

`main` is the physics base. Only the physics agent pushes to it, and it must pass the checks in `docs/validation.md`.

## The boundary inside game code
**The game decides what the skier asks for. The physics decides what that does.**
- Game side: turning a stick, trigger or touch into a request (edge request, rotary effort, stance), within the ranges the physics publishes. Also everything that only reads the simulated state: cameras, meshes, tracks, previews, sound, timing, scoring.
- Physics side: the code that turns a request into forces on bodies (the mount and roll couple, the yaw rotor, suspension, air drag), every snow and ski parameter, the solver settings (tolerance, iteration budget) and the step. In `descent/src/single.rs` this code currently sits in the game crate. Treat it as physics: propose changes, don't make them. It moves to the physics side once the Windows work (`codex/pc-launch`) is pushed. Core's air drag for a skier on legs is `edge_core::skier::AirDrag` (decision 0023). Collisions with rocks and trees, and with park rails and boxes, are physics too (`edge_core::obstacle`, decisions 0027 and 0029: `Obstacle::rail`, `steel`, `park_box`). The game places obstacles in `Snow::obstacles` and decides what counts as a crash from `ObstacleContact::reports`. It adds no collision forces of its own on the skis or the skier. **On branch `claude/snow-cover` only (decision 0028, not on `main` yet):** the generator gives the snow's surface as the terrain, its depth over the ground (`Snow::cover`) and which snow lies where (`Snow::set_map`: a class grid over a palette of core presets). The physics puts the ground's force on the skis. The step must suit the hardest snow in the world.
- An assist in the request path (such as the sideslip edge) is game side, but it must be named as an assist where the player can see it, and listed in the game's ledger.

## Rules for game work
1. Don't edit `core/`, `bench/`, `wasm/`, `clients/dev/`, `docs/`, `README.md`, `CLAUDE.md` or `AGENTS.md` on any branch, and never push to `main` or `claude/*`. The one shared edit allowed is adding the game crate to the workspace members in `Cargo.toml` (and the `Cargo.lock` it implies) on a game branch.
2. Take physics only by merging `main` into the game branch (`git fetch origin main && git merge origin/main`). No cherry-picks, no local patches to the core, and no reverts of core files. If a merge changes the golden digests, that is expected: report it, and never run `bench/golden.sh bless`.
3. If the game needs something from the physics, write it in `descent/REQUESTS.md` with what, why and how to reproduce, and tell the user. Examples: a new export, a snow preset, a different step, a looser tolerance, a skier behaviour. Never work around a missing physics behaviour with a force, an impulse, a velocity change or a visual offset that feeds back into the simulation.
4. Snow and skis: use the core's presets (`Snowpack::…`, the ski designs). A new snow or a changed constant is a request.
5. The step: stay within `Snowpack::step_limit` for the snow and the current edge angle (decision 0020). Choosing a smaller fixed step is fine. A larger one is a request. A ski moved without a step (a reset, a respawn, a teleport) needs `ColumnContact::reset_history`: the contact reads the jump as travel, for crushing friction and for the crush front's momentum (decision 0021, on by default).
6. Presentation never feeds back. Visuals, interpolation, previews and cameras read committed physics frames and never write to them. No skipped solves.
7. Game docs live in `descent/`: `descent/README.md` for players and builders, `descent/HANDOFF.md` for the game's current state, `descent/LEDGER.md` for game choices and every departure from the physics defaults, and `descent/decisions/G001-….md` if a game decision needs a record. `docs/decisions/` numbers belong to physics (a game record numbered 0019 already clashed with physics 0019 once).
8. Keep one live game branch, pushed regularly so the work is reviewable and backed up. Today that is `codex/edge-replay` on GitHub and `codex/pc-launch` on the Windows machine. Branch a new `codex/<topic>` from it for experiments, and delete the experiment once it has merged or been dropped.
9. The repository is public. Commit no raw logs, credentials, machine identifiers or personal data. Large binary assets (Unreal maps, `.blend`, `.fbx`) belong outside this repository, in a separate one or in Git LFS if the user wants them kept.

## On the next merge of `main` into the game branch
The game branch currently rewrites `docs/HANDOFF.md` and `README.md` and adds to `docs/constants.md`, `docs/provenance.md` and `docs/references.md`. Resolve those conflicts this way:
- Take `main`'s version of every file under `docs/`, `README.md`, `CLAUDE.md` and `AGENTS.md`.
- Move the Windows and Unreal handoff to `descent/HANDOFF.md`.
- Move the First Descent and Larkspur constants, provenance notes and GS references to `descent/LEDGER.md`.

## Where the physics agent keeps its notes
`CLAUDE.md` (its working rules), `docs/HANDOFF.md` (the physics state, including its review of the game's departures), `docs/decisions/` (history), `docs/validation.md` (the checks).
