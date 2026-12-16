# Decision records

One file per decision: context, the choice, the evidence, what stays open. Records are history: when a later decision replaces part of one, the older record keeps its text and gains a **Standing** line under its status. Results quoted in a record were measured on the code of its date; bench names in older records may refer to examples since removed (the archive branch in [../HANDOFF.md](../HANDOFF.md) has them).

| # | Decision | Standing (2026-12-10) |
|---|---|---|
| [0001](0001-solver.md) | Implicit BDF2 on rigid bodies, converged Newton with line search, AD Jacobians, block-sparse LU | in force |
| [0002](0002-snow-contact.md) | Snow contact: vertical columns with memory, energy-gradient forces, bristle friction | law in force via 0010; its station contact removed |
| [0003](0003-lateral-snow-resistance.md) | Sideways resistance: keep the column law, resolve the edge; crushing friction μ_c | in force via 0010; items γ, reload, μ_c(state), 0–15° open |
| [0004](0004-local-snow-transport.md) | Displaced snow that flows: spray, sluff, deposit | proposed; the flowing layer is built and verified, not coupled |
| [0005](0005-near-field-snow.md) | Near-field snow under and around the ski (inertia, plow, deep snow) | proposed; the priority snow track, not started |
| [0006](0006-one-snow.md) | One snow: a local state, one set of laws, no snow types | proposed frame; `Snowpack` is still one preset per world |
| [0007](0007-sledge-gate.md) | System gate: Mössner's 2014 sledge turn | built, not passed; results are from the station contact |
| [0008](0008-carving-gates.md) | Milestone 1 carving gates (Howe, speed limit, carve → skid, static hold, halving) | passed on the bench; re-run on columns |
| [0009](0009-memory-on-grid-edges.md) | Plastic memory on shared grid edges | superseded by 0010, removed |
| [0010](0010-column-contact.md) | Contact summed over the snow's own columns; cell and step per snow | in force: the contact |
| [0011](0011-crust-plate.md) | Breakable crust as a plate on the snow below | built and gated on the bench; not coupled to the moving ski |
| [0012](0012-floating-origin.md) | Floating origin | built; off by default, the game turns it on |
| [0013](0013-playable-prototype.md) | The dev-playable prototype (vertical slice) | built in another session on `claude/functional-game`, with departures for speed; its snow and ski lessons moved to main in 0014 |
| [0014](0014-curved-terrain-and-airtime.md) | Curved terrain and airtime: height field, wet points from the curvature bound, the sweep over start and end, Newton trust region | in force |
| [0015](0015-replay-viewer.md) | Watching the physics: a recorder, free-running scenarios and a 3D replay viewer | built; first-watch findings recorded |
| [0016](0016-behaviour-catalogue.md) | The behaviour catalogue as checks: free scenarios read against the user-supplied catalogue | built; 27 pass, 4 fail (ice skids, soft pistes) |
| [0017](0017-skier-legs-and-balance.md) | The skier: a body on legs (internal forces only, game-tuned brain), then balance | stage 1 (legs) built; stage 2 parked; the skier moves to another thread |
| [0018](0018-ski-first-game.md) | Ski-first game for the phone (a tangent on its own branch): the six forces at the binding, effort-driven skis with goal-pressure legs, a lift-served mountain of soft snow, offline on an iPhone | planned; the game is now built on `codex/*` by a second agent, physics stays here (2026-12-15, `AGENTS.md`) |
| [0019](0019-free-yaw-and-grip-cap.md) | Free yaw of a released ski, and what sets the grip cap | measured; the aged reload built (2026-12-12); its Kelvin loss as a parallel dashpot rejected (0020) |
| [0020](0020-kelvin-damping-and-step.md) | Kelvin damping on the reload line (rejected: it double-counts the aged reload and spins carves out), and the step at high edge angles (2 ms·tan 35°/tan θ) | decided; the step rule built |
| [0021](0021-crush-front-momentum.md) | The momentum of displaced snow: ρ*·v_n² on each face's crushing part (on by default); a new-snow preset (Abele & Gow envelope, shallow snow); what spray and sluff still need (a removal field and a chip law) | built; spray, sluff, the plow pile and deep snow open |
| [0022](0022-series-element-per-column.md) | Theile's series element per column with the memory in series: exact over a step, yield indexed by plastic sinkage; loss tan δ 2.3 at 25 Hz, fast crush up to p/K₂ stiffer, creep after it | built, checked and on by default (2026-12-15); replaces 0019's age rule (`Snowpack::series`) |
| [0023](0023-air-drag-on-the-skier.md) | Air drag on the skier: −½ρ·C_dA·|u|·u, C_dA linear in the legs' length from a tuck's 0.23 m² to a straight stance's 0.66 m² (Supej et al. 2013's form, the catalogue's range), at the centre of mass of body and boots | built, on by default for the skier (2026-12-15); the rigid carriage has none |
| [0024](0024-columns-on-steep-terrain.md) | Columns on steep terrain: along the local surface normal, anchored on the plan grid, each element's contact computed in a frame rotated to the normal (faces that overhang in world coordinates included); the problem measured against tilted gravity | stages 1–3 built and on by default (2026-12-16): real slopes agree with tilted gravity within the lattice's scatter; curved terrain gets a frame per element (suite checks unchanged, moved rows within their chaos); the fall-line cell (stage 4, `Snowpack::plan_cell` = c·cos α for the world's steepest snow) built: agrees to 70° on Stuben, costs ~1/cos² α on a world's gentle parts |
| [0025](0025-surface-relief.md) | Rough snow: relief (corduroy, grooves, ridges) as the snow's own surface over the terrain, along its normal, in the pack's snow; frames, cell and curvature from the terrain alone. Measured: set corduroy barely touches a long ski; frozen corduroy crossed at speed makes the carriage bounce at 37 Hz (self-excited, converged), which legs absorb. Old tracks (stage 2) as the law's lasting memory: an off-centre one kicks a flat ski's yaw about 5° in 5 m | stages 1–2 built (2026-12-16); loose snow and the relief's own material open |
