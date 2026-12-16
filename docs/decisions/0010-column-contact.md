# 0010 — Contact summed over the snow's own columns

**Status:** implemented 2026-12-08 on branch `claude/column-contact` (`core/src/ski/columns.rs`, `core/src/snow/columns.rs`). **Accepted 2026-12-08: the column contact is the default** in the rig, the cornering bench and the identity digest, after the 0008 gates passed on it. `CONTACT=stations` (cornering), `RigSpec::columns = None` or `wasm/identity.sh <steps> stations` select the station contact (0002, 0003, 0009). Station-only diagnostics (`jaccheck`, `touchdown`, `settle`: the rig's energy needs the station work) pin it. The sledge bench stays on stations until its re-test. Column rigs default to Newton tolerance `COLUMN_NEWTON_TOL` = 10⁻⁶ (constants).

**Standing (2026-12-09):** the only contact in the code; the station contact it replaced was removed on 2026-12-09.

**Standing (2026-12-10):** the step sweep's candidate region is now the hull of the wet points at the start pose as well as at the guess. With the guess alone, fast skids lost the trail between steps, and touchdowns missed the start side. On curved terrain the wetted region comes from the terrain's curvature bound instead of every vertex. Results quoted below predate both. See [0014](0014-curved-terrain-and-airtime.md).

## Problem
The station contact integrates the column work along the ski's faces against the plastic memory (0009). Three things kept it from the goal:
- **Cost.** One ski at 35° on the cornering bench takes 60.6 ms per 2 ms step, about 30× slower than real time.
- **Memory gradients in the force.** The face force includes ψ_p·∇δ_p, so any seam in the memory field is a force jump. Halos (0009) and the step sweep's bridge switches (0003 c) are both instances, and the bridge switches still cause Newton retries.
- **A forward-support artifact** (`contactcmp`, 2026-12-08). At fixed depth in steady straight motion, the stations keep ~5 % of their static support at any h ≤ 2 ms. Each station lands in its own slab imprint, which leads it by 20 mm. Columns, which only ride on what the forebody crushed, keep ~47 %; about half is the expected answer.

## Design
**Columns.** The snow is a grid of vertical columns of side c (`COLUMN_CELL` 0.25 mm). Each holds one number, its plastic sinkage δ_p. Columns live in 64×64 tiles that exist only where something touched the snow.
- A tile is forgotten once it lies farther than the reach (binding to farther ski end) from the convex hull, in plan, of the skis' outlines at this step and the previous one. For two skis the hull is about a ski length by the stance. Seen from the skis, snow moves through it in a straight line while they translate, so the hull alone covers a sideslip at any speed; the reach covers a pivot about the binding and sliding back. The rule is in distance, not time, so the memory held does not grow with speed (at 8 m/s one ski holds 78 tiles; the 2 s rule it replaces held 413, and at 40 m/s it would have held about 2 000). The memory exists so that the same ski's tail and the other ski feel what passed moments earlier. Tracks from earlier runs are out of scope (user direction, 2026-12-08).

**The ski's underside.** Cross-sections ("rings", 22 vertices) every `ring_spacing` = 10 mm along each rod element, from the same station map as the station contact. Consecutive rings are joined by flat triangles (each quad between rings is split in two). One force term per element.

**The work and the force.** Π = c²·Σ ψ(δ_i, δ_p,i) over columns, with δ_i the snow surface's height over column i's centre minus the ski's underside there. The columns do not move, so −∂Π/∂pose acts through the ski's surface only:
- each column pushes along its triangle's normal, scaled to plan area (n/|n_z|);
- the push is shared among the triangle's three vertices by barycentric weights;
- the vertex forces are summed into a force and moment per ring, and each ring's 6×12 pose Jacobian maps them onto the element's two nodes.

The memory enters only as values at column centres, never as a gradient. A coarse or seamed memory costs accuracy, not smoothness.

**Step sweep.** A column that a lower crease passed over within the step has been crushed to the deepest point of the swept surface b, even if the ski has moved on (0003 c). Per column, the incremental potential with δ_p as internal variable gives, for b > δ, the elastic reload p = max(0, p_v(b) − k_e(b − δ)). The swept surface of each crease segment is the bilinear patch between its positions at the last commit and now.
- Which columns are swept, and where on their patch, is found once per step at the solver's initial guess (`begin_step`) and kept for the whole step, the commit included. Re-finding them at every evaluation made the force jump between Newton iterates.
- b itself is evaluated at the current pose, so it carries its derivatives.
- The variational ∂Π/∂b term is dropped. With it, machining held F_c/N at 0.85·tan Ψ at 30 steps; the patch's vertical "support" pushed the cutting face up. Without it, 0.958–0.966. The force of a swept column is therefore not exactly a gradient. Its Jacobian is still exact for the force as written.

**Friction.**
- One bristle per element at the centroid of face-normal pressure, as in the station contact.
- Crushing friction μ_c per triangle, on the crushing share of its columns' load (χ: the part of a column's sinkage past its crossing).

**Exact Jacobian without dual numbers per column.** Columns are evaluated in plain f64. Per triangle they add up S = (Σp, Σp·x, Σp·y) and the stiffness moments K = (Σk, Σk·x, Σk·y, Σk·x², Σk·xy, Σk·y²), with k = dp/dδ. The derivative of S follows exactly from the triangle's plane z = α + βx + γy: dS = −K·(dα, dβ, dγ) (`Moments::lift`). Only swept columns are evaluated with dual numbers. `coljac` gives a worst relative error of 1.2·10⁻⁵ against finite differences, which is the finite-difference noise.

**Crease filter: built, off by default.** A column centre near a crease of the section (base to bevel, base to sidewall) sees one face or the other depending on which side of the crease line it falls. As the crease moves across the grid, columns flip faces, which is lattice noise. The filter rounded each crease over one cell.
- It blunts the cutting edge. The pressure jumps across the crease (loaded side face, crushed base), and any filter that gives a straddling column one pressure spreads the side face's load over the base.
- The carving gates then stop converging in the cell: at 35°, R_path is 45.8 m at 0.5 mm and 29.9 m at 0.25 mm, against 24.2 m at 0.5, 0.25 and 0.125 mm unfiltered.
- Unfiltered point columns are unbiased on average.
- The proper fix, deferred: split a straddling column into per-face pieces, each with its own depth and pressure.

## Cost structure
Per step:
1. `begin_step`: the sweep scan, in parallel over elements.
2. Newton: each iteration evaluates every element once with derivatives (Dual<12>) and once in f64 at the line-search point.
3. The commit's evaluation, in parallel over elements.

Per element and pose:
- An **f64 pass** finds the lower triangles below the surface, scans their columns row by row, and stores each triangle's moments and its swept columns. It is cached by pose: the Jacobian evaluation at a line-search point and the commit reuse the residual's. The commit's key compares to roundoff, because the accepted state is rebuilt from a normalized quaternion.
- Over dual numbers, each ring in contact gets its pose as value + J·δq, where J is computed once per pose and δq is the nodes' increments. That is exact for first-order duals. Rings without contact get no dual geometry and no Jacobian.

| (35°, one ski, 4 threads) | ms per 2 ms step |
|---|---|
| station contact (0009 memory) | 60.6 |
| columns, first prototype (0.25 mm, strict tolerance, 6.4 Newton iterations per step) | 13 180 |
| columns 0.5 mm, before this pass | 7.6 |
| columns 0.5 mm now | 2.6 |
| columns 0.25 mm now | 4.0 |

Single-threaded at 0.5 mm the step costs ~4.4 ms:

| Part | ms | Share |
|---|---|---|
| f64 passes (~3.7 per step) | 1.6 | 37 % |
| dual-number parts | 1.0 | 22 % |
| sweep scan | 0.6 | 14 % |
| ring Jacobians | 0.6 | 13 % |
| setup | 0.4 | 9 % |
| commit | 0.15 | 3 % |

**In a skid** the cost was the sweep: every swept column was found, stored and written (2026-12-08). Single-threaded, at 0.5–0.7 s into the 40 m/s skid bench (55–66 m/s, slip −50 to −64°), 153 ms per step: the scan 119 ms (646 000 swept columns per step), the commit's writes 18, the force 16. Of the swept columns, 1.4 % lie under the ski at the end of the step, and 95 % of those carry no pressure (swept deeper than the face lies now). Three changes, results bit-identical:
1. **Sweep edges.** Only lines along the ski on the silhouette against the motion (`SWEEP_EDGES=sil-lines`, the default; Results).
2. **Swept strips as patches.** Candidates are scanned only where the faces lie below the surface at the guess (plus a ring spacing and `SWEEP_MARGIN`). A patch reaching beyond is recorded on the snow's tiles as the patch itself and written into its columns only when a ski's wetted band is about to cover them; a read before then evaluates the patch at the column (`Columns::sweep`, `settle`, `Reader`). A skid's strip, ≈ v·h wide per step, is usually forgotten unread.
3. **Zero-pressure swept columns** are settled in the f64 pass, without dual numbers.

| (ms per 2 ms step) | before | after |
|---|---|---|
| 40 m/s skid bench, T = 0.6 s, 4 threads | 21.7 | 11.0 |
| the developed skid above, 1 thread: scan / writes / force | 119 / 18 / 16 | 11 / 4 / 16 |
| 8 m/s carve, 4 threads | 2.2 | 2.4 |

The carve pays ≈ 0.16 ms for the wetted-band bookkeeping. In the skid the force is now the largest part, and every one of its 29 000 contact columns per step is in fresh snow (in the 8 m/s carve, 2 %: the ski re-presses its own last imprint).

**The sweep's candidate store (2026-12-15).** In a fast skid the scan again led the step: the 45 m/s two-ski skid spent 21.7 of its 31.3 ms per step (one ski, one thread) in `begin_step`, finding ≈ 1.2·10⁵ candidates a step with almost no overlap between edges (visits ≈ candidates). Most of it was the store, not the geometry: each visit hashed its column into a map, and the map's keys were then sorted into rows (callgrind: the sort alone 9 % of all instructions, and the map's cache misses do not show in instruction counts).
- **Now:** a first pass takes each sweeping edge's columns as `hull_cells` spans (`hull_spans`, the same cells in the same order), which give every row's column range over all edges. The candidates go into one dense band of rows, each row dense over its range, written in the same edge and column order with the same keep-the-deepest-first rule, and are read out row by row: no hashing and no sort. A sweep whose band would be mostly empty (more than twice its visits plus 4096 columns) keeps the map. Both paths give the same candidates, rows and runs, so golden is identical, and identical with the map path forced.
- `hull_into` sorts with `sort_unstable_by`: points equal under `total_cmp` are the same bits, so the hull is the same.
- **Measured** (`POOLSTAT=1 PAIR=0.25 bench/perf.sh`, 43 scenarios, against the run before it): summed ms per step 229.8 → 182.0; the 45 m/s skid 15.7 → 8.7, the 10 m/s skid at 80° 13.6 → 8.2, the wave landing 15.3 → 9.8; Newton iterations identical in all 43. Desktop estimate: mean 0.80 → 0.65 of real time, worst 2.96 → 1.75, 10 → 5 scenarios above real time. One ski single-threaded: the 45 m/s skid 31.3 → 16.0 ms, its scan 21.7 → 6.8.
- `COUNTS` reports `sweep visits` and `sweep candidates` per step.

**The scan per column (2026-12-15, after 0022).** The fast skids again spent most of a step in the scan: the 45 m/s two-ski skid's `begin` was 38 of its 58 ms of summed task time per step (4 threads, `POOLSTAT`), the 10 m/s skid at 80° 28 of 49. In every skid the whole base sweeps fresh snow each step (2.3–2.9·10⁵ columns visited per step, 90–96 % of them kept), so the cost is per column. A steady-state callgrind profile (instrumentation switched on after the 0.3 s settle; the first profiles had read mostly the settle) put the scan at 45 % of all instructions, ≈ 560 per visited column: the bilinear inversion 94, the column read 53 (out of line), the terrain height 29, the depth test 30, and much of the rest in moving each 72-byte candidate from the visit's return to the band, through a per-candidate closure, into the sweep.
- **Changed**, every one with the same results bit for bit (golden identical, plain and threads):
  - the per-column visit has one call site (the band and the sparse map share one loop), so it inlines and its candidate is not returned through memory;
  - the band is read out a row at a time, each run of filled slots one run, instead of through a closure per candidate;
  - a first candidate in a slot is written once, not as a −∞ placeholder that the candidate then overwrites (a NaN or −∞ depth still keeps −∞, as before);
  - the series element's constant divisions (σ_b/k_eff and a linear law's crush slope 1/(1/H − E/K₂)) are taken once per law: the same values;
  - the column reader's tile change and its pending-patch path are out of line, so a plain read inlines.
- **Measured:** the 45 m/s skid's scan phase, one thread, the minimum of 5 interleaved runs (T = 0.1 s): 17.6 → 12.1 ms per step (−31 %). Instructions per visited column fell by about 15 %; the rest of the gain is in the copies. Single runs on this VM scattered ±15 % that day, so only interleaved minima were compared.
- **The suite** (`POOLSTAT=1 PAIR=0.25`, 43 scenarios, 4 threads, run back to back against the same code before): summed ms per step 227.1 → 204.9 (−9.8 %), Newton iterations identical in 43 of 43 and every behaviour line identical. The 45 m/s skid 13.0 → 10.2 ms per step (its scan tasks 21.2 → 14.1), the 30 m/s skid 10.5 → 8.0, the 10 m/s skid at 80° 13.0 → 9.2; the wave landing unchanged (10.0; its scan −9 %, the terrain's two sines per column are its larger part). Desktop estimate (model): mean 0.80 → 0.73 of real time, worst 2.57 → 2.04 (the 45 m/s skid), 13 → 10 scenarios above real time. The VM ran slower than in the 0022 run that day (0.74 mean then): compare within the pair.
- **Tried and not kept:** shrinking the candidate to 16-bit ring and vertex indices (64 → 40 bytes) ran 3 % fewer instructions in the scan, yet the scan was as slow as before (19 ms), presumably a store-forwarding stall when 16-bit field writes are copied with wide loads. No hardware counters on this VM to confirm.

**The scan's band as indices (2026-12-15).** A steady-state profile of the 45 m/s skid after the changes above still had the scan at 41 % of instructions, and 2 % in `memset`: the dense band of `Option<Cand>` (72 bytes a slot) was cleared per element and step, about 1 MB for some 4,300 kept candidates, and far larger than a core's L2 for the scattered writes that follow. The band now holds 4-byte indices into a pool of candidates. The keep rule and the order of the read-out are as before, so results are bit for bit the same: golden, plain and threads, the native/WASM identity, and per-step traces of the roller carve and the 80° skid. The scan phase, one thread, interleaved, 9 runs: min 12.10 → 11.89 ms, median 12.59 → 12.28. The 45 m/s skid as the suite runs it (4 threads, two skis), 7 interleaved runs: median 11.30 → 10.60 ms per step, min 10.47 → 10.40.

**The commit's lift per edge (2026-12-15).** The commit task was 18 % of the 45 m/s skid's instructions, nearly all in its one evaluation per element: about 655,000 instructions, against about 96,000 for a frozen residual pass. That evaluation hands every swept column its final depth, about 4,300 per element and step, and for each column swept by an edge along the ski it re-evaluated the crease filter's lift at the edge's start vertex. The lift depends on that vertex and its ring's creases alone, so the columns an edge swept share it. It is now taken once per edge, the same value bit for bit (golden, plain and threads, the native/WASM identity, and per-step traces of the roller carve and the 45 m/s and 80° skids). The commit phase, one thread, interleaved: the 45 m/s skid min 8.26 → 5.97 ms per step (7 runs), the 80° skid 6.85 → 5.51 (5 runs).

**Terrain heights on curved terrain (2026-12-15).** On a height field (the roller's carve, profiled from the start, one thread) the terrain height was 15 % of all instructions, at about 260 per bicubic lookup: 11.5·10⁶ calls from the f64 pass (each column's centre on every pass, and every vertex), 6.1·10⁶ from the begin stage's wet points (every vertex at the guess and at the start) and 0.6·10⁶ from the scan.
- **Kept**, the same results bit for bit (per-step traces of the roller and wave carves and the skier's kicker match the code before; golden identical, plain and threads):
  - the begin stage keeps the guess's vertex heights in the element's sweep, and the step's first pass, which is at the guess, takes a vertex's height from there where its x and y match bit for bit;
  - the field keeps 1/spacing instead of dividing on every lookup.
  - Instructions on the roller carve 31.61 → 31.12·10⁹ (−1.5 %).
- **Tried and not kept: a store of column-centre heights per element** (direct-mapped, cleared when the terrain or the cell changes). It took a further 2.8 %: 31.61 → 29.77·10⁹ with both. A first version, on a 64×64 window of columns, missed on almost every read: an element's strip of contact runs to 110 columns at Stuben's 0.5 mm cells, so the window mapped the strip onto itself; a hash fixed that. Yet the suite pair showed no gain in time: summed ms per step 223.6 → 224.5, the curved runs between −4 % and +15 %, iterations and behaviour identical 43/43. Its 98 kB per element (3 MB per ski) of scattered slots, read by elements that move between cores, likely costs in cache misses what the bicubic cost in arithmetic.

**The flat ski (2026-12-15).** The 43-scenario suite has no flat ski, and a flat ski costs the most per step: the free ski standing on Stuben takes 10.5 ms per step on 4 threads, and the skier standing takes 22 ms. The 35° pair carve takes 4.6 ms. A flat base presses its whole length and width, about 370,000 columns per step at Stuben's 0.5 mm cell. A steady stand takes about 296·10⁶ instructions per step on one thread (about 35 ms). The record pass is 56 % of that (about one per element and step), and the frozen passes are 32 % (1.25 per step). A column costs 250–450 instructions, with no single hotspot: the law (pressure and the χ ramps) about 30 %, the crush-front moments about 20 %, the terrain height 3.6 % (an out-of-line call on a plane), column reads about 4 %. Profiled in steady state with `perfsuite`'s `MARK` and `MARK_STEP`, which touch a file at a chosen run step, for `callgrind_control -i on`.
- **Kept**, with the same results bit for bit (golden identical, plain and threads; the free and skier catalogue sets' output identical line for line):
  - A face whose crush-front stiffness K = ρ*·r(v_n)²/h² is exactly zero (it stands or recedes) no longer computes the crush weight and the momentum moments, which only add K times them. The record pass and the frozen passes test the same face velocity as the evaluation (`front_k`).
  - `Terrain::height` is always inlined. It was called 43.7·10⁶ times in the window below, at about 29 instructions each.
  - Instructions on a gliding flat ski (straight run, 15°, 10 m/s, Stuben, from run step 300, one thread): 248.5 → 237.6·10⁶ per step (−4.4 %). The face test gives −1.8 % (frozen pass −5 % per call), and the inlining gives the rest.
  - The commit's raise (`raise_lists`) no longer runs a locked read-modify-write for a column whose plastic depth is already above the new value (δ_p only grows within the raise). It now finds a column's tile for the series strain through the tile it already holds, not a hash lookup per column. The raise ran 21 % fewer instructions, about 0.8 % of the step, and most contact columns now skip their locked write. Instruction counts do not show that saving in time. (A valgrind note: one build's segment layout hid its symbols from valgrind. Both sides of that A/B were built with `-C link-arg=-Wl,-z,norelro`, which changes only the layout.)
- **The cell a flat ski needs** (`CELL`, one thread each, four jobs at once, so read the times as ratios). The flat Stuben runs give the same output at 0.5, 1 and 2 mm:
  - glide μ 0.040;
  - stall 3.35 s;
  - glide-out 12.07 s (μ 0.041 / 0.042);
  - crest air 0.60 / 0.61 / 0.60 s;
  - dip peak 1.58 W;
  - sinkage 0.12 mm on Stuben, 0.04 mm on hard.
  
  The 5° and 175° slip runs and the e20 and e35 carves also read the same at 2 mm as at 0.5 mm: R_path 24.9 / 22.2 against 24.9 / 22.1 m. The cost is where they part. At 2 mm the flat runs are 7–9× cheaper per step (the 5° slip 34.3 → 4.6 ms, standing on Stuben about 40 → 3.7 ms), with Newton iterations up from 2.2 to 3.6. The carves are no cheaper (e35 4.6 → 3.6 ms, iterations 2.8 → 4.5, line search 0.02 → 0.37), and 1 mm drifts the steep and wavy carves by 1–4 % ("A cell per snow"). So the cell a contact needs follows its width: a whole base resolves at 2 mm, an edge's strip needs 0.5 mm. That points to cells set per contact (a coarse lattice under wide faces, the fine one at the edges) rather than per snow. Not built. The memory and the sweep are the hard parts.
- **Built: blocks under the flat base (`ColumnSettings::coarse`, off by default; 2026-12-16).** The cells set per contact that the cell study points to, without a second grid. The memory stays on the 0.5 mm grid; only the pressure integral is sampled.
  - A face whose depth changes little across a block takes blocks of k×k columns (k odd, at most `coarse`), aligned on the grid. The step's first full pass, at the guess, gives each lower face the largest k with |∇d|·k·c ≤ d_max/N, d_max being the element's deepest vertex and N = `coarse_res` = 8. The strides then hold for the step, so the residual stays continuous in Newton.
  - Each row's columns inside the face are found exactly as before and counted into their blocks. A block's count is the number of the face's own columns in it, held as a bit mask (`Blk`). So every column still belongs to one face, and the faces' areas are the fine grid's.
  - One column per block, the one nearest the centroid of the face's columns in it, gives the depth, the state and the pressure. The moments take that pressure times the count, at that column, so the Jacobian stays exact.
  - The commit evaluates each of a block's columns as a plain column: its own depth under the block's face, its own memory and Kelvin strain, and the fine grid's update (`BRaise`). So the snow's state evolves exactly as on the fine grid at the same poses. That costs about 0.7 ms per step on the glide (5 %).
  - Blocks that hold a column swept this step go one by one, as do faces under the crease filter or the dual check.
  - Off, the output is bit-identical (golden plain and threads, the free catalogue set).
- **What it gives** (k = 5, one thread, Stuben, against the 0.5 mm grid):

  | Run | ms per step | Newton iterations |
  |---|---|---|
  | straight glide | 27.4 → 12.5 (2.2×) | 2.18 → 3.59 |
  | 5° slip | 30.4 → 15.3 (2.0×) | |
  | uphill stall | 21.1 → 12.2 (1.7×) | |
  | glide-out | 19.9 → 12.1 (1.65×) | |
  | 150 m roller | 37.8 → 21.5 (1.76×) | |
  | 1000 m dip | 33.8 → 22.7 (1.5×) | |
  | standing, soft | 27.6 → 13.0 | |
  | standing, Stuben | 28.6 → 11.5 | |
  | standing, hard | 16.6 → 9.9 | |

  - Carves, skids and hockey stops keep their strides at 1 and cost the same within noise (e20 4.67 → 4.74 ms, e35 4.74 → 4.33).
  - The behaviour lines are identical, or move in the last printed digit: the roller's air 0.60 → 0.59 s; the 45° skid's run 24.2 → 24.4 m and R_path 2.8 → 2.9 m; the hockey stop 16.3 → 16.2 m.
  - The catalogue reads 13 pass / 1 fail on both, the same checks.
- **Why it is 2×, not the cell study's 7–9×.**
  - Under a moving flat ski Newton needs more iterations. A uniform 2.5 mm cell, with no blocks, does the same. The trace shows why: the residual at the predicted state is about 100× larger, about 1e-2 against 1e-4 at 0.5 mm. So at a 2–2.5 mm resolution the force jitters from step to step, and the first Newton step lands outside its quadratic range.
  - A standing ski keeps its iterations, which is why the stands gain the most.
  - The fine grid's other costs stay: the edges, the swept trail, the commit and the raise.
- **Where the jitter comes from** (`COL_DUMP=t` writes each frozen column's state and pressure at the commit of time t).
  - Under a gliding base on Stuben, with the series element, only about 15 % of the recorded columns carry load, and all of them sit within about 1 µm of their onset (δ_p plus the Kelvin strain).
  - In a forebody element, the interior load rides in one full-width band about 10 mm long, the ring spacing, plus strips along the edges. The rest of the base hovers a micrometre or so above its own track.
  - Between rings the base is a flat facet, which lies about κL²/8 ≈ 0.6 µm off the bent ski's arc. That is the same scale as the onset. But halving the ring spacing cut the residual at the prediction only to 4–8e-3, and iterations to 3.44 from 3.68. So facets are part of the cause, not all of it.
  - Integral readings do not see this banding (μ, sinkage and the stands all converge in cell and ring spacing). But it decides where along the base a flat ski's load lies, at the 1 cm scale. Open.
- **Tried and dropped.**
  - Rounding each block's law over its columns' depth spread. It had no effect, because that spread is about 1 µm on a flat base.
  - Writing a block's memory to all its columns at its own depth. It gave the same iterations, so a memory mismatch was not the cause. Per-column commits replaced it, because the contact is decided at the micrometre.
- **Off by default.** It halves the cost of the costliest case and leaves every reading in place, but it changes the digests. Its jitter is not understood, and the skier set and the other snows are not yet compared. To turn it on: `coarse: 5` (benches: `COARSE=5`, `COARSE_N`).
  - **Standing (2026-12-16):** the blocks now run in the snow's frame on slopes and curved terrain too, and the whole suite has been compared with them, skier set and other snows included ([0024](0024-columns-on-steep-terrain.md), "The coarse blocks in the frame"). Readings hold, and the mean cost falls 2.70 → 2.18 RT. They stay off: the soft new-snow stand needs 4.35 iterations against 2.52. Also, a block reads one column's memory for all k² columns, and its stride test does not look at how the memory varies, so an old track's edge across a block is sampled, not resolved.
  - **Standing (2026-12-16, later):** **on by default** (`coarse: 5`, `coarse_res: 12`). The same day brought three changes ([0024](0024-columns-on-steep-terrain.md), "The memory test and the default"):
    - a memory test per block, which resolves an old track's edge and brings the soft stand back to 2.53 iterations;
    - a block lattice fixed to the unmoved grid;
    - tie rounding that does not depend on the origin.
    The last two were origin-invariance bugs, caught by the moved-origin test once blocks were on.
- **Tried and not kept: a longer step for a flat ski.** At h = 4 and 8 ms the flat runs keep their glide (μ 0.040), the stall (3.36 s), the glide-out (12.07–12.11 s), the dip (1.58 W) and the stands within 1–3 %. Stuben's sinkage was 0.12 / 0.10 / 0.09 mm at 2 / 4 / 8 ms. Cost per simulated second falls 5.3 → 3.6 → 1.3 ms/ms on the roller jump. But leaving a crest is not converged at long steps: the 150 m roller at 11 m/s flies 0.65 / 0.64 / 0.60 / 0.37 / 0.24 s at h = 0.5 / 1 / 2 / 4 / 8 ms. The step limit's 2 ms cap stays. (The 400 m roller jump landed 15° yawed at 2 ms and straight at 4 and 8 ms. A flat ski is nearly yaw-neutral (0019), so that landing is sensitive, and it says nothing about the step.)

## Rules and priors changed (under the user's 2026-12-08 grant)
- **Newton tolerance as a physical quantity.** Benches run with `TOL=1e-4` on the velocity correction and the residual instead of 10⁻¹². Results agree with the strict tolerance at ~4× lower cost. The world default is unchanged.
- **The column cell is a resolution parameter.** Results must converge as it is halved. It is bounded below by the grain scale.
- **Memory is transient and local:** forgotten farther than the reach (binding to farther ski end, 1.13 m on the GS ski) from the hull of the skis' outlines. Replaced a 2 s timer, 2026-12-08: 127 tiles at 8 m/s instead of 413, the same results, independent of speed.
- **Performance is a gate.** The contact must fit real time for two skis on the target desktop.

## Frozen column lists and the rounded law (2026-12-09)
**Why Newton stalled.** Not the law's kinks: a column whose centre crosses a crease between iterates changes face, and its force changes direction (at the edge, by up to 90° across the 8 facets of the edge corner, each ≈ 0.01 mm wide). The residual is then discontinuous at the 10⁻⁴ level. A finite-difference probe at ε = 10⁻⁸ returns noise there, and iterates churn until the face set settles (4–6 iterations, line-search stalls, retries). The crease filter removed the jumps but blunted the edge (withdrawn, constants).

**Frozen lists.** The first Jacobian evaluation of a step rasterizes as before and records, per lower triangle, its columns within `FREEZE_MARGIN` (40 µm) of contact. Every f64 evaluation of the step (line searches, the commit) evaluates those lists at the current pose, however far it strays, so a Newton iteration sees one function. A Jacobian evaluation records anew only when a vertex has moved more than `FREEZE_MOVE` (10 µm) from the recording pose. A column within twice that of a crease takes its depth under the highest of the nearby lower planes (the convex section's true surface), so only its force direction is frozen and the depth stays continuous. 50 µm and more breaks ice (the hold spins out): its contact strip is ≈ 40 µm deep.

**Rounded law.** The onset corner (slope 0 → k_e at δ_p) and the reload/virgin crossing (k_e → p_v′ at δ*) are C¹ blends over ±ε, ε = `COLUMN_ROUND` = 1 µm, as is the crush weight χ and the swept reload. Each corner adds k_e·c(u) with c(u) = (u+ε)²/(4ε) − max(u, 0): the ramp's box filter of half-width ε. p moves by at most k_e·ε/4, only within ε of a corner. The user accepted the rounding (2026-12-09: "behaviour feels right" over micrometres).

**Exact wet hull.** Ring-to-ring edge crossings of the surface are included, so the sweep scan's reach is `SWEEP_MARGIN` alone, not a ring spacing more.

**Results** (`bench/perf.sh`, 41 scenarios across speed 0–45 m/s, edge 15–65°, eight snows, slopes, headings to the fall line, waves, skids, holds; 4 threads, same host, back to back):

| | mean RT | worst 60 Hz frame | Newton its (carve 15 m/s stuben) | behaviour |
|---|---|---|---|---|
| before | 3.56 | 45.8 | 4.81 | — |
| frozen lists + rounding | 2.32 | 33.2 | 2.32 | same readings within 0.1–0.5 m in R_path; hold on ice 2.0 → 1.1 mm |

The reference tier agrees with the recorded values on every gate (identity native = WASM; carve 8 m/s across cells and steps; carve 40 m/s 26.7 m; speed 14 m/s 37.3 m; skid 45 m/s drag 0.391, side 0.587; rig skid). **Correction (2026-12-09 d): not Tada.** From this change until 2026-12-09 d the machining bench gave F_c/N 0.147 at 30° (0.255 tan Ψ) against 0.711, and the report showed it; it was misread as a match. The cause was the bench, not the contact: it committed without `begin_step`, so every commit evaluated on the frozen lists recorded at its first commit, at another pose. The bench now runs the step protocol, and `commit` asserts that `begin_step` ran. Tada matches again: 0.407 / 0.713 / 1.068 / 1.777 at 0.25 mm. Hold drift 1.137 mm from 1.5 to 3 s (was 1.146 frozen-only, 1.328 before: the old figure was not converged at 10⁻⁶, constants).

**Serial work off the critical path (2026-12-09 c).** On 4 threads a third of the step was serial, mostly the imprint (raises, `forget`, `settle`: 0.47 / 1.19 / 1.0 ms per step in the 15 m/s carve, the 45 m/s carve and the 45° skid). On a desktop with more cores the serial part is what remains, so it was cut first. Results bit-identical (golden at 1 and 4 threads, native = WASM):
- A raise at or below the column's memory is a no-op (the memory keeps the max), so the commit drops it, in parallel: 8 500 → 4 600 raises per step in the carve. The rest are applied per element in parallel. A cell's δ_p is stored as the bits of a non-negative double, which order as its value, so a raise is an atomic integer max; tiles are made first and their cells allocated by the thread that first writes them.
- `settle` keeps a list of tiles with pending patches instead of scanning every tile, rejects by bounds before the separating-axis test (with each region's edge normals computed once), and writes tiles in parallel. Which patches it writes does not change a result: a pending patch reads the same through the `Reader`.
- The next step's regions (each element's wet hull) are computed in parallel in the commit.
- `forget` decides each tile from unit edge normals (a multiply-add per edge) and calls the exact `outside` only within rounding of the reach.
- The pool wakes workers only if one sleeps (the wake was a futex call on every job), and claims indices longest first by their last duration, so a contact element does not start last.

Imprint per step (4 threads): 0.18 / 0.27 / 0.50 ms. Interleaved runs (best of 3, ms per step): 15 m/s carve 2.33 → 2.09, 45 m/s carve 3.66 → 2.66, 45° skid 4.39 → 4.14. Single-threaded cost is unchanged in the carve: the work moved, it did not shrink. Phase times and the serial/pool split print with `POOLSTAT=1` (`edge_core::stats`). Building for x86-64-v3 (AVX2) gives identical results and no speedup: the dual-number code is bound by moving its 104-byte numbers, not by arithmetic width.

**Two jumps left in the residual (2026-12-09 d).** Most retries, on ice above all, came from two places where the force jumped between evaluations of one step. Both were found by evaluating the top term of a failed step's jump report at u and at u + 10⁻⁸·d.
- **The recording pass and the frozen pass disagreed in the crease band.** The frozen pass takes a column near a crease to its depth under the highest nearby lower plane, as above. The recording pass, at the same pose, took it under its own triangle. Across a twisted quad these differ, so the residual changed where a Jacobian evaluation recorded anew and the line search went on with the frozen lists. The recording pass now takes the frozen pass's depth (`lower_plane`, shared). `COL_CHECK_FROZEN=1` compares the two passes at every recording and prints any difference.
- **The swept reload ignored the column's memory.** A column swept to b below its current depth reloaded elastically from F(b), even where its own memory m was deeper than F(b). The branch then switched to the column law (from m) where b crossed δ, and the force jumped by k_e·(m − F(b)). The reload now applies only where F(b) > m. Otherwise the memory holds, which is the max of the two, so the branches meet where they switch. The old branch overstated a column's pressure wherever it was already crushed deeper than the sweep reached, so ice gripped a little too well.

Perf suite, 4 threads, back to back: retries 108 → 31 over the 41 scenarios; mean RT 1.91 → 1.83; worst 60 Hz frame 31.2 → 16.9 (the 45 m/s carve on ice: RT 6.30 → 3.51, 56 → 10 retries). Behaviour:
- **15 m/s carve on ice:** R_path 24.2–25.3 → 24.9–25.8 m over four grid offsets (DY 0–375 µm), R_e 22.5 m. Less grip, from the reload fix.
- **Hard snow:** unchanged, 22.8–23.1 → 22.9–23.2 m.
- **Hold drift on ice:** 1.1–5.6 → 2.3–4.5 mm over the same offsets. Both are lattice noise.
- **Load cv:** rose on the 45 m/s ice carve (0.046 → 0.196) and the 30 m/s 50° carve on hard snow (0.097 → 0.186). Both are the launch transient, a 20–30 Hz oscillation that decays through the window (ice, by quarter: 0.33, 0.18, 0.09, 0.056). It is not sustained chatter: every variant ends at ≈ 0.05. It is not converged in h (0.196 / 0.112 / 0.061 at h = 1 / 0.5 / 0.25 ms). The old retries damped it: each split step restarts BDF at first order.

The reference tier after both fixes matches its records within their spread, with three shifts, all in runs dominated by swept columns (the reload fix): the `all` sweep at 40 m/s gives R_path 27.3 m against 27.0, the `all` sweep in the 45 m/s skid gives drag 0.387 and side 0.582 against 0.391 and 0.588, and the rig skid bench gives 9.53 / 9.62 / 9.58 m/s² against 9.49 / 9.57 / 9.51. The hold drifts 0.955 mm at 0.3 s and 1.135 mm at 1.5 and at 3 s (no creep). Identity native = WASM, de25e85b565122bd at 1000 steps.

**A stalled Newton fails at once** (`NewtonSettings::stall_iters`, 3). Every remaining failed step stalls the same way. The line search finds no descent, the iterate moves less than the tolerance, and the next iteration computes the same direction again: the frozen lists, and so the function and its Jacobian, have not changed. It went on doing that until the 40th iteration, then retried. Now it fails after 3 stalled iterations in a row. Retries and behaviour readings are the same at 2, 3 and 5 on the retry-heavy scenarios. At 3 they are identical on all 41, as are Newton iterations, so no stalled step ever recovered. Only time changes: the 45 m/s ice carve goes from RT 3.51 to 2.80 (worst frame 8.2 → 5.9), and the 30 m/s 50° carve on hard snow from 3.40 to 2.96 (8.1 → 4.5). Suite mean RT 1.85, worst frame 16.9: the 30 m/s carve over 5 cm waves, whose landing is not a stall (Open).

**Where the fresh-snow skid's time goes (2026-12-09 e).** The skid at 10 m/s and 30° slip in fresh soft snow is the slowest scenario: 116 000 recorded and 254 000 frozen column evaluations per step, ten times the skid on stuben, because the base sinks and wets. `POOLSTAT=1` prints the counts (`stats::COUNTS`). A recorded column costs ≈ 40–50 ns, a frozen one ≈ 14 ns. Most recordings are the one each step needs (`begin_step` clears the lists, and the ski has moved 20 mm). Of the later Jacobian evaluations, 73–79 % stay within `FREEZE_MOVE` and reuse the lists.
- **Kept:** each pending patch stores its plan bounds. `Reader::get` recomputed them for every pending patch of a column's tile on every read, a quarter of the recording pass. Single thread, ms per step: fresh-snow skid 25.9 → 21.7, 20° skid on stuben 12.2 → 10.7. Bit-identical.
- **Tried, not kept:**
  - A wider freeze (`FREEZE_MARGIN`/`FREEZE_MOVE` 80/30 µm) breaks ice: the 15 m/s carve spins out (slip −33°), and at 200/90 the hold slides 2.4 m. It is limited by the frozen force direction at the edge, not by the margin. The fresh-snow skid gained only 14 %.
  - Raises only in the commit's pass (a raises-only rerun at the commit): fresh snow −2 %, carve +3 %.
  - The crease-band test by squared distance (no root, no division): 2–3 % slower.
  - A rate-based Newton stopping test (θ/(1 − θ)·‖d‖): most steps already converge in two iterations, and it cannot fire before the second, so it saves none.

**Chord iterations** (`NewtonSettings::chord`: reuse the factored Jacobian after a full step that cut the residual more than 10×; converge on a chord step only if it cut the residual below 0.25 of the last) save 12–15 % and are off by default. Re-tested 2026-12-09 e on the suite: mean RT 1.65 → 1.57, worst frame 16.0 → 11.1, but behaviour moves on stiff snow. The 15 m/s carve on hard snow went from 0 to 4 retries, with R_path 23.0 → 23.7 m (its grid-offset spread is 22.8–23.2). The 45 m/s carve on ice went from 10 to 17 retries. A chord step skips the Jacobian evaluation, which is where the frozen lists re-record, so the lists serve iterates beyond `FREEZE_MOVE`. They stay off.
**Chord gated on the lists** (2026-12-09 h; since 2026-12-09 m every pass records past `FREEZE_MOVE`, so the gate always holds and is gone). That defect is now removed. Each element notes whether its last f64 pass ran on lists recorded more than `FREEZE_MOVE` away (`ForceSystem::chord_ok`). A chord step is taken only when no element did; otherwise the iteration is full and re-records. A chord iterate then sees the function a full iteration would. At Newton tolerance 10⁻⁷ and 10⁻⁸, gated chord and chord off agree to 0.1 m on the 15 and 45 m/s ice carves and the 30 m/s, 50° hard carve, at 10–13 % less cost. The old chord read 28.8 m on the 45 m/s ice carve against 27.9. The same runs show that the bench tolerance of 10⁻⁶ is not converged on ice: the 15 m/s ice carve reads 25.8 m at 10⁻⁶ with chord off, 25.0 at 10⁻⁷ and 10⁻⁸.
Adopted for the column benches: tolerance 10⁻⁷ with gated chord (`COLUMN_NEWTON_TOL`, `COLUMN_CHORD`). One-ski suite against 10⁻⁶ without chord: 83.9 → 79.8 ms per step summed, retries 15 → 16. Carves cost 10–17 % less, skids up to 8 % more. Readings are unchanged except where 10⁻⁶ was not converged: 15 m/s ice carve R_path 25.8 → 25.0 m, ice hold drift 3.8 → 2.7 mm. Two skis: the 45 m/s skid 5.94 → 5.83 ms, the 45 m/s ice carve 5.02 → 4.40 (retries 9 → 3), the 30 m/s skid 5.99 → 5.47, the 50° hard carve 4.31 → 4.15. Golden's readings are unchanged at their printed precision, with more (cheap) iterations counted. Reference tier: every gate as recorded (native = WASM; carve ladders; 40 m/s carve 26.7 m; skid 0.391/0.588; Tada; rig skid), except two records the tighter tolerance moves. The `all`-sweep 40 m/s carve reads 26.8 m against 27.3 (now nearer `sil`'s 26.6). The −170 N hold drifts 1.195 mm at 1.5 and 3 s against 1.135, still with no creep.

**A 2 ms step at speed** (2026-12-09 e, `perfsuite` `H`, 4 threads; RT is wall time per simulated second). With the frozen lists, is h = 2 ms cheaper per simulated second above 20 m/s than 1 ms? Only where nothing is stiff or sudden:

| Scenario | h = 2 ms | h = 1 ms | h = 0.5 ms |
|---|---|---|---|
| carve 30 m/s, 35°, stuben | RT 1.67, R_path 26.1 | 2.54, 25.6 | 3.72, 25.9 |
| carve 45 m/s, 35°, stuben | 2.21 (7 retries), 27.6 | 2.70, 27.0 | 3.98, 27.3 |
| carve 30 m/s, 50°, hard | 3.68 (5.7 its/step), 24.7 | 2.91, 23.2 | 3.89, 23.0 |
| carve 45 m/s, 35°, ice | 4.82 (18 retries), 28.2 | 3.12, 27.7 | 4.05, 27.2 |
| wave 5 cm, 30 m/s | 7.89, landing frame 58, slip 24° | 3.61, 49.1 | 5.31, 43.6 |
| skid 45 m/s, 30° slip | 2.00, same drag and side force | 3.20 | 6.05 |

- On ice, hard snow and over waves the 2 ms step costs more (retries, more iterations), and the behaviour changes: R_path moves 1.5 m on hard snow, and the wave landing loses its line. The bench rule stands: h ≤ 1 ms above ≈ 20 m/s. At 1 ms R_path is within ≈ 0.5 m of 0.5 ms.
- Waves are the exception at 1 ms too (R_path 49.1 against 43.6 m at 0.5 ms): an airborne ski lands with 30 mm of travel per step.

**Desktop estimate** (2026-12-09 e). From the uncontended `POOLSTAT=1` run (4 threads), per scenario: RT_d = (serial + tasks/(16·η₄·0.85))/(1.7·h), for a 16-core desktop at ≈ 1.7× this VM's single-thread speed. η₄ is the measured 4-thread efficiency (tasks/(4·time in pool), 0.89–0.95), taken 15 % lower at 16 threads. This ignores the pool's wake latency at 16 threads, so it is optimistic. One ski: every scenario below 1 (worst: wave 5 cm at 30 m/s 0.91, fresh-snow skid 0.81, 45 m/s ice carve 0.81, fast skids 0.80). Two skis (all work doubled): 13 of 41 scenarios above 1, worst 1.8, nearly all at h = 1 ms (≥ 30 m/s). The fast two-ski case is the budget to beat.

**Allocation and serial work** (2026-12-09 f). Same results bit for bit (golden unchanged) for all of these:
- **Depth clip.** Each triangle's raster row is cut to the span where the plane through its vertex depths lies above the law's floor (the depth no column can reach). Single thread, ms per step: wave 5 cm at 30 m/s 9.97 → 8.32, 45 m/s ice carve 7.24 → 6.80, fresh-snow skid 22.0 → 21.3.
- **Allocator contention.** On 4 threads, 17 % of samples were in glibc's allocator (arena locks between workers). Per-thread scratch buffers (`scratch::Buf`), the frozen lists and sweeps reused across steps: 4 %. 4 threads, ms per step: fresh-snow skid 7.31 → 6.42, wave 2.22 → 1.82, 45 m/s carve 2.54 → 2.06.
- **Serial work.** `POOLSTAT=1` now reports each phase's time outside the pool. On the 45 m/s skid (4 threads) the serial part fell from 0.78 to ≈ 0.4 ms per step: the commit's ring poses and section vertices are computed in the workers (0.21 → 0.06), and `forget` and `settle` test tiles against a hull with a cheap bounding test first, `forget` in parallel (0.14 → 0.02). What is left: the imprint's sweep and keep ≈ 0.07, settle ≈ 0.07, assembly ≈ 0.07, commit ≈ 0.06, factor ≈ 0.04.
- **Tried, not kept:** Dual vertices built only for triangles that need them (more instructions, no gain); an x86-64-v3 build (±2 %).

Desktop estimate after these: one ski, worst 0.71 (was 0.91). Two skis: 7 of 41 above 1 (was 13), worst 1.42 (was 1.8): the skids at 30 and 45 m/s (1.42, 1.38), the 45 m/s ice carve (1.42), the wave at 30 m/s (1.39), the fresh-snow skid (1.39), the 30 m/s 50° carve on hard snow (1.21) and the 45 m/s carve (1.03). The serial part is 9–23 % of the estimate.

**The patch inverse and the origin** (2026-12-09 f). `invert_bilinear`'s step test (|Δσ|, |Δτ| < 10⁻¹³) asked for plan precision below the roundoff of coordinates tens of metres out. On the 45 m/s skid, 3.7k of its 15.9k calls per step ran all 20 iterations (63 % of its iterations). Solved relative to corner a (exact differences): single thread, ms per step, 45 m/s skid 7.21 → 6.07, wave at 30 m/s 7.28 → 6.51, fresh-snow skid 18.9 → 18.3. Readings unchanged but for the chattering hard-snow sideslip (drift 569 → 575 mm). Desktop estimate: two skis worst 1.42 → 1.25 (8 of 41 above 1, most at 1.0–1.2). The same roundoff in the solver led to the floating origin (0012).

**What sets the Newton count on ice** (2026-12-09 f, 15 m/s carve on ice, 5.0 iterations per step against 2.3 on stuben). The first correction is 0.2–0.3 m/s, and each later Jacobian evaluation re-records the frozen lists, after which the residual jumps 5–8× (the lists from the last pose miss columns now in contact). Tried, not kept:
- Re-recording in the line search too, at trial poses beyond 10 or 40 µm: 4.97 / 5.12 iterations, and more retries on the 45 m/s ice carve (10 → 16 / 28).
- A constant-velocity guess instead of the linear extrapolation (vₙ instead of 2vₙ − vₙ₋₁; also halfway): 7.3 / 6.6 iterations on ice, 4.1 / 3.8 on stuben.

The guess also showed a bias. With the constant guess the ice carve's R_path is 27.0 m at `FREEZE_MOVE` 10 µm, 26.2 at 5 and 24.8 at 2. With the default guess it is 25.4 / 24.9 / 25.3, and its grid-offset spread (`DY` 0–333 µm) is 24.6–25.7. So the frozen lists bias a stiff contact when the iterate approaches from far, and the default guess sits at the converged value. After a poor guess (a landing, a sudden input) the bias lasts only the few steps the guess stays poor.

**The serial part is now the largest lever** (2026-12-09 f). In the desktop estimate the main thread's work outside the pool is ≈ 45 % of a fast scenario: on the 45 m/s carve, 0.44 ms of serial work per step against 0.54 ms of scaled parallel work. Each 0.1 ms per step saved lowers the two-ski estimate by ≈ 0.12 at h = 1 ms. (`perfsuite`'s serial share is of the 4-thread wall time, 17–21 %.) Per step on that carve, 4 threads, ms:
- assembly 0.10;
- commit 0.09;
- imprint sweep and keep 0.06;
- settle 0.05;
- factor 0.05;
- line search 0.02;
- forget 0.01.

The assembly's term outputs (2.6 KB each) were moved twice per Newton iteration into fresh allocations, and the main thread scaled every block and looked up its index. They are now filled in place by the workers (`par_fill`): serial assembly 0.088 → 0.075 ms per step, ice 0.156 → 0.132 (bit-identical). Next candidates: a tile map sharded so that sweep, settle and raises run per shard in parallel; the commit's remaining serial merge; a faster block factorization.


**Two skis** (2026-12-09 g). `perfsuite` with `PAIR=stance` (m) builds both skis on one carriage (`Corner::build_pair`). Measured at 0.25 m, 4 threads: carves cost exactly 2× one ski, but the 45 m/s skid cost 2.84× and the fsoft skid 2.33×. In a parallel skid the trailing ski crosses the leading ski's track (≈ 75 % band overlap at 30° slip). The leading ski's swept patches then lie under the trailing ski, so settle must write them into columns: ≈ 107 k columns per step at 45 m/s, settle 0.10 → 1.6 ms per step. The patches of one crease line tile their strip without overlap (89 % of writes deepen a column), so no write is redundant.

Asked (the user's idea): the track is flat, so could the trailing ski integrate it as a surface, as the leading ski's sweep does, instead of as columns? That is what the pending patches already are: the reader evaluates them where nothing has written them yet. The cost is in turning the surface into per-column memory, which the trailing ski's contact needs because its law is nonlinear per column (reload from the memory, crush past it). Integrating the trailing ski over the planar track in closed form would remove settle and the per-column passes over the track. It needs a second contact path: the column law integrated over a triangle against a planar memory, with the memory's edges and the max of several patches. That is the closed form measured above, in its harder case (memory present). Not pursued; kept as the option if two-ski skids dominate the frame budget. Done instead:
- The patch inverse in closed form: σ is the stable root of the quadratic (b×w)σ² + (b×c − q×w)σ − q×c = 0, and τ follows by projection. Newton took ≈ 3.1 iterations, the last only to confirm. Reader and settle share it, so a column reads the same before and after it is written. Golden changed only in the digest's low bits; native and wasm agree.
- Forget and settle once per step for all skis (`Snow::finish_step`, after every imprint), with every ski's regions: a write is a max and a pending patch reads as written, so results are unchanged. A union-bounds test skips the per-element regions for the tiles of the tracks behind.
- Serial work into the pool. Per body, the inertia entries ride in the force terms' parallel fill. The term merge is split over ≤ 4 workers by block and variable ranges, each sum in output order (bit-identical at 1, 3, 4 threads). Settle classifies pending tiles in parallel chunks.

Two-ski 45 m/s skid, 4 threads: 6.5 → 5.6–5.8 ms per step. Main-thread work per step: assembly 0.157 → 0.027 ms, settle 0.213 → 0.09, imprint 0.44 → 0.30. On ice: assembly 0.356 → 0.060. The 4-thread wall time moves little: the pool was already busy. The desktop estimate counts pool work over 16 threads, so moving it there is what helps.

**Two discontinuities left in the column force** (found on the 45 m/s ice carve, two skis: 41 retries per 1000 steps, 9 with one ski). Each failed solve ends with α = 0 and the probe 10³–10⁷× off. One column term's force steps by 0.1–1.3 N between u and u + 10⁻¹²·d (bisected with a per-column dump on both sides):
1. **Fixed (2026-12-09 m, below).** `swept_depth` extrapolates the patch's height along its tangent plane, dividing by the normal's z. On a near-vertical patch (a crease moving almost along z) this diverges: −92 m on one side, a large positive value on the other. One side skips the column as reload-free, and its raise would write F(b) for that b as memory; the other side gives it 0.56 N. Clamping to the corners' heights was tried and withdrawn. It changed ordinary results (45 m/s skid load 994 → 979 N), because on a nearly flat patch extrapolating past the corners' narrow z range is the correct continuation, and ice retries rose (9 → 13, 41 → 48). A fix should act only where the slope diverges, without a threshold jump; for instance, the deepest corner taken smoothly as the patch turns vertical.
2. At b = δ the swept column switched between two branches: the reload from F(b), and the plain law with its own memory m. These met only away from the law's rounded corners. Where b lay within ε of the crossing δ*(m), the plain law carried the corner's rounding and the reload did not. The gap was up to |k_e − p_v'|·ε/4: 2·10⁵ Pa a column on ice, where k_e = 10·H_V = 9·10¹¹ against p_v' = 9·10¹⁰. The reload branch also had no crushing friction, while the plain branch past δ* had it in full. **Fixed:** one law with the memory M = max(m, F(b)), linearised over T in both δ and M (`ColumnEval::pressure_dp`, `crush_weight_dp`; F(b) over T). Above b the column reloads from F(b), below it crushes, and the rounding and crush weight are the plain law's, so nothing switches at b = δ or at F(b) = m. The frozen filter (skip when b > δ and the reload is zero) stays exact, since such a column has zero pressure under the one law too. Measured (4 threads): retries over the one-ski suite 40 → 14, two-ski 45 m/s ice carve 41 → 9; one-ski suite 89.2 → 87.5 ms per simulated step summed. Paths, slips and drags are unchanged within 0.4 m, 0.02° and 0.001, except the 15 m/s ice carve's R_path 25.4 → 25.8 m and the 30 m/s wave5 carve's 50.4 → 49.1 m (airborne half the time). The ice hold drifts 3.0 → 3.8 mm in 1 s (4.1 → 4.3 on hard snow). Jacobian check (`coljac`) 1.2·10⁻⁵ relative. Desktop estimate, two skis: 6 of 41 scenarios above real time (was 8), worst 1.34 (was 1.59), mean 0.67.
Both were about 2 % of an element's force for one step: invisible in behaviour, but each cost a retry (≈ 3 steps of work).

**An undamped mode, damped only by the step** (found checking the unified law). The 10 m/s, 30° slip, 20° edge skid on hard snow showed its load cv rise 0.006 → 0.062. The whole variation is one mode at 22–30 Hz: the carriage bouncing on the snow's elastic reload (51 kg on ≈ 1.3·10⁶ N/m). The rig has no vertical damper, and a column reloading below its memory dissipates nothing, so the mode's damping ratio is ≈ 0.002 (h = 0.25 ms: std 273 → 197 N over 1 s). Backward Euler damps it numerically by about ωh: at the suite's h = 2 ms it decays within the launch, at smaller steps it does not. Load cv by step, same law: 2 ms 0.006 (old law) / 0.062 (one law), 1 ms 0.84 / 0.84, 0.5 ms 0.11 / 0.10, 0.25 ms 0.47. The two laws agree once the step is small; the old one only damped a little more at 2 ms. A crush weight stepping at δ* instead of ramping over the reload band made it worse (0.195): the friction then switches over ±ε as the carriage bounces. So the per-step load cv of a skid at h = 2 ms measures the integrator's damping, not the snow. What is missing is physical damping. Under a skier the legs supply it. In the snow, Theile et al. 2009 measured a delayed recovery (τ ≈ 21 ms, `KE_SURFACE`) that is not modelled; as a Kelvin term it would be overdamped at 25 Hz (τω ≈ 3.4). Open: the game's skier model should carry the legs' damping, and the snow's delayed recovery is a candidate for the law. Until then, behaviour readings at a step other than 2 ms are not comparable for skids on hard snow.
A diagnostic damper on the carriage's velocity along the snow normal (`Drive::c_n`, `CN=3000` in `perfsuite`, ζ ≈ 0.2, default 0), over the one-ski suite: every skid's load cv 0.06–0.82 → ≤ 0.007, Newton iterations summed 110 → 103, drags and slips unchanged within 0.005 and 0.1°. It is not a leg, though. It damps the carriage's absolute motion, not its motion relative to the ski, so it also resists settling and terrain following. The ice hold drifts 3.8 → 11.3 mm, the hard traverse 4.3 → 7.3 mm, the wave15 carve's R_path 23.6 → 28.3 m (wave5 at 30 m/s improves, 49 → 29 m). The e65 carve's R_path stays 27 m against R_e 13 m with its load steady, so that flag is not the bounce. A fix belongs in a skier model with legs (body mass on a spring-damper over the boots) or in the snow (the delayed recovery), not in this damper.

**The step above 20 m/s** (2026-12-09 h). `perfsuite` runs h = 1 ms above 20 m/s. One ski at h = 0.5 / 1 / 2 ms (4 threads; ms per step; R_path or drag/side):
- 45 and 30 m/s skids: drag/side 0.390/0.587, slip 29.9° at every step. The cost per simulated second at 2 ms is 0.56× that at 1 ms.
- 45 m/s carve: R_path 27.3 / 27.0 / 27.6 m, 0.69×, 5 retries at 2 ms. 30 m/s carve: 25.9 / 25.6 / 26.1 m, 0.59×.
- 45 m/s ice carve: 27.1 / 27.9 / 28.2 m, 0.80× (6.9 iterations a step). 30 m/s, 50° hard: 22.8 / 23.3 / 23.1 m, 0.79×.
- 30 m/s carve on 5 mm waves (airborne half the time): slip 7.9° / 13.5° / 31.7°, R_path 43.5 / 49.1 / −19.4 m, and 4.4× the cost at 2 ms. Landings are not converged in h at any of these steps.

So at h = 2 ms steady skiing holds to ≈ 4 % in radius and exactly in skids. That is not a licence: the bench rule (Open, `sil-lines`) keeps h ≤ 1 ms above 20 m/s, since the skipped cross-ski edges cut ≈ 10 µm at 80 mm per step, and the README plans a 1–2 kHz step. The two-ski scenarios above real time (all at 30–45 m/s) must get there at 1 ms. A step split on an acceleration jump (BE's local error, h²/2·|Δa|) would resolve landings. It would also resolve the undamped bounce above, which the 2 ms step now damps numerically, and chase its ringing. Both wait on where the physical damping comes from (legs or the snow's delayed recovery). The suite stays at 1 ms above 20 m/s until then.

**Settle per column** (2026-12-09 h). In the two-ski 45 m/s skid, settle was ≈ 16 % of the pool's work: per column, a bilinear inverse, the memory law and a locked max. The inverse's point-independent part is now done once per patch (`Bilinear`, the same operations in the same order, so bit-identical, and shared with the reader). Settle writes with a plain load and store, since it runs one task per tile (`Tile::raise_owned`). The column law keeps its linear hardness instead of scanning its layers per call. 45 m/s two-ski skid 5.83 → 5.53 ms per step (median of 5, interleaved); golden bit-identical.

**Commit per element** (2026-12-09 i). A ski has 233 rings of 22 vertices. The commit used to copy every vertex into the ring memory, then take each ring's outline points, on the caller. It then ran a second pool job for the regions ahead. Each of these needs only the element's own rings, plus one neighbouring pose at each end for the outline's chord. All of it now runs in the element's commit task, and the vertex buffers alternate rather than being copied. Same operations in the same order: golden bit-identical. Two-ski 45 m/s skid: commit 0.58 → 0.41 ms per step, its serial part 0.14 → 0.05. Desktop estimate 1.22 → 1.18 (median of 6, balanced order).

**The desktop estimate, simulated** (2026-12-09 i). The estimate so far scaled the 4-thread pool time by 4/16 at 85 %. With `POOLSTAT` the pool now also records, per job, the makespan its tasks (as timed) would take spread longest first over 16 threads (`stats::pool_sim`). The new estimate is (serial + sim16/0.85 + the 4-thread job overhead) / 1.7 / h. Two-ski suite: 8 of 41 above real time, worst 1.64 (wave15, a stress case), 45 m/s skid 1.58, mean 0.74. The old model gave 5, 1.24 and 0.59. The difference is task granularity. Each ski ran its own jobs over its 31 elements, so each job waited on that ski's busiest element (about 70 µs in the 45 m/s skid, against 24 µs on average).

**Stages across systems** (2026-12-09 i). `ForceSystem::stage_tasks` / `stage_task` expose the per-element parts of `begin_step` and `commit`. The world runs every system's tasks for a stage in one pool job (`system::run_stage`), then calls `begin_step` / `commit` for the rest. A system stepped without the world, as in the benches, runs its own. With two skis, each ski's busiest element now overlaps the other's. Bit-identical. 45 m/s two-ski skid: jobs per step 15.4 → 13.4, simulated 16-thread pool time 1.37–1.42 → 1.31 ms.

**Pending patches in an arena** (2026-12-09 i). In the 45 m/s two-ski skid, 60 % of the patch-tile entries are never written. They lie in the tracks, away from where a ski stands next: 2,400 tiles held 44,000 pending entries of 128 bytes. Each step pushed 1,400 new ones on the caller, with 176 reallocations. Patches are now stored once in an arena. A tile lists their indices, each with the patch's plan bounds rounded outward to f32. The arena drops unlisted patches once it is twice what is listed, keeping order. A read checks the f32 bounds before going to the arena: 36,600 of 63,000 reads per step walk a pending list, but only 0.1 % of the entries they check hold the column. Settle no longer re-hulls the regions ahead, which are already hulls. Bit-identical. Serial imprint 0.30 → 0.26 ms, begin 0.86 → 0.82 ms, task sum −2 %. `POOLSTAT` now also prints the simulated 16-thread time per phase (`SIM16`).

**Station Jacobian in closed form** (2026-12-09 j). A contact ring's pose map (`Station::pose`) was differentiated by seeding both nodes' states with Dual<12> and running the map: ≈ 7 % of the CPU in the 45 m/s skid. It is now written out. With φ = log(R_aᵀR_b) and the interpolated frame R_w = R_a·exp(wφ), the frame turns by δθ_w = (I − A)δθ_a + A·δθ_b, where A = w·R_a·J_l(wφ)·J_l⁻¹(φ)·R_aᵀ. The point is the Hermite blend of the node increments, less [R_w·c_off]×δθ_w. A unit test compares it with the dual version on bent and twisted elements, including below the series threshold: they agree to 10⁻¹². `coljac` is unchanged (1.24·10⁻⁵, the finite-difference noise). The results change at rounding level only: golden summaries are identical, the hashes re-blessed. `J_l` uses the deterministic sine, so native and WASM stay identical (columns and stations). 45 m/s skid, 4 threads: wall 4.86/5.03 → 4.49/4.83 ms (best/median of 5), residual+Jacobian task time −7 %, line search −20 %.

**Dual vertices lifted when read** (2026-12-09 j). A Jacobian evaluation filled every vertex of the element over Dual<12> (≈ 150 vertices of 312 bytes) and zeroed as many forces, then lifted every vertex of each ring in contact. The contact reads a few of each ring's 22 vertices (the edge's on ice). A vertex is now lifted and its force zeroed when first read. The buffers are not filled: `Buf::take_len` hands back what its last user left, and every read goes through the lift. A run with the unlifted entries set to NaN gives the same golden and suite results. Bit-identical. 4 threads, best/median of 5, ms per step: 45 m/s ice carve 3.70/4.12 → 3.58/3.93, 45 m/s skid 4.88/5.16 → 4.70/5.04, 65° carve 6.77/7.17 → 6.51/6.92. `POOLSTAT` also prints each phase's summed task time and summed longest task (`TASKS`).

**Tried and withdrawn: folding the line-search trial, exact band derivatives** (2026-12-09 k). *Ice Newton.* An ice carve takes 5–6 iterations at a steady ratio of ≈ 0.1. Rounding the edge corner finer (16 or 32 segments instead of 8) changes the iterations by less than the noise (6.16 / 6.35 / 6.25 at 15 m/s), as do a wider `FREEZE_MARGIN` (120, 300 µm) and zero friction or crush friction. So a smooth edge would not speed up ice. *Folding the trial.* The line search's full-step residual looked like a pass the next Jacobian repeats. It is not: the pass cache hands that pass to the Jacobian at the same pose. It repeats only when the step moved more than `FREEZE_MOVE` and the Jacobian records anew. Letting the trial record there instead (the cheap form of folding it into the Jacobian) changes the function within an iteration. On the two-ski 45 m/s ice carve, retries went 3 → 12 per second and time +18 %. (Adopted in 2026-12-09 m, once the swept-depth jump was gone; see there.) A full fold has the same defect and turns chord steps into full ones. *Band derivatives.* A crease-band column takes its depth from the highest nearby plane but was lifted with its own triangle's derivative. Lifting it with the bounding plane's derivative instead leaves the residual bit-identical and the Jacobian exact. It took Newton iterations −1–2 % on golden, but the time was neutral or worse: 15 m/s ice carve 4.92 → 5.60 ms (best of 5), the rest ±3 %. Neither is kept. The same 15 m/s ice carve gave R_path 26.3 and 28.0 m on the two runs: the same function, only the Newton path differed. That reading is not converged in the solver tolerance (an open flag).

**Cell size by snow, measured** (2026-12-09 k). Could a coarser cell, set continuously from the snow's properties, keep behaviour? `perfsuite` takes `HV` (N/mm³, a Mössner snow) or `SNOW`, and `colmachining` takes `HV`. One ski, H_V = 0.2, 0.67 (Stuben), 2, 6, 20, 90 and the three Federolf states, cells 0.25–2.8 mm. *Rig readings* (15 m/s carve at 35°, 45° skid, side-slip, holds) move ≤ 1 % from 0.35 to 1.0 mm on every snow. The 30 and 45 m/s Stuben carves are unchanged to 1.0 mm. Beyond 1.0 mm the Stuben hold and the hard-Federolf 65° carve shift. On H_V ≥ 6 the readings scatter 2–4 % between neighbouring cells with no trend, down to 0.25 mm: that is the run, not the cell. The hard-snow traverse hold drifts 4.00 / 4.19 / 4.27 / 4.88 mm at 0.25 / 0.35 / 0.5 / 0.7 mm. The 65° carve on H_V ≥ 2 washes out and chatters (load cv 0.6–0.8) at every cell down to 0.125 mm, so that flag is the undamped vertical mode, not resolution. *Sideways cutting* (`colmachining`, an edged tool pushed through the snow with no travel along its edge, F_c/N in units of tan Ψ at 700 N/m) is cell-sensitive:

| snow, Ψ | 0.125 | 0.18 | 0.25 | 0.35 | 0.5 | 0.7 | 1.0 mm |
|---|---|---|---|---|---|---|---|
| Stuben, 30° | 0.837 | 0.829 | 0.806 | 0.766 | 0.710 | 0.637 | 0.556 |
| Stuben, 60° | 0.648 | 0.644 | 0.637 | 0.652 | 0.582 | 0.468 | 0.304 |
| H_V 6, 30° | 0.755 | 0.684 | 0.610 | 0.500 | 0.440 | 0.293 | 0.061 |
| H_V 6, 60° | 0.586 | 0.538 | 0.470 | 0.309 | 0.151 | 0.012 | 0.112 |
| Federolf average, 60° | | | | 0.920 | 0.911 | 0.756 | 0.703 |
| Federolf hard, 60° | | | | 0.848 | 0.852 | 0.764 | 0.599 |

It converges to within ≈ 5 % once the cut depth spans about five cells. The cut depth goes as √(load/H_V): 1.1–1.7 mm on Stuben, 0.3–0.5 mm at H_V 6. So a stiffer snow needs a *finer* cell for this regime: ≈ 0.2 mm on Stuben, ≈ 0.06 mm on hard piste, ≈ 0.02 mm on ice, none of it affordable. The rig rarely enters the regime: travel along the edge sweeps the groove wall (the step sweep is continuous along the path), which is why its readings hold. It is a ski pushed sideways at a standstill or at very low speed: an edge set, the end of a hockey stop. Today's 0.5 mm is already 10–15 % low there on Stuben and 40–75 % low at H_V 6. *Cost:* coarser is cheaper on soft and medium snow (Stuben two-ski 45 m/s skid 1.45 → 1.10 → 0.94 desktop RT at 0.5 / 0.7 / 1.0 mm). On H_V ≥ 6 it is neutral or dearer, because Newton needs more iterations and retries. *Outcome:* no snow property predicts a coarser cell that keeps sideways cutting. The rule stays (`Snowpack::column_cell`). 0.7 mm on Stuben is the measured fallback: rig readings unchanged, sideways cutting a further −10 to −20 %. Resolving the cut on stiff snow needs sub-cell geometry at the edge, not a cell size (Open).

**Serial kernels, pool, and three coarsenings measured** (2026-12-09 l). Two skis, 4 threads; the desktop estimate is `desk2.py`'s simulated 16-thread figure.
- *Kept, bit-identical (golden, native/WASM identity).* The f64 residual's term outputs are written in place (line-search serial on ice v45 0.132 → 0.118 ms per step). The block LU keeps its block indices in the pattern instead of binary-searching them, and uses a dense 6×6 product and an all-columns `solve_mat`. `Lu6::factor`'s scale and the Newton inf-norm take six independent maxima: one 36-long chain of maxima had been a third of the 6×6 factorization. Factor serial 0.165 → 0.124 ms per step on ice v45 (`factorbench`). The pool now keys its claim plans by call site and size, reads the clock once per task, and sums task time per thread; no change on 4 threads.
- *x86-64-v3 (AVX2/FMA target).* Bit-identical (no fused contraction), but no faster: within 2 %, serial phases slightly slower. Not adopted.
- *Claiming cheap tasks in chunks.* An empty 150-index job costs ≈ 15 µs and a 600-index one ≈ 50 µs on the VM (`job_overhead`), and chunks cut that to 7 / 19 µs. In the suite they made things worse (wave15 wall +9 %, skid v45 in-pool overhead 0.15 → 0.38 ms). The settle and forget jobs index different tiles from job to job, so per-index predictions grouped heavy tasks. With single claims the real overhead (≈ 11 µs per job over the 4-thread LPT makespan) is unchanged, so it is mostly prediction and the end barrier, not the claim counter. Withdrawn.
- *Splitting contact elements* (`max_strips`: several contact elements on one beam element, each with its own rings, passes and bristle). The 16-thread makespan of the carves and waves is one element's record pass: ice v45's longest residual task is 0.52 ms of 6.5 ms. At most 5 strips per element, wave15 goes 1.42 → 1.20, but iterations rise elsewhere (hard e35 4.35 → 5.31, load90 4.07 → 5.09, presumably the extra bristles), ice v45 goes 1.20 → 1.39 and the suite mean 0.64 → 0.70. Withdrawn. Splitting an element's pass across tasks without changing its terms would be exact, but needs a stage before each Jacobian.
- *A recording stage before each Jacobian* (an element's recording pass split by strip ranges into ≈ 50 µs tasks, run as a pool job ahead of the terms and merged by offsetting the parts' ranges: bit-identical, golden unchanged). Per job on wave15, 16-thread makespans added up instead of shrinking: recording 126 µs + terms 135 µs against 260 µs for the terms alone before. Two jobs in sequence lose the overlap between the recording and the other elements' work. Only the waves are bound by one task at 16 threads. The 45 m/s skid and ice carve are bound by total work (terms makespan 178 / 126 µs against work / 16 of 163 / 110 µs). Withdrawn. To pay, the parts would have to run inside the terms' job, with an element waiting for or helping its own parts.
- *Speed.* 42–45 m/s cost the same within run-to-run noise (skid 1.29–1.51, ice carve 1.09–1.29): above 20 m/s the step is 1 ms whatever the speed, and the footprint and patch overlap set the work. `perfsuite` takes `V` (m/s).
- *Ring spacing* (measured fallback, not adopted). At 20 mm the suite mean drops 0.64 → 0.56 (skid v45 1.38 → 1.15, skid v30 1.27 → 1.07, wave5 1.29 → 1.16; wave15 unchanged). Skid readings match to three digits, and soft and Stuben carves to 0.1 m. Over the first second the 45 m/s ice carve and the 30 m/s hard 50° carve read worse (ice R_path 26.9 → 28.3 m, load cv 0.06 → 0.21). That first second does not converge in ring spacing at all: 5 mm gives R_path 27.7 m and cv 0.11. Over 3 s, every spacing from 7.5 to 20 mm gives the same load cv (ice 0.031–0.039, hard 0.026–0.031) and R_e within 0.7 m. 15 mm costs ≈ 10 % less than 10 mm. Kept at 10 mm: it is a coarsening, like the 0.7 mm cell, held back while accuracy is preferred. The sil-lines bound (≈ ring spacing / bending radius × travel / 4) is ≈ 10 µm at 20 mm and 45 m/s.

**Retries: a vertical ribbon, and stale lists in the line search** (2026-12-09 m). The two-ski suite retried 22 steps in its 41 s, 3 of them on the 45 m/s ice carve. A retried step costs about 3 steps of work inside one frame, so retries set the worst 60 Hz frames (1.9× the mean at the median scenario). Two causes, found with the retry log and a per-column dump on both sides of the jump:
- *The swept depth of an edge travelling along itself* (item 1 of the two discontinuities above). A carving edge moves along its own line. Its swept ribbon stands vertical over a plan sliver microns wide, and the tangent plane's n_z changes sign right where a clean carve converges. One column's swept depth went from 1.1·10⁻⁴ to −2850 m between u and u + 10⁻⁸·d. That switched it between no pressure (reloading within its swept memory) and 7.9 MPa. `swept_depth` now regularizes 1/n_z as n_z/(n_z² + ε²|n|²), ε = 0.05 (`RIBBON_EPS`). As the ribbon turns vertical the correction fades to nothing, leaving the parameter point's own depth. That depth lies between the start and end edges', which is all a sweep along itself cuts. Elsewhere the correction is the exact one times 1/(1 + ε²/cos²θ): 0.25 % on a flat patch, 0.5 % at 45°. Unlike the clamp withdrawn above, it leaves ordinary patches alone: the golden 45 m/s skid load moves 1006 → 1004 N with this alone (the clamp moved it 994 → 979).
- *Frozen lists far from their pose.* On fresh snow during the drop, a Newton step of 7–9 m/s (≈ 9 mm) put the line search's trial far from the lists' recording pose. The lists miss the columns the trial reaches, so the slope test saw too little force and accepted the step. The next Jacobian recorded anew and sent it back: a two-cycle with consistent probes, 40 iterations, then a retry. An f64 evaluation more than `FREEZE_MARGIN` (40 µm, the lists' own depth margin) from the recording now records anew (then at `FREEZE_MOVE`, below). Per step that is 7 of 276 frozen passes on the fresh-snow carve, 2 of 373 on the 45 m/s ice carve and 27 of 339 on wave15. The fold withdrawn above recorded the trial past `FREEZE_MOVE` (10 µm), which is nearly every first trial, and retries rose 3 → 12. At 40 µm only steps that stray are affected, and time is neutral (below).

Two skis, 4 threads, the whole suite (41 scenarios, 1 s each):
- Retries 22 → 1. The one left is on the 45 m/s ice carve: no jump at the failing iterate, with probes off at the 10⁻¹⁰ level, which looks like a face reassignment between records. Left as is.
- Worst frames: summed 218 → 165 RT, median worst/mean 1.89 → 1.60. For example, the 65° carve 14.1 → 5.2, the 15 m/s ice carve 9.2 → 4.4, the 20 m/s Stuben carve 7.7 → 2.8.
- Mean RT 2.25 → 2.16.
- Readings unchanged except the airborne wave carves (R_path 50.1 → 50.4 and 12.3 → 11.7 m, chaotic) and the ice hold (drift 3.95 → 2.60 mm in 1 s; it barely moves, so its ribbons are degenerate).
- The golden 45 m/s skid's load at 0.1 s moves 1006 → 976 N with both fixes: an instant in the launch, where the line search now sees the columns the trial reaches. The reference skid over its second half is unchanged (drag 0.390, side +0.587), as is every other reference-tier value.
- Native and wasm identical (columns digest 027a07e3167b5b55 at 1000 steps).

The largest worst frame left is the 30 m/s wave5 landing (24 RT, no retry). Its steps cost 21–29 ms against a median of 3.5 ms: 5–8 iterations over ≈ 1.3 M column evaluations a step (2.5 k columns per element) at 8.8 kN on two skis. The cost follows the contact area, and that load is a rigid carriage landing with nothing to absorb it. With the skier's legs, the peak would be lower and longer.

Desktop estimate after both fixes, two skis, interleaved with the previous build, best of 3:

| Scenario | Before | After |
|---|---|---|
| 45 m/s ice carve | 1.06 | 0.98 |
| 50° hard carve | 0.96 | 0.91 |
| wave15 | 1.45 | 1.31 |
| 15 m/s ice carve | 0.68 | 0.66 |
| wave5 30 m/s | 1.16 | 1.18 |
| 30 m/s skid | 1.24 | 1.24 |
| 45 m/s skid | 1.25 | 1.29 |

The 45 m/s skid's +3 % is near the noise; it is probably the regularization's extra dual operations per swept column. Above real time now: the two fast parallel skids and the two wave stress cases.


**`FREEZE_MOVE`, swept** (2026-12-09 m). With far line-search trials now recording anew, could Jacobian evaluations reuse the lists further than 10 µm? No. At 20 and 30 µm, the 15 m/s ice carve goes R_path 26.2 → 35.5 → 12.1 m, with slip −50° at 30 µm (the 45 m/s skid estimate 1.45 → 1.26, but that is moot). Going smaller shows no convergence trend on ice. At 10 / 5 / 2 / 1 / 0.5 µm the 15 m/s ice carve gives R_path 26.2 / 25.1 / 25.1 / 24.3 / 26.2 m, and the ice hold drifts 2.6 / 3.5 / 8.0 / 1.7 / 3.1 mm in 1 s. That is the ice readings' path dependence (the open flag above: one function, different Newton paths), not a bias of 10 µm. Stuben carves at 45 m/s and 65°, and the 45 m/s skid, agree at 10 / 5 / 2 µm. The 50° hard carve and the hard sideslip are within 0.7 m and 2 % there. `FREEZE_MOVE` stays at 10 µm.

**The trial records, the Jacobian reuses it** (2026-12-09 m). With the swept-depth jump gone, the fold withdrawn in (k) works: any evaluation past `FREEZE_MOVE` (10 µm) records anew. A full step's trial records, and the Jacobian at the same pose takes that pass from the cache, so an iteration costs one pass instead of a frozen trial plus a record. Every pass is then within `FREEZE_MOVE` of its lists, so the chord gate always holds; `chord_ok` and its flag are removed. Newton iterations rise 4 % over the suite (golden 954 → 1008, 1015 → 1129, 908 → 975), each cheaper. Desktop estimate against the 40 µm threshold, two skis, interleaved, best of 2:

| Scenario | 40 µm | 10 µm |
|---|---|---|
| 45 m/s skid | 1.34 | 1.19 |
| wave15 | 1.26 | 1.14 |
| 30 m/s skid | 1.20 | 1.18 |
| 45 m/s ice carve | 0.97 | 0.94 |
| 15 m/s ice carve | 0.64 | 0.64 |
| 50° hard carve | 0.88 | 0.89 |
| fresh-snow carve | 0.36 | 0.36 |

The whole suite, run in sequence: retries 1 → 0, mean RT 2.15 → 2.06, worst frames summed 161 → 152. Readings are within their known spread: Stuben within 0.2 m, and ice within the path dependence above (45 m/s carve 26.8 → 27.8 m, ice hold 2.6 → 4.8 mm). The reference tier is unchanged. Native and wasm are identical (columns 16d69a59dbc31343 at 1000 steps).

**What a deep carve holds** (2026-12-09 n). Is the 65° scenario's wash-out (R_path 27 m on R_e 13 m, load cv 0.34) chatter, resolution, or the model? Tools added to `perfsuite`: `FREE=1` (the drive pushes nothing sideways, so the snow alone turns the ski and the speed sets the demand r = v²/(g·R_e)), `STATIONLOG=1` (per-station load and forces), `LOAD`, `ERAD` (edge radius, µm), `CN` (a vertical damper on the carriage). One ski, 43 kg.
- **Not chatter.** On Stuben at 65°, CN = 3000 N·s/m takes load cv from 0.34 to 0.02 and leaves R_path at 27.6 m. On hard snow, 3000 and 30 000 N·s/m remove chatter (cv 0.06–0.2) and the ski still spins out or washes out as without.
- **Not the cell.** Stuben at 65°: R_path 27.6 / 27.9 / 27.7 / 27.9 m at cells 0.5 / 0.35 / 0.25 / 0.18 mm.
- **A grip cap** (converged step, below). The largest sideways/vertical snow force with R_path ≈ R_e:

  | snow | 45° | 55° | 65° |
  |---|---|---|---|
  | Stuben (0.67), groomed (1) | 0.79 | 0.97 | 1.02 |
  | H_V 3 | 0.77 | ≥ 0.81 | 1.04 |
  | hard (10) | 0.69 | 0.78 | 0.84 |
  | H_V 30 | 0.60 | 0.63 | 0.80 |
  | ice (90) | 0.51 | 0.50 | 0.55 |

  Past it the turn widens gradually (R_path up to 2–3× R_e, slip under 2°), with chatter on hard snow (cv 0.2–0.6): the ski washes out; it does not let go.
- **The hard-snow loss is the edge.** At 45°, r0.9: H_V 90 holds 0.51 / 0.69 / 0.75 with a 50 / 15 / 5 µm edge radius; H_V 10 0.69 / 0.80 / 0.82; H_V 1 0.79 / 0.82 / 0.82. With a sharp edge the cap barely depends on hardness. The `NORMAL` tune (50 µm) is dull on ice, as a real worn edge is; race skis are `SHARP` (15 µm).
- **Why a cap, and why R_path > R_e below it.** A face pushes along its normal with the column pressure over its plan area. A wedge pressed straight down into columns whose pressure grows linearly with depth gets no net sideways force: the base wall (plan width d·cot θ) and the side face (d·tan θ) cancel, as in hydrostatics. Sideways force needs the edge to move outward into the base wall while the side face unloads. In a carve that motion is the ski drifting out of its own groove along its length, so the path turns a little wider than the edge line. The cap sits where the side face cannot unload further. It rises with the reload stiffness k_e (`docs/provenance.md`: F_c/N 0.31 / 0.75 / 0.87 at k_e = 2 / 10 / 100·H_V), which is provisional, and with Theile's delayed reload, which is open (HANDOFF 3).
- **The 65° scenario asks for more than the cap.** At v = 15 m/s and DEMAND 0.5 the snow must carry 1.6 g sideways against a cap near 1.0. A 65° carve within the cap on groomed snow is about 11–12 m/s on R_e ≈ 13 m. Real skiers reach 65° with 10–20° of angulation, so the snow's share is tan(θ − 15°)/tan θ ≈ 0.56 of tan θ; the suite's 0.5 is in range, but its speed is not. `V=bal` sets v² = DEMAND·g·tan θ·r₀ from the settled edge radius r₀, which is 20–40 % larger than the running one, so it also over-asks; use `FREE=1` with an explicit `V`.
- **Real racers hold more** (1.5–2.5 g on the outer ski on injected snow). The model's cap of about 1 g is in the range of strong recreational skiing. Its main lever is the reload law above, not the step or the cell.

**A step per snow** (2026-12-09 n). The grip sweep at the default 2 ms spun hard snow out (slip −58° at 45°, demand 0.9) where 1 ms washed out gradually (R_path 25.8 m, slip −0.2°). Converged step against snow (FREE, 45° and 55°, demand 0.9, 50 µm edge; sideways/vertical):

| H_V | 3 ms | 2 ms | 1.5 ms | 1 ms | 0.7 ms | 0.5 ms |
|---|---|---|---|---|---|---|
| 1 | 0.76 / 0.80 | 0.78 / 0.81 | 0.78 / 0.81 | 0.79 / 0.81 | 0.79 / 0.81 | 0.79 / 0.81 |
| 3 | 0.70 / 0.60 | 0.74 / 0.80 | 0.75 / 0.80 | 0.76 / 0.81 | 0.77 / 0.81 | 0.77 / 0.81 |
| 10 | 0.46 / spin | spin / 0.57 | 0.66 / 0.75 | 0.67 / 0.77 | 0.69 / 0.78 | 0.69 / 0.78 |
| 30 | 0.42 / 0.36 | 0.53 / 0.44 | 0.60* / 0.60 | 0.59 / 0.61 | 0.60 / 0.62 | 0.60 / 0.63 |
| 90 | 0.36 / 0.22 | 0.43 / 0.38 | 0.48 / 0.44 | 0.50 / 0.50 | 0.51 / 0.50 | 0.51 / 0.50 |

(* slip −9°.) Cell 0.25 mm matches 0.5 mm at 0.5 ms. At 65° the step must be about half as long (H_V 30: spin at 0.88 ms, 0.75 / 0.79 / 0.80 at 0.6 / 0.4 / 0.25 ms; H_V 3: 0.64 / 0.99 / 1.04 at 2 / 1 / 0.5 ms), and a sharper edge needs a shorter one (H_V 90, 5 µm: spin at 0.7 ms, 0.82–0.83 at 0.5 and 0.4).
- **Mechanism.** The step's swept columns and silhouette edges are found once, at the solver's initial guess. The accepted pose's distance from the guess (`StepStats::guess_dev`, `PREDLOG=1`): median 1–23 µm and p99 18–80 µm in runs that converge, against median 42–180 µm and p99 115–360 µm in runs that spin. On hard snow the base wall is 0.1 mm wide or less, so a 2 ms guess error can sweep the wrong side of the edge. `SWEEP_EDGES=all` fixes H_V 10 at 2 ms but costs 3× and fails at H_V 30–90; chord off fixes some cases and not others; `FREEZE_MOVE=0` does not.
- **The rule** (`Snowpack::step_limit`, `contact_width`): h = 1.25 ms·√(L/0.1 mm), at most 2 ms, with L the larger of the snow's 1 MPa depth and the edge radius, times cot θ above 45°. The square root is the guess error, ≈ a·h², against L. It fits every point above: Stuben, groomed, soft and the Federolf snows 2 ms; H_V 3 at 65° 1.56 ms; hard 1.25 ms (0.85 at 65°); ice 0.88 ms with the normal edge (0.60 at 65°), 0.42 ms with a 5 µm one. `perfsuite` and the viewer take min(speed rule, step limit).
- **The safety net** (`World::max_stray`, `STRAY_WIDTHS` = 4): a step that strays more than 4·L from its guess is split as a failed one is. The rule alone still spun the heaviest overload (H_V 10, 65°, DEMAND 0.5, 15 m/s: −82° at 0.85 ms, a wash-out at 27.1 m at 0.5 and 0.25 ms). With the net it washes out at 27.1 m, with 8 splits in 1 s. Across 11 overload cases (H_V 3–90, 45–65°, 5–50 µm edges) it gives no spin, grip within 10 % of the converged value, chatter kept, 0–45 splits per second. Splitting alone at 1 width from 2 ms (no rule) also stops every spin, but splits up to 2700 times per second, restarts at first order often enough to damp the chatter (cv 0.02–0.06 against 0.2–0.7 converged), reads grip 5–25 % low, and puts worst frames at 5–15× real time.
- **Cost** (two skis, desktop estimate, two interleaved runs each): mean 0.57 → 0.59–0.60; 5–6 of 41 above real time (was 4–5), worst 1.14–1.19 (was 1.20–1.21: the Stuben skids and waves, unchanged). Only hard and ice scenarios move: the 45 m/s ice carve 1.0 → 1.1, the 10 m/s ice skid 0.7 → 0.93–1.02, the 15 m/s ice carve 0.65 → 0.89. A shorter step costs less than its ratio because each step takes fewer Newton iterations (hard carve 4.4 → 3.4).
- **Readings that move.** Ice carve 15 m/s: R_path 25.4 / 24.6 / 25.8 m at 2 / 1 / 0.88 ms (ice scatters ±3 %). Ice hold, 170 N: it slides 1.2 / 3.8 / 4.3 / 5.4 mm at 2 / 1 / 0.88 / 0.5 ms while the load comes on, then holds with no creep (the same at 3 s), so the suite's 5 mm flag now trips. That slide also scatters 1.7–8 mm with `FREEZE_MOVE` (m), the known path dependence on ice, so the trend with h is suggestive only. Golden and the native/WASM digest are unchanged: Stuben and Federolf snows keep 2 ms, and the net never trips on them.
- **Open.** The game has no fixed edge angle: choose the step per frame from the edge angle in play and the snow under the skis, or let the column contact compute L per element for `max_stray`.

**A cell per snow** (2026-12-09 h). The column cell resolves the contact, and the contact's width scales with how far the snow lets the ski sink. Depth at which the virgin curve reaches 1 MPa: Federolf soft 100 mm, average 16, hard 7.5; soft piste 5; Stuben 1.5; groomed 1.0; hard piste 0.10; glacier 0.011. Suite readings at cells 0.25 / 0.5 / 1 / 2 mm (4 threads, ms per step, Newton iterations):
- Federolf soft: skid drag/side 0.446/0.706 at every cell, carve R_path 22.3 m at every cell. Skid 19.3 / 6.1 / 3.0 / 2.2 ms. The deep, smooth contact resolves at 2 mm.
- Federolf average, hard; soft piste: R_path within 0.1 m to 2 mm, but iterations rise as the cell coarsens (favg 2.19 / 2.32 / 2.67 / 3.68), so cost bottoms out near 1 mm (favg 3.54 / 2.13 / 1.72 / 1.83 ms). At 1–2 mm, fhard's retries rose 1 → 4 for 3 % less cost.
- Stuben and groomed: converged at 0.5 mm (R_path to 0.1 m against 0.25 mm). At 1 mm they drift 1–4 % (wave15 R_path 28.3 → 29.6 m, e65 27.5 → 28.6 m) for 15–25 % less cost.
- Hard piste: paths converge at 1 mm, but iterations rise 3.05 → 4.20, so there is no gain.
- Glacier: not converged at 0.5 mm. The 15 m/s carve's R_path is 24.8 / 25.8 / 26.8 m at 0.25 / 0.5 / 1 mm, first order, extrapolating to ≈ 23.8. The ice hold drifts 4.6 / 3.8 / 36 mm. 0.25 mm costs 34 % more there. Kept at 0.5 mm for cost: the error is how much of the carve skids (+8 % radius), not what kind of turn it is. Open.

`Snowpack::column_cell` gives a sixteenth of the 1 MPa depth, held to 0.5–2 mm: Federolf soft 2 mm, Federolf average 1 mm, every other preset 0.5 mm. `perfsuite` uses it unless `CELL` is set. Tests, golden and the viewer keep their fixed cells. Two skis: the Federolf-soft skid 12.7 → 5.9 ms per step with drag, side force and load cv unchanged (0.450 / 0.694 / 0.41). The carve's R_path moves 22.9 → 23.1 m.

## Results
**Fresh snow, static** (`contactcmp`, 6 mm deep):
- The vertical force agrees with the station contact within 1.6 %.
- The lateral force at the edge crease, exactly 0, shows lattice aliasing: +98 / −36 / +1.4 N at 0.5 / 0.25 / 0.125 mm.

**Machining** (`colmachining`, μ_c 0, 700 N/m), F_c/N in units of tan Ψ at cells 0.5 / 0.25 / 0.125 mm:

| Snow | 15° | 30° | 45° | 60° |
|---|---|---|---|---|
| Average piste | 0.974 / 0.976 / 0.972 | 0.914 / 0.980 / 0.969 | 0.880 / 0.929 / 0.962 | 0.907 / 0.944 / 0.941 |
| Hard piste | 0.887 / 0.916 / 0.935 | 0.788 / 0.922 / 0.937 | 0.833 / 0.870 / 0.921 | 0.851 / 0.880 / 0.881 |

**Crushing friction against Tada** (`MU_CRUSH=0.15 colmachining`, 700 N/m), F_c/N − tan Ψ at cells 0.5 / 0.25 mm. Tada 2014: +0.19 ± 0.03 at 15–45°, which includes face friction. This prescribed-motion bench has none, and μ_k adds ≈ +0.045 (0003).

| Snow | 15° | 30° | 45° | 60° |
|---|---|---|---|---|
| Average piste | +0.139 / +0.140 | +0.085 / +0.134 | +0.017 / +0.068 | −0.023 / +0.044 |
| Hard piste | +0.111 / +0.115 | +0.010 / +0.095 | −0.036 / +0.003 | −0.125 / −0.071 |

- Against the frictionless table, μ_c adds +0.13 to +0.15 in every cell, as on the station contact.
- With μ_k added, at 0.25 mm average piste is in Tada's band at 15° and 30° (+0.185, +0.179) and hard piste at 15° (+0.160).
- At 45° (+0.11 average, +0.05 hard) the shortfall is the frictionless deficit, which still moves with the cell (average 45°: 0.929 → 0.962·tan Ψ at 0.125 mm). The station contact gave +0.113 / +0.076 there at 2 mm (0003).

**Cornering bench, Howe** (`cornering gs`, PITCH_FREE=1, V=8, F = −0.6·tan θ·m·g, 0.5 mm cells, T = 2 s, second half), R_path at h = 2 / 1 / 0.5 ms:

| θ | Howe | Columns | Slip | Station contact (HANDOFF, 2026-12-08) |
|---|---|---|---|---|
| 15° | 31.9 m | spins out: 10.5 / 10.5 / 10.8 | −50° | 40.0 m, drifts wide (ω/(v/R_e) 0.63) |
| 25° | 29.9 m | spins out: 14.1 / 14.1 / 13.4 | −36° | 30.2 m |
| 35° | 27.1 m | 24.2 / 23.7 / 23.2 | −0.1° | 26.6 m |
| 45° | 23.4 m | 22.9 / 22.8 / 22.2 | −0.2° | diverges in yaw at 2 mm memory cells |
| 55° | 19.0 m | 25.9 / 23.5 / 23.3 | −0.5° | diverges in yaw at 2 mm memory cells |

- At 35° the cell is converged: 24.2 m at 0.5, 0.25 and 0.125 mm. Ring spacing has no effect.
- The step size moves R_path by about 0.5 m per halving at 35° and 45°. At 55°, h = 2 ms is outside the converged range (3.2 Newton iterations per step); 1 and 0.5 ms agree.
- **15° and 25° spin out because the bench asks for more grip than the edge has, not because of yaw.** The snow must supply the centripetal force plus the push F, a lateral/vertical demand of v²/(gR) + 0.6·tan θ: 0.42 at 15° and 0.55 at 25° (V = 8, R ≈ 25 m), against tan θ = 0.27 and 0.47 that a face can hold, plus the provisional μ_c. At 35° it is 0.69 against 0.70, at the limit, which fits ω/(v/R_e) 0.89 there. With a demand the edge can meet (F = 0), the free-yaw ski carves (2026-12-08):

  | θ, V | R_path | R_e | ω/(v/R_e) | slip |
  |---|---|---|---|---|
  | 15°, 6 m/s | 25.6 m | 25.5 m | 0.99 | 0.03° |
  | 15°, 8 m/s | 25.4 m | 25.4 m | 1.00 | 0.02° |
  | 25°, 8 m/s | 24.2 m | 24.1 m | 1.00 | 0.06° |

  With yaw locked at the bench's F, the torque the snow fails to supply is −0.5 to −1.1 N·m at 15° and 25°. Skiers put 10–20 N·m of rotation moment through each hip and knee during an ordinary turn (Heinrich et al. 2022, 0.17–0.28 N·m/kg at 75 kg), so that torque would be imperceptible. The station contact drifts wide at 15° under the same F (R 40 m).

**Edge radius and ring spacing** (35°, as above, h = 2 ms), R_path:

| Edge radius | 0.5 mm cells | 0.25 mm cells |
|---|---|---|
| 0.015 mm (sharp) | 23.2 m | 23.2 m |
| 0.05 mm (normal, the GS ski's) | 24.2 m | 24.2 m |
| 0.2 mm (dull) | 34.8 m, ω/(v/R_e) 0.63 | 34.8 m |

- The trend is smooth and identical at both cells, so it is edge sharpness in the model, not lattice sampling, although the corner is smaller than a cell. It enters through the continuous parts: the swept depth along the corner's vertex lines and the face normals at the tip. A one-facet chamfer instead of the 8-facet rounding (a blunter tip) gave 25.3 m, which fits the trend.
- Ring spacing 10 / 20 / 40 mm: 24.2 / 24.2 / 24.2 m.

**High speed** (35°, F as above, 0.5 mm cells, T = 1 s). The step sweep used to be skipped for any vertex that moved more than 5 cm in a step (`MAX_SWEEP`), so above 25 m/s at h = 2 ms it switched off silently. With that cap, 30 and 40 m/s spun the ski the wrong way (R_path −279 and −628 m) and the 2 s memory held 11 000 and 24 000 tiles. The cap is gone from the column contact (a teleport calls `reset_history`):
- 40 m/s, h = 2 / 1 / 0.5 ms: R_path 36.1 / 36.9 / 37.6 m, slip −62.8 / −62.2 / −61.6°. It converges in h as at 8 m/s.
- 20, 30, 40 m/s are far past the carving limit at 35° (13.6 m/s), so the free-yaw ski skids sideways (slip −39 to −63°).
- The bench did not hold the speed in a skid: its drive held the speed along the ski, and its push turned with the ski. 40 m/s became 51 m/s at 0.6 s and 78 m/s at 0.9 s (45 → 78 m/s likewise). So the skid's R_path of 36–38 m, here and in the sweep-edge table, belongs to that drive, not to the snow. The comparisons between modes, steps and cells stand.
- At 0.125 / 0.25 / 0.5 mm cells (h = 0.5 ms, to 0.4 s) the slip agrees within 0.4° and R_path within 2 %. The skid converges in the cell.
- `DRIVE=path` holds the speed along the path and pushes across it. With yaw free the ski then spins: −86° at 0.8 s, speed 39.2 m/s. A steady skid needs its slip held (`SLIP`, below).
- The cost in a skid, and what removed most of it: Cost structure.

**Steady skid** (`DRIVE=path SLIP=β`: speed held along the path, heading held at slip β from it, launched at that slip; F = 0; 35°, hard snow H 0.67 N/mm³, μ_k 0.04, μ_c 0.15; 0.5 mm cells, h = 2 ms, T = 0.5 s, second half). The snow's force (pressure and friction) per unit of its vertical part, in the path frame and the ski frame:

| v | slip | drag | side | across the ski | along the ski | ms per step (2 threads), before / after settle by patch |
|---|---|---|---|---|---|---|
| 45 m/s | −10° | 0.165 | 0.660 | 0.679 | −0.048 | 91 / 15.9 |
| 45 m/s | −30° | 0.391 | 0.588 | 0.705 | −0.045 | 20 / 17.5 |
| 45 m/s | −60° | 0.643 | 0.337 | 0.725 | −0.030 | 16 / 18.6 |
| 40 m/s | −30° | 0.391 | 0.588 | 0.705 | −0.045 | 27 |
| 10 m/s | −30° | 0.386 | 0.590 | 0.704 | −0.039 | |

- **Converged:** pressure alone at 40 m/s and −30° gives drag / side 0.339 / 0.588 at h = 0.5 and 2 ms, and 0.340 / 0.589 at 0.25 mm cells.
- **Speed:** the forces do not depend on it (10, 40, 45 m/s agree within 0.005). The column law is rate-independent, and nothing in the contact carries snow inertia or spray. Whether real snow stiffens or lightens at 45 m/s is unsourced.
- **Across the ski:** 0.68–0.73·N, close to tan θ (0.70), from the edge's crush reaction plus μ_c.
- **Along the ski:** −0.03 to −0.05·N, which is μ_k (the bristle friction opposes the velocity).
- **Cost at small slip** was the memory. At −10° the ski runs almost along itself, so its forebody's swept strips lie in the band the afterbody will stand on, and they must be written. A line along the ski that moves 88 mm along itself per step sweeps patches from consecutive 10 mm segments that overlap about nine times. `settle` (70 % of the step) wrote every pending patch of a tile near the band, over the patch's bounding box, inverting the bilinear map at each column.
- Two changes, results bit-identical (the reader evaluates pending patches itself):
  - each patch is rasterised over its corners' convex hull, grown by 10⁻⁶ cell past round-off, not its bounds;
  - only patches within the margin of the band are written (separating-axis test), and the rest stay pending.
- 91 → 15.9 ms per step at −10°. The 8 m/s carve also gains: 2.8–3.1 → 2.4–2.7 ms per step on 4 threads, A/B back to back.

**Howe with a push the edge can hold** (`DEMAND=k`: F = m·(v²/r₀ − k·g·tan θ), r₀ the settled edge-line radius, so the lateral demand is k·tan θ; V = 8, h = 2 ms, 0.5 mm cells, pitch free, `PITCH_FREE=1`; with pitch held, 35° gives R_path 23.2 m, R_e 22.7 m, ratio 0.98):

| θ | Howe R_sc·cos θ | R_path, k = 0.5 | R_e | ω/(v/R_e) |
|---|---|---|---|---|
| 15° | 31.9 m | 25.6 m | 25.5 m | 1.00 |
| 25° | 29.9 m | 24.2 m | 24.2 m | 1.00 |
| 35° | 27.1 m | 22.2 m | 22.2 m | 1.00 |
| 45° | 23.4 m | 19.8 m | 19.7 m | 1.00 |
| 55° | 19.0 m | 17.4 m | 16.6 m | 0.96 |

- Every angle carves at k = 0.5. At k = 0.8 it carves to 35° (0.96); 45° gives 0.87 and 55° fails (0.54, R_path 28.8 m against R_e 15.6 m). The low-angle spin-out was the old push.
- The edge line bends 8–20 % tighter than Howe at 8 m/s (most at low θ). At 40 m/s, 35° gives R_path 27.7 m (R_e 23.8 m, ratio 0.86) against Howe's 27.1 (27.0 m was recorded at the bench tolerance 10⁻⁴, not converged there; below). The station contact was close to Howe at 35°. Open.

**Sweep edges** (`SWEEP_EDGES`; 35°, 0.5 mm cells, pitch free, Newton tolerance 10⁻⁴), R_path at h = 2 / 0.5 ms (T = 1), and ms per step (4 threads, T = 0.4):

| | `lines` | `all` (reference) | `sil` | `sil-lines` |
|---|---|---|---|---|
| 8 m/s carve, k = 0.5 | 22.2 | 22.2 | 22.2 | 22.2 |
| 40 m/s carve, k = 0.5 | 27.0 / 27.0 | 26.9 / 26.9 | 27.0 / 27.0 | |
| 40 m/s skid, F = −177 N | 36.1 / 37.6 | 36.5 / 37.8 | 37.6 / 37.8 | 35.4 / 38.1 |
| cost, skid / carve | 35.2 / 2.5 | 74.7 / 7.5 | 18.3 / 3.7 | 16.6 / 2.6 |

- The modes agree within the skid's spread in h, which the reference shows too: the choice is cost. `sil` pays in a carve for edges across the ski and quad diagonals, which join faces ≈ ring spacing / bending radius apart and cut ≈ 2 µm past the poses; `sil-lines` drops them.
- **The 40 m/s carve rows are not converged in the Newton tolerance** (found by the first reference run, `docs/validation.md`, 2026-12-08). At `sil-lines`, R_path is 27.1 m at 10⁻⁴ and 27.7 m at 10⁻⁵, 10⁻⁶ (the column default), 10⁻⁸ and 10⁻¹². At 10⁻⁴: `lines` 27.0, `all` 26.8. The 8 m/s carve moves 0.1 m across the same range. A partly sliding carve at 40 m/s carries the error of a loose solve forward; 10⁻⁴ m/s is a bench tolerance only for slow carves.
- After the patch inversion fix (2026-12-08: on sliver patches, a crease moving almost along itself, an unconverged Newton iterate could be accepted and mark columns up to 0.4 mm outside the patch), the skid gives 36.2 / 38.1 m (`sil-lines`) and 35.8 / 37.7 m (`all`) at h = 2 / 0.5 ms; machining and the Jacobian check are unchanged.

**Rig skid bench on columns** (`skid`, 40 kg, 20° edge, 1 m/s sideways, average piste, 20 ms, 2026-12-08): mean deceleration 9.49 / 9.57 / 9.51 m/s² at h = 1 / 0.5 / 0.25 ms, depth 1.32 mm, 4.2 / 3.1 / 2.2 Newton iterations per step. Converged in h. The station contact gave 13.86 (0003). Both measure the first 20 ms after a kick, the ski climbing the wall of its own settled groove, so the number is a transient, not a gate. With `MU_CRUSH=0` the column rig fails Newton while settling (step 46 at h = 1 ms, correction 1.3·10⁻⁴): Open.

**Fresh snow in closed form: measured, not built** (2026-12-08). In fresh snow on a plane, the depth is linear over each triangle and a linear column law is piecewise linear in depth. So a triangle's moments have exact closed forms over its wetted polygon: the zero-cell limit, at a cost that does not depend on the cell. Only plain columns (not swept this step) with δ_p = 0 qualify. Counted per force pass, as a share of the plain columns' pressure:

| Case | Fresh plain columns | Their share of plain pressure |
|---|---|---|
| Machining, average piste 45°, 0.5 mm | 5.6 % | 4.2 % |
| Carve, 8 m/s, 0.25 mm | 3.1 % | 0.4 % |
| Skid, 40 m/s pitch-free, 0.5 mm (slip −41°) | 34.5 % (63 % skipped as swept, 2.4 % dual) | 100 % |

- Machining reloads its own trail: 91 % of its plain columns have δ_p > 0. The closed form cannot move it, so the agreed stop test failed before any code was written.
- Only the skid's force would get cheaper. That is the force pass, 16 of 31 ms per step single-threaded, less the per-column raster the memory still needs once per step. It also needs a planar terrain (or one linearised per triangle), which the game will not have.
- Kept as an option for fast skids if they turn out to dominate the frame budget.

## Open
- **Grid quantization of narrow contacts (measured 2026-12-09).** With the ski along the grid's rows, a lateral offset of the rig against the 0.5 mm grid (`perfsuite` env `DY`) moves the −170 N hold's drift on ice between 1.1 and 5.6 mm (hard, traverse at 40°: 4.1–5.2 mm; stuben: 1.5–1.9 mm). The ice contact is ≈ 85 µm wide, a sixth of a cell, so whole rows enter and leave at once. Tried and withdrawn the same day: each column's force as its cell's average, with the law rounded over the depth its face spans across the cell (ε = ½|∇δ|·min(c, face extent)) and crease cells split into their faces' parts (clipped by plane differences across creases and by the quad diagonal, frozen per step so that the Jacobian stays exact). Newton converged (2.6 iterations), but the behaviour got worse: stuben hold drift 3.4–4.2 mm with load cv 0.29, ice spun out. The cause is the memory: a column keeps one δ_p, so after its first crush the shallower half of a cell sits on the steep reload line (slope k_e) and carries almost nothing; the cell holds about half its load, sinks and re-crushes every step (recording the parts' mean δ_p ratchets the same way). A sub-cell force needs a sub-cell memory (for instance a plane per column, δ_p parallel to the face that crushed it), which is a change to the snow's storage, imprint and sweep patches. Patch kept outside the repository; not pursued now.
- **Columns bend tighter than Howe at 8 m/s** (8–20 %, Results), not at 40 m/s, and tighter than the station contact. Measured tracks should decide (the sledge gate, 0007, later).
- **Sideways cutting on stiff snow is under-resolved** (cell by snow, 2026-12-09 k): F_c/N at 0.5 mm is 10–15 % low on Stuben, 40–75 % low at H_V 6, worse on hard piste and ice. It converges once the cut depth spans ≈ 5 cells, which stiff snow cannot afford. Needs sub-cell edge geometry.
- **Per-face pieces for columns that straddle a crease** (lattice noise at the edge). Machining's cell dependence cannot come from fresh snow (Results), so this is the likeliest place.
- **Skid cost against the frame budget.** A steady skid at 45 m/s costs 16–19 ms per 2 ms step on 2 threads, the carve 2.4–2.7 on 4. In a fast skid the next costs are the f64 pass, the dual columns and reads through pending patches (`invert_bilinear`). The overlap of patches from consecutive segments of one line (≈ 9× at 45 m/s) could be removed by sweeping each line as one surface.
  - **Standing (2026-12-15):** the store, scan, band and commit cuts (Cost structure) brought the 45 m/s skid of two skis to 10.0 ms per step on 4 threads in the suite. At its large slip the edges barely overlap (visits ≈ candidates). The overlap of one line's segments is a small-slip cost. The costliest step is now a flat ski's ("The flat ski": 10.5 ms standing, one ski, 4 threads).
- **Edge sharpness:** the model's grip depends strongly on the steel edge radius (Results). Is the size of that dependence right? No data found yet on edge radius against grip or turn radius.
- **Column work for the rig's energy check.** `Rig::energy` sums the station work only, so the energy diagnostics (`touchdown`, `settle`) still run on stations.
- The step-size trend at 35–45° (≈ 2 % per halving).
- The rig skid bench with `MU_CRUSH=0` fails Newton while settling on columns (Results). A diagnostic only; with μ_c it converges.
- **`sil-lines` at speed with long steps** (first reference run, 2026-12-08). The cross-ski edges it skips cut at most ≈ ring spacing / bending radius × travel / 4 below the poses: 2 µm at 16 mm per step (8 m/s), but ≈ 10 µm at 80 mm (40 m/s, h = 2 ms), half the elastic limit. The 40 m/s carve (35°, pitch free, Newton 10⁻⁶) gives R_path 27.7 m with `sil-lines` at h = 2 ms, against 27.0 (`sil`) and 27.1 (`all`). With `sil-lines` at h = 1 / 0.5 ms it gives 26.7 / 27.0. The steady skid is unaffected (`all` and `sil-lines` agree to 0.001 in drag and side). At h = 1 ms the modes agree: `sil-lines` 26.7, `sil` 26.6, `all` 27.0 m (40 mm per step, bound ≈ 5 µm). The README plans a 1–2 kHz step, so at the game's step the default holds. **Bench rule:** above ≈ 20 m/s, run h ≤ 1 ms. h = 2 ms is a bench economy for slow runs only.
