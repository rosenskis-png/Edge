# 0008 — Milestone 1 carving gates on the cornering bench

**Status:** first pass, 2026-12-08, after the outline fix (0007). Howe band: in, at the shape of the sourced band. Carving speed limit and carve → skid: both emerge. Time-step and resolution halving: in progress.

## Bench
`cargo run --release -p edge-bench --example cornering gs` (`bench/src/corner.rs`).
- **Setup:** one Mössner GS ski on a carriage on flat snow. Sidecut radius 33.0 m, 43 kg, hard snow (H = 0.67 N/mm³, Table 1), μ_k 0.04, μ_c 0.15.
- **Drive:** holds the speed and the edge angle. It pushes sideways with a set force F (+ toward the inside) and leaves yaw free, so the snow alone sets the path.
- **Outputs:** the carriage's path radius, the edge line's own radius in the snow (circle fit) and the slip at the carriage.
- **Means:** over the second half of 0.9–1.5 s. Nothing is fitted.
- **Limitation:** the vertical load is mg at any speed. A leaning skier's load grows as 1/cos φ. What carries over to the skier is the ratio of lateral to vertical force.

## Howe's radius, R ≈ R_sc·cos θ
- **Source for the band:** Reid et al. 2020, field slalom on hard snow. The measured radius sits close to Howe above ~45° (RMSE 2.5–6.4 m) and far above it below 45° (RMSE 42–72 m), where turns are not pure carves. Federolf's finite-element carve agrees with Howe below 40°.
- **Bench condition:** F = −0.6·tan θ·m·g puts the resultant inside the base normal, within the snow's hold. Carriage pitch is free.

| θ | Howe | R_path | R_path/Howe | slip |
|---|---|---|---|---|
| 15° | 31.9 m | 29.8 m | 0.93 | −0.09° |
| 25° | 29.9 m | 28.0 m | 0.94 | −0.08° |
| 35° | 27.1 m | 25.4 m | 0.94 | −0.15° |
| 45° | 23.4 m | 23.3 m | 1.00 | −0.34° |
| 55° | 19.0 m | 18.7 m | 0.98 | −0.51° |

- At and above 45° the bench matches Howe within 2 %, as the field data do.
- Below 45° it runs 6–7 % tighter than Howe. Howe assumes a flat contact plane. Under load the waist penetrates deeper than the ends, and at low edge angles a vertical depth difference Δd shows up as a horizontal offset Δd/tan θ, so the edge line tightens. That is the penetration term of Howe's second equation.
- The field radii far above Howe at low angles come from turns that skid or are not fully loaded. A steady full carve on the bench should not reproduce them.
- For comparison, Mössner's sledge measured GS ~25 m and CA 10.5 m at 35°. Howe gives 27.1 m and ≈ 10.4 m.

## Carving speed limit v² ≲ g·R·tan θ, and carve → skid
- **Bench condition:** θ = 35°, F = 0, speed raised. The snow must then supply all of m·v²/R, and the resultant tilts outward from vertical as v grows.
- **Prediction:** at the Howe radius the predicted limit is 13.6 m/s, where v²/(gR) = tan θ = 0.70.

| v | R_path | R_e | ω/(v/R_e) | slip | v²/(g·R_path) |
|---|---|---|---|---|---|
| 3 m/s | 27.3 m | 27.0 m | 0.97 | −0.11° | 0.03 |
| 8 m/s | 27.0 m | 26.1 m | 0.97 | −0.19° | 0.24 |
| 11 m/s | 27.2 m | 24.5 m | 0.89 | −0.22° | 0.45 |
| 12.5 m/s | 28.3 m | 22.9 m | 0.81 | −0.29° | 0.56 |
| 14 m/s | 33.8 m | 22.8 m | 0.68 | −0.44° | 0.59 |

- **Carve:** up to 11 m/s the path holds at the carving radius.
- **Transition:** past ~11 m/s the edge line keeps tightening as the ski bends further (R_e down to 22.8 m), but the path no longer follows. The lateral acceleration saturates at 0.56–0.59 g, so the path opens as R ≈ v²/(0.59·g); at 14 m/s that gives 33.8 m. The slip grows smoothly, with no step. Nothing in the code produces it except the column law.
- **Where the limit lands:** the saturation is 0.83·tan θ, not tan θ. It matches the hold measured at F = −280 N (0.57·N, 0007). This is the open item in 0003: hard-snow hold falls short of tan Ψ, with the elastic reload constant k_e (unsourced, 10·H_V) the main suspect. Its fit, 1 − F_c/N ≈ 0.12 + 1.2·H_V/k_e = 0.24, is close.
- So the limit emerges, and the remaining gap to the textbook value is in the item already open.

## Not yet covered
- **Time-step and resolution halving:** running (h 1 ms and memory cell 1 mm at 8 m/s).
- **Other edge angles and soft snow:** the speed limit has only been run at 35° on hard snow; this needs scans at other angles and on soft snow.
- **Carve → skid driven by edge angle at fixed speed:** the other way skiers cross over.
- **Groove riding:** shown indirectly. The tail now follows the forebody's groove, or the ski could not carve, but there is no direct groove-riding test yet.
