# EDGE game ledger

## Cottonwood Basin · decision 0028 preparation

Seed 7813. The published ski surface is an interpolating cubic B-spline fitted to the final 2 m snow survey. The authoring source is absolute elevation in metres. Control origin is (−5122, −6274, 0). Physics should consume the 5123 × 5123 controls directly. Refiltering the controls would change the shape. The Unreal project and baked binaries stay outside Git.

The natural precursor is Watershed's earth raster. Cottonwood grades that precursor, blends trail shoulders and junctions, adds bumps and cuts terraces to form the final snow survey. It has no independent surveyed under-snow ground raster. The 35 arrays in proposed.npz contain chainage, east, north, sampled precursor height and proposed profile. They predate the final grading, smoothing and bench work. Their heights are unsuitable for contact.

The placeholder cover starts at 1.5 m on pistes and gentle terrain. Elsewhere it thins from 25° to 40° to reach 0.3 m. Controls supporting exposed rock cells are zero, including a conservative halo. Overhanging ribs stay independent of the height and depth fields. The provisional nearest-node palette uses new_snow_10 by default, groomed where the piste mask and comb agree, and stuben as a provisional proxy for a high crust byte. Physics owns the final choices. The bake supplies exposure variables only.

No solver or collision response is connected to Cottonwood. Trunks and lift poles are capsules. Rib meshes and rounded obstacles share the same box records. Station, sign and lodge bounds are simplified blockouts. The legacy lift inspection controller uses its own walking and loading logic. No force, snow law, assist, solver tolerance or step was changed for this work.

## Visual only

| What is drawn | Difference and reason |
| --- | --- |
| DetailSnow clumps, cast-off and berm edges | Clump height parameter capped at 18 mm. These are loose fragments on the local tangent. On abrupt curvature, the tangent approximation can introduce additional separation. |
| Groom tint, icy sheen, powder colours, sparkle and canopy shade | Lighting and apparent wear only. The snow-class map and depth controls carry the independent provisional inputs. |
| Corduroy | Shared local ridge records drive a filtered shader representation of 5 mm teeth at 55 mm pitch. There is no individual tooth geometry. Do not sum infinite ridges across a whole tile. |
| Old ski grooves | Shared track segments are drawn as thin ribbons with a 5.4 mm normal bias. Depth and tilt modulate appearance. They do not seed simulated column history yet. |
| Synthetic track demonstration | **Over 2 cm.** A test-only 32 mm displacement in a single 128² tile verifies snapshot delivery and rendering. Ordinary play disables it. It never changes an input to the worker. |
| Rock shading normals, joints and snow caps | Texture and bevel tessellation only. The rounded box gives the physical envelope. Smaller companion ribs and distant ribs can disappear at coarse LOD but remain in the list. |
| Trees | **Over 2 cm.** Boughs, snow loads, distant tree silhouettes and root flares lack individual contacts. Trunks have scaled capsule proxies. |
| Towers, buildings and terminals | **Over 2 cm.** Footings, gantry crossarms, eaves, stairs, railings, and wheel assemblies extend beyond simple stationary proxies. Cable, moving carriers, gates, doors and bars are lift mechanics outside the static obstacle package. Review during station integration. |
| Loading paint and platform trim | **Over 2 cm in places.** Paint, threshold strips and tread blocks have no separate contact bodies. The continuous authored apron provides the floor. |
| Terrain LOD | **Over 2 cm outside the near ring.** Distant cliff silhouettes can be metres off. Use the spline at all distances. No terrain collision is generated from the rendered triangles. |
| Ski spray, camera, map, gloves, skis and atmosphere | Presentation only. Cottonwood currently emits no physical spray. The lake backdrop is scenery and has no collision plane. |

## Acceptance notes

The old 20 cm maximum accumulated centreline rise is exceeded on Vespers (0.230 m) and North Light (0.408 m). All five green corridors pass their existing cross-trail and 50 m slope checks. No survey was edited to suppress the new findings.

The local Windows bridge source differs from committed pc-launch. Terrain uses the working descent crate with bridge.rs, course.rs and edits to lib.rs and single.rs. Granite is a staged copy with the historical conditions adapter. Those files have not been copied into this branch. The pc-launch branch is preserved at b76f9389bbca6230871b96b974f53486e6dbe0e8. See REQUESTS.md before the DLL handoff.
