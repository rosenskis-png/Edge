# EDGE game ledger

## Cottonwood Basin · decision 0028 preparation

Seed 7813. The published ski surface is an interpolating cubic B-spline fitted to the filleted 2 m snow survey. The authoring source is absolute elevation in metres. Control origin is (−5122, −6274, 0). Physics should consume the 5123 × 5123 controls directly. Refiltering the controls would change the shape. The Unreal project and baked binaries stay outside Git.

The natural precursor is Watershed's earth raster. Cottonwood grades that precursor, blends trail shoulders and junctions, adds bumps and cuts terraces to form the final snow survey. It has no independent surveyed under-snow ground raster. The 35 arrays in proposed.npz contain chainage, east, north, sampled precursor height and proposed profile. They predate the final grading, smoothing and bench work. Their heights are unsuitable for contact.

The placeholder cover starts at 1.5 m on pistes and gentle terrain. Elsewhere it thins from 25° to 40° to reach 0.3 m. Controls supporting exposed rock cells are zero, including a conservative halo. Overhanging ribs stay independent of the height and depth fields. The provisional nearest-node palette uses new_snow_10 by default, groomed where the piste mask and comb agree, and stuben as a provisional proxy for a high crust byte. Physics owns the final choices. The cover.ctl.f32 depth file uses 32-bit controls. surface.ctl.f64 retains float64. The 2 m exposure/grading.f32 is the filleted elevation minus earth in metres, positive for fill. It is an input only.

World schema edge.cottonwood/2 retains the 1601 little-endian u32 tile offsets. The 104-byte obstacle stride is <4I9dQ2I. The trailing fields are the stable anchor ID, contact material and reserved zero. Contact tags in order from 1 are rock, wood, steel, polyethylene and painted wood. These stand for exposed ribs, trunks, towers or station structures, terminal signs, and lodges or their signs. No friction values are assigned here. The ID is FNV-1a 64 over little-endian u32 kind, east and north anchor millimetres rounded halfway away from zero in two's complement, and a companion flag. Ribs use the generating XY for both parent and companion. ID excludes elevation, orientation and order.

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
| Terrain LOD | **Over 2 cm outside the near ring.** Distant cliff silhouettes can be metres off. Draw trees and exposed ribs against the actual triangle at each far LOD. The adaptive ring removes this offset. Keep contact at the spline at all distances. No terrain collision is generated from the rendered triangles. |
| Ski spray, camera, map, gloves, skis and atmosphere | Presentation only. Cottonwood currently emits no physical spray. The lake backdrop is scenery and has no collision plane. |

## Acceptance notes

The original Vespers and North Light rises were 0.230 and 0.408 m. With the filleted survey they are 0 and 0.01385 m. All 35 trails pass including five greens across the full tested corridor. The 0.25 m audit found no new strict local extrema on piste. Worst absolute bilinear differences are 17.85 mm on piste, 18.20 mm on off-piste snow and 51.93 mm on rock. These compare each spline to its own input. At a sharp lip (304, −156), the new authoring pass lowered the original summit-side terrain by 76.96 m. The source remains intact and the full edit log is under Saved/Cottonwood/Ringing.

The adaptive radius is at least 410 m and expands with speed to cover 200 m plus three seconds of travel. No time or position from the mesh influences the simulation.

The Windows bridge, Terrain source and Granite staging adapter were published on codex/pc-launch at 7071c29be84aefbdb8446ad2a36dd64548b4f1c3. See descent/BUILD-DLLS.md at 23c01e38749922b6c86dfc35e93c2ed42cc16fcb for reproduction commands, linker metadata and hashes.
