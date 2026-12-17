# Requests for the physics review of edge-world

The draft targets `0dd0e8ea8150d07071a41751a710c4dc90a31279`. No solver is linked into the game. Run `cargo test --release -p edge-world` from the workspace root. The tests build small fixtures with checksums locally.

## Bounded grooming

Please provide a core representation for a finite patch of `Relief::ridges`, including the convention for adjoining patches and tracks that cross. Each Cottonwood record describes local grooming around one 2 m knot. A disk can touch many knots. Each core ridge continues indefinitely and summing these records would multiply the corrugation. The query API enumerates the touched records. `try_region` returns an error when the entire disk does not fit inside a single touched ridge patch. To reproduce, see `unmapped_physics_is_explicit`, comparing radii 0.5 m and 2 m at (2, 0).

## Painted wood

Please supply the intended shape constructor for material 5, or an approved mapping. Seven lodges and seven signs carry that tag. A vertical tree capsule does not describe a building. The same test queries a painted fixture at (12, 4). Queries can read the record but regional assembly rejects it. No coefficient is inferred.

## Replay identity

Please expose a stable u64 world ID on an obstacle or approve a sidecar indexed by the contact report's list index. The current core obstacle has only a shape and material. `World::try_region` keeps `Region.obstacle_ids[i]` aligned to `snow.obstacles.list[i]`. Returning a bare `Snow` drops the sidecar. See `two_loads_brute_force`, which checks IDs across load and tile boundaries.

## Palette approval

Please confirm the provisional `new_snow_10`, `groomed`, `hard_piste` palette, particularly the last slot for the crust mask. Earlier packages named `stuben`. That constructor is absent from this core. Setting the fixture's palette name to `stuben` and recomputing the manifest digest will fail with an unsupported-preset error. If required, please publish its core constructor. No parameters were copied from bench.
