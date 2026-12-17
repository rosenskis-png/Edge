# Cottonwood • World ABI 1

## Direct survey, review of 2026-12-17

Read-only draft based on `0dd0e8e`. Schema 2 content SHA-256 `5e94430ec3190f5a4340cd5ec83fd20e866bb083a3cf82ee6ce47229c7423bf6`, 15 files, 777,454 obstacles and 234,021 relief features. [Direct terrain audit](CLIFF-REVIEW.md).

- Call `World::try_region` and keep its `Region`. The old panicking convenience method was removed. Stable ID at index i corresponds to `snow.obstacles.list[i]`.
- The covered plan slope uses the query disk enlarged by obstacle reach. Every open 2 m cell with a positive cover control in its support has positive cover. Completely bare patches are excluded. Bound each gradient component with Bernstein ordinates reconstructed from core samples on the cell. Subdivide competing patches up to depth 14 (boundary cell width 0.122 mm), retaining the conservative upper estimate at that limit. Cap at 60 degrees. The 75° bare and 30° covered test returned 30°, and the 70° covered test returned 60°. The actual 60 m region at (304, −156) returned 51.79335°.
- The approved package uses Stuben as both package and core class 0. The other slots are new snow and a provisional hard piste crust. Legacy manifests without Stuben in slot zero retain the earlier shifted representation. The base grid uses the base pack's plan cell. Core set_map builds the remaining grids.
- Kind 1 groom records remain queryable for presentation and are ignored in regional assembly. Tracks remain. Building boxes and their seven flush sign boards use the rock constructor. Vertical painted post capsules use the tree constructor.
- Absolute ENU metres. **For a box v[2] is the centre elevation. For a capsule it is the first endpoint (foot).** Box v[3..6] are outer half extents. Subtract the radius before calling the core constructor. Stable rib 12463683488639208837, record 451137, had 216 vertices in the C++ CottonCrag::Rib sink. Min and max Z measured 3498.234752492004 and 3504.897638833218 m. The test decodes that package record and checks both core bounds within 1 cm. Actual difference is below 1e−9 m.

## Validation

| Check | Result |
| --- | --- |
| `cargo test --release -p edge-world` | 26 passed, 0 failed, 1 ignored |
| `cargo test --release -p edge-world real_million -- --ignored --nocapture` | 1 passed, including three real regions |
| `cargo clippy --workspace --all-targets` | Clean |
| Release golden executable against bench/golden.txt | Identical at 1 and 4 threads |
| [C17 ABI smoke test](../world/tests/abi_smoke.c) | Passed |
| Standalone DLL vs mirror | 6,000,000/6,000,000 identical heights and gradients. Max 0 |
| Open, standalone | 1.3504 s, 711 MiB peak working set |

Use the C17 program with the release import library and the package path as its argument. For the optional Rust test set EDGE_WORLD_PACKAGE to that directory. Use Cottonwood.cmd -EdgeWorldDll to select the DLL.

## Constructor tables

```rust
// PHYSICS REVIEW
pub fn stuben() -> Snowpack {
    Snowpack::mossner("Stuben", 0.670e9)
}
pub fn preset(name: &str) -> Option<Snowpack> {
    Some(match name {
        "stuben" => stuben(),
        "groomed" => Snowpack::groomed(),
        "hard_piste" => Snowpack::hard_piste(),
        "soft_piste" => Snowpack::soft_piste(),
        "federolf_soft" => Snowpack::federolf_soft(),
        "federolf_average" => Snowpack::federolf_average(),
        "federolf_hard" => Snowpack::federolf_hard(),
        "new_snow_10" => Snowpack::new_snow_10(),
        _ => return None,
    })
}
```

```rust
        // PHYSICS REVIEW
        Ok(match (self.material, capsule) {
            (1, _) => Obstacle::rock(shape),
            (2, true) => Obstacle::tree(foot, h - z, r),
            (3, true) => Obstacle::rail(foot, tip, r),
            (3, false) => Obstacle::steel(shape),
            (4, _) => Obstacle::park_box(shape),
            // The building signs in the current package are wall-mounted boxes.
            // judgment call (physics, 2026-12-17): a building or sign is a crash; its friction is not read
            (5, false) => Obstacle::rock(shape),
            // judgment call (physics, 2026-12-17): a building or sign is a crash; its friction is not read
            (5, true) if self.kind == 6 && x == a && y == b && h > z => {
                Obstacle::tree(foot, h - z, r)
            }
            _ => return Err("unsupported material/shape".into()),
        })
```

## Full C header

[edge_world.h](../world/include/edge_world.h)

```c
#ifndef EDGE_WORLD_H
#define EDGE_WORLD_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef uint64_t EdgeWorldHandle;
enum { EDGE_WORLD_OK=0, EDGE_WORLD_INVALID=1, EDGE_WORLD_HANDLE=2,
       EDGE_WORLD_SHORT=3, EDGE_WORLD_PACKAGE=4, EDGE_WORLD_PANIC=5 };
typedef struct {
    uint32_t schema;
    uint8_t content_sha256[32];
    uint32_t reserved;
    double min_e, min_n, max_e, max_n, spacing;
    uint64_t obstacles, relief;
} EdgeWorldInfo;
/* Kinds: 1 trunk, 2 rock, 3 tower, 4 station, 5 lodge, 6 sign.
   Materials: 1 rock, 2 wood, 3 steel, 4 polyethylene, 5 painted wood.
   Rock flags: 2 snow shelf, 4 companion, 8 cliff panel. Yaw is in radians. */
typedef struct {
    uint64_t id;
    uint32_t kind, material, flags, variant;
    /* flags & 1: foot xyz, tip xyz, yaw, radius, scale.
       Otherwise: centre xyz, OUTER half extents xyz, yaw, radius, reserved. */
    double v[9];
} EdgeObstacle;
typedef struct {
    uint32_t kind, id;
    /* 1 Ridge: at xy, along, unused, pitch, height, unused.
       2 Track: a xy, b xy, width, depth, tilt. */
    double v[7];
} EdgeRelief;
/* Caller owns buffers. Valid aligned, nonoverlapping spans throughout each call.
   Absolute ENU metres. Open and close on owner thread. Queries may run concurrently.
   Errors live on the calling thread until its next failing call. Use 0 for open errors.
   last_error returns full byte length excluding NUL, writes NUL if cap permits. */
int32_t edge_world_abi_version(void);
int32_t edge_world_open(const char* path_utf8, size_t len, EdgeWorldHandle* out);
int32_t edge_world_close(EdgeWorldHandle h);
int32_t edge_world_last_error(EdgeWorldHandle h, char* buf, size_t cap);
int32_t edge_world_info(EdgeWorldHandle h, EdgeWorldInfo* out);
/* n points: xy[2*n], output[3*n], output[n], or output[n]. Zero length is OK.
   snow_class returns the zero-based package palette index. */
int32_t edge_world_sample_surface(EdgeWorldHandle h, const double* xy, size_t n, double* out_z_gx_gy);
int32_t edge_world_sample_cover(EdgeWorldHandle h, const double* xy, size_t n, double* out_depth);
int32_t edge_world_snow_class(EdgeWorldHandle h, const double* xy, size_t n, uint8_t* out);
/* cap in records. On EDGE_WORLD_SHORT only the required count is written. */
int32_t edge_world_obstacles_near(EdgeWorldHandle h, double x, double y, double radius, EdgeObstacle* buf, size_t cap, size_t* out_count);
int32_t edge_world_relief_near(EdgeWorldHandle h, double x, double y, double radius, EdgeRelief* buf, size_t cap, size_t* out_count);
#ifdef __cplusplus
}
#endif
#endif
```
