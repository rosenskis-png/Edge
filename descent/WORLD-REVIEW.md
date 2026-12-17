# Cottonwood • World ABI 1

Read-only draft based on `0dd0e8ea8150d07071a41751a710c4dc90a31279`. The live proof used schema 2 with 15 payloads, content SHA-256 `0db031c2ba5959e60480d8adf34299d35910ac8e2efc9c794c4b9f3c38eafee9`. The legacy schema 1 layout has synthetic coverage. The new DLL has no step or force export.

## Integration status

- The world can be opened and queried from C, C++ and Rust. Prefer `World::try_region` to retain IDs and handle unsupported contact semantics. The requested `snow_region` convenience method returns bare Snow and requires a supported region. It panics for unsupported inputs. It is never called across the C boundary.
- **Hold solver integration** until the [core requests](REQUESTS.md) are resolved. In particular a normal skier-sized query across several groom knots cannot currently be represented faithfully. Fourteen painted-wood records are queryable but cannot become core obstacles. Stable IDs are paired by index with the constructed subset.
- The 256 m tile search expands by the maximum reach of a record, then tests the actual planar footprint against the disk. A tile crossing does not duplicate an obstacle. Duplicated track records coalesce by kind and ID. Box extents are outer dimensions in the file. Subtract the rounding radius to obtain the inner half extents in core.
- Absolute ENU coordinates, lengths in metres. Core slot zero is the fallback pack. Package slot k enters SnowMap as k+1. The C interface returns k. Cover is still a placeholder.
- Current payload has 868,305 obstacles, including 625,744 trunks. There are 216,589 ridge patches and 17,432 distinct tracks. These records remain in the query index until region selection.
- `Cottonwood.cmd -EdgeWorldDll` opts into the DLL. The mirror remains the default. Mesh workers collect positions and anchors for a single batched call per tile. There is no persistent sampled-height cache. Both matched capture runs passed nine lift trips.

## Reproduction and results

Run from the workspace root. Use the real package directory in EDGE_WORLD_PACKAGE only for the optional million-sample run. The regular suite generates tiny packages, including boundary-spanning trunks, a yawed lip, bad hashes and concurrent queries on one handle.

| Command | Result |
| --- | --- |
| `cargo test --release -p edge-world` | 23 passed, 0 failed, 1 ignored. Doc tests 0 |
| `cargo test --release -p edge-world real_million -- --ignored --nocapture` | 1 passed, 0 failed. Open 1.422 s |
| `cargo clippy --workspace --all-targets` | Finished, 0 warnings |
| `bench/golden.sh threads` | thread count identical. Golden identical across 4 scenarios |
| `cargo build --release -p edge-world` | rlib and cdylib built |
| C17 header smoke test | C ABI pass, including both record queries and stale handle |

On a Windows x64 developer prompt, build the DLL first. Set EDGE_WORLD_PACKAGE to a UTF-8 package directory and compile the [C test](../world/tests/abi_smoke.c).

```bat
cl /nologo /TC /std:c17 /O2 /W4 /WX /Fo:target\release\abi.obj /Fe:target\release\abi.exe world\tests\abi_smoke.c /link target\release\edge_world.dll.lib
target\release\abi.exe "%EDGE_WORLD_PACKAGE%"
```

## Sampling throughput

The standalone process took 1.3632 s to open. Peak process working set through open was 722.99 MiB, before allocating comparison buffers or the separate mirror. In Unreal, open took 1.411 s. Each standalone row uses one million random XY points, seed 7813, best of four passes, 65,536 per DLL batch. Local squares extend 410 m either side of the centre. The final 5,250 m half-span exercises clamping too.

| Centre E, N | DLL million/s | Mirror million/s | Bit-exact (z, dx, dy) |
| --- | ---: | ---: | ---: |
| −196, −3482 | 45.227 | 47.155 | 1,000,000 |
| 2484, −2312 | 45.554 | 47.221 | 1,000,000 |
| −96, −97 | 45.332 | 47.241 | 1,000,000 |
| 890, −1516 | 44.605 | 47.027 | 1,000,000 |
| 304, −156 | 45.302 | 47.137 | 1,000,000 |
| 0, −1152, resort-wide | 8.345 | 8.305 | 1,000,000 |
| Unreal ParallelFor | 565.444 | 606.569 | 4,194,304 |

Maximum difference 0 in every component. Unreal ran 64 batches of 65,536 points across its worker pool, warmed both paths and alternated their order over six repetitions. This measures sampling throughput in the engine. It excludes triangulation, streaming and GPU drawing.

## Tables for physics sign-off

[Source of the preset table](../world/src/palette.rs)

```rust
// PHYSICS REVIEW
pub fn preset(name: &str) -> Option<Snowpack> {
    Some(match name {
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

[Source of the constructor table](../world/src/features.rs)

```rust
        // PHYSICS REVIEW
        Ok(match (self.material, capsule) {
            (1, _) => Obstacle::rock(shape),
            (2, true) => Obstacle::tree(foot, h - z, r),
            (3, true) => Obstacle::rail(foot, tip, r),
            (3, false) => Obstacle::steel(shape),
            (4, _) => Obstacle::park_box(shape),
            (5, _) => return Err("core lacks a painted-wood constructor".into()),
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
