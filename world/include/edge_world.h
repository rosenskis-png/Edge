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
