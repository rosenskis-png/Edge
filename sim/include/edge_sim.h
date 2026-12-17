// Game solver preset, from world-sim 69eab36 and core 4cf8f0e (2026-12-17).
// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
#ifndef EDGE_SIM_H
#define EDGE_SIM_H
#include <stdint.h>
#include <stddef.h>
#include "../../world/include/edge_world.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Load both edge_world_* and edge_sim_* from the same edge_sim library.
   Handles do not cross library instances. A sim retains its package on create.
   All sim calls, including destroy, run on the creating thread. */
typedef uint64_t EdgeSimHandle;
enum { EDGE_SIM_OK=0, EDGE_SIM_INVALID=1, EDGE_SIM_HANDLE=2,
       EDGE_SIM_SHORT=3, EDGE_SIM_SOLVE=4, EDGE_SIM_PANIC=5 };
enum { EDGE_SIM_HIGH_EDGE=1, EDGE_SIM_STALLED=2, EDGE_SIM_OBSTACLE=4, EDGE_SIM_FALLEN=8 };
enum { EDGE_SIM_NODES=64, EDGE_SIM_CONTACTS=128, EDGE_SIM_TILE_SIDE=16 };
typedef struct {
    uint32_t version, play, race, reserved; /* 1, game vs default (1/0), game sets velocity 1e-8 and keeps the core residual, GS vs CA (1/0), 0 */
    double delay_s, pitch_nm;
} EdgeSimConfig;
typedef struct {
    double east, north, heading, speed, stance; /* metres, CCW radians from east, m/s, [-1,1] */
} EdgeSimStart;
typedef struct { double edge, rotary, stance; } EdgeSimInput; /* each [-1,1] */
typedef struct {
    double xyz[3], quat_wxyz[4], velocity[3], angular[3]; /* absolute ENU, m/s, rad/s */
} EdgeSimPose;
typedef struct {
    /* Both legacy slider fields now report the same shared body pose. */
    EdgeSimPose plate, slider, nodes[EDGE_SIM_NODES];
    uint32_t node_count, reserved;
    double edge, slip, load, tip, tail, relative_yaw; /* radians and N */
} EdgeSimSki;
typedef struct {
    uint64_t id;           /* dominant stable obstacle id per reporting term */
    double force, penetration; /* term object normal N, deepest term penetration m */
    uint32_t term, reserved;
} EdgeSimContact;
typedef struct {
    uint32_t version, flags;
    double time_s, h_s, lag_s;
    EdgeSimSki skis[2]; /* left, right */
    uint64_t newton_iterations, retries, steps; /* cumulative over scheduled steps, excludes settle.
       Iterations are the last accepted subsolve per step. Retries count extra accepted subsolves. */
    uint32_t contact_count, reserved;
    EdgeSimContact contacts[EDGE_SIM_CONTACTS];
} EdgeSimSnapshot;
typedef struct {
    int64_t east, north; /* signed indices of 0.32 m tiles */
    float depth[EDGE_SIM_TILE_SIDE * EDGE_SIM_TILE_SIDE]; /* metres, positive down, x fastest */
} EdgeSimTrackTile;
/* Valid nonoverlapping, aligned struct pointers. Lengths count records except
   last_error, which returns bytes excluding the trailing NUL. Use h=0 for
   create failures. Retrieve the message on the failing thread. */
int32_t edge_sim_abi_version(void);
int32_t edge_sim_last_error(EdgeSimHandle h, char* buf, size_t cap);
int32_t edge_sim_create(EdgeWorldHandle world, const EdgeSimConfig* config, EdgeSimHandle* out);
int32_t edge_sim_destroy(EdgeSimHandle h);
int32_t edge_sim_start(EdgeSimHandle h, const EdgeSimStart* start);
int32_t edge_sim_reset(EdgeSimHandle h); /* new replay from original start, clear display tiles */
/* FALLEN returns OK with the last whole snapshot and no further integration
   until reset. Callers must check flags before requesting more time.
   Whole steps. On EDGE_SIM_SOLVE the stalled snapshot is the last whole step. Reset before continuing. */
int32_t edge_sim_advance(EdgeSimHandle h, double until_time, const EdgeSimInput* input, EdgeSimSnapshot* out);
/* Insufficient capacity leaves all pending deltas queued and writes the required count. */
int32_t edge_sim_track_tiles(EdgeSimHandle h, EdgeSimTrackTile* buf, size_t cap, size_t* count);
#ifdef __cplusplus
}
#endif
#endif
