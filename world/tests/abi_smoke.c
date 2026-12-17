/* C17 smoke test against the release cdylib. Pass the package directory as argv[1]. */
#include "../include/edge_world.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
_Static_assert(sizeof(EdgeWorldInfo) == 96, "info layout");
_Static_assert(sizeof(EdgeObstacle) == 96, "obstacle layout");
_Static_assert(sizeof(EdgeRelief) == 64, "relief layout");
int main(int argc, char **argv) {
    if (argc != 2) return 2;
    EdgeWorldHandle h = 0;
    EdgeWorldInfo info = {0};
    char msg[256];
    assert(edge_world_abi_version() == 1);
    if (edge_world_open(argv[1], strlen(argv[1]), &h)) {
        edge_world_last_error(0, msg, sizeof msg);
        fprintf(stderr, "%s\n", msg);
        return 1;
    }
    assert(h && !edge_world_info(h, &info));
    const double p[] = {info.min_e, info.min_n, info.max_e, info.max_n};
    double z[6], d[2];
    uint8_t snow[2];
    assert(!edge_world_sample_surface(h, p, 2, z));
    assert(!edge_world_sample_cover(h, p, 2, d));
    assert(!edge_world_snow_class(h, p, 2, snow));
    assert(d[0] >= 0. && d[1] >= 0.);
    size_t count = 0;
    int status = edge_world_obstacles_near(h, 304, -156, 10, NULL, 0, &count);
    if (count) {
        assert(status == EDGE_WORLD_SHORT);
        EdgeObstacle *rows = calloc(count, sizeof *rows);
        assert(rows && !edge_world_obstacles_near(h, 304, -156, 10, rows, count, &count));
        assert(rows[0].id);
        free(rows);
    } else assert(!status);
    status = edge_world_relief_near(h, 0, 0, 256, NULL, 0, &count);
    if (count) {
        assert(status == EDGE_WORLD_SHORT);
        EdgeRelief *rows = calloc(count, sizeof *rows);
        assert(rows && !edge_world_relief_near(h, 0, 0, 256, rows, count, &count));
        assert(rows[0].kind);
        free(rows);
    } else assert(!status);
    assert(!edge_world_close(h) && !edge_world_close(h));
    assert(edge_world_info(h, &info) == EDGE_WORLD_HANDLE);
    assert(edge_world_last_error(h, msg, sizeof msg) > 0);
    puts("C ABI pass");
    return 0;
}
