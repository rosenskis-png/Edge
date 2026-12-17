// Physics review draft, Brief 6 (2026-12-17). Interim mount from descent/src/single.rs 7071c29.
// Runtime against edge-core cf01b4e and edge-world 15d993d. No solver changes.
// C17 boundary test. Build against edge_sim only, pass a Cottonwood world directory.
#include "../include/edge_sim.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
static DWORD WINAPI foreign_owner(void *param) {
    EdgeSimHandle id=*(const EdgeSimHandle *)param;
    return (edge_sim_destroy(id)==EDGE_SIM_HANDLE &&
            edge_sim_reset(id)==EDGE_SIM_HANDLE) ? 0u : 1u;
}
#endif
#define REQUIRE(c) do { if (!(c)) {fprintf(stderr, "check failed: %s\n",#c);return 1;} } while (0)
_Static_assert(sizeof(EdgeSimPose)==104,"pose");
_Static_assert(sizeof(EdgeSimSki)==6920,"ski");
_Static_assert(sizeof(EdgeSimSnapshot)==18000,"snapshot");
_Static_assert(sizeof(EdgeSimTrackTile)==1040,"tile");
#define CHECK(c) do {int code=(c); if(code){char msg[500];edge_sim_last_error(sim,msg,sizeof msg);fprintf(stderr,"%s returned %d %s\n",#c,code,msg);return 1;}}while(0)
int main(int argc,char **argv){
    if(argc!=2 && argc!=3) return 2;
    double until=argc==3?atof(argv[2]):0.005;
    EdgeWorldHandle world=0; EdgeSimHandle sim=0;
    EdgeSimConfig cfg={1,0,0,0,0.,0.};
    EdgeSimStart start={-196.,-3482.,-1.5707963267948966,8.,0.};
    EdgeSimInput cmd={0.,0.,0.};
    EdgeSimSnapshot shot={0},again={0};
    REQUIRE(edge_sim_abi_version()==1 && edge_world_abi_version()==1);
    REQUIRE(!edge_world_open(argv[1],strlen(argv[1]),&world));
    REQUIRE(edge_sim_create(world,NULL,&sim)==EDGE_SIM_INVALID);
    REQUIRE(edge_sim_last_error(0,NULL,0)>0);
    CHECK(edge_sim_create(world,&cfg,&sim));
    REQUIRE(edge_sim_reset(sim)==EDGE_SIM_INVALID);
    REQUIRE(edge_sim_start(sim,NULL)==EDGE_SIM_INVALID);
#ifdef _WIN32
    HANDLE thread=CreateThread(NULL,0,foreign_owner,&sim,0,NULL);
    DWORD result=1;
    REQUIRE(thread && WaitForSingleObject(thread,INFINITE)==WAIT_OBJECT_0);
    REQUIRE(GetExitCodeThread(thread,&result) && !result);
    CloseHandle(thread);
#endif
    CHECK(edge_world_close(world));
    REQUIRE(edge_sim_advance(sim,0.,&cmd,&shot)==EDGE_SIM_INVALID);
    CHECK(edge_sim_start(sim,&start));
    REQUIRE(edge_sim_advance(sim,until,NULL,&shot)==EDGE_SIM_INVALID);
    REQUIRE(edge_sim_track_tiles(sim,NULL,0,NULL)==EDGE_SIM_INVALID);
    CHECK(edge_sim_advance(sim,until,&cmd,&shot));
    REQUIRE(shot.version==1&&shot.time_s>=until&&shot.skis[1].node_count>1);
    size_t n=0;
    int status=edge_sim_track_tiles(sim,NULL,0,&n);
    printf("steps=%llu nodes=%u,%u t=%.9g tiles=%zu\n",(unsigned long long)shot.steps,shot.skis[0].node_count,shot.skis[1].node_count,shot.time_s,n);
    REQUIRE(n && status==EDGE_SIM_SHORT);
    REQUIRE(edge_sim_track_tiles(sim,NULL,n,&n)==EDGE_SIM_INVALID);
    EdgeSimTrackTile *tiles=calloc(n,sizeof *tiles);
    REQUIRE(tiles);
    CHECK(edge_sim_track_tiles(sim,tiles,n,&n));free(tiles);
    CHECK(edge_sim_track_tiles(sim,NULL,0,&n));REQUIRE(n==0);
    CHECK(edge_sim_reset(sim));CHECK(edge_sim_advance(sim,until,&cmd,&again));
    REQUIRE(!memcmp(shot.skis,again.skis,sizeof shot.skis));
    // Probe the first failed solve on the survey too. Check the error
    // boundary independently of whether the physics subsequently converges.
    if(until<0.025){
        int probe=edge_sim_advance(sim,0.025,&cmd,&again);
        if(probe==EDGE_SIM_SOLVE){
            char error[500];
            REQUIRE(edge_sim_last_error(sim,error,sizeof error)>0);
            printf("25ms SOLVE at %.9g, %s\n",again.time_s,error);
            REQUIRE((again.flags & EDGE_SIM_STALLED)!=0);
            REQUIRE(again.time_s>=shot.time_s && again.time_s<0.025);
            if(again.steps==shot.steps) REQUIRE(!memcmp(shot.skis,again.skis,sizeof shot.skis));
            REQUIRE(edge_sim_advance(sim,0.025,&cmd,&shot)==EDGE_SIM_SOLVE);
        } else {
            REQUIRE(!probe && again.time_s>=0.025);
            puts("25ms solved");
        }
    }
    CHECK(edge_sim_destroy(sim));
    REQUIRE(edge_sim_reset(sim)==EDGE_SIM_HANDLE);
    puts("C pass");
    return 0;
}
