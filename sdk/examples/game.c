/* An engine owns its units and updates their cell IDs in a single batch.
 * On continuous maps use cfx_nav_directions with your own collision system. */
#include "cfx_nav.h"
#include <stdio.h>
#include <stdlib.h>

#define W 12
#define H 7
#define CELL(x,y) ((y)*W+(x))

static int demo(cfx_nav* nav) {
    uint8_t walls[W*H]={0};
    uint32_t exits[]={CELL(11,0),CELL(11,6)};
    uint32_t actors[]={CELL(0,0),CELL(1,4),CELL(0,6)};
    uint32_t tick, i;
    cfx_nav_edit doors[]={{CELL(5,1),1},{CELL(5,5),0}};
    for (i=0;i<H;++i) walls[CELL(5,i)]=1;
    walls[CELL(5,1)]=0;
    /* Reserve once at load time. Upload one row per call here. A game
     * may spread both the upload and the solve over several frames. */
    if (cfx_nav_reserve_updates(nav,2,2) || cfx_nav_begin_build(nav,exits,2)) return 1;
    for (i=0;i<W*H;i+=W)
        if (cfx_nav_write_tiles(nav,i,walls+i,W)) return 1;
    {
        int rc;
        do { rc=cfx_nav_pump(nav,32); } while (rc==CFX_NAV_MORE);
        if (rc!=CFX_NAV_OK) return 1;
    }
    /* Store one byte per actor. Refresh all slots after a map change. */
    {
        uint8_t codes[3];
        cfx_nav_move move={1,CFX_NAV_NONE};
        if (cfx_nav_direction_codes(nav,actors,3,codes) || codes[1]==4) return 7;
        if (cfx_nav_update_codes(nav,&move,1,codes,3) || codes[1]!=4) return 8;
        move.cell=actors[1];
        if (cfx_nav_update_codes(nav,&move,1,codes,3) || codes[1]==4) return 9;
    }
    /* A scout can choose its own destination while the crowd uses the exits. */
    {
        cfx_nav_query* q=cfx_nav_query_create(W*H);
        uint32_t path[W*H], cost=0;
        int length=cfx_nav_find_path(nav,q,actors[2],CELL(10,3),path,W*H,&cost);
        cfx_nav_query_destroy(q);
        if (length<1 || path[length-1]!=CELL(10,3)) return 6;
        printf("Scout path has %d cells and costs %u\n",length,cost);
    }
    for (tick=0;tick<24;++tick) {
        if (tick==2 && cfx_nav_patch(nav,doors,2)) return 2;
        if (cfx_nav_next_batch(nav,actors,3,actors)) return 3;
        for (i=0;i<3;++i) if (actors[i]==CFX_NAV_NONE) return 4;
    }
    for (i=0;i<3;++i) {
        if (actors[i]!=exits[0] && actors[i]!=exits[1]) return 5;
        printf("Actor %u reached (%u,%u)\n",i,actors[i]%W,actors[i]/W);
    }
    return 0;
}

int main(void) {
    cfx_nav* nav=cfx_nav_create(W,H,0,0);
    if (!nav || cfx_nav_version()!=CFX_NAV_VERSION) return EXIT_FAILURE;
    int result=demo(nav);
    cfx_nav_destroy(nav);
    return result;
}
