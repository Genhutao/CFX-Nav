// Link to the static SDK so that both sides use this executable's allocator.
#include "cfx_nav.h"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <thread>
#include <vector>

static thread_local int allowance=-1;
static thread_local size_t calls=0;
void* operator new(size_t bytes) {
    ++calls;
    if (allowance==0) throw std::bad_alloc();
    if (allowance>0) --allowance;
    if (auto p=std::malloc(bytes ? bytes : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](size_t n) { return ::operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p,size_t) noexcept { std::free(p); }
void operator delete[](void* p,size_t) noexcept { std::free(p); }

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL %s:%d %s\n",__FILE__,__LINE__,#x); std::abort(); } } while (0)
namespace {
constexpr uint32_t w=96,h=48,n=w*h;
uint64_t run(uint32_t seed) {
    std::vector<uint8_t> tiles(n);
    for (uint32_t y=0;y<h;++y) if ((y+seed)%7) tiles[y*w+w/2]=1;
    uint32_t goal=n-1-seed%12;
    auto* grid=cfx_nav_create(w,h,0,0);
    auto* click=cfx_nav_create(w,h,CFX_NAV_QUERY_ONLY,0);
    auto* crowd=cfx_nav_create(w,h,0,8);
    auto* query=cfx_nav_query_create(n);
    CHECK(grid && click && crowd && query);
    CHECK(!cfx_nav_build(click,tiles.data(),0,nullptr,0));
    CHECK(!cfx_nav_build(grid,tiles.data(),0,&goal,1));
    CHECK(!cfx_nav_build(crowd,tiles.data(),0,&goal,1));
    CHECK(!cfx_nav_reserve_updates(grid,4,2));
    CHECK(!cfx_nav_spawn_uniform(crowd,1000000,100));
    cfx_nav_point samples[2048];
    uint32_t ids[]={0,133,5,49}, path[256];
    float rho[4];
    uint64_t hash=1;
    const size_t before=calls;
    for (uint32_t i=0;i<100;++i) {
        cfx_nav_edit e={3*w+10,(i+1u)&1u};
        CHECK(!cfx_nav_patch(grid,&e,1));
        CHECK(!cfx_nav_patch(click,&e,1));
        CHECK(!cfx_nav_next_batch(grid,ids,4,ids));
        CHECK(!cfx_nav_directions(grid,ids,4,samples));
        uint8_t codes[4];
        const cfx_nav_move moves[]={{0,ids[0]},{3,ids[3]}};
        CHECK(!cfx_nav_direction_codes(grid,ids,4,codes));
        CHECK(!cfx_nav_update_codes(grid,moves,2,codes,4));
        CHECK(cfx_nav_path(grid,i,path,256)>=0);
        CHECK(cfx_nav_find_path(grid,query,i,goal-1,path,256,nullptr)>=0);
        CHECK(cfx_nav_find_path(click,query,i,goal-1,path,256,nullptr)>=0);
        CHECK(!cfx_nav_query_begin(grid,query,i,goal-1));
        int progress;
        do { progress=cfx_nav_query_pump(grid,query,17); } while (progress==CFX_NAV_MORE);
        CHECK(progress==CFX_NAV_OK && cfx_nav_query_result(grid,query,path,256,nullptr)>=0);
        CHECK(!cfx_nav_step(crowd,.0625,2));
        CHECK(!cfx_nav_spawn_uniform(crowd,1.,i*3));
        CHECK(!cfx_nav_spawn(crowd,0,.5));
        CHECK(!cfx_nav_density(crowd,ids,4,rho));
        CHECK(cfx_nav_sample(crowd,samples,2048)==2048);
        hash=hash*131+ids[i%4]+uint32_t(samples[i].x*100)+uint32_t(samples[i].y*100);
    }
    cfx_nav_edit e={goal-1,1};
    CHECK(!cfx_nav_begin_update(grid,&e,1,nullptr,0));
    int rc;
    do {rc=cfx_nav_pump(grid,73);} while (rc==CFX_NAV_MORE);
    CHECK(rc==0 && calls==before);
    CHECK(cfx_nav_next(grid,goal-1)==CFX_NAV_NONE);
    cfx_nav_destroy(grid);
    cfx_nav_destroy(click);
    cfx_nav_destroy(crowd);
    cfx_nav_query_destroy(query);
    return hash;
}

// Each field commit swaps front and back goal storage. A synchronous rebuild
// in between must preserve the reservation on both sides of the swap.
void reservations() {
    const uint8_t tiles[4]={};
    const uint32_t goals[]={0,1,2,3};
    auto* grid=cfx_nav_create(4,1,0,0);
    CHECK(grid && !cfx_nav_build(grid,tiles,0,goals,1));
    CHECK(!cfx_nav_reserve_updates(grid,1,4));
    for (int i=0;i<2;++i) {
        if (i) CHECK(!cfx_nav_build(grid,tiles,0,goals,1));
        else CHECK(!cfx_nav_retarget(grid,goals+1,1));
        allowance=0;
        for (int j=0;j<3;++j) {
            CHECK(!cfx_nav_begin_update(grid,nullptr,0,goals,4));
            CHECK(!cfx_nav_pump(grid,100));
        }
        allowance=-1;
    }
    cfx_nav_destroy(grid);
}

// Fail each successive allocation through a complete transactional edit.
void failures() {
    uint8_t map[45]={};
    uint32_t goal=44;
    auto* nav=cfx_nav_create(9,5,0,3);
    CHECK(nav && !cfx_nav_build(nav,map,0,&goal,1));
    CHECK(!cfx_nav_spawn(nav,0,50) && !cfx_nav_step(nav,.25,7));
    const auto* previous=cfx_nav_next_map(nav);
    cfx_nav_metrics old;
    CHECK(!cfx_nav_stats(nav,&old));
    cfx_nav_edit edit={0,1};
    int tested=0;
    for (;tested<2048;++tested) {
        allowance=tested;
        int rc=cfx_nav_patch(nav,&edit,1);
        allowance=-1;
        if (rc==0) break;
        CHECK(rc==CFX_NAV_NOMEM);
        cfx_nav_metrics now;
        CHECK(!cfx_nav_stats(nav,&now));
        CHECK(now.version==old.version && now.ticks==old.ticks && now.remaining==old.remaining);
        CHECK(previous==cfx_nav_next_map(nav) && cfx_nav_next(nav,0)!=CFX_NAV_NONE);
    }
    CHECK(tested>0 && tested<2048 && cfx_nav_next(nav,0)==CFX_NAV_NONE);
    cfx_nav_destroy(nav);
    std::printf("PASS %d simulated allocation failures before a successful edit\n",tested);
}
}
int main() {
    reservations();
    failures();
    std::array<uint64_t,4> expected{},results{};
    for (unsigned i=0;i<4;++i) expected[i]=run(i);
    std::array<std::thread,4> threads;
    for (unsigned i=0;i<4;++i) threads[i]=std::thread([&,i]() {results[i]=run(i);});
    for (auto& t:threads) t.join();
    CHECK(expected==results);
    std::puts("PASS no new allocations in hot calls and identical output on four independent threads");
}
