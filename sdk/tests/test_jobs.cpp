#include "batch_jobs.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL %s:%d %s\n",__FILE__,__LINE__,#x); std::abort(); } } while (0)

// Cover small calls, multiple unfinished chunks, remainder batches, in-place
// movement, repeated slot IDs, invalid cells and scattered large-grid reads.
static void compare(cfx_example::BatchJobs& team,const cfx_nav* grid,
                    const std::vector<uint32_t>& ids,uint32_t count) {
    constexpr uint32_t w=1024, n=w*w;
    const auto* directions=cfx_nav_direction_map(grid);
    const auto* next=cfx_nav_next_map(grid);
    std::vector<uint8_t> codes(count+1,99);
    std::vector<cfx_nav_point> vectors(count+1,{2.f,2.f});
    std::vector<uint32_t> moved(ids.begin(),ids.begin()+count);
    moved.push_back(77);
    CHECK(!team.codes(grid,ids.data(),count,codes.data()));
    CHECK(!team.directions(grid,ids.data(),count,vectors.data()));
    CHECK(!team.next(grid,moved.data(),count,moved.data()));
    CHECK(codes.back()==99 && vectors.back().x==2 && moved.back()==77);
    for (uint32_t i=0;i<count;++i) {
        const uint32_t v=ids[i];
        const int code=v<n ? directions[v] : 4;
        const int dx=code%3-1, dy=code/3-1;
        const float k=dx && dy ? .70710678f : 1.f;
        CHECK(moved[i]==(v<n ? next[v] : CFX_NAV_NONE));
        CHECK(codes[i]==code);
        CHECK(std::abs(vectors[i].x-dx*k)<1e-6f && std::abs(vectors[i].y-dy*k)<1e-6f);
    }
}

int main() {
    constexpr uint32_t w=1024, n=w*w;
    std::unique_ptr<cfx_nav,decltype(&cfx_nav_destroy)> grid(
        cfx_nav_create(w,w,0,0),cfx_nav_destroy);
    CHECK(grid);
    cfx_example::BatchJobs team(4,4096), serial(1);
    CHECK(team.next(grid.get(),nullptr,0,nullptr)==CFX_NAV_NOT_READY);
    CHECK(team.next(nullptr,nullptr,0,nullptr)==CFX_NAV_INVALID);
    std::vector<uint8_t> walls(n,1);
    std::vector<uint32_t> goals;
    for (uint32_t y=0;y<w-3;y+=11) {
        std::fill_n(walls.begin()+y*w,w*3,0);
        goals.push_back(y*w+2*w-1);
    }
    CHECK(!cfx_nav_build(grid.get(),walls.data(),0,goals.data(),uint32_t(goals.size())));
    CHECK(!team.codes(grid.get(),nullptr,0,nullptr));
    CHECK(team.codes(grid.get(),nullptr,n,nullptr)==CFX_NAV_INVALID);
    std::mt19937 rng(8241);
    std::vector<uint32_t> ids(16384*8+107);
    for (auto& v:ids) v=goals[rng()%goals.size()]+1-w+(rng()%w);
    for (size_t i=31;i<ids.size();i+=43) ids[i]=i%2 ? n+1 : CFX_NAV_NONE;
    for (size_t i=15;i<ids.size();i+=137) ids[i]=w*6;
    for (uint32_t count:{1u,97u,4095u,4096u,4097u,8192u,16385u,65535u,65536u,65537u,uint32_t(ids.size())}) {
        compare(serial,grid.get(),ids,count);
        compare(team,grid.get(),ids,count);
    }
    for (unsigned frame=0;frame<128;++frame) {
        std::rotate(ids.begin(),ids.begin()+17,ids.end());
        compare(team,grid.get(),ids,4097+rng()%30000);
        if (frame%16==0) {
            const cfx_nav_edit edit={31,(frame/16)%2};
            CHECK(!cfx_nav_patch(grid.get(),&edit,1));
        }
    }
    std::sort(ids.begin(),ids.end());
    compare(serial,grid.get(),ids,uint32_t(ids.size()));
    compare(team,grid.get(),ids,uint32_t(ids.size()));
    cfx_example::BatchJobs tiny(3,7);
    for (unsigned i=0;i<1000;++i) compare(tiny,grid.get(),ids,8+rng()%80);
    std::puts("PASS scattered and sorted batches, 1/3/4 workers, in-place IDs and short tails");
}
