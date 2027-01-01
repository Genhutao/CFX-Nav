#include "batch_jobs.hpp"
#include "heading_cache.hpp"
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
    std::vector<uint32_t> moved(size_t(count)+1,77);
    std::copy_n(ids.begin(),count,moved.begin());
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

static void cacheEvents(cfx_nav* grid,uint32_t goal) {
    constexpr uint32_t slots=8193, w=1024;
    std::vector<uint32_t> cells(slots);
    for (uint32_t i=0;i<slots;++i) cells[i]=i%w;
    cfx_example::HeadingCache cache(grid,slots);
    CHECK(!cache.update_moves(cells.data(),nullptr,0));
    auto verify=[&] {
        std::vector<cfx_nav_point> full(slots);
        CHECK(!cfx_nav_directions(grid,cells.data(),slots,full.data()));
        for (uint32_t i=0;i<slots;++i) {
            CHECK(cache.headings()[i].x==full[i].x);
            CHECK(cache.headings()[i].y==full[i].y);
        }
    };
    verify();
    std::vector<cfx_nav_move> events;
    for (uint32_t i=0;i<4099;++i) {
        const uint32_t slot=(97*i)%slots;
        const uint32_t cell=i%3 ? w+i%w : CFX_NAV_NONE;
        events.push_back({slot,cell});
        cells[slot]=cell;
    }
    // The final event for slot zero falls in a different temporary block.
    events.push_back({0,goal});
    cells[0]=goal;
    CHECK(!cache.update_moves(cells.data(),events.data(),uint32_t(events.size())));
    verify();
    const cfx_nav_move bad[]={{0,1},{slots,0}};
    CHECK(cache.update_moves(cells.data(),bad,2)==CFX_NAV_INVALID);
    CHECK(cache.update_moves(nullptr,bad,1)==CFX_NAV_INVALID);
    CHECK(cache.update_moves(cells.data(),nullptr,1)==CFX_NAV_INVALID);
    verify();
    std::vector<uint32_t> changed(4097);
    for (uint32_t i=0;i<changed.size();++i) {
        changed[i]=i+159;
        cells[changed[i]]=i%2 ? goal : i%w;
    }
    CHECK(!cache.update(cells.data(),changed.data(),uint32_t(changed.size())));
    verify();
    // The endpoints still suggest a dense range, but a middle slot is outside it.
    changed[97]=slots-1;
    cells.back()=cache.headings().back().x==0.f ? 0 : CFX_NAV_NONE;
    CHECK(!cache.update(cells.data(),changed.data(),uint32_t(changed.size())));
    verify();
    // No movement events arrive on a retarget, yet every cached entry must refresh.
    const uint32_t newGoal=w;
    CHECK(!cfx_nav_retarget(grid,&newGoal,1));
    CHECK(!cache.update_moves(cells.data(),nullptr,0));
    verify();
    cache.invalidate();
    cells[0]=newGoal;
    CHECK(!cache.update_moves(cells.data(),nullptr,0));
    verify();
}

static void singleGoal(cfx_nav* grid,cfx_example::BatchJobs& serial,cfx_example::BatchJobs& team,
                       uint32_t goal) {
    constexpr uint32_t w=1024, n=w*w, count=65536+107;
    CHECK(!cfx_nav_retarget(grid,&goal,1));
    std::mt19937 rng(1528);
    std::vector<uint32_t> ids(count);
    for (auto& v:ids) v=rng()%n; // walls and open but unreachable cells
    ids[3]=goal;
    ids[5]=1;
    compare(serial,grid,ids,count);
    for (uint32_t i=0;i<count;++i)
        if (i%5==0) ids[i]=(i%2 ? CFX_NAV_NONE : n);
    compare(serial,grid,ids,count);
    compare(team,grid,ids,count);

    std::vector<uint8_t> codes(count+1,55), expected=codes;
    std::vector<cfx_nav_move> events(count);
    const auto* map=cfx_nav_direction_map(grid);
    for (uint32_t i=0;i<count;++i) {
        const uint32_t slot=rng()%(count-1);
        events[i]={slot,ids[i]};
        expected[slot]=ids[i]<n ? map[ids[i]] : 4;
    }
    const auto last=events.back();
    events.back().slot=count;
    CHECK(cfx_nav_update_codes(grid,events.data(),count,codes.data(),count)==CFX_NAV_INVALID);
    CHECK(std::all_of(codes.begin(),codes.end(),[](uint8_t c){return c==55;}));
    events.back()=last;
    CHECK(!cfx_nav_update_codes(grid,events.data(),count,codes.data(),count));
    CHECK(codes==expected);

    // Adversarial layout samples: unexpected holes between nearby probe pairs
    // must stay safe. The same holds when every sampled ID is invalid.
    for (uint32_t i=0;i<32;++i) {
        const auto a=i*(count/32);
        ids[a]=1; ids[a+1]=2;
    }
    compare(serial,grid,ids,count);
    for (uint32_t i=0;i<32;++i) ids[i*(count/32)]=CFX_NAV_NONE;
    compare(serial,grid,ids,count);
    cacheEvents(grid,goal);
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
    singleGoal(grid.get(),serial,team,goals.front());
    std::puts("PASS scattered, sorted and mixed batches, sparse events, in-place IDs and short tails");
}
