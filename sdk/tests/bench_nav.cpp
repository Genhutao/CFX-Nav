// Reproducible client-side wall clock benchmark. Every timed call goes
// through the public ABI. Cold build, local edits and ticks are separate.
#include "cfx_nav.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

namespace {
using Clock=std::chrono::steady_clock;
double us(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double,std::micro>(b-a).count();
}
void require(bool ok) { if (!ok) { std::fprintf(stderr,"Invalid benchmark result\n"); std::exit(1); } }
struct Timing {
    std::vector<double> values;
    void add(Clock::time_point a,Clock::time_point b) { values.push_back(us(a,b)); }
    void print(const char* name) {
        std::sort(values.begin(),values.end());
        size_t n=values.size();
        auto quantile=[&](size_t p){return values[(p*n+99)/100-1];};
        std::printf("  %-31s n=%4zu  p50=%10.3f p95=%10.3f p99=%10.3f us\n",
                    name,n,quantile(50),quantile(95),quantile(99));
    }
};
// Group sub-microsecond operations to avoid zero durations at the wall
// clock's resolution. Each observation is the mean of one such block.
template<int repeats=1,class Fn> void measure(const char* title,int n,Fn operation) {
    Timing timing;
    const int warm=n<20 ? 2 : 20;
    for (int i=0;i<warm+n;++i) {
        auto t=Clock::now();
        for (int j=0;j<repeats;++j) operation(i*repeats+j);
        auto end=Clock::now();
        if (i>=warm) timing.values.push_back(us(t,end)/repeats);
    }
    timing.print(title);
}
void run(uint32_t w,uint32_t h,uint32_t side,uint32_t mass,uint32_t cap) {
    const uint32_t n=w*h;
    std::vector<uint8_t> tiles(n);
    for (uint32_t x=15;x<w-5;x+=32)
        for (uint32_t y=0;y<h;++y) tiles[y*w+x]=uint8_t((y+x)%48>=8);
    uint32_t goals[]={w-2,w*(h-1)-2};
    auto* route=cfx_nav_create(w,h,0,0);
    require(route!=nullptr);
    auto start=Clock::now();
    require(cfx_nav_build(route,tiles.data(),0,goals,2)==0);
    std::printf("Grid %ux%u, route build %.2f ms (one call)\n",w,h,us(start,Clock::now())/1000.);
    auto* click=cfx_nav_create(w,h,CFX_NAV_QUERY_ONLY,0);
    require(click!=nullptr);
    start=Clock::now();
    require(!cfx_nav_build(click,tiles.data(),0,nullptr,0));
    std::printf("  query only, first load %.2f us, %u tile bytes\n",us(start,Clock::now()),n);
    measure<128>("query only, gate toggle x128",256,[&](int i) {
        cfx_nav_edit edit={w-3,(i+1u)&1u};
        require(!cfx_nav_patch(click,&edit,1));
    });
    std::mt19937 rng(777);
    std::vector<uint32_t> src(100000),out(src.size());
    std::vector<cfx_nav_point> dirs(src.size());
    for (auto& v:src) do { v=rng()%n; } while (tiles[v]);
    // Rotate through 100k IDs, avoiding a single artificially hot 1k batch.
    measure("next batch 1,000",800,[&](int i) {
        require(!cfx_nav_next_batch(route,src.data()+(i%100)*1000,1000,out.data()));
    });
    measure("direction vectors 1,000",800,[&](int i) {
        require(!cfx_nav_directions(route,src.data()+(i%100)*1000,1000,dirs.data()));
    });
    measure("next batch 100,000",256,[&](int) {
        require(!cfx_nav_next_batch(route,src.data(),100000,out.data()));
    });
    measure("direction vectors 100,000",256,[&](int) {
        require(!cfx_nav_directions(route,src.data(),100000,dirs.data()));
    });
    measure("full path",256,[&](int i) {
        require(cfx_nav_path(route,src[i],out.data(),uint32_t(out.size()))>0);
    });
    auto* query=cfx_nav_query_create(32768);
    require(query!=nullptr);
    measure<128>("A* local offset 9 x 12 x128",256,[&](int i) {
        uint32_t from=w*(i%(h-12))+1, cost=0;
        int len=cfx_nav_find_path(route,query,from,from+9+w*12,out.data(),1024,&cost);
        require(len==13 && cost==156);
    });
    measure("A* through gates 74 x 42",256,[&](int i) {
        uint32_t from=w*(i%(h-42))+1, to=from+74+w*42;
        int len=cfx_nav_find_path(route,query,from,to,out.data(),1024,nullptr);
        require(len>0 && len<=1024 && out[len-1]==to);
    });
    measure<128>("query only, open 12 x 96 x128",256,[&](int i) {
        // A clear north-south strip between the edge and the first wall.
        const uint32_t from=1u+uint32_t(i%32)*w;
        uint32_t cost=0;
        int len=cfx_nav_find_path(click,query,from,from+96*w+12,out.data(),1024,&cost);
        require(len==97 && cost==1008 && out[len-1]==from+96*w+12);
    });
    Timing pathSlices, paths;
    for (uint32_t i=0;i<72;++i) {
        const uint32_t from=1u+(i%47)*w, to=from+148+96*w;
        const auto begin=Clock::now();
        require(!cfx_nav_query_begin(click,query,from,to));
        int status;
        do {
            const auto t=Clock::now();
            status=cfx_nav_query_pump(click,query,128);
            const auto done=Clock::now();
            if (i>=8) pathSlices.add(t,done);
        } while (status==CFX_NAV_MORE);
        uint32_t cost=0;
        const int len=cfx_nav_query_result(click,query,out.data(),1024,&cost);
        const auto end=Clock::now();
        require(!status && len>0 && len<=1024 && out[len-1]==to);
        if (i>=8) paths.add(begin,end);
        uint32_t expected;
        require(cfx_nav_find_path(route,query,from,to,nullptr,0,&expected)==len && expected==cost);
    }
    pathSlices.print("A* slice, 128 units");
    paths.print("A* all slices 148 x 96");
    cfx_nav_destroy(click);
    cfx_nav_query_destroy(query);
    measure<128>("peripheral obstacle toggle x128",256,[&](int i) {
        cfx_nav_edit edit={1,(i+1u)&1u};
        require(!cfx_nav_patch(route,&edit,1));
    });
    // This can invalidate a whole subtree. Never fold it into a query timing.
    measure("near-goal obstacle toggle",12,[&](int i) {
        cfx_nav_edit edit={w-3,(i+1u)&1u};
        require(!cfx_nav_patch(route,&edit,1));
    });
    auto reserved=Clock::now();
    require(!cfx_nav_reserve_updates(route,1,2));
    auto begun=Clock::now();
    cfx_nav_edit gate={w-3,1};
    require(!cfx_nav_begin_update(route,&gate,1,nullptr,0));
    auto running=Clock::now();
    Timing slices;
    int rc=0;
    do {
        auto t=Clock::now();
        rc=cfx_nav_pump(route,2048);
        slices.add(t,Clock::now());
    } while (rc==CFX_NAV_MORE);
    auto finished=Clock::now();
    require(!rc && cfx_nav_next(route,w-3)==CFX_NAV_NONE);
    std::printf("  staged change: reserve %.2f ms, begin %.2f us, total solve %.2f ms\n",
                us(reserved,begun)/1000.,us(begun,running),us(running,finished)/1000.);
    slices.print("one slice, 2,048 units");
    cfx_nav_destroy(route);

    auto* crowd=cfx_nav_create(w,h,0,side);
    start=Clock::now();
    require(crowd && !cfx_nav_build(crowd,tiles.data(),0,goals,2));
    auto built=Clock::now();
    require(!cfx_nav_spawn_uniform(crowd,mass,40));
    auto injected=Clock::now();
    cfx_nav_metrics m;
    require(!cfx_nav_stats(crowd,&m));
    std::printf("Volume side=%u, regions=%u, mass=%u, samples=%u, cold build %.2f ms, inject %.2f ms\n",
                side,m.regions,mass,cap,us(start,built)/1000.,us(built,injected)/1000.);
    std::vector<cfx_nav_point> samples(cap);
    Timing step,sample,frame;
    for (int i=0;i<544;++i) {
        const auto a=Clock::now();
        require(!cfx_nav_step(crowd,.0625,1));
        const auto b=Clock::now();
        int count=cfx_nav_sample(crowd,samples.data(),cap);
        const auto c=Clock::now();
        require(count>0 && count<=int(cap));
        if (i>=32) { step.add(a,b); sample.add(b,c); frame.add(a,c); }
    }
    step.print("volume tick");
    sample.print("position extraction");
    frame.print("tick + extraction");
    require(!cfx_nav_stats(crowd,&m) && m.ticks==544 && m.spawned==mass);
    measure("uniform spawn, cached cutoff",256,[&](int) {
        require(!cfx_nav_spawn_uniform(crowd,100.,40));
    });
    measure("uniform spawn, moving cutoff",256,[&](int i) {
        require(!cfx_nav_spawn_uniform(crowd,100.,(w+i%100u)*4));
    });
    cfx_nav_destroy(crowd);
}
}

int main() {
    std::puts("x128: each observation measures 128 calls and reports microseconds per call.");
    run(256,144,8,50000,8192);
    run(2560,1440,32,1000000,130000);
}
