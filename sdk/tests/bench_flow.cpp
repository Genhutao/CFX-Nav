// Deterministic CPU field benchmark through the public C99 API only.
// The same file also builds against the v1.0.0 SDK for A/B comparisons.
#include "cfx_nav.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace {
using Clock=std::chrono::steady_clock;
using Ids=std::vector<uint32_t>;
using Handle=std::unique_ptr<cfx_nav,decltype(&cfx_nav_destroy)>;

void check(bool ok,const char* what) {
    if (!ok) { std::fprintf(stderr,"bench_flow: %s\n",what); std::exit(1); }
}
double elapsed(Clock::time_point begin,Clock::time_point end) {
    return std::chrono::duration<double,std::micro>(end-begin).count();
}
struct Times {
    std::vector<double> v;
    void report(const std::string& map,const char* test,uint32_t agents=0) {
        std::sort(v.begin(),v.end());
        const auto q=[&](size_t p) { return v.at((p*v.size()+99)/100-1); };
        std::printf("%s,%s,%u,%zu,%.3f,%.3f,%.3f\n",map.c_str(),test,agents,v.size(),q(50),q(95),q(99));
    }
};
struct Map {
    std::string name;
    uint32_t w,h,flags;
    std::vector<uint8_t> tiles;
    Ids goals;
    Map(std::string label,uint32_t width,uint32_t height,uint32_t mode=0)
        :name(std::move(label)),w(width),h(height),flags(mode),tiles(size_t(w)*h),goals{w-2,w*(h-1)-2} {}
    Handle create(bool click=false,uint32_t side=0) const {
        Handle handle(cfx_nav_create(w,h,flags|(click ? uint32_t(CFX_NAV_QUERY_ONLY) : 0u),side),cfx_nav_destroy);
        check(bool(handle),"handle allocation");
        return handle;
    }
    void build(cfx_nav* nav,bool click=false) const {
        check(!cfx_nav_build(nav,tiles.data(),w,click ? nullptr : goals.data(),
                             click ? 0u : uint32_t(goals.size())),"build");
    }
    void gates() {
        for (uint32_t x=15;x<w-5;x+=32)
            for (uint32_t y=0;y<h;++y) tiles[y*w+x]=uint8_t((y+x)%48>=8);
    }
};
Map load(const char* path) {
    std::ifstream in(path,std::ios::binary);
    uint32_t w=0,h=0,goal=0;
    in>>w>>h>>goal;
    check(in && in.get()=='\n' && w>0 && h>0 && w<=65535 && h<=65535 &&
          uint64_t(w)*h<=16777216 && goal<w*h,"invalid map header");
    Map m("imported",w,h);
    m.goals={goal};
    in.read(reinterpret_cast<char*>(m.tiles.data()),m.tiles.size());
    check(in && in.peek()==std::char_traits<char>::eof() && !m.tiles[goal],"invalid occupancy payload");
    return m;
}

// Include every cell, including ties, goals and the unreachable sentinel.
// Computed outside the timed intervals.
uint64_t field(cfx_nav* nav,size_t n) {
    const auto* next=cfx_nav_next_map(nav);
    const auto* cost=cfx_nav_cost_map(nav);
    const auto* dir=cfx_nav_direction_map(nav);
    check(next && cost && dir,"missing field");
    uint64_t value=0;
    for (size_t i=0;i<n;++i)
        value=value*65599u+(uint64_t(cost[i])<<32)+(uint64_t(next[i])<<4)+dir[i];
    return value;
}

void profile(Map m,int rounds,bool dynamic) {
    Times cold,target,patch,stage,slices,peripheral;
    const size_t n=m.tiles.size();
    uint64_t original=0;
    for (int i=-2;i<rounds;++i) {
        auto nav=m.create();
        const auto t=Clock::now();
        m.build(nav.get());
        const auto done=Clock::now();
        if (i>=0) cold.v.push_back(elapsed(t,done));
        if (i==-2) original=field(nav.get(),n);
        if (i==rounds-1) check(field(nav.get(),n)==original,"nondeterministic solve");
    }
    cold.report(m.name,"build");
    std::fprintf(stderr,"field %s initial=%016llx",m.name.c_str(),(unsigned long long)original);
    // Alternate two neighbouring goals on unchanged terrain. External
    // occupancy files may have no walkable neighbour, or even just one cell.
    Ids other=m.goals;
    if (dynamic) other.front()=m.w*2-2;
    else {
        const uint32_t g=other.front();
        for (uint32_t delta:{m.w,0u-m.w,1u,0u-1}) {
            const auto candidate=g+delta;
            if (candidate>=n || (std::abs(int(candidate%m.w)-int(g%m.w))+
                std::abs(int(candidate/m.w)-int(g/m.w)))!=1) continue;
            if (m.flags&CFX_NAV_TERRAIN ? !!m.tiles[candidate] : !m.tiles[candidate]) {
                other.front()=candidate;
                break;
            }
        }
    }
    if (other!=m.goals) {
        auto nav=m.create();
        m.build(nav.get());
        auto* h=nav.get();
        const int pairs=rounds+(rounds%2);
        uint64_t alternate=0;
        for (int i=-2;i<pairs;++i) {
            const auto& g=(i%2) ? m.goals : other;
            const auto t=Clock::now();
            check(!cfx_nav_retarget(h,g.data(),uint32_t(g.size())),"retarget");
            const auto done=Clock::now();
            if (i>=0) target.v.push_back(elapsed(t,done));
            if (i==-2) alternate=field(h,n);
            if (i==pairs-2) check(field(h,n)==alternate,"alternate retarget mismatch");
        }
        check(field(h,n)==original,"retarget mismatch");
        target.report(m.name,"retarget");
        std::fprintf(stderr," alternate=%016llx",(unsigned long long)alternate);
        if (!dynamic) { std::fprintf(stderr,"\n"); return; }
        for (int i=0;i<256;++i) {
            const auto t=Clock::now();
            for (uint32_t j=0;j<128;++j) {
                const cfx_nav_edit e={1,1-(j&1)};
                check(!cfx_nav_patch(h,&e,1),"peripheral edit");
            }
            peripheral.v.push_back(elapsed(t,Clock::now())/128);
        }
        check(field(h,n)==original,"peripheral repair mismatch");
        uint64_t edited=0;
        for (int i=-2;i<pairs;++i) {
            const cfx_nav_edit e={m.w-3,uint32_t(i%2==0)};
            const auto t=Clock::now();
            check(!cfx_nav_patch(h,&e,1),"patch");
            const auto done=Clock::now();
            if (i>=0) patch.v.push_back(elapsed(t,done));
            if (i==0) edited=field(h,n);
        }
        check(field(h,n)==original,"repair mismatch");
        check(!cfx_nav_reserve_updates(h,1,uint32_t(m.goals.size())),"reserve");
        slices.v.reserve((n*12/2048+1000)*(pairs+1));
        for (int i=-2;i<pairs;++i) {
            const cfx_nav_edit e={m.w-3,uint32_t(i%2==0)};
            const auto t=Clock::now();
            check(!cfx_nav_begin_update(h,&e,1,nullptr,0),"begin");
            int rc;
            do {
                const auto start=Clock::now();
                rc=cfx_nav_pump(h,2048);
                const auto finish=Clock::now();
                if (i>=0) slices.v.push_back(elapsed(start,finish));
            } while (rc==CFX_NAV_MORE);
            const auto done=Clock::now();
            check(!rc,"pump");
            if (i>=0) stage.v.push_back(elapsed(t,done));
            if (i==-2 || i==-1 || i>=pairs-2)
                check(field(h,n)==(e.value ? edited : original),"cooperative field differs");
        }
        peripheral.report(m.name,"peripheral-x128");
        patch.report(m.name,"near-goal");
        stage.report(m.name,"staged-total");
        slices.report(m.name,"slice-2048");
        std::fprintf(stderr," edited=%016llx",(unsigned long long)edited);
    }
    std::fprintf(stderr,"\n");
}

// Report the upfront reservation and all work through the first commit
// separately. Each trial uses an empty handle. A digest of every result is
// checked against the corresponding synchronous build outside the timer.
#if CFX_NAV_VERSION >= 0x00010100u
void streamed(const Map& m,int rounds) {
    Times reserve,begin,upload,slices,total;
    const uint32_t n=uint32_t(m.tiles.size()), goals=uint32_t(m.goals.size());
    auto sync=m.create();
    m.build(sync.get());
    const auto expected=field(sync.get(),n);
    sync.reset();
    upload.v.reserve((n/16384+1)*size_t(rounds));
    slices.v.reserve((n/256+32)*size_t(rounds));
    for (int r=-2;r<rounds;++r) {
        auto route=m.create();
        auto* nav=route.get();
        const auto start=Clock::now();
        check(!cfx_nav_reserve_updates(nav,0,goals),"first reservation");
        const auto ready=Clock::now();
        check(!cfx_nav_begin_build(nav,m.goals.data(),goals),"begin first build");
        const auto sending=Clock::now();
        for (uint32_t first=0;first<n;first+=16384) {
            const uint32_t count=std::min(16384u,n-first);
            const auto t=Clock::now();
            check(!cfx_nav_write_tiles(nav,first,m.tiles.data()+first,count),"push chunk");
            const auto end=Clock::now();
            if (r>=0) upload.v.push_back(elapsed(t,end));
        }
        int rc;
        do {
            const auto t=Clock::now();
            rc=cfx_nav_pump(nav,2048);
            const auto end=Clock::now();
            if (r>=0) slices.v.push_back(elapsed(t,end));
        } while (rc==CFX_NAV_MORE);
        const auto end=Clock::now();
        check(!rc && field(nav,n)==expected,"streamed field differs");
        if (r>=0) {
            reserve.v.push_back(elapsed(start,ready));
            begin.v.push_back(elapsed(ready,sending));
            total.v.push_back(elapsed(ready,end));
        }
    }
    reserve.report(m.name,"first-reserve");
    begin.report(m.name,"first-begin");
    upload.report(m.name,"first-write-16384");
    slices.report(m.name,"first-slice-2048");
    total.report(m.name,"first-total-after-reserve");
}
#endif

// These timings are for mass, not actors. Compare the complete density
// arrays after repeated point-source steps and changing injection cutoffs.
void volume(int rounds) {
    Map m("volume-256",256,144);
    m.goals={m.w*m.h-1};
    const auto n=m.w*m.h;
    Ids ids(n);
    for (uint32_t i=0;i<n;++i) ids[i]=i;
    std::vector<float> rho(n);
    for (uint32_t side:{1u,16u}) {
        auto route=m.create(false,side);
        auto* nav=route.get();
        m.build(nav);
        Times ticks,threshold;
        uint64_t digest=0;
        auto record=[&] {
            check(!cfx_nav_density(nav,ids.data(),n,rho.data()),"density read");
            for (float value:rho) {
                uint32_t bits;
                std::memcpy(&bits,&value,sizeof(bits));
                digest=digest*65599u+bits;
            }
        };
        for (int r=-2;r<rounds;++r) {
            check(!cfx_nav_clear(nav) && !cfx_nav_spawn(nav,0,1000000),"point source");
            for (int i=0;i<96;++i) {
                const auto t=Clock::now();
                check(!cfx_nav_step(nav,.0625,1),"point step");
                const auto end=Clock::now();
                if (r>=0) ticks.v.push_back(elapsed(t,end));
            }
            if (!r) record();
            check(!cfx_nav_clear(nav),"clear volume");
            for (uint32_t i=0;i<96;++i) {
                const uint32_t cutoff=(i*127)%2700;
                const auto t=Clock::now();
                check(!cfx_nav_spawn_uniform(nav,1000,cutoff),"threshold spawn");
                const auto end=Clock::now();
                if (r>=0) threshold.v.push_back(elapsed(t,end));
            }
            if (!r) record();
            cfx_nav_metrics stats{};
            check(!cfx_nav_stats(nav,&stats) && stats.remaining==96000,"injection balance");
        }
        auto name=m.name+"-side"+std::to_string(side);
        ticks.report(name,"sparse-step");
        threshold.report(name,"variable-threshold");
        std::fprintf(stderr,"density %s final=%016llx\n",name.c_str(),(unsigned long long)digest);
    }
}

// Both paths return a valid first step and a total cost for every actor.
// Neither side pays for renderer, physics or worker dispatch. The per-thread
// A* workspace is reusable and allocated before the first timed sample.
void comparison(bool walls,int rounds) {
    Map map(walls ? "shared-gates" : "shared-open",256,144);
    if (walls) map.gates();
    const uint32_t goal=map.w*72+map.w-2;
    map.goals={goal};
    std::mt19937 rng(777);
    std::unique_ptr<cfx_nav_query,decltype(&cfx_nav_query_destroy)> query(
        cfx_nav_query_create(map.w*map.h),cfx_nav_query_destroy);
    check(bool(query),"A* workspace");
    auto oracle=map.create();
    map.build(oracle.get());
    const auto* potential=cfx_nav_cost_map(oracle.get());
    for (uint32_t count:{1u,2u,4u,8u,16u,64u,256u,1024u,4096u}) {
        if (walls && count>64) break;
        Times click,cold,warm;
        Ids starts(count),path(count),pathCost(count),step(count),cost(count);
        for (int i=-2;i<rounds;++i) {
            for (auto& v:starts) {
                do {
                    const uint32_t dx=64+rng()%49, dy=25+rng()%40;
                    v=goal-dx+((rng()&1) ? map.w*dy : 0u-map.w*dy);
                } while (map.tiles[v] || potential[v]==CFX_NAV_NONE);
            }
            auto a=map.create(true),f=map.create();
            auto astar=[&]() {
                const auto t=Clock::now();
                map.build(a.get(),true);
                for (uint32_t j=0;j<count;++j) {
                    uint32_t prefix[2];
                    check(cfx_nav_find_path(a.get(),query.get(),starts[j],goal,prefix,2,&pathCost[j])>=2,"no A* step");
                    path[j]=prefix[1];
                }
                const auto end=Clock::now();
                if (i>=0) click.v.push_back(elapsed(t,end));
            };
            auto flow=[&]() {
                const auto t=Clock::now();
                map.build(f.get());
                const auto* costs=cfx_nav_cost_map(f.get());
                check(!cfx_nav_next_batch(f.get(),starts.data(),count,step.data()),"field lookup");
                for (uint32_t j=0;j<count;++j) cost[j]=costs[starts[j]];
                const auto end=Clock::now();
                if (i>=0) cold.v.push_back(elapsed(t,end));
            };
            if (i%2) { flow(); astar(); } else { astar(); flow(); }
            for (uint32_t j=0;j<count;++j) {
                const auto s=starts[j];
                check(pathCost[j]==cost[j] && cost[j]==potential[s],"unequal shortest cost");
                for (auto next:{path[j],step[j]}) {
                    check(next<map.tiles.size() && !map.tiles[next],"invalid next cell");
                    const int dx=std::abs(int(s%map.w)-int(next%map.w));
                    const int dy=std::abs(int(s/map.w)-int(next/map.w));
                    check(std::max(dx,dy)==1 && potential[next]+(dx && dy ? 14 : 10)==potential[s],"non-optimal step");
                    if (dx && dy) check(!map.tiles[s/map.w*map.w+next%map.w] &&
                        !map.tiles[next/map.w*map.w+s%map.w],"cut corner");
                }
            }
            const auto t=Clock::now();
            for (int k=0;k<128;++k) {
                const auto* costs=cfx_nav_cost_map(f.get());
                check(!cfx_nav_next_batch(f.get(),starts.data(),count,step.data()),"warm lookup");
                for (uint32_t j=0;j<count;++j) cost[j]=costs[starts[j]];
            }
            const auto end=Clock::now();
            if (i>=0) warm.v.push_back(elapsed(t,end)/128);
            check(pathCost==cost,"warm cost mismatch");
        }
        click.report(map.name,"terrain-plus-astar",count);
        cold.report(map.name,"build-plus-flow",count);
        warm.report(map.name,"warm-flow-x128",count);
    }
}
}

int main(int argc,char** argv) {
    int rounds=24;
    const char* path=nullptr;
    bool full=false,compare=true,upload=false;
    for (int i=1;i<argc;++i) {
        const std::string a=argv[i];
        if (a=="--full") full=true;
        else if (a=="--no-match") compare=false;
        else if (a=="--stream") upload=true;
        else if (a=="--map" && i+1<argc) path=argv[++i];
        else if (a=="--samples" && i+1<argc) {
            char* end=nullptr;
            const long value=std::strtol(argv[++i],&end,10);
            check(!*end && value>0 && value<=256,"sample count");
            rounds=int(value);
        }
        else { std::fprintf(stderr,"usage: bench_flow [--full] [--samples 1..256] [--map file] [--no-match] [--stream]\n"); return 2; }
    }
    check(rounds>0 && rounds<=256,"sample count");
    std::puts("map,operation,agents,n,p50_us,p95_us,p99_us");
    auto run=[&](const Map& m,bool edits) {
        if (!upload) profile(m,rounds,edits);
#if CFX_NAV_VERSION >= 0x00010100u
        else streamed(m,rounds);
#else
        else check(false,"--stream requires CFX Nav 1.1 or later");
#endif
    };
    Map gates("gates-256",256,144); gates.gates();
    run(gates,true);
    Map forest("scattered-384",384,256), terrain("weighted-384",384,256,CFX_NAV_TERRAIN);
    std::mt19937 rng(777);
    for (auto& v:forest.tiles) v=uint8_t(rng()%100<24);
    for (auto& v:terrain.tiles) v=uint8_t(rng()%100<12 ? 0 : 1+rng()%15);
    for (uint32_t g:forest.goals) { forest.tiles[g]=0; terrain.tiles[g]=1; }
    run(forest,false);
    run(terrain,false);
    if (full) {
        Map large("gates-2560",2560,1440); large.gates();
        run(large,true);
        Map open("open-2560",2560,1440);
        open.goals.resize(1);
        run(open,false);
    }
    if (path) run(load(path),false);
    if (upload) return 0;
    volume(rounds);
    if (compare) { comparison(false,rounds); comparison(true,rounds); }
}
