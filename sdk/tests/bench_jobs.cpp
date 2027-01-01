// An example host-side job dispatch. The SDK owns no threads. Timings
// include waking the workers and waiting for all jobs to finish.
#include "cfx_nav.h"
#include "../examples/heading_cache.hpp"
#include "../examples/batch_jobs.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <numeric>
#include <random>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
void require(bool ok) {
    if (!ok) { std::fprintf(stderr,"Invalid grid, arguments or query result\n"); std::exit(1); }
}

enum class Output { codes, next, directions };

struct Jobs {
    const cfx_nav* grid;
    std::vector<uint32_t> ids, next;
    std::vector<uint8_t> codes;
    std::vector<cfx_nav_point> vectors;

    explicit Jobs(const cfx_nav* handle,uint32_t n)
        :grid(handle),ids(n),next(n),codes(n),vectors(n) {}

    void run(Output type,size_t start,size_t end) {
        const uint32_t count=uint32_t(end-start);
        if (type==Output::codes) {
            require(!cfx_nav_direction_codes(grid,ids.data()+start,count,codes.data()+start));
        } else if (type==Output::next) {
            require(!cfx_nav_next_batch(grid,ids.data()+start,count,next.data()+start));
        } else {
            require(!cfx_nav_directions(grid,ids.data()+start,count,vectors.data()+start));
        }
    }
    void verify(uint32_t width,uint32_t size) const {
        const auto* full=cfx_nav_next_map(grid);
        for (size_t i=0;i<ids.size();++i) {
            const uint32_t a=ids[i],b=a<size ? full[a] : CFX_NAV_NONE;
            require(next[i]==b);
            if (b==CFX_NAV_NONE) {
                require(codes[i]==4 && vectors[i].x==0 && vectors[i].y==0);
                continue;
            }
            const int dx=int(b%width)-int(a%width),dy=int(b/width)-int(a/width);
            const float scale=dx && dy ? .70710678f : 1.f;
            require(codes[i]==4+dx+3*dy && std::fabs(vectors[i].x-dx*scale)<1.e-6f &&
                    std::fabs(vectors[i].y-dy*scale)<1.e-6f);
        }
    }
};

template<class F,class Prepare,class Verify>
void benchmark(const char* label,unsigned workers,F call,Prepare prepare,Verify verify) {
    std::vector<double> samples;
    for (int k=0;k<144;++k) {
        prepare(k);
        const auto start=Clock::now();
        call();
        const auto end=Clock::now();
        verify();
        if (k>=16) samples.push_back(std::chrono::duration<double,std::micro>(end-start).count());
    }
    std::sort(samples.begin(),samples.end());
    auto q=[&](size_t percent){return samples[(samples.size()*percent+99)/100-1];};
    std::printf("  %s  workers=%u n=%zu  P50/P95/P99 %.1f/%.1f/%.1f us\n",
                label,workers,samples.size(),q(50),q(95),q(99));
    std::fflush(stdout);
}

template<class F>
void benchmark(const char* label,unsigned workers,F call) {
    benchmark(label,workers,call,[](int){},[]{});
}

// Simulate a host with stable actor slots. Group membership is randomized.
// Each list arrives in actor order as it would in a linear movement pass.
// Only the heading refresh is timed. Outside the timer, move the selected
// actors and compare every slot with a full SDK lookup on every iteration.
void changedSlots(const Jobs& jobs,uint32_t groups,const char* label,bool packed) {
    auto cells=jobs.ids;
    const auto n=uint32_t(cells.size());
    require(n%groups==0);
    const auto batch=n/groups;
    std::vector<uint32_t> order(n);
    std::iota(order.begin(),order.end(),0u);
    std::mt19937 gen(777);
    std::shuffle(order.begin(),order.end(),gen);
    for (uint32_t offset=0;offset<n;offset+=batch)
        std::sort(order.begin()+offset,order.begin()+offset+batch);
    cfx_example::HeadingCache cache(jobs.grid,n);
    cfx_example::CodeCache codes(jobs.grid,n);
    if (packed) require(codes.update(cells.data(),nullptr,0)==CFX_NAV_OK);
    else require(cache.update(cells.data(),nullptr,0)==CFX_NAV_OK);
    const auto* next=cfx_nav_next_map(jobs.grid);
    std::vector<cfx_nav_point> full(n);
    std::vector<uint8_t> reference(n);
    std::vector<cfx_nav_move> moves(batch);
    const uint32_t* changed=nullptr;
    benchmark(label,1,[&] {
        if (packed) require(codes.update(cells.data(),moves.data(),batch)==CFX_NAV_OK);
        else require(cache.update(cells.data(),changed,batch)==CFX_NAV_OK);
    },[&](int k) {
        changed=order.data()+(k%groups)*batch;
        for (uint32_t j=0;j<batch;++j) {
            const auto slot=changed[j],cell=cells[slot];
            cells[slot]=next[cell]==cell ? jobs.ids[slot] : next[cell];
            if (packed) moves[j]={slot,cells[slot]};
        }
    },[&] {
        if (packed) {
            require(cfx_nav_direction_codes(jobs.grid,cells.data(),n,reference.data())==CFX_NAV_OK);
            require(reference==codes.codes());
        } else {
            require(cfx_nav_directions(jobs.grid,cells.data(),n,full.data())==CFX_NAV_OK);
            require(!std::memcmp(full.data(),cache.headings().data(),n*sizeof(cfx_nav_point)));
        }
    });
}
} // namespace

int main(int argc,char** argv) {
    const bool layouts=argc>=2 && !std::strcmp(argv[1],"--layouts");
    if (layouts) { --argc; ++argv; }
    uint32_t w=2560,h=1440,goal=w-2;
    std::vector<uint8_t> walls;
    if (argc==1) {
        walls.resize(w*h);
        for (uint32_t x=15;x<w-5;x+=32)
            for (uint32_t y=0;y<h;++y) walls[y*w+x]=uint8_t((y+x)%48>=8);
    } else {
        require(argc==2);
        std::ifstream input(argv[1],std::ios::binary);
        require(bool(input>>w>>h>>goal) && input.get()=='\n');
        require(w && h && w<=65535 && h<=65535 && uint64_t(w)*h<=16777216 && goal<w*h);
        walls.resize(w*h);
        require(bool(input.read(reinterpret_cast<char*>(walls.data()),walls.size())));
    }
    std::unique_ptr<cfx_nav,decltype(&cfx_nav_destroy)> nav(cfx_nav_create(w,h,0,0),cfx_nav_destroy);
    require(nav && cfx_nav_build(nav.get(),walls.data(),0,&goal,1)==0);
    auto* next=cfx_nav_next_map(nav.get());
    std::vector<uint32_t> reachable;
    for (uint32_t i=0;i<w*h;++i) if (next[i]!=CFX_NAV_NONE && i!=goal) reachable.push_back(i);
    require(!reachable.empty());
    std::printf("Grid %ux%u, goal %u, %zu reachable non-goal cells, 1,000,000 random IDs\n",
                w,h,goal,reachable.size());
    Jobs jobs(nav.get(),1000000);
    std::mt19937 random(777);
    for (auto& v:jobs.ids) v=reachable[random()%reachable.size()];
    const Output types[]={Output::codes,Output::next,Output::directions};
    const char* names[]={"code bytes","next cells","directions"};
    auto measure=[&] {
        for (int i=0;i<3;++i)
            benchmark(names[i],1,[&]{ jobs.run(types[i],0,jobs.ids.size()); });
        jobs.verify(w,w*h);
        std::fill(jobs.codes.begin(),jobs.codes.end(),255);
        std::fill(jobs.next.begin(),jobs.next.end(),CFX_NAV_NONE);
        std::fill(jobs.vectors.begin(),jobs.vectors.end(),cfx_nav_point{2.f,2.f});
        constexpr unsigned count=6;
        cfx_example::BatchJobs host(count);
        const auto n=uint32_t(jobs.ids.size());
        benchmark(names[0],count,[&]{ require(!host.codes(nav.get(),jobs.ids.data(),n,jobs.codes.data())); });
        benchmark(names[1],count,[&]{ require(!host.next(nav.get(),jobs.ids.data(),n,jobs.next.data())); });
        benchmark(names[2],count,[&]{ require(!host.directions(nav.get(),jobs.ids.data(),n,jobs.vectors.data())); });
        jobs.verify(w,w*h);
    };
    if (layouts) std::puts("layout reachable");
    measure();
    std::puts("PASS one million independent outputs match the exact route map");
    if (layouts) {
        std::mt19937 selector(331);
        for (auto& v:jobs.ids) if (selector()%4==0) v=CFX_NAV_NONE;
        std::puts("layout inactive-25pct");
        measure();
        random.seed(777);
        for (auto& v:jobs.ids) v=random()%(w*h);
        std::puts("layout full-map");
        measure();
        for (uint32_t i=0;i<jobs.ids.size();++i) jobs.ids[i]=i%(w*h);
        std::puts("layout row-major");
        measure();
        std::puts("PASS layouts including inactive, blocked and unreachable cells");
        return 0;
    }
    changedSlots(jobs,100,"cached 1 percent",false);
    changedSlots(jobs,20,"cached 5 percent",false);
    changedSlots(jobs,100,"codes 1 percent",true);
    changedSlots(jobs,20,"codes 5 percent",true);
    std::puts("PASS every cached heading matches full directions after each sparse move");
}
