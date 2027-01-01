#include "cfx_nav.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL %s:%d %s\n",__FILE__,__LINE__,#x); std::abort(); } } while (0)

static void conservation(cfx_nav* nav,const std::vector<uint8_t>& blocked,uint32_t w) {
    cfx_nav_metrics m;
    CHECK(!cfx_nav_stats(nav,&m));
    std::vector<uint32_t> ids(blocked.size());
    std::vector<float> rho(blocked.size());
    for (uint32_t i=0;i<ids.size();++i) ids[i]=i;
    CHECK(!cfx_nav_density(nav,ids.data(),uint32_t(ids.size()),rho.data()));
    double actual=0;
    for (size_t i=0;i<ids.size();++i) {
        CHECK(std::isfinite(rho[i]) && rho[i]>=0);
        CHECK(!blocked[i] || rho[i]==0);
        actual+=rho[i];
    }
    CHECK(std::abs(m.spawned-m.arrived-actual)<1.e-6*std::max(1.,m.spawned));
    cfx_nav_point samples[2050];
    samples[2049]={-2,-3};
    CHECK(cfx_nav_sample(nav,nullptr,0)==0);
    int n=cfx_nav_sample(nav,samples,2049);
    CHECK(n==std::min(2049,int(std::round(m.remaining))));
    CHECK(samples[2049].x==-2 && samples[2049].y==-3);
    for (int i=0;i<n;++i) {
        float x=samples[i].x,y=samples[i].y;
        CHECK(x>=0 && x<w && y>=0 && y<blocked.size()/w);
        CHECK(!blocked[uint32_t(y)*w+uint32_t(x)]);
    }
}

// Compare the indexed injection to explicit one-cell deposits. Use the same
// map after editing and after changing objectives to catch stale thresholds.
static void injection(uint32_t side) {
    constexpr uint32_t w=47,h=22,n=w*h;
    uint32_t goal[]={w-1, n-1};
    std::vector<uint8_t> terrain(n);
    std::vector<uint32_t> ids(n);
    std::vector<float> a(n), b(n);
    for (uint32_t i=0;i<n;++i) {
        terrain[i]=i%w==19 ? 0 : uint8_t(1+(i%w)/9+(i/w)/6);
        ids[i]=i;
    }
    auto* fast=cfx_nav_create(w,h,CFX_NAV_TERRAIN,side);
    auto* slow=cfx_nav_create(w,h,CFX_NAV_TERRAIN,side);
    for (auto* g : {fast,slow}) {
        CHECK(g && !cfx_nav_build(g,terrain.data(),0,goal,2));
        CHECK(!cfx_nav_step(g,1.,100));
        cfx_nav_metrics m;
        CHECK(!cfx_nav_stats(g,&m) && m.ticks==100 && !m.remaining);
    }
    for (int phase=0;phase<3;++phase) {
        cfx_nav_edit e={w*11+19,1};
        uint32_t other=0;
        for (auto* g : {fast,slow}) {
            if (phase==1) CHECK(!cfx_nav_patch(g,&e,1));
            if (phase==2) CHECK(!cfx_nav_retarget(g,&other,1));
        }
        const uint32_t* cost=cfx_nav_cost_map(fast);
        for (uint32_t cutoff : {317u,0u,1u,10u,490u,490u,900u,CFX_NAV_NONE,CFX_NAV_NONE,317u}) {
            CHECK(!cfx_nav_clear(fast) && !cfx_nav_clear(slow));
            uint32_t eligible=0;
            for (uint32_t v:ids) if (cost[v]!=CFX_NAV_NONE && cost[v] && cost[v]>=cutoff) {
                CHECK(!cfx_nav_spawn(slow,v,2.5));
                ++eligible;
            }
            const int rc=cfx_nav_spawn_uniform(fast,eligible ? 2.5*eligible : 1.,cutoff);
            CHECK(rc==(eligible ? CFX_NAV_OK : CFX_NAV_NO_ROUTE));
            CHECK(!cfx_nav_density(fast,ids.data(),n,a.data()));
            CHECK(!cfx_nav_density(slow,ids.data(),n,b.data()));
            CHECK(a==b);
        }
    }
    cfx_nav_destroy(fast);
    cfx_nav_destroy(slow);
}

// Use a unique farthest point to build two identical states via different
// paths. Point injection starts sparse. Uniform injection forces a dense sweep.
static void sparseSources() {
    constexpr uint32_t w=63,h=37,n=w*h,goal=n-1;
    std::vector<uint8_t> cells(n);
    std::vector<uint32_t> ids(n);
    std::vector<float> left(n),right(n);
    for (uint32_t i=0;i<n;++i) ids[i]=i;
    cfx_nav_point a[4096],b[4096];
    auto* sparse=cfx_nav_create(w,h,CFX_NAV_FOUR_WAY,1);
    auto* dense=cfx_nav_create(w,h,CFX_NAV_FOUR_WAY,1);
    for (auto* g:{sparse,dense})
        CHECK(g && !cfx_nav_build(g,cells.data(),0,&goal,1));
    auto same=[&] {
        CHECK(!cfx_nav_density(sparse,ids.data(),n,left.data()));
        CHECK(!cfx_nav_density(dense,ids.data(),n,right.data()));
        CHECK(left==right);
        const int count=cfx_nav_sample(sparse,a,4096);
        CHECK(count>=0 && count==cfx_nav_sample(dense,b,4096));
        CHECK(!std::memcmp(a,b,size_t(count)*sizeof(a[0])));
        cfx_nav_metrics x,y;
        CHECK(!cfx_nav_stats(sparse,&x) && !cfx_nav_stats(dense,&y));
        CHECK(x.ticks==y.ticks && x.spawned==y.spawned &&
              x.remaining==y.remaining && x.arrived==y.arrived);
    };
    for (double speed:{1.,.25}) {
        for (auto* g:{sparse,dense}) {
            CHECK(!cfx_nav_clear(g));
            CHECK(!cfx_nav_congestion(g,speed==1. ? 0. : .084,.2));
        }
        CHECK(!cfx_nav_spawn(sparse,0,4096));
        CHECK(!cfx_nav_spawn_uniform(dense,4096,(w+h-2)*10));
        same();
        for (int t=0;t<113;++t) {
            for (auto* g:{sparse,dense}) {
                if (t==4) {
                    CHECK(!cfx_nav_spawn(g,goal,2.));
                    CHECK(!cfx_nav_spawn(g,n-2,1.));
                    CHECK(!cfx_nav_spawn(g,n-2,1.));
                }
                CHECK(!cfx_nav_step(g,speed,1));
            }
            same();
        }
        if (speed==1.) {
            cfx_nav_metrics state;
            CHECK(!cfx_nav_stats(sparse,&state) && !state.remaining && state.arrived==4100.);
        }
        // Reach and cross the dense fallback, then clear it on the next pass.
        for (auto* g:{sparse,dense}) {
            for (uint32_t i=0;i<n;i+=3) CHECK(!cfx_nav_spawn(g,i,.25));
            CHECK(!cfx_nav_step(g,speed,31));
        }
        same();
    }
    cfx_nav_destroy(sparse);
    cfx_nav_destroy(dense);
}

// An odd cutoff and its next even value must address the same suffix bin.
// Include the first and last ranks and a partially populated edge tile.
static void cutoffBands() {
    constexpr uint32_t w=71,h=41,n=w*h,goal=0;
    std::vector<uint8_t> cells(n);
    std::vector<uint32_t> ids(n);
    std::vector<float> rho(n);
    auto* nav=cfx_nav_create(w,h,0,32);
    CHECK(nav && !cfx_nav_build(nav,cells.data(),0,&goal,1));
    const auto* costs=cfx_nav_cost_map(nav);
    for (uint32_t i=0;i<n;++i) ids[i]=i;
    for (uint32_t c=0;c<=costs[n-1]+2;++c) {
        uint32_t count=0;
        for (uint32_t i=1;i<n;++i) count+=costs[i]>=c;
        CHECK(!cfx_nav_clear(nav));
        const int rc=cfx_nav_spawn_uniform(nav,count ? double(count) : 1.,c);
        CHECK(rc==(count ? CFX_NAV_OK : CFX_NAV_NO_ROUTE));
        CHECK(!cfx_nav_density(nav,ids.data(),n,rho.data()));
        CHECK(!rho[0]);
        for (uint32_t y=0;y<h;y+=32) for (uint32_t x=0;x<w;x+=32) {
            uint32_t area=0,eligible=0;
            for (uint32_t j=y;j<std::min(y+32,h);++j)
                for (uint32_t i=x;i<std::min(x+32,w);++i) if (j||i) {
                    ++area;
                    eligible+=costs[j*w+i]>=c;
                }
            CHECK(rho[(y*w+x) ? y*w+x : 1]==float(double(eligible)/area));
        }
    }
    cfx_nav_destroy(nav);
}

// Both cells are separate volumes. With no drag, half-speed leaves half
// of cell 0 in place. Cell 1's previous contents are absorbed each tick.
static void massPrecision() {
    const uint8_t line[]={0,0};
    const uint32_t ids[]={0,1}, goal=1;
    auto* nav=cfx_nav_create(2,1,CFX_NAV_FOUR_WAY,1);
    CHECK(nav && !cfx_nav_build(nav,line,0,&goal,1));
    CHECK(!cfx_nav_congestion(nav,0.,1.));
    cfx_nav_metrics m;
    float rho[2];
    auto checkBalance=[&](double expected) {
        CHECK(!cfx_nav_stats(nav,&m));
        CHECK(m.arrived>=0. && m.arrived<=m.spawned);
        CHECK(std::abs(m.remaining-expected)<expected*1.e-10);
        CHECK(!cfx_nav_density(nav,ids,2,rho));
        CHECK(std::abs(double(rho[0])+rho[1]-expected)<expected*1.e-6);
    };
    for (bool late:{false,true}) {
        CHECK(!cfx_nav_clear(nav));
        CHECK(!cfx_nav_spawn(nav,goal,5.e11));
        if (!late) CHECK(!cfx_nav_spawn(nav,0,1.e-5));
        CHECK(!cfx_nav_step(nav,.5,1));
        if (late) CHECK(!cfx_nav_spawn(nav,0,1.e-5));
        checkBalance(1.e-5);
        CHECK(!cfx_nav_retarget(nav,&goal,1));
        checkBalance(1.e-5);
    }
    // Individually these deposits round away at 5e11. Together they change
    // the public lifetime total, without making the arrival counter decrease.
    CHECK(!cfx_nav_clear(nav));
    CHECK(!cfx_nav_spawn(nav,goal,5.e11));
    CHECK(!cfx_nav_step(nav,1.,1));
    for (int i=0;i<64;++i) CHECK(!cfx_nav_spawn(nav,0,1.e-5));
    checkBalance(64.e-5);
    CHECK(m.spawned==5.e11+64.e-5 && m.arrived==5.e11);
    CHECK(!cfx_nav_step(nav,.5,2));
    checkBalance(32.e-5);
    CHECK(m.arrived>=5.e11);

    CHECK(!cfx_nav_clear(nav));
    CHECK(!cfx_nav_spawn(nav,0,1.e12));
    CHECK(!cfx_nav_step(nav,.125,270));
    const double tail=1.e12*std::pow(.875,269);
    checkBalance(tail);
    CHECK(!cfx_nav_retarget(nav,&goal,1));
    checkBalance(tail);

    // A tiny fresh deposit is still governed by speed, just like a large one.
    CHECK(!cfx_nav_clear(nav));
    CHECK(!cfx_nav_spawn_uniform(nav,1.e-13,0));
    CHECK(!cfx_nav_step(nav,1.e-4,1));
    checkBalance(1.e-13);
    CHECK(std::abs(double(rho[1])-1.e-17)<1.e-23);
    CHECK(!cfx_nav_step(nav,1.,2));
    CHECK(!cfx_nav_stats(nav,&m) && !m.remaining && m.arrived==m.spawned);
    cfx_nav_destroy(nav);
}

int main() {
    massPrecision();
    sparseSources();
    cutoffBands();
    for (uint32_t side:{1u,3u,8u,32u,64u}) injection(side);
    uint32_t goal=6;
    std::vector<uint8_t> line(7);
    cfx_nav* nav=cfx_nav_create(7,1,CFX_NAV_FOUR_WAY,1);
    CHECK(nav && cfx_nav_step(nav,0.1,1)==CFX_NAV_NOT_READY);
    CHECK(!cfx_nav_build(nav,line.data(),0,&goal,1));
    CHECK(cfx_nav_spawn(nav,0,0)==CFX_NAV_INVALID);
    CHECK(cfx_nav_spawn(nav,0,std::numeric_limits<double>::infinity())==CFX_NAV_INVALID);
    CHECK(cfx_nav_spawn(nav,0,1.e13)==CFX_NAV_INVALID);
    CHECK(cfx_nav_spawn_uniform(nav,2,1000)==CFX_NAV_NO_ROUTE);
    CHECK(cfx_nav_step(nav,std::numeric_limits<double>::quiet_NaN(),1)==CFX_NAV_INVALID);
    CHECK(cfx_nav_step(nav,2.,1)==CFX_NAV_INVALID);
    CHECK(!cfx_nav_spawn(nav,0,12345));
    CHECK(!cfx_nav_step(nav,.5,1));
    uint32_t ids[]={0,1,2};
    float d[3];
    CHECK(!cfx_nav_density(nav,ids,3,d) && d[0]>0 && d[1]>0 && !d[2]);
    cfx_nav_edit seal={2,1};
    CHECK(!cfx_nav_patch(nav,&seal,1)); line[2]=1;
    CHECK(!cfx_nav_step(nav,.25,50));
    CHECK(cfx_nav_spawn(nav,0,1)==CFX_NAV_NO_ROUTE);
    cfx_nav_metrics m;
    CHECK(!cfx_nav_stats(nav,&m) && m.ticks==51 && m.spawned==12345 && m.arrived==0);
    cfx_nav_edit trap[]={{0,1},{1,1}};
    CHECK(cfx_nav_patch(nav,trap,2)==CFX_NAV_TRAPPED);
    cfx_nav_metrics after;
    CHECK(!cfx_nav_stats(nav,&after) && m.version==after.version && after.remaining==m.remaining);
    conservation(nav,line,7);
    seal.value=0;
    CHECK(!cfx_nav_patch(nav,&seal,1)); line[2]=0;
    CHECK(!cfx_nav_patch(nav,trap,2)); line[0]=line[1]=1;
    conservation(nav,line,7);
    CHECK(!cfx_nav_step(nav,.5,1000));
    CHECK(!cfx_nav_stats(nav,&m) && m.arrived>12344.999 && m.remaining<1.e-6);
    CHECK(!cfx_nav_clear(nav));
    CHECK(!cfx_nav_stats(nav,&m) && !m.remaining && !m.spawned && !m.arrived && !m.ticks);
    cfx_nav_destroy(nav);

    // Border-to-border wall and a one-cell gate. A whole map fits in one
    // tile at side=64. Closed components must never share mass.
    constexpr int w=43,h=27;
    goal=w*(h/2)+w-2;
    for (uint32_t side:{1u,4u,16u,64u}) {
        std::vector<uint8_t> map(w*h);
        for (int y=0;y<h;++y) map[y*w+w/2]=1;
        cfx_nav* a=cfx_nav_create(w,h,0,side);
        CHECK(!cfx_nav_build(a,map.data(),0,&goal,1));
        CHECK(cfx_nav_spawn(a,1,1)==CFX_NAV_NO_ROUTE);
        CHECK(!cfx_nav_spawn_uniform(a,1.e6,30));
        CHECK(!cfx_nav_step(a,.0625,30));
        CHECK(!cfx_nav_density(a,ids,3,d) && !d[0] && !d[1] && !d[2]);
        conservation(a,map,w);
        cfx_nav_edit gate={w*(h/2)+w/2,0};
        CHECK(!cfx_nav_patch(a,&gate,1)); map[gate.cell]=0;
        CHECK(!cfx_nav_spawn(a,1,1000));
        CHECK(!cfx_nav_step(a,.25,60));
        conservation(a,map,w);
        uint32_t moved=3;
        CHECK(!cfx_nav_retarget(a,&moved,1));
        CHECK(!cfx_nav_stats(a,&m) && m.ticks==90 && m.spawned==1001000);
        conservation(a,map,w);
        gate.value=1;
        CHECK(!cfx_nav_patch(a,&gate,1)); map[gate.cell]=1;
        CHECK(!cfx_nav_step(a,.5,100));
        conservation(a,map,w);
        cfx_nav_destroy(a);
    }

    // Test a weighted, legal diagonal as the only descending edge.
    uint8_t weights[]={1,15,15,1};
    goal=3;
    nav=cfx_nav_create(2,2,CFX_NAV_TERRAIN,1);
    CHECK(!cfx_nav_build(nav,weights,0,&goal,1));
    CHECK(cfx_nav_next(nav,0)==3);
    CHECK(!cfx_nav_spawn(nav,0,1) && !cfx_nav_step(nav,1.,128));
    CHECK(!cfx_nav_stats(nav,&m) && m.arrived>.999999);
    cfx_nav_destroy(nav);
    // Dense subcell positions at the largest permitted coordinate must
    // not round across the map edge even with float32 output.
    std::vector<uint8_t> wide(65535,1);
    wide[65533]=wide[65534]=0;
    goal=65533;
    nav=cfx_nav_create(65535,1,0,32);
    CHECK(nav && !cfx_nav_build(nav,wide.data(),0,&goal,1));
    CHECK(!cfx_nav_spawn(nav,65534,130000));
    std::vector<cfx_nav_point> many(130000);
    CHECK(cfx_nav_sample(nav,many.data(),130000)==130000);
    for (auto point:many) CHECK(point.x>=65534 && point.x<65535 && point.y>=0 && point.y<1);
    cfx_nav_destroy(nav);
    std::puts("PASS mass precision, sparse/dense equivalence, cutoff bands, conservation, blocked gates, trapped edits, retarget, weighted diagonal, sample bounds");
}
