#include "cfx_nav.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <functional>
#include <queue>
#include <random>
#include <utility>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"CHECK failed at %s:%d: %s (case %d, round %d)\n",__FILE__,__LINE__,#x,trial,iteration); std::abort(); } } while (0)
static int trial, iteration;
using Ids=std::vector<uint32_t>;

// Independent reference, binary heap with stale entries. Input is converted to
// positive terrain values first. No SDK implementation headers are used.
static std::pair<Ids,Ids> reference(const std::vector<uint8_t>& map,const Ids& goals,int w,int h,bool diagonal) {
    const int n=w*h;
    Ids cost(n,CFX_NAV_NONE), next(n,CFX_NAV_NONE);
    using Entry=std::pair<uint32_t,int>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> frontier;
    for (auto g:goals) {
        cost[g]=0;
        next[g]=g;
        frontier.emplace(0,int(g));
    }
    while (!frontier.empty()) {
        auto [d,v]=frontier.top(); frontier.pop();
        if (cost[v]!=d) continue;
        const int cx=v%w,cy=v/w;
        for (int y=std::max(0,cy-1);y<=std::min(h-1,cy+1);++y)
        for (int x=std::max(0,cx-1);x<=std::min(w-1,cx+1);++x) {
            int u=y*w+x;
            if (v==u || !map[u]) continue;
            bool diag=x!=cx && y!=cy;
            if (diag && (!diagonal || !map[cy*w+x] || !map[y*w+cx])) continue;
            uint32_t alt=d+(diag?14:10)*map[v];
            if (alt<cost[u]) { cost[u]=alt; next[u]=uint32_t(v); frontier.emplace(alt,u); }
            else if (cost[u]==alt) next[u]=std::min(next[u],uint32_t(v));
        }
    }
    return {std::move(cost),std::move(next)};
}

static void verify(cfx_nav* nav,cfx_nav* click,cfx_nav_query* query,const std::vector<uint8_t>& map,
                   const Ids& goals,int w,int h,bool diagonal) {
    const int n=w*h;
    auto [cost,next]=reference(map,goals,w,h,diagonal);
    CHECK(std::equal(cost.begin(),cost.end(),cfx_nav_cost_map(nav)));
    CHECK(std::equal(next.begin(),next.end(),cfx_nav_next_map(nav)));
    Ids input;
    for (int i=0;i<n;++i) input.push_back(uint32_t(i));
    input.push_back(uint32_t(n)); input.push_back(CFX_NAV_NONE);
    std::vector<cfx_nav_point> dirs(n+2);
    std::vector<uint8_t> codes(n+2,255), sparse(n+2,255);
    std::vector<cfx_nav_move> moves;
    for (int i=n+1;i>=0;--i) moves.push_back({uint32_t(i),input[i]});
    CHECK(!cfx_nav_direction_codes(nav,input.data(),n+2,codes.data()));
    CHECK(!cfx_nav_update_codes(nav,moves.data(),n+2,sparse.data(),n+2));
    CHECK(sparse==codes);
    const cfx_nav_move pair[]={{0,0},{0,CFX_NAV_NONE},{2,1}};
    uint8_t small[]={255,255};
    CHECK(cfx_nav_update_codes(nav,pair,3,small,2)==CFX_NAV_INVALID);
    CHECK(small[0]==255 && small[1]==255);
    CHECK(!cfx_nav_update_codes(nav,pair,2,small,2) && small[0]==4 && small[1]==255);
    CHECK(!cfx_nav_update_codes(nav,nullptr,0,nullptr,0));
    CHECK(!cfx_nav_direction_codes(nav,nullptr,0,nullptr));
    CHECK(cfx_nav_update_codes(nav,nullptr,1,small,2)==CFX_NAV_INVALID);
    CHECK(cfx_nav_direction_codes(nav,input.data(),1,nullptr)==CFX_NAV_INVALID);
    CHECK(cfx_nav_directions(nav,input.data(),n+2,dirs.data())==0);
    CHECK(cfx_nav_next_batch(nav,input.data(),n+2,input.data())==0);
    for (int i=0;i<n+2;++i) {
        const auto expected=i<n?next[i]:CFX_NAV_NONE;
        CHECK(cfx_nav_next(nav,i)==expected && input[i]==expected);
        const int to=expected==CFX_NAV_NONE?i:int(expected);
        float dx=float(to%w-i%w), dy=float(to/w-i/w);
        if (i<n) CHECK(cfx_nav_direction_map(nav)[i]==4+dx+3*dy);
        CHECK(codes[i]==4+dx+3*dy);
        float k=std::max(1.f,std::sqrt(dx*dx+dy*dy));
        CHECK(std::abs(dirs[i].x-dx/k)<1.e-6f && std::abs(dirs[i].y-dy/k)<1.e-6f);
    }
    uint32_t start=uint32_t((iteration+trial)%n);
    Ids path;
    if (next[start]!=CFX_NAV_NONE) {
        path.push_back(start);
        while (next[path.back()]!=path.back()) path.push_back(next[path.back()]);
    }
    CHECK(cfx_nav_path(nav,start,nullptr,0)==int(path.size()));
    uint32_t prefix[]={CFX_NAV_NONE,CFX_NAV_NONE,CFX_NAV_NONE};
    CHECK(cfx_nav_path(nav,start,prefix,2)==int(path.size()));
    for (size_t i=0;i<std::min<size_t>(2,path.size());++i) CHECK(path[i]==prefix[i]);
    CHECK(prefix[2]==CFX_NAV_NONE);

    // This target is independent of the shared goals and may live in a
    // disconnected room. Check each move in addition to the distance.
    uint32_t end=uint32_t((trial*313+iteration*41+7)%n);
    const auto expected=map[end] ? reference(map,{end},w,h,diagonal).first[start] : CFX_NAV_NONE;
    Ids route(n+1,CFX_NAV_NONE);
    uint32_t score=0;
    const auto* original=cfx_nav_cost_map(nav);
    int length=cfx_nav_find_path(nav,query,start,end,route.data(),n,&score);
    CHECK(score==expected && length>=0 && length<=n);
    Ids solo(n+1,CFX_NAV_NONE);
    CHECK(cfx_nav_find_path(click,query,start,end,solo.data(),n,&score)==length);
    CHECK(score==expected && solo==route);
    // Repeat one bounded slice at a time, reusing a workspace with stale
    // buckets from a different grid. Neither budget nor output size may
    // change which optimal path was selected.
    CHECK(!cfx_nav_query_begin(nav,query,start,end));
    int rc=0, calls=0;
    do {
        rc=cfx_nav_query_pump(nav,query,1+uint32_t((iteration+trial)%9));
        CHECK(++calls<=3*n+2);
        if (rc==CFX_NAV_MORE) {
            score=0;
            CHECK(cfx_nav_query_result(nav,query,nullptr,0,&score)==CFX_NAV_BUSY);
            CHECK(score==CFX_NAV_NONE);
        }
    } while (rc==CFX_NAV_MORE);
    CHECK(rc==CFX_NAV_OK && !cfx_nav_query_pump(nav,query,1));
    std::fill(solo.begin(),solo.end(),CFX_NAV_NONE);
    CHECK(cfx_nav_query_result(nav,query,nullptr,0,&score)==length && score==expected);
    CHECK(cfx_nav_query_result(nav,query,solo.data(),n,&score)==length);
    CHECK(solo==route && score==expected);
    CHECK(cfx_nav_query_result(click,query,nullptr,0,nullptr)==CFX_NAV_STALE);
    CHECK((length==0)==(expected==CFX_NAV_NONE));
    CHECK(cfx_nav_find_path(nav,query,start,end,nullptr,0,nullptr)==length);
    std::fill_n(prefix,3,CFX_NAV_NONE);
    CHECK(cfx_nav_find_path(nav,query,start,end,prefix,2,nullptr)==length);
    CHECK(prefix[0]==route[0] && prefix[1]==route[1] && prefix[2]==CFX_NAV_NONE);
    CHECK(route[length]==CFX_NAV_NONE);
    if (length) {
        CHECK(route[0]==start && route[length-1]==end);
        uint32_t actual=0;
        for (int i=1;i<length;++i) {
            const int from=int(route[i-1]), v=int(route[i]);
            CHECK(v>=0 && v<n && map[v]);
            const int dx=v%w-from%w,dy=v/w-from/w;
            CHECK((dx || dy) && std::abs(dx)<=1 && std::abs(dy)<=1);
            CHECK(!dx || !dy || (diagonal && map[from+dx] && map[from+dy*w]));
            actual+=uint32_t((dx && dy ? 14 : 10)*map[v]);
        }
        CHECK(actual==expected);
    }
    CHECK(cfx_nav_cost_map(nav)==original && std::equal(cost.begin(),cost.end(),original));
}

// Reuse a workspace across long weighted detours, short open routes, and
// repeated dead ends. This stresses hash chains left by previous searches.
static void long_routes() {
    constexpr int w=239,h=127,n=w*h;
    auto* q=cfx_nav_query_create(n);
    CHECK(q);
    for (uint32_t mode=0;mode<4;++mode) {
        const bool weighted=(mode&CFX_NAV_TERRAIN)!=0;
        const bool diagonal=!(mode&CFX_NAV_FOUR_WAY);
        std::vector<uint8_t> map(n,1), tiles(n);
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            const int v=y*w+x;
            const bool wall=x%19==18 && (x/19%2 ? y<h-2 : y>=2);
            map[v]=wall ? 0 : weighted ? uint8_t(1+(x*7+y*5)%15) : 1;
            tiles[v]=weighted ? map[v] : uint8_t(!map[v]);
        }
        auto* nav=cfx_nav_create(w,h,mode|CFX_NAV_QUERY_ONLY,0);
        CHECK(nav && !cfx_nav_build(nav,tiles.data(),w,nullptr,0));
        for (auto goal:{0u,uint32_t(n-1),uint32_t(n/2),uint32_t(18+5*w)}) {
            auto expected=map[goal] ? reference(map,{goal},w,h,diagonal).first : Ids(n,CFX_NAV_NONE);
            for (auto begin:{0u,uint32_t(n-1),uint32_t(w*63),goal}) {
                uint32_t score=0, out[]={CFX_NAV_NONE,CFX_NAV_NONE,CFX_NAV_NONE};
                CHECK(!cfx_nav_query_begin(nav,q,begin,goal));
                int state=0;
                unsigned calls=0;
                do {
                    state=cfx_nav_query_pump(nav,q,83);
                    CHECK(++calls<2000);
                } while (state==CFX_NAV_MORE);
                CHECK(state==CFX_NAV_OK);
                const int length=cfx_nav_query_result(nav,q,out,2,&score);
                CHECK(length>=0 && score==expected[begin] && out[2]==CFX_NAV_NONE);
                CHECK((length==0)==(score==CFX_NAV_NONE));
                if (length) CHECK(out[0]==begin);
                if (length>1) CHECK(out[1]<uint32_t(n) && expected[out[1]]<score);
                CHECK(cfx_nav_find_path(nav,q,begin,goal,nullptr,0,&score)==length);
                CHECK(score==expected[begin]);
            }
        }
        cfx_nav_destroy(nav);
    }
    cfx_nav_query_destroy(q);
    std::puts("PASS 64 independent long, weighted, short and blocked queries on 239x127 maps");
}

int main() {
    long_routes();
    CHECK(!cfx_nav_create(0,3,0,0) && !cfx_nav_create(65535,65535,0,0));
    CHECK(!cfx_nav_create(10,10,8,0) && !cfx_nav_create(10,3,0,65));
    CHECK(!cfx_nav_create(10,10,CFX_NAV_QUERY_ONLY,1));
    CHECK(cfx_nav_version()==CFX_NAV_VERSION);
    CHECK(cfx_nav_next(nullptr,0)==CFX_NAV_NONE && !cfx_nav_next_map(nullptr));
    CHECK(cfx_nav_build(nullptr,nullptr,0,nullptr,0)==CFX_NAV_INVALID);
    cfx_nav_destroy(nullptr);
    CHECK(!cfx_nav_query_create(0) && !cfx_nav_query_create(UINT32_MAX));
    cfx_nav_query_destroy(nullptr);
    auto* query=cfx_nav_query_create(1024);
    CHECK(query);
    {
        const uint32_t goal=8;
        uint8_t tiles[]={1,1,1,255,1,1,1,255,1,1,1};
        auto* click=cfx_nav_create(3,3,CFX_NAV_QUERY_ONLY|CFX_NAV_TERRAIN,0);
        uint32_t score=0;
        cfx_nav_metrics m{};
        CHECK(click && cfx_nav_find_path(click,query,0,8,nullptr,0,&score)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_query_pump(click,query,1)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_query_result(click,query,nullptr,0,&score)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_patch(click,nullptr,0)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_build(click,tiles,4,&goal,1)==CFX_NAV_INVALID);
        CHECK(!cfx_nav_build(click,tiles,4,nullptr,0));
        CHECK(!cfx_nav_stats(click,&m) && m.version==1 && !m.regions);
        CHECK(!cfx_nav_cost_map(click) && !cfx_nav_next_map(click) && !cfx_nav_direction_map(click));
        CHECK(cfx_nav_next(click,0)==CFX_NAV_NONE && cfx_nav_path(click,0,nullptr,0)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_reserve_updates(click,1,1)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_begin_update(click,nullptr,0,&goal,1)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_retarget(click,&goal,1)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_next_batch(click,nullptr,0,nullptr)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_direction_codes(click,nullptr,0,nullptr)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_spawn(click,0,1)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_find_path(click,query,0,8,nullptr,0,&score)==3 && score==28);
        CHECK(!cfx_nav_query_begin(click,query,0,8));
        CHECK(cfx_nav_query_pump(click,query,0)==CFX_NAV_INVALID);
        CHECK(cfx_nav_query_pump(click,query,1)==CFX_NAV_MORE);
        CHECK(cfx_nav_query_result(click,query,nullptr,1,&score)==CFX_NAV_INVALID);
        tiles[10]=16;
        CHECK(cfx_nav_build(click,tiles,4,nullptr,0)==CFX_NAV_INVALID);
        cfx_nav_edit fail[]={{0,0},{8,16}};
        CHECK(cfx_nav_patch(click,fail,2)==CFX_NAV_INVALID);
        CHECK(!cfx_nav_stats(click,&m) && m.version==1);
        CHECK(!cfx_nav_query_pump(click,query,1));
        uint32_t prefix[]={99,99};
        CHECK(cfx_nav_query_result(click,query,prefix,1,&score)==3 && score==28);
        CHECK(prefix[0]==0 && prefix[1]==99);
        CHECK(cfx_nav_find_path(click,query,0,8,nullptr,0,&score)==3 && score==28);
        cfx_nav_edit wall[]={{1,0},{3,0},{3,1}};
        CHECK(!cfx_nav_patch(click,wall,3));
        CHECK(cfx_nav_query_pump(click,query,1)==CFX_NAV_STALE);
        CHECK(cfx_nav_query_result(click,query,nullptr,0,&score)==CFX_NAV_STALE);
        CHECK(score==CFX_NAV_NONE);
        CHECK(cfx_nav_find_path(click,query,0,8,nullptr,0,&score)==4 && score==34);
        CHECK(!cfx_nav_patch(click,wall,2));
        CHECK(!cfx_nav_find_path(click,query,0,8,nullptr,0,&score) && score==CFX_NAV_NONE);
        CHECK(!cfx_nav_stats(click,&m) && m.version==3);
        cfx_nav_destroy(click);
    }
    {
        uint8_t map[]={0,0,1,0,0};
        uint32_t goal=4, score=0;
        auto* tiny=cfx_nav_create(5,1,0,0);
        auto* capped=cfx_nav_query_create(1);
        CHECK(tiny && capped);
        CHECK(cfx_nav_find_path(tiny,capped,0,1,nullptr,0,&score)==CFX_NAV_NOT_READY);
        CHECK(!cfx_nav_build(tiny,map,0,&goal,1));
        CHECK(cfx_nav_find_path(tiny,capped,0,1,nullptr,0,&score)==CFX_NAV_LIMIT);
        CHECK(cfx_nav_query_pump(tiny,capped,10)==CFX_NAV_LIMIT);
        CHECK(cfx_nav_query_result(tiny,capped,nullptr,0,&score)==CFX_NAV_LIMIT);
        CHECK(score==CFX_NAV_NONE);
        CHECK(cfx_nav_find_path(tiny,capped,0,0,nullptr,0,&score)==1 && score==0);
        CHECK(cfx_nav_find_path(tiny,query,0,1,nullptr,0,&score)==2 && score==10);
        CHECK(cfx_nav_find_path(tiny,query,0,1,nullptr,1,&score)==CFX_NAV_INVALID);
        CHECK(cfx_nav_find_path(tiny,query,0,5,nullptr,0,&score)==CFX_NAV_INVALID);
        CHECK(cfx_nav_find_path(tiny,query,0,4,nullptr,0,&score)==0 && score==CFX_NAV_NONE);
        cfx_nav_query_destroy(capped);
        cfx_nav_destroy(tiny);
    }
    {
        // Same shape and revision, possibly even a reused allocator address.
        // A destroyed grid cannot be mistaken for the current one.
        uint8_t tiles[16]={};
        uint32_t goal=15;
        auto* grid=cfx_nav_create(4,4,0,0);
        CHECK(grid && !cfx_nav_build(grid,tiles,0,&goal,1));
        CHECK(!cfx_nav_query_begin(grid,query,0,goal));
        CHECK(cfx_nav_query_pump(grid,query,1)==CFX_NAV_MORE);
        cfx_nav_destroy(grid);
        grid=cfx_nav_create(4,4,0,0);
        CHECK(grid && !cfx_nav_build(grid,tiles,0,&goal,1));
        CHECK(cfx_nav_query_pump(grid,query,10)==CFX_NAV_STALE);
        CHECK(!cfx_nav_query_begin(grid,query,0,goal));
        cfx_nav_edit door={5,1};
        CHECK(!cfx_nav_begin_update(grid,&door,1,nullptr,0));
        CHECK(cfx_nav_pump(grid,1)==CFX_NAV_MORE);
        CHECK(cfx_nav_query_pump(grid,query,1)==CFX_NAV_MORE);
        CHECK(!cfx_nav_pump(grid,UINT32_MAX));
        CHECK(cfx_nav_query_pump(grid,query,1)==CFX_NAV_STALE);
        CHECK(!cfx_nav_query_begin(grid,query,0,goal));
        CHECK(!cfx_nav_query_pump(grid,query,UINT32_MAX));
        CHECK(cfx_nav_query_result(grid,query,nullptr,0,nullptr)>4);
        cfx_nav_destroy(grid);
    }
    std::mt19937 rng(0x74c01u);
    int checked=0;
    for (trial=0;trial<192;++trial) {
        uint32_t flags=trial%4;
        bool weighted=!!(flags&CFX_NAV_TERRAIN), diagonal=!(flags&CFX_NAV_FOUR_WAY);
        int w=trial<12 ? trial/4+1 : 1+int(rng()%31);
        int h=trial<16 ? 1+int(rng()%16) : 1+int(rng()%29);
        int n=w*h, stride=w+3;
        std::vector<uint8_t> map(n), encoded(stride*h,255);
        auto value=[&]() -> uint8_t { return rng()%10<3 ? 0 : weighted ? 1+rng()%15 : 1; };
        auto encode=[&](uint8_t v) -> uint8_t { return weighted ? v : v ? 0 : 255; };
        for (auto& v:map) v=value();
        Ids goals={uint32_t(rng()%n)};
        if (n>2) goals.push_back(uint32_t(rng()%n));
        for (auto g:goals) map[g]=1;
        for (int i=0;i<n;++i) encoded[(i/w)*stride+i%w]=encode(map[i]);
        auto* nav=cfx_nav_create(w,h,flags,trial%8>=4 ? (1+trial%14) : 0);
        auto* click=cfx_nav_create(w,h,flags|CFX_NAV_QUERY_ONLY,0);
        CHECK(click && !cfx_nav_build(click,encoded.data(),stride,nullptr,0));
        CHECK(nav && !cfx_nav_cost_map(nav));
        CHECK(cfx_nav_next_batch(nav,nullptr,0,nullptr)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_direction_codes(nav,nullptr,0,nullptr)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_update_codes(nav,nullptr,0,nullptr,0)==CFX_NAV_NOT_READY);
        CHECK(cfx_nav_build(nav,encoded.data(),stride,goals.data(),uint32_t(goals.size()))==0);
        const bool staged=trial%8<4;
        if (staged) {
            CHECK(!cfx_nav_reserve_updates(nav,16,uint32_t(goals.size())));
            CHECK(cfx_nav_pump(nav,12)==CFX_NAV_NOT_READY);
            cfx_nav_edit closeGoal={goals[0],encode(0)};
            CHECK(!cfx_nav_begin_update(nav,&closeGoal,1,nullptr,0));
            CHECK(cfx_nav_pump(nav,0)==CFX_NAV_INVALID);
            CHECK(cfx_nav_pump(nav,1)==CFX_NAV_MORE);
            CHECK(cfx_nav_patch(nav,nullptr,0)==CFX_NAV_BUSY);
            CHECK(cfx_nav_pump(nav,UINT32_MAX)==CFX_NAV_INVALID);
            CHECK(!cfx_nav_begin_update(nav,nullptr,0,goals.data(),uint32_t(goals.size())));
            CHECK(cfx_nav_pump(nav,1)==CFX_NAV_MORE);
            cfx_nav_cancel_update(nav);
            CHECK(cfx_nav_pump(nav,1)==CFX_NAV_NOT_READY);
        } else CHECK(cfx_nav_reserve_updates(nav,16,1)==CFX_NAV_NOT_READY);
        for (iteration=0;iteration<40;++iteration) {
            verify(nav,click,query,map,goals,w,h,diagonal);
            ++checked;
            if (iteration==39) break;
            if (iteration==12 || iteration==28) {
                uint32_t g=uint32_t(rng()%n);
                if (map[g]) {
                    goals={g};
                    CHECK(cfx_nav_retarget(nav,&g,1)==0);
                }
                continue;
            }
            if (iteration%7==0) {
                cfx_nav_edit fail[]={{uint32_t(n-1),1},{goals[0],encode(0)}};
                CHECK(cfx_nav_patch(nav,fail,2)==CFX_NAV_INVALID);
                uint32_t outside=uint32_t(n);
                CHECK(cfx_nav_retarget(nav,&outside,1)==CFX_NAV_INVALID);
                CHECK(cfx_nav_build(nav,encoded.data(),stride,&outside,1)==CFX_NAV_INVALID);
                verify(nav,click,query,map,goals,w,h,diagonal);
            }
            std::vector<cfx_nav_edit> edits;
            int m=1+int(rng()%16);
            for (int i=0;i<m;++i) {
                uint32_t v=uint32_t(rng()%n);
                auto newValue=value();
                if (!newValue && std::find(goals.begin(),goals.end(),v)!=goals.end()) continue;
                edits.push_back({v,encode(newValue)});
                map[v]=newValue;
            }
            CHECK(!cfx_nav_patch(click,edits.data(),uint32_t(edits.size())));
            if (staged && !edits.empty() && iteration%4==2) {
                const auto* old=cfx_nav_next_map(nav);
                Ids copy(old,old+n);
                const auto* goalsPtr=iteration%8==2 ? goals.data() : nullptr;
                CHECK(!cfx_nav_begin_update(nav,edits.data(),uint32_t(edits.size()),
                                           goalsPtr,goalsPtr ? uint32_t(goals.size()) : 0));
                edits.clear();
                int result=0, calls=0;
                do {
                    CHECK(cfx_nav_next_map(nav)==old);
                    CHECK(std::equal(copy.begin(),copy.end(),old));
                    result=cfx_nav_pump(nav,1+uint32_t((trial+iteration)%127));
                    CHECK(++calls<100000);
                } while (result==CFX_NAV_MORE);
                CHECK(result==CFX_NAV_OK);
            } else CHECK(cfx_nav_patch(nav,edits.data(),uint32_t(edits.size()))==0);
        }
        cfx_nav_destroy(nav);
        cfx_nav_destroy(click);
    }
    cfx_nav_query_destroy(query);
    std::printf("PASS %d route maps and repair batches (costs, parents, directions, paths, independent A*)\n",checked);
}
