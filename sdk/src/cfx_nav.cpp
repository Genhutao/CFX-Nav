#include "cfx_nav.h"
#include "route_grid.hpp"
#include "route_update.hpp"
#include "path_query.hpp"
#include "mass_grid.hpp"
#include <atomic>
#include <cmath>
#include <memory>
#include <new>
#include <utility>

#if !defined(CFX_NAV_NO_PREFETCH) && (defined(__x86_64__) || defined(_M_X64))
#if defined(_MSC_VER)
#include <xmmintrin.h>
#define CFX_NAV_PREFETCH_X64
#elif defined(__GNUC__)
#define CFX_NAV_PREFETCH_X64
#endif
#endif

using cfx_cpu::RouteGrid;
using cfx_cpu::MassGrid;

struct cfx_nav_query : cfx_cpu::PathQuery {
    using cfx_cpu::PathQuery::PathQuery;
    uint64_t owner=0, revision=0;
};

// Handle IDs avoid retaining a map pointer between slices. Allocator address
// reuse after destroy must never validate a query from a different map.
static std::atomic<uint64_t> nextHandle{1};

struct cfx_nav {
    RouteGrid grid;
    MassGrid mass;
    std::unique_ptr<cfx_cpu::RouteUpdate> update;
    const bool terrain, queryOnly;
    const uint32_t side;
    const uint64_t serial=nextHandle.fetch_add(1,std::memory_order_relaxed);
    uint64_t version=0;
    uint64_t ticks=0;
    double drag=.075, minimumSpeed=.25;

    cfx_nav(int w,int h,uint32_t flags,uint32_t s)
        : grid(w,h,!(flags&CFX_NAV_FOUR_WAY)), terrain((flags&CFX_NAV_TERRAIN)!=0),
          queryOnly((flags&CFX_NAV_QUERY_ONLY)!=0), side(s) {}
    bool loaded() const { return queryOnly ? !grid.tiles.empty() : grid.ready(); }
    bool crowd() const { return side && grid.ready(); }
    bool busy() const { return update && update->busy(); }
    void prepare() { if (!update) update=std::make_unique<cfx_cpu::RouteUpdate>(grid); }
    RouteGrid blank() const { return RouteGrid(grid.width(),grid.height(),grid.diagonal()); }
    uint8_t decode(uint32_t v) const { return uint8_t(terrain ? v : !v); }

    // Transfer each old volume in proportion to its surviving area. If an
    // occupied volume disappears completely, find surviving space through
    // previously open cells only. Never jump through an old wall.
    bool transfer(MassGrid& dest, const RouteGrid& changed) const {
        const uint32_t n=uint32_t(grid.size());
        std::vector<uint32_t> overlap(mass.regions(),0);
        for (uint32_t v=0;v<n;++v)
            if (grid.tiles[v] && changed.tiles[v]) ++overlap[mass.owner(v)];
        std::vector<double> share(mass.regions(),0);
        bool needSearch=false;
        for (uint32_t i=0;i<mass.regions();++i) {
            if (overlap[i]) share[i]=mass.amount(i)/overlap[i];
            else if (mass.amount(i)>0) needSearch=true;
        }
        for (uint32_t v=0;v<n;++v)
            if (grid.tiles[v] && changed.tiles[v]) dest.add(dest.owner(v),share[mass.owner(v)]);
        if (needSearch) {
            const uint32_t w=uint32_t(grid.width());
            std::vector<uint32_t> nearest(n,CFX_NAV_NONE), queue;
            queue.reserve(n);
            for (uint32_t v=0;v<n;++v) if (grid.tiles[v] && changed.tiles[v]) {
                nearest[v]=dest.owner(v);
                queue.push_back(v);
            }
            for (size_t i=0;i<queue.size();++i) {
                const uint32_t v=queue[i], x=v%w;
                auto visit=[&](uint32_t u) {
                    if (!grid.tiles[u] || nearest[u]!=CFX_NAV_NONE) return;
                    nearest[u]=nearest[v];
                    queue.push_back(u);
                };
                if (x) visit(v-1);
                if (x+1<w) visit(v+1);
                if (v>=w) visit(v-w);
                if (v+w<n) visit(v+w);
            }
            for (uint32_t v=0;v<n;++v) if (grid.tiles[v]) {
                const uint32_t region=mass.owner(v);
                if (overlap[region] || !mass.amount(region)) continue;
                if (nearest[v]==CFX_NAV_NONE) return false;
                dest.add(nearest[v],mass.density(v));
            }
        }
        return true;
    }

    int replace(RouteGrid&& updated,const uint32_t* goals,uint32_t count,bool keep) {
        // Keep the capacity reserved on both grids across synchronous builds.
        // The next cooperative commit swaps the front goal vector to the back.
        if (update) updated.goals.reserve(grid.goals.capacity());
        if (!updated.solve(goals,count,!side,terrain)) return CFX_NAV_INVALID;
        MassGrid volumes;
        if (side) {
            volumes.build<true>(updated.width(),updated.height(),int(side),10.f,
                [&](int v){return !updated.tiles[v];},
                [&](int v){return updated.cost[v];},
                [&](int v){return updated.tiles[v];},updated.diagonal());
            volumes.congestion(drag,minimumSpeed);
            if (keep && !transfer(volumes,updated)) return CFX_NAV_TRAPPED;
            if (keep) volumes.restoreTotals(mass.spawned(),mass.arrived());
        }
        grid=std::move(updated);
        mass=std::move(volumes);
        if (!keep) ticks=0;
        ++version;
        return CFX_NAV_OK;
    }
};

namespace {
// Sampling chooses the loop, never which IDs are trusted. Empty actor slots
// and inaccessible map cells are distinct; neither requires a second map
// read when a shared field has just one goal.
struct BatchLayout {
    bool mixed=false, adjacent=false, scattered=false, stationary=false;

    BatchLayout(uint32_t n,const uint32_t* ids,uint32_t count,const uint8_t* probe=nullptr) {
        if (count<4096) return;
        const uint32_t pitch=count/32;
        unsigned holes=0, nearPairs=0, farPairs=0, still=0;
        for (uint32_t j=0;j<32;++j) {
            const uint32_t a=ids[j*pitch], b=ids[j*pitch+1];
            holes+=a>=n;
            nearPairs+=(a^b)<32;
            farPairs+=(a^b)>=32768;
            if (probe && a<n) still+=probe[a]==4;
        }
        mixed=holes>0 && holes<32;
        adjacent=nearPairs>=24 && !mixed;
        stationary=still>=2;
        scattered=n>=1048576 && farPairs>=21 && (count>=65536 || mixed || stationary);
    }
};

// Keep the predictable branch for dense batches. In mixed batches, mask a
// missing ID down to index zero *before* reading and replace its result by 4.
// A ready field always contains at least one cell. In-place next_batch reads
// each ID before overwriting it.
template<bool Mixed,class Fn>
void gather(const uint8_t* map,uint32_t n,const uint32_t* ids,uint32_t count,bool scattered,Fn write) {
    auto emit=[&](uint32_t i) {
        const uint32_t v=ids[i];
        if constexpr (Mixed) {
            const uint32_t valid=0u-uint32_t(v<n);
            write(i,v,uint8_t((map[v&valid]&valid)|(4u&~valid)));
        } else {
            write(i,v,uint8_t(v<n ? map[v] : 4));
        }
    };
    uint32_t i=0;
#if defined(CFX_NAV_PREFETCH_X64)
    if (scattered) {
        constexpr uint32_t lookahead=96, block=8;
        for (;count-i>=lookahead+block;i+=block) {
            for (uint32_t j=0;j<block;++j) {
                uint32_t v=ids[i+lookahead+j];
                if constexpr (Mixed) v&=0u-uint32_t(v<n);
                else if (v>=n) continue;
#if defined(_MSC_VER)
                _mm_prefetch(reinterpret_cast<const char*>(map+v),_MM_HINT_T0);
#else
                __builtin_prefetch(map+v);
#endif
            }
            for (uint32_t j=0;j<block;++j) emit(i+j);
        }
    }
#else
    (void)scattered;
#endif
    for (;i<count;++i) emit(i);
}
template<class Fn>
void sampleCodes(const uint8_t* map,uint32_t n,const uint32_t* ids,uint32_t count,Fn write) {
    const BatchLayout layout(n,ids,count);
    if (layout.mixed) gather<true>(map,n,ids,count,layout.scattered,write);
    else gather<false>(map,n,ids,count,layout.scattered,write);
}
template<class F> int32_t guarded(F fn) noexcept {
    try { return fn(); }
    catch (const std::bad_alloc&) { return CFX_NAV_NOMEM; }
    catch (...) { return CFX_NAV_INTERNAL; }
}
bool valid_mass(const cfx_nav* nav,double value) {
    return value>0 && std::isfinite(value) && value<=1.e12-nav->mass.spawned();
}
}

extern "C" {

uint32_t cfx_nav_version(void) { return CFX_NAV_VERSION; }
const char* cfx_nav_error(int32_t result) {
    switch (result) {
        case CFX_NAV_MORE: return "update in progress";
        case CFX_NAV_OK: return "OK";
        case CFX_NAV_INVALID: return "invalid input";
        case CFX_NAV_NOT_READY: return "no map or requested feature disabled";
        case CFX_NAV_NO_ROUTE: return "no reachable spawn cell";
        case CFX_NAV_TRAPPED: return "edit would erase occupied space";
        case CFX_NAV_NOMEM: return "out of memory";
        case CFX_NAV_INTERNAL: return "internal error";
        case CFX_NAV_BUSY: return "update or search in progress";
        case CFX_NAV_LIMIT: return "path query node limit reached";
        case CFX_NAV_STALE: return "path query refers to a different map or version";
        default: return "unknown result";
    }
}
cfx_nav* cfx_nav_create(uint32_t w,uint32_t h,uint32_t flags,uint32_t side) {
    if (!w || !h || w>65535 || h>65535 || w*h>16777216u || side>64 ||
        (side && (flags&CFX_NAV_QUERY_ONLY)) ||
        flags & ~uint32_t(CFX_NAV_FOUR_WAY|CFX_NAV_TERRAIN|CFX_NAV_QUERY_ONLY)) return nullptr;
    try { return new cfx_nav(int(w),int(h),flags,side); }
    catch (...) { return nullptr; }
}
void cfx_nav_destroy(cfx_nav* nav) { delete nav; }

int32_t cfx_nav_build(cfx_nav* nav,const uint8_t* tiles,uint32_t stride,
                      const uint32_t* goals,uint32_t count) {
    if (!nav || !tiles || (nav->queryOnly ? count!=0 : !goals || !count) ||
        count>uint32_t(nav->grid.size())) return CFX_NAV_INVALID;
    if (nav->busy()) return CFX_NAV_BUSY;
    const auto w=uint32_t(nav->grid.width()), h=uint32_t(nav->grid.height());
    if (!stride) stride=w;
    if (stride<w || uint64_t(stride)*(h-1)+w>SIZE_MAX) return CFX_NAV_INVALID;
    return guarded([&]() -> int32_t {
        RouteGrid updated=nav->blank();
        updated.tiles.resize(updated.size());
        for (uint32_t y=0;y<h;++y) {
            const uint8_t* src=tiles+size_t(stride)*y;
            if (!updated.writeTiles(y*w,src,w,nav->terrain)) return CFX_NAV_INVALID;
        }
        if (nav->queryOnly) {
            nav->grid=std::move(updated);
            ++nav->version;
            return CFX_NAV_OK;
        }
        return nav->replace(std::move(updated),goals,count,false);
    });
}

int32_t cfx_nav_patch(cfx_nav* nav,const cfx_nav_edit* edits,uint32_t count) {
    if (!nav || (!edits && count)) return CFX_NAV_INVALID;
    if (nav->busy()) return CFX_NAV_BUSY;
    if (!nav->loaded()) return CFX_NAV_NOT_READY;
    if (!count) return CFX_NAV_OK;
    const auto& field=nav->grid;
    bool changed=false;
    for (uint32_t i=0;i<count;++i) {
        const auto& e=edits[i];
        if (e.cell>=uint32_t(field.size()) || (nav->terrain && e.value>15)) return CFX_NAV_INVALID;
        const auto tile=nav->decode(e.value);
        if (!nav->queryOnly && !tile && field.cost[e.cell]==0) return CFX_NAV_INVALID;
        changed|=field.tiles[e.cell]!=tile;
    }
    if (!changed) return CFX_NAV_OK;
    if (nav->queryOnly) {
        for (uint32_t i=0;i<count;++i) nav->grid.tiles[edits[i].cell]=nav->decode(edits[i].value);
        ++nav->version;
        return CFX_NAV_OK;
    }
    return guarded([&]() -> int32_t {
        if (!nav->side) {
            nav->grid.repair(edits,count,nav->terrain);
            ++nav->version;
            return CFX_NAV_OK;
        }
        RouteGrid updated=nav->blank();
        updated.tiles=field.tiles;
        for (uint32_t i=0;i<count;++i) updated.tiles[edits[i].cell]=nav->decode(edits[i].value);
        return nav->replace(std::move(updated),field.goals.data(),uint32_t(field.goals.size()),true);
    });
}
int32_t cfx_nav_retarget(cfx_nav* nav,const uint32_t* goals,uint32_t count) {
    if (!nav || !goals || !count) return CFX_NAV_INVALID;
    if (nav->busy()) return CFX_NAV_BUSY;
    if (!nav->grid.ready()) return CFX_NAV_NOT_READY;
    return guarded([&]() -> int32_t {
        // Route-only maps already have space for both solver paths. Copy
        // and validate the new goals before overwriting the old field.
        if (!nav->side) {
            if (!nav->grid.solve(goals,count,true,nav->terrain)) return CFX_NAV_INVALID;
            ++nav->version;
            return CFX_NAV_OK;
        }
        RouteGrid updated=nav->blank();
        updated.tiles=nav->grid.tiles;
        return nav->replace(std::move(updated),goals,count,true);
    });
}

int32_t cfx_nav_reserve_updates(cfx_nav* nav,uint32_t max_edits,uint32_t max_goals) {
    if (!nav || max_goals>uint32_t(nav->grid.size())) return CFX_NAV_INVALID;
    if (nav->side || nav->queryOnly) return CFX_NAV_NOT_READY;
    if (nav->busy()) return CFX_NAV_BUSY;
    return guarded([&]() -> int32_t {
        nav->prepare();
        nav->update->reserve(nav->grid,max_edits,std::max(max_goals,uint32_t(nav->grid.goals.size())));
        return CFX_NAV_OK;
    });
}
int32_t cfx_nav_begin_build(cfx_nav* nav,const uint32_t* goals,uint32_t goal_count) {
    if (!nav || !goals || !goal_count || goal_count>uint32_t(nav->grid.size())) return CFX_NAV_INVALID;
    if (nav->side || nav->queryOnly) return CFX_NAV_NOT_READY;
    if (nav->busy()) return CFX_NAV_BUSY;
    for (uint32_t i=0;i<goal_count;++i)
        if (goals[i]>=uint32_t(nav->grid.size())) return CFX_NAV_INVALID;
    return guarded([&]() -> int32_t {
        nav->prepare();
        nav->update->begin(nav->grid,nullptr,0,goals,goal_count,nav->terrain,true);
        return CFX_NAV_OK;
    });
}
int32_t cfx_nav_write_tiles(cfx_nav* nav,uint32_t first,const uint8_t* tiles,uint32_t count) {
    if (!nav || !tiles || !count) return CFX_NAV_INVALID;
    if (!nav->update) return CFX_NAV_NOT_READY;
    return nav->update->write(first,tiles,count,nav->terrain);
}
int32_t cfx_nav_begin_update(cfx_nav* nav,const cfx_nav_edit* edits,uint32_t count,
                             const uint32_t* goals,uint32_t goal_count) {
    if (!nav || (!edits && count) || (!goals && goal_count) || (!count && !goal_count))
        return CFX_NAV_INVALID;
    if (nav->busy()) return CFX_NAV_BUSY;
    if (nav->side || !nav->grid.ready()) return CFX_NAV_NOT_READY;
    const uint32_t n=uint32_t(nav->grid.size());
    if (goal_count>n) return CFX_NAV_INVALID;
    for (uint32_t i=0;i<count;++i)
        if (edits[i].cell>=n || (nav->terrain && edits[i].value>15)) return CFX_NAV_INVALID;
    for (uint32_t i=0;i<goal_count;++i) if (goals[i]>=n) return CFX_NAV_INVALID;
    return guarded([&]() -> int32_t {
        nav->prepare();
        nav->update->begin(nav->grid,edits,count,goals,goal_count,nav->terrain);
        return CFX_NAV_OK;
    });
}
int32_t cfx_nav_pump(cfx_nav* nav,uint32_t units) {
    if (!nav || !units) return CFX_NAV_INVALID;
    if (!nav->busy()) return CFX_NAV_NOT_READY;
    int result=nav->update->pump(nav->grid,units,nav->terrain);
    if (result==CFX_NAV_OK) ++nav->version;
    return result;
}
void cfx_nav_cancel_update(cfx_nav* nav) {
    if (nav && nav->update) nav->update->cancel();
}

const uint32_t* cfx_nav_next_map(const cfx_nav* nav) {
    return nav && nav->grid.ready() ? nav->grid.next.data() : nullptr;
}
const uint32_t* cfx_nav_cost_map(const cfx_nav* nav) {
    return nav && nav->grid.ready() ? nav->grid.cost.data() : nullptr;
}
const uint8_t* cfx_nav_direction_map(const cfx_nav* nav) {
    return nav && nav->grid.ready() ? nav->grid.direction.data() : nullptr;
}
uint32_t cfx_nav_next(const cfx_nav* nav,uint32_t cell) {
    return nav && nav->grid.ready() && cell<nav->grid.next.size() ? nav->grid.next[cell] : CFX_NAV_NONE;
}
int32_t cfx_nav_direction_codes(const cfx_nav* nav,const uint32_t* cells,uint32_t count,uint8_t* out) {
    if (!nav || (count && (!cells || !out))) return CFX_NAV_INVALID;
    if (!nav->grid.ready()) return CFX_NAV_NOT_READY;
    const auto* map=nav->grid.direction.data();
    const uint32_t n=uint32_t(nav->grid.size());
    sampleCodes(map,n,cells,count,[&](uint32_t i,uint32_t,uint8_t code){out[i]=code;});
    return CFX_NAV_OK;
}
int32_t cfx_nav_update_codes(const cfx_nav* nav,const cfx_nav_move* moves,uint32_t count,
                             uint8_t* out,uint32_t slots) {
    if (!nav || (count && (!moves || !out))) return CFX_NAV_INVALID;
    if (!nav->grid.ready()) return CFX_NAV_NOT_READY;
    // Validate before writing. A stale actor index cannot partially apply a frame.
    for (uint32_t i=0;i<count;++i) if (moves[i].slot>=slots) return CFX_NAV_INVALID;
    const auto* map=nav->grid.direction.data();
    const uint32_t n=uint32_t(nav->grid.size());
    for (uint32_t i=0;i<count;++i) {
        const auto v=moves[i].cell;
        out[moves[i].slot]=v<n ? map[v] : 4;
    }
    return CFX_NAV_OK;
}
int32_t cfx_nav_next_batch(const cfx_nav* nav,const uint32_t* cells,uint32_t count,uint32_t* out) {
    if (!nav || (count && (!cells || !out))) return CFX_NAV_INVALID;
    if (!nav->grid.ready()) return CFX_NAV_NOT_READY;
    const auto* next=nav->grid.next.data();
    const uint32_t n=uint32_t(nav->grid.size());
    const auto* codes=nav->grid.direction.data();
    const bool one=nav->grid.goals.size()==1;
    const BatchLayout layout(n,cells,count,one ? codes : nullptr);
    if (layout.adjacent || n<=65536) {
        // Neighbouring positions share cache lines in the full table.
        for (uint32_t i=0;i<count;++i) out[i]=cells[i]<n ? next[cells[i]] : CFX_NAV_NONE;
        return CFX_NAV_OK;
    }
    const int w=nav->grid.width();
    const int delta[]={-w-1,-w,-w+1,-1,0,1,w-1,w,w+1};
    if (one && (layout.mixed || layout.stationary)) {
        const uint32_t goal=nav->grid.goals.front();
        auto write=[&](uint32_t i,uint32_t v,uint8_t dir) {
            // For code 4, only the goal can point to itself. An invalid ID
            // cannot equal goal, so its result is also the all-ones sentinel.
            const uint32_t missing=uint32_t(dir==4)&uint32_t(v!=goal);
            out[i]=(v+uint32_t(delta[dir]))|(0u-missing);
        };
        if (layout.mixed) gather<true>(codes,n,cells,count,layout.scattered,write);
        else gather<false>(codes,n,cells,count,layout.scattered,write);
    } else {
        gather<false>(codes,n,cells,count,layout.scattered,[&](uint32_t i,uint32_t v,uint8_t dir) {
            out[i]=dir!=4 ? v+uint32_t(delta[dir]) : (v<n ? next[v] : CFX_NAV_NONE);
        });
    }
    return CFX_NAV_OK;
}
int32_t cfx_nav_directions(const cfx_nav* nav,const uint32_t* cells,uint32_t count,cfx_nav_point* out) {
    if (!nav || (count && (!cells || !out))) return CFX_NAV_INVALID;
    if (!nav->grid.ready()) return CFX_NAV_NOT_READY;
    constexpr float k=.7071067811865475f;
    static constexpr cfx_nav_point vectors[]={
        {-k,-k},{0,-1},{k,-k}, {-1,0},{0,0},{1,0}, {-k,k},{0,1},{k,k}};
    const auto* codes=nav->grid.direction.data();
    const uint32_t n=uint32_t(nav->grid.size());
    sampleCodes(codes,n,cells,count,[&](uint32_t i,uint32_t,uint8_t code){out[i]=vectors[code];});
    return CFX_NAV_OK;
}
int32_t cfx_nav_path(const cfx_nav* nav,uint32_t start,uint32_t* out,uint32_t cap) {
    if (!nav || (cap && !out) || start>=uint32_t(nav->grid.size())) return CFX_NAV_INVALID;
    if (!nav->grid.ready()) return CFX_NAV_NOT_READY;
    const auto* next=nav->grid.next.data();
    if (next[start]==CFX_NAV_NONE) return 0;
    uint32_t length=0,v=start;
    for (;;) {
        if (length<cap) out[length]=v;
        ++length;
        if (next[v]==v) return int32_t(length);
        v=next[v];
    }
}

cfx_nav_query* cfx_nav_query_create(uint32_t limit) {
    if (!limit || limit>16777216u) return nullptr;
    try { return new cfx_nav_query(limit); }
    catch (...) { return nullptr; }
}
void cfx_nav_query_destroy(cfx_nav_query* query) { delete query; }
int32_t cfx_nav_find_path(const cfx_nav* nav,cfx_nav_query* query,uint32_t start,uint32_t goal,
                          uint32_t* cells,uint32_t capacity,uint32_t* total) {
    if (total) *total=CFX_NAV_NONE;
    if (capacity && !cells) return CFX_NAV_INVALID;
    const int32_t rc=cfx_nav_query_begin(nav,query,start,goal);
    if (rc) return rc;
    query->pump(nav->grid,UINT32_MAX);
    return query->result(cells,capacity,total);
}
int32_t cfx_nav_query_begin(const cfx_nav* nav,cfx_nav_query* query,uint32_t start,uint32_t goal) {
    if (!nav || !query || start>=uint32_t(nav->grid.size()) || goal>=uint32_t(nav->grid.size()))
        return CFX_NAV_INVALID;
    if (!nav->loaded()) return CFX_NAV_NOT_READY;
    query->owner=nav->serial;
    query->revision=nav->version;
    query->begin(nav->grid,start,goal);
    return CFX_NAV_OK;
}
int32_t cfx_nav_query_pump(const cfx_nav* nav,cfx_nav_query* query,uint32_t units) {
    if (!nav || !query || !units) return CFX_NAV_INVALID;
    if (!query->owner) return CFX_NAV_NOT_READY;
    if (query->owner!=nav->serial || query->revision!=nav->version) return CFX_NAV_STALE;
    return query->pump(nav->grid,units);
}
int32_t cfx_nav_query_result(const cfx_nav* nav,const cfx_nav_query* query,
                             uint32_t* cells,uint32_t capacity,uint32_t* total) {
    if (total) *total=CFX_NAV_NONE;
    if (!nav || !query || (capacity && !cells)) return CFX_NAV_INVALID;
    if (!query->owner) return CFX_NAV_NOT_READY;
    if (query->owner!=nav->serial || query->revision!=nav->version) return CFX_NAV_STALE;
    return query->result(cells,capacity,total);
}

int32_t cfx_nav_spawn(cfx_nav* nav,uint32_t cell,double mass) {
    if (!nav || cell>=uint32_t(nav->grid.size()) || !valid_mass(nav,mass)) return CFX_NAV_INVALID;
    if (!nav->crowd()) return CFX_NAV_NOT_READY;
    if (nav->grid.cost[cell]==CFX_NAV_NONE) return CFX_NAV_NO_ROUTE;
    nav->mass.add(nav->mass.owner(cell),mass);
    return CFX_NAV_OK;
}
int32_t cfx_nav_spawn_uniform(cfx_nav* nav,double mass,uint32_t min_cost) {
    if (!nav || !valid_mass(nav,mass)) return CFX_NAV_INVALID;
    if (!nav->crowd()) return CFX_NAV_NOT_READY;
    return nav->mass.spawnUniform(mass,min_cost,nav->grid.cost) ? CFX_NAV_OK : CFX_NAV_NO_ROUTE;
}
int32_t cfx_nav_clear(cfx_nav* nav) {
    if (!nav) return CFX_NAV_INVALID;
    if (!nav->crowd()) return CFX_NAV_NOT_READY;
    nav->mass.clear();
    nav->ticks=0;
    return CFX_NAV_OK;
}
int32_t cfx_nav_congestion(cfx_nav* nav,double drag,double minimum) {
    if (!nav || !(drag>=0 && drag<=100 && minimum>=0 && minimum<=1)) return CFX_NAV_INVALID;
    if (!nav->side) return CFX_NAV_NOT_READY;
    nav->drag=drag;
    nav->minimumSpeed=minimum;
    nav->mass.congestion(drag,minimum);
    return CFX_NAV_OK;
}
int32_t cfx_nav_step(cfx_nav* nav,double speed,uint32_t ticks) {
    if (!nav || !(speed>0 && speed<=1)) return CFX_NAV_INVALID;
    if (!nav->crowd()) return CFX_NAV_NOT_READY;
    for (uint32_t i=0;i<ticks && nav->mass.remaining()>0.;++i)
        nav->mass.step(speed);
    nav->ticks+=ticks;
    return CFX_NAV_OK;
}
int32_t cfx_nav_sample(const cfx_nav* nav,cfx_nav_point* points,uint32_t cap) {
    if (!nav || (cap && !points) || cap>INT32_MAX) return CFX_NAV_INVALID;
    if (!nav->crowd()) return CFX_NAV_NOT_READY;
    return int32_t(nav->mass.sample(points,cap));
}
int32_t cfx_nav_density(const cfx_nav* nav,const uint32_t* cells,uint32_t count,float* out) {
    if (!nav || (count && (!cells || !out))) return CFX_NAV_INVALID;
    if (!nav->crowd()) return CFX_NAV_NOT_READY;
    for (uint32_t i=0;i<count;++i)
        out[i]=cells[i]<uint32_t(nav->grid.size()) ? float(nav->mass.density(int(cells[i]))) : 0.f;
    return CFX_NAV_OK;
}
int32_t cfx_nav_stats(const cfx_nav* nav,cfx_nav_metrics* out) {
    if (!nav || !out) return CFX_NAV_INVALID;
    if (!nav->loaded()) return CFX_NAV_NOT_READY;
    *out={uint32_t(nav->version),nav->mass.regions(),nav->ticks,
          nav->mass.spawned(),nav->mass.remaining(),nav->mass.arrived()};
    return CFX_NAV_OK;
}
} // extern "C"
