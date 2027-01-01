#pragma once
#include "cfx_nav.h"
#include "span_field.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace cfx_cpu {

// Exact multi-source field. Parent ties use cell IDs, so a local repair
// produces the same tree as a complete rebuild, even at equidistant goals.
class RouteGrid {
    friend class RouteUpdate;
    friend class PathQuery;
    static constexpr uint32_t none = CFX_NAV_NONE;
    static constexpr uint32_t maxEdge = 14*15;
    // A shortest simple route has at most 2^24-1 edges. A further edge fits.
    int w_,h_,n_;
    bool diagonal_;
    bool spanSolved_=false;
    std::vector<uint32_t> heap_;

    // A direction code completely determines the adjacent successor. During
    // an exclusive write, pending vertices can lend their next[] slots to
    // the queue. Restore the public cell ID as each vertex settles.
    uint32_t successor(uint32_t v) const {
        const int code=direction[v];
        return uint32_t(int(v)+(code%3-1)+(code/3-1)*w_);
    }

    template<class Fn>
    void adjacent(int v, Fn fn) const {
        int x=v%w_, y=v/w_;
        if (x) fn(v-1);
        if (x+1<w_) fn(v+1);
        if (y) fn(v-w_);
        if (y+1<h_) fn(v+w_);
        if (!diagonal_) return;
        if (x && y) fn(v-w_-1);
        if (x+1<w_ && y) fn(v-w_+1);
        if (x && y+1<h_) fn(v+w_-1);
        if (x+1<w_ && y+1<h_) fn(v+w_+1);
    }

    // from and to are adjacent. A blocked side cell invalidates diagonals.
    uint32_t travel(int from,int to) const {
        if (!tiles[from] || !tiles[to]) return none;
        const int delta=to-from;
        if (delta==w_ || delta==-w_ ||
            ((delta==1 || delta==-1) && (w_>2 || from/w_==to/w_))) return 10u*tiles[to];
        const int dx=delta>0 ? delta-w_ : delta+w_;
        if (!tiles[from+dx] || !tiles[to-dx]) return none;
        return 14u*tiles[to];
    }

    // The geometry is symmetric. Only the destination's entry cost differs
    // between reverse expansion and checking replacement successors.
    template<bool outgoing=false,bool withCode=false,class Fn>
    void edges(int v, Fn fn) const {
        const int x=v%w_, y=v/w_;
        const bool l=x && tiles[v-1], r=x+1<w_ && tiles[v+1];
        const bool up=y && tiles[v-w_], dn=y+1<h_ && tiles[v+w_];
        // Direction from u to v in a 3x3 row-major stencil. Code ordering
        // agrees with successor ID ordering, including one- and two-wide maps.
        auto visit=[&](int u,uint32_t unit,uint8_t code) {
            const uint32_t edge=unit*tiles[outgoing?u:v];
            if constexpr (withCode) fn(u,edge,uint8_t(outgoing ? 8-code : code));
            else fn(u,edge);
        };
        if (l) visit(v-1,10,5);
        if (r) visit(v+1,10,3);
        if (up) visit(v-w_,10,7);
        if (dn) visit(v+w_,10,1);
        if (!diagonal_) return;
        if (l && up && tiles[v-w_-1]) visit(v-w_-1,14,8);
        if (r && up && tiles[v-w_+1]) visit(v-w_+1,14,6);
        if (l && dn && tiles[v+w_-1]) visit(v+w_-1,14,2);
        if (r && dn && tiles[v+w_+1]) visit(v+w_+1,14,0);
    }

    // Indexed frontier for edits. Storage is reserved up front. A cell occurs
    // at most once in the heap, unlike a queue with stale entries.
    static constexpr uint32_t queued=1u<<31;
    bool pending(uint32_t v) const { return next[v]>=queued && next[v]!=none; }
    void put(uint32_t at,uint32_t v) {
        heap_[at]=v;
        next[v]=queued|at;
    }
    void lower(uint32_t v) {
        uint32_t at;
        if (pending(v)) at=next[v]^queued;
        else {
            at=uint32_t(heap_.size());
            heap_.push_back(v);
        }
        while (at>0) {
            uint32_t parent=(at-1)/2, u=heap_[parent];
            if (cost[u]<=cost[v]) break;
            put(at,u);
            at=parent;
        }
        put(at,v);
    }
    uint32_t pop() {
        const uint32_t v=heap_.front(), last=heap_.back();
        next[v]=successor(v);
        heap_.pop_back();
        if (heap_.empty()) return v;
        uint32_t at=0;
        for (;;) {
            uint32_t child=at*2+1;
            if (child>=heap_.size()) break;
            if (child+1<heap_.size() && cost[heap_[child+1]]<cost[heap_[child]]) ++child;
            if (cost[heap_[child]]>=cost[last]) break;
            put(at,heap_[child]);
            at=child;
        }
        put(at,last);
        return v;
    }

    // Find a route from a boundary vertex into the still-valid tree.
    void seed(int v) {
        if (!tiles[v] || cost[v]==0) return;
        uint32_t before=cost[v], best=before;
        uint8_t choice=direction[v];
        edges<true,true>(v,[&](int u,uint32_t edge,uint8_t code) {
            if (cost[u]==none) return;
            uint32_t d=cost[u]+edge;
            if (d<best || (d==best && code<choice)) { best=d; choice=code; }
        });
        if (best<before) {
            cost[v]=best;
            direction[v]=choice;
            lower(uint32_t(v));
        } else if (choice!=direction[v]) {
            direction[v]=choice;
            if (!pending(v)) next[v]=successor(uint32_t(v));
        }
    }

    // Shared by synchronous builds and cooperative updates. All paths through
    // the latter use preallocated storage. The interval [10k,10k+10) is safe
    // to settle in any order: even the cheapest edge enters a later interval.
    class Solver {
        static constexpr uint32_t quantum=10;
        static constexpr uint32_t slots=maxEdge/quantum+1;
        std::array<uint32_t,slots> heads_{};
        uint32_t cleared_=0, seeded_=0, level_=0, live_=0;
        bool spans_=false, terrain_=false;
        SpanField wave_;

        void unlink(RouteGrid& grid,uint32_t v) {
            auto& left=grid.next;
            auto& right=grid.heap_;
            if (left[v]==none) heads_[(grid.cost[v]/quantum)%slots]=right[v];
            else right[left[v]]=right[v];
            if (right[v]!=none) left[right[v]]=left[v];
            --live_;
        }
        void insert(RouteGrid& grid,uint32_t v,uint32_t d,uint8_t code) {
            auto& head=heads_[(d/quantum)%slots];
            grid.cost[v]=d;
            grid.direction[v]=code;
            grid.next[v]=none;
            grid.heap_[v]=head;
            if (head!=none) grid.next[head]=v;
            head=v;
            ++live_;
        }
    public:
        void start(const RouteGrid& grid,bool terrain) {
            spans_=grid.w_>=8 && grid.n_>=128;
            terrain_=terrain;
            wave_=SpanField{};
            cleared_=seeded_=level_=live_=0;
            heads_.fill(none);
        }

        // Input tiles are final. Cost starts at infinity, other output
        // buffers are scratch. Invalid goals never reach the front grid.
        int pump(RouteGrid& grid,uint32_t budget,std::vector<uint32_t>* index=nullptr) {
            const auto n=uint32_t(grid.n_);
            if (spans_) {
                while (seeded_<grid.goals.size()) {
                    if (!budget) return CFX_NAV_MORE;
                    const auto g=grid.goals[seeded_++];
                    if (!grid.tiles[g]) return CFX_NAV_INVALID;
                    grid.cost[g]=0;
                    --budget;
                }
                const auto rc=wave_.pump(budget,uint32_t(grid.w_),n,grid.diagonal_,
                    grid.goals,terrain_ ? grid.tiles[grid.goals[0]] : 0,
                    grid.tiles.data(),grid.cost.data(),grid.next.data(),grid.direction.data(),index);
                if (rc==SpanField::More) return CFX_NAV_MORE;
                if (rc==SpanField::Ready) {
                    grid.spanSolved_=true;
                    return CFX_NAV_OK;
                }
                // Fragmented or long-winding map. Discard the scratch state,
                // reset the distances and reseed without spending unbounded work.
                spans_=false;
                seeded_=0;
            }
            if (cleared_<n) {
                // A staged call already owns the array at its final size.
                // A synchronous retarget or patch has sufficient capacity.
                if (!cleared_) grid.heap_.resize(n);
                const auto k=uint32_t(std::min<uint64_t>(n-cleared_,uint64_t(budget)*8));
                std::fill_n(grid.cost.data()+cleared_,k,none);
                std::fill_n(grid.next.data()+cleared_,k,none);
                std::fill_n(grid.direction.data()+cleared_,k,uint8_t(4));
                cleared_+=k;
                budget-=(k+7)/8;
                if (cleared_<n) return CFX_NAV_MORE;
            }
            while (seeded_<grid.goals.size()) {
                if (!budget) return CFX_NAV_MORE;
                const auto g=grid.goals[seeded_++];
                if (!grid.tiles[g]) return CFX_NAV_INVALID;
                if (grid.cost[g]) insert(grid,g,0,4);
                --budget;
            }
            while (live_) {
                if (!budget) return CFX_NAV_MORE;
                --budget;
                const uint32_t v=heads_[level_%slots];
                if (v==none) { ++level_; continue; }
                const uint32_t d=grid.cost[v];
                unlink(grid,v);
                grid.next[v]=grid.successor(v);
                grid.edges<false,true>(int(v),[&](int u,uint32_t edge,uint8_t code) {
                    const uint32_t alt=d+edge, old=grid.cost[u];
                    if (alt<old) {
                        if (old!=none) unlink(grid,uint32_t(u));
                        insert(grid,uint32_t(u),alt,code);
                    } else if (alt==old && code<grid.direction[u]) grid.direction[u]=code;
                });
            }
            grid.spanSolved_=false;
            return CFX_NAV_OK;
        }
    };

    void rebuild(bool terrain,bool cache=false) {
        cost.assign(n_,none);
        next.resize(n_);
        direction.resize(n_);
        Solver solver;
        solver.start(*this,terrain);
        // Only synchronous retargets index the topology. Use the otherwise
        // idle repair heap and skip binary searches for very large seed sets.
        cache=cache && goals.size()<=size_t(n_)/32;
        if (!cache) heap_.clear();
        // A long, high-cost corridor can contain many empty distance buckets.
        while (solver.pump(*this,UINT32_MAX,cache ? &heap_ : nullptr)==CFX_NAV_MORE) {}
        if (!spanSolved_) heap_.clear();
    }

public:
    std::vector<uint8_t> tiles,direction;
    std::vector<uint32_t> next, cost, goals;

    RouteGrid(int w,int h,bool diagonal):w_(w),h_(h),n_(w*h),diagonal_(diagonal) {}
    bool ready() const { return !goals.empty(); }
    int width() const { return w_; }
    int height() const { return h_; }
    int size() const { return n_; }
    bool diagonal() const { return diagonal_; }

    // Destination is an unpublished grid. The caller validates the range
    // and commits a chunk only if all terrain values passed validation.
    bool writeTiles(uint32_t first,const uint8_t* src,uint32_t count,bool terrain) {
        auto* dst=tiles.data()+first;
        if (!terrain) {
            for (uint32_t i=0;i<count;++i) dst[i]=uint8_t(!src[i]);
            return true;
        }
        uint8_t mask=0;
        for (uint32_t i=0;i<count;++i) { mask|=src[i]; dst[i]=src[i]; }
        return mask<=15;
    }

    bool solve(const uint32_t* entries,uint32_t count,bool localEdits,bool terrain) {
        if (!entries || !count || count>uint32_t(n_)) return false;
        for (uint32_t i=0;i<count;++i)
            if (entries[i]>=uint32_t(n_) || !tiles[entries[i]]) return false;
        // Finish all potentially throwing allocations before an in-place
        // retarget changes any field. Its work arrays are already reserved.
        const bool cache=localEdits && ready() && spanSolved_;
        if (localEdits) heap_.reserve(n_);
        // assign() may discard the previous elements before allocating a
        // larger buffer (notably on MSVC). Reserve has the strong guarantee.
        goals.reserve(count);
        goals.assign(entries,entries+count);
        rebuild(terrain,cache);
        if (!localEdits) std::vector<uint32_t>().swap(heap_);
        return true;
    }

    // Called only after validation and only in route-only mode. Invalidate the
    // actual dependants of damaged edges, including diagonal side constraints.
    // Then seed the cut boundary AND all newly cheap/open local edges. Repairs
    // can propagate arbitrarily far and remain exact for both cost directions.
    void repair(const cfx_nav_edit* edits, uint32_t count, bool weighted) {
        heap_.clear(); // invalidate any retarget index before changing tiles
        for (uint32_t i=0;i<count;++i)
            tiles[edits[i].cell]=uint8_t(weighted ? edits[i].value : !edits[i].value);
        auto invalidate=[&](int v) {
            if (cost[v]==none) return;
            // A lost tie-break winner need not invalidate its entire subtree.
            // Any equal-cost successor remains a valid witness. If that
            // successor itself fails later, its dependants are visited again.
            if (tiles[v]) {
                uint8_t replacement=9;
                edges<true,true>(v,[&](int u,uint32_t edge,uint8_t code) {
                    if (cost[u]!=none && cost[u]+edge==cost[v])
                        replacement=std::min(replacement,code);
                });
                if (replacement<9) { direction[v]=replacement; next[v]=successor(uint32_t(v)); return; }
            }
            next[v]=cost[v]=none;
            direction[v]=4;
            heap_.push_back(uint32_t(v));
        };
        auto test=[&](int v) {
            const uint32_t u=next[v];
            if (u==none || u==uint32_t(v)) return;
            const uint32_t edge=travel(v,int(u));
            if (edge==none || cost[u]==none || cost[u]+edge>cost[v]) invalidate(v);
        };
        for (uint32_t i=0;i<count;++i) {
            const int v=int(edits[i].cell);
            test(v); adjacent(v,test);
        }
        // A severed entrance can damage most of the tree. Keep local work
        // cheap and cap the indexed-heap repair on span-friendly maps.
        const size_t limit=spanSolved_ ? std::max<size_t>(128,size_t(n_)/24) : size_t(n_)+1;
        for (size_t j=0;j<heap_.size();++j) {
            if (heap_.size()>=limit) {
                heap_.clear();
                rebuild(weighted);
                return;
            }
            const uint32_t v=heap_[j];
            adjacent(int(v),[&](int u) { if (next[u]==v) invalidate(u); });
        }
        // Convert the invalidation list to a linked list in the now-unused
        // next slots. This frees the allocation for the indexed frontier.
        const uint32_t end=uint32_t(heap_.size());
        if (end) {
            for (uint32_t i=1;i<end;++i) next[heap_[i-1]]=heap_[i];
            uint32_t v=heap_[0];
            heap_.clear();
            while (v!=none) {
                const uint32_t after=next[v];
                next[v]=none;
                seed(int(v));
                v=after;
            }
        }
        for (uint32_t i=0;i<count;++i) {
            int v=int(edits[i].cell);
            seed(v); adjacent(v,[&](int u){ seed(u); });
        }
        size_t popped=0;
        while (!heap_.empty()) {
            if (++popped>=limit && spanSolved_) {
                heap_.clear();
                rebuild(weighted);
                return;
            }
            const uint32_t v=pop();
            edges<false,true>(int(v),[&](int u,uint32_t edge,uint8_t code) {
                const uint32_t d=cost[v]+edge;
                if (d<cost[u]) {
                    cost[u]=d; direction[u]=code; lower(uint32_t(u));
                } else if (d==cost[u] && code<direction[u]) {
                    direction[u]=code;
                    if (!pending(uint32_t(u))) next[u]=v;
                }
            });
        }
    }
};
} // namespace cfx_cpu
