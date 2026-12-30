#pragma once
#include "cfx_nav.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace cfx_cpu {

// Reverse multi-source Dijkstra. Parent ties use cell IDs, so a local repair
// produces the same tree as a complete rebuild, even at equidistant goals.
class RouteGrid {
    friend class RouteUpdate;
    friend class PathQuery;
    static constexpr uint32_t none = CFX_NAV_NONE;
    static constexpr uint32_t maxEdge = 14*15;
    // A shortest simple route has at most 2^24-1 edges. A further edge fits.
    int w_,h_,n_;
    bool diagonal_;
    std::vector<uint32_t> heap_, position_;

    // 3x3 neighbourhood in row-major order. 4 is stationary. Store one
    // byte per cell to avoid reading 32-bit parents and normalizing every
    // direction each time an engine samples a large swarm.
    void orient(int v) {
        const uint32_t u=next[v];
        if (u==none) { direction[v]=4; return; }
        const int delta=int(u)-v;
        const int dy=w_<=2 ? int(u)/w_-v/w_ : (delta>1)-(delta<-1);
        direction[v]=uint8_t(4+delta+dy*(3-w_));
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
    template<bool outgoing=false,class Fn>
    void edges(int v, Fn fn) const {
        const int x=v%w_, y=v/w_;
        const bool l=x && tiles[v-1], r=x+1<w_ && tiles[v+1];
        const bool up=y && tiles[v-w_], dn=y+1<h_ && tiles[v+w_];
        auto visit=[&](int u,uint32_t unit) {fn(u,unit*tiles[outgoing?u:v]);};
        if (l) visit(v-1,10);
        if (r) visit(v+1,10);
        if (up) visit(v-w_,10);
        if (dn) visit(v+w_,10);
        if (!diagonal_) return;
        if (l && up && tiles[v-w_-1]) visit(v-w_-1,14);
        if (r && up && tiles[v-w_+1]) visit(v-w_+1,14);
        if (l && dn && tiles[v+w_-1]) visit(v+w_-1,14);
        if (r && dn && tiles[v+w_+1]) visit(v+w_+1,14);
    }

    // Indexed frontier for edits. Storage is reserved up front. A cell occurs
    // at most once in the heap, unlike a queue with stale entries.
    void put(uint32_t at,uint32_t v) {
        heap_[at]=v;
        position_[v]=at;
    }
    void lower(uint32_t v) {
        uint32_t at=position_[v];
        if (at==none) {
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
        position_[v]=none;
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
        uint32_t before=cost[v], best=before, parent=next[v];
        edges<true>(v,[&](int u,uint32_t edge) {
            if (cost[u]==none) return;
            uint32_t d=cost[u]+edge;
            if (d<best || (d==best && uint32_t(u)<parent)) { best=d; parent=u; }
        });
        next[v]=parent;
        orient(v);
        cost[v]=best;
        if (best<before) lower(v);
    }

public:
    std::vector<uint8_t> tiles,direction;
    std::vector<uint32_t> next, cost, goals;

    RouteGrid(int w,int h,bool diagonal):w_(w),h_(h),n_(w*h),diagonal_(diagonal) {}
    bool loaded() const { return !tiles.empty(); }
    bool ready() const { return !goals.empty(); }
    int width() const { return w_; }
    int height() const { return h_; }
    int size() const { return n_; }
    bool diagonal() const { return diagonal_; }

    bool solve(const uint32_t* entries,uint32_t count, bool localEdits) {
        if (!entries || !count || count>uint32_t(n_)) return false;
        for (uint32_t i=0;i<count;++i)
            if (entries[i]>=uint32_t(n_) || !tiles[entries[i]]) return false;
        goals.assign(entries, entries+count);
        cost.assign(n_,none);
        next.assign(n_,none);
        direction.assign(n_,4);
        if (localEdits) { position_.assign(n_,none); heap_.reserve(n_); }
        constexpr size_t slots=maxEdge+1;
        std::array<std::vector<uint32_t>,slots> ring;
        size_t live=0;
        for (uint32_t g:goals) if (cost[g]) {
            cost[g]=0; next[g]=g;
            ring[0].push_back(g); ++live;
        }
        uint32_t level=0;
        while (live) {
            auto& bucket=ring[level%slots];
            if (bucket.empty()) { ++level; continue; }
            const uint32_t v=bucket.back();
            bucket.pop_back(); --live;
            if (cost[v]!=level) continue;
            orient(int(v));
            edges(int(v),[&](int u,uint32_t edge) {
                const uint32_t alt=level+edge;
                if (alt<cost[u]) {
                    cost[u]=alt; next[u]=v;
                    ring[alt%slots].push_back(u); ++live;
                } else if (alt==cost[u] && v<next[u]) next[u]=v;
            });
        }
        return true;
    }

    // Called only after validation and only in route-only mode. Invalidate the
    // actual dependants of damaged edges, including diagonal side constraints.
    // Then seed the cut boundary AND all newly cheap/open local edges. Repairs
    // can propagate arbitrarily far and remain exact for both cost directions.
    void repair(const cfx_nav_edit* edits, uint32_t count, bool weighted) {
        for (uint32_t i=0;i<count;++i)
            tiles[edits[i].cell]=uint8_t(weighted ? edits[i].value : !edits[i].value);
        auto invalidate=[&](int v) {
            if (cost[v]==none) return;
            // A lost tie-break winner need not invalidate its entire subtree.
            // Any equal-cost successor remains a valid witness. If that
            // successor itself fails later, its dependants are visited again.
            if (tiles[v]) {
                uint32_t replacement=none;
                edges<true>(v,[&](int u,uint32_t edge) {
                    if (cost[u]!=none && cost[u]+edge==cost[v])
                        replacement=std::min(replacement,uint32_t(u));
                });
                if (replacement!=none) { next[v]=replacement; orient(v); return; }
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
        for (size_t j=0;j<heap_.size();++j) {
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
        while (!heap_.empty()) {
            const uint32_t v=pop();
            edges(int(v),[&](int u,uint32_t edge) {
                const uint32_t d=cost[v]+edge;
                if (d<cost[u]) {
                    cost[u]=d; next[u]=v; orient(u); lower(uint32_t(u));
                } else if (d==cost[u] && v<next[u]) { next[u]=v; orient(u); }
            });
        }
    }
};
} // namespace cfx_cpu
