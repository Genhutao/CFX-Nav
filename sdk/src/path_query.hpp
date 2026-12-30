#pragma once
#include "route_grid.hpp"
#include <cstdlib>

namespace cfx_cpu {

// One optional workspace per concurrent caller. Only discovered cells have
// records. No writes to the shared field, grid-sized clearing, or allocations
// during a query. Reverse A* lets us return a prefix in forward order.
class PathQuery {
    static constexpr uint32_t none=CFX_NAV_NONE;
    struct Node {
        // Only open nodes participate in the heap. Once a node is settled,
        // reuse its ordering key for the length of its path to the goal.
        uint32_t cell, next, cost, key, position, chain;
    };
    uint32_t limit_, shift_=31;
    std::vector<Node> nodes_;
    std::vector<uint32_t> heads_, heap_;

    uint32_t bucket(uint32_t v) const { return (v*2654435769u)>>shift_; }
    // In equal f layers, follow the node closer to the requested start.
    // Retain a total ordering for reproducible choices in symmetric rooms.
    bool before(uint32_t left,uint32_t right) const {
        const Node& a=nodes_[left];
        const Node& b=nodes_[right];
        if (a.key!=b.key) return a.key<b.key;
        return a.cost!=b.cost ? a.cost>b.cost : a.cell<b.cell;
    }
    void put(uint32_t pos,uint32_t id) {
        heap_[pos]=id;
        nodes_[id].position=pos;
    }
    void lower(uint32_t id) {
        auto pos=nodes_[id].position;
        while (pos) {
            uint32_t parent=(pos-1)/2;
            if (!before(id,heap_[parent])) break;
            put(pos,heap_[parent]);
            pos=parent;
        }
        put(pos,id);
    }
    uint32_t pop() {
        uint32_t id=heap_.front(), last=heap_.back();
        nodes_[id].position=none;
        heap_.pop_back();
        if (!heap_.empty()) {
            uint32_t pos=0;
            for (;;) {
                uint32_t child=pos*2+1;
                if (child>=heap_.size()) break;
                if (child+1<heap_.size() && before(heap_[child+1],heap_[child])) ++child;
                if (!before(heap_[child],last)) break;
                put(pos,heap_[child]);
                pos=child;
            }
            put(pos,last);
        }
        return id;
    }
    enum Phase { Probe, Search, Straight, Found, Empty, Limited };
    struct Leg { int step, count; bool diagonal; };
    Phase phase_=Empty;
    Leg first_{}, second_{};
    uint32_t start_=0, goal_=0, result_=none;
    int sx_=0, sy_=0, dx_=0, dy_=0;
    int progress_=0;
    bool swapped_=false;

    // No clearing pass between searches. A head is live exactly when its
    // index has been issued in this search and belongs to this bucket. A
    // reused index hashing to this bucket would already have set its head.
    void visit(const RouteGrid& grid,uint32_t v,uint32_t g,uint32_t parent) {
        const uint32_t bin=bucket(v);
        auto& first=heads_[bin];
        if (first>=nodes_.size() || bucket(nodes_[first].cell)!=bin) first=none;
        for (uint32_t id=first;id!=none;id=nodes_[id].chain) {
            auto& old=nodes_[id];
            if (old.cell!=v) continue;
            // A consistent lower bound means a popped vertex never improves.
            if (g<old.cost && old.position!=none) {
                old.key-=old.cost-g;
                old.cost=g;
                old.next=parent;
                lower(id);
            }
            return;
        }
        if (nodes_.size()==limit_) { phase_=Limited; return; }
        const int w=grid.width();
        const int ax=std::abs(int(v)%w-sx_), ay=std::abs(int(v)/w-sy_);
        const uint32_t h=uint32_t(10*(ax+ay)-(grid.diagonal() ? 6*std::min(ax,ay) : 0));
        const uint32_t id=uint32_t(nodes_.size());
        nodes_.push_back({v,parent,g,g+h,uint32_t(heap_.size()),first});
        first=id;
        heap_.push_back(id);
        lower(id);
    }
    void search(const RouteGrid& grid) {
        phase_=Search;
        visit(grid,goal_,0,none);
    }

    // A straight leg plus a diagonal leg (two straight legs for four-way
    // grids) reaches the geometric lower bound if all entries cost one.
    // Probe both orders before A*. A failed step also consumes a work unit.
    void probe(const RouteGrid& grid,uint32_t& budget) {
        const auto* tiles=grid.tiles.data();
        const int count=first_.count+second_.count;
        while (budget && phase_==Probe) {
            const bool first=progress_<first_.count;
            const Leg leg=first ? first_ : second_;
            int v=int(start_)+std::min(progress_,first_.count)*first_.step+
                  std::max(0,progress_-first_.count)*second_.step;
            int n=int(std::min(budget,uint32_t((first ? first_.count : count)-progress_)));
            while (n-->0) {
                --budget;
                if ((leg.diagonal && (!tiles[v+dx_] || !tiles[v+dy_])) || tiles[v+leg.step]!=1) {
                    if (swapped_ || !first_.count || !second_.count) {
                        search(grid);
                        return;
                    }
                    std::swap(first_,second_);
                    swapped_=true;
                    progress_=0;
                    break;
                }
                ++progress_;
                v+=leg.step;
            }
            if (progress_==count) phase_=Straight;
        }
    }
public:
    explicit PathQuery(uint32_t limit):limit_(limit) {
        uint32_t bins=2;
        while (bins<limit) { bins*=2; --shift_; }
        heads_.assign(bins,none);
        nodes_.reserve(limit);
        heap_.reserve(limit);
    }

    void begin(const RouteGrid& grid,uint32_t start,uint32_t goal) {
        nodes_.clear();
        heap_.clear();
        start_=start;
        goal_=goal;
        if (!grid.tiles[start] || !grid.tiles[goal]) { phase_=Empty; return; }
        const int w=grid.width();
        sx_=int(start)%w;
        sy_=int(start)/w;
        const int x=int(goal)%w-sx_, y=int(goal)/w-sy_;
        dx_=x<0 ? -1 : 1;
        dy_=y<0 ? -w : w;
        const int ax=std::abs(x), ay=std::abs(y);
        const int diag=grid.diagonal() ? std::min(ax,ay) : 0;
        if (uint32_t(ax+ay-diag+1)>limit_) { search(grid); return; }
        first_=diag ? Leg{dx_+dy_,diag,true} : Leg{dx_,ax,false};
        second_=diag ? Leg{ax>ay ? dx_ : dy_,std::abs(ax-ay),false} : Leg{dy_,ay,false};
        progress_=0;
        swapped_=false;
        phase_=start==goal ? Straight : Probe;
    }

    int32_t pump(const RouteGrid& grid,uint32_t budget) {
        if (phase_==Probe) probe(grid,budget);
        while (phase_==Search && budget) {
            --budget;
            const uint32_t id=pop();
            auto& node=nodes_[id];
            node.key=node.next==none ? 1u : nodes_[node.next].key+1;
            if (node.cell==start_) {
                phase_=Found;
                result_=id;
                break;
            }
            grid.edges(int(node.cell),[&](int v,uint32_t edge) {
                visit(grid,uint32_t(v),node.cost+edge,id);
            });
            if (phase_==Search && heap_.empty()) phase_=Empty;
        }
        if (phase_==Limited) return CFX_NAV_LIMIT;
        return phase_==Probe || phase_==Search ? CFX_NAV_MORE : CFX_NAV_OK;
    }

    int32_t result(uint32_t* path,uint32_t capacity,uint32_t* total) const {
        if (phase_==Straight) {
            const int a=first_.count,b=second_.count;
            if (total) *total=uint32_t(a*(first_.diagonal ? 14 : 10)+b*(second_.diagonal ? 14 : 10));
            const int n=int(std::min(capacity,uint32_t(a+b+1)));
            const int turn=int(start_)+a*first_.step;
            for (int i=0;i<std::min(n,a+1);++i) path[i]=uint32_t(int(start_)+i*first_.step);
            for (int i=a+1;i<n;++i) path[i]=uint32_t(turn+(i-a)*second_.step);
            return a+b+1;
        }
        if (phase_==Found) {
            const auto& node=nodes_[result_];
            if (total) *total=node.cost;
            uint32_t id=result_;
            for (uint32_t i=0;i<std::min(capacity,node.key);++i) {
                path[i]=nodes_[id].cell;
                id=nodes_[id].next;
            }
            return int32_t(node.key);
        }
        if (phase_==Empty) return 0;
        return phase_==Limited ? CFX_NAV_LIMIT : CFX_NAV_BUSY;
    }
};
} // namespace cfx_cpu
