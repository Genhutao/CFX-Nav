#pragma once
#include "route_grid.hpp"

namespace cfx_cpu {

// Cooperative rebuild for route-only handles. Queries see the last completed
// tree while the game drives a second grid in fixed work slices. No worker
// thread, timer, or callback is owned by this library.
class RouteUpdate {
    static constexpr uint32_t none=CFX_NAV_NONE;
    static constexpr uint32_t slots=RouteGrid::maxEdge+1;
    RouteGrid back_;
    std::vector<cfx_nav_edit> edits_;
    std::array<uint32_t,slots> heads_{};
    uint32_t copied_=0, edited_=0, seeded_=0, level_=0, live_=0;
    bool busy_=false;

    // The back grid never runs local repair. Borrow its two scratch arrays
    // for a doubly linked Dial queue, one slot per vertex, no stale entries.
    void unlink(uint32_t v) {
        auto& left=back_.position_;
        auto& right=back_.heap_;
        if (left[v]==none) heads_[back_.cost[v]%slots]=right[v];
        else right[left[v]]=right[v];
        if (right[v]!=none) left[right[v]]=left[v];
        --live_;
    }
    void insert(uint32_t v,uint32_t d,uint32_t parent) {
        uint32_t& head=heads_[d%slots];
        back_.cost[v]=d;
        back_.next[v]=parent;
        back_.position_[v]=none;
        back_.heap_[v]=head;
        if (head!=none) back_.position_[head]=v;
        head=v;
        ++live_;
    }
public:
    explicit RouteUpdate(const RouteGrid& front)
        :back_(front.width(),front.height(),front.diagonal()) {
        const auto n=front.size();
        back_.tiles.resize(n); back_.next.resize(n); back_.cost.resize(n);
        back_.direction.resize(n);
        back_.position_.resize(n); back_.heap_.resize(n);
    }
    bool busy() const { return busy_; }
    void cancel() { busy_=false; }
    void reserve(RouteGrid& front,uint32_t edits,uint32_t goals) {
        edits_.reserve(edits);
        back_.goals.reserve(goals);
        front.goals.reserve(goals);
    }
    void begin(const RouteGrid& front,const cfx_nav_edit* edits,uint32_t n,
               const uint32_t* goals,uint32_t count) {
        edits_.clear();
        if (n) edits_.assign(edits,edits+n);
        if (count) back_.goals.assign(goals,goals+count);
        else back_.goals=front.goals;
        copied_=edited_=seeded_=level_=live_=0;
        heads_.fill(none);
        busy_=true;
    }

    int pump(RouteGrid& front,uint32_t budget,bool terrain) {
        const auto n=uint32_t(front.size());
        if (copied_<n) {
            // Contiguous copies are much cheaper than an eight-edge visit.
            const uint32_t amount=uint32_t(std::min<uint64_t>(n-copied_,uint64_t(budget)*8));
            std::copy_n(front.tiles.data()+copied_,amount,back_.tiles.data()+copied_);
            std::fill_n(back_.cost.data()+copied_,amount,none);
            std::fill_n(back_.next.data()+copied_,amount,none);
            std::fill_n(back_.direction.data()+copied_,amount,uint8_t(4));
            copied_+=amount;
            budget-=(amount+7)/8;
            if (copied_<n) return CFX_NAV_MORE;
        }
        while (edited_<edits_.size()) {
            if (!budget) return CFX_NAV_MORE;
            const auto& e=edits_[edited_++];
            back_.tiles[e.cell]=uint8_t(terrain ? e.value : !e.value);
            --budget;
        }
        while (seeded_<back_.goals.size()) {
            if (!budget) return CFX_NAV_MORE;
            const auto g=back_.goals[seeded_++];
            if (!back_.tiles[g]) { cancel(); return CFX_NAV_INVALID; }
            if (back_.cost[g]) insert(g,0,g);
            --budget;
        }
        while (live_) {
            if (!budget) return CFX_NAV_MORE;
            --budget;
            const uint32_t v=heads_[level_%slots];
            if (v==none) { ++level_; continue; }
            unlink(v);
            back_.orient(int(v));
            back_.edges(int(v),[&](int u,uint32_t edge) {
                const uint32_t alt=level_+edge, old=back_.cost[u];
                if (alt<old) {
                    if (old!=none) unlink(uint32_t(u));
                    insert(uint32_t(u),alt,v);
                } else if (alt==old && v<back_.next[u]) back_.next[u]=v;
            });
        }
        front.tiles.swap(back_.tiles);
        front.direction.swap(back_.direction);
        front.goals.swap(back_.goals);
        front.next.swap(back_.next);
        front.cost.swap(back_.cost);
        cancel();
        return CFX_NAV_OK;
    }
};
} // namespace cfx_cpu
