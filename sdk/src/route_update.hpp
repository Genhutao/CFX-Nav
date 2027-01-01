#pragma once
#include "route_grid.hpp"

namespace cfx_cpu {

// Cooperative rebuild for route-only handles. Queries see the last completed
// tree while the game drives a second grid in fixed work slices. No worker
// thread, timer, or callback is owned by this library.
class RouteUpdate {
    RouteGrid back_;
    RouteGrid::Solver solver_;
    std::vector<cfx_nav_edit> edits_;
    uint32_t copied_=0, edited_=0;
    bool busy_=false, receiving_=false;
public:
    explicit RouteUpdate(RouteGrid& front)
        :back_(front.width(),front.height(),front.diagonal()) {
        const auto n=front.size();
        // When loading the first map the empty front will become the next
        // back grid. Prepare its storage now. It has no published goals.
        if (!front.ready()) {
            front.tiles.resize(n); front.next.resize(n); front.cost.resize(n);
            front.direction.resize(n);
            front.heap_.reserve(n);
        }
        back_.tiles.resize(n); back_.next.resize(n); back_.cost.resize(n);
        back_.direction.resize(n);
        back_.heap_.resize(n);
    }
    bool busy() const { return busy_; }
    void cancel() { busy_=receiving_=false; }
    void reserve(RouteGrid& front,uint32_t edits,uint32_t goals) {
        edits_.reserve(edits);
        back_.goals.reserve(goals);
        front.goals.reserve(goals);
    }
    void begin(const RouteGrid& front,const cfx_nav_edit* edits,uint32_t n,
               const uint32_t* goals,uint32_t count,bool terrain,bool upload=false) {
        edits_.clear();
        if (n) edits_.assign(edits,edits+n);
        if (count) back_.goals.assign(goals,goals+count);
        else back_.goals=front.goals;
        copied_=edited_=0;
        solver_.start(back_,terrain);
        receiving_=upload;
        busy_=true;
    }

    int write(uint32_t first,const uint8_t* src,uint32_t count,bool terrain) {
        if (!receiving_) return CFX_NAV_NOT_READY;
        const auto n=uint32_t(back_.size());
        if (first!=copied_ || count>n-copied_ ||
            !back_.writeTiles(first,src,count,terrain)) return CFX_NAV_INVALID;
        std::fill_n(back_.cost.data()+first,count,uint32_t(CFX_NAV_NONE));
        copied_+=count;
        if (copied_==n) receiving_=false;
        return CFX_NAV_OK;
    }

    int pump(RouteGrid& front,uint32_t budget,bool terrain) {
        if (receiving_) return CFX_NAV_NOT_READY;
        const auto n=uint32_t(front.size());
        if (copied_<n) {
            // Contiguous copies are much cheaper than an eight-edge visit.
            const uint32_t amount=uint32_t(std::min<uint64_t>(n-copied_,uint64_t(budget)*8));
            std::copy_n(front.tiles.data()+copied_,amount,back_.tiles.data()+copied_);
            std::fill_n(back_.cost.data()+copied_,amount,uint32_t(CFX_NAV_NONE));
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
        const int rc=solver_.pump(back_,budget);
        if (rc==CFX_NAV_MORE) return rc;
        if (rc!=CFX_NAV_OK) { cancel(); return rc; }
        front.heap_.clear(); // cached topology belongs to the old map
        front.spanSolved_=back_.spanSolved_;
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
