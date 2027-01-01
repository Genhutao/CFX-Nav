#ifndef CFX_EXAMPLE_HEADING_CACHE_HPP
#define CFX_EXAMPLE_HEADING_CACHE_HPP
#include "cfx_nav.h"
#include <type_traits>
#include <vector>

namespace cfx_example {
// Use this variant when the game already emits (slot,cell) pairs.
// Bind one cache to a live grid. cells[] must contain all current cells,
// including the changes in moves[]. A map swap always uses cells[].
class CodeCache {
    const cfx_nav* grid_;
    std::vector<uint8_t> codes_;
    uint32_t version_ = 0;
    bool valid_ = false;
public:
    CodeCache(const cfx_nav* grid, uint32_t slots) : grid_(grid), codes_(slots) {}
    const std::vector<uint8_t>& codes() const { return codes_; }
    void invalidate() { valid_ = false; }

    int32_t update(const uint32_t* cells, const cfx_nav_move* moves, uint32_t count) {
        cfx_nav_metrics stats{};
        int32_t rc = cfx_nav_stats(grid_, &stats);
        if (rc != CFX_NAV_OK) return rc;
        const auto slots = uint32_t(codes_.size());
        if (!valid_ || stats.version != version_)
            rc = cfx_nav_direction_codes(grid_, cells, slots, codes_.data());
        else
            rc = cfx_nav_update_codes(grid_, moves, count, codes_.data(), slots);
        valid_ = (rc == CFX_NAV_OK);
        version_ = stats.version;
        return rc;
    }
};

// Host-side example for games with stable slots and cell-change events.
// Keep the grid alive for the cache's lifetime. Update between map writes.
// New, recycled, despawned or moved slots must be included in changed[].
// Use CFX_NAV_NONE for empty slots. Each slot costs one float2 in the cache.
class HeadingCache {
    const cfx_nav* grid_;
    std::vector<cfx_nav_point> headings_;
    uint32_t version_ = 0;
    bool valid_ = false;
public:
    HeadingCache(const cfx_nav* grid, uint32_t slots) : grid_(grid), headings_(slots) {}

    const std::vector<cfx_nav_point>& headings() const { return headings_; }
    // Call this if a change list was lost or the host reordered all slots.
    void invalidate() { valid_ = false; }

    // cells[] has one entry per slot. changed[] is a list of slot indices.
    // Duplicate indices are harmless. A new map version forces a full refresh.
    // No allocations here. Read headings() only after a successful update.
    int32_t update(const uint32_t* cells, const uint32_t* changed, uint32_t count) {
        return refresh(cells, changed, count);
    }

    // A movement pass that already emits (slot, cell) pairs can skip the
    // indirect read from cells[] on sparse frames. Keep that array current
    // for full refreshes. For repeated slots, the last move wins.
    int32_t update_moves(const uint32_t* cells, const cfx_nav_move* moves, uint32_t count) {
        return refresh(cells, moves, count);
    }

private:
    static uint32_t slot(uint32_t index) { return index; }
    static uint32_t slot(cfx_nav_move move) { return move.slot; }

    template<class Event>
    int32_t refresh(const uint32_t* cells, const Event* changed, uint32_t count) {
        if ((!cells && !headings_.empty()) || (!changed && count)) return CFX_NAV_INVALID;
        for (uint32_t i=0; i<count; ++i)
            if (slot(changed[i]) >= headings_.size()) return CFX_NAV_INVALID;
        cfx_nav_metrics stats{};
        int32_t rc = cfx_nav_stats(grid_, &stats);
        if (rc != CFX_NAV_OK) return rc;
        if (!valid_ || stats.version != version_ || count >= headings_.size()) {
            rc = cfx_nav_directions(grid_, cells, uint32_t(headings_.size()), headings_.data());
            valid_ = (rc == CFX_NAV_OK);
            version_ = stats.version;
            return rc;
        }
        // Spawning, recycling and streaming actors often change one dense
        // interval of slots. Verify the whole interval before bypassing the
        // temporary buffers; equal endpoints alone don't exclude duplicates.
        if constexpr (std::is_same_v<Event,uint32_t>) {
            if (count>=64 && changed[0]<=headings_.size()-count &&
                changed[count-1]==changed[0]+count-1) {
                uint32_t i=1;
                while (i<count && changed[i]==changed[0]+i) ++i;
                if (i==count) {
                    rc=cfx_nav_directions(grid_,cells+changed[0],count,headings_.data()+changed[0]);
                    if (rc!=CFX_NAV_OK) valid_=false;
                    return rc;
                }
            }
        }
        constexpr uint32_t block = 256;
        uint32_t ids[block];
        cfx_nav_point batch[block];
        while (count) {
            const uint32_t n = count < block ? count : block;
            for (uint32_t j=0; j<n; ++j) {
                if constexpr (std::is_same_v<Event,uint32_t>) ids[j] = cells[changed[j]];
                else ids[j] = changed[j].cell;
            }
            rc = cfx_nav_directions(grid_, ids, n, batch);
            if (rc != CFX_NAV_OK) { valid_ = false; return rc; }
            for (uint32_t j=0; j<n; ++j) headings_[slot(changed[j])] = batch[j];
            changed += n;
            count -= n;
        }
        return CFX_NAV_OK;
    }
};
} // namespace cfx_example
#endif
