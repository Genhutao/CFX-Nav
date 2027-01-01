#ifndef CFX_NAV_H
#define CFX_NAV_H

/* C99 ABI. Link the library with C++17 or use the shared library.
 * Cell IDs are row-major (y * width + x). The origin and world transform
 * belong to the caller. No renderer, networking or thread pool required. */
#include <stdint.h>

#if defined(_WIN32) && defined(CFX_NAV_BUILD_DLL)
# define CFX_NAV_API __declspec(dllexport)
#elif defined(_WIN32) && defined(CFX_NAV_USE_DLL)
# define CFX_NAV_API __declspec(dllimport)
#elif defined(__GNUC__) && !defined(_WIN32)
# define CFX_NAV_API __attribute__((visibility("default")))
#else
# define CFX_NAV_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Major in the upper 16 bits, minor and patch in the low two bytes. */
#define CFX_NAV_VERSION 0x00010100u
#define CFX_NAV_NONE UINT32_MAX
typedef struct cfx_nav cfx_nav;
typedef struct cfx_nav_query cfx_nav_query;
typedef struct cfx_nav_point { float x, y; } cfx_nav_point;
typedef struct cfx_nav_edit { uint32_t cell, value; } cfx_nav_edit;
typedef struct cfx_nav_move { uint32_t slot, cell; } cfx_nav_move;
typedef struct cfx_nav_metrics {
    uint32_t version, regions;
    uint64_t ticks;
    double spawned, remaining, arrived;
} cfx_nav_metrics;

enum cfx_nav_flags {
    /* Default: 0 open, nonzero blocked. Diagonals need both side cells open. */
    CFX_NAV_FOUR_WAY = 1,
    /* Weighted mode: 0 blocked, 1..15 cost of entering an open cell. */
    CFX_NAV_TERRAIN = 2,
    /* Independent point-to-point paths only. No shared flow field or crowd.
     * Requires volume_side=0 and goal_count=0 in build. */
    CFX_NAV_QUERY_ONLY = 4
};
enum cfx_nav_result {
    CFX_NAV_MORE = 1,         /* cooperative update is still in progress */
    CFX_NAV_OK = 0,
    CFX_NAV_INVALID = -1,     /* bad argument, cell, range or goal */
    CFX_NAV_NOT_READY = -2,   /* no map yet or requested feature disabled */
    CFX_NAV_NO_ROUTE = -3,    /* injection would have no route */
    CFX_NAV_TRAPPED = -4,     /* edit would remove all space for occupied mass */
    CFX_NAV_NOMEM = -5,
    CFX_NAV_INTERNAL = -6,
    CFX_NAV_BUSY = -7,
    CFX_NAV_LIMIT = -8,        /* scratch node limit reached, route unknown */
    CFX_NAV_STALE = -9         /* query belongs to a different map or version */
};

/* Each handle owns its buffers. Independent handles may run concurrently.
 * Synchronize writes against all reads and writes of the same handle.
 * volume_side=0: exact navigation only. 1..64: also enable conservative
 * crowd volumes, split at walls. Larger sides trade spatial detail for speed.
 * Limits: each dimension 1..65535, product <= 16,777,216. */
CFX_NAV_API uint32_t cfx_nav_version(void);
CFX_NAV_API const char* cfx_nav_error(int32_t result);
CFX_NAV_API cfx_nav* cfx_nav_create(uint32_t width, uint32_t height,
                                    uint32_t flags, uint32_t volume_side);
CFX_NAV_API void cfx_nav_destroy(cfx_nav* nav);

/* Build copies all inputs and clears crowd state. stride is bytes per row
 * (0 = width). Multi-source routing chooses the nearest reachable goal.
 * Patch and retarget preserve mass and tick count. Submit edits in one batch.
 * Edits may not close a goal. Failed changes leave the previous map intact.
 * With QUERY_ONLY pass NULL,0 for the goals. The grid stores just one byte
 * per cell. Build, patch, stats and find_path are available. Field views
 * return NULL, next returns NONE and field operations return NOT_READY. */
CFX_NAV_API int32_t cfx_nav_build(cfx_nav* nav, const uint8_t* tiles, uint32_t stride,
                                 const uint32_t* goals, uint32_t goal_count);
CFX_NAV_API int32_t cfx_nav_patch(cfx_nav* nav, const cfx_nav_edit* edits, uint32_t count);
CFX_NAV_API int32_t cfx_nav_retarget(cfx_nav* nav, const uint32_t* goals, uint32_t count);

/* Optional cooperative field build (volume_side=0, no QUERY_ONLY). Reserve
 * at load time, even before the first build, to allocate the front and back
 * grids and input buffers. On an existing map begin_update copies a batch
 * of edits and/or replacement goals. NULL,0 keeps the goals.
 * The final map must have open goals, checked by pump after applying edits.
 * Reads keep seeing the old map until pump returns OK and swaps in the new
 * one. A unit copies or clears up to 8 cells, applies one edit, seeds one goal,
 * visits one cell, advances one span link or skips one empty distance bucket.
 * The budget limits work, not elapsed time.
 * With sufficient reservation, begin, write_tiles and pump allocate no memory.
 * No threads are started. Cancel and errors preserve the last completed map. */
CFX_NAV_API int32_t cfx_nav_reserve_updates(cfx_nav* nav,uint32_t max_edits,uint32_t max_goals);
/* Since 1.1. Start the first map or a full replacement by copying the goals.
 * Then submit exactly width*height tile bytes (same encoding as build) in
 * contiguous row-major chunks, without padding. first is the zero-based cell
 * ID of the next expected byte. Each successful write copies count>0 bytes
 * and returns OK. Invalid chunks do not advance first and may be retried.
 * Until all bytes arrive pump returns NOT_READY and the upload stays open.
 * After the last write, call pump until OK, or cancel_update at any time.
 * Before the first commit no map is visible. A blocked goal aborts the solve. */
CFX_NAV_API int32_t cfx_nav_begin_build(cfx_nav* nav,const uint32_t* goals,uint32_t goal_count);
CFX_NAV_API int32_t cfx_nav_write_tiles(cfx_nav* nav,uint32_t first,const uint8_t* tiles,uint32_t count);
CFX_NAV_API int32_t cfx_nav_begin_update(cfx_nav* nav,const cfx_nav_edit* edits,uint32_t count,
                                        const uint32_t* goals,uint32_t goal_count);
CFX_NAV_API int32_t cfx_nav_pump(cfx_nav* nav,uint32_t work_units);
CFX_NAV_API void cfx_nav_cancel_update(cfx_nav* nav);

/* Exact navigation. Costs are integer units, 10 per straight step and 14
 * per diagonal times the destination terrain value. A goal points to itself.
 * Blocked/out-of-range/unreachable cells return CFX_NAV_NONE. Returned maps
 * are read-only until the next successful build/patch/retarget, completed
 * cooperative update, or destroy.
 * next_batch supports in-place updates of cell IDs, or disjoint buffers. */
CFX_NAV_API const uint32_t* cfx_nav_next_map(const cfx_nav* nav);
CFX_NAV_API const uint32_t* cfx_nav_cost_map(const cfx_nav* nav);
/* Read-only compact map, one byte per cell. dx = code % 3 - 1,
 * dy = code / 3 - 1 (integer division). 4 is stationary or unreachable. */
CFX_NAV_API const uint8_t* cfx_nav_direction_map(const cfx_nav* nav);
/* One direction byte per actor slot, using the same encoding as the map.
 * Initialize the entire output with direction_codes, and refresh it again
 * after a map version change. Between changes, update_codes can scatter
 * just the moves reported by the game. No other slots are touched. The last
 * move wins for a repeated slot. Invalid or inactive cells yield code 4.
 * An out-of-range slot rejects the whole list without changing any codes.
 * Caller-owned input and output arrays must not overlap. */
CFX_NAV_API int32_t cfx_nav_direction_codes(const cfx_nav* nav, const uint32_t* cells,
                                           uint32_t count, uint8_t* codes);
CFX_NAV_API int32_t cfx_nav_update_codes(const cfx_nav* nav, const cfx_nav_move* moves,
                                        uint32_t count, uint8_t* codes, uint32_t slots);
CFX_NAV_API uint32_t cfx_nav_next(const cfx_nav* nav, uint32_t cell);
CFX_NAV_API int32_t cfx_nav_next_batch(const cfx_nav* nav, const uint32_t* cells,
                                      uint32_t count, uint32_t* next);
/* Writes unit vectors, (0,0) at goals and invalid cells. */
CFX_NAV_API int32_t cfx_nav_directions(const cfx_nav* nav, const uint32_t* cells,
                                      uint32_t count, cfx_nav_point* vectors);
/* Returns the full path length including both ends. Writes at most capacity
 * IDs. Pass NULL,0 to size a buffer. Returns 0 if unreachable. */
CFX_NAV_API int32_t cfx_nav_path(const cfx_nav* nav, uint32_t start,
                                uint32_t* cells, uint32_t capacity);

/* Optional A* for an individual destination, without retargeting the shared
 * field. Allocate once for 1..16,777,216 discovered cells. An independent
 * query workspace per caller permits concurrent reads of the same grid.
 * Results use path() length/prefix semantics. Equal-cost routes can differ
 * from the shared field. total_cost is optional and receives CFX_NAV_NONE
 * on error or no route. CFX_NAV_LIMIT means more workspace may be needed.
 * A query holds no map pointer and may be reused with different maps. */
CFX_NAV_API cfx_nav_query* cfx_nav_query_create(uint32_t max_nodes);
CFX_NAV_API void cfx_nav_query_destroy(cfx_nav_query* query);
CFX_NAV_API int32_t cfx_nav_find_path(const cfx_nav* nav,cfx_nav_query* query,
                                      uint32_t start,uint32_t goal,uint32_t* cells,
                                      uint32_t capacity,uint32_t* total_cost);

/* Cooperative version of find_path. A successful begin (or another
 * find_path) replaces any previous search on this workspace. Pump checks
 * up to work_units direct steps or A* vertices. It returns MORE until OK.
 * Then result follows find_path semantics, returning the full length while
 * copying only the requested prefix. It may be read again without searching.
 * A different handle or a changed map returns STALE. Begin again to restart.
 * No map pointer is held. A workspace can be destroyed at any time between
 * calls. A work unit limits algorithmic work, not elapsed time. */
CFX_NAV_API int32_t cfx_nav_query_begin(const cfx_nav* nav,cfx_nav_query* query,
                                       uint32_t start,uint32_t goal);
CFX_NAV_API int32_t cfx_nav_query_pump(const cfx_nav* nav,cfx_nav_query* query,
                                      uint32_t work_units);
CFX_NAV_API int32_t cfx_nav_query_result(const cfx_nav* nav,const cfx_nav_query* query,
                                        uint32_t* cells,uint32_t capacity,uint32_t* total_cost);

/* Optional density model. Mass is shared by the connected volume of a cell.
 * Query positions are visual samples, never persistent agent identities.
 * Spawn and step are allocation-free. Positive total spawned mass <= 1e12.
 * Speed is in unweighted cells per tick (0,1]. Uniform spawn excludes goals.
 * cfx_nav_sample returns the count written, <= min(round(remaining),capacity).
 * The caller owns the output storage. A capacity of zero skips extraction. */
CFX_NAV_API int32_t cfx_nav_spawn(cfx_nav* nav, uint32_t cell, double mass);
CFX_NAV_API int32_t cfx_nav_spawn_uniform(cfx_nav* nav, double mass, uint32_t min_cost);
CFX_NAV_API int32_t cfx_nav_clear(cfx_nav* nav);
/* Relative speed = max(minimum, 1 / (1 + drag * density)).
 * Defaults are 0.075 and 0.25. Ranges: drag [0,100], minimum [0,1].
 * The setting is per handle and survives all map and crowd operations. */
CFX_NAV_API int32_t cfx_nav_congestion(cfx_nav* nav, double drag, double minimum);
CFX_NAV_API int32_t cfx_nav_step(cfx_nav* nav, double speed, uint32_t ticks);
CFX_NAV_API int32_t cfx_nav_sample(const cfx_nav* nav, cfx_nav_point* points, uint32_t capacity);
CFX_NAV_API int32_t cfx_nav_density(const cfx_nav* nav, const uint32_t* cells,
                                   uint32_t count, float* density);
CFX_NAV_API int32_t cfx_nav_stats(const cfx_nav* nav, cfx_nav_metrics* out);

#ifdef __cplusplus
}
#endif
#endif
