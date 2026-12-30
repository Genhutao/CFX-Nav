#ifndef CFX_EXAMPLE_BATCH_JOBS_HPP
#define CFX_EXAMPLE_BATCH_JOBS_HPP

#include "cfx_nav.h"
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace cfx_example {

// Optional host-side dispatcher for applications without an existing job
// system. Construct once, outside the frame loop. Supply one caller at a
// time and keep the map read-only until that call returns. The caller is
// one of the workers. A thread waking late can skip a finished generation.
class BatchJobs {
    enum class Op { Codes, Next, Directions };
    struct Batch {
        Op op;
        const cfx_nav* grid;
        const uint32_t* cells;
        uint32_t count;
        void* out;

        int32_t range(uint32_t first, uint32_t size) const {
            // Avoid arithmetic on null pointers in an empty batch.
            const auto* ids = first ? cells + first : cells;
            if (op == Op::Codes) {
                auto* dst = static_cast<uint8_t*>(out);
                return cfx_nav_direction_codes(grid, ids, size, first ? dst + first : dst);
            }
            if (op == Op::Next) {
                auto* dst = static_cast<uint32_t*>(out);
                return cfx_nav_next_batch(grid, ids, size, first ? dst + first : dst);
            }
            auto* dst = static_cast<cfx_nav_point*>(out);
            return cfx_nav_directions(grid, ids, size, first ? dst + first : dst);
        }
    };
    const uint32_t chunk_;
    std::mutex mutex_;
    std::condition_variable wake_, done_;
    std::vector<std::thread> threads_;
    uint64_t epoch_ = 0;
    unsigned active_ = 0;
    bool quit_ = false;
    Batch batch_{};
    std::atomic<int32_t> error_{CFX_NAV_OK};
    alignas(64) std::atomic<uint64_t> cursor_{0};

    void take(const Batch& job) {
        for (;;) {
            const auto start = cursor_.fetch_add(chunk_, std::memory_order_relaxed);
            if (start >= job.count) return;
            const auto first = uint32_t(start);
            const auto len = (std::min)(chunk_, job.count - first);
            const auto rc = job.range(first, len);
            if (rc != CFX_NAV_OK) {
                error_.store(rc, std::memory_order_relaxed);
                return;
            }
        }
    }

    void worker() {
        uint64_t observed = 0;
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            wake_.wait(lock, [&] { return quit_ || epoch_ != observed; });
            if (quit_) return;
            observed = epoch_;
            if (cursor_.load(std::memory_order_relaxed) >= batch_.count) continue;
            ++active_;
            lock.unlock();
            take(batch_);
            lock.lock();
            if (!--active_) done_.notify_one();
        }
    }

    int32_t submit(const Batch& job) {
        if (!job.grid || (job.count && (!job.cells || !job.out))) return CFX_NAV_INVALID;
        if (threads_.empty() || job.count <= chunk_) return job.range(0, job.count);
        if (!cfx_nav_direction_map(job.grid)) return CFX_NAV_NOT_READY;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            batch_ = job;
            cursor_.store(0, std::memory_order_relaxed);
            error_.store(CFX_NAV_OK, std::memory_order_relaxed);
            ++epoch_;
        }
        wake_.notify_all();
        take(job);
        std::unique_lock<std::mutex> lock(mutex_);
        done_.wait(lock, [&] { return active_ == 0; });
        // Even an unexpected failure must not leave chunks claimable after
        // the caller has released its buffers.
        batch_.count = 0;
        return error_.load(std::memory_order_relaxed);
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            quit_ = true;
        }
        wake_.notify_all();
        for (auto& t : threads_) t.join();
    }

public:
    explicit BatchJobs(unsigned workers, uint32_t chunk = 16384) : chunk_(chunk) {
        if (!workers || !chunk) throw std::invalid_argument("workers and chunk must be positive");
        try {
            for (unsigned i = 1; i < workers; ++i) threads_.emplace_back(&BatchJobs::worker, this);
        } catch (...) {
            stop();
            throw;
        }
    }
    ~BatchJobs() { stop(); }
    BatchJobs(const BatchJobs&) = delete;
    BatchJobs& operator=(const BatchJobs&) = delete;

    int32_t codes(const cfx_nav* grid, const uint32_t* cells, uint32_t n, uint8_t* out) {
        return submit({Op::Codes, grid, cells, n, out});
    }
    int32_t next(const cfx_nav* grid, const uint32_t* cells, uint32_t n, uint32_t* out) {
        return submit({Op::Next, grid, cells, n, out});
    }
    int32_t directions(const cfx_nav* grid, const uint32_t* cells, uint32_t n, cfx_nav_point* out) {
        return submit({Op::Directions, grid, cells, n, out});
    }
};

} // namespace cfx_example
#endif
