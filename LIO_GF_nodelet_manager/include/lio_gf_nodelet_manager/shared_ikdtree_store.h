#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <typeinfo>
#include <unordered_map>
#include <vector>
#include <cstdint>

#include <ros/time.h>

namespace lio_gf_nodelet_manager
{
    // Immutable (once published) map snapshot that is partitioned into cubic blocks of points.
    // Blocks are shared between consecutive snapshots: building the next snapshot copies only the
    // block table (one shared_ptr per block) and replaces the blocks that changed, so unchanged
    // parts of the map are neither copied nor flattened again.
    // Header-only and C++14 compatible. PointT needs members x, y, z.
    template <typename PointT>
    class BlockedMapSnapshot
    {
    public:
        using Key = std::array<int32_t, 3>;
        using Block = std::vector<PointT>;
        struct KeyHash
        {
            size_t operator()(const Key &k) const
            {
                size_t h = static_cast<size_t>(static_cast<uint32_t>(k[0])) * 73856093u;
                h ^= static_cast<size_t>(static_cast<uint32_t>(k[1])) * 19349663u;
                h ^= static_cast<size_t>(static_cast<uint32_t>(k[2])) * 83492791u;
                return h;
            }
        };
        using BlockMap = std::unordered_map<Key, std::shared_ptr<const Block>, KeyHash>;

        explicit BlockedMapSnapshot(float block_size) : block_size_(block_size) {}

        float blockSize() const { return block_size_; }
        size_t size() const { return total_points_; }
        const BlockMap &blocks() const { return blocks_; }

        Key keyOf(float x, float y, float z) const
        {
            return Key{{static_cast<int32_t>(std::floor(x / block_size_)),
                        static_cast<int32_t>(std::floor(y / block_size_)),
                        static_cast<int32_t>(std::floor(z / block_size_))}};
        }
        Key keyOf(const PointT &p) const { return keyOf(p.x, p.y, p.z); }

        // Replaces (or, for an empty/null block, removes) a block. Only valid before publishing.
        void setBlock(const Key &key, std::shared_ptr<const Block> block)
        {
            auto it = blocks_.find(key);
            if (it != blocks_.end())
            {
                total_points_ -= it->second->size();
                if (!block || block->empty())
                {
                    blocks_.erase(it);
                    return;
                }
                total_points_ += block->size();
                it->second = std::move(block);
                return;
            }
            if (!block || block->empty())
                return;
            total_points_ += block->size();
            blocks_.emplace(key, std::move(block));
        }

        // Calls f(point) for every point inside the closed box [min, max]; only blocks overlapping the box are visited.
        template <typename F>
        void forEachPointInBox(const float *box_min, const float *box_max, F &&f) const
        {
            const Key kmin = keyOf(box_min[0], box_min[1], box_min[2]);
            const Key kmax = keyOf(box_max[0], box_max[1], box_max[2]);
            const int64_t n_cells = static_cast<int64_t>(kmax[0] - kmin[0] + 1) * (kmax[1] - kmin[1] + 1) * (kmax[2] - kmin[2] + 1);
            const auto visit = [&](const Block &blk)
            {
                for (const auto &p : blk)
                {
                    if (p.x >= box_min[0] && p.x <= box_max[0] && p.y >= box_min[1] && p.y <= box_max[1] && p.z >= box_min[2] && p.z <= box_max[2])
                        f(p);
                }
            };
            if (n_cells > static_cast<int64_t>(blocks_.size()))
            {
                // box covers more cells than there are blocks: iterate the blocks instead
                for (const auto &kv : blocks_)
                {
                    const Key &k = kv.first;
                    if (k[0] < kmin[0] || k[0] > kmax[0] || k[1] < kmin[1] || k[1] > kmax[1] || k[2] < kmin[2] || k[2] > kmax[2])
                        continue;
                    visit(*kv.second);
                }
                return;
            }
            for (int32_t i = kmin[0]; i <= kmax[0]; ++i)
                for (int32_t j = kmin[1]; j <= kmax[1]; ++j)
                    for (int32_t k = kmin[2]; k <= kmax[2]; ++k)
                    {
                        const auto it = blocks_.find(Key{{i, j, k}});
                        if (it != blocks_.end())
                            visit(*it->second);
                    }
        }

        // Calls f(point) for every point of the map.
        template <typename F>
        void forEachPoint(F &&f) const
        {
            for (const auto &kv : blocks_)
                for (const auto &p : *kv.second)
                    f(p);
        }

    private:
        float block_size_;
        size_t total_points_ = 0;
        BlockMap blocks_;
    };

    // Data container passed by value between lio and gf nodelet.
    // Holds immutable snapshot payload and metadata.
    struct SharedIKDTreeHandle
    {
        // Type-erased pointer to immutable snapshot payload.
        std::shared_ptr<void> snapshot_payload;
        uint64_t version = 0;
        uint64_t point_count = 0;
        ros::Time stamp;
        std::string frame_id;
        std::string payload_type; // typeid(PayloadT).name(), for checking
    };

    class SharedIKDTree
    {
    public:
        // Returns the single process-wide instance.
        // Both nodelets call this to reach the same tree
        static SharedIKDTree &instance() // returns global
        {
            static SharedIKDTree tree;
            return tree;
        }

        template <typename PayloadT>

        // Called by the owning nodelet to register/update a snapshot payload.
        // Converts shared_ptr<PayloadT> to shared_ptr<void>, preserving the ref-count,
        // then stores it together with metadata and a monotonically increasing version.
        // Locks meta_mutex_ so a concurrent snapshot() sees a consistent handle.
        void publish(const std::shared_ptr<PayloadT> &payload_ptr, const ros::Time &stamp, const std::string &frame_id, uint64_t point_count = 0)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            handle_.snapshot_payload = payload_ptr;
            ++handle_.version;
            handle_.point_count = point_count;
            handle_.stamp = stamp;
            handle_.frame_id = frame_id;
            handle_.payload_type = typeid(PayloadT).name();
        }

        // Called by consumer nodelets to obtain a copy of the current handle.
        // Copying shared_ptr<void> increments the ref-count, so the snapshot stays
        // alive even if the owning nodelet updates to newer versions.
        // Locks meta_mutex_ to ensure the returned handle is self-consistent.
        // Calling this also registers demand: the producer builds snapshots only while a consumer asks for them.
        SharedIKDTreeHandle snapshot() const
        {
            last_request_ns_.store(nowNs(), std::memory_order_relaxed);
            std::lock_guard<std::mutex> lock(mutex_);
            return handle_;
        }

        // True if a consumer called snapshot() within the last timeout_s seconds (wall clock).
        bool hasRecentConsumer(double timeout_s) const
        {
            const int64_t last = last_request_ns_.load(std::memory_order_relaxed);
            return last != 0 && (nowNs() - last) <= static_cast<int64_t>(timeout_s * 1e9);
        }

        template <typename PayloadT>
        // Casts the type-erased snapshot_payload back to shared_ptr<PayloadT>.
        // Safe only when PayloadT matches the type originally passed to publish().
        // no runtime check performed. Use handle.payload_type to verify if needed
        static std::shared_ptr<PayloadT> castPayload(const SharedIKDTreeHandle &handle)
        {
            return std::static_pointer_cast<PayloadT>(handle.snapshot_payload);
        }

    private:
        SharedIKDTree() = default;

        static int64_t nowNs()
        {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }

        mutable std::atomic<int64_t> last_request_ns_{0}; // steady-clock time of the last snapshot() call, 0 = never
        mutable std::mutex mutex_; // guards handle_ struct only, not tree contents
        SharedIKDTreeHandle handle_;
    };

    // Backward-compatible alias used by existing code paths.
    using SharedIKDTreeStore = SharedIKDTree;
} // namespace lio_gf_nodelet_manager
