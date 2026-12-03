#pragma once

#include <array>
#include <atomic>
#include <type_traits>

namespace rokae_ros2_control::detail {
    // Single producer, single consumer. Each owns one slot and exchanges it
    // with the middle slot. A new publication may replace an unread frame.
    template <typename Frame>
    class LatestFrame {
        static_assert(std::is_trivially_copyable_v<Frame>);
        static_assert(std::atomic<unsigned>::is_always_lock_free);

    public:
        void publish(const Frame &frame) noexcept {
            slots_[writer_] = frame;
            writer_ = middle_.exchange(writer_ | pending, std::memory_order_acq_rel) & index_mask;
        }

        bool take(Frame &frame) noexcept {
            if (!(middle_.load(std::memory_order_acquire) & pending)) return false;
            reader_ = middle_.exchange(reader_, std::memory_order_acq_rel) & index_mask;
            frame = slots_[reader_];
            return true;
        }

    private:
        static constexpr unsigned pending = 4;
        static constexpr unsigned index_mask = pending - 1;
        std::array<Frame, 3> slots_{};
        std::atomic<unsigned> middle_{1};
        unsigned writer_{2};
        unsigned reader_{0};
    };
}
