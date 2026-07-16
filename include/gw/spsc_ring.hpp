#pragma once

#include <atomic>
#include <array>
#include <cstddef>
#include <optional>

namespace gw {

// Wait-free single-producer / single-consumer ring buffer.
//
// This is the bridge between the real-time control thread and the non-RT
// DDS/UI thread. The RT loop must never block or allocate, so commands come
// in and telemetry goes out exclusively through lock-free queues like this.
// Capacity must be a power of two.
template <typename T, size_t Capacity>
class SpscRing {
    static_assert((Capacity & (Capacity - 1)) == 0,
                  "Capacity must be a power of two");

public:
    // Producer side. Returns false if the ring is full (oldest data kept).
    bool push(const T& value) {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t next = (head + 1) & kMask;
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;  // full
        }
        buffer_[head] = value;
        head_.store(next, std::memory_order_release);
        return true;
    }

    // Consumer side. Returns the oldest value, or nullopt if empty.
    std::optional<T> pop() {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return std::nullopt;  // empty
        }
        T value = buffer_[tail];
        tail_.store((tail + 1) & kMask, std::memory_order_release);
        return value;
    }

    // Consumer convenience: drain to the newest element, discarding stale
    // intermediate ones. Handy when only the latest telemetry matters.
    std::optional<T> popLatest() {
        std::optional<T> latest;
        while (auto v = pop()) latest = v;
        return latest;
    }

private:
    static constexpr size_t kMask = Capacity - 1;
    std::array<T, Capacity> buffer_{};
    std::atomic<size_t> head_{0};  // written by producer
    std::atomic<size_t> tail_{0};  // written by consumer
};

}  // namespace gw
