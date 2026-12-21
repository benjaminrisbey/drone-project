// A fixed-size queue for exactly one producer and one consumer, such as an interrupt handler
// filling it with received bytes while the main loop empties it. Neither side ever waits or
// disables interrupts: each index is written by one side only, and the atomics make sure the
// other side sees a slot's data before it sees the index that hands the slot over.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <span>

namespace proto {

// `Capacity` must be a power of two; the queue holds up to Capacity - 1 items.
template <typename T, std::size_t Capacity> class RingBuffer {
    static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                  "Capacity must be a power of two");
    // "Neither side ever waits" needs indexes the chip changes in one step. Where it can't, the
    // compiler's library would use a lock, and an interrupt handler that waited for one held by
    // the code it interrupted would wait for ever.
    static_assert(std::atomic<std::size_t>::is_always_lock_free,
                  "the indexes must be atomic without a lock");

public:
    // Producer side. Returns false, and drops the item, when the queue is full.
    bool push(const T& item) noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = (head + 1) & kMask;
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        items_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    // Consumer side. Returns false when the queue is empty.
    bool pop(T& item) noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        item = items_[tail];
        tail_.store((tail + 1) & kMask, std::memory_order_release);
        return true;
    }

    // Producer side: queues as many of `items` as fit, and returns how many that was.
    std::size_t push(std::span<const T> items) noexcept {
        std::size_t count = 0;
        for (const T& item : items) {
            if (!push(item)) {
                break;
            }
            ++count;
        }
        return count;
    }

    [[nodiscard]] bool empty() const noexcept {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }

    // How many items are queued. Exact for the side that calls it, a snapshot for the other.
    [[nodiscard]] std::size_t size() const noexcept {
        return (head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire)) &
               kMask;
    }

    [[nodiscard]] static constexpr std::size_t capacity() noexcept {
        return Capacity - 1;
    }

private:
    static constexpr std::size_t kMask = Capacity - 1;
    std::array<T, Capacity> items_{};
    std::atomic<std::size_t> head_{0}; // the next slot to write: only the producer changes it
    std::atomic<std::size_t> tail_{0}; // the next slot to read: only the consumer changes it
};

} // namespace proto
