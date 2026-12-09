#pragma once

#include <array>
#include <cstddef>
#include <optional>

namespace iot {

/**
 * @brief Fixed-capacity circular buffer with zero dynamic heap allocation.
 *
 * Designed for deterministic memory usage in RTOS / embedded systems.
 */
template <typename T, std::size_t Capacity>
class RingBuffer {
    static_assert(Capacity > 0, "RingBuffer capacity must be greater than 0");

public:
    constexpr RingBuffer() = default;

    /// Push an item if space is available. Returns false when full.
    bool push(const T& item) {
        if (full()) {
            return false;
        }
        buffer_[head_] = item;
        head_ = advance(head_);
        ++count_;
        return true;
    }

    /// Push an item, overwriting the oldest entry if the buffer is full.
    void push_overwrite(const T& item) {
        if (full()) {
            tail_ = advance(tail_);
            --count_;
        }
        buffer_[head_] = item;
        head_ = advance(head_);
        ++count_;
    }

    /// Pop the oldest item into `out`. Returns false when empty.
    bool pop(T& out) {
        if (empty()) {
            return false;
        }
        out = buffer_[tail_];
        tail_ = advance(tail_);
        --count_;
        return true;
    }

    /// Peek at the oldest item without removing it.
    std::optional<T> peek() const {
        if (empty()) {
            return std::nullopt;
        }
        return buffer_[tail_];
    }

    void clear() {
        head_ = 0;
        tail_ = 0;
        count_ = 0;
    }

    constexpr std::size_t capacity() const noexcept { return Capacity; }
    std::size_t size() const noexcept { return count_; }
    bool empty() const noexcept { return count_ == 0; }
    bool full() const noexcept { return count_ == Capacity; }

private:
    static constexpr std::size_t advance(std::size_t idx) noexcept {
        return (idx + 1) % Capacity;
    }

    std::array<T, Capacity> buffer_{};
    std::size_t head_ = 0;
    std::size_t tail_ = 0;
    std::size_t count_ = 0;
};

}  // namespace iot
