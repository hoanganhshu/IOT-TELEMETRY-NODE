#pragma once

#include <array>
#include <cstddef>

namespace iot {

/**
 * @brief Fixed-window moving average filter with zero dynamic allocation.
 */
template <typename T, std::size_t WindowSize>
class MovingAverageFilter {
    static_assert(WindowSize > 0, "WindowSize must be greater than 0");

public:
    constexpr MovingAverageFilter() = default;

    /// Add a new sample and return the current smoothed average.
    double update(T sample) {
        if (count_ == WindowSize) {
            sum_ -= static_cast<double>(samples_[index_]);
        } else {
            ++count_;
        }

        samples_[index_] = sample;
        sum_ += static_cast<double>(sample);
        index_ = (index_ + 1) % WindowSize;
        return average();
    }

    double average() const noexcept {
        return count_ == 0 ? 0.0 : sum_ / static_cast<double>(count_);
    }

    std::size_t count() const noexcept { return count_; }

    void reset() noexcept {
        samples_.fill(T{});
        index_ = 0;
        count_ = 0;
        sum_ = 0.0;
    }

private:
    std::array<T, WindowSize> samples_{};
    std::size_t index_ = 0;
    std::size_t count_ = 0;
    double sum_ = 0.0;
};

}  // namespace iot
