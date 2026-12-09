#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace iot {

/**
 * @brief Software watchdog supervising multiple RTOS/worker tasks for starvation or hangs.
 */
template <std::size_t MaxTasks = 8>
class Watchdog {
public:
    struct Slot {
        const char* name = "";
        std::uint32_t timeout_ms = 0;
        std::uint32_t last_kick_ms = 0;
        bool registered = false;
        bool timed_out = false;
    };

    int register_task(const char* name, std::uint32_t timeout_ms, std::uint32_t now_ms) {
        if (count_ >= MaxTasks || timeout_ms == 0) {
            return -1;
        }
        const int id = static_cast<int>(count_);
        slots_[count_++] = Slot{name, timeout_ms, now_ms, true, false};
        return id;
    }

    bool kick(int task_id, std::uint32_t now_ms) {
        if (task_id < 0 || static_cast<std::size_t>(task_id) >= count_) {
            return false;
        }
        slots_[task_id].last_kick_ms = now_ms;
        slots_[task_id].timed_out = false;
        return true;
    }

    /// Returns number of tasks currently in timeout state.
    std::size_t check_timeouts(std::uint32_t now_ms) {
        std::size_t expired = 0;
        for (std::size_t i = 0; i < count_; ++i) {
            if (slots_[i].registered && (now_ms - slots_[i].last_kick_ms) > slots_[i].timeout_ms) {
                slots_[i].timed_out = true;
                ++expired;
            }
        }
        return expired;
    }

    bool is_timed_out(int task_id) const {
        if (task_id < 0 || static_cast<std::size_t>(task_id) >= count_) {
            return false;
        }
        return slots_[task_id].timed_out;
    }

private:
    std::array<Slot, MaxTasks> slots_{};
    std::size_t count_ = 0;
};

}  // namespace iot
