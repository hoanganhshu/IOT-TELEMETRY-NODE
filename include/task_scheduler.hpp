#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace iot {

/**
 * @brief Deterministic priority-ordered periodic task scheduler (RTOS tick model).
 *
 * Tracks task execution counts and deadline overruns without dynamic allocation.
 */
template <std::size_t MaxTasks = 8>
class TaskScheduler {
public:
    struct TaskEntry {
        const char* name = "";
        std::uint32_t period_ms = 0;
        std::uint32_t deadline_ms = 0;
        std::uint8_t priority = 0;  // Higher value = higher priority
        std::uint32_t next_run_ms = 0;
        std::uint32_t run_count = 0;
        std::uint32_t overrun_count = 0;
        std::function<std::uint32_t()> callback;  // Returns simulated/measured exec duration (ms)
        bool active = false;
    };

    bool add_task(
        const char* name,
        std::uint32_t period_ms,
        std::uint32_t deadline_ms,
        std::uint8_t priority,
        std::function<std::uint32_t()> callback,
        std::uint32_t start_ms = 0) {
        if (task_count_ >= MaxTasks || period_ms == 0 || !callback) {
            return false;
        }
        tasks_[task_count_] = TaskEntry{
            name, period_ms, deadline_ms, priority, start_ms, 0, 0, std::move(callback), true};
        ++task_count_;
        return true;
    }

    /// Execute all due tasks at `now_ms` in descending priority order.
    std::size_t step(std::uint32_t now_ms) {
        std::array<std::size_t, MaxTasks> order{};
        std::size_t due_count = 0;

        for (std::size_t i = 0; i < task_count_; ++i) {
            if (tasks_[i].active && now_ms >= tasks_[i].next_run_ms) {
                order[due_count++] = i;
            }
        }

        // Insertion sort due tasks by priority descending
        for (std::size_t i = 1; i < due_count; ++i) {
            const std::size_t key = order[i];
            std::size_t j = i;
            while (j > 0 && tasks_[order[j - 1]].priority < tasks_[key].priority) {
                order[j] = order[j - 1];
                --j;
            }
            order[j] = key;
        }

        for (std::size_t i = 0; i < due_count; ++i) {
            auto& t = tasks_[order[i]];
            const std::uint32_t exec_ms = t.callback();
            ++t.run_count;
            if (t.deadline_ms > 0 && exec_ms > t.deadline_ms) {
                ++t.overrun_count;
            }
            t.next_run_ms += t.period_ms;
        }
        return due_count;
    }

    const TaskEntry* find_task(std::size_t idx) const noexcept {
        return idx < task_count_ ? &tasks_[idx] : nullptr;
    }

    std::size_t task_count() const noexcept { return task_count_; }

private:
    std::array<TaskEntry, MaxTasks> tasks_{};
    std::size_t task_count_ = 0;
};

}  // namespace iot
