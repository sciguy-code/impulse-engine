#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_task.h — Work-stealing thread pool (§7.1)                             ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>

#include <atomic>
#include <functional>
#include <thread>

namespace impulse {

using TaskFunc = std::function<void(u32 taskIndex, u32 threadIndex)>;

class TaskSystem {
public:
    /// Create with N-1 worker threads + main thread.
    explicit TaskSystem(u32 threadCount = 0, IPhysAllocator& alloc = PhysMallocAllocator::instance());
    ~TaskSystem();

    TaskSystem(const TaskSystem&) = delete;
    TaskSystem& operator=(const TaskSystem&) = delete;

    /// Submit a parallel-for task. Blocks until all iterations complete.
    void parallelFor(u32 count, TaskFunc func);

    /// Submit a single task.
    void submit(TaskFunc func);

    /// Wait for all submitted tasks to complete.
    void waitAll();

    [[nodiscard]] u32 threadCount() const { return threadCount_; }

    /// Check if deterministic mode disables threading.
    [[nodiscard]] bool isDeterministic() const { return deterministic_; }

private:
    struct Task {
        TaskFunc func;
        std::atomic<u32> nextIndex{0};
        u32 endIndex = 0;
        std::atomic<u32> completedCount{0};
    };

    void workerLoop(u32 threadIndex);

    PhysArray<std::thread> workers_;
    u32 threadCount_ = 0;
    bool deterministic_ = false;
    std::atomic<bool> running_{true};

    // Lock-free task queue (simplified)
    static constexpr u32 MAX_PENDING_TASKS = 256;
    Task taskQueue_[MAX_PENDING_TASKS];
    std::atomic<u32> taskHead_{0};
    std::atomic<u32> taskTail_{0};
};

}  // namespace impulse
