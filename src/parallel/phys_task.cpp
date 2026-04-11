// phys_task.cpp — Work-stealing task system (§7.1)
#include <impulse/phys_task.h>

namespace impulse {

TaskSystem::TaskSystem(u32 threadCount, IPhysAllocator& alloc) : workers_(alloc) {
#if defined(PHYS_DETERMINISTIC)
    deterministic_ = true;
    threadCount_ = 1;
#else
    threadCount_ = threadCount > 0 ? threadCount
                                   : static_cast<u32>(std::thread::hardware_concurrency());
    if (threadCount_ == 0) threadCount_ = 1;
    deterministic_ = false;
#endif

    // Launch worker threads (N-1 workers + main thread)
    if (threadCount_ > 1 && !deterministic_) {
        workers_.reserve(threadCount_ - 1);
        for (u32 i = 1; i < threadCount_; ++i) {
            workers_.emplaceBack([this, i]() { workerLoop(i); });
        }
    }
}

TaskSystem::~TaskSystem() {
    running_.store(false, std::memory_order_release);
    for (u32 i = 0; i < workers_.size(); ++i) {
        if (workers_[i].joinable()) {
            workers_[i].join();
        }
    }
}

void TaskSystem::parallelFor(u32 count, TaskFunc func) {
    if (count == 0) return;

    if (deterministic_ || threadCount_ <= 1) {
        // Serial fallback for determinism
        for (u32 i = 0; i < count; ++i) {
            func(i, 0);
        }
        return;
    }

    // Submit as a batch task
    u32 tail = taskTail_.load(std::memory_order_relaxed);
    Task& task = taskQueue_[tail % MAX_PENDING_TASKS];
    task.func = func;
    task.nextIndex.store(0, std::memory_order_relaxed);
    task.endIndex = count;
    task.completedCount.store(0, std::memory_order_relaxed);
    taskTail_.store(tail + 1, std::memory_order_release);

    // Main thread also participates
    while (true) {
        u32 idx = task.nextIndex.fetch_add(1, std::memory_order_relaxed);
        if (idx >= count) break;
        func(idx, 0);
        task.completedCount.fetch_add(1, std::memory_order_relaxed);
    }

    // Wait for all workers to finish
    while (task.completedCount.load(std::memory_order_acquire) < count) {
        // Spin wait
    }
}

void TaskSystem::submit(TaskFunc func) { parallelFor(1, func); }

void TaskSystem::waitAll() {
    // All synchronous in current implementation
}

void TaskSystem::workerLoop(u32 threadIndex) {
    while (running_.load(std::memory_order_acquire)) {
        u32 head = taskHead_.load(std::memory_order_relaxed);
        u32 tail = taskTail_.load(std::memory_order_acquire);

        if (head < tail) {
            Task& task = taskQueue_[head % MAX_PENDING_TASKS];
            u32 idx = task.nextIndex.fetch_add(1, std::memory_order_relaxed);
            if (idx < task.endIndex) {
                task.func(idx, threadIndex);
                task.completedCount.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }
}

}  // namespace impulse
