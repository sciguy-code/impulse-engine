// phys_debug.cpp — Debug draw & profiler (§11)
#include <impulse/phys_debug.h>
#include <cstdio>
#include <chrono>

namespace impulse {

void PhysProfiler::beginSpan(const char* name) {
    u32 idx = writeIndex_.fetch_add(1, std::memory_order_relaxed) % MAX_SPANS;
    spans_[idx].name = name;
    spans_[idx].startNs = static_cast<u64>(
        std::chrono::high_resolution_clock::now().time_since_epoch().count());
    spans_[idx].endNs = 0;
    spans_[idx].threadId = 0;
}

void PhysProfiler::endSpan() {
    u32 idx = (writeIndex_.load(std::memory_order_relaxed) - 1) % MAX_SPANS;
    spans_[idx].endNs = static_cast<u64>(
        std::chrono::high_resolution_clock::now().time_since_epoch().count());
}

void PhysProfiler::exportChromeTrace(const char* filename) const {
    FILE* f = std::fopen(filename, "w");
    if (!f) return;
    std::fprintf(f, "[");
    u32 count = spanCount();
    for (u32 i = 0; i < count; ++i) {
        if (i > 0) std::fprintf(f, ",");
        std::fprintf(f, R"({"name":"%s","ph":"X","ts":%llu,"dur":%llu,"pid":0,"tid":%u})",
                     spans_[i].name,
                     static_cast<unsigned long long>(spans_[i].startNs / 1000),
                     static_cast<unsigned long long>((spans_[i].endNs - spans_[i].startNs) / 1000),
                     spans_[i].threadId);
    }
    std::fprintf(f, "]");
    std::fclose(f);
}

void PhysProfiler::clear() { writeIndex_.store(0, std::memory_order_relaxed); }

u32 PhysProfiler::spanCount() const {
    u32 w = writeIndex_.load(std::memory_order_relaxed);
    return w < MAX_SPANS ? w : MAX_SPANS;
}

}  // namespace impulse
