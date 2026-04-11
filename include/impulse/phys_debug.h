#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_debug.h — Debug drawing, profiling, and statistics (§11)              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_geometry.h>

#include <atomic>

namespace impulse {

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  IPhysDebugDraw — Pluggable debug rendering interface (§11.1)               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class IPhysDebugDraw {
public:
    virtual ~IPhysDebugDraw() = default;

    virtual void drawLine(Vec3 from, Vec3 to, Color color) = 0;
    virtual void drawSphere(Vec3 center, f32 radius, Color color) = 0;
    virtual void drawAABB(const AABB3& aabb, Color color) = 0;
    virtual void drawArrow(Vec3 from, Vec3 to, Color color) = 0;
    virtual void drawText(Vec3 worldPos, const char* text) = 0;
};

// ── Null debug draw (headless mode) ──────────────────────────────────────────

class NullDebugDraw final : public IPhysDebugDraw {
public:
    void drawLine(Vec3, Vec3, Color) override {}
    void drawSphere(Vec3, f32, Color) override {}
    void drawAABB(const AABB3&, Color) override {}
    void drawArrow(Vec3, Vec3, Color) override {}
    void drawText(Vec3, const char*) override {}

    static NullDebugDraw& instance() {
        static NullDebugDraw inst;
        return inst;
    }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Profiler — Lock-free ring buffer of timed spans (§11.2)                    ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct ProfileSpan {
    const char* name;
    u64 startNs;
    u64 endNs;
    u32 threadId;
};

class PhysProfiler {
public:
    static constexpr u32 MAX_SPANS = 4096;

    static PhysProfiler& instance() {
        static PhysProfiler inst;
        return inst;
    }

    void beginSpan(const char* name);
    void endSpan();

    /// Export as Chrome trace JSON (chrome://tracing format).
    void exportChromeTrace(const char* filename) const;

    /// Clear all recorded spans.
    void clear();

    [[nodiscard]] u32 spanCount() const;

private:
    PhysProfiler() = default;

    ProfileSpan spans_[MAX_SPANS];
    std::atomic<u32> writeIndex_{0};
};

// ── Profiler Macros ──────────────────────────────────────────────────────────

#if !defined(PHYS_DISABLE_PROFILING)
    #define PHYS_PROFILE_BEGIN(name) ::impulse::PhysProfiler::instance().beginSpan(name)
    #define PHYS_PROFILE_END() ::impulse::PhysProfiler::instance().endSpan()

    struct PhysScopedProfile {
        explicit PhysScopedProfile(const char* name) { PHYS_PROFILE_BEGIN(name); }
        ~PhysScopedProfile() { PHYS_PROFILE_END(); }
    };
    #define PHYS_PROFILE_SCOPE(name) ::impulse::PhysScopedProfile _phys_prof_##__LINE__(name)
#else
    #define PHYS_PROFILE_BEGIN(name) ((void)0)
    #define PHYS_PROFILE_END() ((void)0)
    #define PHYS_PROFILE_SCOPE(name) ((void)0)
#endif

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Per-Frame Statistics (§11.2)                                               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct PhysStats {
    u32 bodyCount = 0;
    u32 activeBodyCount = 0;
    u32 contactCount = 0;
    u32 islandCount = 0;
    u32 solverIterations = 0;
    u32 sleepingBodies = 0;

    f32 broadphaseMs = 0.0f;
    f32 narrowphaseMs = 0.0f;
    f32 solverMs = 0.0f;
    f32 integrationMs = 0.0f;
    f32 totalStepMs = 0.0f;

    // Memory
    u32 arenaUsedBytes = 0;
    u32 arenaCapacityBytes = 0;
};

}  // namespace impulse
