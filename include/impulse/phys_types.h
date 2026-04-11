#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_types.h — Core type definitions, handles, and constants               ║
// ║  Part of the Impulse Physics Engine                                         ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_platform.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace impulse {

// ── Scalar Type Aliases (§1.1) ───────────────────────────────────────────────
// No implicit narrowing. Explicit widths everywhere.

using f32 = float;
using f64 = double;
using i8 = std::int8_t;
using i16 = std::int16_t;
using i32 = std::int32_t;
using i64 = std::int64_t;
using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using usize = std::size_t;

// ── Epsilon Constants (§1.1) ─────────────────────────────────────────────────

inline constexpr f32 PHYS_EPS = 1e-6f;
inline constexpr f32 PHYS_EPS_SQ = PHYS_EPS * PHYS_EPS;
inline constexpr f32 PHYS_LARGE = 1e18f;
inline constexpr f32 PHYS_PI = 3.14159265358979323846f;
inline constexpr f32 PHYS_TWO_PI = 2.0f * PHYS_PI;
inline constexpr f32 PHYS_HALF_PI = 0.5f * PHYS_PI;
inline constexpr f32 PHYS_INV_PI = 1.0f / PHYS_PI;
inline constexpr f32 PHYS_DEG_TO_RAD = PHYS_PI / 180.0f;
inline constexpr f32 PHYS_RAD_TO_DEG = 180.0f / PHYS_PI;

// ── Solver Constants (§4) ────────────────────────────────────────────────────

inline constexpr i32 PHYS_DEFAULT_VELOCITY_ITERS = 10;
inline constexpr i32 PHYS_DEFAULT_POSITION_ITERS = 3;
inline constexpr f32 PHYS_DEFAULT_SUBSTEP_DT = 1.0f / 240.0f;
inline constexpr f32 PHYS_BAUMGARTE_BETA = 0.2f;
inline constexpr f32 PHYS_BAUMGARTE_POS_BETA = 0.2f;
inline constexpr f32 PHYS_SLOP = 0.005f;
inline constexpr f32 PHYS_MAX_CORRECTION = 0.2f;
inline constexpr f32 PHYS_MAX_LINEAR_VELOCITY = 500.0f;
inline constexpr f32 PHYS_MAX_ANGULAR_VELOCITY = 100.0f;

// ── Sleep Constants (§5.3) ───────────────────────────────────────────────────

inline constexpr f32 PHYS_SLEEP_ENERGY_THRESHOLD = 0.01f;
inline constexpr i32 PHYS_SLEEP_FRAMES_REQUIRED = 60;

// ── GJK/EPA Constants (§3) ──────────────────────────────────────────────────

inline constexpr i32 PHYS_GJK_MAX_ITERS = 64;
inline constexpr i32 PHYS_EPA_MAX_ITERS = 64;
inline constexpr i32 PHYS_EPA_MAX_FACES = 256;
inline constexpr i32 PHYS_MANIFOLD_MAX_POINTS = 4;

// ── Handle Types (§5.1) ─────────────────────────────────────────────────────
// 20-bit index + 12-bit generation = 32 bits
// Supports 1M simultaneous objects, 4096 reuses before wrap

namespace detail {

/// Generic handle with index + generation packing.
struct HandleBase {
    u32 value;

    static constexpr u32 INDEX_BITS = 20;
    static constexpr u32 GEN_BITS = 12;
    static constexpr u32 INDEX_MASK = (1u << INDEX_BITS) - 1u;
    static constexpr u32 GEN_MASK = (1u << GEN_BITS) - 1u;
    static constexpr u32 MAX_INDEX = INDEX_MASK;
    static constexpr u32 MAX_GENERATION = GEN_MASK;
    static constexpr u32 INVALID_VALUE = ~0u;

    [[nodiscard]] constexpr u32 index() const { return value & INDEX_MASK; }
    [[nodiscard]] constexpr u32 generation() const { return (value >> INDEX_BITS) & GEN_MASK; }
    [[nodiscard]] constexpr bool isValid() const { return value != INVALID_VALUE; }

    [[nodiscard]] static constexpr HandleBase make(u32 idx, u32 gen) {
        return {(idx & INDEX_MASK) | ((gen & GEN_MASK) << INDEX_BITS)};
    }

    [[nodiscard]] static constexpr HandleBase invalid() { return {INVALID_VALUE}; }

    constexpr bool operator==(HandleBase other) const { return value == other.value; }
    constexpr bool operator!=(HandleBase other) const { return value != other.value; }
    constexpr bool operator<(HandleBase other) const { return value < other.value; }
};

}  // namespace detail

/// Handle to a rigid body in the physics world.
struct BodyId : detail::HandleBase {
    [[nodiscard]] static constexpr BodyId make(u32 idx, u32 gen) {
        return BodyId{detail::HandleBase::make(idx, gen)};
    }
    [[nodiscard]] static constexpr BodyId invalid() {
        return BodyId{detail::HandleBase::invalid()};
    }
};

/// Handle to a collision shape.
struct ShapeId : detail::HandleBase {
    [[nodiscard]] static constexpr ShapeId make(u32 idx, u32 gen) {
        return ShapeId{detail::HandleBase::make(idx, gen)};
    }
    [[nodiscard]] static constexpr ShapeId invalid() {
        return ShapeId{detail::HandleBase::invalid()};
    }
};

/// Handle to a joint constraint.
struct JointId : detail::HandleBase {
    [[nodiscard]] static constexpr JointId make(u32 idx, u32 gen) {
        return JointId{detail::HandleBase::make(idx, gen)};
    }
    [[nodiscard]] static constexpr JointId invalid() {
        return JointId{detail::HandleBase::invalid()};
    }
};

/// Handle to a broadphase proxy.
struct ProxyId : detail::HandleBase {
    [[nodiscard]] static constexpr ProxyId make(u32 idx, u32 gen) {
        return ProxyId{detail::HandleBase::make(idx, gen)};
    }
    [[nodiscard]] static constexpr ProxyId invalid() {
        return ProxyId{detail::HandleBase::invalid()};
    }
};

// ── Body Type (§5.4) ────────────────────────────────────────────────────────

enum class BodyType : u8 {
    Static = 0,     // Infinite mass, never integrated
    Kinematic = 1,  // Infinite mass to solver, velocity-driven
    Dynamic = 2,    // Finite mass, fully simulated
    Sensor = 3,     // Trigger volume, no solver interaction
};

// ── Shape Type (§3.4) ────────────────────────────────────────────────────────

enum class ShapeType : u8 {
    Sphere = 0,
    Capsule = 1,
    Box = 2,
    ConvexHull = 3,
    TriangleMesh = 4,
    HeightField = 5,
    Compound = 6,
    Count = 7,
};

// ── Joint Type (§6) ─────────────────────────────────────────────────────────

enum class JointType : u8 {
    Fixed = 0,
    BallAndSocket = 1,
    Hinge = 2,
    Slider = 3,
    Cone = 4,
    Distance = 5,
    Pulley = 6,
    Gear = 7,
    Motor = 8,
    Count = 9,
};

// ── Contact Feature ──────────────────────────────────────────────────────────

struct ContactFeature {
    u8 indexA;    // Feature index on shape A
    u8 indexB;    // Feature index on shape B
    u8 typeA;     // Feature type (vertex=0, edge=1, face=2)
    u8 typeB;     // Feature type

    constexpr bool operator==(const ContactFeature& o) const {
        return indexA == o.indexA && indexB == o.indexB && typeA == o.typeA && typeB == o.typeB;
    }
};

// ── Color (Debug Draw) ──────────────────────────────────────────────────────

struct Color {
    f32 r, g, b, a;

    static constexpr Color red() { return {1.0f, 0.0f, 0.0f, 1.0f}; }
    static constexpr Color green() { return {0.0f, 1.0f, 0.0f, 1.0f}; }
    static constexpr Color blue() { return {0.0f, 0.0f, 1.0f, 1.0f}; }
    static constexpr Color yellow() { return {1.0f, 1.0f, 0.0f, 1.0f}; }
    static constexpr Color white() { return {1.0f, 1.0f, 1.0f, 1.0f}; }
    static constexpr Color grey() { return {0.5f, 0.5f, 0.5f, 1.0f}; }
    static constexpr Color cyan() { return {0.0f, 1.0f, 1.0f, 1.0f}; }
    static constexpr Color magenta() { return {1.0f, 0.0f, 1.0f, 1.0f}; }
};

// ── Broadphase Pair ──────────────────────────────────────────────────────────

struct BroadphasePair {
    ProxyId proxyA;
    ProxyId proxyB;

    constexpr bool operator==(const BroadphasePair& o) const {
        return proxyA == o.proxyA && proxyB == o.proxyB;
    }

    constexpr bool operator<(const BroadphasePair& o) const {
        if (proxyA.value != o.proxyA.value) return proxyA.value < o.proxyA.value;
        return proxyB.value < o.proxyB.value;
    }
};

// ── Forward Declarations ─────────────────────────────────────────────────────

struct Vec3;
struct Vec4;
struct Mat33;
struct Mat44;
struct Quaternion;
struct Transform;
struct AABB3;
struct Sphere;
struct Plane;
struct Ray;
struct Segment;
struct Capsule;
struct OBB;

class PhysWorld;
class IPhysAllocator;
class IPhysEventListener;
class IPhysDebugDraw;

}  // namespace impulse
