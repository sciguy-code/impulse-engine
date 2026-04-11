#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_dynamics.h — Rigid body state, integration, sleep system (§5)         ║
// ║  SOA layout for cache coherence. Symplectic Euler integration.              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_geometry.h>
#include <impulse/phys_shapes.h>

namespace impulse {

// ── Body Descriptor (creation) ───────────────────────────────────────────────

struct BodyDesc {
    Vec3 position = Vec3::zero();
    Quaternion orientation = Quaternion::identity();
    Vec3 linearVelocity = Vec3::zero();
    Vec3 angularVelocity = Vec3::zero();
    BodyType type = BodyType::Dynamic;
    f32 linearDamping = 0.01f;
    f32 angularDamping = 0.05f;
    f32 gravityScale = 1.0f;
    bool allowSleep = true;
    u32 collisionLayer = 1;
    u32 collisionMask = ~0u;
    void* userData = nullptr;
};

// ── Body State (SOA layout) (§5.1) ──────────────────────────────────────────

struct BodyState {
    // Each array is 64-byte aligned for cache line coherence
    PhysArray<Vec3> position;
    PhysArray<Quaternion> orientation;
    PhysArray<Vec3> linearVelocity;
    PhysArray<Vec3> angularVelocity;
    PhysArray<Vec3> force;
    PhysArray<Vec3> torque;
    PhysArray<f32> invMass;
    PhysArray<Mat33> invInertiaLocal;  // Local-space inverse inertia
    PhysArray<Mat33> invInertiaWorld;  // World-space inverse inertia (cached)

    // Metadata
    PhysArray<BodyType> bodyType;
    PhysArray<f32> linearDamping;
    PhysArray<f32> angularDamping;
    PhysArray<f32> gravityScale;

    // Sleep state
    PhysArray<f32> sleepEnergy;
    PhysArray<i32> sleepFrames;
    PhysArray<bool> isSleeping;
    PhysArray<bool> allowSleep;

    // Shape and broadphase linkage
    PhysArray<ShapeId> shapeId;
    PhysArray<ProxyId> proxyId;
    PhysArray<u32> islandId;

    // Handle management
    PhysArray<u16> generation;
    PhysArray<bool> active;
    PhysArray<void*> userData;

    u32 count = 0;
    u32 capacity = 0;

    void init(u32 maxBodies, IPhysAllocator& alloc);
    [[nodiscard]] u32 add(const BodyDesc& desc);
    void remove(u32 index);
};

// ── Integration (§5.2) ──────────────────────────────────────────────────────

/// Apply symplectic Euler integration to all active bodies.
/// velocity += force * invMass * dt
/// omega += I_inv * (torque - omega x (I * omega)) * dt (gyroscopic term)
/// position += velocity * dt
/// quaternion += 0.5 * [omega, 0] * q * dt, then normalise
void integrateVelocities(BodyState& state, Vec3 gravity, f32 dt);
void integratePositions(BodyState& state, f32 dt);

/// Apply velocity damping (exponential decay).
void applyDamping(BodyState& state, f32 dt);

/// Update world-space inverse inertia from local + orientation.
void updateWorldInertia(BodyState& state);

// ── Sleep System (§5.3) ─────────────────────────────────────────────────────

/// Update sleep state based on kinetic energy.
void updateSleepState(BodyState& state);

/// Wake up all bodies in an island.
void wakeIsland(BodyState& state, const u32* bodyIndices, u32 count);

// ── Mass Properties (§5.5) ──────────────────────────────────────────────────

/// Set mass properties for a body from its attached shape.
void computeBodyMassProperties(BodyState& state, u32 bodyIndex, const ShapeDesc& shape);

}  // namespace impulse
