#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_xpbd.h — Extended Position-Based Dynamics soft body module (§10)      ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_geometry.h>

namespace impulse {

// ── Particle System ──────────────────────────────────────────────────────────

struct XpbdParticleState {
    PhysArray<Vec3> position;
    PhysArray<Vec3> predictedPos;
    PhysArray<Vec3> velocity;
    PhysArray<f32> invMass;
    PhysArray<bool> pinned;  // Pinned particles have invMass=0 and don't move
    u32 count = 0;
};

// ── Constraints ──────────────────────────────────────────────────────────────

struct XpbdDistanceConstraint {
    u32 particleA;
    u32 particleB;
    f32 restLength;
    f32 compliance;  // Inverse stiffness (α = 1/k)
    f32 damping;
};

struct XpbdVolumeConstraint {
    u32 particles[4];  // Tetrahedron vertices
    f32 restVolume;
    f32 compliance;
};

// ── XPBD Solver ──────────────────────────────────────────────────────────────

class XpbdSolver {
public:
    explicit XpbdSolver(IPhysAllocator& alloc = PhysMallocAllocator::instance());

    /// Initialize particle system with positions and masses.
    void init(const Vec3* positions, const f32* masses, u32 count);

    /// Pin a particle (immovable).
    void pinParticle(u32 index);
    void unpinParticle(u32 index, f32 mass);

    /// Add distance constraint (stretch/shear).
    void addDistanceConstraint(u32 a, u32 b, f32 compliance = 0.0f, f32 damping = 0.0f);

    /// Add volume constraint (tetrahedron).
    void addVolumeConstraint(u32 a, u32 b, u32 c, u32 d, f32 compliance = 0.0f);

    /// Create a cloth grid (helper).
    /// Returns particle indices in row-major order.
    PhysArray<u32> createClothGrid(u32 rows, u32 cols, f32 spacing, Vec3 origin,
                                   f32 particleMass, f32 stretchCompliance,
                                   f32 shearCompliance);

    /// Step the XPBD simulation.
    /// substeps: number of constraint-solving substeps per call.
    void step(f32 dt, Vec3 gravity, i32 substeps = 10);

    /// Collision: particle vs sphere.
    void collideWithSphere(Vec3 center, f32 radius);

    /// Collision: particle vs plane.
    void collideWithPlane(Vec3 normal, f32 d);

    /// Collision: particle vs static AABB.
    void collideWithAABB(const AABB3& aabb);

    [[nodiscard]] const XpbdParticleState& particles() const { return particles_; }
    [[nodiscard]] XpbdParticleState& particles() { return particles_; }

private:
    void predict(f32 dt, Vec3 gravity);
    void solveConstraints(f32 dt);
    void updateVelocities(f32 dt);

    IPhysAllocator* alloc_;
    XpbdParticleState particles_;
    PhysArray<XpbdDistanceConstraint> distConstraints_;
    PhysArray<XpbdVolumeConstraint> volConstraints_;
};

}  // namespace impulse
