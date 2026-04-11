#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_narrowphase.h — GJK, EPA, Contact Manifold, CCD (§3)                 ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_shapes.h>

namespace impulse {

// ── Contact Point ────────────────────────────────────────────────────────────

struct ContactPoint {
    Vec3 pointOnA;       // World-space contact point on body A
    Vec3 pointOnB;       // World-space contact point on body B
    Vec3 normal;         // Contact normal (from A to B)
    f32 penetration;     // Positive = penetrating
    ContactFeature feature;

    // Solver cache (warm-start)
    f32 normalImpulse = 0.0f;
    f32 tangent1Impulse = 0.0f;
    f32 tangent2Impulse = 0.0f;
};

// ── Contact Manifold ─────────────────────────────────────────────────────────

struct ContactManifold {
    ContactPoint points[PHYS_MANIFOLD_MAX_POINTS];
    u32 pointCount = 0;

    BodyId bodyA = BodyId::invalid();
    BodyId bodyB = BodyId::invalid();
    ShapeId shapeA = ShapeId::invalid();
    ShapeId shapeB = ShapeId::invalid();

    Vec3 normal;  // Average contact normal (A→B)

    // Material properties (combined)
    f32 friction = 0.5f;
    f32 restitution = 0.3f;

    void addPoint(const ContactPoint& cp);
    void reduceToFourPoints();
    void warmStart(const ContactManifold& prev);
};

// ── GJK Result ───────────────────────────────────────────────────────────────

struct GjkResult {
    Vec3 closestA;       // Closest point on shape A
    Vec3 closestB;       // Closest point on shape B
    f32 distance;        // Separation distance (negative = overlapping)
    bool overlapping;    // True if shapes penetrate
    i32 iterations;      // Number of GJK iterations used
};

// ── EPA Result ───────────────────────────────────────────────────────────────

struct EpaResult {
    Vec3 normal;         // Penetration normal (world space)
    Vec3 pointOnA;       // Contact point on A
    Vec3 pointOnB;       // Contact point on B
    f32 depth;           // Penetration depth (positive)
    bool valid;          // False if EPA failed (degenerate case)
};

// ── GJK Simplex (cached for warm-start) ──────────────────────────────────────

struct GjkSimplex {
    Vec3 points[4];      // Simplex vertices in Minkowski difference
    Vec3 supportA[4];    // Corresponding support points on A
    Vec3 supportB[4];    // Corresponding support points on B
    i32 size = 0;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  GJK — Gilbert-Johnson-Keerthi distance algorithm (§3.1)                    ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

/// Run GJK between two shapes. Optionally warm-start from a cached simplex.
[[nodiscard]] GjkResult gjkDistance(const ShapeDesc& shapeA, const Transform& transformA,
                                   const ShapeDesc& shapeB, const Transform& transformB,
                                   GjkSimplex* cachedSimplex = nullptr);

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  EPA — Expanding Polytope Algorithm (§3.2)                                  ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

/// Run EPA after GJK reports penetration. Uses the GJK simplex as starting polytope.
[[nodiscard]] EpaResult epaGetDepth(const ShapeDesc& shapeA, const Transform& transformA,
                                   const ShapeDesc& shapeB, const Transform& transformB,
                                   const GjkSimplex& simplex);

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Contact Generation (§3.3)                                                  ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

/// Generate a full contact manifold between two shapes.
void generateContacts(const ShapeDesc& shapeA, const Transform& transformA,
                      const ShapeDesc& shapeB, const Transform& transformB,
                      ContactManifold& manifold);

// ── Dispatch Table ───────────────────────────────────────────────────────────
// 2D table [ShapeType][ShapeType] → specialised collision function

using CollisionFunc = void (*)(const ShapeDesc&, const Transform&, const ShapeDesc&,
                               const Transform&, ContactManifold&);

/// Get the collision function for a shape pair.
[[nodiscard]] CollisionFunc getCollisionFunc(ShapeType typeA, ShapeType typeB);

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  CCD — Continuous Collision Detection (§3.5)                                ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct CcdResult {
    f32 timeOfImpact;    // [0, 1] where 1 = no collision
    Vec3 hitNormal;
    Vec3 hitPoint;
    bool hit;
};

/// Conservative Advancement for fast-moving objects.
[[nodiscard]] CcdResult conservativeAdvancement(const ShapeDesc& shapeA,
                                                const Transform& transformA,
                                                Vec3 linearVelA,
                                                const ShapeDesc& shapeB,
                                                const Transform& transformB,
                                                Vec3 linearVelB, f32 dt);

/// Time-of-impact bisection with GJK distance oracle.
[[nodiscard]] CcdResult timeOfImpactBisection(const ShapeDesc& shapeA,
                                               const Transform& startA, const Transform& endA,
                                               const ShapeDesc& shapeB,
                                               const Transform& startB, const Transform& endB);

/// Check if CCD is needed (swept AABB filter).
[[nodiscard]] bool needsCCD(const AABB3& currentAABB, Vec3 displacement, f32 radius);

}  // namespace impulse
