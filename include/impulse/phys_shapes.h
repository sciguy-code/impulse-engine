#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_shapes.h — Shape types, support functions, dispatch table (§3.4)      ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_geometry.h>

namespace impulse {

// ── Support Point Result ─────────────────────────────────────────────────────

struct SupportPoint {
    Vec3 point;        // World-space support point
    Vec3 pointA;       // Support point on shape A in Minkowski difference
    Vec3 pointB;       // Support point on shape B
};

// ── Shape Data ───────────────────────────────────────────────────────────────

struct SphereShape {
    f32 radius;
};

struct CapsuleShape {
    Vec3 halfHeight;  // Half-height direction vector (local space)
    f32 radius;
};

struct BoxShape {
    Vec3 halfExtents;
};

struct ConvexHullShape {
    Vec3* vertices;
    u32 vertexCount;

    // Half-edge mesh for O(√n) hill-climbing support
    struct HalfEdge {
        u32 vertexIndex;
        u32 twinIndex;
        u32 nextIndex;
        u32 faceIndex;
    };
    HalfEdge* edges;
    u32 edgeCount;

    u32* faceFirstEdge;
    u32 faceCount;
};

struct TriangleMeshShape {
    Vec3* vertices;
    u32 vertexCount;
    u32* indices;
    u32 triangleCount;
    // Quantised BVH for fast traversal
    // (Internal BVH nodes stored separately)
};

struct HeightFieldShape {
    u16* heights;       // 16-bit quantised heights
    u32 width, depth;
    f32 heightScale;
    f32 cellSize;
    Vec3 origin;
};

struct CompoundChild {
    ShapeId shapeId;
    Transform localTransform;
};

struct CompoundShape {
    CompoundChild* children;
    u32 childCount;
};

// ── Unified Shape Descriptor ─────────────────────────────────────────────────

struct ShapeDesc {
    ShapeType type = ShapeType::Sphere;

    union {
        SphereShape sphere;
        CapsuleShape capsule;
        BoxShape box;
        ConvexHullShape convexHull;
        TriangleMeshShape triangleMesh;
        HeightFieldShape heightField;
        CompoundShape compound;
    };

    f32 friction = 0.5f;
    f32 restitution = 0.3f;
    f32 density = 1000.0f;  // kg/m³
    u32 collisionLayer = 1;
    u32 collisionMask = ~0u;
    bool isSensor = false;

    ShapeDesc() { sphere.radius = 1.0f; }
};

// ── Support Function Interface ───────────────────────────────────────────────

/// Compute the support point of a shape in a given direction (world space).
[[nodiscard]] Vec3 shapeSupport(const ShapeDesc& shape, const Transform& transform,
                                Vec3 direction);

/// Compute AABB for a shape in world space.
[[nodiscard]] AABB3 shapeComputeAABB(const ShapeDesc& shape, const Transform& transform);

/// Compute mass properties (mass, center of mass, inertia tensor).
struct MassProperties {
    f32 mass;
    Vec3 centerOfMass;
    Mat33 inertiaTensor;
};

[[nodiscard]] MassProperties shapeComputeMass(const ShapeDesc& shape, f32 density);

}  // namespace impulse
