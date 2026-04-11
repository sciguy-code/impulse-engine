#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_geometry.h — Geometric primitives (§1.6)                              ║
// ║  AABB3, Sphere, Plane, Ray, Segment, Capsule, OBB                           ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math.h>

namespace impulse {

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  AABB3 — Axis-Aligned Bounding Box                                          ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct AABB3 {
    Vec3 min;
    Vec3 max;

    AABB3() : min(Vec3(PHYS_LARGE)), max(Vec3(-PHYS_LARGE)) {}
    AABB3(Vec3 mn, Vec3 mx) : min(mn), max(mx) {}

    /// Create from center and half-extents
    [[nodiscard]] static AABB3 fromCenterHalf(Vec3 center, Vec3 halfExtents) {
        return AABB3(center - halfExtents, center + halfExtents);
    }

    /// Expand AABB to include a point
    [[nodiscard]] AABB3 expand(Vec3 point) const {
        return AABB3(min.componentMin(point), max.componentMax(point));
    }

    /// Merge two AABBs
    [[nodiscard]] AABB3 merge(const AABB3& other) const {
        return AABB3(min.componentMin(other.min), max.componentMax(other.max));
    }

    /// Fatten AABB by a margin on all sides
    [[nodiscard]] AABB3 fatten(f32 margin) const {
        Vec3 m(margin);
        return AABB3(min - m, max + m);
    }

    /// Check if a point is inside
    [[nodiscard]] bool contains(Vec3 point) const {
        return point.x() >= min.x() && point.x() <= max.x() && point.y() >= min.y() &&
               point.y() <= max.y() && point.z() >= min.z() && point.z() <= max.z();
    }

    /// Check if another AABB is fully contained
    [[nodiscard]] bool contains(const AABB3& other) const {
        return other.min.x() >= min.x() && other.max.x() <= max.x() &&
               other.min.y() >= min.y() && other.max.y() <= max.y() &&
               other.min.z() >= min.z() && other.max.z() <= max.z();
    }

    /// Check overlap with another AABB
    [[nodiscard]] bool intersects(const AABB3& other) const {
        if (max.x() < other.min.x() || min.x() > other.max.x()) return false;
        if (max.y() < other.min.y() || min.y() > other.max.y()) return false;
        if (max.z() < other.min.z() || min.z() > other.max.z()) return false;
        return true;
    }

    /// Surface area (used for SAH in BVH)
    [[nodiscard]] f32 surfaceArea() const {
        Vec3 d = max - min;
        return 2.0f * (d.x() * d.y() + d.y() * d.z() + d.z() * d.x());
    }

    /// Volume
    [[nodiscard]] f32 volume() const {
        Vec3 d = max - min;
        return d.x() * d.y() * d.z();
    }

    [[nodiscard]] Vec3 center() const { return (min + max) * 0.5f; }
    [[nodiscard]] Vec3 extents() const { return max - min; }
    [[nodiscard]] Vec3 halfExtents() const { return (max - min) * 0.5f; }

    /// Check if AABB is valid (min <= max on all axes)
    [[nodiscard]] bool isValid() const {
        return min.x() <= max.x() && min.y() <= max.y() && min.z() <= max.z();
    }

    /// Transform an AABB by a Transform (conservatively expanded result)
    [[nodiscard]] AABB3 transformed(const Transform& t) const;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Sphere                                                                     ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct Sphere {
    Vec3 center;
    f32 radius;

    Sphere() : center(Vec3::zero()), radius(0.0f) {}
    Sphere(Vec3 c, f32 r) : center(c), radius(r) {}

    /// AABB enclosing this sphere
    [[nodiscard]] AABB3 toAABB() const {
        Vec3 r(radius);
        return AABB3(center - r, center + r);
    }

    [[nodiscard]] bool contains(Vec3 point) const {
        return (point - center).lengthSq() <= radius * radius;
    }

    [[nodiscard]] bool intersects(const Sphere& other) const {
        f32 dist = (center - other.center).length();
        return dist <= radius + other.radius;
    }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Plane — normal + d (dot-form: normal · x + d = 0)                          ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct Plane {
    Vec3 normal;
    f32 d;

    Plane() : normal(Vec3::unitY()), d(0.0f) {}
    Plane(Vec3 n, f32 dist) : normal(n), d(dist) {}

    /// Construct from normal and point on the plane
    [[nodiscard]] static Plane fromNormalPoint(Vec3 normal, Vec3 point) {
        return Plane(normal, -normal.dot(point));
    }

    /// Construct from three points (counter-clockwise winding)
    [[nodiscard]] static Plane fromPoints(Vec3 a, Vec3 b, Vec3 c) {
        Vec3 n = (b - a).cross(c - a).normalize();
        return fromNormalPoint(n, a);
    }

    /// Signed distance from point to plane (positive = front side)
    [[nodiscard]] f32 signedDistance(Vec3 point) const { return normal.dot(point) + d; }

    /// Classify point relative to plane
    enum class Side : i8 { Front = 1, Back = -1, On = 0 };

    [[nodiscard]] Side classifyPoint(Vec3 point, f32 eps = PHYS_EPS) const {
        f32 dist = signedDistance(point);
        if (dist > eps) return Side::Front;
        if (dist < -eps) return Side::Back;
        return Side::On;
    }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Ray — origin + pre-normalised direction, with cached inv_dir                ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct Ray {
    Vec3 origin;
    Vec3 direction;    // Must be normalised
    Vec3 invDirection; // 1/direction, cached for slab tests

    Ray() : origin(Vec3::zero()), direction(Vec3::unitZ()), invDirection(Vec3(PHYS_LARGE)) {}
    Ray(Vec3 o, Vec3 d) : origin(o), direction(d.normalize()) {
        invDirection = Vec3(phys_safe_div(1.0f, direction.x(), PHYS_LARGE),
                            phys_safe_div(1.0f, direction.y(), PHYS_LARGE),
                            phys_safe_div(1.0f, direction.z(), PHYS_LARGE));
    }

    /// Point along ray at parameter t
    [[nodiscard]] Vec3 at(f32 t) const { return origin + direction * t; }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Segment — line segment between two endpoints                               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct Segment {
    Vec3 a;
    Vec3 b;

    Segment() : a(Vec3::zero()), b(Vec3::zero()) {}
    Segment(Vec3 start, Vec3 end) : a(start), b(end) {}

    [[nodiscard]] Vec3 direction() const { return b - a; }
    [[nodiscard]] f32 length() const { return direction().length(); }
    [[nodiscard]] f32 lengthSq() const { return direction().lengthSq(); }
    [[nodiscard]] Vec3 midpoint() const { return (a + b) * 0.5f; }

    /// Closest point on segment to a given point
    [[nodiscard]] Vec3 closestPoint(Vec3 point) const;

    /// Distance from point to segment
    [[nodiscard]] f32 distanceTo(Vec3 point) const;

    /// Closest points between two segments
    static void closestPointsBetween(const Segment& s1, const Segment& s2, f32& t1, f32& t2);
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Capsule — segment + radius                                                 ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct Capsule {
    Segment segment;
    f32 radius;

    Capsule() : radius(0.0f) {}
    Capsule(Vec3 a, Vec3 b, f32 r) : segment(a, b), radius(r) {}
    Capsule(Segment seg, f32 r) : segment(seg), radius(r) {}

    [[nodiscard]] AABB3 toAABB() const {
        Vec3 r(radius);
        AABB3 box(segment.a - r, segment.a + r);
        return box.merge(AABB3(segment.b - r, segment.b + r));
    }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  OBB — Oriented Bounding Box (orientation matrix + half-extents)             ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct OBB {
    Vec3 center;
    Mat33 orientation;  // Columns are the local axes
    Vec3 halfExtents;

    OBB() : center(Vec3::zero()), halfExtents(Vec3::zero()) {}
    OBB(Vec3 c, Mat33 rot, Vec3 half) : center(c), orientation(rot), halfExtents(half) {}

    /// Convert to AABB (conservatively expanded)
    [[nodiscard]] AABB3 toAABB() const;

    /// Check if point is inside
    [[nodiscard]] bool contains(Vec3 point) const;

    /// Closest point on OBB to a given point
    [[nodiscard]] Vec3 closestPoint(Vec3 point) const;
};

// ── Raycast Results ──────────────────────────────────────────────────────────

struct RaycastHit {
    Vec3 point;     // World-space hit point
    Vec3 normal;    // Surface normal at hit point
    f32 distance;   // Distance along ray
    BodyId bodyId;  // Body that was hit
    ShapeId shapeId;

    RaycastHit()
        : distance(PHYS_LARGE), bodyId(BodyId::invalid()), shapeId(ShapeId::invalid()) {}
};

struct OverlapHit {
    BodyId bodyId;
    ShapeId shapeId;
};

// ── Query Filters ────────────────────────────────────────────────────────────

struct RaycastFilter {
    u32 layerMask = ~0u;  // Bitmask of collision layers to test

    [[nodiscard]] bool shouldTest(u32 bodyLayer) const { return (layerMask & bodyLayer) != 0; }
};

struct OverlapFilter {
    u32 layerMask = ~0u;

    [[nodiscard]] bool shouldTest(u32 bodyLayer) const { return (layerMask & bodyLayer) != 0; }
};

// ── Ray vs Primitive Tests ──────────────────────────────────────────────────

/// Ray-AABB intersection (slab test). Returns tMin on hit, negative on miss.
[[nodiscard]] f32 rayVsAABB(const Ray& ray, const AABB3& aabb, f32 maxT = PHYS_LARGE);

/// Ray-Sphere intersection. Returns t on hit, negative on miss.
[[nodiscard]] f32 rayVsSphere(const Ray& ray, const Sphere& sphere, f32 maxT = PHYS_LARGE);

/// Ray-Plane intersection. Returns t on hit, negative if parallel/behind.
[[nodiscard]] f32 rayVsPlane(const Ray& ray, const Plane& plane);

/// Ray-Capsule intersection.
[[nodiscard]] f32 rayVsCapsule(const Ray& ray, const Capsule& capsule, f32 maxT = PHYS_LARGE);

}  // namespace impulse
