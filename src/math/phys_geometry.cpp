// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_geometry.cpp — Geometric primitive implementations (§1.6)             ║
// ║  AABB transform, Segment operations, OBB, Ray-primitive tests               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_geometry.h>

#include <cmath>

namespace impulse {

// ══════════════════════════════════════════════════════════════════════════════
//  AABB3
// ══════════════════════════════════════════════════════════════════════════════

AABB3 AABB3::transformed(const Transform& t) const {
    // Transform all 8 corners and recompute AABB.
    // TRADEOFF: Could use Arvo's method (matrix abs-row transform) which is
    // faster but requires extracting the rotation matrix. For uniform scale
    // this is equivalent. Using the general approach for correctness with
    // non-uniform scale.
    Mat33 rot = t.rotation.toMat33();
    Vec3 s = t.scale;

    // Compute the new AABB using the rotation matrix absolute values
    Vec3 xa = rot.cols[0].abs() * (halfExtents().x() * s.x());
    Vec3 ya = rot.cols[1].abs() * (halfExtents().y() * s.y());
    Vec3 za = rot.cols[2].abs() * (halfExtents().z() * s.z());

    Vec3 worldCenter = t.transformPoint(center());
    Vec3 worldHalf = xa + ya + za;

    return AABB3(worldCenter - worldHalf, worldCenter + worldHalf);
}

// ══════════════════════════════════════════════════════════════════════════════
//  Segment
// ══════════════════════════════════════════════════════════════════════════════

Vec3 Segment::closestPoint(Vec3 point) const {
    Vec3 ab = b - a;
    f32 abLenSq = ab.lengthSq();
    if (abLenSq < PHYS_EPS_SQ) return a;

    f32 t = phys_clamp((point - a).dot(ab) / abLenSq, 0.0f, 1.0f);
    return a + ab * t;
}

f32 Segment::distanceTo(Vec3 point) const {
    return (point - closestPoint(point)).length();
}

void Segment::closestPointsBetween(const Segment& s1, const Segment& s2, f32& t1, f32& t2) {
    Vec3 d1 = s1.b - s1.a;
    Vec3 d2 = s2.b - s2.a;
    Vec3 r = s1.a - s2.a;

    f32 a = d1.dot(d1);
    f32 e = d2.dot(d2);
    f32 f = d2.dot(r);

    if (a <= PHYS_EPS_SQ && e <= PHYS_EPS_SQ) {
        t1 = t2 = 0.0f;
        return;
    }
    if (a <= PHYS_EPS_SQ) {
        t1 = 0.0f;
        t2 = phys_clamp(f / e, 0.0f, 1.0f);
        return;
    }

    f32 c = d1.dot(r);
    if (e <= PHYS_EPS_SQ) {
        t2 = 0.0f;
        t1 = phys_clamp(-c / a, 0.0f, 1.0f);
        return;
    }

    f32 b = d1.dot(d2);
    f32 denom = a * e - b * b;

    if (phys_abs(denom) > PHYS_EPS) {
        t1 = phys_clamp((b * f - c * e) / denom, 0.0f, 1.0f);
    } else {
        t1 = 0.0f;
    }

    t2 = (b * t1 + f) / e;

    if (t2 < 0.0f) {
        t2 = 0.0f;
        t1 = phys_clamp(-c / a, 0.0f, 1.0f);
    } else if (t2 > 1.0f) {
        t2 = 1.0f;
        t1 = phys_clamp((b - c) / a, 0.0f, 1.0f);
    }
}

// ══════════════════════════════════════════════════════════════════════════════
//  OBB
// ══════════════════════════════════════════════════════════════════════════════

AABB3 OBB::toAABB() const {
    Vec3 xa = orientation.cols[0].abs() * halfExtents.x();
    Vec3 ya = orientation.cols[1].abs() * halfExtents.y();
    Vec3 za = orientation.cols[2].abs() * halfExtents.z();
    Vec3 extent = xa + ya + za;
    return AABB3(center - extent, center + extent);
}

bool OBB::contains(Vec3 point) const {
    Vec3 local = orientation.transpose() * (point - center);
    return phys_abs(local.x()) <= halfExtents.x() && phys_abs(local.y()) <= halfExtents.y() &&
           phys_abs(local.z()) <= halfExtents.z();
}

Vec3 OBB::closestPoint(Vec3 point) const {
    Vec3 d = point - center;
    Vec3 result = center;

    for (i32 i = 0; i < 3; ++i) {
        f32 dist = d.dot(orientation.cols[i]);
        f32 half = halfExtents[i];
        dist = phys_clamp(dist, -half, half);
        result = result + orientation.cols[i] * dist;
    }

    return result;
}

// ══════════════════════════════════════════════════════════════════════════════
//  Ray-Primitive Tests
// ══════════════════════════════════════════════════════════════════════════════

f32 rayVsAABB(const Ray& ray, const AABB3& aabb, f32 maxT) {
    // Slab test using precomputed inverse direction
    f32 tMin = 0.0f;
    f32 tMax = maxT;

    for (i32 i = 0; i < 3; ++i) {
        f32 invD = ray.invDirection[i];
        f32 t0 = (aabb.min[i] - ray.origin[i]) * invD;
        f32 t1 = (aabb.max[i] - ray.origin[i]) * invD;

        if (invD < 0.0f) {
            f32 tmp = t0;
            t0 = t1;
            t1 = tmp;
        }

        tMin = phys_max(tMin, t0);
        tMax = phys_min(tMax, t1);

        if (tMax < tMin) return -1.0f;
    }

    return tMin;
}

f32 rayVsSphere(const Ray& ray, const Sphere& sphere, f32 maxT) {
    Vec3 oc = ray.origin - sphere.center;
    f32 b = oc.dot(ray.direction);
    f32 c = oc.dot(oc) - sphere.radius * sphere.radius;

    f32 discriminant = b * b - c;
    if (discriminant < 0.0f) return -1.0f;

    f32 sqrtDisc = std::sqrt(discriminant);
    f32 t = -b - sqrtDisc;
    if (t < 0.0f) t = -b + sqrtDisc;
    if (t < 0.0f || t > maxT) return -1.0f;

    return t;
}

f32 rayVsPlane(const Ray& ray, const Plane& plane) {
    f32 denom = plane.normal.dot(ray.direction);
    if (phys_abs(denom) < PHYS_EPS) return -1.0f;

    f32 t = -(plane.normal.dot(ray.origin) + plane.d) / denom;
    return t >= 0.0f ? t : -1.0f;
}

f32 rayVsCapsule(const Ray& ray, const Capsule& capsule, f32 maxT) {
    // Test ray against the infinite cylinder, then clamp to segment and test
    // end spheres
    Vec3 d = capsule.segment.direction();
    f32 dLenSq = d.lengthSq();

    if (dLenSq < PHYS_EPS_SQ) {
        // Degenerate to sphere test
        return rayVsSphere(ray, Sphere(capsule.segment.a, capsule.radius), maxT);
    }

    Vec3 m = ray.origin - capsule.segment.a;
    f32 md = m.dot(d);
    f32 nd = ray.direction.dot(d);
    f32 dd = dLenSq;
    f32 nn = ray.direction.dot(ray.direction);
    f32 mn = m.dot(ray.direction);
    f32 mm = m.dot(m);

    f32 a = dd * nn - nd * nd;
    f32 b = dd * mn - nd * md;
    f32 c = dd * (mm - capsule.radius * capsule.radius) - md * md;

    f32 bestT = maxT + 1.0f;

    // Test infinite cylinder
    if (phys_abs(a) > PHYS_EPS) {
        f32 disc = b * b - a * c;
        if (disc >= 0.0f) {
            f32 sqrtDisc = std::sqrt(disc);
            f32 invA = phys_rcp(a);
            f32 t = (-b - sqrtDisc) * invA;
            if (t >= 0.0f && t <= maxT) {
                f32 s = (md + t * nd) / dd;
                if (s >= 0.0f && s <= 1.0f) {
                    bestT = phys_min(bestT, t);
                }
            }
        }
    }

    // Test spheres at endpoints
    f32 tA = rayVsSphere(ray, Sphere(capsule.segment.a, capsule.radius), maxT);
    if (tA >= 0.0f) bestT = phys_min(bestT, tA);

    f32 tB = rayVsSphere(ray, Sphere(capsule.segment.b, capsule.radius), maxT);
    if (tB >= 0.0f) bestT = phys_min(bestT, tB);

    return bestT <= maxT ? bestT : -1.0f;
}

}  // namespace impulse
