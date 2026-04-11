// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_shapes.cpp — Shape support functions and mass properties (§3.4, §5.5) ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_shapes.h>

#include <cmath>

namespace impulse {

Vec3 shapeSupport(const ShapeDesc& shape, const Transform& transform, Vec3 direction) {
    // Transform direction to local space
    Vec3 localDir = transform.rotation.inverseRotate(direction);

    Vec3 localSupport;

    switch (shape.type) {
        case ShapeType::Sphere: {
            localSupport = localDir.normalizeOrZero() * shape.sphere.radius;
            break;
        }
        case ShapeType::Capsule: {
            Vec3 dir = localDir.normalizeOrZero();
            Vec3 tip = shape.capsule.halfHeight;
            // Support is the endpoint of the capsule segment closest to the direction,
            // plus radius in that direction
            f32 dotA = tip.dot(dir);
            f32 dotB = (-tip).dot(dir);
            Vec3 base = (dotA > dotB) ? tip : -tip;
            localSupport = base + dir * shape.capsule.radius;
            break;
        }
        case ShapeType::Box: {
            // Corner lookup: sign of each component of direction
            localSupport = Vec3(localDir.x() >= 0.0f ? shape.box.halfExtents.x()
                                                     : -shape.box.halfExtents.x(),
                                localDir.y() >= 0.0f ? shape.box.halfExtents.y()
                                                     : -shape.box.halfExtents.y(),
                                localDir.z() >= 0.0f ? shape.box.halfExtents.z()
                                                     : -shape.box.halfExtents.z());
            break;
        }
        case ShapeType::ConvexHull: {
            // Hill-climbing on the half-edge mesh for O(√n) support
            // TRADEOFF: Full hill-climbing with half-edge mesh requires
            // a complete half-edge data structure. For now, linear scan.
            f32 maxDot = -PHYS_LARGE;
            u32 bestIdx = 0;
            for (u32 i = 0; i < shape.convexHull.vertexCount; ++i) {
                f32 d = shape.convexHull.vertices[i].dot(localDir);
                if (d > maxDot) {
                    maxDot = d;
                    bestIdx = i;
                }
            }
            localSupport = shape.convexHull.vertices[bestIdx];
            break;
        }
        default:
            localSupport = Vec3::zero();
            break;
    }

    // Transform back to world space
    return transform.transformPoint(localSupport);
}

AABB3 shapeComputeAABB(const ShapeDesc& shape, const Transform& transform) {
    switch (shape.type) {
        case ShapeType::Sphere: {
            Vec3 r(shape.sphere.radius);
            return AABB3(transform.position - r, transform.position + r);
        }
        case ShapeType::Capsule: {
            Vec3 worldHalf = transform.rotation.rotate(shape.capsule.halfHeight);
            Vec3 a = transform.position + worldHalf;
            Vec3 b = transform.position - worldHalf;
            Vec3 r(shape.capsule.radius);
            return AABB3(a.componentMin(b) - r, a.componentMax(b) + r);
        }
        case ShapeType::Box: {
            Mat33 rot = transform.rotation.toMat33();
            Vec3 xa = rot.cols[0].abs() * shape.box.halfExtents.x();
            Vec3 ya = rot.cols[1].abs() * shape.box.halfExtents.y();
            Vec3 za = rot.cols[2].abs() * shape.box.halfExtents.z();
            Vec3 extent = xa + ya + za;
            return AABB3(transform.position - extent, transform.position + extent);
        }
        case ShapeType::ConvexHull: {
            AABB3 aabb;
            for (u32 i = 0; i < shape.convexHull.vertexCount; ++i) {
                aabb = aabb.expand(transform.transformPoint(shape.convexHull.vertices[i]));
            }
            return aabb;
        }
        default:
            return AABB3(transform.position, transform.position);
    }
}

MassProperties shapeComputeMass(const ShapeDesc& shape, f32 density) {
    MassProperties mp;
    mp.centerOfMass = Vec3::zero();

    switch (shape.type) {
        case ShapeType::Sphere: {
            f32 r = shape.sphere.radius;
            f32 r2 = r * r;
            f32 volume = (4.0f / 3.0f) * PHYS_PI * r2 * r;
            mp.mass = density * volume;
            f32 inertia = (2.0f / 5.0f) * mp.mass * r2;
            mp.inertiaTensor = Mat33::makeScale(Vec3(inertia, inertia, inertia));
            break;
        }
        case ShapeType::Capsule: {
            f32 r = shape.capsule.radius;
            f32 h = shape.capsule.halfHeight.length() * 2.0f;
            f32 r2 = r * r;
            f32 cylVolume = PHYS_PI * r2 * h;
            f32 sphVolume = (4.0f / 3.0f) * PHYS_PI * r2 * r;
            mp.mass = density * (cylVolume + sphVolume);

            // Inertia of cylinder + hemisphere contributions
            f32 cylMass = density * cylVolume;
            f32 sphMass = density * sphVolume;
            f32 h2 = h * h;

            f32 iyy = cylMass * (3.0f * r2 + h2) / 12.0f +
                      sphMass * (2.0f * r2 / 5.0f + h2 / 4.0f + 3.0f * h * r / 8.0f);
            f32 ixx = iyy;
            f32 izz = cylMass * r2 / 2.0f + sphMass * 2.0f * r2 / 5.0f;

            mp.inertiaTensor = Mat33::makeScale(Vec3(ixx, iyy, izz));
            break;
        }
        case ShapeType::Box: {
            Vec3 h = shape.box.halfExtents;
            f32 volume = 8.0f * h.x() * h.y() * h.z();
            mp.mass = density * volume;

            f32 w2 = 4.0f * h.x() * h.x();
            f32 h2 = 4.0f * h.y() * h.y();
            f32 d2 = 4.0f * h.z() * h.z();
            f32 k = mp.mass / 12.0f;

            mp.inertiaTensor =
                Mat33::makeScale(Vec3(k * (h2 + d2), k * (w2 + d2), k * (w2 + h2)));
            break;
        }
        default: {
            // Fallback: treat as unit sphere
            mp.mass = density;
            mp.inertiaTensor = Mat33::makeScale(Vec3(0.4f * density));
            break;
        }
    }

    return mp;
}

}  // namespace impulse
