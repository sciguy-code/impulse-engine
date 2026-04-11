// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_ccd.cpp — Continuous Collision Detection (§3.5)                       ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_narrowphase.h>

namespace impulse {

CcdResult conservativeAdvancement(const ShapeDesc& shapeA, const Transform& transformA,
                                  Vec3 linearVelA, const ShapeDesc& shapeB,
                                  const Transform& transformB, Vec3 linearVelB, f32 dt) {
    PHYS_PROFILE_SCOPE("CCD::CA");
    CcdResult result;
    result.hit = false;
    result.timeOfImpact = 1.0f;

    Vec3 relVel = linearVelA - linearVelB;
    f32 relSpeed = relVel.length();
    if (relSpeed < PHYS_EPS) return result;

    f32 t = 0.0f;
    constexpr i32 MAX_CA_ITERS = 32;

    Transform tA = transformA;
    Transform tB = transformB;

    for (i32 iter = 0; iter < MAX_CA_ITERS; ++iter) {
        GjkResult gjk = gjkDistance(shapeA, tA, shapeB, tB, nullptr);

        if (gjk.overlapping || gjk.distance < PHYS_EPS) {
            result.hit = true;
            result.timeOfImpact = t;
            result.hitNormal = (gjk.closestA - gjk.closestB).normalizeOrZero();
            result.hitPoint = gjk.closestA;
            return result;
        }

        f32 advance = gjk.distance / relSpeed;
        t += advance;

        if (t >= 1.0f) break;

        tA.position = transformA.position + linearVelA * (t * dt);
        tB.position = transformB.position + linearVelB * (t * dt);
    }

    return result;
}

CcdResult timeOfImpactBisection(const ShapeDesc& shapeA, const Transform& startA,
                                 const Transform& endA, const ShapeDesc& shapeB,
                                 const Transform& startB, const Transform& endB) {
    PHYS_PROFILE_SCOPE("CCD::TOI");
    CcdResult result;
    result.hit = false;
    result.timeOfImpact = 1.0f;

    constexpr i32 MAX_BISECT_ITERS = 24;
    f32 tLo = 0.0f;
    f32 tHi = 1.0f;

    for (i32 iter = 0; iter < MAX_BISECT_ITERS; ++iter) {
        f32 tMid = (tLo + tHi) * 0.5f;

        Transform midA;
        midA.position = startA.position.lerp(endA.position, tMid);
        midA.rotation = Quaternion::slerp(startA.rotation, endA.rotation, tMid);
        midA.scale = startA.scale;

        Transform midB;
        midB.position = startB.position.lerp(endB.position, tMid);
        midB.rotation = Quaternion::slerp(startB.rotation, endB.rotation, tMid);
        midB.scale = startB.scale;

        GjkResult gjk = gjkDistance(shapeA, midA, shapeB, midB, nullptr);

        if (gjk.overlapping || gjk.distance < PHYS_EPS) {
            tHi = tMid;
            result.hit = true;
        } else {
            tLo = tMid;
        }

        if (tHi - tLo < PHYS_EPS) break;
    }

    if (result.hit) {
        result.timeOfImpact = tHi;
    }

    return result;
}

bool needsCCD(const AABB3& currentAABB, Vec3 displacement, f32 radius) {
    f32 dispLen = displacement.length();
    return dispLen > radius * 2.0f;
}

}  // namespace impulse
