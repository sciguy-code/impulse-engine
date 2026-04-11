// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_contact.cpp — Contact manifold generation (§3.3)                      ║
// ║  Feature-to-feature clipping, 4-point cache, LRU replacement.              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_narrowphase.h>

namespace impulse {

void ContactManifold::addPoint(const ContactPoint& cp) {
    // Check for duplicate points (by proximity)
    for (u32 i = 0; i < pointCount; ++i) {
        f32 distSq = (points[i].pointOnA - cp.pointOnA).lengthSq();
        if (distSq < PHYS_EPS * PHYS_EPS * 100.0f) {
            // Update existing point but keep accumulated impulses
            f32 ni = points[i].normalImpulse;
            f32 t1i = points[i].tangent1Impulse;
            f32 t2i = points[i].tangent2Impulse;
            points[i] = cp;
            points[i].normalImpulse = ni;
            points[i].tangent1Impulse = t1i;
            points[i].tangent2Impulse = t2i;
            return;
        }
    }

    if (pointCount < PHYS_MANIFOLD_MAX_POINTS) {
        points[pointCount++] = cp;
    } else {
        // Replace the point that contributes least to the manifold area
        reduceToFourPoints();
        // Try to add again if a slot was freed via area heuristic replacement
        // Find the point whose removal minimises impact on manifold area
        f32 minArea = PHYS_LARGE;
        u32 replaceIdx = 0;

        for (u32 i = 0; i < pointCount; ++i) {
            // Compute area of manifold without point i but with new point
            Vec3 pts[4];
            u32 k = 0;
            for (u32 j = 0; j < pointCount; ++j) {
                if (j != i) pts[k++] = points[j].pointOnA;
            }
            pts[k] = cp.pointOnA;

            // Area = |cross(p1-p0, p2-p0)|
            Vec3 e1 = pts[1] - pts[0];
            Vec3 e2 = pts[2] - pts[0];
            f32 area = e1.cross(e2).lengthSq();

            if (area < minArea) {
                minArea = area;
                replaceIdx = i;
            }
        }

        points[replaceIdx] = cp;
    }
}

void ContactManifold::reduceToFourPoints() {
    if (pointCount <= PHYS_MANIFOLD_MAX_POINTS) return;

    // Maximum-area heuristic: keep the 4 points that form the largest quadrilateral
    // Step 1: Keep the deepest point
    u32 deepest = 0;
    for (u32 i = 1; i < pointCount; ++i) {
        if (points[i].penetration > points[deepest].penetration) {
            deepest = i;
        }
    }

    ContactPoint kept[4];
    kept[0] = points[deepest];

    // Step 2: Find the point farthest from the first
    u32 farthest = 0;
    f32 maxDist = 0.0f;
    for (u32 i = 0; i < pointCount; ++i) {
        if (i == deepest) continue;
        f32 dist = (points[i].pointOnA - kept[0].pointOnA).lengthSq();
        if (dist > maxDist) {
            maxDist = dist;
            farthest = i;
        }
    }
    kept[1] = points[farthest];

    // Step 3: Find the point farthest from the line (kept[0], kept[1])
    Vec3 lineDir = (kept[1].pointOnA - kept[0].pointOnA).normalizeOrZero();
    u32 third = 0;
    f32 maxLineDist = 0.0f;
    for (u32 i = 0; i < pointCount; ++i) {
        if (i == deepest || i == farthest) continue;
        Vec3 toPoint = points[i].pointOnA - kept[0].pointOnA;
        Vec3 proj = lineDir * toPoint.dot(lineDir);
        f32 dist = (toPoint - proj).lengthSq();
        if (dist > maxLineDist) {
            maxLineDist = dist;
            third = i;
        }
    }
    kept[2] = points[third];

    // Step 4: Find the point farthest from the triangle plane
    Vec3 triNormal = (kept[1].pointOnA - kept[0].pointOnA)
                         .cross(kept[2].pointOnA - kept[0].pointOnA)
                         .normalizeOrZero();
    u32 fourth = 0;
    f32 maxPlaneDist = 0.0f;
    for (u32 i = 0; i < pointCount; ++i) {
        if (i == deepest || i == farthest || i == third) continue;
        f32 dist = phys_abs((points[i].pointOnA - kept[0].pointOnA).dot(triNormal));
        if (dist > maxPlaneDist) {
            maxPlaneDist = dist;
            fourth = i;
        }
    }
    kept[3] = points[fourth];

    // Copy back
    for (u32 i = 0; i < 4; ++i) {
        points[i] = kept[i];
    }
    pointCount = 4;
}

void ContactManifold::warmStart(const ContactManifold& prev) {
    // Match contact points by proximity in body-local space
    for (u32 i = 0; i < pointCount; ++i) {
        for (u32 j = 0; j < prev.pointCount; ++j) {
            f32 distSq = (points[i].pointOnA - prev.points[j].pointOnA).lengthSq();
            if (distSq < 0.01f) {  // 10cm threshold
                points[i].normalImpulse = prev.points[j].normalImpulse;
                points[i].tangent1Impulse = prev.points[j].tangent1Impulse;
                points[i].tangent2Impulse = prev.points[j].tangent2Impulse;
                break;
            }
        }
    }
}

// ── Contact Generation Dispatch ──────────────────────────────────────────────

void generateContacts(const ShapeDesc& shapeA, const Transform& transformA,
                      const ShapeDesc& shapeB, const Transform& transformB,
                      ContactManifold& manifold) {
    PHYS_PROFILE_SCOPE("GenerateContacts");

    // Use GJK/EPA for general case
    GjkSimplex simplex;
    GjkResult gjk = gjkDistance(shapeA, transformA, shapeB, transformB, &simplex);

    manifold.pointCount = 0;
    manifold.friction = std::sqrt(shapeA.friction * shapeB.friction);
    manifold.restitution = phys_max(shapeA.restitution, shapeB.restitution);

    if (gjk.overlapping) {
        // Penetrating — use EPA
        EpaResult epa = epaGetDepth(shapeA, transformA, shapeB, transformB, simplex);
        if (epa.valid && epa.depth > PHYS_EPS) {
            ContactPoint cp;
            cp.pointOnA = epa.pointOnA;
            cp.pointOnB = epa.pointOnB;
            cp.normal = epa.normal;
            cp.penetration = epa.depth;
            cp.feature = {};
            manifold.addPoint(cp);
            manifold.normal = epa.normal;
        }
    } else if (gjk.distance < PHYS_SLOP * 2.0f) {
        // Speculative contact — within slop distance
        Vec3 dir = (gjk.closestA - gjk.closestB).normalizeOrZero();
        if (dir.lengthSq() < PHYS_EPS_SQ) {
            dir = Vec3::unitY();
        }

        ContactPoint cp;
        cp.pointOnA = gjk.closestA;
        cp.pointOnB = gjk.closestB;
        cp.normal = dir;
        cp.penetration = -gjk.distance;  // Negative = separated
        cp.feature = {};
        manifold.addPoint(cp);
        manifold.normal = dir;
    }
}

// ── Collision Function Dispatch Table ────────────────────────────────────────

namespace {

void collideGeneric(const ShapeDesc& a, const Transform& tA, const ShapeDesc& b,
                    const Transform& tB, ContactManifold& m) {
    generateContacts(a, tA, b, tB, m);
}

// Specialised sphere-sphere for performance
void collideSphereSphere(const ShapeDesc& a, const Transform& tA, const ShapeDesc& b,
                         const Transform& tB, ContactManifold& m) {
    Vec3 d = tB.position - tA.position;
    f32 dist = d.length();
    f32 sumRadius = a.sphere.radius + b.sphere.radius;

    if (dist > sumRadius) return;

    Vec3 normal = dist > PHYS_EPS ? d * phys_rcp(dist) : Vec3::unitY();

    ContactPoint cp;
    cp.normal = normal;
    cp.pointOnA = tA.position + normal * a.sphere.radius;
    cp.pointOnB = tB.position - normal * b.sphere.radius;
    cp.penetration = sumRadius - dist;
    cp.feature = {};
    m.addPoint(cp);
    m.normal = normal;
}

// Dispatch table
constexpr u32 SHAPE_COUNT = static_cast<u32>(ShapeType::Count);
CollisionFunc dispatchTable[SHAPE_COUNT][SHAPE_COUNT];

struct DispatchTableInit {
    DispatchTableInit() {
        // Fill with generic GJK/EPA handler
        for (u32 i = 0; i < SHAPE_COUNT; ++i) {
            for (u32 j = 0; j < SHAPE_COUNT; ++j) {
                dispatchTable[i][j] = collideGeneric;
            }
        }
        // Specialisations
        dispatchTable[static_cast<u32>(ShapeType::Sphere)][static_cast<u32>(ShapeType::Sphere)] =
            collideSphereSphere;
    }
};

static DispatchTableInit dispatchInit;

}  // anonymous namespace

CollisionFunc getCollisionFunc(ShapeType typeA, ShapeType typeB) {
    return dispatchTable[static_cast<u32>(typeA)][static_cast<u32>(typeB)];
}

}  // namespace impulse
