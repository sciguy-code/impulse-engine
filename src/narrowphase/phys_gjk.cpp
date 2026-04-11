// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_gjk.cpp — GJK distance algorithm implementation (§3.1)                ║
// ║  Support-function based, shape agnostic, simplex warm-start.                ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_narrowphase.h>

#include <cmath>

namespace impulse {

namespace {

struct SimplexVertex {
    Vec3 point;    // Minkowski difference point
    Vec3 supportA; // Support point on A
    Vec3 supportB; // Support point on B
};

// Compute support point in Minkowski difference: support(A, d) - support(B, -d)
SimplexVertex minkowskiSupport(const ShapeDesc& shapeA, const Transform& transformA,
                               const ShapeDesc& shapeB, const Transform& transformB,
                               Vec3 direction) {
    SimplexVertex sv;
    sv.supportA = shapeSupport(shapeA, transformA, direction);
    sv.supportB = shapeSupport(shapeB, transformB, -direction);
    sv.point = sv.supportA - sv.supportB;
    return sv;
}

// Process simplex and find new search direction.
// Returns true if the origin is contained within the simplex.
bool doSimplex(SimplexVertex* simplex, i32& count, Vec3& direction) {
    switch (count) {
        case 2: {
            // Line case
            Vec3 a = simplex[1].point;
            Vec3 b = simplex[0].point;
            Vec3 ab = b - a;
            Vec3 ao = -a;

            if (ab.dot(ao) > 0.0f) {
                direction = ab.cross(ao).cross(ab);
                if (direction.lengthSq() < PHYS_EPS_SQ) {
                    // Origin is on the line segment
                    direction = ab.cross(Vec3::unitX());
                    if (direction.lengthSq() < PHYS_EPS_SQ) {
                        direction = ab.cross(Vec3::unitZ());
                    }
                }
            } else {
                count = 1;
                simplex[0] = simplex[1];
                direction = ao;
            }
            return false;
        }
        case 3: {
            // Triangle case
            Vec3 a = simplex[2].point;
            Vec3 b = simplex[1].point;
            Vec3 c = simplex[0].point;
            Vec3 ab = b - a;
            Vec3 ac = c - a;
            Vec3 ao = -a;
            Vec3 abc = ab.cross(ac);

            if (abc.cross(ac).dot(ao) > 0.0f) {
                if (ac.dot(ao) > 0.0f) {
                    // Region AC
                    simplex[1] = simplex[2];
                    count = 2;
                    direction = ac.cross(ao).cross(ac);
                } else {
                    // Region AB or A
                    if (ab.dot(ao) > 0.0f) {
                        simplex[0] = simplex[1];
                        simplex[1] = simplex[2];
                        count = 2;
                        direction = ab.cross(ao).cross(ab);
                    } else {
                        simplex[0] = simplex[2];
                        count = 1;
                        direction = ao;
                    }
                }
            } else if (ab.cross(abc).dot(ao) > 0.0f) {  // NOLINT
                if (ab.dot(ao) > 0.0f) {
                    simplex[0] = simplex[1];
                    simplex[1] = simplex[2];
                    count = 2;
                    direction = ab.cross(ao).cross(ab);
                } else {
                    simplex[0] = simplex[2];
                    count = 1;
                    direction = ao;
                }
            } else {
                // Origin is within the triangle prism
                if (abc.dot(ao) > 0.0f) {
                    direction = abc;
                } else {
                    // Flip winding
                    SimplexVertex tmp = simplex[0];
                    simplex[0] = simplex[1];
                    simplex[1] = tmp;
                    direction = -abc;
                }
            }
            return false;
        }
        case 4: {
            // Tetrahedron case
            Vec3 a = simplex[3].point;
            Vec3 b = simplex[2].point;
            Vec3 c = simplex[1].point;
            Vec3 d = simplex[0].point;
            Vec3 ao = -a;

            Vec3 ab = b - a, ac = c - a, ad = d - a;
            Vec3 abc = ab.cross(ac);
            Vec3 acd = ac.cross(ad);
            Vec3 adb = ad.cross(ab);

            if (abc.dot(ao) > 0.0f) {
                // In front of ABC — remove D
                simplex[0] = simplex[1];
                simplex[1] = simplex[2];
                simplex[2] = simplex[3];
                count = 3;
                direction = abc;
                return doSimplex(simplex, count, direction);
            }
            if (acd.dot(ao) > 0.0f) {
                // In front of ACD — remove B
                simplex[0] = simplex[0];  // D stays
                simplex[1] = simplex[1];  // C stays
                simplex[2] = simplex[3];  // A stays
                count = 3;
                direction = acd;
                return doSimplex(simplex, count, direction);
            }
            if (adb.dot(ao) > 0.0f) {
                // In front of ADB — remove C
                simplex[1] = simplex[0];  // D
                simplex[0] = simplex[2];  // B
                simplex[2] = simplex[3];  // A
                count = 3;
                direction = adb;
                return doSimplex(simplex, count, direction);
            }

            // Origin is inside the tetrahedron
            return true;
        }
        default:
            return false;
    }
}

}  // anonymous namespace

GjkResult gjkDistance(const ShapeDesc& shapeA, const Transform& transformA,
                     const ShapeDesc& shapeB, const Transform& transformB,
                     GjkSimplex* cachedSimplex) {
    PHYS_PROFILE_SCOPE("GJK");

    GjkResult result;
    result.overlapping = false;
    result.iterations = 0;

    SimplexVertex simplex[4];
    i32 simplexCount = 0;

    // Search direction: initial guess from centers
    Vec3 direction = transformA.position - transformB.position;
    if (direction.lengthSq() < PHYS_EPS_SQ) {
        direction = Vec3::unitX();
    }

    // Warm-start from cached simplex
    if (cachedSimplex && cachedSimplex->size > 0) {
        simplexCount = cachedSimplex->size;
        for (i32 i = 0; i < simplexCount; ++i) {
            simplex[i].point = cachedSimplex->points[i];
            simplex[i].supportA = cachedSimplex->supportA[i];
            simplex[i].supportB = cachedSimplex->supportB[i];
        }
        // Re-derive direction from simplex
        if (simplexCount == 1) {
            direction = -simplex[0].point;
        }
    }

    f32 prevDistSq = PHYS_LARGE;

    for (i32 iter = 0; iter < PHYS_GJK_MAX_ITERS; ++iter) {
        result.iterations = iter + 1;

        SimplexVertex newPoint =
            minkowskiSupport(shapeA, transformA, shapeB, transformB, direction);

        // Check if we've made progress
        f32 vn = newPoint.point.dot(direction);
        if (vn < 0.0f && simplexCount > 0) {
            // No intersection — the new support point is behind the search direction
            // Shapes are separated
            break;
        }

        simplex[simplexCount++] = newPoint;

        if (doSimplex(simplex, simplexCount, direction)) {
            // Origin is inside the simplex — shapes overlap
            result.overlapping = true;
            result.distance = 0.0f;

            // Save simplex for EPA
            if (cachedSimplex) {
                cachedSimplex->size = simplexCount;
                for (i32 i = 0; i < simplexCount; ++i) {
                    cachedSimplex->points[i] = simplex[i].point;
                    cachedSimplex->supportA[i] = simplex[i].supportA;
                    cachedSimplex->supportB[i] = simplex[i].supportB;
                }
            }
            return result;
        }

        // Check for convergence
        f32 distSq = direction.lengthSq();
        if (distSq < PHYS_EPS_SQ || phys_abs(distSq - prevDistSq) < PHYS_EPS_SQ) {
            break;
        }
        prevDistSq = distSq;
    }

    // Compute closest points from the final simplex
    // For a single point, the closest points are the support points
    if (simplexCount >= 1) {
        result.closestA = simplex[0].supportA;
        result.closestB = simplex[0].supportB;
        result.distance = (result.closestA - result.closestB).length();
    }

    // Cache simplex for warm-start
    if (cachedSimplex) {
        cachedSimplex->size = simplexCount;
        for (i32 i = 0; i < simplexCount; ++i) {
            cachedSimplex->points[i] = simplex[i].point;
            cachedSimplex->supportA[i] = simplex[i].supportA;
            cachedSimplex->supportB[i] = simplex[i].supportB;
        }
    }

    return result;
}

}  // namespace impulse
