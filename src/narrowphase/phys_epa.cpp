// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_epa.cpp — Expanding Polytope Algorithm (§3.2)                         ║
// ║  Triggered when GJK reports penetration. Returns penetration depth/normal.  ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_narrowphase.h>

#include <cmath>

namespace impulse {

namespace {

struct EpaFace {
    u32 a, b, c;
    Vec3 normal;
    f32 distance;
};

Vec3 computeFaceNormal(Vec3 a, Vec3 b, Vec3 c) {
    Vec3 ab = b - a;
    Vec3 ac = c - a;
    return ab.cross(ac).normalizeOrZero();
}

}  // anonymous namespace

EpaResult epaGetDepth(const ShapeDesc& shapeA, const Transform& transformA,
                      const ShapeDesc& shapeB, const Transform& transformB,
                      const GjkSimplex& simplex) {
    PHYS_PROFILE_SCOPE("EPA");

    EpaResult result;
    result.valid = false;
    result.depth = 0.0f;

    if (simplex.size < 4) {
        // TRADEOFF: EPA requires a tetrahedron as starting polytope.
        // If GJK produced fewer vertices, we can't run EPA reliably.
        // Return a best-guess result based on available data.
        result.normal = Vec3::unitY();
        result.depth = PHYS_EPS;
        result.pointOnA = simplex.size > 0 ? simplex.supportA[0] : transformA.position;
        result.pointOnB = simplex.size > 0 ? simplex.supportB[0] : transformB.position;
        result.valid = (simplex.size > 0);
        return result;
    }

    // Build initial polytope from GJK simplex (tetrahedron)
    Vec3 vertices[256];
    Vec3 supportA[256];
    Vec3 supportB[256];
    u32 vertCount = 4;

    for (u32 i = 0; i < 4; ++i) {
        vertices[i] = simplex.points[i];
        supportA[i] = simplex.supportA[i];
        supportB[i] = simplex.supportB[i];
    }

    // Initial faces (CCW winding with origin inside)
    EpaFace faces[PHYS_EPA_MAX_FACES];
    u32 faceCount = 0;

    // Ensure correct winding: the normal of each face should point away from origin
    auto addFace = [&](u32 a, u32 b, u32 c) {
        if (faceCount >= PHYS_EPA_MAX_FACES) return;
        Vec3 n = computeFaceNormal(vertices[a], vertices[b], vertices[c]);
        f32 d = n.dot(vertices[a]);
        if (d < 0.0f) {
            n = -n;
            d = -d;
            faces[faceCount] = {a, c, b, n, d};
        } else {
            faces[faceCount] = {a, b, c, n, d};
        }
        ++faceCount;
    };

    addFace(0, 1, 2);
    addFace(0, 2, 3);
    addFace(0, 3, 1);
    addFace(1, 3, 2);

    for (i32 iter = 0; iter < PHYS_EPA_MAX_ITERS; ++iter) {
        // Find the closest face to the origin
        u32 closestFace = 0;
        f32 closestDist = faces[0].distance;

        for (u32 i = 1; i < faceCount; ++i) {
            if (faces[i].distance < closestDist) {
                closestDist = faces[i].distance;
                closestFace = i;
            }
        }

        // Get support point in the direction of the closest face normal
        Vec3 searchDir = faces[closestFace].normal;
        Vec3 newSupportA = shapeSupport(shapeA, transformA, searchDir);
        Vec3 newSupportB = shapeSupport(shapeB, transformB, -searchDir);
        Vec3 newPoint = newSupportA - newSupportB;

        f32 dist = newPoint.dot(searchDir);

        // Convergence check
        if (dist - closestDist < PHYS_EPS) {
            // We've converged — the closest face gives us the penetration info
            result.normal = faces[closestFace].normal;
            result.depth = closestDist;

            // Compute contact point by projecting origin onto the closest face
            // Barycentric interpolation of support points
            u32 fa = faces[closestFace].a;
            u32 fb = faces[closestFace].b;
            u32 fc = faces[closestFace].c;

            Vec3 v0 = vertices[fb] - vertices[fa];
            Vec3 v1 = vertices[fc] - vertices[fa];
            Vec3 v2 = -vertices[fa];  // Origin - a

            f32 d00 = v0.dot(v0);
            f32 d01 = v0.dot(v1);
            f32 d11 = v1.dot(v1);
            f32 d20 = v2.dot(v0);
            f32 d21 = v2.dot(v1);
            f32 denom = d00 * d11 - d01 * d01;

            if (phys_abs(denom) > PHYS_EPS) {
                f32 invDen = phys_rcp(denom);
                f32 baryV = (d11 * d20 - d01 * d21) * invDen;
                f32 baryW = (d00 * d21 - d01 * d20) * invDen;
                f32 baryU = 1.0f - baryV - baryW;

                result.pointOnA =
                    supportA[fa] * baryU + supportA[fb] * baryV + supportA[fc] * baryW;
                result.pointOnB =
                    supportB[fa] * baryU + supportB[fb] * baryV + supportB[fc] * baryW;
            } else {
                result.pointOnA = supportA[fa];
                result.pointOnB = supportB[fa];
            }

            result.valid = true;
            return result;
        }

        // Add new vertex
        if (vertCount >= 256) break;  // Polytope too large
        u32 newVertIdx = vertCount++;
        vertices[newVertIdx] = newPoint;
        supportA[newVertIdx] = newSupportA;
        supportB[newVertIdx] = newSupportB;

        // Remove faces visible from the new point and create new faces
        // (Horizon edge tracking)
        struct Edge {
            u32 a, b;
        };
        Edge horizon[128];
        u32 horizonCount = 0;

        bool faceVisible[PHYS_EPA_MAX_FACES];
        for (u32 i = 0; i < faceCount; ++i) {
            faceVisible[i] = faces[i].normal.dot(newPoint - vertices[faces[i].a]) > 0.0f;
        }

        // Find horizon edges (edges shared by exactly one visible face)
        for (u32 i = 0; i < faceCount; ++i) {
            if (!faceVisible[i]) continue;

            Edge faceEdges[3] = {{faces[i].a, faces[i].b},
                                 {faces[i].b, faces[i].c},
                                 {faces[i].c, faces[i].a}};

            for (auto& edge : faceEdges) {
                bool edgeShared = false;
                for (u32 j = 0; j < faceCount; ++j) {
                    if (j == i || faceVisible[j]) continue;
                    // Check if face j shares this edge (reversed)
                    if ((faces[j].a == edge.b && faces[j].b == edge.a) ||
                        (faces[j].b == edge.b && faces[j].c == edge.a) ||
                        (faces[j].c == edge.b && faces[j].a == edge.a)) {
                        edgeShared = true;
                        break;
                    }
                }
                if (edgeShared && horizonCount < 128) {
                    horizon[horizonCount++] = edge;
                }
            }
        }

        // Remove visible faces (compact)
        u32 newFaceCount = 0;
        for (u32 i = 0; i < faceCount; ++i) {
            if (!faceVisible[i]) {
                faces[newFaceCount++] = faces[i];
            }
        }
        faceCount = newFaceCount;

        // Create new faces from horizon edges to new vertex
        for (u32 i = 0; i < horizonCount; ++i) {
            if (faceCount >= PHYS_EPA_MAX_FACES) break;
            addFace(horizon[i].a, horizon[i].b, newVertIdx);
        }
    }

    // Failed to converge — return best available result
    if (faceCount > 0) {
        u32 closestFace = 0;
        f32 closestDist = faces[0].distance;
        for (u32 i = 1; i < faceCount; ++i) {
            if (faces[i].distance < closestDist) {
                closestDist = faces[i].distance;
                closestFace = i;
            }
        }
        result.normal = faces[closestFace].normal;
        result.depth = closestDist;
        result.pointOnA = supportA[faces[closestFace].a];
        result.pointOnB = supportB[faces[closestFace].a];
        result.valid = true;
    }

    return result;
}

}  // namespace impulse
