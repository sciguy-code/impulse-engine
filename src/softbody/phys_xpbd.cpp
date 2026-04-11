// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_xpbd.cpp — XPBD soft body solver (§10)                               ║
// ║  Particle system with distance and volume constraints.                      ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_xpbd.h>

#include <cmath>

namespace impulse {

XpbdSolver::XpbdSolver(IPhysAllocator& alloc) : alloc_(&alloc), distConstraints_(alloc), volConstraints_(alloc) {
    particles_.position = PhysArray<Vec3>(alloc);
    particles_.predictedPos = PhysArray<Vec3>(alloc);
    particles_.velocity = PhysArray<Vec3>(alloc);
    particles_.invMass = PhysArray<f32>(alloc);
    particles_.pinned = PhysArray<bool>(alloc);
}

void XpbdSolver::init(const Vec3* positions, const f32* masses, u32 count) {
    particles_.count = count;
    particles_.position.resize(count);
    particles_.predictedPos.resize(count);
    particles_.velocity.resize(count);
    particles_.invMass.resize(count);
    particles_.pinned.resize(count, false);

    for (u32 i = 0; i < count; ++i) {
        particles_.position[i] = positions[i];
        particles_.predictedPos[i] = positions[i];
        particles_.velocity[i] = Vec3::zero();
        particles_.invMass[i] = masses[i] > PHYS_EPS ? phys_rcp(masses[i]) : 0.0f;
    }
}

void XpbdSolver::pinParticle(u32 index) {
    particles_.pinned[index] = true;
    particles_.invMass[index] = 0.0f;
}

void XpbdSolver::unpinParticle(u32 index, f32 mass) {
    particles_.pinned[index] = false;
    particles_.invMass[index] = mass > PHYS_EPS ? phys_rcp(mass) : 0.0f;
}

void XpbdSolver::addDistanceConstraint(u32 a, u32 b, f32 compliance, f32 damping) {
    f32 restLen = (particles_.position[a] - particles_.position[b]).length();
    distConstraints_.pushBack({a, b, restLen, compliance, damping});
}

void XpbdSolver::addVolumeConstraint(u32 a, u32 b, u32 c, u32 d, f32 compliance) {
    Vec3 p0 = particles_.position[a];
    Vec3 e1 = particles_.position[b] - p0;
    Vec3 e2 = particles_.position[c] - p0;
    Vec3 e3 = particles_.position[d] - p0;
    f32 vol = e1.dot(e2.cross(e3)) / 6.0f;
    volConstraints_.pushBack({{a, b, c, d}, phys_abs(vol), compliance});
}

PhysArray<u32> XpbdSolver::createClothGrid(u32 rows, u32 cols, f32 spacing, Vec3 origin,
                                            f32 particleMass, f32 stretchCompliance,
                                            f32 shearCompliance) {
    PhysArray<u32> indices(*alloc_);
    u32 startIdx = particles_.count;

    // Create particles
    PhysArray<Vec3> positions(*alloc_);
    PhysArray<f32> masses(*alloc_);
    for (u32 r = 0; r < rows; ++r) {
        for (u32 c = 0; c < cols; ++c) {
            Vec3 pos = origin + Vec3(static_cast<f32>(c) * spacing, 0.0f,
                                     static_cast<f32>(r) * spacing);
            positions.pushBack(pos);
            masses.pushBack(particleMass);
            indices.pushBack(startIdx + r * cols + c);
        }
    }

    init(positions.data(), masses.data(), positions.size());

    // Structural (stretch) constraints — horizontal and vertical
    for (u32 r = 0; r < rows; ++r) {
        for (u32 c = 0; c < cols; ++c) {
            u32 idx = r * cols + c;
            if (c + 1 < cols) addDistanceConstraint(idx, idx + 1, stretchCompliance);
            if (r + 1 < rows) addDistanceConstraint(idx, idx + cols, stretchCompliance);
        }
    }

    // Shear constraints — diagonals
    for (u32 r = 0; r + 1 < rows; ++r) {
        for (u32 c = 0; c + 1 < cols; ++c) {
            u32 idx = r * cols + c;
            addDistanceConstraint(idx, idx + cols + 1, shearCompliance);
            addDistanceConstraint(idx + 1, idx + cols, shearCompliance);
        }
    }

    return indices;
}

void XpbdSolver::step(f32 dt, Vec3 gravity, i32 substeps) {
    PHYS_PROFILE_SCOPE("XPBD::step");
    f32 subDt = dt / static_cast<f32>(substeps);

    for (i32 s = 0; s < substeps; ++s) {
        predict(subDt, gravity);
        solveConstraints(subDt);
        updateVelocities(subDt);
    }
}

void XpbdSolver::predict(f32 dt, Vec3 gravity) {
    for (u32 i = 0; i < particles_.count; ++i) {
        if (particles_.invMass[i] <= PHYS_EPS) {
            particles_.predictedPos[i] = particles_.position[i];
            continue;
        }
        particles_.velocity[i] += gravity * dt;
        particles_.predictedPos[i] = particles_.position[i] + particles_.velocity[i] * dt;
    }
}

void XpbdSolver::solveConstraints(f32 dt) {
    f32 dt2 = dt * dt;

    // Distance constraints
    for (u32 ci = 0; ci < distConstraints_.size(); ++ci) {
        auto& c = distConstraints_[ci];
        Vec3& pA = particles_.predictedPos[c.particleA];
        Vec3& pB = particles_.predictedPos[c.particleB];
        f32 wA = particles_.invMass[c.particleA];
        f32 wB = particles_.invMass[c.particleB];
        f32 wSum = wA + wB;
        if (wSum < PHYS_EPS) continue;

        Vec3 diff = pB - pA;
        f32 dist = diff.length();
        if (dist < PHYS_EPS) continue;

        f32 constraint = dist - c.restLength;
        f32 alpha = c.compliance / dt2;
        f32 lambda = -constraint / (wSum + alpha);

        Vec3 correction = diff * (lambda / dist);
        pA -= correction * wA;
        pB += correction * wB;
    }

    // Volume constraints
    for (u32 ci = 0; ci < volConstraints_.size(); ++ci) {
        auto& c = volConstraints_[ci];
        Vec3& p0 = particles_.predictedPos[c.particles[0]];
        Vec3& p1 = particles_.predictedPos[c.particles[1]];
        Vec3& p2 = particles_.predictedPos[c.particles[2]];
        Vec3& p3 = particles_.predictedPos[c.particles[3]];

        Vec3 e1 = p1 - p0, e2 = p2 - p0, e3 = p3 - p0;
        f32 vol = e1.dot(e2.cross(e3)) / 6.0f;
        f32 constraint = vol - c.restVolume;

        // Gradient computation (approximate)
        Vec3 g0 = (p1 - p2).cross(p3 - p2) / 6.0f;
        Vec3 g1 = (p2 - p0).cross(p3 - p0) / 6.0f;
        Vec3 g2 = (p0 - p1).cross(p3 - p1) / 6.0f;
        Vec3 g3 = (p1 - p0).cross(p2 - p0) / 6.0f;

        f32 w0 = particles_.invMass[c.particles[0]];
        f32 w1 = particles_.invMass[c.particles[1]];
        f32 w2 = particles_.invMass[c.particles[2]];
        f32 w3 = particles_.invMass[c.particles[3]];

        f32 denom = w0 * g0.lengthSq() + w1 * g1.lengthSq() + w2 * g2.lengthSq() +
                    w3 * g3.lengthSq() + c.compliance / dt2;
        if (phys_abs(denom) < PHYS_EPS) continue;

        f32 lambda = -constraint / denom;
        p0 += g0 * (lambda * w0);
        p1 += g1 * (lambda * w1);
        p2 += g2 * (lambda * w2);
        p3 += g3 * (lambda * w3);
    }
}

void XpbdSolver::updateVelocities(f32 dt) {
    f32 invDt = dt > PHYS_EPS ? phys_rcp(dt) : 0.0f;
    for (u32 i = 0; i < particles_.count; ++i) {
        if (particles_.invMass[i] <= PHYS_EPS) continue;
        particles_.velocity[i] = (particles_.predictedPos[i] - particles_.position[i]) * invDt;
        particles_.position[i] = particles_.predictedPos[i];
    }
}

void XpbdSolver::collideWithSphere(Vec3 center, f32 radius) {
    for (u32 i = 0; i < particles_.count; ++i) {
        if (particles_.invMass[i] <= PHYS_EPS) continue;
        Vec3 d = particles_.predictedPos[i] - center;
        f32 dist = d.length();
        if (dist < radius && dist > PHYS_EPS) {
            particles_.predictedPos[i] = center + d * (radius / dist);
        }
    }
}

void XpbdSolver::collideWithPlane(Vec3 normal, f32 d) {
    for (u32 i = 0; i < particles_.count; ++i) {
        if (particles_.invMass[i] <= PHYS_EPS) continue;
        f32 dist = normal.dot(particles_.predictedPos[i]) + d;
        if (dist < 0.0f) {
            particles_.predictedPos[i] -= normal * dist;
        }
    }
}

void XpbdSolver::collideWithAABB(const AABB3& aabb) {
    for (u32 i = 0; i < particles_.count; ++i) {
        if (particles_.invMass[i] <= PHYS_EPS) continue;
        Vec3& p = particles_.predictedPos[i];
        p = p.componentMax(aabb.min);
        p = p.componentMin(aabb.max);
    }
}

}  // namespace impulse
