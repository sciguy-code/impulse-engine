// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_pgs.cpp — PGS velocity constraint solver (§4)                        ║
// ║  Sequential Impulse with warm starting and Coulomb friction.                ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_solver.h>

#include <cmath>

namespace impulse {

ConstraintSolver::ConstraintSolver(IPhysAllocator& alloc)
    : alloc_(&alloc), velConstraints_(alloc), posConstraints_(alloc) {}

void ConstraintSolver::setup(const PhysArray<ContactManifold>& manifolds, BodyState& bodies,
                              f32 dt, const SolverConfig& config) {
    PHYS_PROFILE_SCOPE("Solver::setup");

    config_ = config;
    dt_ = dt;
    invDt_ = dt > 0.0f ? phys_rcp(dt) : 0.0f;

    velConstraints_.clear();
    posConstraints_.clear();

    for (u32 mi = 0; mi < manifolds.size(); ++mi) {
        const ContactManifold& m = manifolds[mi];
        if (m.pointCount == 0) continue;

        u32 bodyA = m.bodyA.index();
        u32 bodyB = m.bodyB.index();

        VelocityConstraint vc;
        vc.bodyA = bodyA;
        vc.bodyB = bodyB;
        vc.normal = m.normal;
        vc.friction = m.friction;
        vc.restitution = m.restitution;
        vc.pointCount = m.pointCount;

        // Compute tangent vectors (Erin Catto's method)
        if (phys_abs(vc.normal.x()) >= 0.57735f) {
            vc.tangent1 = Vec3(vc.normal.y(), -vc.normal.x(), 0.0f).normalize();
        } else {
            vc.tangent1 = Vec3(0.0f, vc.normal.z(), -vc.normal.y()).normalize();
        }
        vc.tangent2 = vc.normal.cross(vc.tangent1);

        f32 invMassA = bodies.invMass[bodyA];
        f32 invMassB = bodies.invMass[bodyB];
        const Mat33& invIA = bodies.invInertiaWorld[bodyA];
        const Mat33& invIB = bodies.invInertiaWorld[bodyB];

        for (u32 pi = 0; pi < m.pointCount; ++pi) {
            const ContactPoint& cp = m.points[pi];
            VelocityConstraint::PointData& pt = vc.points[pi];

            pt.rA = cp.pointOnA - bodies.position[bodyA];
            pt.rB = cp.pointOnB - bodies.position[bodyB];

            // Effective mass for normal constraint:
            // M_eff = 1 / (invMassA + invMassB + (invIA * (rA × n)) × rA · n +
            //              (invIB * (rB × n)) × rB · n)
            Vec3 rnA = pt.rA.cross(vc.normal);
            Vec3 rnB = pt.rB.cross(vc.normal);
            f32 kn = invMassA + invMassB + (invIA * rnA).cross(pt.rA).dot(vc.normal) +
                     (invIB * rnB).cross(pt.rB).dot(vc.normal);
            pt.normalMass = kn > PHYS_EPS ? phys_rcp(kn) : 0.0f;

            // Effective mass for friction constraints
            Vec3 rt1A = pt.rA.cross(vc.tangent1);
            Vec3 rt1B = pt.rB.cross(vc.tangent1);
            f32 kt1 = invMassA + invMassB + (invIA * rt1A).cross(pt.rA).dot(vc.tangent1) +
                       (invIB * rt1B).cross(pt.rB).dot(vc.tangent1);
            pt.tangent1Mass = kt1 > PHYS_EPS ? phys_rcp(kt1) : 0.0f;

            Vec3 rt2A = pt.rA.cross(vc.tangent2);
            Vec3 rt2B = pt.rB.cross(vc.tangent2);
            f32 kt2 = invMassA + invMassB + (invIA * rt2A).cross(pt.rA).dot(vc.tangent2) +
                       (invIB * rt2B).cross(pt.rB).dot(vc.tangent2);
            pt.tangent2Mass = kt2 > PHYS_EPS ? phys_rcp(kt2) : 0.0f;

            // Restitution velocity bias
            Vec3 velA = bodies.linearVelocity[bodyA] +
                        bodies.angularVelocity[bodyA].cross(pt.rA);
            Vec3 velB = bodies.linearVelocity[bodyB] +
                        bodies.angularVelocity[bodyB].cross(pt.rB);
            f32 relVelN = (velB - velA).dot(vc.normal);

            pt.velocityBias = 0.0f;
            if (relVelN < -1.0f) {
                pt.velocityBias = -vc.restitution * relVelN;
            }

            // Baumgarte stabilisation bias
            if (cp.penetration > config_.slop) {
                pt.velocityBias += config_.baumgarteBeta * invDt_ *
                                   phys_max(0.0f, cp.penetration - config_.slop);
            }

            // Warm-start impulses from manifold
            pt.normalImpulse = cp.normalImpulse * config_.warmStartScale;
            pt.tangent1Impulse = cp.tangent1Impulse * config_.warmStartScale;
            pt.tangent2Impulse = cp.tangent2Impulse * config_.warmStartScale;
        }

        velConstraints_.pushBack(vc);

        // Position constraints
        for (u32 pi = 0; pi < m.pointCount; ++pi) {
            PositionConstraint pc;
            pc.bodyA = bodyA;
            pc.bodyB = bodyB;
            pc.penetration = m.points[pi].penetration;
            pc.localNormal = m.normal;
            pc.localPointA = m.points[pi].pointOnA - bodies.position[bodyA];
            pc.localPointB = m.points[pi].pointOnB - bodies.position[bodyB];
            posConstraints_.pushBack(pc);
        }
    }
}

void ConstraintSolver::warmStart(BodyState& bodies) {
    PHYS_PROFILE_SCOPE("Solver::warmStart");

    for (u32 ci = 0; ci < velConstraints_.size(); ++ci) {
        VelocityConstraint& vc = velConstraints_[ci];

        for (u32 pi = 0; pi < vc.pointCount; ++pi) {
            auto& pt = vc.points[pi];
            Vec3 impulse = vc.normal * pt.normalImpulse + vc.tangent1 * pt.tangent1Impulse +
                           vc.tangent2 * pt.tangent2Impulse;

            bodies.linearVelocity[vc.bodyA] -= impulse * bodies.invMass[vc.bodyA];
            bodies.angularVelocity[vc.bodyA] -=
                bodies.invInertiaWorld[vc.bodyA] * pt.rA.cross(impulse);
            bodies.linearVelocity[vc.bodyB] += impulse * bodies.invMass[vc.bodyB];
            bodies.angularVelocity[vc.bodyB] +=
                bodies.invInertiaWorld[vc.bodyB] * pt.rB.cross(impulse);
        }
    }
}

void ConstraintSolver::solveVelocity(BodyState& bodies, i32 iterations) {
    PHYS_PROFILE_SCOPE("Solver::solveVelocity");

    for (i32 iter = 0; iter < iterations; ++iter) {
        // Solve contacts → friction (order improves convergence)
        for (u32 ci = 0; ci < velConstraints_.size(); ++ci) {
            VelocityConstraint& vc = velConstraints_[ci];

            for (u32 pi = 0; pi < vc.pointCount; ++pi) {
                solveNormalConstraint(vc, vc.points[pi], bodies);
            }
            for (u32 pi = 0; pi < vc.pointCount; ++pi) {
                solveFrictionConstraint(vc, vc.points[pi], bodies);
            }
        }
    }
}

void ConstraintSolver::solveNormalConstraint(VelocityConstraint& vc,
                                              VelocityConstraint::PointData& pt,
                                              BodyState& bodies) {
    Vec3 velA =
        bodies.linearVelocity[vc.bodyA] + bodies.angularVelocity[vc.bodyA].cross(pt.rA);
    Vec3 velB =
        bodies.linearVelocity[vc.bodyB] + bodies.angularVelocity[vc.bodyB].cross(pt.rB);

    f32 relVelN = (velB - velA).dot(vc.normal);

    f32 lambda = pt.normalMass * (-(relVelN - pt.velocityBias));

    // Clamp: accumulated impulse must be non-negative (only push, never pull)
    f32 oldImpulse = pt.normalImpulse;
    pt.normalImpulse = phys_max(0.0f, pt.normalImpulse + lambda);
    lambda = pt.normalImpulse - oldImpulse;

    Vec3 impulse = vc.normal * lambda;

    bodies.linearVelocity[vc.bodyA] -= impulse * bodies.invMass[vc.bodyA];
    bodies.angularVelocity[vc.bodyA] -=
        bodies.invInertiaWorld[vc.bodyA] * pt.rA.cross(impulse);
    bodies.linearVelocity[vc.bodyB] += impulse * bodies.invMass[vc.bodyB];
    bodies.angularVelocity[vc.bodyB] +=
        bodies.invInertiaWorld[vc.bodyB] * pt.rB.cross(impulse);
}

void ConstraintSolver::solveFrictionConstraint(VelocityConstraint& vc,
                                                VelocityConstraint::PointData& pt,
                                                BodyState& bodies) {
    f32 maxFriction = vc.friction * pt.normalImpulse;

    Vec3 velA =
        bodies.linearVelocity[vc.bodyA] + bodies.angularVelocity[vc.bodyA].cross(pt.rA);
    Vec3 velB =
        bodies.linearVelocity[vc.bodyB] + bodies.angularVelocity[vc.bodyB].cross(pt.rB);
    Vec3 relVel = velB - velA;

    // Tangent 1
    f32 vt1 = relVel.dot(vc.tangent1);
    f32 lambda1 = pt.tangent1Mass * (-vt1);
    f32 oldT1 = pt.tangent1Impulse;
    pt.tangent1Impulse = phys_clamp(pt.tangent1Impulse + lambda1, -maxFriction, maxFriction);
    lambda1 = pt.tangent1Impulse - oldT1;

    // Tangent 2
    f32 vt2 = relVel.dot(vc.tangent2);
    f32 lambda2 = pt.tangent2Mass * (-vt2);
    f32 oldT2 = pt.tangent2Impulse;
    pt.tangent2Impulse = phys_clamp(pt.tangent2Impulse + lambda2, -maxFriction, maxFriction);
    lambda2 = pt.tangent2Impulse - oldT2;

    Vec3 impulse = vc.tangent1 * lambda1 + vc.tangent2 * lambda2;

    bodies.linearVelocity[vc.bodyA] -= impulse * bodies.invMass[vc.bodyA];
    bodies.angularVelocity[vc.bodyA] -=
        bodies.invInertiaWorld[vc.bodyA] * pt.rA.cross(impulse);
    bodies.linearVelocity[vc.bodyB] += impulse * bodies.invMass[vc.bodyB];
    bodies.angularVelocity[vc.bodyB] +=
        bodies.invInertiaWorld[vc.bodyB] * pt.rB.cross(impulse);
}

void ConstraintSolver::solvePosition(BodyState& bodies, i32 iterations) {
    PHYS_PROFILE_SCOPE("Solver::solvePosition");

    for (i32 iter = 0; iter < iterations; ++iter) {
        for (u32 ci = 0; ci < posConstraints_.size(); ++ci) {
            PositionConstraint& pc = posConstraints_[ci];

            Vec3 pA = bodies.position[pc.bodyA] + pc.localPointA;
            Vec3 pB = bodies.position[pc.bodyB] + pc.localPointB;

            Vec3 d = pB - pA;
            f32 penetration = -d.dot(pc.localNormal);

            f32 correction =
                phys_clamp(PHYS_BAUMGARTE_POS_BETA * (penetration - config_.slop),
                           -config_.maxCorrection, config_.maxCorrection);

            if (correction <= 0.0f) continue;

            f32 invMassA = bodies.invMass[pc.bodyA];
            f32 invMassB = bodies.invMass[pc.bodyB];
            f32 totalInvMass = invMassA + invMassB;
            if (totalInvMass < PHYS_EPS) continue;

            Vec3 push = pc.localNormal * (correction / totalInvMass);
            bodies.position[pc.bodyA] -= push * invMassA;
            bodies.position[pc.bodyB] += push * invMassB;
        }
    }
}

void ConstraintSolver::storeImpulses(PhysArray<ContactManifold>& manifolds) {
    u32 vcIdx = 0;
    for (u32 mi = 0; mi < manifolds.size(); ++mi) {
        ContactManifold& m = manifolds[mi];
        if (m.pointCount == 0 || vcIdx >= velConstraints_.size()) continue;

        const VelocityConstraint& vc = velConstraints_[vcIdx++];
        for (u32 pi = 0; pi < m.pointCount; ++pi) {
            m.points[pi].normalImpulse = vc.points[pi].normalImpulse;
            m.points[pi].tangent1Impulse = vc.points[pi].tangent1Impulse;
            m.points[pi].tangent2Impulse = vc.points[pi].tangent2Impulse;
        }
    }
}

}  // namespace impulse
