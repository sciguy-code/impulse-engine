#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_solver.h — PGS Constraint Solver (§4)                                ║
// ║  Sequential Impulse with Baumgarte stabilisation, warm starting,            ║
// ║  position correction, and sub-stepping.                                     ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_dynamics.h>
#include <impulse/phys_narrowphase.h>

namespace impulse {

// ── Velocity Constraint (internal solver representation) ─────────────────────

struct VelocityConstraint {
    // Body indices
    u32 bodyA;
    u32 bodyB;

    // Contact geometry
    Vec3 normal;
    Vec3 tangent1;
    Vec3 tangent2;

    // Per-contact-point data
    struct PointData {
        Vec3 rA;              // Contact point relative to body A CoM
        Vec3 rB;              // Contact point relative to body B CoM
        f32 normalMass;       // Effective mass for normal constraint
        f32 tangent1Mass;     // Effective mass for friction constraint 1
        f32 tangent2Mass;     // Effective mass for friction constraint 2
        f32 velocityBias;     // Restitution bias
        f32 normalImpulse;    // Accumulated normal impulse
        f32 tangent1Impulse;  // Accumulated friction impulse 1
        f32 tangent2Impulse;  // Accumulated friction impulse 2
    };

    PointData points[PHYS_MANIFOLD_MAX_POINTS];
    u32 pointCount;

    f32 friction;
    f32 restitution;
};

// ── Position Constraint (for position correction pass) ──────────────────────

struct PositionConstraint {
    u32 bodyA;
    u32 bodyB;
    Vec3 localPointA;
    Vec3 localPointB;
    Vec3 localNormal;
    f32 penetration;
};

// ── Solver Configuration ────────────────────────────────────────────────────

struct SolverConfig {
    i32 velocityIterations = PHYS_DEFAULT_VELOCITY_ITERS;
    i32 positionIterations = PHYS_DEFAULT_POSITION_ITERS;
    f32 baumgarteBeta = PHYS_BAUMGARTE_BETA;
    f32 slop = PHYS_SLOP;
    f32 maxCorrection = PHYS_MAX_CORRECTION;
    f32 warmStartScale = 1.0f;  // Scale factor for warm-start impulses
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  ConstraintSolver — PGS velocity + position solver (§4.2, §4.3)            ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class ConstraintSolver {
public:
    explicit ConstraintSolver(IPhysAllocator& alloc = PhysMallocAllocator::instance());

    /// Prepare constraints from contact manifolds.
    void setup(const PhysArray<ContactManifold>& manifolds, BodyState& bodies, f32 dt,
               const SolverConfig& config);

    /// Pre-apply warm-start impulses from previous frame.
    void warmStart(BodyState& bodies);

    /// Run velocity iterations (PGS).
    void solveVelocity(BodyState& bodies, i32 iterations);

    /// Run position correction iterations.
    void solvePosition(BodyState& bodies, i32 iterations);

    /// Store impulses back into manifolds for next-frame warm start.
    void storeImpulses(PhysArray<ContactManifold>& manifolds);

    /// Access velocity constraints for debug visualisation.
    [[nodiscard]] const PhysArray<VelocityConstraint>& velocityConstraints() const {
        return velConstraints_;
    }

private:
    void solveNormalConstraint(VelocityConstraint& vc, VelocityConstraint::PointData& pt,
                               BodyState& bodies);
    void solveFrictionConstraint(VelocityConstraint& vc, VelocityConstraint::PointData& pt,
                                  BodyState& bodies);

    IPhysAllocator* alloc_;
    PhysArray<VelocityConstraint> velConstraints_;
    PhysArray<PositionConstraint> posConstraints_;
    SolverConfig config_;
    f32 dt_ = 0.0f;
    f32 invDt_ = 0.0f;
};

}  // namespace impulse
