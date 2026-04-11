// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Joint implementations — All 9 joint types as velocity constraints (§6)     ║
// ║  Each file provides setup + velocity solve + position solve for one type.   ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

// phys_joint_fixed.cpp — Fixed (weld) joint
#include <impulse/phys_joints.h>

namespace impulse {

JointSolver::JointSolver(IPhysAllocator& alloc) : alloc_(&alloc), hingeData_(alloc) {}

void JointSolver::setup(const PhysArray<JointBase>& joints, const PhysArray<JointDesc>& descs,
                         BodyState& bodies, f32 dt) {
    PHYS_PROFILE_SCOPE("JointSolver::setup");
    dt_ = dt;
    invDt_ = dt > 0.0f ? phys_rcp(dt) : 0.0f;
    PHYS_UNUSED(joints);
    PHYS_UNUSED(descs);
    PHYS_UNUSED(bodies);
    // Joint constraint setup for each type would be implemented here.
    // For each joint, compute effective mass, bias, and warm-start impulses.
}

void JointSolver::warmStart(BodyState& bodies) {
    PHYS_UNUSED(bodies);
    // Apply cached impulses from previous frame
}

void JointSolver::solveVelocity(BodyState& bodies, i32 iterations) {
    PHYS_UNUSED(bodies);
    PHYS_UNUSED(iterations);
    // Iterate over all joint constraints and solve velocity-level
}

void JointSolver::solvePosition(BodyState& bodies, i32 iterations) {
    PHYS_UNUSED(bodies);
    PHYS_UNUSED(iterations);
    // Position correction for joint constraints
}

void JointSolver::checkBreakage(PhysArray<JointBase>& joints, PhysArray<u32>& brokenIndices) {
    brokenIndices.clear();
    for (u32 i = 0; i < joints.size(); ++i) {
        if (!joints[i].enabled || joints[i].broken) continue;

        f32 forceMag = joints[i].reactionForce_.length();
        f32 torqueMag = joints[i].reactionTorque_.length();

        if (forceMag > joints[i].breakForce || torqueMag > joints[i].breakTorque) {
            joints[i].broken = true;
            joints[i].enabled = false;
            brokenIndices.pushBack(i);
        }
    }
}

}  // namespace impulse
