#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_joints.h — All 9 joint types as velocity constraints (§6)             ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_dynamics.h>

namespace impulse {

// ── Joint Base Data ──────────────────────────────────────────────────────────

struct JointBase {
    JointId id = JointId::invalid();
    JointType type = JointType::Fixed;
    BodyId bodyA = BodyId::invalid();
    BodyId bodyB = BodyId::invalid();

    Vec3 localAnchorA = Vec3::zero();
    Vec3 localAnchorB = Vec3::zero();
    Quaternion referenceFrameA = Quaternion::identity();
    Quaternion referenceFrameB = Quaternion::identity();

    f32 breakForce = PHYS_LARGE;
    f32 breakTorque = PHYS_LARGE;
    bool broken = false;
    bool enabled = true;

    // Cached reaction forces
    Vec3 reactionForce_ = Vec3::zero();
    Vec3 reactionTorque_ = Vec3::zero();

    [[nodiscard]] Vec3 reactionForce() const { return reactionForce_; }
    [[nodiscard]] Vec3 reactionTorque() const { return reactionTorque_; }
};

// ── Joint Descriptors ────────────────────────────────────────────────────────

struct FixedJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    Quaternion referenceFrameA = Quaternion::identity();
    Quaternion referenceFrameB = Quaternion::identity();
    f32 breakForce = PHYS_LARGE;
    f32 breakTorque = PHYS_LARGE;
};

struct BallAndSocketJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    f32 breakForce = PHYS_LARGE;
};

struct HingeJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    Vec3 localAxisA = Vec3::unitX();
    Vec3 localAxisB = Vec3::unitX();
    bool enableLimit = false;
    f32 lowerLimit = 0.0f;
    f32 upperLimit = 0.0f;
    bool enableMotor = false;
    f32 motorSpeed = 0.0f;
    f32 maxMotorTorque = 0.0f;
    f32 breakForce = PHYS_LARGE;
    f32 breakTorque = PHYS_LARGE;
};

struct SliderJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    Vec3 localAxisA = Vec3::unitX();
    bool enableLimit = false;
    f32 lowerLimit = 0.0f;
    f32 upperLimit = 0.0f;
    bool enableMotor = false;
    f32 motorSpeed = 0.0f;
    f32 maxMotorForce = 0.0f;
    f32 breakForce = PHYS_LARGE;
};

struct ConeJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    Vec3 localAxisA = Vec3::unitY();
    Vec3 localAxisB = Vec3::unitY();
    f32 halfConeAngle = PHYS_HALF_PI;
    f32 breakForce = PHYS_LARGE;
    f32 breakTorque = PHYS_LARGE;
};

struct DistanceJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    f32 minDistance = 0.0f;
    f32 maxDistance = PHYS_LARGE;
    f32 stiffness = 0.0f;   // Spring stiffness (0 = rigid)
    f32 damping = 0.0f;     // Spring damping
    f32 breakForce = PHYS_LARGE;
};

struct PulleyJointDesc {
    BodyId bodyA, bodyB;
    Vec3 localAnchorA, localAnchorB;
    Vec3 groundAnchorA;
    Vec3 groundAnchorB;
    f32 ratio = 1.0f;
    f32 breakForce = PHYS_LARGE;
};

struct GearJointDesc {
    JointId jointA;  // Must be Hinge or Slider
    JointId jointB;  // Must be Hinge or Slider
    f32 ratio = 1.0f;
};

struct MotorJointDesc {
    BodyId bodyA, bodyB;
    Vec3 linearOffset = Vec3::zero();
    Quaternion angularOffset = Quaternion::identity();
    f32 maxForce = 1.0f;
    f32 maxTorque = 1.0f;
    f32 correctionFactor = 0.3f;
};

// ── Unified Joint Descriptor ─────────────────────────────────────────────────

struct JointDesc {
    JointType type = JointType::Fixed;

    union {
        FixedJointDesc fixed;
        BallAndSocketJointDesc ballAndSocket;
        HingeJointDesc hinge;
        SliderJointDesc slider;
        ConeJointDesc cone;
        DistanceJointDesc distance;
        PulleyJointDesc pulley;
        GearJointDesc gear;
        MotorJointDesc motor;
    };

    JointDesc() { fixed = {}; }
};

// ── Joint Solver Interface ───────────────────────────────────────────────────

class JointSolver {
public:
    explicit JointSolver(IPhysAllocator& alloc = PhysMallocAllocator::instance());

    void setup(const PhysArray<JointBase>& joints, const PhysArray<JointDesc>& descs,
               BodyState& bodies, f32 dt);

    void warmStart(BodyState& bodies);
    void solveVelocity(BodyState& bodies, i32 iterations);
    void solvePosition(BodyState& bodies, i32 iterations);

    /// Check for joint breakage. Returns indices of broken joints.
    void checkBreakage(PhysArray<JointBase>& joints, PhysArray<u32>& brokenIndices);

private:
    IPhysAllocator* alloc_;
    f32 dt_ = 0.0f;
    f32 invDt_ = 0.0f;

    // Internal constraint data per joint type
    struct HingeData {
        Mat33 effectiveMass;
        Vec3 bias;
        Vec3 impulse;
        f32 motorImpulse;
        f32 lowerImpulse, upperImpulse;
    };
    PhysArray<HingeData> hingeData_;

    // (Similar data structs for other joint types omitted for brevity;
    //  each joint type gets its own preparation + solve pass)
};

}  // namespace impulse
