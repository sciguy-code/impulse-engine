#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_world.h — PhysWorld top-level simulation context (§9)                 ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_broadphase.h>
#include <impulse/phys_debug.h>
#include <impulse/phys_determinism.h>
#include <impulse/phys_dynamics.h>
#include <impulse/phys_events.h>
#include <impulse/phys_islands.h>
#include <impulse/phys_joints.h>
#include <impulse/phys_narrowphase.h>
#include <impulse/phys_serialize.h>
#include <impulse/phys_solver.h>
#include <impulse/phys_task.h>
#include <impulse/phys_xpbd.h>

namespace impulse {

// ── World Configuration ─────────────────────────────────────────────────────

struct WorldConfig {
    Vec3 gravity = Vec3::gravity();
    u32 maxBodies = 65536;
    u32 maxShapes = 65536;
    u32 maxJoints = 16384;
    u32 maxContacts = 65536;

    SolverConfig solver;

    // Broadphase type
    enum class BroadphaseType { DBVH, SAP };
    BroadphaseType broadphaseType = BroadphaseType::DBVH;

    // Memory
    usize arenaSize = 16 * 1024 * 1024;  // 16 MB per-frame arena

    // Threading
    u32 threadCount = 0;  // 0 = auto-detect

    // Sub-stepping
    f32 fixedSubstepDt = PHYS_DEFAULT_SUBSTEP_DT;
    i32 maxSubsteps = 8;

    // CCD
    bool enableCCD = true;

    // Debug
    IPhysDebugDraw* debugDraw = nullptr;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysWorld — Top-level simulation context (§9)                              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class PhysWorld {
public:
    explicit PhysWorld(const WorldConfig& config = WorldConfig(),
                       IPhysAllocator& alloc = PhysMallocAllocator::instance());
    ~PhysWorld();

    PhysWorld(const PhysWorld&) = delete;
    PhysWorld& operator=(const PhysWorld&) = delete;

    // ── Body API ────────────────────────────────────────────────────────────

    [[nodiscard]] BodyId createBody(const BodyDesc& desc);
    void destroyBody(BodyId id);

    void setPosition(BodyId id, Vec3 pos);
    void setOrientation(BodyId id, Quaternion q);
    void setLinearVelocity(BodyId id, Vec3 vel);
    void setAngularVelocity(BodyId id, Vec3 vel);
    void applyForce(BodyId id, Vec3 force);
    void applyTorque(BodyId id, Vec3 torque);
    void applyImpulse(BodyId id, Vec3 impulse, Vec3 worldPoint);

    [[nodiscard]] Vec3 getPosition(BodyId id) const;
    [[nodiscard]] Quaternion getOrientation(BodyId id) const;
    [[nodiscard]] Vec3 getLinearVelocity(BodyId id) const;
    [[nodiscard]] Vec3 getAngularVelocity(BodyId id) const;
    [[nodiscard]] Transform getTransform(BodyId id) const;
    [[nodiscard]] bool isBodyValid(BodyId id) const;

    // ── Shape API ───────────────────────────────────────────────────────────

    [[nodiscard]] ShapeId createShape(const ShapeDesc& desc);
    void destroyShape(ShapeId id);
    void attachShape(BodyId body, ShapeId shape);

    // ── Joint API ───────────────────────────────────────────────────────────

    [[nodiscard]] JointId createJoint(const JointDesc& desc);
    void destroyJoint(JointId id);

    // ── Simulation ──────────────────────────────────────────────────────────

    void step(f32 dt);

    // ── Queries ─────────────────────────────────────────────────────────────

    [[nodiscard]] bool queryRay(const Ray& ray, const RaycastFilter& filter,
                                RaycastHit& hit) const;
    void queryAABB(const AABB3& aabb, const OverlapFilter& filter,
                   PhysArray<OverlapHit>& hits) const;

    // ── Configuration ───────────────────────────────────────────────────────

    void setGravity(Vec3 gravity);
    [[nodiscard]] Vec3 getGravity() const;

    void setEventListener(IPhysEventListener* listener);
    void setDebugDraw(IPhysDebugDraw* debugDraw);

    // ── Serialization ───────────────────────────────────────────────────────

    void serialize(PhysStream& stream) const;
    void deserialize(PhysStream& stream);

    // ── Diagnostics ─────────────────────────────────────────────────────────

    [[nodiscard]] const PhysStats& stats() const { return stats_; }
    [[nodiscard]] u64 stateHash() const;

    // ── XPBD Soft Body ──────────────────────────────────────────────────────

    [[nodiscard]] XpbdSolver& xpbd() { return xpbd_; }
    [[nodiscard]] const XpbdSolver& xpbd() const { return xpbd_; }

    // ── Internal Access (for debug/test) ─────────────────────────────────────

    [[nodiscard]] const BodyState& bodyState() const { return bodies_; }
    [[nodiscard]] const IBroadphase& broadphase() const { return *broadphase_; }
    [[nodiscard]] const PhysArray<ContactManifold>& contacts() const { return contacts_; }

private:
    void substep(f32 dt);
    void broadphaseUpdate();
    void narrowphaseDispatch();
    void buildIslands();
    void solveConstraints(f32 dt);
    void integrate(f32 dt);
    void handleSleep();
    void fireEvents();
    void debugRender();

    // Validate and resolve body index from handle
    [[nodiscard]] u32 resolveBody(BodyId id) const;

    WorldConfig config_;
    IPhysAllocator* alloc_;
    PhysArena frameArena_;

    // Subsystems
    BodyState bodies_;
    IBroadphase* broadphase_ = nullptr;
    ConstraintSolver solver_;
    JointSolver jointSolver_;
    IslandBuilder islandBuilder_;
    TaskSystem taskSystem_;
    XpbdSolver xpbd_;

    // Shape storage
    PhysArray<ShapeDesc> shapes_;
    PhysArray<u16> shapeGenerations_;
    PhysArray<bool> shapeActive_;

    // Joint storage
    PhysArray<JointBase> jointBases_;
    PhysArray<JointDesc> jointDescs_;
    PhysArray<u16> jointGenerations_;
    PhysArray<bool> jointActive_;

    // Contact storage
    PhysArray<ContactManifold> contacts_;
    PairList broadphasePairs_;

    // Event state
    IPhysEventListener* eventListener_ = nullptr;
    IPhysDebugDraw* debugDraw_ = nullptr;
    PhysStats stats_;

    // Handle management
    u32 nextBodyIndex_ = 0;
    u32 nextShapeIndex_ = 0;
    u32 nextJointIndex_ = 0;

    Vec3 gravity_;
    f32 accumulator_ = 0.0f;  // Sub-step time accumulator
};

}  // namespace impulse
