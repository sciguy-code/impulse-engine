// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_world.cpp — PhysWorld simulation context (§9)                         ║
// ║  Orchestrates the full physics pipeline: broadphase → narrowphase →        ║
// ║  islands → solver → integration → sleep.                                   ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_world.h>

#include <chrono>

namespace impulse {

namespace {
f32 nowMs() {
    auto now = std::chrono::high_resolution_clock::now();
    return static_cast<f32>(
        std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count() *
        0.001);
}
}  // namespace

PhysWorld::PhysWorld(const WorldConfig& config, IPhysAllocator& alloc)
    : config_(config),
      alloc_(&alloc),
      frameArena_(config.arenaSize, alloc),
      solver_(alloc),
      jointSolver_(alloc),
      islandBuilder_(alloc),
      taskSystem_(config.threadCount, alloc),
      xpbd_(alloc),
      shapes_(alloc),
      shapeGenerations_(alloc),
      shapeActive_(alloc),
      jointBases_(alloc),
      jointDescs_(alloc),
      jointGenerations_(alloc),
      jointActive_(alloc),
      contacts_(alloc),
      gravity_(config.gravity) {
    bodies_.init(config.maxBodies, alloc);

    // Create broadphase
    if (config.broadphaseType == WorldConfig::BroadphaseType::SAP) {
        broadphase_ = static_cast<IBroadphase*>(
            alloc.allocate(sizeof(SweepAndPrune), alignof(SweepAndPrune)));
        new (broadphase_) SweepAndPrune(alloc);
    } else {
        broadphase_ = static_cast<IBroadphase*>(
            alloc.allocate(sizeof(DynamicBVH), alignof(DynamicBVH)));
        new (broadphase_) DynamicBVH(alloc);
    }

    debugDraw_ = config.debugDraw;
}

PhysWorld::~PhysWorld() {
    if (broadphase_) {
        broadphase_->~IBroadphase();
        alloc_->deallocate(broadphase_);
    }
}

// ── Body API ─────────────────────────────────────────────────────────────────

BodyId PhysWorld::createBody(const BodyDesc& desc) {
    u32 idx = bodies_.add(desc);
    BodyId id = BodyId::make(idx, bodies_.generation[idx]);
    return id;
}

void PhysWorld::destroyBody(BodyId id) {
    u32 idx = resolveBody(id);
    if (idx == ~0u) return;

    // Remove broadphase proxy
    if (bodies_.proxyId[idx].isValid()) {
        broadphase_->removeProxy(bodies_.proxyId[idx]);
    }

    bodies_.remove(idx);
}

void PhysWorld::setPosition(BodyId id, Vec3 pos) {
    u32 idx = resolveBody(id);
    if (idx != ~0u) bodies_.position[idx] = pos;
}

void PhysWorld::setOrientation(BodyId id, Quaternion q) {
    u32 idx = resolveBody(id);
    if (idx != ~0u) bodies_.orientation[idx] = q;
}

void PhysWorld::setLinearVelocity(BodyId id, Vec3 vel) {
    u32 idx = resolveBody(id);
    if (idx != ~0u) bodies_.linearVelocity[idx] = vel;
}

void PhysWorld::setAngularVelocity(BodyId id, Vec3 vel) {
    u32 idx = resolveBody(id);
    if (idx != ~0u) bodies_.angularVelocity[idx] = vel;
}

void PhysWorld::applyForce(BodyId id, Vec3 force) {
    u32 idx = resolveBody(id);
    if (idx != ~0u) {
        bodies_.force[idx] += force;
        if (bodies_.isSleeping[idx]) {
            bodies_.isSleeping[idx] = false;
            bodies_.sleepFrames[idx] = 0;
        }
    }
}

void PhysWorld::applyTorque(BodyId id, Vec3 torque) {
    u32 idx = resolveBody(id);
    if (idx != ~0u) bodies_.torque[idx] += torque;
}

void PhysWorld::applyImpulse(BodyId id, Vec3 impulse, Vec3 worldPoint) {
    u32 idx = resolveBody(id);
    if (idx == ~0u) return;
    bodies_.linearVelocity[idx] += impulse * bodies_.invMass[idx];
    Vec3 r = worldPoint - bodies_.position[idx];
    bodies_.angularVelocity[idx] += bodies_.invInertiaWorld[idx] * r.cross(impulse);
}

Vec3 PhysWorld::getPosition(BodyId id) const {
    u32 idx = resolveBody(id);
    return idx != ~0u ? bodies_.position[idx] : Vec3::zero();
}

Quaternion PhysWorld::getOrientation(BodyId id) const {
    u32 idx = resolveBody(id);
    return idx != ~0u ? bodies_.orientation[idx] : Quaternion::identity();
}

Vec3 PhysWorld::getLinearVelocity(BodyId id) const {
    u32 idx = resolveBody(id);
    return idx != ~0u ? bodies_.linearVelocity[idx] : Vec3::zero();
}

Vec3 PhysWorld::getAngularVelocity(BodyId id) const {
    u32 idx = resolveBody(id);
    return idx != ~0u ? bodies_.angularVelocity[idx] : Vec3::zero();
}

Transform PhysWorld::getTransform(BodyId id) const {
    u32 idx = resolveBody(id);
    if (idx == ~0u) return Transform::identity();
    return Transform(bodies_.position[idx], bodies_.orientation[idx]);
}

bool PhysWorld::isBodyValid(BodyId id) const { return resolveBody(id) != ~0u; }

// ── Shape API ────────────────────────────────────────────────────────────────

ShapeId PhysWorld::createShape(const ShapeDesc& desc) {
    u32 idx = shapes_.size();
    shapes_.pushBack(desc);
    shapeGenerations_.pushBack(0);
    shapeActive_.pushBack(true);
    return ShapeId::make(idx, 0);
}

void PhysWorld::destroyShape(ShapeId id) {
    u32 idx = id.index();
    if (idx < shapes_.size()) {
        shapeActive_[idx] = false;
        shapeGenerations_[idx]++;
    }
}

void PhysWorld::attachShape(BodyId body, ShapeId shape) {
    u32 bodyIdx = resolveBody(body);
    if (bodyIdx == ~0u) return;

    u32 shapeIdx = shape.index();
    if (shapeIdx >= shapes_.size() || !shapeActive_[shapeIdx]) return;

    bodies_.shapeId[bodyIdx] = shape;

    // Compute mass properties from shape
    computeBodyMassProperties(bodies_, bodyIdx, shapes_[shapeIdx]);
    updateWorldInertia(bodies_);

    // Create broadphase proxy
    AABB3 aabb = shapeComputeAABB(shapes_[shapeIdx],
                                   Transform(bodies_.position[bodyIdx], bodies_.orientation[bodyIdx]));
    bodies_.proxyId[bodyIdx] = broadphase_->addProxy(aabb, bodyIdx);
}

// ── Joint API ────────────────────────────────────────────────────────────────

JointId PhysWorld::createJoint(const JointDesc& desc) {
    u32 idx = jointBases_.size();
    JointBase base;
    base.type = desc.type;
    base.id = JointId::make(idx, 0);

    // Extract body IDs from the specific joint desc
    switch (desc.type) {
        case JointType::Fixed:
            base.bodyA = desc.fixed.bodyA;
            base.bodyB = desc.fixed.bodyB;
            base.localAnchorA = desc.fixed.localAnchorA;
            base.localAnchorB = desc.fixed.localAnchorB;
            base.breakForce = desc.fixed.breakForce;
            base.breakTorque = desc.fixed.breakTorque;
            break;
        case JointType::BallAndSocket:
            base.bodyA = desc.ballAndSocket.bodyA;
            base.bodyB = desc.ballAndSocket.bodyB;
            base.localAnchorA = desc.ballAndSocket.localAnchorA;
            base.localAnchorB = desc.ballAndSocket.localAnchorB;
            break;
        case JointType::Hinge:
            base.bodyA = desc.hinge.bodyA;
            base.bodyB = desc.hinge.bodyB;
            base.localAnchorA = desc.hinge.localAnchorA;
            base.localAnchorB = desc.hinge.localAnchorB;
            base.breakForce = desc.hinge.breakForce;
            base.breakTorque = desc.hinge.breakTorque;
            break;
        default:
            break;
    }

    jointBases_.pushBack(base);
    jointDescs_.pushBack(desc);
    jointGenerations_.pushBack(0);
    jointActive_.pushBack(true);

    return base.id;
}

void PhysWorld::destroyJoint(JointId id) {
    u32 idx = id.index();
    if (idx < jointBases_.size()) {
        jointActive_[idx] = false;
        jointGenerations_[idx]++;
    }
}

// ── Simulation ───────────────────────────────────────────────────────────────

void PhysWorld::step(f32 dt) {
    PHYS_PROFILE_SCOPE("PhysWorld::step");
    f32 totalStart = nowMs();

    // Fixed sub-stepping
    accumulator_ += dt;
    i32 substeps = 0;
    while (accumulator_ >= config_.fixedSubstepDt && substeps < config_.maxSubsteps) {
        substep(config_.fixedSubstepDt);
        accumulator_ -= config_.fixedSubstepDt;
        ++substeps;
    }

    // Step XPBD soft body
    if (xpbd_.particles().count > 0) {
        xpbd_.step(dt, gravity_);
    }

    stats_.totalStepMs = nowMs() - totalStart;
}

void PhysWorld::substep(f32 dt) {
    f32 t0 = 0.0f, t1 = 0.0f;

    // 1. Update world-space inertia
    updateWorldInertia(bodies_);

    // 2. Integrate velocities (apply forces + gravity)
    t0 = nowMs();
    integrateVelocities(bodies_, gravity_, dt);
    applyDamping(bodies_, dt);
    stats_.integrationMs = nowMs() - t0;

    // 3. Broadphase
    t0 = nowMs();
    broadphaseUpdate();
    stats_.broadphaseMs = nowMs() - t0;

    // 4. Narrowphase
    t0 = nowMs();
    narrowphaseDispatch();
    stats_.narrowphaseMs = nowMs() - t0;

    // 5. Build islands
    buildIslands();

    // 6. Solver
    t0 = nowMs();
    solveConstraints(dt);
    stats_.solverMs = nowMs() - t0;

    // 7. Integrate positions
    integratePositions(bodies_, dt);

    // 8. Sleep
    handleSleep();

    // 9. Fire events
    fireEvents();

    // 10. Debug render
    if (debugDraw_) debugRender();

    // Update stats
    stats_.bodyCount = bodies_.count;
    u32 activeCount = 0;
    u32 sleepCount = 0;
    for (u32 i = 0; i < bodies_.count; ++i) {
        if (bodies_.active[i] && !bodies_.isSleeping[i]) ++activeCount;
        if (bodies_.isSleeping[i]) ++sleepCount;
    }
    stats_.activeBodyCount = activeCount;
    stats_.sleepingBodies = sleepCount;
    stats_.contactCount = contacts_.size();
    stats_.islandCount = islandBuilder_.islandCount();

    frameArena_.reset();
}

void PhysWorld::broadphaseUpdate() {
    // Update broadphase proxies for moved bodies
    for (u32 i = 0; i < bodies_.count; ++i) {
        if (!bodies_.active[i] || bodies_.isSleeping[i]) continue;
        if (!bodies_.proxyId[i].isValid()) continue;
        if (!bodies_.shapeId[i].isValid()) continue;

        u32 shapeIdx = bodies_.shapeId[i].index();
        AABB3 aabb = shapeComputeAABB(shapes_[shapeIdx],
                                       Transform(bodies_.position[i], bodies_.orientation[i]));
        broadphase_->updateProxy(bodies_.proxyId[i], aabb);
    }

    broadphase_->queryOverlappingPairs(broadphasePairs_);
}

void PhysWorld::narrowphaseDispatch() {
    contacts_.clear();

    for (u32 i = 0; i < broadphasePairs_.current.size(); ++i) {
        auto& pair = broadphasePairs_.current[i];
        u32 bodyA = pair.proxyA.index();
        u32 bodyB = pair.proxyB.index();

        if (bodyA >= bodies_.count || bodyB >= bodies_.count) continue;
        if (!bodies_.active[bodyA] || !bodies_.active[bodyB]) continue;
        if (!bodies_.shapeId[bodyA].isValid() || !bodies_.shapeId[bodyB].isValid()) continue;

        u32 shapeA = bodies_.shapeId[bodyA].index();
        u32 shapeB = bodies_.shapeId[bodyB].index();

        ContactManifold manifold;
        manifold.bodyA = BodyId::make(bodyA, bodies_.generation[bodyA]);
        manifold.bodyB = BodyId::make(bodyB, bodies_.generation[bodyB]);
        manifold.shapeA = bodies_.shapeId[bodyA];
        manifold.shapeB = bodies_.shapeId[bodyB];

        Transform tA(bodies_.position[bodyA], bodies_.orientation[bodyA]);
        Transform tB(bodies_.position[bodyB], bodies_.orientation[bodyB]);

        generateContacts(shapes_[shapeA], tA, shapes_[shapeB], tB, manifold);

        if (manifold.pointCount > 0) {
            contacts_.pushBack(manifold);
        }
    }
}

void PhysWorld::buildIslands() {
    PhysArray<u32> jointBodies(*alloc_);
    for (u32 i = 0; i < jointBases_.size(); ++i) {
        if (!jointActive_[i] || jointBases_[i].broken) continue;
        jointBodies.pushBack(jointBases_[i].bodyA.index());
        jointBodies.pushBack(jointBases_[i].bodyB.index());
    }
    islandBuilder_.build(bodies_.count, contacts_, jointBodies, bodies_.bodyType);
}

void PhysWorld::solveConstraints(f32 dt) {
    solver_.setup(contacts_, bodies_, dt, config_.solver);
    solver_.warmStart(bodies_);

    jointSolver_.setup(jointBases_, jointDescs_, bodies_, dt);
    jointSolver_.warmStart(bodies_);

    // Interleave: contacts → friction → joints per iteration
    for (i32 iter = 0; iter < config_.solver.velocityIterations; ++iter) {
        solver_.solveVelocity(bodies_, 1);
        jointSolver_.solveVelocity(bodies_, 1);
    }

    // Position correction
    solver_.solvePosition(bodies_, config_.solver.positionIterations);
    jointSolver_.solvePosition(bodies_, config_.solver.positionIterations);

    // Store impulses for warm start next frame
    solver_.storeImpulses(contacts_);

    // Check joint breakage
    PhysArray<u32> brokenJoints(*alloc_);
    jointSolver_.checkBreakage(jointBases_, brokenJoints);
    if (eventListener_) {
        for (u32 i = 0; i < brokenJoints.size(); ++i) {
            eventListener_->onJointBreak(jointBases_[brokenJoints[i]].id);
        }
    }
}

void PhysWorld::integrate(f32 dt) {
    integratePositions(bodies_, dt);
}

void PhysWorld::handleSleep() {
    updateSleepState(bodies_);
}

void PhysWorld::fireEvents() {
    if (!eventListener_) return;

    for (u32 i = 0; i < broadphasePairs_.added.size(); ++i) {
        auto& pair = broadphasePairs_.added[i];
        u32 a = pair.proxyA.index(), b = pair.proxyB.index();
        if (a < bodies_.count && b < bodies_.count) {
            // Check corresponding contact manifold
            for (u32 j = 0; j < contacts_.size(); ++j) {
                if ((contacts_[j].bodyA.index() == a && contacts_[j].bodyB.index() == b) ||
                    (contacts_[j].bodyA.index() == b && contacts_[j].bodyB.index() == a)) {
                    if (contacts_[j].pointCount > 0) {
                        eventListener_->onContactBegin(contacts_[j].bodyA, contacts_[j].bodyB,
                                                       contacts_[j].points[0]);
                    }
                    break;
                }
            }
        }
    }

    for (u32 i = 0; i < broadphasePairs_.removed.size(); ++i) {
        auto& pair = broadphasePairs_.removed[i];
        u32 a = pair.proxyA.index(), b = pair.proxyB.index();
        if (a < bodies_.count && b < bodies_.count) {
            eventListener_->onContactEnd(
                BodyId::make(a, bodies_.generation[a]),
                BodyId::make(b, bodies_.generation[b]));
        }
    }
}

void PhysWorld::debugRender() {
    if (!debugDraw_) return;

    // Draw body AABBs
    for (u32 i = 0; i < bodies_.count; ++i) {
        if (!bodies_.active[i]) continue;
        if (!bodies_.shapeId[i].isValid()) continue;

        Color color = bodies_.isSleeping[i] ? Color::grey() : Color::green();
        AABB3 aabb = shapeComputeAABB(shapes_[bodies_.shapeId[i].index()],
                                       Transform(bodies_.position[i], bodies_.orientation[i]));
        debugDraw_->drawAABB(aabb, color);
    }

    // Draw contact normals
    for (u32 i = 0; i < contacts_.size(); ++i) {
        for (u32 j = 0; j < contacts_[i].pointCount; ++j) {
            Vec3 p = contacts_[i].points[j].pointOnA;
            Vec3 n = contacts_[i].points[j].normal;
            debugDraw_->drawArrow(p, p + n * 0.2f, Color::red());
        }
    }
}

// ── Queries ──────────────────────────────────────────────────────────────────

bool PhysWorld::queryRay(const Ray& ray, const RaycastFilter& filter, RaycastHit& hit) const {
    f32 bestT = PHYS_LARGE;
    bool found = false;

    broadphase_->queryRay(ray, PHYS_LARGE, [&](ProxyId proxy) -> bool {
        u32 bodyIdx = proxy.index();
        if (bodyIdx >= bodies_.count || !bodies_.active[bodyIdx]) return true;
        if (!filter.shouldTest(1)) return true;  // Layer check
        if (!bodies_.shapeId[bodyIdx].isValid()) return true;

        u32 shapeIdx = bodies_.shapeId[bodyIdx].index();
        AABB3 aabb = shapeComputeAABB(shapes_[shapeIdx],
                                       Transform(bodies_.position[bodyIdx],
                                                 bodies_.orientation[bodyIdx]));
        f32 t = rayVsAABB(ray, aabb, bestT);
        if (t >= 0.0f && t < bestT) {
            bestT = t;
            hit.point = ray.at(t);
            hit.distance = t;
            hit.bodyId = BodyId::make(bodyIdx, bodies_.generation[bodyIdx]);
            hit.shapeId = bodies_.shapeId[bodyIdx];
            found = true;
        }
        return true;
    });

    return found;
}

void PhysWorld::queryAABB(const AABB3& aabb, const OverlapFilter& filter,
                           PhysArray<OverlapHit>& hits) const {
    hits.clear();
    broadphase_->queryAABB(aabb, [&](ProxyId proxy) -> bool {
        u32 bodyIdx = proxy.index();
        if (bodyIdx < bodies_.count && bodies_.active[bodyIdx]) {
            OverlapHit oh;
            oh.bodyId = BodyId::make(bodyIdx, bodies_.generation[bodyIdx]);
            oh.shapeId = bodies_.shapeId[bodyIdx];
            hits.pushBack(oh);
        }
        PHYS_UNUSED(filter);
        return true;
    });
}

// ── Configuration ────────────────────────────────────────────────────────────

void PhysWorld::setGravity(Vec3 gravity) { gravity_ = gravity; }
Vec3 PhysWorld::getGravity() const { return gravity_; }
void PhysWorld::setEventListener(IPhysEventListener* listener) { eventListener_ = listener; }
void PhysWorld::setDebugDraw(IPhysDebugDraw* draw) { debugDraw_ = draw; }

// ── Serialization ────────────────────────────────────────────────────────────

void PhysWorld::serialize(PhysStream& stream) const {
    stream.write(bodies_.count);
    for (u32 i = 0; i < bodies_.count; ++i) {
        stream.write(bodies_.position[i].x());
        stream.write(bodies_.position[i].y());
        stream.write(bodies_.position[i].z());
        stream.write(bodies_.orientation[i].x());
        stream.write(bodies_.orientation[i].y());
        stream.write(bodies_.orientation[i].z());
        stream.write(bodies_.orientation[i].w());
        stream.write(bodies_.linearVelocity[i].x());
        stream.write(bodies_.linearVelocity[i].y());
        stream.write(bodies_.linearVelocity[i].z());
        stream.write(bodies_.invMass[i]);
        stream.write(static_cast<u8>(bodies_.bodyType[i]));
        stream.write(bodies_.active[i]);
    }
}

void PhysWorld::deserialize(PhysStream& stream) {
    u32 count = stream.read<u32>();
    for (u32 i = 0; i < count; ++i) {
        f32 px = stream.read<f32>(), py = stream.read<f32>(), pz = stream.read<f32>();
        f32 qx = stream.read<f32>(), qy = stream.read<f32>();
        f32 qz = stream.read<f32>(), qw = stream.read<f32>();
        f32 vx = stream.read<f32>(), vy = stream.read<f32>(), vz = stream.read<f32>();
        f32 invMass = stream.read<f32>();
        auto type = static_cast<BodyType>(stream.read<u8>());
        bool active = stream.read<bool>();

        BodyDesc desc;
        desc.position = Vec3(px, py, pz);
        desc.orientation = Quaternion(qx, qy, qz, qw);
        desc.linearVelocity = Vec3(vx, vy, vz);
        desc.type = type;
        createBody(desc);

        PHYS_UNUSED(invMass);
        PHYS_UNUSED(active);
    }
}

u64 PhysWorld::stateHash() const {
    return hashWorldState(bodies_);
}

// ── Internal ─────────────────────────────────────────────────────────────────

u32 PhysWorld::resolveBody(BodyId id) const {
    if (!id.isValid()) return ~0u;
    u32 idx = id.index();
    if (idx >= bodies_.count) return ~0u;
    if (!bodies_.active[idx]) return ~0u;
    if (bodies_.generation[idx] != id.generation()) return ~0u;
    return idx;
}

}  // namespace impulse
