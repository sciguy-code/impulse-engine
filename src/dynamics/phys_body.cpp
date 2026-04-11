// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_body.cpp — Body state management (§5.1)                               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_dynamics.h>

namespace impulse {

void BodyState::init(u32 maxBodies, IPhysAllocator& alloc) {
    capacity = maxBodies;
    position = PhysArray<Vec3>(maxBodies, alloc);
    orientation = PhysArray<Quaternion>(maxBodies, alloc);
    linearVelocity = PhysArray<Vec3>(maxBodies, alloc);
    angularVelocity = PhysArray<Vec3>(maxBodies, alloc);
    force = PhysArray<Vec3>(maxBodies, alloc);
    torque = PhysArray<Vec3>(maxBodies, alloc);
    invMass = PhysArray<f32>(maxBodies, alloc);
    invInertiaLocal = PhysArray<Mat33>(maxBodies, alloc);
    invInertiaWorld = PhysArray<Mat33>(maxBodies, alloc);
    bodyType = PhysArray<BodyType>(maxBodies, alloc);
    linearDamping = PhysArray<f32>(maxBodies, alloc);
    angularDamping = PhysArray<f32>(maxBodies, alloc);
    gravityScale = PhysArray<f32>(maxBodies, alloc);
    sleepEnergy = PhysArray<f32>(maxBodies, alloc);
    sleepFrames = PhysArray<i32>(maxBodies, alloc);
    isSleeping = PhysArray<bool>(maxBodies, alloc);
    allowSleep = PhysArray<bool>(maxBodies, alloc);
    shapeId = PhysArray<ShapeId>(maxBodies, alloc);
    proxyId = PhysArray<ProxyId>(maxBodies, alloc);
    islandId = PhysArray<u32>(maxBodies, alloc);
    generation = PhysArray<u16>(maxBodies, alloc);
    active = PhysArray<bool>(maxBodies, alloc);
    userData = PhysArray<void*>(maxBodies, alloc);
}

u32 BodyState::add(const BodyDesc& desc) {
    PHYS_ASSERT(count < capacity);
    u32 idx = count++;

    if (idx >= position.size()) {
        position.resize(idx + 1);
        orientation.resize(idx + 1);
        linearVelocity.resize(idx + 1);
        angularVelocity.resize(idx + 1);
        force.resize(idx + 1);
        torque.resize(idx + 1);
        invMass.resize(idx + 1);
        invInertiaLocal.resize(idx + 1);
        invInertiaWorld.resize(idx + 1);
        bodyType.resize(idx + 1);
        linearDamping.resize(idx + 1);
        angularDamping.resize(idx + 1);
        gravityScale.resize(idx + 1);
        sleepEnergy.resize(idx + 1);
        sleepFrames.resize(idx + 1);
        isSleeping.resize(idx + 1);
        allowSleep.resize(idx + 1);
        shapeId.resize(idx + 1, ShapeId::invalid());
        proxyId.resize(idx + 1, ProxyId::invalid());
        islandId.resize(idx + 1, 0);
        generation.resize(idx + 1);
        active.resize(idx + 1);
        userData.resize(idx + 1);
    }

    position[idx] = desc.position;
    orientation[idx] = desc.orientation;
    linearVelocity[idx] = desc.linearVelocity;
    angularVelocity[idx] = desc.angularVelocity;
    force[idx] = Vec3::zero();
    torque[idx] = Vec3::zero();
    bodyType[idx] = desc.type;
    linearDamping[idx] = desc.linearDamping;
    angularDamping[idx] = desc.angularDamping;
    gravityScale[idx] = desc.gravityScale;

    // Set mass based on body type
    if (desc.type == BodyType::Static || desc.type == BodyType::Kinematic) {
        invMass[idx] = 0.0f;
        invInertiaLocal[idx] = Mat33::zero();
    } else {
        invMass[idx] = 1.0f;  // Default 1kg; updated when shape is attached
        invInertiaLocal[idx] = Mat33::makeScale(Vec3(1.0f));
    }
    invInertiaWorld[idx] = invInertiaLocal[idx];

    sleepEnergy[idx] = 1.0f;
    sleepFrames[idx] = 0;
    isSleeping[idx] = false;
    allowSleep[idx] = desc.allowSleep;
    generation[idx] = 0;
    active[idx] = true;
    userData[idx] = desc.userData;

    return idx;
}

void BodyState::remove(u32 index) {
    PHYS_ASSERT(index < count);
    active[index] = false;
    generation[index]++;
}

}  // namespace impulse
