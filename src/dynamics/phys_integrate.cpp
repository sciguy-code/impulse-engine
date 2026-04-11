// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_integrate.cpp — Symplectic Euler integration (§5.2)                   ║
// ║  Velocity update first, then position. Gyroscopic term for angular vel.    ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_dynamics.h>

#include <cmath>

namespace impulse {

void integrateVelocities(BodyState& state, Vec3 gravity, f32 dt) {
    PHYS_PROFILE_SCOPE("IntegrateVelocities");

    for (u32 i = 0; i < state.count; ++i) {
        if (!state.active[i] || state.isSleeping[i]) continue;
        if (state.bodyType[i] != BodyType::Dynamic) continue;

        f32 im = state.invMass[i];
        if (im <= PHYS_EPS) continue;

        // Linear: v += (gravity * gravityScale + force * invMass) * dt
        state.linearVelocity[i] +=
            (gravity * state.gravityScale[i] + state.force[i] * im) * dt;

        // Angular: ω += I⁻¹ * (τ − ω × (I*ω)) * dt (gyroscopic term)
        // I_world⁻¹ is pre-computed
        Vec3 omega = state.angularVelocity[i];
        Vec3 tau = state.torque[i];

        // Compute I*ω in world space
        // TRADEOFF: We approximate the gyroscopic term using world-space inertia.
        // This is slightly less accurate than using local-space, but avoids an
        // extra transform per body per frame.
        Mat33 inertiaWorld;
        if (state.invInertiaWorld[i].determinant() > PHYS_EPS) {
            inertiaWorld = state.invInertiaWorld[i].inverse();
        } else {
            inertiaWorld = Mat33::identity();
        }
        Vec3 gyroscopic = omega.cross(inertiaWorld * omega);
        state.angularVelocity[i] += state.invInertiaWorld[i] * (tau - gyroscopic) * dt;

        // Clamp velocities
        f32 linSpeed = state.linearVelocity[i].length();
        if (linSpeed > PHYS_MAX_LINEAR_VELOCITY) {
            state.linearVelocity[i] *= PHYS_MAX_LINEAR_VELOCITY / linSpeed;
        }

        f32 angSpeed = state.angularVelocity[i].length();
        if (angSpeed > PHYS_MAX_ANGULAR_VELOCITY) {
            state.angularVelocity[i] *= PHYS_MAX_ANGULAR_VELOCITY / angSpeed;
        }

        // Clear accumulated forces
        state.force[i] = Vec3::zero();
        state.torque[i] = Vec3::zero();
    }
}

void integratePositions(BodyState& state, f32 dt) {
    PHYS_PROFILE_SCOPE("IntegratePositions");

    for (u32 i = 0; i < state.count; ++i) {
        if (!state.active[i] || state.isSleeping[i]) continue;
        if (state.bodyType[i] == BodyType::Static) continue;

        // Position: x += v * dt
        state.position[i] += state.linearVelocity[i] * dt;

        // Quaternion integration: q += 0.5 * [ω, 0] * q * dt, then normalise
        Vec3 omega = state.angularVelocity[i];
        Quaternion q = state.orientation[i];
        Quaternion dq(omega.x() * 0.5f * dt, omega.y() * 0.5f * dt, omega.z() * 0.5f * dt,
                      0.0f);
        Quaternion newQ = Quaternion(q.x() + (dq.w() * q.x() + dq.x() * q.w() +
                                              dq.y() * q.z() - dq.z() * q.y()),
                                    q.y() + (dq.w() * q.y() - dq.x() * q.z() +
                                             dq.y() * q.w() + dq.z() * q.x()),
                                    q.z() + (dq.w() * q.z() + dq.x() * q.y() -
                                             dq.y() * q.x() + dq.z() * q.w()),
                                    q.w() + (dq.w() * q.w() - dq.x() * q.x() -
                                             dq.y() * q.y() - dq.z() * q.z()));
        state.orientation[i] = newQ.normalize();
    }
}

void applyDamping(BodyState& state, f32 dt) {
    for (u32 i = 0; i < state.count; ++i) {
        if (!state.active[i] || state.isSleeping[i]) continue;
        if (state.bodyType[i] != BodyType::Dynamic) continue;

        // Exponential damping: v *= exp(-damping * dt)
        f32 linDamp = std::exp(-state.linearDamping[i] * dt);
        f32 angDamp = std::exp(-state.angularDamping[i] * dt);
        state.linearVelocity[i] *= linDamp;
        state.angularVelocity[i] *= angDamp;
    }
}

void updateWorldInertia(BodyState& state) {
    for (u32 i = 0; i < state.count; ++i) {
        if (!state.active[i]) continue;
        if (state.invMass[i] <= PHYS_EPS) {
            state.invInertiaWorld[i] = Mat33::zero();
            continue;
        }

        // I_world⁻¹ = R * I_local⁻¹ * Rᵀ
        Mat33 rot = state.orientation[i].toMat33();
        state.invInertiaWorld[i] = rot * state.invInertiaLocal[i] * rot.transpose();
    }
}

}  // namespace impulse
