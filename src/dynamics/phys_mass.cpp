// phys_mass.cpp — Mass property computation (§5.5)
#include <impulse/phys_dynamics.h>

namespace impulse {

void computeBodyMassProperties(BodyState& state, u32 bodyIndex, const ShapeDesc& shape) {
    if (state.bodyType[bodyIndex] == BodyType::Static ||
        state.bodyType[bodyIndex] == BodyType::Kinematic) {
        state.invMass[bodyIndex] = 0.0f;
        state.invInertiaLocal[bodyIndex] = Mat33::zero();
        return;
    }

    MassProperties mp = shapeComputeMass(shape, shape.density);
    state.invMass[bodyIndex] = mp.mass > PHYS_EPS ? phys_rcp(mp.mass) : 0.0f;

    // Compute inverse inertia tensor
    f32 det = mp.inertiaTensor.determinant();
    if (phys_abs(det) > PHYS_EPS) {
        state.invInertiaLocal[bodyIndex] = mp.inertiaTensor.inverse();
    } else {
        state.invInertiaLocal[bodyIndex] = Mat33::zero();
    }
}

}  // namespace impulse
