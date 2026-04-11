// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_vec.cpp — Vec3 non-inline method implementations                 ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math.h>

#include <cmath>

namespace impulse {

Vec3 Vec3::slerp(Vec3 b, f32 t) const {
    f32 dotVal = phys_clamp(this->dot(b), -1.0f, 1.0f);

    // For nearly parallel vectors, fall back to lerp
    if (phys_abs(dotVal) > 1.0f - PHYS_EPS) {
        return this->lerp(b, t);
    }

    f32 theta = std::acos(dotVal);
    f32 sinTheta = std::sin(theta);
    f32 sinThetaInv = phys_rcp(sinTheta);

    f32 s0 = std::sin((1.0f - t) * theta) * sinThetaInv;
    f32 s1 = std::sin(t * theta) * sinThetaInv;

    return (*this) * s0 + b * s1;
}

}  // namespace impulse
