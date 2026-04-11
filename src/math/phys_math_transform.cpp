// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_transform.cpp — Transform operations (§1.5)                      ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math.h>

namespace impulse {

Transform Transform::compose(const Transform& other) const {
    // this * other: first apply 'other', then 'this'
    Transform result;
    result.rotation = rotation * other.rotation;
    result.scale = scale * other.scale;  // Element-wise scale composition
    result.position = position + rotation.rotate(scale * other.position);
    return result;
}

Transform Transform::invert() const {
    Transform result;
    result.rotation = rotation.conjugate();
    result.scale =
        Vec3(phys_rcp(scale.x()), phys_rcp(scale.y()), phys_rcp(scale.z()));
    result.position = result.rotation.rotate(result.scale * (-position));
    return result;
}

Vec3 Transform::transformPoint(Vec3 p) const {
    // scale → rotate → translate
    return position + rotation.rotate(scale * p);
}

Vec3 Transform::transformDirection(Vec3 d) const {
    // scale → rotate (no translate)
    return rotation.rotate(scale * d);
}

Mat44 Transform::toMat44() const {
    Mat33 rot = rotation.toMat33();
    Mat33 scaled(rot.cols[0] * scale.x(), rot.cols[1] * scale.y(), rot.cols[2] * scale.z());
    return Mat44::fromMat33(scaled, position);
}

}  // namespace impulse
