// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_quat.cpp — Quaternion implementation                             ║
// ║  Storage: {x, y, z, w} in SIMD register.                                   ║
// ║  Shepperd's method for fromMat33, SQUAD for smooth interpolation.           ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math.h>

#include <cmath>

namespace impulse {

Quaternion Quaternion::multiply(Quaternion b) const {
    // Hamilton product:
    // (a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
    //  a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
    //  a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
    //  a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z)

    f32 ax = x(), ay = y(), az = z(), aw = w();
    f32 bx = b.x(), by = b.y(), bz = b.z(), bw = b.w();

    return Quaternion(aw * bx + ax * bw + ay * bz - az * by,
                      aw * by - ax * bz + ay * bw + az * bx,
                      aw * bz + ax * by - ay * bx + az * bw,
                      aw * bw - ax * bx - ay * by - az * bz);
}

Quaternion Quaternion::conjugate() const { return Quaternion(-x(), -y(), -z(), w()); }

Quaternion Quaternion::inverse() const {
    f32 lenSq = lengthSq();
    PHYS_ASSERT(lenSq > PHYS_EPS_SQ);
    f32 invLenSq = phys_rcp(lenSq);
    return Quaternion(-x() * invLenSq, -y() * invLenSq, -z() * invLenSq, w() * invLenSq);
}

Quaternion Quaternion::normalize() const {
    f32 len = length();
    PHYS_ASSERT(len > PHYS_EPS);
    f32 invLen = phys_rcp(len);
    return Quaternion(x() * invLen, y() * invLen, z() * invLen, w() * invLen);
}

Vec3 Quaternion::rotate(Vec3 point) const {
    // Optimised quaternion rotation: q * v * q^(-1)
    // Using the formula: v' = v + 2*w*(q_xyz × v) + 2*(q_xyz × (q_xyz × v))
    Vec3 qv(x(), y(), z());
    Vec3 uv = qv.cross(point);
    Vec3 uuv = qv.cross(uv);
    return point + (uv * w() + uuv) * 2.0f;
}

Vec3 Quaternion::inverseRotate(Vec3 point) const { return conjugate().rotate(point); }

Mat33 Quaternion::toMat33() const {
    f32 qx = x(), qy = y(), qz = z(), qw = w();
    f32 x2 = qx + qx, y2 = qy + qy, z2 = qz + qz;
    f32 xx = qx * x2, xy = qx * y2, xz = qx * z2;
    f32 yy = qy * y2, yz = qy * z2, zz = qz * z2;
    f32 wx = qw * x2, wy = qw * y2, wz = qw * z2;

    return Mat33(Vec3(1.0f - (yy + zz), xy + wz, xz - wy),
                 Vec3(xy - wz, 1.0f - (xx + zz), yz + wx),
                 Vec3(xz + wy, yz - wx, 1.0f - (xx + yy)));
}

Vec3 Quaternion::toAxisAngle() const {
    Quaternion q = (w() < 0.0f) ? Quaternion(-x(), -y(), -z(), -w()) : *this;
    f32 sinHalfAngle = std::sqrt(1.0f - q.w() * q.w());

    if (sinHalfAngle < PHYS_EPS) {
        return Vec3::zero();
    }

    f32 angle = 2.0f * std::acos(phys_clamp(q.w(), -1.0f, 1.0f));
    f32 invSin = phys_rcp(sinHalfAngle);
    return Vec3(q.x() * invSin, q.y() * invSin, q.z() * invSin) * angle;
}

Vec3 Quaternion::toEulerXYZ() const {
    Mat33 m = toMat33();

    f32 sy = -m.at(2, 0);
    f32 cy = std::sqrt(m.at(0, 0) * m.at(0, 0) + m.at(1, 0) * m.at(1, 0));

    f32 rx, ry, rz;
    if (cy > PHYS_EPS) {
        rx = std::atan2(m.at(2, 1), m.at(2, 2));
        ry = std::atan2(sy, cy);
        rz = std::atan2(m.at(1, 0), m.at(0, 0));
    } else {
        rx = std::atan2(-m.at(1, 2), m.at(1, 1));
        ry = std::atan2(sy, cy);
        rz = 0.0f;
    }

    return Vec3(rx, ry, rz);
}

Quaternion Quaternion::identity() { return Quaternion(0.0f, 0.0f, 0.0f, 1.0f); }

Quaternion Quaternion::fromAxisAngle(Vec3 axis, f32 radians) {
    f32 halfAngle = radians * 0.5f;
    f32 s = std::sin(halfAngle);
    Vec3 n = axis.normalizeOrZero();
    return Quaternion(n.x() * s, n.y() * s, n.z() * s, std::cos(halfAngle));
}

Quaternion Quaternion::fromEulerXYZ(f32 rx, f32 ry, f32 rz) {
    f32 cx = std::cos(rx * 0.5f), sx = std::sin(rx * 0.5f);
    f32 cy = std::cos(ry * 0.5f), sy = std::sin(ry * 0.5f);
    f32 cz = std::cos(rz * 0.5f), sz = std::sin(rz * 0.5f);

    return Quaternion(sx * cy * cz - cx * sy * sz, cx * sy * cz + sx * cy * sz,
                      cx * cy * sz - sx * sy * cz, cx * cy * cz + sx * sy * sz);
}

Quaternion Quaternion::fromMat33(const Mat33& m) {
    // Shepperd's method — numerically stable for all rotations
    f32 trace = m.at(0, 0) + m.at(1, 1) + m.at(2, 2);

    f32 qx, qy, qz, qw;

    if (trace > 0.0f) {
        f32 s = std::sqrt(trace + 1.0f) * 2.0f;
        f32 invS = phys_rcp(s);
        qw = 0.25f * s;
        qx = (m.at(2, 1) - m.at(1, 2)) * invS;
        qy = (m.at(0, 2) - m.at(2, 0)) * invS;
        qz = (m.at(1, 0) - m.at(0, 1)) * invS;
    } else if (m.at(0, 0) > m.at(1, 1) && m.at(0, 0) > m.at(2, 2)) {
        f32 s = std::sqrt(1.0f + m.at(0, 0) - m.at(1, 1) - m.at(2, 2)) * 2.0f;
        f32 invS = phys_rcp(s);
        qw = (m.at(2, 1) - m.at(1, 2)) * invS;
        qx = 0.25f * s;
        qy = (m.at(0, 1) + m.at(1, 0)) * invS;
        qz = (m.at(0, 2) + m.at(2, 0)) * invS;
    } else if (m.at(1, 1) > m.at(2, 2)) {
        f32 s = std::sqrt(1.0f + m.at(1, 1) - m.at(0, 0) - m.at(2, 2)) * 2.0f;
        f32 invS = phys_rcp(s);
        qw = (m.at(0, 2) - m.at(2, 0)) * invS;
        qx = (m.at(0, 1) + m.at(1, 0)) * invS;
        qy = 0.25f * s;
        qz = (m.at(1, 2) + m.at(2, 1)) * invS;
    } else {
        f32 s = std::sqrt(1.0f + m.at(2, 2) - m.at(0, 0) - m.at(1, 1)) * 2.0f;
        f32 invS = phys_rcp(s);
        qw = (m.at(1, 0) - m.at(0, 1)) * invS;
        qx = (m.at(0, 2) + m.at(2, 0)) * invS;
        qy = (m.at(1, 2) + m.at(2, 1)) * invS;
        qz = 0.25f * s;
    }

    return Quaternion(qx, qy, qz, qw).normalize();
}

Quaternion Quaternion::slerp(Quaternion a, Quaternion b, f32 t) {
    f32 cosTheta = a.dot(b);

    // Ensure shortest path
    if (cosTheta < 0.0f) {
        b = Quaternion(-b.x(), -b.y(), -b.z(), -b.w());
        cosTheta = -cosTheta;
    }

    // TRADEOFF: When angle < 0.1° (cos > 0.9999985), slerp is numerically
    // unstable. Fall back to normalised lerp which is indistinguishable at
    // this scale.
    if (cosTheta > 0.9999985f) {
        Quaternion result(phys_lerp(a.x(), b.x(), t), phys_lerp(a.y(), b.y(), t),
                          phys_lerp(a.z(), b.z(), t), phys_lerp(a.w(), b.w(), t));
        return result.normalize();
    }

    f32 theta = std::acos(phys_clamp(cosTheta, -1.0f, 1.0f));
    f32 sinTheta = std::sin(theta);
    f32 invSinTheta = phys_rcp(sinTheta);

    f32 s0 = std::sin((1.0f - t) * theta) * invSinTheta;
    f32 s1 = std::sin(t * theta) * invSinTheta;

    return Quaternion(a.x() * s0 + b.x() * s1, a.y() * s0 + b.y() * s1,
                      a.z() * s0 + b.z() * s1, a.w() * s0 + b.w() * s1);
}

Quaternion Quaternion::squad(Quaternion q0, Quaternion q1, Quaternion q2, Quaternion q3, f32 t) {
    // Shoemake's SQUAD: slerp(slerp(q1,q2,t), slerp(s1,s2,t), 2t(1-t))
    // where s1 and s2 are intermediate control quaternions

    // Compute inner quadrangle points
    auto innerPoint = [](Quaternion qPrev, Quaternion qCurr, Quaternion qNext) -> Quaternion {
        Quaternion qInv = qCurr.conjugate();
        Quaternion a = qInv * qNext;
        Quaternion b = qInv * qPrev;

        // Log of quaternion (approximation for small rotations)
        Vec3 logA = a.toAxisAngle() * 0.25f;
        Vec3 logB = b.toAxisAngle() * 0.25f;

        Vec3 sum = (logA + logB) * -0.25f;
        Quaternion exp =
            Quaternion::fromAxisAngle(sum.normalizeOrZero(), sum.length());

        return qCurr * exp;
    };

    Quaternion s1 = innerPoint(q0, q1, q2);
    Quaternion s2 = innerPoint(q1, q2, q3);

    Quaternion slerp1 = slerp(q1, q2, t);
    Quaternion slerp2 = slerp(s1, s2, t);

    return slerp(slerp1, slerp2, 2.0f * t * (1.0f - t));
}

}  // namespace impulse
