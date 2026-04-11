// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_mat.cpp — Mat33/Mat44 implementations                            ║
// ║  Column-major storage (OpenGL convention). FMA-optimised multiplies.         ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math.h>

#include <cmath>

namespace impulse {

// ══════════════════════════════════════════════════════════════════════════════
//  Mat33 Implementation
// ══════════════════════════════════════════════════════════════════════════════

Mat33 Mat33::transpose() const {
    return Mat33(Vec3(cols[0].x(), cols[1].x(), cols[2].x()),
                 Vec3(cols[0].y(), cols[1].y(), cols[2].y()),
                 Vec3(cols[0].z(), cols[1].z(), cols[2].z()));
}

f32 Mat33::determinant() const {
    return cols[0].x() * (cols[1].y() * cols[2].z() - cols[1].z() * cols[2].y()) -
           cols[1].x() * (cols[0].y() * cols[2].z() - cols[0].z() * cols[2].y()) +
           cols[2].x() * (cols[0].y() * cols[1].z() - cols[0].z() * cols[1].y());
}

Mat33 Mat33::inverse() const {
    // Cramer's rule for 3×3
    Vec3 c0 = cols[1].cross(cols[2]);
    Vec3 c1 = cols[2].cross(cols[0]);
    Vec3 c2 = cols[0].cross(cols[1]);

    f32 det = cols[0].dot(c0);
    PHYS_ASSERT(phys_abs(det) > PHYS_EPS);

    f32 invDet = phys_rcp(det);

    // Transpose of cofactor matrix, scaled by 1/det
    return Mat33(Vec3(c0.x(), c1.x(), c2.x()) * invDet, Vec3(c0.y(), c1.y(), c2.y()) * invDet,
                 Vec3(c0.z(), c1.z(), c2.z()) * invDet);
}

Mat33 Mat33::orthonormalise() const {
    // Gram-Schmidt orthonormalisation
    Vec3 u0 = cols[0].normalize();
    Vec3 u1 = (cols[1] - u0 * u0.dot(cols[1])).normalize();
    Vec3 u2 = u0.cross(u1);  // Already normalised if u0,u1 are orthonormal
    return Mat33(u0, u1, u2);
}

Mat33 Mat33::identity() { return Mat33(); }

Mat33 Mat33::zero() { return Mat33(Vec3::zero(), Vec3::zero(), Vec3::zero()); }

Mat33 Mat33::makeScale(Vec3 s) {
    return Mat33(Vec3(s.x(), 0.0f, 0.0f), Vec3(0.0f, s.y(), 0.0f), Vec3(0.0f, 0.0f, s.z()));
}

Mat33 Mat33::makeScale(f32 s) { return makeScale(Vec3(s, s, s)); }

Mat33 Mat33::makeRotX(f32 radians) {
    f32 c = std::cos(radians);
    f32 s = std::sin(radians);
    return Mat33(Vec3(1.0f, 0.0f, 0.0f), Vec3(0.0f, c, s), Vec3(0.0f, -s, c));
}

Mat33 Mat33::makeRotY(f32 radians) {
    f32 c = std::cos(radians);
    f32 s = std::sin(radians);
    return Mat33(Vec3(c, 0.0f, -s), Vec3(0.0f, 1.0f, 0.0f), Vec3(s, 0.0f, c));
}

Mat33 Mat33::makeRotZ(f32 radians) {
    f32 c = std::cos(radians);
    f32 s = std::sin(radians);
    return Mat33(Vec3(c, s, 0.0f), Vec3(-s, c, 0.0f), Vec3(0.0f, 0.0f, 1.0f));
}

Mat33 Mat33::makeAxisAngle(Vec3 axis, f32 radians) {
    f32 c = std::cos(radians);
    f32 s = std::sin(radians);
    f32 t = 1.0f - c;

    f32 x = axis.x(), y = axis.y(), z = axis.z();

    return Mat33(Vec3(t * x * x + c, t * x * y + s * z, t * x * z - s * y),
                 Vec3(t * x * y - s * z, t * y * y + c, t * y * z + s * x),
                 Vec3(t * x * z + s * y, t * y * z - s * x, t * z * z + c));
}

Mat33 Mat33::makeSkew(Vec3 v) {
    return Mat33(Vec3(0.0f, v.z(), -v.y()), Vec3(-v.z(), 0.0f, v.x()),
                 Vec3(v.y(), -v.x(), 0.0f));
}

Mat33 Mat33::makeOuter(Vec3 a, Vec3 b) {
    return Mat33(a * b.x(), a * b.y(), a * b.z());
}

// ══════════════════════════════════════════════════════════════════════════════
//  Mat44 Implementation
// ══════════════════════════════════════════════════════════════════════════════

Mat44::Mat44()
    : cols{Vec4(1.0f, 0.0f, 0.0f, 0.0f), Vec4(0.0f, 1.0f, 0.0f, 0.0f),
           Vec4(0.0f, 0.0f, 1.0f, 0.0f), Vec4(0.0f, 0.0f, 0.0f, 1.0f)} {}

f32 Mat44::at(i32 row, i32 col) const {
    PHYS_ASSERT(row >= 0 && row < 4 && col >= 0 && col < 4);
    PHYS_SIMD_ALIGNED f32 data[4];
    simd::store4(data, cols[col].v);
    return data[row];
}

Vec4 Mat44::operator*(Vec4 v) const {
    PhysSimdFloat4 x = simd::splat4(v.x());
    PhysSimdFloat4 y = simd::splat4(v.y());
    PhysSimdFloat4 z = simd::splat4(v.z());
    PhysSimdFloat4 w = simd::splat4(v.w());
    PhysSimdFloat4 result = simd::mul4(cols[0].v, x);
    result = simd::fmadd4(cols[1].v, y, result);
    result = simd::fmadd4(cols[2].v, z, result);
    result = simd::fmadd4(cols[3].v, w, result);
    return Vec4(result);
}

Mat44 Mat44::operator*(const Mat44& b) const {
    return Mat44((*this) * b.cols[0], (*this) * b.cols[1], (*this) * b.cols[2],
                 (*this) * b.cols[3]);
}

Mat44 Mat44::transpose() const {
    return Mat44(Vec4(at(0, 0), at(0, 1), at(0, 2), at(0, 3)),
                 Vec4(at(1, 0), at(1, 1), at(1, 2), at(1, 3)),
                 Vec4(at(2, 0), at(2, 1), at(2, 2), at(2, 3)),
                 Vec4(at(3, 0), at(3, 1), at(3, 2), at(3, 3)));
}

f32 Mat44::determinant() const {
    // Laplace expansion along first row
    f32 a00 = at(0, 0), a01 = at(0, 1), a02 = at(0, 2), a03 = at(0, 3);
    f32 a10 = at(1, 0), a11 = at(1, 1), a12 = at(1, 2), a13 = at(1, 3);
    f32 a20 = at(2, 0), a21 = at(2, 1), a22 = at(2, 2), a23 = at(2, 3);
    f32 a30 = at(3, 0), a31 = at(3, 1), a32 = at(3, 2), a33 = at(3, 3);

    f32 s0 = a00 * a11 - a10 * a01;
    f32 s1 = a00 * a12 - a10 * a02;
    f32 s2 = a00 * a13 - a10 * a03;
    f32 s3 = a01 * a12 - a11 * a02;
    f32 s4 = a01 * a13 - a11 * a03;
    f32 s5 = a02 * a13 - a12 * a03;

    f32 c5 = a22 * a33 - a32 * a23;
    f32 c4 = a21 * a33 - a31 * a23;
    f32 c3 = a21 * a32 - a31 * a22;
    f32 c2 = a20 * a33 - a30 * a23;
    f32 c1 = a20 * a32 - a30 * a22;
    f32 c0 = a20 * a31 - a30 * a21;

    return s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * c0;
}

Mat44 Mat44::inverse() const {
    // Gauss-Jordan elimination with cofactor approach
    f32 a00 = at(0, 0), a01 = at(0, 1), a02 = at(0, 2), a03 = at(0, 3);
    f32 a10 = at(1, 0), a11 = at(1, 1), a12 = at(1, 2), a13 = at(1, 3);
    f32 a20 = at(2, 0), a21 = at(2, 1), a22 = at(2, 2), a23 = at(2, 3);
    f32 a30 = at(3, 0), a31 = at(3, 1), a32 = at(3, 2), a33 = at(3, 3);

    f32 s0 = a00 * a11 - a10 * a01;
    f32 s1 = a00 * a12 - a10 * a02;
    f32 s2 = a00 * a13 - a10 * a03;
    f32 s3 = a01 * a12 - a11 * a02;
    f32 s4 = a01 * a13 - a11 * a03;
    f32 s5 = a02 * a13 - a12 * a03;

    f32 c5 = a22 * a33 - a32 * a23;
    f32 c4 = a21 * a33 - a31 * a23;
    f32 c3 = a21 * a32 - a31 * a22;
    f32 c2 = a20 * a33 - a30 * a23;
    f32 c1 = a20 * a32 - a30 * a22;
    f32 c0 = a20 * a31 - a30 * a21;

    f32 det = s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * c0;
    PHYS_ASSERT(phys_abs(det) > PHYS_EPS);
    f32 invDet = phys_rcp(det);

    Mat44 result;
    result.cols[0] = Vec4((a11 * c5 - a12 * c4 + a13 * c3) * invDet,
                          (-a01 * c5 + a02 * c4 - a03 * c3) * invDet,
                          (a31 * s5 - a32 * s4 + a33 * s3) * invDet,
                          (-a21 * s5 + a22 * s4 - a23 * s3) * invDet);
    result.cols[1] = Vec4((-a10 * c5 + a12 * c2 - a13 * c1) * invDet,
                          (a00 * c5 - a02 * c2 + a03 * c1) * invDet,
                          (-a30 * s5 + a32 * s2 - a33 * s1) * invDet,
                          (a20 * s5 - a22 * s2 + a23 * s1) * invDet);
    result.cols[2] = Vec4((a10 * c4 - a11 * c2 + a13 * c0) * invDet,
                          (-a00 * c4 + a01 * c2 - a03 * c0) * invDet,
                          (a30 * s4 - a31 * s2 + a33 * s0) * invDet,
                          (-a20 * s4 + a21 * s2 - a23 * s0) * invDet);
    result.cols[3] = Vec4((-a10 * c3 + a11 * c1 - a12 * c0) * invDet,
                          (a00 * c3 - a01 * c1 + a02 * c0) * invDet,
                          (-a30 * s3 + a31 * s1 - a32 * s0) * invDet,
                          (a20 * s3 - a21 * s1 + a22 * s0) * invDet);
    return result;
}

Mat33 Mat44::toMat33() const {
    return Mat33(cols[0].xyz(), cols[1].xyz(), cols[2].xyz());
}

Mat44 Mat44::identity() { return Mat44(); }

Mat44 Mat44::makeTranslation(Vec3 t) {
    Mat44 m;
    m.cols[3] = Vec4(t, 1.0f);
    return m;
}

Mat44 Mat44::makeScale(Vec3 s) {
    Mat44 m;
    m.cols[0] = Vec4(s.x(), 0.0f, 0.0f, 0.0f);
    m.cols[1] = Vec4(0.0f, s.y(), 0.0f, 0.0f);
    m.cols[2] = Vec4(0.0f, 0.0f, s.z(), 0.0f);
    m.cols[3] = Vec4(0.0f, 0.0f, 0.0f, 1.0f);
    return m;
}

Mat44 Mat44::makeRotX(f32 radians) {
    Mat33 r = Mat33::makeRotX(radians);
    return fromMat33(r);
}

Mat44 Mat44::makeRotY(f32 radians) {
    Mat33 r = Mat33::makeRotY(radians);
    return fromMat33(r);
}

Mat44 Mat44::makeRotZ(f32 radians) {
    Mat33 r = Mat33::makeRotZ(radians);
    return fromMat33(r);
}

Mat44 Mat44::makeAxisAngle(Vec3 axis, f32 radians) {
    return fromMat33(Mat33::makeAxisAngle(axis, radians));
}

Mat44 Mat44::makeLookAt(Vec3 eye, Vec3 target, Vec3 up) {
    Vec3 f = (target - eye).normalize();
    Vec3 r = f.cross(up).normalize();
    Vec3 u = r.cross(f);

    Mat44 result;
    result.cols[0] = Vec4(r.x(), u.x(), -f.x(), 0.0f);
    result.cols[1] = Vec4(r.y(), u.y(), -f.y(), 0.0f);
    result.cols[2] = Vec4(r.z(), u.z(), -f.z(), 0.0f);
    result.cols[3] = Vec4(-r.dot(eye), -u.dot(eye), f.dot(eye), 1.0f);
    return result;
}

Mat44 Mat44::makePerspective(f32 fovY, f32 aspect, f32 nearPlane, f32 farPlane) {
    f32 tanHalfFov = std::tan(fovY * 0.5f);

    Mat44 result;
    result.cols[0] = Vec4(phys_rcp(aspect * tanHalfFov), 0.0f, 0.0f, 0.0f);
    result.cols[1] = Vec4(0.0f, phys_rcp(tanHalfFov), 0.0f, 0.0f);
    result.cols[2] = Vec4(0.0f, 0.0f, -(farPlane + nearPlane) / (farPlane - nearPlane), -1.0f);
    result.cols[3] =
        Vec4(0.0f, 0.0f, -(2.0f * farPlane * nearPlane) / (farPlane - nearPlane), 0.0f);
    return result;
}

Mat44 Mat44::makeOrtho(f32 left, f32 right, f32 bottom, f32 top, f32 nearPlane, f32 farPlane) {
    Mat44 result;
    result.cols[0] = Vec4(2.0f / (right - left), 0.0f, 0.0f, 0.0f);
    result.cols[1] = Vec4(0.0f, 2.0f / (top - bottom), 0.0f, 0.0f);
    result.cols[2] = Vec4(0.0f, 0.0f, -2.0f / (farPlane - nearPlane), 0.0f);
    result.cols[3] = Vec4(-(right + left) / (right - left), -(top + bottom) / (top - bottom),
                          -(farPlane + nearPlane) / (farPlane - nearPlane), 1.0f);
    return result;
}

Mat44 Mat44::fromMat33(const Mat33& m, Vec3 translation) {
    Mat44 result;
    result.cols[0] = Vec4(m.cols[0], 0.0f);
    result.cols[1] = Vec4(m.cols[1], 0.0f);
    result.cols[2] = Vec4(m.cols[2], 0.0f);
    result.cols[3] = Vec4(translation, 1.0f);
    return result;
}

}  // namespace impulse
