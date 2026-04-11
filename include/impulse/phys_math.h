#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math.h — Vec3, Vec4, Mat33, Mat44, Quaternion, Transform              ║
// ║  16-byte aligned SIMD types. All operations inlined, [[nodiscard]].         ║
// ║  Part of the Impulse Physics Engine (§1.2–§1.5)                             ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math_scalar.h>
#include <impulse/phys_math_simd.h>

#include <cmath>

namespace impulse {

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Vec3 — 3D vector stored in a 128-bit SIMD register (w=0)                   ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct PHYS_SIMD_ALIGNED Vec3 {
    PhysSimdFloat4 v;

    // ── Constructors ────────────────────────────────────────────────────────
    Vec3() : v(simd::zero4()) {}
    explicit Vec3(f32 scalar) : v(simd::set4(scalar, scalar, scalar, 0.0f)) {}
    Vec3(f32 x, f32 y, f32 z) : v(simd::set4(x, y, z, 0.0f)) {}
    explicit Vec3(PhysSimdFloat4 raw) : v(raw) {}

    // ── Component Access ────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE f32 x() const { return simd::getX(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 y() const { return simd::getY(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 z() const { return simd::getZ(v); }

    [[nodiscard]] PHYS_FORCEINLINE f32 operator[](i32 i) const {
        PHYS_ASSERT(i >= 0 && i < 3);
        PHYS_SIMD_ALIGNED f32 data[4];
        simd::store4(data, v);
        return data[i];
    }

    // ── Arithmetic Operators ─────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator+(Vec3 b) const {
        return Vec3(simd::add4(v, b.v));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator-(Vec3 b) const {
        return Vec3(simd::sub4(v, b.v));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator*(Vec3 b) const {
        return Vec3(simd::mul4(v, b.v));  // element-wise
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator/(Vec3 b) const {
        return Vec3(simd::div4(v, b.v));  // element-wise
    }

    // Scalar operations
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator*(f32 s) const {
        return Vec3(simd::mul4(v, simd::splat4(s)));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator/(f32 s) const {
        return Vec3(simd::mul4(v, simd::splat4(phys_rcp(s))));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator-() const { return Vec3(simd::neg4(v)); }

    PHYS_FORCEINLINE Vec3& operator+=(Vec3 b) { v = simd::add4(v, b.v); return *this; }
    PHYS_FORCEINLINE Vec3& operator-=(Vec3 b) { v = simd::sub4(v, b.v); return *this; }
    PHYS_FORCEINLINE Vec3& operator*=(f32 s) { v = simd::mul4(v, simd::splat4(s)); return *this; }
    PHYS_FORCEINLINE Vec3& operator/=(f32 s) {
        v = simd::mul4(v, simd::splat4(phys_rcp(s)));
        return *this;
    }

    // ── Vector Operations ────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE f32 dot(Vec3 b) const { return simd::dot3(v, b.v); }

    [[nodiscard]] PHYS_FORCEINLINE Vec3 cross(Vec3 b) const {
        return Vec3(simd::cross3(v, b.v));
    }

    [[nodiscard]] PHYS_FORCEINLINE f32 lengthSq() const { return simd::dot3(v, v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 length() const { return std::sqrt(lengthSq()); }

    [[nodiscard]] PHYS_FORCEINLINE Vec3 normalize() const {
        f32 len = length();
        PHYS_ASSERT(len > PHYS_EPS);
        return *this * phys_rcp(len);
    }

    /// Safe normalize — returns zero vector if length is too small.
    [[nodiscard]] PHYS_FORCEINLINE Vec3 normalizeOrZero() const {
        f32 lenSq = lengthSq();
        if (lenSq < PHYS_EPS_SQ) return Vec3();
        return *this * phys_rsqrt(lenSq);
    }

    [[nodiscard]] PHYS_FORCEINLINE Vec3 componentMin(Vec3 b) const {
        return Vec3(simd::min4(v, b.v));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 componentMax(Vec3 b) const {
        return Vec3(simd::max4(v, b.v));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 abs() const { return Vec3(simd::abs4(v)); }
    [[nodiscard]] PHYS_FORCEINLINE Vec3 negate() const { return Vec3(simd::neg4(v)); }

    [[nodiscard]] PHYS_FORCEINLINE Vec3 lerp(Vec3 b, f32 t) const {
        return Vec3(simd::fmadd4(simd::sub4(b.v, v), simd::splat4(t), v));
    }

    /// Spherical linear interpolation for unit vectors.
    [[nodiscard]] Vec3 slerp(Vec3 b, f32 t) const;

    // ── Utility ──────────────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE f32 maxComponent() const {
        return phys_max(x(), phys_max(y(), z()));
    }
    [[nodiscard]] PHYS_FORCEINLINE f32 minComponent() const {
        return phys_min(x(), phys_min(y(), z()));
    }

    // ── Constants ────────────────────────────────────────────────────────────
    [[nodiscard]] static Vec3 zero() { return Vec3(0.0f, 0.0f, 0.0f); }
    [[nodiscard]] static Vec3 one() { return Vec3(1.0f, 1.0f, 1.0f); }
    [[nodiscard]] static Vec3 unitX() { return Vec3(1.0f, 0.0f, 0.0f); }
    [[nodiscard]] static Vec3 unitY() { return Vec3(0.0f, 1.0f, 0.0f); }
    [[nodiscard]] static Vec3 unitZ() { return Vec3(0.0f, 0.0f, 1.0f); }
    [[nodiscard]] static Vec3 up() { return Vec3(0.0f, 1.0f, 0.0f); }
    [[nodiscard]] static Vec3 gravity() { return Vec3(0.0f, -9.81f, 0.0f); }
};

// Free-function scalar * Vec3
[[nodiscard]] PHYS_FORCEINLINE Vec3 operator*(f32 s, Vec3 v) { return v * s; }

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Vec4 — 4D vector stored in a 128-bit SIMD register                         ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct PHYS_SIMD_ALIGNED Vec4 {
    PhysSimdFloat4 v;

    Vec4() : v(simd::zero4()) {}
    explicit Vec4(f32 scalar) : v(simd::splat4(scalar)) {}
    Vec4(f32 x, f32 y, f32 z, f32 w) : v(simd::set4(x, y, z, w)) {}
    Vec4(Vec3 xyz, f32 w) : v(simd::set4(xyz.x(), xyz.y(), xyz.z(), w)) {}
    explicit Vec4(PhysSimdFloat4 raw) : v(raw) {}

    [[nodiscard]] PHYS_FORCEINLINE f32 x() const { return simd::getX(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 y() const { return simd::getY(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 z() const { return simd::getZ(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 w() const { return simd::getW(v); }

    [[nodiscard]] PHYS_FORCEINLINE Vec3 xyz() const { return Vec3(x(), y(), z()); }

    [[nodiscard]] PHYS_FORCEINLINE Vec4 operator+(Vec4 b) const {
        return Vec4(simd::add4(v, b.v));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec4 operator-(Vec4 b) const {
        return Vec4(simd::sub4(v, b.v));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec4 operator*(f32 s) const {
        return Vec4(simd::mul4(v, simd::splat4(s)));
    }
    [[nodiscard]] PHYS_FORCEINLINE Vec4 operator-() const { return Vec4(simd::neg4(v)); }

    [[nodiscard]] PHYS_FORCEINLINE f32 dot(Vec4 b) const { return simd::dot4(v, b.v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 lengthSq() const { return simd::dot4(v, v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 length() const { return std::sqrt(lengthSq()); }
    [[nodiscard]] PHYS_FORCEINLINE Vec4 normalize() const {
        f32 len = length();
        PHYS_ASSERT(len > PHYS_EPS);
        return *this * phys_rcp(len);
    }
};

[[nodiscard]] PHYS_FORCEINLINE Vec4 operator*(f32 s, Vec4 v) { return v * s; }

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Mat33 — 3×3 matrix, column-major storage (OpenGL convention)               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct PHYS_SIMD_ALIGNED Mat33 {
    Vec3 cols[3];  // Column-major: cols[0] = first column

    // ── Constructors ────────────────────────────────────────────────────────
    Mat33() : cols{Vec3::unitX(), Vec3::unitY(), Vec3::unitZ()} {}  // Identity
    Mat33(Vec3 c0, Vec3 c1, Vec3 c2) : cols{c0, c1, c2} {}

    // ── Access ──────────────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE Vec3& operator[](i32 col) {
        PHYS_ASSERT(col >= 0 && col < 3);
        return cols[col];
    }
    [[nodiscard]] PHYS_FORCEINLINE const Vec3& operator[](i32 col) const {
        PHYS_ASSERT(col >= 0 && col < 3);
        return cols[col];
    }

    // Element access: (row, col)
    [[nodiscard]] PHYS_FORCEINLINE f32 at(i32 row, i32 col) const { return cols[col][row]; }

    // ── Row access ──────────────────────────────────────────────────────────
    [[nodiscard]] Vec3 row(i32 r) const {
        return Vec3(cols[0][r], cols[1][r], cols[2][r]);
    }

    // ── Matrix * Vector ─────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE Vec3 operator*(Vec3 v) const {
        PhysSimdFloat4 x = simd::splat4(v.x());
        PhysSimdFloat4 y = simd::splat4(v.y());
        PhysSimdFloat4 z = simd::splat4(v.z());
        PhysSimdFloat4 result = simd::mul4(cols[0].v, x);
        result = simd::fmadd4(cols[1].v, y, result);
        result = simd::fmadd4(cols[2].v, z, result);
        return Vec3(result);
    }

    // ── Matrix * Matrix ─────────────────────────────────────────────────────
    [[nodiscard]] Mat33 operator*(const Mat33& b) const {
        return Mat33((*this) * b.cols[0], (*this) * b.cols[1], (*this) * b.cols[2]);
    }

    // ── Matrix * Scalar ─────────────────────────────────────────────────────
    [[nodiscard]] Mat33 operator*(f32 s) const {
        return Mat33(cols[0] * s, cols[1] * s, cols[2] * s);
    }

    // ── Matrix + Matrix ─────────────────────────────────────────────────────
    [[nodiscard]] Mat33 operator+(const Mat33& b) const {
        return Mat33(cols[0] + b.cols[0], cols[1] + b.cols[1], cols[2] + b.cols[2]);
    }

    // ── Transpose ───────────────────────────────────────────────────────────
    [[nodiscard]] Mat33 transpose() const;

    // ── Determinant ─────────────────────────────────────────────────────────
    [[nodiscard]] f32 determinant() const;

    // ── Inverse (Cramer's rule for 3×3) ─────────────────────────────────────
    [[nodiscard]] Mat33 inverse() const;

    // ── Orthonormalise (Gram-Schmidt) ───────────────────────────────────────
    [[nodiscard]] Mat33 orthonormalise() const;

    // ── Factory Functions ───────────────────────────────────────────────────
    [[nodiscard]] static Mat33 identity();
    [[nodiscard]] static Mat33 zero();
    [[nodiscard]] static Mat33 makeScale(Vec3 s);
    [[nodiscard]] static Mat33 makeScale(f32 s);
    [[nodiscard]] static Mat33 makeRotX(f32 radians);
    [[nodiscard]] static Mat33 makeRotY(f32 radians);
    [[nodiscard]] static Mat33 makeRotZ(f32 radians);
    [[nodiscard]] static Mat33 makeAxisAngle(Vec3 axis, f32 radians);

    /// Skew-symmetric matrix such that skew(a) * b = a.cross(b)
    [[nodiscard]] static Mat33 makeSkew(Vec3 v);

    /// Outer product: a * b^T
    [[nodiscard]] static Mat33 makeOuter(Vec3 a, Vec3 b);
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Mat44 — 4×4 matrix, column-major storage (OpenGL convention)               ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct PHYS_SIMD_ALIGNED Mat44 {
    Vec4 cols[4];  // Column-major

    // ── Constructors ────────────────────────────────────────────────────────
    Mat44();  // Identity
    Mat44(Vec4 c0, Vec4 c1, Vec4 c2, Vec4 c3) : cols{c0, c1, c2, c3} {}

    // ── Access ──────────────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE Vec4& operator[](i32 col) {
        PHYS_ASSERT(col >= 0 && col < 4);
        return cols[col];
    }
    [[nodiscard]] PHYS_FORCEINLINE const Vec4& operator[](i32 col) const {
        PHYS_ASSERT(col >= 0 && col < 4);
        return cols[col];
    }

    [[nodiscard]] f32 at(i32 row, i32 col) const;

    // ── Matrix * Vec4 ───────────────────────────────────────────────────────
    [[nodiscard]] Vec4 operator*(Vec4 v) const;

    // ── Matrix * Matrix ─────────────────────────────────────────────────────
    [[nodiscard]] Mat44 operator*(const Mat44& b) const;

    // ── Transpose ───────────────────────────────────────────────────────────
    [[nodiscard]] Mat44 transpose() const;

    // ── Determinant ─────────────────────────────────────────────────────────
    [[nodiscard]] f32 determinant() const;

    // ── Inverse (Gauss-Jordan) ──────────────────────────────────────────────
    [[nodiscard]] Mat44 inverse() const;

    // ── Extract 3×3 rotation ────────────────────────────────────────────────
    [[nodiscard]] Mat33 toMat33() const;

    // ── Factory Functions ───────────────────────────────────────────────────
    [[nodiscard]] static Mat44 identity();
    [[nodiscard]] static Mat44 makeTranslation(Vec3 t);
    [[nodiscard]] static Mat44 makeScale(Vec3 s);
    [[nodiscard]] static Mat44 makeRotX(f32 radians);
    [[nodiscard]] static Mat44 makeRotY(f32 radians);
    [[nodiscard]] static Mat44 makeRotZ(f32 radians);
    [[nodiscard]] static Mat44 makeAxisAngle(Vec3 axis, f32 radians);
    [[nodiscard]] static Mat44 makeLookAt(Vec3 eye, Vec3 target, Vec3 up);
    [[nodiscard]] static Mat44 makePerspective(f32 fovY, f32 aspect, f32 near, f32 far);
    [[nodiscard]] static Mat44 makeOrtho(f32 left, f32 right, f32 bottom, f32 top, f32 near,
                                         f32 far);
    [[nodiscard]] static Mat44 fromMat33(const Mat33& m, Vec3 translation = Vec3::zero());
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Quaternion — Unit quaternion for rotations, stored as {x,y,z,w} in __m128  ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct PHYS_SIMD_ALIGNED Quaternion {
    PhysSimdFloat4 v;  // {x, y, z, w}

    // ── Constructors ────────────────────────────────────────────────────────
    Quaternion() : v(simd::set4(0.0f, 0.0f, 0.0f, 1.0f)) {}  // Identity
    Quaternion(f32 x, f32 y, f32 z, f32 w) : v(simd::set4(x, y, z, w)) {}
    explicit Quaternion(PhysSimdFloat4 raw) : v(raw) {}

    // ── Component Access ────────────────────────────────────────────────────
    [[nodiscard]] PHYS_FORCEINLINE f32 x() const { return simd::getX(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 y() const { return simd::getY(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 z() const { return simd::getZ(v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 w() const { return simd::getW(v); }

    // ── Operations ──────────────────────────────────────────────────────────
    [[nodiscard]] Quaternion multiply(Quaternion b) const;
    [[nodiscard]] PHYS_FORCEINLINE Quaternion operator*(Quaternion b) const {
        return multiply(b);
    }

    [[nodiscard]] Quaternion conjugate() const;
    [[nodiscard]] Quaternion inverse() const;
    [[nodiscard]] Quaternion normalize() const;

    [[nodiscard]] PHYS_FORCEINLINE f32 dot(Quaternion b) const { return simd::dot4(v, b.v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 lengthSq() const { return simd::dot4(v, v); }
    [[nodiscard]] PHYS_FORCEINLINE f32 length() const { return std::sqrt(lengthSq()); }

    /// Rotate a vector by this quaternion: q * v * q^(-1)
    [[nodiscard]] Vec3 rotate(Vec3 point) const;

    /// Inverse rotate: q^(-1) * v * q
    [[nodiscard]] Vec3 inverseRotate(Vec3 point) const;

    // ── Conversion ──────────────────────────────────────────────────────────
    [[nodiscard]] Mat33 toMat33() const;
    [[nodiscard]] Vec3 toAxisAngle() const;
    [[nodiscard]] Vec3 toEulerXYZ() const;

    // ── Factory Functions ───────────────────────────────────────────────────
    [[nodiscard]] static Quaternion identity();
    [[nodiscard]] static Quaternion fromAxisAngle(Vec3 axis, f32 radians);
    [[nodiscard]] static Quaternion fromEulerXYZ(f32 x, f32 y, f32 z);
    [[nodiscard]] static Quaternion fromMat33(const Mat33& m);  // Shepperd's method

    // ── Interpolation ───────────────────────────────────────────────────────
    /// Spherical linear interpolation.
    /// Falls back to lerp+normalize when angle < 0.1° for stability.
    [[nodiscard]] static Quaternion slerp(Quaternion a, Quaternion b, f32 t);

    /// Smooth rotational interpolation (Shoemake's SQUAD).
    [[nodiscard]] static Quaternion squad(Quaternion q0, Quaternion q1, Quaternion q2,
                                         Quaternion q3, f32 t);
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  Transform — Position + Rotation + Scale (§1.5)                             ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

struct Transform {
    Vec3 position;
    Quaternion rotation;
    Vec3 scale;

    Transform() : position(Vec3::zero()), rotation(Quaternion::identity()), scale(Vec3::one()) {}
    Transform(Vec3 pos, Quaternion rot, Vec3 scl = Vec3::one())
        : position(pos), rotation(rot), scale(scl) {}

    /// Compose two transforms: this * other
    [[nodiscard]] Transform compose(const Transform& other) const;

    /// Invert this transform
    [[nodiscard]] Transform invert() const;

    /// Transform a point: scale → rotate → translate
    [[nodiscard]] Vec3 transformPoint(Vec3 p) const;

    /// Transform a direction: scale → rotate (no translate)
    [[nodiscard]] Vec3 transformDirection(Vec3 d) const;

    /// Transform an AABB (returns new conservatively expanded AABB)
    // Forward declaration only — defined in phys_geometry.h
    // [[nodiscard]] AABB3 transformAABB(const AABB3& aabb) const;

    [[nodiscard]] Mat44 toMat44() const;

    [[nodiscard]] static Transform identity() { return Transform(); }
};

}  // namespace impulse
