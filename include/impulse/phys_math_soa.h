#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_soa.h — SOA batch math types (§1.2)                             ║
// ║  Vec3_8: 8 vectors processed simultaneously using AVX2 (or 4-wide NEON).    ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math.h>

namespace impulse {

// TRADEOFF: On ARM64 (NEON), we process 4 vectors at a time rather than 8.
// On AVX2, we use full 8-wide processing. This abstraction hides the
// difference behind a common interface.

#if defined(PHYS_ARCH_X86_64) && defined(PHYS_HAS_AVX2)

/// 8-wide SOA vector (AVX2)
struct Vec3_8 {
    __m256 x;
    __m256 y;
    __m256 z;

    static constexpr u32 WIDTH = 8;

    Vec3_8() : x(_mm256_setzero_ps()), y(_mm256_setzero_ps()), z(_mm256_setzero_ps()) {}
    Vec3_8(__m256 xx, __m256 yy, __m256 zz) : x(xx), y(yy), z(zz) {}

    static Vec3_8 splat(Vec3 v) {
        return Vec3_8(_mm256_set1_ps(v.x()), _mm256_set1_ps(v.y()), _mm256_set1_ps(v.z()));
    }

    static Vec3_8 load(const f32* xArr, const f32* yArr, const f32* zArr) {
        return Vec3_8(_mm256_loadu_ps(xArr), _mm256_loadu_ps(yArr), _mm256_loadu_ps(zArr));
    }

    void store(f32* xArr, f32* yArr, f32* zArr) const {
        _mm256_storeu_ps(xArr, x);
        _mm256_storeu_ps(yArr, y);
        _mm256_storeu_ps(zArr, z);
    }

    Vec3_8 operator+(Vec3_8 b) const {
        return Vec3_8(_mm256_add_ps(x, b.x), _mm256_add_ps(y, b.y), _mm256_add_ps(z, b.z));
    }

    Vec3_8 operator-(Vec3_8 b) const {
        return Vec3_8(_mm256_sub_ps(x, b.x), _mm256_sub_ps(y, b.y), _mm256_sub_ps(z, b.z));
    }

    Vec3_8 operator*(__m256 s) const {
        return Vec3_8(_mm256_mul_ps(x, s), _mm256_mul_ps(y, s), _mm256_mul_ps(z, s));
    }

    __m256 dot(Vec3_8 b) const {
        return _mm256_fmadd_ps(z, b.z, _mm256_fmadd_ps(y, b.y, _mm256_mul_ps(x, b.x)));
    }

    __m256 lengthSq() const { return dot(*this); }
};

#else  // NEON / fallback: 4-wide

/// 4-wide SOA vector (NEON / generic fallback)
struct Vec3_8 {
    PhysSimdFloat4 x;
    PhysSimdFloat4 y;
    PhysSimdFloat4 z;

    static constexpr u32 WIDTH = 4;

    Vec3_8() : x(simd::zero4()), y(simd::zero4()), z(simd::zero4()) {}
    Vec3_8(PhysSimdFloat4 xx, PhysSimdFloat4 yy, PhysSimdFloat4 zz) : x(xx), y(yy), z(zz) {}

    static Vec3_8 splat(Vec3 v) {
        return Vec3_8(simd::splat4(v.x()), simd::splat4(v.y()), simd::splat4(v.z()));
    }

    static Vec3_8 load(const f32* xArr, const f32* yArr, const f32* zArr) {
        return Vec3_8(simd::loadu4(xArr), simd::loadu4(yArr), simd::loadu4(zArr));
    }

    void store(f32* xArr, f32* yArr, f32* zArr) const {
        simd::storeu4(xArr, x);
        simd::storeu4(yArr, y);
        simd::storeu4(zArr, z);
    }

    Vec3_8 operator+(Vec3_8 b) const {
        return Vec3_8(simd::add4(x, b.x), simd::add4(y, b.y), simd::add4(z, b.z));
    }

    Vec3_8 operator-(Vec3_8 b) const {
        return Vec3_8(simd::sub4(x, b.x), simd::sub4(y, b.y), simd::sub4(z, b.z));
    }

    Vec3_8 operator*(PhysSimdFloat4 s) const {
        return Vec3_8(simd::mul4(x, s), simd::mul4(y, s), simd::mul4(z, s));
    }

    PhysSimdFloat4 dot(Vec3_8 b) const {
        return simd::fmadd4(z, b.z, simd::fmadd4(y, b.y, simd::mul4(x, b.x)));
    }

    PhysSimdFloat4 lengthSq() const { return dot(*this); }
};

#endif

}  // namespace impulse
