#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_scalar.h — Scalar math utilities (§1.1)                          ║
// ║  All functions constexpr where possible. No heap allocation.                ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_types.h>

#include <cmath>
#include <cstring>

namespace impulse {

// ── Absolute Value ───────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_abs(f32 x) { return x < 0.0f ? -x : x; }
[[nodiscard]] constexpr f64 phys_abs(f64 x) { return x < 0.0 ? -x : x; }
[[nodiscard]] constexpr i32 phys_abs(i32 x) { return x < 0 ? -x : x; }

// ── Min / Max ────────────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_min(f32 a, f32 b) { return a < b ? a : b; }
[[nodiscard]] constexpr f64 phys_min(f64 a, f64 b) { return a < b ? a : b; }
[[nodiscard]] constexpr i32 phys_min(i32 a, i32 b) { return a < b ? a : b; }
[[nodiscard]] constexpr u32 phys_min(u32 a, u32 b) { return a < b ? a : b; }

[[nodiscard]] constexpr f32 phys_max(f32 a, f32 b) { return a > b ? a : b; }
[[nodiscard]] constexpr f64 phys_max(f64 a, f64 b) { return a > b ? a : b; }
[[nodiscard]] constexpr i32 phys_max(i32 a, i32 b) { return a > b ? a : b; }
[[nodiscard]] constexpr u32 phys_max(u32 a, u32 b) { return a > b ? a : b; }

// ── Clamp ────────────────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_clamp(f32 x, f32 lo, f32 hi) {
    return phys_min(phys_max(x, lo), hi);
}

[[nodiscard]] constexpr f64 phys_clamp(f64 x, f64 lo, f64 hi) {
    return phys_min(phys_max(x, lo), hi);
}

[[nodiscard]] constexpr i32 phys_clamp(i32 x, i32 lo, i32 hi) {
    return phys_min(phys_max(x, lo), hi);
}

// ── Lerp ─────────────────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_lerp(f32 a, f32 b, f32 t) { return a + (b - a) * t; }
[[nodiscard]] constexpr f64 phys_lerp(f64 a, f64 b, f64 t) { return a + (b - a) * t; }

// ── Fast Reciprocal Square Root (Newton-Raphson, 2 iterations) ──────────────

[[nodiscard]] inline f32 phys_rsqrt(f32 x) {
    // TRADEOFF: Using Quake-style fast inverse sqrt with 2 Newton-Raphson
    // refinements. This is ~3x faster than 1/sqrt(x) and accurate to <0.1%
    // relative error. For exact results, use 1.0f / std::sqrt(x).
    PHYS_ASSERT(x > 0.0f);

    // Bit-level manipulation requires memcpy to avoid strict aliasing violation
    f32 xhalf = 0.5f * x;
    i32 i;
    std::memcpy(&i, &x, sizeof(i32));
    i = 0x5f3759df - (i >> 1);
    std::memcpy(&x, &i, sizeof(f32));

    // Newton-Raphson iteration 1
    x = x * (1.5f - xhalf * x * x);
    // Newton-Raphson iteration 2
    x = x * (1.5f - xhalf * x * x);
    return x;
}

// ── Fast Reciprocal ─────────────────────────────────────────────────────────

[[nodiscard]] inline f32 phys_rcp(f32 x) {
    PHYS_ASSERT(phys_abs(x) > PHYS_EPS);
#if defined(PHYS_ARCH_X86_64)
    __m128 v = _mm_set_ss(x);
    __m128 r = _mm_rcp_ss(v);
    // One Newton-Raphson refinement
    r = _mm_add_ss(r, _mm_mul_ss(r, _mm_sub_ss(_mm_set_ss(1.0f), _mm_mul_ss(v, r))));
    return _mm_cvtss_f32(r);
#elif defined(PHYS_ARCH_ARM64)
    float32x2_t v = vdup_n_f32(x);
    float32x2_t r = vrecpe_f32(v);
    r = vmul_f32(r, vrecps_f32(v, r));
    r = vmul_f32(r, vrecps_f32(v, r));
    return vget_lane_f32(r, 0);
#else
    return 1.0f / x;
#endif
}

// ── Fast Square Root ────────────────────────────────────────────────────────

[[nodiscard]] inline f32 phys_sqrt_fast(f32 x) {
    if (x <= 0.0f) return 0.0f;
    return x * phys_rsqrt(x);
}

// ── Sign ─────────────────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_sign(f32 x) {
    if (x > 0.0f) return 1.0f;
    if (x < 0.0f) return -1.0f;
    return 0.0f;
}

// ── Step ─────────────────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_step(f32 edge, f32 x) { return x >= edge ? 1.0f : 0.0f; }

// ── Smooth Step ─────────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_smoothstep(f32 edge0, f32 edge1, f32 x) {
    f32 t = phys_clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// ── Nearly Equal ────────────────────────────────────────────────────────────

[[nodiscard]] constexpr bool phys_nearly_equal(f32 a, f32 b, f32 eps = PHYS_EPS) {
    return phys_abs(a - b) <= eps;
}

// ── Power of 2 Utilities ────────────────────────────────────────────────────

[[nodiscard]] constexpr bool phys_is_power_of_2(u32 x) { return x > 0 && (x & (x - 1)) == 0; }

[[nodiscard]] constexpr u32 phys_next_power_of_2(u32 x) {
    if (x == 0) return 1;
    x--;
    x |= x >> 1;
    x |= x >> 2;
    x |= x >> 4;
    x |= x >> 8;
    x |= x >> 16;
    return x + 1;
}

// ── Alignment ───────────────────────────────────────────────────────────────

[[nodiscard]] constexpr usize phys_align_up(usize value, usize alignment) {
    PHYS_ASSERT(phys_is_power_of_2(static_cast<u32>(alignment)));
    return (value + alignment - 1) & ~(alignment - 1);
}

[[nodiscard]] constexpr bool phys_is_aligned(usize value, usize alignment) {
    return (value & (alignment - 1)) == 0;
}

// ── Safe Division ───────────────────────────────────────────────────────────

[[nodiscard]] constexpr f32 phys_safe_div(f32 num, f32 den, f32 fallback = 0.0f) {
    return phys_abs(den) > PHYS_EPS ? num / den : fallback;
}

// ── Wrap Angle ──────────────────────────────────────────────────────────────

[[nodiscard]] inline f32 phys_wrap_angle(f32 angle) {
    while (angle > PHYS_PI) angle -= PHYS_TWO_PI;
    while (angle < -PHYS_PI) angle += PHYS_TWO_PI;
    return angle;
}

}  // namespace impulse
