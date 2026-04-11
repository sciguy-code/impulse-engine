#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_math_simd.h — Platform-agnostic SIMD intrinsic wrappers               ║
// ║  Provides a uniform API across SSE/AVX2, NEON, and WASM SIMD128.            ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_platform.h>
#include <impulse/phys_types.h>

namespace impulse {
namespace simd {

// ══════════════════════════════════════════════════════════════════════════════
//  Load / Store
// ══════════════════════════════════════════════════════════════════════════════

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 load4(const f32* ptr) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_load_ps(ptr);
#elif defined(PHYS_ARCH_ARM64)
    return vld1q_f32(ptr);
#elif defined(PHYS_ARCH_WASM)
    return wasm_v128_load(ptr);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 loadu4(const f32* ptr) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_loadu_ps(ptr);
#elif defined(PHYS_ARCH_ARM64)
    return vld1q_f32(ptr);  // NEON doesn't require alignment
#elif defined(PHYS_ARCH_WASM)
    return wasm_v128_load(ptr);
#endif
}

PHYS_FORCEINLINE void store4(f32* ptr, PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    _mm_store_ps(ptr, v);
#elif defined(PHYS_ARCH_ARM64)
    vst1q_f32(ptr, v);
#elif defined(PHYS_ARCH_WASM)
    wasm_v128_store(ptr, v);
#endif
}

PHYS_FORCEINLINE void storeu4(f32* ptr, PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    _mm_storeu_ps(ptr, v);
#elif defined(PHYS_ARCH_ARM64)
    vst1q_f32(ptr, v);
#elif defined(PHYS_ARCH_WASM)
    wasm_v128_store(ptr, v);
#endif
}

// ══════════════════════════════════════════════════════════════════════════════
//  Set / Splat / Zero
// ══════════════════════════════════════════════════════════════════════════════

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 set4(f32 x, f32 y, f32 z, f32 w) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_set_ps(w, z, y, x);
#elif defined(PHYS_ARCH_ARM64)
    PHYS_SIMD_ALIGNED f32 data[4] = {x, y, z, w};
    return vld1q_f32(data);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_make(x, y, z, w);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 splat4(f32 x) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_set1_ps(x);
#elif defined(PHYS_ARCH_ARM64)
    return vdupq_n_f32(x);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_splat(x);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 zero4() {
#if defined(PHYS_ARCH_X86_64)
    return _mm_setzero_ps();
#elif defined(PHYS_ARCH_ARM64)
    return vdupq_n_f32(0.0f);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_splat(0.0f);
#endif
}

// ══════════════════════════════════════════════════════════════════════════════
//  Arithmetic
// ══════════════════════════════════════════════════════════════════════════════

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 add4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_add_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vaddq_f32(a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_add(a, b);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 sub4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_sub_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vsubq_f32(a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_sub(a, b);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 mul4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_mul_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vmulq_f32(a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_mul(a, b);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 div4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_div_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vdivq_f32(a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_div(a, b);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 neg4(PhysSimdFloat4 a) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_xor_ps(a, _mm_set1_ps(-0.0f));
#elif defined(PHYS_ARCH_ARM64)
    return vnegq_f32(a);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_neg(a);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 abs4(PhysSimdFloat4 a) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_andnot_ps(_mm_set1_ps(-0.0f), a);
#elif defined(PHYS_ARCH_ARM64)
    return vabsq_f32(a);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_abs(a);
#endif
}

// ── FMA (fused multiply-add): a * b + c ──────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 fmadd4(PhysSimdFloat4 a, PhysSimdFloat4 b,
                                                     PhysSimdFloat4 c) {
#if defined(PHYS_ARCH_X86_64) && defined(PHYS_HAS_FMA)
    return _mm_fmadd_ps(a, b, c);
#elif defined(PHYS_ARCH_X86_64)
    return _mm_add_ps(_mm_mul_ps(a, b), c);
#elif defined(PHYS_ARCH_ARM64)
    return vfmaq_f32(c, a, b);  // NEON FMA: c + a*b
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_add(wasm_f32x4_mul(a, b), c);
#endif
}

// ── FMS (fused multiply-subtract): a * b - c ────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 fmsub4(PhysSimdFloat4 a, PhysSimdFloat4 b,
                                                     PhysSimdFloat4 c) {
#if defined(PHYS_ARCH_X86_64) && defined(PHYS_HAS_FMA)
    return _mm_fmsub_ps(a, b, c);
#elif defined(PHYS_ARCH_X86_64)
    return _mm_sub_ps(_mm_mul_ps(a, b), c);
#elif defined(PHYS_ARCH_ARM64)
    return vsubq_f32(vmulq_f32(a, b), c);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_sub(wasm_f32x4_mul(a, b), c);
#endif
}

// ══════════════════════════════════════════════════════════════════════════════
//  Min / Max / Clamp
// ══════════════════════════════════════════════════════════════════════════════

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 min4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_min_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vminq_f32(a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_min(a, b);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 max4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_max_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vmaxq_f32(a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_max(a, b);
#endif
}

// ══════════════════════════════════════════════════════════════════════════════
//  Shuffle / Swizzle / Extract
// ══════════════════════════════════════════════════════════════════════════════

[[nodiscard]] PHYS_FORCEINLINE f32 getX(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_cvtss_f32(v);
#elif defined(PHYS_ARCH_ARM64)
    return vgetq_lane_f32(v, 0);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_extract_lane(v, 0);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE f32 getY(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_cvtss_f32(_mm_shuffle_ps(v, v, _MM_SHUFFLE(1, 1, 1, 1)));
#elif defined(PHYS_ARCH_ARM64)
    return vgetq_lane_f32(v, 1);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_extract_lane(v, 1);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE f32 getZ(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_cvtss_f32(_mm_shuffle_ps(v, v, _MM_SHUFFLE(2, 2, 2, 2)));
#elif defined(PHYS_ARCH_ARM64)
    return vgetq_lane_f32(v, 2);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_extract_lane(v, 2);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE f32 getW(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_cvtss_f32(_mm_shuffle_ps(v, v, _MM_SHUFFLE(3, 3, 3, 3)));
#elif defined(PHYS_ARCH_ARM64)
    return vgetq_lane_f32(v, 3);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_extract_lane(v, 3);
#endif
}

// ── Dot Product (3-component) ───────────────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE f32 dot3(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    // dpps: dot product of first 3 elements, result in all lanes
    __m128 dp = _mm_dp_ps(a, b, 0x71);
    return _mm_cvtss_f32(dp);
#elif defined(PHYS_ARCH_ARM64)
    float32x4_t prod = vmulq_f32(a, b);
    // Sum x+y+z, ignore w
    float32x2_t low = vget_low_f32(prod);
    float32x2_t high = vget_high_f32(prod);
    float32x2_t sum = vadd_f32(low, vdup_lane_f32(high, 0));
    return vget_lane_f32(vpadd_f32(sum, sum), 0);
#elif defined(PHYS_ARCH_WASM)
    v128_t prod = wasm_f32x4_mul(a, b);
    f32 x = wasm_f32x4_extract_lane(prod, 0);
    f32 y = wasm_f32x4_extract_lane(prod, 1);
    f32 z = wasm_f32x4_extract_lane(prod, 2);
    return x + y + z;
#endif
}

// ── Dot Product (4-component) ───────────────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE f32 dot4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    __m128 dp = _mm_dp_ps(a, b, 0xF1);
    return _mm_cvtss_f32(dp);
#elif defined(PHYS_ARCH_ARM64)
    float32x4_t prod = vmulq_f32(a, b);
    float32x2_t sum1 = vadd_f32(vget_low_f32(prod), vget_high_f32(prod));
    float32x2_t sum2 = vpadd_f32(sum1, sum1);
    return vget_lane_f32(sum2, 0);
#elif defined(PHYS_ARCH_WASM)
    v128_t prod = wasm_f32x4_mul(a, b);
    f32 x = wasm_f32x4_extract_lane(prod, 0);
    f32 y = wasm_f32x4_extract_lane(prod, 1);
    f32 z = wasm_f32x4_extract_lane(prod, 2);
    f32 w = wasm_f32x4_extract_lane(prod, 3);
    return x + y + z + w;
#endif
}

// ── Cross Product (3-component, w=0) ────────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 cross3(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    // a.yzx * b.zxy - a.zxy * b.yzx
    __m128 a_yzx = _mm_shuffle_ps(a, a, _MM_SHUFFLE(3, 0, 2, 1));
    __m128 b_zxy = _mm_shuffle_ps(b, b, _MM_SHUFFLE(3, 1, 0, 2));
    __m128 a_zxy = _mm_shuffle_ps(a, a, _MM_SHUFFLE(3, 1, 0, 2));
    __m128 b_yzx = _mm_shuffle_ps(b, b, _MM_SHUFFLE(3, 0, 2, 1));
    return _mm_sub_ps(_mm_mul_ps(a_yzx, b_zxy), _mm_mul_ps(a_zxy, b_yzx));
#elif defined(PHYS_ARCH_ARM64)
    // Extract components
    float32x4_t a_yzx = __builtin_shufflevector(a, a, 1, 2, 0, 3);
    float32x4_t b_zxy = __builtin_shufflevector(b, b, 2, 0, 1, 3);
    float32x4_t a_zxy = __builtin_shufflevector(a, a, 2, 0, 1, 3);
    float32x4_t b_yzx = __builtin_shufflevector(b, b, 1, 2, 0, 3);
    return vsubq_f32(vmulq_f32(a_yzx, b_zxy), vmulq_f32(a_zxy, b_yzx));
#elif defined(PHYS_ARCH_WASM)
    f32 ax = wasm_f32x4_extract_lane(a, 0), ay = wasm_f32x4_extract_lane(a, 1);
    f32 az = wasm_f32x4_extract_lane(a, 2);
    f32 bx = wasm_f32x4_extract_lane(b, 0), by = wasm_f32x4_extract_lane(b, 1);
    f32 bz = wasm_f32x4_extract_lane(b, 2);
    return wasm_f32x4_make(ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx, 0.0f);
#endif
}

// ── Square Root (4-component) ───────────────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 sqrt4(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_sqrt_ps(v);
#elif defined(PHYS_ARCH_ARM64)
    return vsqrtq_f32(v);
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_sqrt(v);
#endif
}

// ── Reciprocal (4-component, approximate) ───────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 rcp4(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    __m128 r = _mm_rcp_ps(v);
    // One Newton-Raphson refinement
    r = _mm_add_ps(r, _mm_mul_ps(r, _mm_sub_ps(_mm_set1_ps(1.0f), _mm_mul_ps(v, r))));
    return r;
#elif defined(PHYS_ARCH_ARM64)
    float32x4_t r = vrecpeq_f32(v);
    r = vmulq_f32(r, vrecpsq_f32(v, r));
    r = vmulq_f32(r, vrecpsq_f32(v, r));
    return r;
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_div(wasm_f32x4_splat(1.0f), v);
#endif
}

// ── Reciprocal Square Root (4-component, approximate) ───────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 rsqrt4(PhysSimdFloat4 v) {
#if defined(PHYS_ARCH_X86_64)
    __m128 r = _mm_rsqrt_ps(v);
    // One Newton-Raphson refinement
    __m128 half = _mm_set1_ps(0.5f);
    __m128 three = _mm_set1_ps(3.0f);
    r = _mm_mul_ps(_mm_mul_ps(half, r), _mm_sub_ps(three, _mm_mul_ps(_mm_mul_ps(v, r), r)));
    return r;
#elif defined(PHYS_ARCH_ARM64)
    float32x4_t r = vrsqrteq_f32(v);
    r = vmulq_f32(r, vrsqrtsq_f32(vmulq_f32(v, r), r));
    r = vmulq_f32(r, vrsqrtsq_f32(vmulq_f32(v, r), r));
    return r;
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_div(wasm_f32x4_splat(1.0f), wasm_f32x4_sqrt(v));
#endif
}

// ── Comparison (returns mask) ───────────────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 cmpgt4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_cmpgt_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vreinterpretq_f32_u32(vcgtq_f32(a, b));
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_gt(a, b);
#endif
}

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 cmplt4(PhysSimdFloat4 a, PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_cmplt_ps(a, b);
#elif defined(PHYS_ARCH_ARM64)
    return vreinterpretq_f32_u32(vcltq_f32(a, b));
#elif defined(PHYS_ARCH_WASM)
    return wasm_f32x4_lt(a, b);
#endif
}

// ── Select (blend based on mask) ────────────────────────────────────────────

[[nodiscard]] PHYS_FORCEINLINE PhysSimdFloat4 select4(PhysSimdFloat4 mask, PhysSimdFloat4 a,
                                                      PhysSimdFloat4 b) {
#if defined(PHYS_ARCH_X86_64)
    return _mm_blendv_ps(b, a, mask);
#elif defined(PHYS_ARCH_ARM64)
    uint32x4_t m = vreinterpretq_u32_f32(mask);
    return vbslq_f32(m, a, b);
#elif defined(PHYS_ARCH_WASM)
    return wasm_v128_bitselect(a, b, mask);
#endif
}

}  // namespace simd
}  // namespace impulse
