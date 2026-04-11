#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_platform.h — Platform detection, compiler intrinsics, SIMD includes   ║
// ║  Part of the Impulse Physics Engine                                         ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

// ── Compiler Detection ───────────────────────────────────────────────────────

#if defined(_MSC_VER)
    #define PHYS_COMPILER_MSVC 1
    #define PHYS_FORCEINLINE __forceinline
    #define PHYS_NOINLINE __declspec(noinline)
    #define PHYS_RESTRICT __restrict
    #define PHYS_ALIGN(n) __declspec(align(n))
    #define PHYS_LIKELY(x) (x)
    #define PHYS_UNLIKELY(x) (x)
    #define PHYS_DEBUGBREAK() __debugbreak()
    #pragma warning(disable : 4201)  // nameless struct/union
#elif defined(__clang__)
    #define PHYS_COMPILER_CLANG 1
    #define PHYS_FORCEINLINE __attribute__((always_inline)) inline
    #define PHYS_NOINLINE __attribute__((noinline))
    #define PHYS_RESTRICT __restrict__
    #define PHYS_ALIGN(n) __attribute__((aligned(n)))
    #define PHYS_LIKELY(x) __builtin_expect(!!(x), 1)
    #define PHYS_UNLIKELY(x) __builtin_expect(!!(x), 0)
    #define PHYS_DEBUGBREAK() __builtin_debugtrap()
#elif defined(__GNUC__)
    #define PHYS_COMPILER_GCC 1
    #define PHYS_FORCEINLINE __attribute__((always_inline)) inline
    #define PHYS_NOINLINE __attribute__((noinline))
    #define PHYS_RESTRICT __restrict__
    #define PHYS_ALIGN(n) __attribute__((aligned(n)))
    #define PHYS_LIKELY(x) __builtin_expect(!!(x), 1)
    #define PHYS_UNLIKELY(x) __builtin_expect(!!(x), 0)
    #define PHYS_DEBUGBREAK() __builtin_trap()
#else
    #define PHYS_FORCEINLINE inline
    #define PHYS_NOINLINE
    #define PHYS_RESTRICT
    #define PHYS_ALIGN(n)
    #define PHYS_LIKELY(x) (x)
    #define PHYS_UNLIKELY(x) (x)
    #define PHYS_DEBUGBREAK()
#endif

// ── Architecture Detection ───────────────────────────────────────────────────

#if !defined(PHYS_ARCH_X86_64) && !defined(PHYS_ARCH_ARM64) && !defined(PHYS_ARCH_WASM)
    #if defined(__x86_64__) || defined(_M_X64) || defined(__amd64__)
        #define PHYS_ARCH_X86_64 1
    #elif defined(__aarch64__) || defined(_M_ARM64)
        #define PHYS_ARCH_ARM64 1
    #elif defined(__EMSCRIPTEN__) || defined(__wasm__)
        #define PHYS_ARCH_WASM 1
    #else
        #error "Unsupported architecture. Impulse requires x86-64, ARM64, or WASM."
    #endif
#endif

// ── SIMD Includes ────────────────────────────────────────────────────────────

#if defined(PHYS_ARCH_X86_64)
    #include <immintrin.h>   // SSE, SSE2, SSE3, SSSE3, SSE4.1, SSE4.2, AVX, AVX2, FMA
    #include <xmmintrin.h>   // SSE
    #include <emmintrin.h>   // SSE2

    // CPUID for runtime feature detection
    #if defined(PHYS_COMPILER_MSVC)
        #include <intrin.h>
    #else
        #include <cpuid.h>
    #endif

    // Unified SIMD type for x86
    using PhysSimdFloat4 = __m128;
    using PhysSimdInt4 = __m128i;

#elif defined(PHYS_ARCH_ARM64)
    #include <arm_neon.h>

    // Unified SIMD type for ARM64
    using PhysSimdFloat4 = float32x4_t;
    using PhysSimdInt4 = int32x4_t;

#elif defined(PHYS_ARCH_WASM)
    #include <wasm_simd128.h>

    // Unified SIMD type for WASM
    using PhysSimdFloat4 = v128_t;
    using PhysSimdInt4 = v128_t;

#endif

// ── OS Detection ─────────────────────────────────────────────────────────────

#if defined(_WIN32) || defined(_WIN64)
    #define PHYS_OS_WINDOWS 1
#elif defined(__APPLE__)
    #define PHYS_OS_MACOS 1
#elif defined(__linux__)
    #define PHYS_OS_LINUX 1
#elif defined(__EMSCRIPTEN__)
    #define PHYS_OS_WASM 1
#endif

// ── Build Configuration ─────────────────────────────────────────────────────

#if defined(NDEBUG)
    #define PHYS_BUILD_RELEASE 1
#else
    #define PHYS_BUILD_DEBUG 1
#endif

// ── Assert Macros ────────────────────────────────────────────────────────────

#if defined(PHYS_BUILD_DEBUG)
    #include <cstdio>
    #define PHYS_ASSERT(cond)                                                        \
        do {                                                                         \
            if (PHYS_UNLIKELY(!(cond))) {                                            \
                std::fprintf(stderr, "PHYS_ASSERT failed: %s\n  at %s:%d\n", #cond, \
                             __FILE__, __LINE__);                                    \
                PHYS_DEBUGBREAK();                                                   \
            }                                                                        \
        } while (false)

    #define PHYS_ASSERT_MSG(cond, msg)                                                 \
        do {                                                                           \
            if (PHYS_UNLIKELY(!(cond))) {                                              \
                std::fprintf(stderr, "PHYS_ASSERT failed: %s\n  %s\n  at %s:%d\n",    \
                             #cond, (msg), __FILE__, __LINE__);                        \
                PHYS_DEBUGBREAK();                                                     \
            }                                                                          \
        } while (false)
#else
    #define PHYS_ASSERT(cond) ((void)0)
    #define PHYS_ASSERT_MSG(cond, msg) ((void)0)
#endif

// ── Cache Line Size ──────────────────────────────────────────────────────────

#if defined(PHYS_ARCH_ARM64)
    inline constexpr int PHYS_CACHE_LINE = 128;  // Apple Silicon uses 128-byte lines
#else
    inline constexpr int PHYS_CACHE_LINE = 64;
#endif

// ── Alignment Helpers ────────────────────────────────────────────────────────

#define PHYS_ALIGNAS(n) alignas(n)
#define PHYS_CACHE_ALIGNED PHYS_ALIGNAS(PHYS_CACHE_LINE)
#define PHYS_SIMD_ALIGNED PHYS_ALIGNAS(16)

// ── Unused Parameter ─────────────────────────────────────────────────────────

#define PHYS_UNUSED(x) ((void)(x))

// ── Compile-Time Branch ──────────────────────────────────────────────────────

#if __cplusplus >= 202002L
    #define PHYS_IF_CONSTEVAL if consteval
#else
    #define PHYS_IF_CONSTEVAL if (false)
#endif
