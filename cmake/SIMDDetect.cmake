# SIMDDetect.cmake — SIMD feature detection for compile-time and runtime dispatch

include(CheckCXXSourceCompiles)

# Detect available SIMD instruction sets
set(IMPULSE_HAS_AVX2 OFF)
set(IMPULSE_HAS_FMA OFF)
set(IMPULSE_HAS_NEON OFF)
set(IMPULSE_HAS_WASM_SIMD OFF)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
    set(IMPULSE_ARCH_X86_64 ON)
    # Check for AVX2
    set(CMAKE_REQUIRED_FLAGS "-mavx2")
    check_cxx_source_compiles("
        #include <immintrin.h>
        int main() { __m256 v = _mm256_setzero_ps(); return 0; }
    " IMPULSE_COMPILER_HAS_AVX2)
    if(IMPULSE_COMPILER_HAS_AVX2)
        set(IMPULSE_HAS_AVX2 ON)
    endif()
    # Check for FMA
    set(CMAKE_REQUIRED_FLAGS "-mfma")
    check_cxx_source_compiles("
        #include <immintrin.h>
        int main() { __m128 a = _mm_setzero_ps(); __m128 b = _mm_fmadd_ps(a,a,a); return 0; }
    " IMPULSE_COMPILER_HAS_FMA)
    if(IMPULSE_COMPILER_HAS_FMA)
        set(IMPULSE_HAS_FMA ON)
    endif()
    set(CMAKE_REQUIRED_FLAGS "")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
    set(IMPULSE_ARCH_ARM64 ON)
    set(IMPULSE_HAS_NEON ON)
elseif(EMSCRIPTEN)
    set(IMPULSE_ARCH_WASM ON)
    set(IMPULSE_HAS_WASM_SIMD ON)
    target_compile_options(impulse PUBLIC -msimd128)
endif()

# Configure SIMD defines
target_compile_definitions(impulse PUBLIC
    $<$<BOOL:${IMPULSE_ARCH_X86_64}>:PHYS_ARCH_X86_64=1>
    $<$<BOOL:${IMPULSE_ARCH_ARM64}>:PHYS_ARCH_ARM64=1>
    $<$<BOOL:${IMPULSE_ARCH_WASM}>:PHYS_ARCH_WASM=1>
    $<$<BOOL:${IMPULSE_HAS_AVX2}>:PHYS_HAS_AVX2=1>
    $<$<BOOL:${IMPULSE_HAS_FMA}>:PHYS_HAS_FMA=1>
    $<$<BOOL:${IMPULSE_HAS_NEON}>:PHYS_HAS_NEON=1>
    $<$<BOOL:${IMPULSE_HAS_WASM_SIMD}>:PHYS_HAS_WASM_SIMD=1>
)

# For x86_64: enable SSE4.1 baseline (always available on x86_64)
if(IMPULSE_ARCH_X86_64 AND NOT MSVC)
    target_compile_options(impulse PRIVATE -msse4.1)
endif()

message(STATUS "Impulse SIMD: x86_64=${IMPULSE_ARCH_X86_64} ARM64=${IMPULSE_ARCH_ARM64} "
    "WASM=${IMPULSE_ARCH_WASM} AVX2=${IMPULSE_HAS_AVX2} FMA=${IMPULSE_HAS_FMA} "
    "NEON=${IMPULSE_HAS_NEON}")
