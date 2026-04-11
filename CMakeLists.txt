cmake_minimum_required(VERSION 3.26)

project(impulse
    VERSION 1.0.0
    DESCRIPTION "Production-grade 3D physics engine"
    LANGUAGES CXX C
)

# ── C++ Standard ──────────────────────────────────────────────────────────────
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# ── Export compile_commands.json ──────────────────────────────────────────────
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ── Options ───────────────────────────────────────────────────────────────────
option(IMPULSE_BUILD_TESTS "Build unit tests" ON)
option(IMPULSE_BUILD_BENCHMARKS "Build benchmarks" ON)
option(IMPULSE_BUILD_EXAMPLES "Build examples" ON)
option(IMPULSE_DETERMINISTIC "Enable deterministic mode (no threading, strict FP)" OFF)
option(IMPULSE_ENABLE_TRACY "Enable Tracy profiler integration" OFF)
option(IMPULSE_ENABLE_SANITIZERS "Enable sanitizers (ASAN+UBSAN)" OFF)
option(IMPULSE_ENABLE_TSAN "Enable ThreadSanitizer" OFF)

# ── CMake modules ────────────────────────────────────────────────────────────
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CompilerFlags)
include(SIMDDetect)

if(IMPULSE_ENABLE_SANITIZERS OR IMPULSE_ENABLE_TSAN)
    include(Sanitizers)
endif()

# ── Find dependencies ────────────────────────────────────────────────────────
# xxHash — try find_package first, fallback to bundled
find_package(xxHash QUIET)
if(NOT xxHash_FOUND)
    # Bundled minimal xxHash for determinism hashing
    message(STATUS "xxHash not found — using bundled implementation")
    set(IMPULSE_BUNDLED_XXHASH ON)
endif()

# ── Core library ──────────────────────────────────────────────────────────────
set(IMPULSE_MATH_SOURCES
    src/math/phys_math_scalar.cpp
    src/math/phys_math_vec.cpp
    src/math/phys_math_mat.cpp
    src/math/phys_math_quat.cpp
    src/math/phys_math_transform.cpp
    src/math/phys_geometry.cpp
    src/math/phys_math_soa.cpp
)

set(IMPULSE_MEMORY_SOURCES
    src/memory/phys_arena.cpp
    src/memory/phys_pool.cpp
    src/memory/phys_slab.cpp
)

set(IMPULSE_BROADPHASE_SOURCES
    src/broadphase/phys_dbvh.cpp
    src/broadphase/phys_sap.cpp
    src/broadphase/phys_pair_cache.cpp
    src/broadphase/phys_broadphase_mgr.cpp
)

set(IMPULSE_NARROWPHASE_SOURCES
    src/narrowphase/phys_gjk.cpp
    src/narrowphase/phys_epa.cpp
    src/narrowphase/phys_contact.cpp
    src/narrowphase/phys_ccd.cpp
    src/narrowphase/phys_shapes.cpp
)

set(IMPULSE_SOLVER_SOURCES
    src/solver/phys_pgs.cpp
    src/solver/phys_position.cpp
    src/solver/phys_islands.cpp
)

set(IMPULSE_DYNAMICS_SOURCES
    src/dynamics/phys_body.cpp
    src/dynamics/phys_integrate.cpp
    src/dynamics/phys_sleep.cpp
    src/dynamics/phys_mass.cpp
)

set(IMPULSE_JOINTS_SOURCES
    src/joints/phys_joint_fixed.cpp
    src/joints/phys_joint_ball.cpp
    src/joints/phys_joint_hinge.cpp
    src/joints/phys_joint_slider.cpp
    src/joints/phys_joint_cone.cpp
    src/joints/phys_joint_distance.cpp
    src/joints/phys_joint_pulley.cpp
    src/joints/phys_joint_gear.cpp
    src/joints/phys_joint_motor.cpp
)

set(IMPULSE_SOFTBODY_SOURCES
    src/softbody/phys_xpbd.cpp
)

set(IMPULSE_WORLD_SOURCES
    src/world/phys_world.cpp
    src/world/phys_serialize.cpp
)

set(IMPULSE_DEBUG_SOURCES
    src/debug/phys_debug.cpp
    src/debug/phys_determinism.cpp
)

set(IMPULSE_TASK_SOURCES
    src/parallel/phys_task.cpp
)

add_library(impulse STATIC
    ${IMPULSE_MATH_SOURCES}
    ${IMPULSE_MEMORY_SOURCES}
    ${IMPULSE_BROADPHASE_SOURCES}
    ${IMPULSE_NARROWPHASE_SOURCES}
    ${IMPULSE_SOLVER_SOURCES}
    ${IMPULSE_DYNAMICS_SOURCES}
    ${IMPULSE_JOINTS_SOURCES}
    ${IMPULSE_SOFTBODY_SOURCES}
    ${IMPULSE_WORLD_SOURCES}
    ${IMPULSE_DEBUG_SOURCES}
    ${IMPULSE_TASK_SOURCES}
)

target_include_directories(impulse
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_definitions(impulse
    PUBLIC
        $<$<BOOL:${IMPULSE_DETERMINISTIC}>:PHYS_DETERMINISTIC=1>
        $<$<BOOL:${IMPULSE_ENABLE_TRACY}>:PHYS_TRACY=1>
)

if(xxHash_FOUND)
    target_link_libraries(impulse PUBLIC xxHash::xxhash)
endif()

# Threading support
find_package(Threads REQUIRED)
target_link_libraries(impulse PUBLIC Threads::Threads)

# ── Tests ─────────────────────────────────────────────────────────────────────
if(IMPULSE_BUILD_TESTS)
    enable_testing()
    find_package(GTest QUIET)
    if(GTest_FOUND)
        add_subdirectory(tests)
    else()
        # Fetch GoogleTest if not found via vcpkg/system
        include(FetchContent)
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.14.0
        )
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
        add_subdirectory(tests)
    endif()
endif()

# ── Benchmarks ────────────────────────────────────────────────────────────────
if(IMPULSE_BUILD_BENCHMARKS)
    find_package(benchmark QUIET)
    if(benchmark_FOUND)
        add_subdirectory(benchmarks)
    else()
        include(FetchContent)
        FetchContent_Declare(
            benchmark
            GIT_REPOSITORY https://github.com/google/benchmark.git
            GIT_TAG v1.8.3
        )
        set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(benchmark)
        add_subdirectory(benchmarks)
    endif()
endif()

# ── Examples ──────────────────────────────────────────────────────────────────
if(IMPULSE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS impulse
    EXPORT impulseTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/impulse
    DESTINATION include
)

install(EXPORT impulseTargets
    FILE impulseConfig.cmake
    NAMESPACE impulse::
    DESTINATION lib/cmake/impulse
)
