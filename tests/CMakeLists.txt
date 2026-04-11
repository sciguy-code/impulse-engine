include(GoogleTest)

# ── Math Tests ────────────────────────────────────────────────────────────────
add_executable(impulse_math_tests
    math/test_vec3.cpp
    math/test_mat33.cpp
    math/test_mat44.cpp
    math/test_quaternion.cpp
    math/test_transform.cpp
    math/test_geometry.cpp
    math/test_scalar.cpp
)

target_link_libraries(impulse_math_tests PRIVATE impulse GTest::gtest_main)
gtest_discover_tests(impulse_math_tests)

# ── Allocator Tests ───────────────────────────────────────────────────────────
add_executable(impulse_allocator_tests
    memory/test_arena.cpp
    memory/test_pool.cpp
    memory/test_array.cpp
    memory/test_hashmap.cpp
)

target_link_libraries(impulse_allocator_tests PRIVATE impulse GTest::gtest_main)
gtest_discover_tests(impulse_allocator_tests)

# ── Broadphase Tests ──────────────────────────────────────────────────────────
add_executable(impulse_broadphase_tests
    broadphase/test_dbvh.cpp
)

target_link_libraries(impulse_broadphase_tests PRIVATE impulse GTest::gtest_main)
gtest_discover_tests(impulse_broadphase_tests)

# ── Narrowphase Tests ─────────────────────────────────────────────────────────
add_executable(impulse_narrowphase_tests
    narrowphase/test_gjk.cpp
)

target_link_libraries(impulse_narrowphase_tests PRIVATE impulse GTest::gtest_main)
gtest_discover_tests(impulse_narrowphase_tests)

# ── Integration Tests ─────────────────────────────────────────────────────────
add_executable(impulse_world_tests
    world/test_world.cpp
)

target_link_libraries(impulse_world_tests PRIVATE impulse GTest::gtest_main)
gtest_discover_tests(impulse_world_tests)
