// test_arena.cpp — PhysArena tests
#include <impulse/phys_allocator.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(ArenaTest, BasicAllocation) {
    PhysArena arena(1024);
    void* p = arena.allocate(64);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(arena.used(), 64u);
}

TEST(ArenaTest, Reset) {
    PhysArena arena(1024);
    arena.allocate(100);
    arena.allocate(200);
    EXPECT_EQ(arena.used(), 300u);
    arena.reset();
    EXPECT_EQ(arena.used(), 0u);
}

TEST(ArenaTest, Alignment) {
    PhysArena arena(4096);
    arena.allocate(1);
    void* p = arena.allocate(4, 64);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(p) % 64, 0u);
}

TEST(ArenaTest, Remaining) {
    PhysArena arena(1024);
    EXPECT_EQ(arena.remaining(), 1024u);
    arena.allocate(100);
    EXPECT_EQ(arena.remaining(), 1024u - 100u);
}
