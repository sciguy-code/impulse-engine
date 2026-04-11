// test_pool.cpp — PhysPool tests
#include <impulse/phys_allocator.h>
#include <gtest/gtest.h>
using namespace impulse;

struct TestObj {
    f32 x, y, z;
    u32 id;
};

TEST(PoolTest, AllocateAndAccess) {
    PhysPool<TestObj> pool(16);
    u32 idx = pool.emplace(TestObj{1.0f, 2.0f, 3.0f, 42});
    EXPECT_FLOAT_EQ(pool[idx].x, 1.0f);
    EXPECT_EQ(pool[idx].id, 42u);
}

TEST(PoolTest, FreeAndReuse) {
    PhysPool<TestObj> pool(4);
    u32 a = pool.allocate();
    u32 b = pool.allocate();
    pool.free(a);
    u32 c = pool.allocate();
    EXPECT_EQ(c, a);  // Reuses freed slot
    EXPECT_EQ(pool.usedCount(), 2u);
    PHYS_UNUSED(b);
}

TEST(PoolTest, Counts) {
    PhysPool<TestObj> pool(100);
    EXPECT_EQ(pool.freeCount(), 100u);
    pool.allocate();
    pool.allocate();
    EXPECT_EQ(pool.usedCount(), 2u);
    EXPECT_EQ(pool.freeCount(), 98u);
}
