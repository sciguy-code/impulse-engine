// test_hashmap.cpp — PhysHashMap tests
#include <impulse/phys_allocator.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(HashMapTest, InsertAndFind) {
    PhysHashMap<u32, u32> map;
    map.insert(42, 100);
    u32* val = map.find(42);
    ASSERT_NE(val, nullptr);
    EXPECT_EQ(*val, 100u);
}

TEST(HashMapTest, FindMissing) {
    PhysHashMap<u32, u32> map;
    map.insert(1, 10);
    EXPECT_EQ(map.find(999), nullptr);
}

TEST(HashMapTest, UpdateExisting) {
    PhysHashMap<u32, u32> map;
    map.insert(5, 50);
    map.insert(5, 99);
    u32* val = map.find(5);
    ASSERT_NE(val, nullptr);
    EXPECT_EQ(*val, 99u);
    EXPECT_EQ(map.size(), 1u);
}

TEST(HashMapTest, Remove) {
    PhysHashMap<u32, u32> map;
    map.insert(10, 100);
    map.insert(20, 200);
    EXPECT_TRUE(map.remove(10));
    EXPECT_EQ(map.find(10), nullptr);
    EXPECT_NE(map.find(20), nullptr);
    EXPECT_EQ(map.size(), 1u);
}

TEST(HashMapTest, ManyInserts) {
    PhysHashMap<u32, u32> map(8);
    for (u32 i = 0; i < 100; ++i) {
        map.insert(i, i * 10);
    }
    EXPECT_EQ(map.size(), 100u);
    for (u32 i = 0; i < 100; ++i) {
        u32* val = map.find(i);
        ASSERT_NE(val, nullptr);
        EXPECT_EQ(*val, i * 10);
    }
}

TEST(HashMapTest, Clear) {
    PhysHashMap<u32, u32> map;
    map.insert(1, 1);
    map.insert(2, 2);
    map.clear();
    EXPECT_EQ(map.size(), 0u);
    EXPECT_EQ(map.find(1), nullptr);
}

TEST(HashMapTest, ForEach) {
    PhysHashMap<u32, u32> map;
    map.insert(1, 10);
    map.insert(2, 20);
    u32 sum = 0;
    map.forEach([&](u32, u32 val) { sum += val; });
    EXPECT_EQ(sum, 30u);
}
