// test_array.cpp — PhysArray tests
#include <impulse/phys_allocator.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(PhysArrayTest, PushBackAndAccess) {
    PhysArray<i32> arr;
    arr.pushBack(10);
    arr.pushBack(20);
    arr.pushBack(30);
    EXPECT_EQ(arr.size(), 3u);
    EXPECT_EQ(arr[0], 10);
    EXPECT_EQ(arr[1], 20);
    EXPECT_EQ(arr[2], 30);
}

TEST(PhysArrayTest, Reserve) {
    PhysArray<f32> arr;
    arr.reserve(1000);
    EXPECT_GE(arr.capacity(), 1000u);
    EXPECT_EQ(arr.size(), 0u);
}

TEST(PhysArrayTest, Resize) {
    PhysArray<i32> arr;
    arr.resize(10, 42);
    EXPECT_EQ(arr.size(), 10u);
    for (u32 i = 0; i < 10; ++i) {
        EXPECT_EQ(arr[i], 42);
    }
}

TEST(PhysArrayTest, SwapRemove) {
    PhysArray<i32> arr;
    arr.pushBack(1);
    arr.pushBack(2);
    arr.pushBack(3);
    arr.swapRemove(0);
    EXPECT_EQ(arr.size(), 2u);
    EXPECT_EQ(arr[0], 3);  // Last element swapped in
    EXPECT_EQ(arr[1], 2);
}

TEST(PhysArrayTest, PopBack) {
    PhysArray<i32> arr;
    arr.pushBack(5);
    arr.pushBack(10);
    arr.popBack();
    EXPECT_EQ(arr.size(), 1u);
    EXPECT_EQ(arr.back(), 5);
}

TEST(PhysArrayTest, RangeForeach) {
    PhysArray<i32> arr;
    arr.pushBack(1);
    arr.pushBack(2);
    arr.pushBack(3);
    i32 sum = 0;
    for (auto v : arr) { sum += v; }
    EXPECT_EQ(sum, 6);
}

TEST(PhysArrayTest, MoveSemantics) {
    PhysArray<i32> a;
    a.pushBack(1);
    a.pushBack(2);
    PhysArray<i32> b = std::move(a);
    EXPECT_EQ(b.size(), 2u);
    EXPECT_TRUE(a.empty());
}
