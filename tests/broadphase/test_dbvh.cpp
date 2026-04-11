// test_dbvh.cpp — Dynamic BVH broadphase tests
#include <impulse/phys_broadphase.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(DBVHTest, AddAndQuery) {
    DynamicBVH bvh;
    ProxyId a = bvh.addProxy(AABB3(Vec3(0, 0, 0), Vec3(1, 1, 1)), 0);
    ProxyId b = bvh.addProxy(AABB3(Vec3(0.5f, 0.5f, 0.5f), Vec3(1.5f, 1.5f, 1.5f)), 1);

    EXPECT_TRUE(a.isValid());
    EXPECT_TRUE(b.isValid());

    PairList pairs;
    bvh.queryOverlappingPairs(pairs);
    EXPECT_GE(pairs.current.size(), 1u);
}

TEST(DBVHTest, NoOverlap) {
    DynamicBVH bvh;
    bvh.addProxy(AABB3(Vec3(0, 0, 0), Vec3(1, 1, 1)), 0);
    bvh.addProxy(AABB3(Vec3(10, 10, 10), Vec3(11, 11, 11)), 1);

    PairList pairs;
    bvh.queryOverlappingPairs(pairs);
    EXPECT_EQ(pairs.current.size(), 0u);
}

TEST(DBVHTest, RayQuery) {
    DynamicBVH bvh;
    bvh.addProxy(AABB3(Vec3(5, -1, -1), Vec3(6, 1, 1)), 42);

    PhysArray<ProxyId> hits;
    Ray ray(Vec3(0, 0, 0), Vec3(1, 0, 0));
    bvh.queryRay(ray, 100.0f, [&](ProxyId id) -> bool {
        hits.pushBack(id);
        return true;
    });
    EXPECT_GE(hits.size(), 1u);
}

TEST(DBVHTest, UpdateProxy) {
    DynamicBVH bvh;
    ProxyId a = bvh.addProxy(AABB3(Vec3(0, 0, 0), Vec3(1, 1, 1)), 0);
    bvh.addProxy(AABB3(Vec3(10, 10, 10), Vec3(11, 11, 11)), 1);

    // Move a to overlap with b
    bvh.updateProxy(a, AABB3(Vec3(10, 10, 10), Vec3(11, 11, 11)));

    PairList pairs;
    bvh.queryOverlappingPairs(pairs);
    EXPECT_GE(pairs.current.size(), 1u);
}

TEST(DBVHTest, RemoveProxy) {
    DynamicBVH bvh;
    ProxyId a = bvh.addProxy(AABB3(Vec3(0, 0, 0), Vec3(1, 1, 1)), 0);
    bvh.addProxy(AABB3(Vec3(0.5f, 0.5f, 0.5f), Vec3(1.5f, 1.5f, 1.5f)), 1);
    bvh.removeProxy(a);

    PairList pairs;
    bvh.queryOverlappingPairs(pairs);
    EXPECT_EQ(pairs.current.size(), 0u);
}
