// test_geometry.cpp — Geometry primitive tests
#include <impulse/phys_geometry.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(AABB3Test, Contains) {
    AABB3 box(Vec3(-1, -1, -1), Vec3(1, 1, 1));
    EXPECT_TRUE(box.contains(Vec3(0, 0, 0)));
    EXPECT_FALSE(box.contains(Vec3(2, 0, 0)));
}

TEST(AABB3Test, Intersects) {
    AABB3 a(Vec3(-1, -1, -1), Vec3(1, 1, 1));
    AABB3 b(Vec3(0, 0, 0), Vec3(2, 2, 2));
    EXPECT_TRUE(a.intersects(b));

    AABB3 c(Vec3(5, 5, 5), Vec3(6, 6, 6));
    EXPECT_FALSE(a.intersects(c));
}

TEST(AABB3Test, Merge) {
    AABB3 a(Vec3(0, 0, 0), Vec3(1, 1, 1));
    AABB3 b(Vec3(2, 2, 2), Vec3(3, 3, 3));
    AABB3 merged = a.merge(b);
    EXPECT_FLOAT_EQ(merged.min.x(), 0.0f);
    EXPECT_FLOAT_EQ(merged.max.x(), 3.0f);
}

TEST(AABB3Test, SurfaceArea) {
    AABB3 box(Vec3(0, 0, 0), Vec3(2, 3, 4));
    // SA = 2*(2*3 + 2*4 + 3*4) = 2*(6+8+12) = 52
    EXPECT_FLOAT_EQ(box.surfaceArea(), 52.0f);
}

TEST(RayTest, RayVsAABBHit) {
    Ray ray(Vec3(-5, 0.5f, 0.5f), Vec3(1, 0, 0));
    AABB3 box(Vec3(0, 0, 0), Vec3(1, 1, 1));
    f32 t = rayVsAABB(ray, box, 100.0f);
    EXPECT_GE(t, 0.0f);
    EXPECT_NEAR(t, 5.0f, 1e-5f);
}

TEST(RayTest, RayVsAABBMiss) {
    Ray ray(Vec3(-5, 5, 0), Vec3(1, 0, 0));
    AABB3 box(Vec3(0, 0, 0), Vec3(1, 1, 1));
    f32 t = rayVsAABB(ray, box, 100.0f);
    EXPECT_LT(t, 0.0f);
}

TEST(RayTest, RayVsSphere) {
    Ray ray(Vec3(0, 0, -5), Vec3(0, 0, 1));
    Sphere sphere(Vec3(0, 0, 0), 1.0f);
    f32 t = rayVsSphere(ray, sphere, 100.0f);
    EXPECT_NEAR(t, 4.0f, 1e-5f);
}

TEST(SegmentTest, ClosestPoint) {
    Segment seg(Vec3(0, 0, 0), Vec3(10, 0, 0));
    Vec3 cp = seg.closestPoint(Vec3(5, 5, 0));
    EXPECT_NEAR(cp.x(), 5.0f, 1e-5f);
    EXPECT_NEAR(cp.y(), 0.0f, 1e-5f);
}

TEST(OBBTest, Contains) {
    OBB obb(Vec3(0, 0, 0), Vec3(1, 1, 1), Mat33::identity());
    EXPECT_TRUE(obb.contains(Vec3(0.5f, 0.5f, 0.5f)));
    EXPECT_FALSE(obb.contains(Vec3(2, 0, 0)));
}
