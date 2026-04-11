// test_transform.cpp — Transform unit tests
#include <impulse/phys_math.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(TransformTest, Identity) {
    Transform t = Transform::identity();
    Vec3 p(1, 2, 3);
    Vec3 result = t.transformPoint(p);
    EXPECT_NEAR(result.x(), 1.0f, 1e-6f);
    EXPECT_NEAR(result.y(), 2.0f, 1e-6f);
    EXPECT_NEAR(result.z(), 3.0f, 1e-6f);
}

TEST(TransformTest, Translation) {
    Transform t(Vec3(10, 20, 30), Quaternion::identity());
    Vec3 p(1, 2, 3);
    Vec3 result = t.transformPoint(p);
    EXPECT_NEAR(result.x(), 11.0f, 1e-6f);
    EXPECT_NEAR(result.y(), 22.0f, 1e-6f);
    EXPECT_NEAR(result.z(), 33.0f, 1e-6f);
}

TEST(TransformTest, Invert) {
    Transform t(Vec3(5, 10, 15), Quaternion::fromAxisAngle(Vec3::unitY(), 0.5f));
    Transform inv = t.invert();
    Vec3 p(3, 7, 11);
    Vec3 transformed = t.transformPoint(p);
    Vec3 restored = inv.transformPoint(transformed);
    EXPECT_NEAR(restored.x(), p.x(), 1e-4f);
    EXPECT_NEAR(restored.y(), p.y(), 1e-4f);
    EXPECT_NEAR(restored.z(), p.z(), 1e-4f);
}

TEST(TransformTest, Compose) {
    Transform a(Vec3(1, 0, 0), Quaternion::identity());
    Transform b(Vec3(0, 2, 0), Quaternion::identity());
    Transform ab = a.compose(b);
    Vec3 result = ab.transformPoint(Vec3::zero());
    EXPECT_NEAR(result.x(), 1.0f, 1e-6f);
    EXPECT_NEAR(result.y(), 2.0f, 1e-6f);
}

TEST(TransformTest, TransformDirection) {
    Transform t(Vec3(100, 200, 300), Quaternion::identity());
    Vec3 dir = t.transformDirection(Vec3::unitX());
    // Direction should not be affected by translation
    EXPECT_NEAR(dir.x(), 1.0f, 1e-6f);
    EXPECT_NEAR(dir.y(), 0.0f, 1e-6f);
    EXPECT_NEAR(dir.z(), 0.0f, 1e-6f);
}
