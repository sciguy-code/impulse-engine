// test_vec3.cpp — Vec3 unit tests
#include <impulse/phys_math.h>

#include <gtest/gtest.h>

#include <cmath>

using namespace impulse;

TEST(Vec3Test, DefaultConstructor) {
    Vec3 v;
    EXPECT_FLOAT_EQ(v.x(), 0.0f);
    EXPECT_FLOAT_EQ(v.y(), 0.0f);
    EXPECT_FLOAT_EQ(v.z(), 0.0f);
}

TEST(Vec3Test, ComponentConstructor) {
    Vec3 v(1.0f, 2.0f, 3.0f);
    EXPECT_FLOAT_EQ(v.x(), 1.0f);
    EXPECT_FLOAT_EQ(v.y(), 2.0f);
    EXPECT_FLOAT_EQ(v.z(), 3.0f);
}

TEST(Vec3Test, Addition) {
    Vec3 a(1.0f, 2.0f, 3.0f);
    Vec3 b(4.0f, 5.0f, 6.0f);
    Vec3 c = a + b;
    EXPECT_FLOAT_EQ(c.x(), 5.0f);
    EXPECT_FLOAT_EQ(c.y(), 7.0f);
    EXPECT_FLOAT_EQ(c.z(), 9.0f);
}

TEST(Vec3Test, Subtraction) {
    Vec3 a(10.0f, 20.0f, 30.0f);
    Vec3 b(1.0f, 2.0f, 3.0f);
    Vec3 c = a - b;
    EXPECT_FLOAT_EQ(c.x(), 9.0f);
    EXPECT_FLOAT_EQ(c.y(), 18.0f);
    EXPECT_FLOAT_EQ(c.z(), 27.0f);
}

TEST(Vec3Test, ScalarMultiply) {
    Vec3 v(2.0f, 3.0f, 4.0f);
    Vec3 scaled = v * 3.0f;
    EXPECT_FLOAT_EQ(scaled.x(), 6.0f);
    EXPECT_FLOAT_EQ(scaled.y(), 9.0f);
    EXPECT_FLOAT_EQ(scaled.z(), 12.0f);
}

TEST(Vec3Test, DotProduct) {
    Vec3 a(1.0f, 0.0f, 0.0f);
    Vec3 b(0.0f, 1.0f, 0.0f);
    EXPECT_FLOAT_EQ(a.dot(b), 0.0f);

    Vec3 c(1.0f, 2.0f, 3.0f);
    Vec3 d(4.0f, 5.0f, 6.0f);
    EXPECT_FLOAT_EQ(c.dot(d), 32.0f);
}

TEST(Vec3Test, CrossProduct) {
    Vec3 x = Vec3::unitX();
    Vec3 y = Vec3::unitY();
    Vec3 z = x.cross(y);
    EXPECT_NEAR(z.x(), 0.0f, 1e-6f);
    EXPECT_NEAR(z.y(), 0.0f, 1e-6f);
    EXPECT_NEAR(z.z(), 1.0f, 1e-6f);
}

TEST(Vec3Test, Length) {
    Vec3 v(3.0f, 4.0f, 0.0f);
    EXPECT_FLOAT_EQ(v.length(), 5.0f);
    EXPECT_FLOAT_EQ(v.lengthSq(), 25.0f);
}

TEST(Vec3Test, Normalize) {
    Vec3 v(0.0f, 3.0f, 4.0f);
    Vec3 n = v.normalize();
    EXPECT_NEAR(n.length(), 1.0f, 1e-6f);
}

TEST(Vec3Test, Lerp) {
    Vec3 a(0.0f, 0.0f, 0.0f);
    Vec3 b(10.0f, 20.0f, 30.0f);
    Vec3 mid = a.lerp(b, 0.5f);
    EXPECT_NEAR(mid.x(), 5.0f, 1e-6f);
    EXPECT_NEAR(mid.y(), 10.0f, 1e-6f);
    EXPECT_NEAR(mid.z(), 15.0f, 1e-6f);
}

TEST(Vec3Test, Negation) {
    Vec3 v(1.0f, -2.0f, 3.0f);
    Vec3 neg = -v;
    EXPECT_FLOAT_EQ(neg.x(), -1.0f);
    EXPECT_FLOAT_EQ(neg.y(), 2.0f);
    EXPECT_FLOAT_EQ(neg.z(), -3.0f);
}

TEST(Vec3Test, ComponentMinMax) {
    Vec3 a(1.0f, 5.0f, 3.0f);
    Vec3 b(4.0f, 2.0f, 6.0f);
    Vec3 mn = a.componentMin(b);
    Vec3 mx = a.componentMax(b);
    EXPECT_FLOAT_EQ(mn.x(), 1.0f);
    EXPECT_FLOAT_EQ(mn.y(), 2.0f);
    EXPECT_FLOAT_EQ(mn.z(), 3.0f);
    EXPECT_FLOAT_EQ(mx.x(), 4.0f);
    EXPECT_FLOAT_EQ(mx.y(), 5.0f);
    EXPECT_FLOAT_EQ(mx.z(), 6.0f);
}

TEST(Vec3Test, StaticConstants) {
    EXPECT_FLOAT_EQ(Vec3::zero().lengthSq(), 0.0f);
    EXPECT_FLOAT_EQ(Vec3::unitX().x(), 1.0f);
    EXPECT_FLOAT_EQ(Vec3::unitY().y(), 1.0f);
    EXPECT_FLOAT_EQ(Vec3::unitZ().z(), 1.0f);
    EXPECT_FLOAT_EQ(Vec3::gravity().y(), -9.81f);
}
