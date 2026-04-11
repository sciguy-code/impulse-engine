// test_quaternion.cpp — Quaternion unit tests
#include <impulse/phys_math.h>
#include <gtest/gtest.h>
#include <cmath>
using namespace impulse;

TEST(QuaternionTest, Identity) {
    Quaternion q = Quaternion::identity();
    EXPECT_FLOAT_EQ(q.x(), 0.0f);
    EXPECT_FLOAT_EQ(q.y(), 0.0f);
    EXPECT_FLOAT_EQ(q.z(), 0.0f);
    EXPECT_FLOAT_EQ(q.w(), 1.0f);
}

TEST(QuaternionTest, AxisAngle) {
    Quaternion q = Quaternion::fromAxisAngle(Vec3::unitZ(), PHYS_HALF_PI);
    Vec3 v = q.rotate(Vec3::unitX());
    EXPECT_NEAR(v.x(), 0.0f, 1e-5f);
    EXPECT_NEAR(v.y(), 1.0f, 1e-5f);
    EXPECT_NEAR(v.z(), 0.0f, 1e-5f);
}

TEST(QuaternionTest, Conjugate) {
    Quaternion q(1, 2, 3, 4);
    Quaternion qc = q.conjugate();
    EXPECT_FLOAT_EQ(qc.x(), -1.0f);
    EXPECT_FLOAT_EQ(qc.y(), -2.0f);
    EXPECT_FLOAT_EQ(qc.z(), -3.0f);
    EXPECT_FLOAT_EQ(qc.w(), 4.0f);
}

TEST(QuaternionTest, NormalizeLength) {
    Quaternion q(1, 2, 3, 4);
    Quaternion qn = q.normalize();
    EXPECT_NEAR(qn.length(), 1.0f, 1e-6f);
}

TEST(QuaternionTest, RotateIdentity) {
    Quaternion q = Quaternion::identity();
    Vec3 v(1, 2, 3);
    Vec3 result = q.rotate(v);
    EXPECT_NEAR(result.x(), 1.0f, 1e-6f);
    EXPECT_NEAR(result.y(), 2.0f, 1e-6f);
    EXPECT_NEAR(result.z(), 3.0f, 1e-6f);
}

TEST(QuaternionTest, Rotate180) {
    Quaternion q = Quaternion::fromAxisAngle(Vec3::unitY(), PHYS_PI);
    Vec3 v(1, 0, 0);
    Vec3 result = q.rotate(v);
    EXPECT_NEAR(result.x(), -1.0f, 1e-5f);
    EXPECT_NEAR(result.y(), 0.0f, 1e-5f);
    EXPECT_NEAR(result.z(), 0.0f, 1e-4f);
}

TEST(QuaternionTest, InverseRotate) {
    Quaternion q = Quaternion::fromAxisAngle(Vec3::unitZ(), 0.7f);
    Vec3 v(1, 2, 3);
    Vec3 rotated = q.rotate(v);
    Vec3 restored = q.inverseRotate(rotated);
    EXPECT_NEAR(restored.x(), v.x(), 1e-5f);
    EXPECT_NEAR(restored.y(), v.y(), 1e-5f);
    EXPECT_NEAR(restored.z(), v.z(), 1e-5f);
}

TEST(QuaternionTest, ToMat33RoundTrip) {
    Quaternion q = Quaternion::fromAxisAngle(Vec3(1, 1, 1).normalize(), 1.2f);
    Mat33 m = q.toMat33();
    Quaternion q2 = Quaternion::fromMat33(m);

    // Quaternions can differ by sign
    f32 dotProduct = q.dot(q2);
    EXPECT_NEAR(std::abs(dotProduct), 1.0f, 1e-5f);
}

TEST(QuaternionTest, SlerpEndpoints) {
    Quaternion a = Quaternion::identity();
    Quaternion b = Quaternion::fromAxisAngle(Vec3::unitY(), 1.0f);

    Quaternion t0 = Quaternion::slerp(a, b, 0.0f);
    EXPECT_NEAR(std::abs(a.dot(t0)), 1.0f, 1e-5f);

    Quaternion t1 = Quaternion::slerp(a, b, 1.0f);
    EXPECT_NEAR(std::abs(b.dot(t1)), 1.0f, 1e-5f);
}

TEST(QuaternionTest, EulerRoundTrip) {
    Quaternion q = Quaternion::fromEulerXYZ(0.3f, 0.5f, 0.7f);
    Vec3 euler = q.toEulerXYZ();
    EXPECT_NEAR(euler.x(), 0.3f, 1e-4f);
    EXPECT_NEAR(euler.y(), 0.5f, 1e-4f);
    EXPECT_NEAR(euler.z(), 0.7f, 1e-4f);
}

TEST(QuaternionTest, Multiply) {
    Quaternion a = Quaternion::fromAxisAngle(Vec3::unitZ(), PHYS_HALF_PI);
    Quaternion b = Quaternion::fromAxisAngle(Vec3::unitZ(), PHYS_HALF_PI);
    Quaternion c = a * b;
    // Two 90° rotations = 180° rotation
    Vec3 result = c.rotate(Vec3::unitX());
    EXPECT_NEAR(result.x(), -1.0f, 1e-5f);
    EXPECT_NEAR(result.y(), 0.0f, 1e-4f);
}
