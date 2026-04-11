// test_mat33.cpp — Mat33 unit tests
#include <impulse/phys_math.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(Mat33Test, Identity) {
    Mat33 m;
    EXPECT_FLOAT_EQ(m.at(0, 0), 1.0f);
    EXPECT_FLOAT_EQ(m.at(1, 1), 1.0f);
    EXPECT_FLOAT_EQ(m.at(2, 2), 1.0f);
    EXPECT_FLOAT_EQ(m.at(0, 1), 0.0f);
}

TEST(Mat33Test, Transpose) {
    Mat33 m(Vec3(1, 2, 3), Vec3(4, 5, 6), Vec3(7, 8, 9));
    Mat33 mt = m.transpose();
    EXPECT_FLOAT_EQ(mt.at(0, 1), m.at(1, 0));
    EXPECT_FLOAT_EQ(mt.at(1, 2), m.at(2, 1));
}

TEST(Mat33Test, Determinant) {
    Mat33 m(Vec3(1, 4, 7), Vec3(2, 5, 8), Vec3(3, 6, 9));
    EXPECT_NEAR(m.determinant(), 0.0f, 1e-5f);

    Mat33 id;
    EXPECT_FLOAT_EQ(id.determinant(), 1.0f);
}

TEST(Mat33Test, InverseOfIdentity) {
    Mat33 inv = Mat33::identity().inverse();
    EXPECT_NEAR(inv.at(0, 0), 1.0f, 1e-6f);
    EXPECT_NEAR(inv.at(1, 1), 1.0f, 1e-6f);
    EXPECT_NEAR(inv.at(2, 2), 1.0f, 1e-6f);
}

TEST(Mat33Test, RotationInverse) {
    Mat33 rot = Mat33::makeRotZ(0.5f);
    Mat33 inv = rot.inverse();
    Mat33 product = rot * inv;
    EXPECT_NEAR(product.at(0, 0), 1.0f, 1e-5f);
    EXPECT_NEAR(product.at(1, 1), 1.0f, 1e-5f);
    EXPECT_NEAR(product.at(0, 1), 0.0f, 1e-5f);
}

TEST(Mat33Test, MatVecMultiply) {
    Mat33 id;
    Vec3 v(1, 2, 3);
    Vec3 result = id * v;
    EXPECT_FLOAT_EQ(result.x(), 1.0f);
    EXPECT_FLOAT_EQ(result.y(), 2.0f);
    EXPECT_FLOAT_EQ(result.z(), 3.0f);
}

TEST(Mat33Test, MakeScale) {
    Mat33 s = Mat33::makeScale(Vec3(2, 3, 4));
    Vec3 v(1, 1, 1);
    Vec3 result = s * v;
    EXPECT_FLOAT_EQ(result.x(), 2.0f);
    EXPECT_FLOAT_EQ(result.y(), 3.0f);
    EXPECT_FLOAT_EQ(result.z(), 4.0f);
}
