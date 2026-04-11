// test_mat44.cpp — Mat44 unit tests
#include <impulse/phys_math.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(Mat44Test, Identity) {
    Mat44 m;
    EXPECT_FLOAT_EQ(m.at(0, 0), 1.0f);
    EXPECT_FLOAT_EQ(m.at(3, 3), 1.0f);
    EXPECT_FLOAT_EQ(m.at(0, 3), 0.0f);
}

TEST(Mat44Test, Translation) {
    Mat44 t = Mat44::makeTranslation(Vec3(3, 4, 5));
    Vec4 p(0, 0, 0, 1);
    Vec4 result = t * p;
    EXPECT_NEAR(result.x(), 3.0f, 1e-6f);
    EXPECT_NEAR(result.y(), 4.0f, 1e-6f);
    EXPECT_NEAR(result.z(), 5.0f, 1e-6f);
    EXPECT_NEAR(result.w(), 1.0f, 1e-6f);
}

TEST(Mat44Test, Scale) {
    Mat44 s = Mat44::makeScale(Vec3(2, 3, 4));
    Vec4 p(1, 1, 1, 1);
    Vec4 result = s * p;
    EXPECT_NEAR(result.x(), 2.0f, 1e-6f);
    EXPECT_NEAR(result.y(), 3.0f, 1e-6f);
    EXPECT_NEAR(result.z(), 4.0f, 1e-6f);
}

TEST(Mat44Test, InverseIdentity) {
    Mat44 inv = Mat44::identity().inverse();
    EXPECT_NEAR(inv.at(0, 0), 1.0f, 1e-6f);
    EXPECT_NEAR(inv.at(3, 3), 1.0f, 1e-6f);
}

TEST(Mat44Test, Transpose) {
    Mat44 m;
    m.cols[1] = Vec4(0, 1, 0, 0.5f);
    Mat44 mt = m.transpose();
    EXPECT_FLOAT_EQ(mt.at(3, 1), 0.5f);
}

TEST(Mat44Test, Determinant) {
    Mat44 id;
    EXPECT_NEAR(id.determinant(), 1.0f, 1e-6f);
}
