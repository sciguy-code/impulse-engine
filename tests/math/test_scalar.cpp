// test_scalar.cpp — Scalar math utility tests
#include <impulse/phys_math_scalar.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(ScalarTest, Clamp) {
    EXPECT_FLOAT_EQ(phys_clamp(5.0f, 0.0f, 10.0f), 5.0f);
    EXPECT_FLOAT_EQ(phys_clamp(-1.0f, 0.0f, 10.0f), 0.0f);
    EXPECT_FLOAT_EQ(phys_clamp(15.0f, 0.0f, 10.0f), 10.0f);
}

TEST(ScalarTest, Lerp) {
    EXPECT_FLOAT_EQ(phys_lerp(0.0f, 10.0f, 0.5f), 5.0f);
    EXPECT_FLOAT_EQ(phys_lerp(0.0f, 10.0f, 0.0f), 0.0f);
    EXPECT_FLOAT_EQ(phys_lerp(0.0f, 10.0f, 1.0f), 10.0f);
}

TEST(ScalarTest, MinMax) {
    EXPECT_FLOAT_EQ(phys_min(3.0f, 7.0f), 3.0f);
    EXPECT_FLOAT_EQ(phys_max(3.0f, 7.0f), 7.0f);
}

TEST(ScalarTest, Abs) {
    EXPECT_FLOAT_EQ(phys_abs(-5.0f), 5.0f);
    EXPECT_FLOAT_EQ(phys_abs(5.0f), 5.0f);
}

TEST(ScalarTest, AlignUp) {
    EXPECT_EQ(phys_align_up(10u, 16u), 16u);
    EXPECT_EQ(phys_align_up(16u, 16u), 16u);
    EXPECT_EQ(phys_align_up(17u, 16u), 32u);
}

TEST(ScalarTest, NextPowerOf2) {
    EXPECT_EQ(phys_next_power_of_2(5u), 8u);
    EXPECT_EQ(phys_next_power_of_2(8u), 8u);
    EXPECT_EQ(phys_next_power_of_2(9u), 16u);
}
