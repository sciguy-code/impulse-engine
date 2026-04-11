// test_gjk.cpp — GJK/EPA narrowphase tests
#include <impulse/phys_narrowphase.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(GJKTest, SeparatedSpheres) {
    ShapeDesc a; a.type = ShapeType::Sphere; a.sphere.radius = 1.0f;
    ShapeDesc b; b.type = ShapeType::Sphere; b.sphere.radius = 1.0f;

    Transform tA(Vec3(0, 0, 0), Quaternion::identity());
    Transform tB(Vec3(5, 0, 0), Quaternion::identity());

    GjkResult result = gjkDistance(a, tA, b, tB, nullptr);
    EXPECT_FALSE(result.overlapping);
    EXPECT_GT(result.distance, 0.0f);
    EXPECT_NEAR(result.distance, 3.0f, 0.5f);  // 5.0 - 2*1.0 = 3.0
}

TEST(GJKTest, OverlappingSpheres) {
    ShapeDesc a; a.type = ShapeType::Sphere; a.sphere.radius = 1.0f;
    ShapeDesc b; b.type = ShapeType::Sphere; b.sphere.radius = 1.0f;

    Transform tA(Vec3(0, 0, 0), Quaternion::identity());
    Transform tB(Vec3(1, 0, 0), Quaternion::identity());

    GjkResult result = gjkDistance(a, tA, b, tB, nullptr);
    EXPECT_TRUE(result.overlapping);
}

TEST(GJKTest, TouchingSpheres) {
    ShapeDesc a; a.type = ShapeType::Sphere; a.sphere.radius = 1.0f;
    ShapeDesc b; b.type = ShapeType::Sphere; b.sphere.radius = 1.0f;

    Transform tA(Vec3(0, 0, 0), Quaternion::identity());
    Transform tB(Vec3(2.0f, 0, 0), Quaternion::identity());

    GjkResult result = gjkDistance(a, tA, b, tB, nullptr);
    EXPECT_NEAR(result.distance, 0.0f, 0.1f);
}

TEST(ContactTest, SphereContacts) {
    ShapeDesc a; a.type = ShapeType::Sphere; a.sphere.radius = 1.0f; a.friction = 0.5f; a.restitution = 0.3f;
    ShapeDesc b; b.type = ShapeType::Sphere; b.sphere.radius = 1.0f; b.friction = 0.5f; b.restitution = 0.3f;

    Transform tA(Vec3(0, 0, 0), Quaternion::identity());
    Transform tB(Vec3(1.5f, 0, 0), Quaternion::identity());

    ContactManifold manifold;
    generateContacts(a, tA, b, tB, manifold);
    EXPECT_GE(manifold.pointCount, 1u);
    EXPECT_GT(manifold.points[0].penetration, 0.0f);
}
