// test_world.cpp — PhysWorld integration tests
#include <impulse/phys_world.h>
#include <gtest/gtest.h>
using namespace impulse;

TEST(WorldTest, CreateAndDestroy) {
    PhysWorld world;
    BodyDesc desc;
    desc.position = Vec3(0, 10, 0);
    desc.type = BodyType::Dynamic;
    BodyId id = world.createBody(desc);
    EXPECT_TRUE(world.isBodyValid(id));
    world.destroyBody(id);
    EXPECT_FALSE(world.isBodyValid(id));
}

TEST(WorldTest, GravityFall) {
    WorldConfig config;
    config.gravity = Vec3(0, -10, 0);
    PhysWorld world(config);

    BodyDesc desc;
    desc.position = Vec3(0, 100, 0);
    desc.type = BodyType::Dynamic;
    BodyId ball = world.createBody(desc);

    ShapeDesc shape;
    shape.type = ShapeType::Sphere;
    shape.sphere.radius = 1.0f;
    ShapeId sid = world.createShape(shape);
    world.attachShape(ball, sid);

    // Step for 1 second (60 steps at ~16.6ms)
    for (int i = 0; i < 60; ++i) {
        world.step(1.0f / 60.0f);
    }

    Vec3 pos = world.getPosition(ball);
    EXPECT_LT(pos.y(), 100.0f);  // Ball should have fallen
}

TEST(WorldTest, StaticBodyDoesNotMove) {
    PhysWorld world;
    BodyDesc desc;
    desc.position = Vec3(0, 5, 0);
    desc.type = BodyType::Static;
    BodyId id = world.createBody(desc);

    world.step(1.0f / 60.0f);
    world.step(1.0f / 60.0f);

    Vec3 pos = world.getPosition(id);
    EXPECT_FLOAT_EQ(pos.y(), 5.0f);
}

TEST(WorldTest, SetGetVelocity) {
    PhysWorld world;
    BodyDesc desc;
    desc.type = BodyType::Dynamic;
    BodyId id = world.createBody(desc);

    world.setLinearVelocity(id, Vec3(1, 2, 3));
    Vec3 vel = world.getLinearVelocity(id);
    EXPECT_NEAR(vel.x(), 1.0f, 1e-6f);
    EXPECT_NEAR(vel.y(), 2.0f, 1e-6f);
    EXPECT_NEAR(vel.z(), 3.0f, 1e-6f);
}

TEST(WorldTest, ApplyForce) {
    WorldConfig config;
    config.gravity = Vec3::zero();
    PhysWorld world(config);

    BodyDesc desc;
    desc.type = BodyType::Dynamic;
    BodyId id = world.createBody(desc);

    ShapeDesc shape;
    shape.type = ShapeType::Sphere;
    shape.sphere.radius = 1.0f;
    ShapeId sid = world.createShape(shape);
    world.attachShape(id, sid);

    world.applyForce(id, Vec3(100, 0, 0));
    world.step(1.0f / 60.0f);

    Vec3 vel = world.getLinearVelocity(id);
    EXPECT_GT(vel.x(), 0.0f);
}

TEST(WorldTest, Statistics) {
    PhysWorld world;
    BodyDesc d; d.type = BodyType::Dynamic;
    world.createBody(d);
    world.createBody(d);
    world.step(1.0f / 60.0f);
    EXPECT_EQ(world.stats().bodyCount, 2u);
}

TEST(WorldTest, StateHash) {
    WorldConfig config;
    config.gravity = Vec3(0, -10, 0);
    PhysWorld world(config);

    BodyDesc desc;
    desc.position = Vec3(0, 10, 0);
    desc.type = BodyType::Dynamic;
    world.createBody(desc);

    u64 hash1 = world.stateHash();
    world.step(1.0f / 60.0f);
    u64 hash2 = world.stateHash();
    EXPECT_NE(hash1, hash2);
}
