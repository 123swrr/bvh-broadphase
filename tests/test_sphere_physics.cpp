#include "sphere_physics.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool approx(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) <= eps;
}

void check(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << "\n";
        std::exit(1);
    }
}

void test_elastic_head_on_equal_mass() {
    using namespace bvh;
    SphereBody a{{0.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    SphereBody b{{1.8f, 0.0f, 0.0f}, {-3.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    Contact c{0, 1, {1.0f, 0.0f, 0.0f}, 0.2f, {0.9f, 0.0f, 0.0f}};

    resolve_contact_impulse(a, b, c, 1.0f);
    // 等质量完全弹性正碰：交换速度！
    check(approx(a.velocity.x, -3.0f) && approx(b.velocity.x, 5.0f),
          "Equal-mass elastic head-on collision should swap velocities");
}

void test_unequal_mass_conservation() {
    using namespace bvh;
    const float m_a = 1.0f;
    const float m_b = 4.0f;
    SphereBody a{{0.0f, 0.0f, 0.0f}, {6.0f, 1.0f, 0.0f}, 1.0f, 1.0f / m_a};
    SphereBody b{{1.5f, 0.0f, 0.0f}, {-2.0f, -1.0f, 0.0f}, 1.0f, 1.0f / m_b};
    Contact c{0, 1, {1.0f, 0.0f, 0.0f}, 0.5f, {0.75f, 0.0f, 0.0f}};

    const Vec3 p_before = a.velocity * m_a + b.velocity * m_b;
    const float ke_before = 0.5f * m_a * length_sq(a.velocity) + 0.5f * m_b * length_sq(b.velocity);

    resolve_contact_impulse(a, b, c, 1.0f);

    const Vec3 p_after = a.velocity * m_a + b.velocity * m_b;
    const float ke_after = 0.5f * m_a * length_sq(a.velocity) + 0.5f * m_b * length_sq(b.velocity);

    check(approx(p_before.x, p_after.x) && approx(p_before.y, p_after.y) && approx(p_before.z, p_after.z),
          "Momentum must be conserved");
    check(approx(ke_before, ke_after, 1e-3f),
          "Kinetic energy must be conserved when restitution == 1");
    // 切向分量 (Y) 必须保持不变
    check(approx(a.velocity.y, 1.0f) && approx(b.velocity.y, -1.0f),
          "Tangential velocity must remain unchanged");
}

void test_inelastic_zero_restitution() {
    using namespace bvh;
    SphereBody a{{0.0f, 0.0f, 0.0f}, {4.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    SphereBody b{{1.5f, 0.0f, 0.0f}, {-2.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    Contact c{0, 1, {1.0f, 0.0f, 0.0f}, 0.5f, {0.75f, 0.0f, 0.0f}};

    resolve_contact_impulse(a, b, c, 0.0f);
    const float vn_after = dot(b.velocity - a.velocity, c.normal);
    check(approx(vn_after, 0.0f), "Inelastic (e=0) collision should zero normal relative velocity");
}

void test_separating_balls_untouched() {
    using namespace bvh;
    SphereBody a{{0.0f, 0.0f, 0.0f}, {-2.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    SphereBody b{{1.8f, 0.0f, 0.0f}, {3.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    Contact c{0, 1, {1.0f, 0.0f, 0.0f}, 0.2f, {0.9f, 0.0f, 0.0f}};

    resolve_contact_impulse(a, b, c, 1.0f);
    check(approx(a.velocity.x, -2.0f) && approx(b.velocity.x, 3.0f),
          "Already separating spheres must NOT receive an impulse");
}

void test_static_body_immovable() {
    using namespace bvh;
    SphereBody a{{0.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f}, 1.0f, 1.0f};
    SphereBody wall{{1.8f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 1.0f, 0.0f};
    Contact c{0, 1, {1.0f, 0.0f, 0.0f}, 0.2f, {0.9f, 0.0f, 0.0f}};

    resolve_contact_impulse(a, wall, c, 1.0f);
    correct_contact_position(a, wall, c, 0.0f, 1.0f);
    check(approx(wall.velocity.x, 0.0f) && approx(wall.position.x, 1.8f),
          "Static body must never move or gain velocity");
    check(approx(a.velocity.x, -5.0f) && approx(a.position.x, -0.2f),
          "Dynamic body should fully bounce and separate from static body");

    // 两个静态物体：不应除以 0 产生 NaN
    SphereBody s1{{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 1.0f, 0.0f};
    SphereBody s2{{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 1.0f, 0.0f};
    resolve_contact_impulse(s1, s2, c, 1.0f);
    correct_contact_position(s1, s2, c, 0.0f, 1.0f);
    check(std::isfinite(s1.velocity.x) && std::isfinite(s1.position.x),
          "Two static bodies must not produce NaN");
}

void test_positional_correction() {
    using namespace bvh;
    // 反质量 1:3，总穿透 0.4，slop=0, percent=1 -> a 退 0.1，b 进 0.3
    SphereBody a{{0.0f, 0.0f, 0.0f}, {}, 1.0f, 1.0f};
    SphereBody b{{1.6f, 0.0f, 0.0f}, {}, 1.0f, 3.0f};
    Contact c{0, 1, {1.0f, 0.0f, 0.0f}, 0.4f, {0.8f, 0.0f, 0.0f}};

    correct_contact_position(a, b, c, 0.0f, 1.0f);
    check(approx(a.position.x, -0.1f) && approx(b.position.x, 1.9f),
          "Positional correction should weight by inv_mass");

    // 小于 slop 时不应移动
    Contact tiny{0, 1, {1.0f, 0.0f, 0.0f}, 0.004f, {0.8f, 0.0f, 0.0f}};
    correct_contact_position(a, b, tiny, 0.005f, 0.8f);
    check(approx(a.position.x, -0.1f) && approx(b.position.x, 1.9f),
          "Penetration below slop must not move bodies");
}

void test_wall_bounds() {
    using namespace bvh;
    const AABB box{{-5.0f, -5.0f, -5.0f}, {5.0f, 5.0f, 5.0f}};
    SphereBody b{{-4.8f, 4.9f, 0.0f}, {-4.0f, 6.0f, 0.0f}, 0.5f, 1.0f};

    resolve_wall_bounds(b, box, 0.5f);
    check(approx(b.position.x, -4.5f) && approx(b.velocity.x, 2.0f),
          "Left wall clamp/bounce failed");
    check(approx(b.position.y, 4.5f) && approx(b.velocity.y, -3.0f),
          "Top wall clamp/bounce failed");

    // 已经朝箱内飞的球不应再次反向
    SphereBody inward{{-4.8f, 0.0f, 0.0f}, {3.0f, 0.0f, 0.0f}, 0.5f, 1.0f};
    resolve_wall_bounds(inward, box, 0.5f);
    check(approx(inward.position.x, -4.5f) && approx(inward.velocity.x, 3.0f),
          "Inward velocity must not be inverted at wall");
}

void test_world_step_integration() {
    using namespace bvh;
    SpherePhysicsWorld world;
    world.config().world_bounds = {{-6.0f, -6.0f, -6.0f}, {6.0f, 6.0f, 6.0f}};
    world.config().restitution = 0.8f;

    for (int i = 0; i < 20; ++i) {
        const float x = -4.0f + static_cast<float>(i % 5) * 2.0f;
        const float y = -2.0f + static_cast<float>(i / 5) * 1.5f;
        SphereBody b{};
        b.position = {x, y, 0.0f};
        b.velocity = {(i % 2 == 0 ? 3.0f : -3.0f), 1.0f, (i % 3 == 0 ? 2.0f : -1.0f)};
        b.radius = 0.6f;
        b.inv_mass = 1.0f;
        world.add_body(b);
    }

    for (int frame = 0; frame < 120; ++frame) {
        world.step(1.0f / 60.0f);
    }

    const AABB& bounds = world.config().world_bounds;
    for (const SphereBody& b : world.bodies()) {
        check(std::isfinite(b.position.x) && std::isfinite(b.position.y) && std::isfinite(b.position.z),
              "Simulated position became NaN/Inf");
        check(std::isfinite(b.velocity.x) && std::isfinite(b.velocity.y) && std::isfinite(b.velocity.z),
              "Simulated velocity became NaN/Inf");
        check(b.position.x >= bounds.min.x + b.radius - 1e-4f &&
              b.position.x <= bounds.max.x - b.radius + 1e-4f &&
              b.position.y >= bounds.min.y + b.radius - 1e-4f &&
              b.position.y <= bounds.max.y - b.radius + 1e-4f &&
              b.position.z >= bounds.min.z + b.radius - 1e-4f &&
              b.position.z <= bounds.max.z - b.radius + 1e-4f,
              "Sphere escaped world bounds");
    }
}

} // namespace

int main() {
    test_elastic_head_on_equal_mass();
    test_unequal_mass_conservation();
    test_inelastic_zero_restitution();
    test_separating_balls_untouched();
    test_static_body_immovable();
    test_positional_correction();
    test_wall_bounds();
    test_world_step_integration();
    std::cout << "[PASS] All sphere physics solver unit tests passed.\n";
    return 0;
}
