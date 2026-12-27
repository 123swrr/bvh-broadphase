#include "flat_bvh.hpp"
#include "narrowphase.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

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

void test_separated_and_false_positive() {
    using namespace bvh;
    // 两个半径为 1 的球沿对角线放置，球心距 = sqrt(1.5^2 + 1.5^2) ≈ 2.121 > 2.0
    // 但外接 AABB 已经重叠！（宽相假阳性）
    const Sphere sa{{0.0f, 0.0f, 0.0f}, 1.0f};
    const Sphere sb{{1.5f, 1.5f, 0.0f}, 1.0f};
    check(sa.to_aabb().overlaps(sb.to_aabb()), "Expected broadphase AABBs to overlap");

    Contact c{};
    check(!test_sphere_sphere(0, sa, 1, sb, c), "Diagonal false positive should NOT collide");
}

void test_tangent() {
    using namespace bvh;
    const Sphere sa{{0.0f, 0.0f, 0.0f}, 1.0f};
    const Sphere sb{{2.0f, 0.0f, 0.0f}, 1.0f};
    Contact c{};
    check(!test_sphere_sphere(0, sa, 1, sb, c), "Exact tangent spheres should return false");
}

void test_overlap_axis_and_diagonal() {
    using namespace bvh;
    // X 轴重叠
    {
        const Sphere sa{{0.0f, 0.0f, 0.0f}, 1.0f};
        const Sphere sb{{1.6f, 0.0f, 0.0f}, 1.0f};
        Contact c{};
        check(test_sphere_sphere(3, sa, 7, sb, c), "Overlapping spheres along X should collide");
        check(c.a == 3 && c.b == 7, "Contact indices mismatch");
        check(approx(c.normal.x, 1.0f) && approx(c.normal.y, 0.0f) && approx(c.normal.z, 0.0f),
              "Normal should point +X from a to b");
        check(approx(c.penetration, 0.4f), "Penetration should be 0.4");
        check(approx(c.point.x, 0.8f) && approx(c.point.y, 0.0f) && approx(c.point.z, 0.0f),
              "Contact point should be at (0.8, 0, 0)");
    }

    // 3D 斜向重叠
    {
        const Sphere sa{{1.0f, 2.0f, 3.0f}, 2.0f};
        const Sphere sb{{4.0f, 6.0f, 3.0f}, 4.0f}; // d=(3,4,0), dist=5, r_sum=6, pen=1
        Contact c{};
        check(test_sphere_sphere(0, sa, 1, sb, c), "Diagonal overlapping spheres should collide");
        check(approx(length(c.normal), 1.0f), "Normal must be unit length");
        check(approx(c.normal.x, 0.6f) && approx(c.normal.y, 0.8f) && approx(c.normal.z, 0.0f),
              "Normal should be (0.6, 0.8, 0)");
        check(approx(c.penetration, 1.0f), "Penetration should be 1.0");
        // point = (1,2,3) + (0.6,0.8,0) * (2.0 - 0.5) = (1.9, 3.2, 3.0)
        check(approx(c.point.x, 1.9f) && approx(c.point.y, 3.2f) && approx(c.point.z, 3.0f),
              "Diagonal contact point mismatch");
    }
}

void test_concentric_degenerate() {
    using namespace bvh;
    const Sphere sa{{2.0f, -1.0f, 0.5f}, 1.0f};
    const Sphere sb{{2.0f, -1.0f, 0.5f}, 1.5f};
    Contact c{};
    check(test_sphere_sphere(0, sa, 1, sb, c), "Concentric spheres should collide");
    check(std::isfinite(c.normal.x) && std::isfinite(c.normal.y) && std::isfinite(c.normal.z),
          "Concentric normal must not be NaN/Inf");
    check(approx(length(c.normal), 1.0f), "Concentric normal must be unit length");
    check(approx(c.penetration, 2.5f), "Concentric penetration should equal r_sum");
    check(approx(c.point.x, sa.center.x) && approx(c.point.y, sa.center.y) && approx(c.point.z, sa.center.z),
          "Concentric contact point should fall back to sa.center");
}

void test_deep_containment() {
    using namespace bvh;
    // b 完全包围在 a 内：dist=5, r_a=10, r_b=1 -> 接触点应落在小球 b 的球心
    {
        const Sphere sa{{0.0f, 0.0f, 0.0f}, 10.0f};
        const Sphere sb{{5.0f, 0.0f, 0.0f}, 1.0f};
        Contact c{};
        check(test_sphere_sphere(0, sa, 1, sb, c), "Contained sphere b should collide with a");
        check(approx(c.normal.x, 1.0f) && approx(c.normal.y, 0.0f) && approx(c.normal.z, 0.0f),
              "Containment normal should point from a to b");
        check(approx(c.penetration, 6.0f), "Containment penetration should be 6.0");
        check(approx(c.point.x, sb.center.x) && approx(c.point.y, sb.center.y) && approx(c.point.z, sb.center.z),
              "Containment contact point should fall inside smaller sphere b");
    }

    // a 完全包围在 b 内：dist=5, r_a=1, r_b=10 -> 接触点应落在小球 a 的球心
    {
        const Sphere sa{{5.0f, 0.0f, 0.0f}, 1.0f};
        const Sphere sb{{0.0f, 0.0f, 0.0f}, 10.0f};
        Contact c{};
        check(test_sphere_sphere(0, sa, 1, sb, c), "Contained sphere a should collide with b");
        check(approx(c.normal.x, -1.0f) && approx(c.normal.y, 0.0f) && approx(c.normal.z, 0.0f),
              "Reverse containment normal should point from a to b");
        check(approx(c.penetration, 6.0f), "Reverse containment penetration should be 6.0");
        check(approx(c.point.x, sa.center.x) && approx(c.point.y, sa.center.y) && approx(c.point.z, sa.center.z),
              "Reverse containment contact point should fall inside smaller sphere a");
    }
}

void test_broadphase_to_narrowphase_pipeline() {
    using namespace bvh;
    const std::vector<Sphere> spheres = {
        {{0.0f, 0.0f, 0.0f}, 1.0f},   // 0
        {{1.5f, 1.5f, 0.0f}, 1.0f},   // 1: 和 0 仅 AABB 重叠（假阳性！）
        {{1.2f, 0.0f, 0.0f}, 1.0f},   // 2: 和 0 真撞，和 1 也真撞 (d=sqrt(0.09+2.25)=1.53<2)
        {{10.0f, 0.0f, 0.0f}, 1.0f},  // 3: 孤立球
    };

    std::vector<AABB> aabbs;
    aabbs.reserve(spheres.size());
    for (const auto& s : spheres) aabbs.push_back(s.to_aabb());

    FlatBVH bvh;
    bvh.build(aabbs, SplitStrategy::BinnedSAH, 2);

    std::vector<CollisionPair> pairs;
    bvh.query_all_pairs(pairs);
    check(pairs.size() == 3, "Broadphase should report 3 AABB candidate pairs (0-1, 0-2, 1-2)");

    std::vector<Contact> contacts;
    generate_sphere_contacts(spheres, pairs, contacts);
    check(contacts.size() == 2, "Narrowphase should filter out (0,1) and keep exactly 2 real contacts");
}

} // namespace

int main() {
    test_separated_and_false_positive();
    test_tangent();
    test_overlap_axis_and_diagonal();
    test_concentric_degenerate();
    test_deep_containment();
    test_broadphase_to_narrowphase_pipeline();
    std::cout << "[PASS] All sphere-sphere narrowphase unit tests passed.\n";
    return 0;
}
