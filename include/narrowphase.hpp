#pragma once

#include "math_types.hpp"

#include <cstdint>
#include <vector>

namespace bvh {

struct Sphere {
    Vec3 center{};
    float radius = 0.5f;

    AABB to_aabb() const {
        const Vec3 r{radius, radius, radius};
        return AABB{center - r, center + r};
    }
};

// 窄相检测输出的接触信息 (Contact)
// 约定：normal 必须为单位向量，且方向始终从物体 a 指向物体 b
struct Contact {
    int32_t a = 0;
    int32_t b = 0;
    Vec3 normal{0.0f, 1.0f, 0.0f};
    float penetration = 0.0f;           //穿透深度
    Vec3 point{};                       //接触点
};

// 球-球窄相检测：
//   - 返回 true 表示真碰撞，并填满 out_contact
//   - 返回 false 表示未碰撞（包括仅相切 dist == r_a + r_b 的情况）
bool test_sphere_sphere(int32_t a,
                        const Sphere& sa,
                        int32_t b,
                        const Sphere& sb,
                        Contact& out_contact);

// 批量窄相检测：对宽相给出的候选碰撞对 pairs 逐一做球-球精确判定，写入 out_contacts
void generate_sphere_contacts(const std::vector<Sphere>& spheres,
                              const std::vector<CollisionPair>& pairs,
                              std::vector<Contact>& out_contacts);

} // namespace bvh
