#pragma once

#include "brute_force.hpp"
#include "flat_bvh.hpp"
#include "math_types.hpp"
#include "narrowphase.hpp"
#include "pointer_bvh.hpp"

#include <cstdint>
#include <vector>

namespace bvh {

enum class BroadphaseKind {
    BruteForce = 0,
    PointerBVH = 1,
    FlatMedian = 2,
    FlatSAH = 3,
    FlatBinnedSAH = 4
};

struct SphereBody {
    Vec3 position{};
    Vec3 velocity{};
    float radius = 0.5f;
    float inv_mass = 1.0f; // 1 / mass；设为 0 表示无限重静态物体（撞不动）
};

struct PhysicsConfig {
    Vec3 gravity{0.0f, -9.8f, 0.0f};
    float restitution = 0.85f;         // 恢复系数 [0, 1]（1=完全弹性，0=完全非弹性）
    float slop = 0.005f;               // 允许微穿透容差（防静止堆叠微抖）
    float correction_percent = 0.8f;   // 位置修正比例 [0, 1]
    AABB world_bounds{{-15.0f, -15.0f, -15.0f}, {15.0f, 15.0f, 15.0f}};
    BroadphaseKind broadphase = BroadphaseKind::FlatBinnedSAH;
    int max_leaf_size = 4;
};

struct PhysicsStepStats {
    double broadphase_ms = 0.0;
    double narrowphase_ms = 0.0;
    double solver_ms = 0.0;
    size_t candidate_pairs = 0;
    size_t contact_count = 0;
    BvhStats bvh_stats{};
};

// 下面 3 个核心求解函数是待手写模块（见 src/sphere_physics.cpp）：

// 1. 冲量反弹（改速度）：仅在两球相互靠近 (vn < 0) 时施加冲量
void resolve_contact_impulse(SphereBody& a,
                             SphereBody& b,
                             const Contact& contact,
                             float restitution);

// 2. 位置修正（防穿模）：按反质量比例将重叠部分沿法线推开
void correct_contact_position(SphereBody& a,
                              SphereBody& b,
                              const Contact& contact,
                              float slop,
                              float percent);

// 3. 边界墙约束（6 面玻璃箱）：拉回箱内并在朝墙运动时反弹
void resolve_wall_bounds(SphereBody& body,
                         const AABB& bounds,
                         float restitution);

// 完整 3 层物理管线世界：Broadphase → Narrowphase → Solver
class SpherePhysicsWorld {
public:
    void clear();
    void reserve(size_t count);
    int32_t add_body(const SphereBody& body);

    PhysicsConfig& config() { return config_; }
    const PhysicsConfig& config() const { return config_; }

    std::vector<SphereBody>& bodies() { return bodies_; }
    const std::vector<SphereBody>& bodies() const { return bodies_; }

    const std::vector<Contact>& contacts() const { return contacts_; }
    const PhysicsStepStats& last_stats() const { return last_stats_; }
    const FlatBVH& flat_bvh() const { return flat_bvh_; }

    void step(float dt);

private:
    PhysicsConfig config_{};
    std::vector<SphereBody> bodies_;

    // 复用临时缓冲，避免每帧堆分配
    std::vector<Sphere> spheres_;
    std::vector<AABB> aabbs_;
    std::vector<CollisionPair> pairs_;
    std::vector<Contact> contacts_;

    BruteForceBroadphase brute_force_;
    PointerBVH pointer_bvh_;
    FlatBVH flat_bvh_;

    PhysicsStepStats last_stats_{};
};

} // namespace bvh
