#include "sphere_physics.hpp"

#include <algorithm>
#include <chrono>

namespace bvh {

namespace {

using Clock = std::chrono::steady_clock;

inline double elapsed_ms(Clock::time_point t0, Clock::time_point t1) {
    return std::chrono::duration<double, std::milli>(t1 - t0).count();
}

} // namespace

void resolve_contact_impulse(SphereBody& a,
                             SphereBody& b,
                             const Contact& contact,
                             float restitution) {
    // 1、计算冲量,记法线方向为 n，冲量大小为I，碰撞法线方向的速度大小为v，
    // Ia*n=ma(va'-va)*n=>va'=va+inv_ma*Ia, Ib*n=mb(vb'-vb)*n=>vb'=vb+inv_mb*Ib,Ia*n=-Ib*n
    // va'=va+inv_ma*I, vb'=vb-inv_mb*I
    // (vb'-va')=-e(vb-va)
    // I=(1+e)(vb-va)/(inv_ma+inv_mb)
    if(a.inv_mass+b.inv_mass<=0.0f)
    {
        return;
    }
    Vec3 v_rel=b.velocity - a.velocity;
    float vn=dot(v_rel , contact.normal);
    if (vn >= 0)
    {
        return;
    }
    Vec3 I = contact.normal*(vn * (1.0f + restitution)/(a.inv_mass+b.inv_mass));
    a.velocity = a.velocity + I * a.inv_mass;
    b.velocity = b.velocity - I * b.inv_mass;
}

void correct_contact_position(SphereBody& a,
                              SphereBody& b,
                              const Contact& contact,
                              float slop,
                              float percent) {
    // 记重叠部分的长度为 delta, 方向为n, 并规定质量越大的物体位移修正越小，即位移正比于质量的的倒数；
    // delta_a + delta_b = delta;
    // delta_a = k*inv_ma; delta_b = k*inv_mb;
    // k = delta/(inv_ma + inv_mb)
    // delta_a = delta/(inv_ma+inv_mb)*inv_ma;
    // delta_b = delta(inv_ma+inv_mb)*inv_mb;
    if(a.inv_mass + b.inv_mass<=0.0f) return;
    float depth = std::max(contact.penetration - slop,0.0f);
    if (depth<=0.0f) return;
    float correction = depth/(a.inv_mass + b.inv_mass)*percent;
    a.position -= contact.normal * correction*a.inv_mass;       // 法线方向从a指向b，a朝反方向推出；
    b.position += contact.normal * correction * b.inv_mass;     // 法线方向从a指向b，b朝正方向推出；
}

void resolve_wall_bounds(SphereBody& body,
                         const AABB& bounds,
                         float restitution) {
    if(body.inv_mass<=0.0f) return;
    for(int32_t axis=0;axis<3;axis++)
    {
        float lo = bounds.min[axis] + body.radius;
        float hi = bounds.max[axis] - body.radius;
        if(body.position[axis]>hi)
        {
            body.position[axis]=hi;
            if (body.velocity[axis]>0.0f)
                body.velocity[axis]=-restitution*body.velocity[axis];
        }
        if(body.position[axis]<lo)
        {
            body.position[axis]=lo;
            if(body.velocity[axis]<0.0f)
                body.velocity[axis]=-restitution*body.velocity[axis];
        }
    }
}

void SpherePhysicsWorld::clear() {
    bodies_.clear();
    spheres_.clear();
    aabbs_.clear();
    pairs_.clear();
    contacts_.clear();
    last_stats_ = PhysicsStepStats{};
}

void SpherePhysicsWorld::reserve(size_t count) {
    bodies_.reserve(count);
    spheres_.reserve(count);
    aabbs_.reserve(count);
}

int32_t SpherePhysicsWorld::add_body(const SphereBody& body) {
    const int32_t idx = static_cast<int32_t>(bodies_.size());
    bodies_.push_back(body);
    return idx;
}

void SpherePhysicsWorld::step(float dt) {
    last_stats_ = PhysicsStepStats{};
    const size_t n = bodies_.size();
    if (n == 0 || dt <= 0.0f) return;

    // 1 & 2. 外力积分（重力）+ 半隐式欧拉位置积分 + 准备宽相/窄相输入
    spheres_.resize(n);
    aabbs_.resize(n);
    for (size_t i = 0; i < n; ++i) {
        SphereBody& b = bodies_[i];
        if (b.inv_mass > 0.0f) {
            b.velocity += config_.gravity * dt;
            b.position += b.velocity * dt;
        }
        spheres_[i] = Sphere{b.position, b.radius};
        aabbs_[i] = spheres_[i].to_aabb();
    }

    // 3. 宽相（Broadphase）
    const auto t_bp0 = Clock::now();
    switch (config_.broadphase) {
        case BroadphaseKind::BruteForce:
            brute_force_.build(aabbs_);
            brute_force_.query_all_pairs(pairs_);
            break;
        case BroadphaseKind::PointerBVH:
            pointer_bvh_.build(aabbs_, config_.max_leaf_size);
            pointer_bvh_.query_all_pairs(pairs_);
            last_stats_.bvh_stats = pointer_bvh_.stats();
            break;
        case BroadphaseKind::FlatMedian:
            flat_bvh_.build(aabbs_, SplitStrategy::Median, config_.max_leaf_size);
            flat_bvh_.query_all_pairs(pairs_);
            last_stats_.bvh_stats = flat_bvh_.stats();
            break;
        case BroadphaseKind::FlatSAH:
            flat_bvh_.build(aabbs_, SplitStrategy::SAH, config_.max_leaf_size);
            flat_bvh_.query_all_pairs(pairs_);
            last_stats_.bvh_stats = flat_bvh_.stats();
            break;
        case BroadphaseKind::FlatBinnedSAH:
        default:
            flat_bvh_.build(aabbs_, SplitStrategy::BinnedSAH, config_.max_leaf_size);
            flat_bvh_.query_all_pairs(pairs_);
            last_stats_.bvh_stats = flat_bvh_.stats();
            break;
    }
    const auto t_bp1 = Clock::now();

    // 4. 窄相（Narrowphase）
    generate_sphere_contacts(spheres_, pairs_, contacts_);
    const auto t_np1 = Clock::now();

    // 5. 碰撞响应（Solver）：冲量反弹 + 位置修正 + 边界墙
    for (const Contact& c : contacts_) {
        SphereBody& ba = bodies_[static_cast<size_t>(c.a)];
        SphereBody& bb = bodies_[static_cast<size_t>(c.b)];
        resolve_contact_impulse(ba, bb, c, config_.restitution);
        correct_contact_position(ba, bb, c, config_.slop, config_.correction_percent);
    }
    for (SphereBody& b : bodies_) {
        resolve_wall_bounds(b, config_.world_bounds, config_.restitution);
    }
    const auto t_sv1 = Clock::now();

    last_stats_.broadphase_ms = elapsed_ms(t_bp0, t_bp1);
    last_stats_.narrowphase_ms = elapsed_ms(t_bp1, t_np1);
    last_stats_.solver_ms = elapsed_ms(t_np1, t_sv1);
    last_stats_.candidate_pairs = pairs_.size();
    last_stats_.contact_count = contacts_.size();
}

} // namespace bvh
