#include "narrowphase.hpp"

#include <cmath>

namespace bvh {

bool test_sphere_sphere(int32_t a,
                        const Sphere& sa,
                        int32_t b,
                        const Sphere& sb,
                        Contact& out_contact) {
    // TODO(Step 1): 实现球-球窄相检测
    //
    // 实现提示：
    // 1. 计算从 a 指向 b 的向量 d = sb.center - sa.center，以及半径和 r_sum = sa.radius + sb.radius
    // 2. 先比较平方距离 dist_sq = length_sq(d) 与 r_sum * r_sum：
    //    如果 dist_sq >= r_sum * r_sum，直接 return false（省掉开方！）
    // 3. 确定碰撞后，填上 out_contact.a = a 和 out_contact.b = b，再算 dist = std::sqrt(dist_sq)
    // 4. 处理完全重合的退化情况：如果 dist < 1e-6f（防止除以 0 产生 NaN！）
    //    - out_contact.normal = Vec3{0.0f, 1.0f, 0.0f};
    //    - out_contact.penetration = r_sum;
    //    - out_contact.point = sa.center;
    // 5. 常规情况：
    //    - out_contact.normal = d / dist;
    //    - out_contact.penetration = r_sum - dist;
    //    - out_contact.point = sa.center + out_contact.normal * (sa.radius - 0.5f * out_contact.penetration);
    // 6. return true;

    Vec3 d = sb.center-sa.center;        //从球体a指向球体b的向量；
    float radius_sum = sa.radius + sb.radius;
    float disp_sq = length_sq(d);
    if (disp_sq >= (radius_sum) * (radius_sum))
        return false;
    out_contact.a = a;
    out_contact.b = b;
    float dist = std::sqrt(disp_sq);
    if (dist<1e-6f)
    {
        out_contact.normal = Vec3{0.0f,1.0f,0.0f};
    }
    else{
        out_contact.normal = d / dist;
    }
    out_contact.penetration = radius_sum - dist;
    if(dist+sa.radius<sb.radius){
        out_contact.point = sa.center;
    }
    else if (dist + sb.radius < sa.radius)
    {
        out_contact.point = sb.center;
    }
    else{
        out_contact.point = sa.center + out_contact.normal * (sa.radius - 0.5f * out_contact.penetration);
    }
    return true;
}

void generate_sphere_contacts(const std::vector<Sphere>& spheres,
                              const std::vector<CollisionPair>& pairs,
                              std::vector<Contact>& out_contacts) {
    // TODO(Step 2): 批量生成接触信息
    //
    // 实现提示：
    // 1. 先 out_contacts.clear()；可以顺手 out_contacts.reserve(pairs.size()) 减少扩容
    // 2. 遍历 pairs 中的每个 CollisionPair p
    // 3. 调用 test_sphere_sphere(p.a, spheres[p.a], p.b, spheres[p.b], contact)
    // 4. 如果返回 true，就 out_contacts.push_back(contact)

    out_contacts.clear();
    out_contacts.reserve(pairs.size());
    for(const auto& pair: pairs)
    {
        Contact out_contact;
        if(test_sphere_sphere(pair.a,spheres[pair.a],pair.b,spheres[pair.b],out_contact)){
            out_contacts.push_back(out_contact);
        }
    }
}
} // namespace bvh
