#include "narrowphase.hpp"

#include <cmath>

namespace bvh {

bool test_sphere_sphere(int32_t a,
                        const Sphere& sa,
                        int32_t b,
                        const Sphere& sb,
                        Contact& out_contact) {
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
