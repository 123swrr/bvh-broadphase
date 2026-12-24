#include "scene.hpp"

#include <algorithm>
#include <random>

namespace bvh {

std::string to_string(SceneDistribution dist) {
    return dist == SceneDistribution::Uniform ? "uniform" : "clustered";
}

std::vector<AABB> generate_scene(size_t count,
                                 SceneDistribution dist,
                                 uint32_t seed,
                                 float world_half_extent) {
    std::vector<AABB> boxes;
    boxes.reserve(count);

    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> pos_dist(-world_half_extent, world_half_extent);
    std::uniform_real_distribution<float> size_dist(0.4f, 1.8f);

    if (dist == SceneDistribution::Uniform) {
        for (size_t i = 0; i < count; ++i) {
            const Vec3 c{pos_dist(rng), pos_dist(rng), pos_dist(rng)};
            const Vec3 h{size_dist(rng), size_dist(rng), size_dist(rng)};
            boxes.push_back(AABB{c - h, c + h});
        }
        return boxes;
    }

    // Clustered：模拟真实开放世界（少数小镇/营地物体密集，其余大片空地）
    constexpr size_t kClusterCount = 6;
    std::vector<Vec3> centers;
    centers.reserve(kClusterCount);
    std::uniform_real_distribution<float> cluster_pos(-world_half_extent * 0.85f,
                                                      world_half_extent * 0.85f);
    for (size_t c = 0; c < kClusterCount; ++c) {
        centers.push_back(Vec3{cluster_pos(rng), cluster_pos(rng), cluster_pos(rng)});
    }

    std::uniform_real_distribution<float> prob(0.0f, 1.0f);
    std::uniform_int_distribution<size_t> cluster_pick(0, kClusterCount - 1);
    std::normal_distribution<float> local_offset(0.0f, world_half_extent * 0.08f);
    std::uniform_real_distribution<float> small_size(0.35f, 1.2f);
    std::uniform_real_distribution<float> large_size(1.5f, 4.5f);

    for (size_t i = 0; i < count; ++i) {
        const float p = prob(rng);
        if (p < 0.88f) {
            const Vec3& anchor = centers[cluster_pick(rng)];
            const Vec3 c{
                std::clamp(anchor.x + local_offset(rng), -world_half_extent, world_half_extent),
                std::clamp(anchor.y + local_offset(rng), -world_half_extent, world_half_extent),
                std::clamp(anchor.z + local_offset(rng), -world_half_extent, world_half_extent)
            };
            const Vec3 h{small_size(rng), small_size(rng), small_size(rng)};
            boxes.push_back(AABB{c - h, c + h});
        } else {
            // 少量散落大物体，拉大全局包围盒，放大 Median 与 SAH 的差异
            const Vec3 c{pos_dist(rng), pos_dist(rng), pos_dist(rng)};
            const Vec3 h{large_size(rng), large_size(rng), large_size(rng)};
            boxes.push_back(AABB{c - h, c + h});
        }
    }

    return boxes;
}

std::vector<AABB> generate_queries(size_t count,
                                   uint32_t seed,
                                   float world_half_extent,
                                   float query_half_size) {
    std::vector<AABB> queries;
    queries.reserve(count);

    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> pos_dist(-world_half_extent, world_half_extent);
    const Vec3 h{query_half_size, query_half_size, query_half_size};

    for (size_t i = 0; i < count; ++i) {
        const Vec3 c{pos_dist(rng), pos_dist(rng), pos_dist(rng)};
        queries.push_back(AABB{c - h, c + h});
    }
    return queries;
}

void normalize_pairs(std::vector<CollisionPair>& pairs) {
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
}

} // namespace bvh
