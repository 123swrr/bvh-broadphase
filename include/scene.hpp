#pragma once

#include "math_types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace bvh {

enum class SceneDistribution {
    Uniform,   // 均匀随机分布
    Clustered  // 聚类分布（模拟真实游戏场景：少数区域物体密集、中间大片空旷）
};

std::string to_string(SceneDistribution dist);

// 确定性场景生成：保证相同 seed 和参数每次生成完全一致的物体包围盒
std::vector<AABB> generate_scene(size_t count,
                                 SceneDistribution dist,
                                 uint32_t seed = 42,
                                 float world_half_extent = 100.0f);

// 生成用于范围查询 Benchmark 的随机查询盒
std::vector<AABB> generate_queries(size_t count,
                                   uint32_t seed = 1337,
                                   float world_half_extent = 100.0f,
                                   float query_half_size = 6.0f);

// 规范化碰撞对列表：排序 + 去重，方便与 BruteForce Oracle 做精确比对
void normalize_pairs(std::vector<CollisionPair>& pairs);

} // namespace bvh
