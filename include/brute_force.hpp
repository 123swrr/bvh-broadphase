#pragma once

#include "math_types.hpp"

#include <vector>

namespace bvh {

// O(N^2) 暴力宽相检测：既是性能对比基准 (Baseline)，也是正确性校验标尺 (Oracle)
class BruteForceBroadphase {
public:
    void build(const std::vector<AABB>& objects);
    void query_aabb(const AABB& query, std::vector<int32_t>& out_indices) const;
    void query_all_pairs(std::vector<CollisionPair>& out_pairs) const;

private:
    std::vector<AABB> objects_;
};

} // namespace bvh
