#include "brute_force.hpp"

namespace bvh {

void BruteForceBroadphase::build(const std::vector<AABB>& objects) {
    objects_ = objects;
}

void BruteForceBroadphase::query_aabb(const AABB& query, std::vector<int32_t>& out_indices) const {
    out_indices.clear();
    const size_t n = objects_.size();
    for (size_t i = 0; i < n; ++i) {
        if (objects_[i].overlaps(query)) {
            out_indices.push_back(static_cast<int32_t>(i));
        }
    }
}

void BruteForceBroadphase::query_all_pairs(std::vector<CollisionPair>& out_pairs) const {
    out_pairs.clear();
    const size_t n = objects_.size();
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            if (objects_[i].overlaps(objects_[j])) {
                out_pairs.push_back(CollisionPair::make(static_cast<int32_t>(i),
                                                        static_cast<int32_t>(j)));
            }
        }
    }
}

} // namespace bvh
