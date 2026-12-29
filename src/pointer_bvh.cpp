#include "pointer_bvh.hpp"

#include <algorithm>
#include <numeric>

namespace bvh {

PointerBVH::~PointerBVH() {
    clear();
}

bool PointerBVH::is_implemented() const {
    return true;
}

void PointerBVH::clear() {
    destroy_recursive(root_);
    root_ = nullptr;
    objects_.clear();
    prim_indices_.clear();
    stats_ = {};
}

void PointerBVH::destroy_recursive(Node* node) {
    if (node == nullptr){ return; }
    destroy_recursive(node->left);
    destroy_recursive(node->right);
    delete node;
}

void PointerBVH::build(const std::vector<AABB>& objects, int max_leaf_size) {
    clear();
    objects_ = objects;
    if (objects_.empty()) return;

    prim_indices_.resize(objects_.size());
    std::iota(prim_indices_.begin(), prim_indices_.end(), 0);

    stats_.node_size_bytes = sizeof(Node);
    root_ = build_recursive(0, static_cast<int32_t>(prim_indices_.size()),
                            std::max(1, max_leaf_size), 1);
}

PointerBVH::Node* PointerBVH::build_recursive(int32_t start,
                                              int32_t end,
                                              int max_leaf_size,
                                              size_t depth) {
    Node* node = new Node();
    AABB aabb;
    AABB centroid_bounds;
    for (int i=start;i<end;i++){
        aabb.expand(objects_[prim_indices_[i]]);
        centroid_bounds.expand(objects_[prim_indices_[i]].center());
    }
    node->bounds = aabb;
    node->first_prim = start;
    stats_.max_depth = std::max(stats_.max_depth, depth);
    stats_.node_count ++;
    if(end-start<=max_leaf_size){
        node->prim_count=end-start;
        stats_.leaf_count++;
        return node;
    }
    else{
        auto axis = centroid_bounds.longest_axis();
        if (centroid_bounds.max[axis] - centroid_bounds.min[axis] < 1e-6f)
        {
            node->prim_count = end - start;
            stats_.leaf_count++;
            return node;
        }
        std::nth_element(
            prim_indices_.begin() + start,
            prim_indices_.begin() + (start + end) / 2,
            prim_indices_.begin() + end,
            [&](int32_t a, int32_t b)
            {
                return objects_[a].center()[axis] < objects_[b].center()[axis];
            });
        node->left=build_recursive(start,(start+end)/2,max_leaf_size,depth+1);
        node->right = build_recursive((start + end) / 2, end,max_leaf_size,depth+1);
        return node;
    }
}

void PointerBVH::query_aabb(const AABB& query, std::vector<int32_t>& out_indices) const {
    out_indices.clear();
    if (!root_) return;
    query_aabb_recursive(root_, query, out_indices);
}

void PointerBVH::query_aabb_recursive(const Node* node,
                                      const AABB& query,
                                      std::vector<int32_t>& out_indices) const {
    if (node == nullptr || !node->bounds.overlaps(query))
    {
        return;
    }
    if (node->prim_count > 0)
    {
        for (int32_t i = node->first_prim;i<node->first_prim+node->prim_count;i++)
        {
            if (objects_[prim_indices_[i]].overlaps(query))
            {
                out_indices.push_back(prim_indices_[i]);
            }
        }
    }
    else
    {
        query_aabb_recursive(node->left, query, out_indices);
        query_aabb_recursive(node->right, query, out_indices);
    }
    return;
}

void PointerBVH::query_all_pairs(std::vector<CollisionPair>& out_pairs) const {
    out_pairs.clear();
    if (!root_) return;

    std::vector<int32_t> hits;
    const int32_t n = static_cast<int32_t>(objects_.size());
    for (int32_t i = 0; i < n; ++i) {
        query_aabb(objects_[i], hits);
        for (int32_t j : hits) {
            if (j > i) {
                out_pairs.push_back(CollisionPair{i, j});
            }
        }
    }
}

BvhStats PointerBVH::stats() const {
    return stats_;
}

} // namespace bvh
