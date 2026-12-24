#pragma once

#include "math_types.hpp"

#include <cstdint>
#include <vector>

namespace bvh {

// 指针式 BVH：经典的二叉树堆分配实现
// 目的：作为 FlatBVH 的对照实验，量化“指针跳转 (Pointer Chasing)”与“递归开销”对缓存的影响
class PointerBVH {
public:
    PointerBVH() = default;
    ~PointerBVH();

    PointerBVH(const PointerBVH&) = delete;
    PointerBVH& operator=(const PointerBVH&) = delete;

    // 完成 src/pointer_bvh.cpp 中的 TODO 后，请将此函数改为返回 true
    bool is_implemented() const;

    void build(const std::vector<AABB>& objects, int max_leaf_size = 4);
    void clear();

    void query_aabb(const AABB& query, std::vector<int32_t>& out_indices) const;
    void query_all_pairs(std::vector<CollisionPair>& out_pairs) const;

    BvhStats stats() const;

private:
    struct Node {
        AABB bounds;
        Node* left = nullptr;
        Node* right = nullptr;
        int32_t first_prim = 0;   // 在 prim_indices_ 中的起始位置
        int32_t prim_count = 0;   // > 0 表示叶子节点，== 0 表示内部节点
    };

    Node* build_recursive(int32_t start, int32_t end, int max_leaf_size, size_t depth);
    void destroy_recursive(Node* node);
    void query_aabb_recursive(const Node* node, const AABB& query, std::vector<int32_t>& out_indices) const;

    std::vector<AABB> objects_;
    std::vector<int32_t> prim_indices_;
    Node* root_ = nullptr;
    BvhStats stats_;
};

} // namespace bvh
