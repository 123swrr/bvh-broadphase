#pragma once

#include "math_types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace bvh {

enum class SplitStrategy {
    Median,    // 按物体中心点中位数二分（简单稳定，树高度接近平衡）
    SAH,       // Surface Area Heuristic（33 遍扫描基线版）
    BinnedSAH  // 12 桶直方图近似 SAH（单遍装桶 + 33 次桶合并，建树大幅提速）
};

std::string to_string(SplitStrategy strategy);

// 面向数据设计 (Data-Oriented Design) 的扁平连续数组 BVH
// 借鉴 PBRT 的 LinearBVHNode：
//   - 前序 DFS 布局，内部节点的左孩子永远位于 current_index + 1
//   - 只需存储 right_child_offset，单节点精确压进 32 bytes（一条 64B Cache Line 可放 2 个节点！）
class FlatBVH {
public:
    struct alignas(32) LinearNode {
        AABB bounds;                  // 24 bytes
        union {
            int32_t first_prim;       // 叶子节点：在 prim_indices_ 中的起始下标
            int32_t second_child_idx; // 内部节点：右孩子在 nodes_ 中的绝对下标
        };                            // 4 bytes
        uint16_t prim_count = 0;      // 2 bytes (0 = 内部节点, >0 = 叶子节点)
        uint8_t axis = 0;             // 1 byte (切分轴 0/1/2)
        uint8_t pad = 0;              // 1 byte (对齐填充)
    };

    static_assert(sizeof(LinearNode) == 32, "LinearNode must be exactly 32 bytes (2 nodes per 64B cache line)");

    // 完成 src/flat_bvh.cpp 中的 TODO 后，请将此函数改为返回 true
    bool is_implemented() const;

    void build(const std::vector<AABB>& objects,
               SplitStrategy strategy = SplitStrategy::SAH,
               int max_leaf_size = 4);

    void clear();

    void query_aabb(const AABB& query, std::vector<int32_t>& out_indices) const;
    void query_all_pairs(std::vector<CollisionPair>& out_pairs) const;

    BvhStats stats() const;

    const std::vector<LinearNode>& nodes() const { return nodes_; }

    // 导出前 max_depth 层的包围盒与原始物体到 JSON，供 scripts/visualize.py 可视化
    bool export_snapshot_json(const std::string& filepath, int max_depth = 5) const;

private:
    int32_t build_node(int32_t start,
                       int32_t end,
                       SplitStrategy strategy,
                       int max_leaf_size,
                       size_t depth);

    // 辅助函数：根据策略选择切分轴与切分点，返回 [start, mid) 与 [mid, end)
    int32_t split_primitives(int32_t start,
                             int32_t end,
                             const AABB& centroid_bounds,
                             SplitStrategy strategy,
                             uint8_t& out_axis);

    std::vector<AABB> objects_;
    std::vector<int32_t> prim_indices_;
    std::vector<LinearNode> nodes_;
    BvhStats stats_;
};

} // namespace bvh
