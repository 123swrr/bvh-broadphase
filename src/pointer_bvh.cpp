#include "pointer_bvh.hpp"

#include <algorithm>
#include <numeric>

namespace bvh {

PointerBVH::~PointerBVH() {
    clear();
}

bool PointerBVH::is_implemented() const {
    // TODO(Step 1-2): 完成 build_recursive / destroy_recursive / query_aabb_recursive 后，改为 return true;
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
    // TODO(Step 1): 后序遍历释放堆上分配的节点内存
    // 提示：
    //   if (!node) return;
    //   destroy_recursive(node->left);
    //   destroy_recursive(node->right);
    //   delete node;
    // 面试追问：为什么析构函数要禁用拷贝构造/赋值 (Rule of Three/Five)？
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
    // TODO(Step 1): 递归构建指针式 BVH（切分策略使用简单的中位数二分即可）
    //
    // 实现步骤提示：
    // 1. 创建一个新节点 Node* node = new Node(); 并更新 stats_.node_count 和 stats_.max_depth
    // 2. 计算 [start, end) 内所有物体的总包围盒 node->bounds，以及所有物体中心点的包围盒 centroid_bounds
    // 3. 递归终止条件：如果 count = (end - start) <= max_leaf_size：
    //      node->first_prim = start;
    //      node->prim_count = count;
    //      stats_.leaf_count++;
    //      return node;
    // 4. 选择切分轴：axis = centroid_bounds.longest_axis()
    // 5. 如果该轴跨度几乎为 0（所有中心点重合的退化情况），直接做成叶子节点返回，防止无限递归！
    // 6. 使用 std::nth_element 按物体 center()[axis] 把 [start, end) 分成两半：mid = start + count / 2
    //      思考：为什么这里用 std::nth_element (平均 O(N)) 而不是 std::sort (O(N log N))？
    // 7. 递归构建左子树 [start, mid) 和右子树 [mid, end)，返回 node。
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
    // TODO(Step 2): 递归查询与 query 相交的所有物体下标
    //
    // 实现步骤提示：
    // 1. 如果 !node 或 !node->bounds.overlaps(query)，直接剪枝返回
    // 2. 如果是叶子节点 (node->prim_count > 0)：
    //      遍历 [first_prim, first_prim + prim_count)，检查 objects_[idx].overlaps(query)
    //      若相交则 out_indices.push_back(idx)
    // 3. 否则分别递归查询 node->left 和 node->right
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
