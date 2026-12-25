#include "flat_bvh.hpp"

#include <algorithm>
#include <array>
#include <fstream>
#include <limits>
#include <numeric>

namespace bvh {

std::string to_string(SplitStrategy strategy) {
    switch (strategy) {
        case SplitStrategy::Median:    return "median";
        case SplitStrategy::SAH:       return "sah";
        case SplitStrategy::BinnedSAH: return "binned_sah";
    }
    return "unknown";
}

bool FlatBVH::is_implemented() const {
    // TODO(Step 3-5): 完成 split_primitives / build_node / query_aabb 后，改为 return true;
    return true;
}

void FlatBVH::clear() {
    objects_.clear();
    prim_indices_.clear();
    nodes_.clear();
    stats_ = {};
}

void FlatBVH::build(const std::vector<AABB>& objects,
                    SplitStrategy strategy,
                    int max_leaf_size) {
    clear();
    objects_ = objects;
    if (objects_.empty()) return;

    prim_indices_.resize(objects_.size());
    std::iota(prim_indices_.begin(), prim_indices_.end(), 0);

    // 预分配容量：二叉树最多 2*N - 1 个节点，避免反复 realloc 导致下标失效或性能抖动
    nodes_.reserve(2 * objects_.size());
    stats_.node_size_bytes = sizeof(LinearNode);

    build_node(0, static_cast<int32_t>(prim_indices_.size()),
               strategy, std::max(1, max_leaf_size), 1);
}

int32_t FlatBVH::split_primitives(int32_t start,
                                  int32_t end,
                                  const AABB& centroid_bounds,
                                  SplitStrategy strategy,
                                  uint8_t& out_axis) {
    // TODO(Step 3): 实现两种切分策略，返回切分下标 mid（满足 start < mid < end），
    //               若所有物体中心点重合无法切分，返回 -1（调用方应退化为叶子节点）
    //
    // --- 策略 A: SplitStrategy::Median ---
    // 1. axis = centroid_bounds.longest_axis(); out_axis = static_cast<uint8_t>(axis);
    // 2. 若 centroid_bounds.max[axis] - centroid_bounds.min[axis] < 1e-6f，返回 -1
    // 3. mid = start + (end - start) / 2;
    // 4. 用 std::nth_element 按物体 center()[axis] 把 [start, end) 划分到 mid 两侧
    // 5. 返回 mid
    //
    // --- 策略 B: SplitStrategy::SAH (分桶 Surface Area Heuristic，推荐 kBuckets = 12) ---
    // 原理：代价 Cost(L, R) = C_trav + (Area(L) / Area(P)) * Count(L) + (Area(R) / Area(P)) * Count(R)
    // 1. 在三个轴中（或先在最长轴上）分别尝试划分到 kBuckets 个桶：
    //      struct Bucket { int count = 0; AABB bounds; };
    // 2. 统计每个物体落入的桶编号 b ∈ [0, kBuckets - 1]，合并包围盒和数量
    // 3. 枚举 kBuckets - 1 个切分面（左桶 0..i，右桶 i+1..kBuckets-1），
    //    计算前缀/后缀包围盒表面积与数量，取 Cost 最小的切分面
    // 4. 别忘了对比“不切分直接当叶子”的代价 (leaf_cost = count)：
    //    若 min_cost >= leaf_cost 且 count 已经不太大，也可以返回 -1
    // 5. 使用 std::partition 按最佳桶索引把 [start, end) 分成两半；
    //    若 partition 结果为 start 或 end（退化），回退到 Median 划分或返回 -1！
    if (strategy == SplitStrategy::Median){
        int32_t axis = centroid_bounds.longest_axis();
        out_axis = static_cast<uint8_t>(axis);
        if (centroid_bounds.max[axis] - centroid_bounds.min[axis] < 1e-6f)
        {
            return -1;
        }
        int32_t mid = (start + end) / 2;
        std::nth_element(
            prim_indices_.begin() + start,
            prim_indices_.begin() + mid,
            prim_indices_.begin() + end,
            [&](int32_t a, int32_t b)
            {
                return objects_[a].center()[axis] < objects_[b].center()[axis];
            });
        return mid;
    }
    else if(strategy == SplitStrategy::SAH){
        float cost = std::numeric_limits<float>::infinity();
        float best_line=0;
        std::array <float, 3> gap= {
            (centroid_bounds.max.x - centroid_bounds.min.x) / 12,
            (centroid_bounds.max.y - centroid_bounds.min.y) / 12,
            (centroid_bounds.max.z - centroid_bounds.min.z) / 12
        };
        std::array<float, 3> begin = {
            centroid_bounds.min.x,
            centroid_bounds.min.y,
            centroid_bounds.min.z,
        };
        for (int32_t axis = 0; axis < 3; axis++)
        {
            if (centroid_bounds.max[axis] - centroid_bounds.min[axis] < 1e-6f) continue;
            for (int32_t gap_scale = 1; gap_scale <= 11; gap_scale++)
            {
                float cur_line = begin[axis] + gap_scale * gap[axis];
                int32_t left_count=0;
                int32_t right_count=0;
                AABB left_bounds;
                AABB right_bounds;
                for(int32_t i=start;i<end;i++){
                    if(objects_[prim_indices_[i]].center()[axis]<cur_line){
                        left_count+=1;
                        left_bounds.expand(objects_[prim_indices_[i]]);
                    }
                    else{
                        right_count+=1;
                        right_bounds.expand(objects_[prim_indices_[i]]);
                    }
                }
                if(left_count==0||right_count==0) continue;
                float cur_cost = left_count * left_bounds.surface_area() + right_count * right_bounds.surface_area();
                if (cur_cost < cost)
                {
                    cost = cur_cost;
                    out_axis = static_cast<uint8_t>(axis);
                    best_line = cur_line;
                }
            }
        }
        auto it = std::partition(
            prim_indices_.begin() + start,
            prim_indices_.begin() + end,
            [&](int32_t id)
            {
                return objects_[id].center()[out_axis] < best_line;
            });
        int32_t mid = static_cast<int32_t>(it - prim_indices_.begin());
        if (mid == start || mid == end)
        {
            mid = start + (end - start) / 2; // 极端退化兜底
        }
        return mid;
    }
    else if (strategy == SplitStrategy::BinnedSAH) {
        // TODO(Step 6): 实现 12 桶直方图 Binned SAH（只扫 1 遍装完 3×12=36 个桶 + 33 次桶合并 + 1 遍 partition）
        // 提示：
        //   1. 定义 constexpr int kBuckets = 12; struct Bucket { int32_t count = 0; AABB bounds; };
        //   2. std::array<std::array<Bucket, kBuckets>, 3> buckets{};
        //   3. 1 遍遍历 [start, end)，把每个物体同时装进 3 个有效轴对应的桶 (count++, bounds.expand(obj))
        //   4. 3 个轴 × 11 条缝，只合并桶计算 cost = left_count * left_area + right_count * right_area
        //   5. 若 best_axis == -1 返回 -1；否则设 out_axis = best_axis，并用 std::partition 按桶号 <= best_bucket 划分
        struct Bucket
        {
            int32_t count = 0;
            AABB bounds;
        };
        float cost = std::numeric_limits<float>::infinity();
        float best_line = 0;
        std::array<float, 3> offset_scale = {
            12/(centroid_bounds.max.x - centroid_bounds.min.x),
            12/(centroid_bounds.max.y - centroid_bounds.min.y),
            12/(centroid_bounds.max.z - centroid_bounds.min.z)};
        std::array<float, 3> gap = {
            (centroid_bounds.max.x - centroid_bounds.min.x) / 12,
            (centroid_bounds.max.y - centroid_bounds.min.y) / 12,
            (centroid_bounds.max.z - centroid_bounds.min.z) / 12};
        std::array<std::array<Bucket, 12>, 3> buckets{};
        for (int32_t idx = start; idx < end; idx++)
        {
            AABB& cur_object = objects_[prim_indices_[idx]];
            const Vec3 c = cur_object.center();
            for (int32_t axis = 0; axis < 3; axis++)
            {
                if (gap[axis] * 12 < 1e-6)
                    continue;
                float offset = (c[axis] - centroid_bounds.min[axis]) * offset_scale[axis];
                int32_t bucket_idx = std::clamp(static_cast<int32_t>(offset), 0, 11);
                buckets[axis][bucket_idx].bounds.expand(cur_object);
                buckets[axis][bucket_idx].count+=1;
            }
        }
        std::array<std::array<Bucket, 12>, 3> left_buckets{};
        std::array<std::array<Bucket, 12>, 3> right_buckets{};
        for (int32_t axis = 0; axis < 3; axis++)
        {
            for (int32_t order_idx = 1; order_idx <= 11; order_idx++)
            {
                left_buckets[axis][order_idx].count = left_buckets[axis][order_idx - 1].count + buckets[axis][order_idx - 1].count;
                left_buckets[axis][order_idx].bounds.expand(left_buckets[axis][order_idx - 1].bounds);
                left_buckets[axis][order_idx].bounds.expand(buckets[axis][order_idx - 1].bounds);
            }
            for(int32_t reorder_idx=10;reorder_idx>=0;reorder_idx--)
            {
                right_buckets[axis][reorder_idx].count = right_buckets[axis][reorder_idx + 1].count + buckets[axis][reorder_idx + 1].count;
                right_buckets[axis][reorder_idx].bounds.expand(right_buckets[axis][reorder_idx+1].bounds);
                right_buckets[axis][reorder_idx].bounds.expand(buckets[axis][reorder_idx+1].bounds);
            }
        }
        for (int32_t axis = 0; axis < 3; axis++)
        {
            if (centroid_bounds.max[axis] - centroid_bounds.min[axis] < 1e-6f)
                continue;
            for (int32_t gap_scale = 1; gap_scale <= 11; gap_scale++)
            {
                float cur_line = centroid_bounds.min[axis] + gap_scale * gap[axis];
                if (left_buckets[axis][gap_scale].count == 0 ||
                    right_buckets[axis][gap_scale - 1].count == 0)
                {
                    continue;
                }
                float cur_cost = (
                    left_buckets[axis][gap_scale].count * left_buckets[axis][gap_scale].bounds.surface_area() +
                    right_buckets[axis][gap_scale-1].count * right_buckets[axis][gap_scale-1].bounds.surface_area()
                );
                if (cur_cost < cost)
                {
                    cost = cur_cost;
                    out_axis = static_cast<uint8_t>(axis);
                    best_line = cur_line;
                }
            }
        }
        if (!std::isfinite(cost))
            return -1; // 3 个轴全退化时，直接做成叶子！
        auto it = std::partition(
            prim_indices_.begin() + start,
            prim_indices_.begin() + end,
            [&](int32_t id)
            {
                return objects_[id].center()[out_axis] < best_line;
            });
        int32_t mid = static_cast<int32_t>(it - prim_indices_.begin());
        if (mid == start || mid == end)
        {
            mid = start + (end - start) / 2; // 极端退化兜底
        }
        return mid;
    }
    else{
        return -1;
    }
}

int32_t FlatBVH::build_node(int32_t start,
                            int32_t end,
                            SplitStrategy strategy,
                            int max_leaf_size,
                            size_t depth) {
    // TODO(Step 4): 前序 DFS 构建扁平数组 LinearNode（无指针！）
    //
    // 关键不变式 (务必想通再敲！):
    //   int32_t my_idx = static_cast<int32_t>(nodes_.size());
    //   nodes_.emplace_back(); // 先占位！注意后续递归可能导致 vector 引用失效，所以一律用下标 nodes_[my_idx] 访问！
    //
    // 实现步骤提示：
    // 1. 更新 stats_.node_count 和 stats_.max_depth
    // 2. 计算 [start, end) 总包围盒 total_bounds 和中心点包围盒 centroid_bounds
    //    写入 nodes_[my_idx].bounds = total_bounds
    // 3. 叶子条件：int32_t count = end - start;
    //    若 count <= max_leaf_size，或者 split_primitives(...) 返回 -1（退化），
    //    或者 count > std::numeric_limits<uint16_t>::max() 时的保护处理：
    //      nodes_[my_idx].first_prim = start;
    //      nodes_[my_idx].prim_count = static_cast<uint16_t>(count);
    //      stats_.leaf_count++;
    //      return my_idx;
    // 4. 内部节点：
    //      uint8_t axis = 0;
    //      int32_t mid = split_primitives(start, end, centroid_bounds, strategy, axis);
    //      nodes_[my_idx].axis = axis;
    //      nodes_[my_idx].prim_count = 0;
    //      // 左孩子紧跟在 my_idx + 1 位置！（前序布局）
    //      build_node(start, mid, strategy, max_leaf_size, depth + 1);
    //      // 右孩子返回的下标存进 second_child_idx
    //      int32_t right_idx = build_node(mid, end, strategy, max_leaf_size, depth + 1);
    //      nodes_[my_idx].second_child_idx = right_idx;
    //      return my_idx;
    AABB total_bounds;
    AABB centroid_bounds;
    int32_t my_idx = static_cast<int32_t>(nodes_.size());
    stats_.node_count+=1;
    stats_.max_depth = std::max(stats_.max_depth,depth);

    nodes_.emplace_back();
    for (int32_t i = start; i < end; i++)
    {
        total_bounds.expand(objects_[prim_indices_[i]]);
        centroid_bounds.expand(objects_[prim_indices_[i]].center());
    }
    if (end-start<=max_leaf_size){
        nodes_[my_idx].first_prim = start;
        nodes_[my_idx].bounds = total_bounds;
        nodes_[my_idx].prim_count = end - start;
        stats_.leaf_count += 1;
        return my_idx;
    }
    uint8_t out_axis=0;
    int32_t mid = split_primitives(start,end,centroid_bounds,strategy, out_axis);
    if (mid==-1){
        nodes_[my_idx].first_prim = start;
        nodes_[my_idx].bounds = total_bounds;
        nodes_[my_idx].prim_count = end - start;
        stats_.leaf_count += 1;
        return my_idx;
    }
    else{
        nodes_[my_idx].bounds = total_bounds;
        nodes_[my_idx].prim_count = 0;
        nodes_[my_idx].axis = out_axis;
        build_node(start, mid, strategy, max_leaf_size, depth + 1);
        nodes_[my_idx].second_child_idx = build_node(mid, end, strategy, max_leaf_size, depth + 1);
        return my_idx;
    }
}

void FlatBVH::query_aabb(const AABB& query, std::vector<int32_t>& out_indices) const {
    out_indices.clear();
    if (nodes_.empty()) return;

    // TODO(Step 5): 使用显式固定大小栈做非递归迭代查询（零堆分配、缓存友好！）
    //
    // 实现步骤提示：
    //   std::array<int32_t, 64> stack{};
    //   int32_t stack_ptr = 0;
    //   int32_t current = 0;
    //
    //   while (true) {
    //       const LinearNode& node = nodes_[current];
    //       if (node.bounds.overlaps(query)) {
    //           if (node.prim_count > 0) {
    //               // 叶子节点：逐个精确测试 AABB
    //               for (int32_t i = 0; i < node.prim_count; ++i) {
    //                   int32_t obj_idx = prim_indices_[node.first_prim + i];
    //                   if (objects_[obj_idx].overlaps(query)) {
    //                       out_indices.push_back(obj_idx);
    //                   }
    //               }
    //               if (stack_ptr == 0) break;
    //               current = stack[--stack_ptr];
    //           } else {
    //               // 内部节点：把右孩子压栈，紧接着访问左孩子 (current + 1)，顺着内存连续方向走！
    //               stack[stack_ptr++] = node.second_child_idx;
    //               current = current + 1;
    //           }
    //       } else {
    //           // 未相交，直接剪枝并弹出下一个待查节点
    //           if (stack_ptr == 0) break;
    //           current = stack[--stack_ptr];
    //       }
    //   }
    //
    // 进阶思考：如果树深度可能超过 64 层（极度退化的输入），该怎么防护？
    std::array<int32_t, 64> stack{};
    int32_t stack_ptr=0;
    int32_t current=0;

    while(true){
        const LinearNode &node = nodes_[current];
        if(query.overlaps(node.bounds)){
            if (node.prim_count > 0)
            {
                for (int32_t i = node.first_prim; i < node.first_prim + node.prim_count; i++)
                {
                    if (query.overlaps(objects_[prim_indices_[i]]))
                    {
                        out_indices.push_back(prim_indices_[i]);
                    }
                }
                if (stack_ptr == 0)
                    break;
                current = stack[--stack_ptr];
            }
            else{
                stack[stack_ptr++] = node.second_child_idx;
                current += 1;
            }
        }
        else{
            if (stack_ptr == 0)
                break;
            current = stack[--stack_ptr];
        }
    }
}

void FlatBVH::query_all_pairs(std::vector<CollisionPair>& out_pairs) const {
    out_pairs.clear();
    if (nodes_.empty()) return;

    std::vector<int32_t> hits;
    hits.reserve(32);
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

BvhStats FlatBVH::stats() const {
    return stats_;
}

bool FlatBVH::export_snapshot_json(const std::string& filepath, int max_depth) const {
    std::ofstream out(filepath);
    if (!out.is_open()) return false;

    auto write_box = [&](const AABB& b) {
        out << "{\"min\":[" << b.min.x << "," << b.min.y << "," << b.min.z << "],"
            << "\"max\":[" << b.max.x << "," << b.max.y << "," << b.max.z << "]}";
    };

    out << "{\n  \"objects\": [\n";
    for (size_t i = 0; i < objects_.size(); ++i) {
        out << "    ";
        write_box(objects_[i]);
        if (i + 1 < objects_.size()) out << ",";
        out << "\n";
    }
    out << "  ],\n  \"nodes\": [\n";

    if (!nodes_.empty()) {
        struct Entry {
            int32_t idx;
            int depth;
        };
        std::vector<Entry> stack;
        stack.push_back({0, 0});
        bool first = true;

        while (!stack.empty()) {
            const Entry e = stack.back();
            stack.pop_back();
            if (e.idx < 0 || static_cast<size_t>(e.idx) >= nodes_.size()) continue;
            const LinearNode& n = nodes_[e.idx];

            if (!first) out << ",\n";
            first = false;
            out << "    {\"depth\":" << e.depth
                << ",\"leaf\":" << (n.prim_count > 0 ? "true" : "false")
                << ",\"axis\":" << static_cast<int>(n.axis)
                << ",\"bounds\":";
            write_box(n.bounds);
            out << "}";

            if (n.prim_count == 0 && e.depth < max_depth) {
                stack.push_back({n.second_child_idx, e.depth + 1});
                stack.push_back({e.idx + 1, e.depth + 1});
            }
        }
    }

    out << "\n  ]\n}\n";
    return true;
}

} // namespace bvh
