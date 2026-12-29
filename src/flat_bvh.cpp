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
        struct Bucket
        {
            int32_t count = 0;
            AABB bounds;
        };
        float cost = std::numeric_limits<float>::infinity();
        float best_gap = 0;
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
        std::array<Bucket, 12> right_buckets{};
        std::array<Bucket, 12> left_buckets{};
        for (int32_t axis = 0; axis < 3; axis++)
        {
            if (centroid_bounds.max[axis] - centroid_bounds.min[axis] < 1e-6f)
                continue;
            left_buckets={};
            right_buckets={};   // 重新初始化
            for (int32_t reorder_idx = 10; reorder_idx >= 0; reorder_idx--)
            {
                right_buckets[reorder_idx].count = right_buckets[reorder_idx + 1].count + buckets[axis][reorder_idx + 1].count;
                right_buckets[reorder_idx].bounds.expand(right_buckets[reorder_idx + 1].bounds);
                right_buckets[reorder_idx].bounds.expand(buckets[axis][reorder_idx + 1].bounds);
            }
            for (int32_t gap_scale = 1; gap_scale <= 11; gap_scale++)
            {
                left_buckets[gap_scale].count = left_buckets[gap_scale - 1].count + buckets[axis][gap_scale - 1].count;
                left_buckets[gap_scale].bounds.expand(left_buckets[gap_scale - 1].bounds);
                left_buckets[gap_scale].bounds.expand(buckets[axis][gap_scale - 1].bounds);
                if (left_buckets[gap_scale].count == 0 ||
                    right_buckets[gap_scale - 1].count == 0)
                {
                    continue;
                }
                float cur_cost = (
                    left_buckets[gap_scale].count * left_buckets[gap_scale].bounds.surface_area() +
                    right_buckets[gap_scale-1].count * right_buckets[gap_scale-1].bounds.surface_area()
                );
                if (cur_cost < cost)
                {
                    cost = cur_cost;
                    out_axis = static_cast<uint8_t>(axis);
                    best_gap = gap_scale;
                }
            }
        }
        if (!std::isfinite(cost))
            return -1; // 3 个轴全退化时，直接做成叶子！
        float best_line = centroid_bounds.min[out_axis] + best_gap*gap[out_axis];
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
