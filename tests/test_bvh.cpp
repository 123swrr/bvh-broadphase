#include "brute_force.hpp"
#include "flat_bvh.hpp"
#include "pointer_bvh.hpp"
#include "scene.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void expect(bool cond, const std::string& msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << "\n";
        ++g_failures;
    }
}

void test_aabb_basics() {
    bvh::AABB a{{0, 0, 0}, {2, 2, 2}};
    bvh::AABB b{{1, 1, 1}, {3, 3, 3}};
    bvh::AABB c{{2, 0, 0}, {4, 2, 2}}; // 边界接触
    bvh::AABB d{{3, 3, 3}, {4, 4, 4}};

    expect(a.overlaps(b), "Overlapping AABBs should intersect");
    expect(a.overlaps(c), "Touching AABBs should count as overlapping");
    expect(!a.overlaps(d), "Disjoint AABBs should not overlap");

    const bvh::AABB m = bvh::AABB::merge(a, d);
    expect(m.min.x == 0 && m.max.x == 4 && m.max.y == 4 && m.max.z == 4, "AABB merge bounds mismatch");
    expect(a.surface_area() == 24.0f, "2x2x2 cube surface area should be 24");
    expect(sizeof(bvh::FlatBVH::LinearNode) == 32, "LinearNode must be 32 bytes");

    std::cout << "[PASS] AABB & layout unit tests\n";
}

void test_brute_force_baseline() {
    std::vector<bvh::AABB> objs = {
        {{0, 0, 0}, {2, 2, 2}},
        {{1, 1, 1}, {3, 3, 3}},
        {{10, 10, 10}, {12, 12, 12}},
        {{2, 2, 2}, {2.5f, 2.5f, 2.5f}}
    };
    bvh::BruteForceBroadphase bf;
    bf.build(objs);

    std::vector<bvh::CollisionPair> pairs;
    bf.query_all_pairs(pairs);
    bvh::normalize_pairs(pairs);

    // (0,1), (0,3), (1,3)
    expect(pairs.size() == 3, "BruteForce expected 3 collision pairs");
    std::cout << "[PASS] BruteForce baseline unit tests\n";
}

template <typename BvhType>
void verify_against_oracle(const std::string& name,
                           BvhType& bvh,
                           const std::vector<bvh::AABB>& objects,
                           const std::vector<bvh::AABB>& queries) {
    bvh::BruteForceBroadphase oracle;
    oracle.build(objects);

    std::vector<bvh::CollisionPair> expected_pairs;
    oracle.query_all_pairs(expected_pairs);
    bvh::normalize_pairs(expected_pairs);

    std::vector<bvh::CollisionPair> actual_pairs;
    bvh.query_all_pairs(actual_pairs);
    bvh::normalize_pairs(actual_pairs);

    expect(actual_pairs == expected_pairs,
           name + " all-pairs mismatch (expected " + std::to_string(expected_pairs.size()) +
           ", got " + std::to_string(actual_pairs.size()) + ")");

    for (size_t i = 0; i < queries.size(); ++i) {
        std::vector<int32_t> expected_hits, actual_hits;
        oracle.query_aabb(queries[i], expected_hits);
        bvh.query_aabb(queries[i], actual_hits);
        std::sort(expected_hits.begin(), expected_hits.end());
        std::sort(actual_hits.begin(), actual_hits.end());
        if (actual_hits != expected_hits) {
            expect(false, name + " range query mismatch on query #" + std::to_string(i));
            break;
        }
    }
}

void test_degenerate_cases_for_pointer_bvh() {
    bvh::PointerBVH ptr;
    if (!ptr.is_implemented()) {
        std::cout << "[PENDING] PointerBVH tests skipped (complete TODO Step 1-2 in src/pointer_bvh.cpp)\n";
        return;
    }

    const auto queries = bvh::generate_queries(50, 99, 100.0f, 8.0f);

    // 1. 空场景
    ptr.build({});
    std::vector<bvh::CollisionPair> empty_pairs;
    ptr.query_all_pairs(empty_pairs);
    expect(empty_pairs.empty(), "PointerBVH empty scene should have 0 pairs");

    // 2. 单物体
    ptr.build({{{0, 0, 0}, {1, 1, 1}}});
    ptr.query_all_pairs(empty_pairs);
    expect(empty_pairs.empty(), "PointerBVH single object should have 0 pairs");

    // 3. 完全重合退化场景（测试防无限递归！）
    std::vector<bvh::AABB> identical(20, {{0, 0, 0}, {2, 2, 2}});
    ptr.build(identical, 4);
    verify_against_oracle("PointerBVH(identical)", ptr, identical, queries);

    // 4. 均匀与聚类随机场景
    for (auto dist : {bvh::SceneDistribution::Uniform, bvh::SceneDistribution::Clustered}) {
        const auto objs = bvh::generate_scene(600, dist, 7, 100.0f);
        ptr.build(objs, 4);
        verify_against_oracle("PointerBVH(" + bvh::to_string(dist) + ")", ptr, objs, queries);
    }

    std::cout << "[PASS] PointerBVH oracle & edge-case tests\n";
}

void test_degenerate_cases_for_flat_bvh() {
    bvh::FlatBVH flat;
    if (!flat.is_implemented()) {
        std::cout << "[PENDING] FlatBVH tests skipped (complete TODO Step 3-5 in src/flat_bvh.cpp)\n";
        return;
    }

    const auto queries = bvh::generate_queries(50, 99, 100.0f, 8.0f);

    for (auto strat : {bvh::SplitStrategy::Median,
                       bvh::SplitStrategy::SAH,
                       bvh::SplitStrategy::BinnedSAH}) {
        const std::string tag = "FlatBVH_" + bvh::to_string(strat);

        flat.build({}, strat, 4);
        std::vector<bvh::CollisionPair> empty_pairs;
        flat.query_all_pairs(empty_pairs);
        expect(empty_pairs.empty(), tag + " empty scene should have 0 pairs");

        flat.build({{{0, 0, 0}, {1, 1, 1}}}, strat, 4);
        flat.query_all_pairs(empty_pairs);
        expect(empty_pairs.empty(), tag + " single object should have 0 pairs");

        std::vector<bvh::AABB> identical(20, {{0, 0, 0}, {2, 2, 2}});
        flat.build(identical, strat, 4);
        verify_against_oracle(tag + "(identical)", flat, identical, queries);

        for (auto dist : {bvh::SceneDistribution::Uniform, bvh::SceneDistribution::Clustered}) {
            const auto objs = bvh::generate_scene(600, dist, 7, 100.0f);
            flat.build(objs, strat, 4);
            verify_against_oracle(tag + "(" + bvh::to_string(dist) + ")", flat, objs, queries);
        }
    }

    std::cout << "[PASS] FlatBVH (Median, SAH & BinnedSAH) oracle & edge-case tests\n";
}

} // namespace

int main() {
    test_aabb_basics();
    test_brute_force_baseline();
    test_degenerate_cases_for_pointer_bvh();
    test_degenerate_cases_for_flat_bvh();

    if (g_failures > 0) {
        std::cerr << "\nTotal failures: " << g_failures << "\n";
        return EXIT_FAILURE;
    }
    std::cout << "\nAll active checks passed.\n";
    return EXIT_SUCCESS;
}
