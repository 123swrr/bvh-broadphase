#include "brute_force.hpp"
#include "flat_bvh.hpp"
#include "pointer_bvh.hpp"
#include "scene.hpp"

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

template <typename T>
void do_not_optimize(const T& value) {
    volatile const T* sink = &value;
    (void)sink;
}

double ms_since(Clock::time_point start, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

struct BenchRow {
    std::string dist;
    size_t n = 0;
    std::string impl;
    double build_ms = 0.0;
    double all_pairs_ms = 0.0;
    double range_query_ms = 0.0;
    size_t pair_count = 0;
    size_t node_count = 0;
    size_t max_depth = 0;
    size_t node_bytes = 0;
    bool ok = true;
};

void print_header() {
    std::cout << std::left
              << std::setw(11) << "Dist"
              << std::setw(8) << "N"
              << std::setw(18) << "Impl"
              << std::setw(11) << "Build(ms)"
              << std::setw(13) << "AllPair(ms)"
              << std::setw(13) << "RangeQ(ms)"
              << std::setw(10) << "Pairs"
              << std::setw(8) << "Nodes"
              << std::setw(7) << "Depth"
              << std::setw(7) << "NodeB"
              << "Check\n";
    std::cout << std::string(110, '-') << "\n";
}

void print_row(const BenchRow& r) {
    std::cout << std::left
              << std::setw(11) << r.dist
              << std::setw(8) << r.n
              << std::setw(18) << r.impl
              << std::setw(11) << std::fixed << std::setprecision(3) << r.build_ms
              << std::setw(13) << std::fixed << std::setprecision(3) << r.all_pairs_ms
              << std::setw(13) << std::fixed << std::setprecision(3) << r.range_query_ms
              << std::setw(10) << r.pair_count
              << std::setw(8) << r.node_count
              << std::setw(7) << r.max_depth
              << std::setw(7) << r.node_bytes
              << (r.ok ? "OK" : "MISMATCH") << "\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string out_dir = "results";
    if (argc > 1) {
        out_dir = argv[1];
    }

    std::filesystem::create_directories(out_dir);

    std::cout << "=== BVH Broadphase Benchmark (C++17) ===\n";
    std::cout << "sizeof(AABB) = " << sizeof(bvh::AABB)
              << " B, sizeof(FlatBVH::LinearNode) = " << sizeof(bvh::FlatBVH::LinearNode) << " B\n\n";

    bvh::PointerBVH ptr_probe;
    bvh::FlatBVH flat_probe;
    const bool has_ptr = ptr_probe.is_implemented();
    const bool has_flat = flat_probe.is_implemented();

    if (!has_ptr) {
        std::cout << "[INFO] PointerBVH is pending TODO Step 1-2 (src/pointer_bvh.cpp)\n";
    }
    if (!has_flat) {
        std::cout << "[INFO] FlatBVH is pending TODO Step 3-5 (src/flat_bvh.cpp)\n";
    }
    std::cout << "\n";

    const std::vector<size_t> sizes = {500, 1000, 2000, 5000, 10000};
    const std::vector<bvh::SceneDistribution> dists = {
        bvh::SceneDistribution::Uniform,
        bvh::SceneDistribution::Clustered
    };
    const auto queries = bvh::generate_queries(2000, 1337, 100.0f, 6.0f);

    std::vector<BenchRow> rows;
    print_header();

    for (auto dist : dists) {
        for (size_t n : sizes) {
            const auto objects = bvh::generate_scene(n, dist, 42, 100.0f);
            std::vector<bvh::CollisionPair> oracle_pairs;
            std::vector<int32_t> hits;

            // 1. BruteForce baseline
            {
                bvh::BruteForceBroadphase bf;
                auto t0 = Clock::now();
                bf.build(objects);
                auto t1 = Clock::now();
                bf.query_all_pairs(oracle_pairs);
                auto t2 = Clock::now();
                bvh::normalize_pairs(oracle_pairs);

                size_t total_hits = 0;
                auto t3 = Clock::now();
                for (const auto& q : queries) {
                    bf.query_aabb(q, hits);
                    total_hits += hits.size();
                }
                auto t4 = Clock::now();
                do_not_optimize(total_hits);

                BenchRow r{bvh::to_string(dist), n, "BruteForce",
                           ms_since(t0, t1), ms_since(t1, t2), ms_since(t3, t4),
                           oracle_pairs.size(), 0, 0, sizeof(bvh::AABB), true};
                rows.push_back(r);
                print_row(r);
            }

            // 2. PointerBVH
            if (has_ptr) {
                bvh::PointerBVH ptr_bvh;
                std::vector<bvh::CollisionPair> pairs;
                auto t0 = Clock::now();
                ptr_bvh.build(objects, 4);
                auto t1 = Clock::now();
                ptr_bvh.query_all_pairs(pairs);
                auto t2 = Clock::now();
                bvh::normalize_pairs(pairs);

                size_t total_hits = 0;
                auto t3 = Clock::now();
                for (const auto& q : queries) {
                    ptr_bvh.query_aabb(q, hits);
                    total_hits += hits.size();
                }
                auto t4 = Clock::now();
                do_not_optimize(total_hits);

                const auto st = ptr_bvh.stats();
                BenchRow r{bvh::to_string(dist), n, "PointerBVH",
                           ms_since(t0, t1), ms_since(t1, t2), ms_since(t3, t4),
                           pairs.size(), st.node_count, st.max_depth, st.node_size_bytes,
                           pairs == oracle_pairs};
                rows.push_back(r);
                print_row(r);
            }

            // 3. FlatBVH (Median, SAH, BinnedSAH)
            if (has_flat) {
                for (auto strat : {bvh::SplitStrategy::Median,
                                   bvh::SplitStrategy::SAH,
                                   bvh::SplitStrategy::BinnedSAH}) {
                    bvh::FlatBVH flat_bvh;
                    std::vector<bvh::CollisionPair> pairs;
                    auto t0 = Clock::now();
                    flat_bvh.build(objects, strat, 4);
                    auto t1 = Clock::now();
                    flat_bvh.query_all_pairs(pairs);
                    auto t2 = Clock::now();
                    bvh::normalize_pairs(pairs);

                    size_t total_hits = 0;
                    auto t3 = Clock::now();
                    for (const auto& q : queries) {
                        flat_bvh.query_aabb(q, hits);
                        total_hits += hits.size();
                    }
                    auto t4 = Clock::now();
                    do_not_optimize(total_hits);

                    const auto st = flat_bvh.stats();
                    std::string label = "FlatBVH_Median";
                    if (strat == bvh::SplitStrategy::SAH) label = "FlatBVH_SAH";
                    else if (strat == bvh::SplitStrategy::BinnedSAH) label = "FlatBVH_BinnedSAH";
                    BenchRow r{bvh::to_string(dist), n, label,
                               ms_since(t0, t1), ms_since(t1, t2), ms_since(t3, t4),
                               pairs.size(), st.node_count, st.max_depth, st.node_size_bytes,
                               pairs == oracle_pairs};
                    rows.push_back(r);
                    print_row(r);
                }
            }
        }
    }

    // Export CSV
    const std::string csv_path = out_dir + "/bench_results.csv";
    std::ofstream csv(csv_path);
    csv << "dist,n,impl,build_ms,all_pairs_ms,range_query_ms,pair_count,node_count,max_depth,node_bytes,ok\n";
    for (const auto& r : rows) {
        csv << r.dist << "," << r.n << "," << r.impl << ","
            << r.build_ms << "," << r.all_pairs_ms << "," << r.range_query_ms << ","
            << r.pair_count << "," << r.node_count << "," << r.max_depth << ","
            << r.node_bytes << "," << (r.ok ? 1 : 0) << "\n";
    }
    csv.close();

    // Export snapshot for Python visualization (Clustered scene, N=300 for clean visuals)
    const auto viz_scene = bvh::generate_scene(300, bvh::SceneDistribution::Clustered, 42, 100.0f);
    bvh::FlatBVH viz_bvh;
    if (has_flat) {
        viz_bvh.build(viz_scene, bvh::SplitStrategy::BinnedSAH, 4);
    } else {
        // 即使 TODO 尚未完成，也导出物体列表方便脚本先画出场景分布
        viz_bvh.build(viz_scene, bvh::SplitStrategy::BinnedSAH, 4);
    }
    const std::string json_path = out_dir + "/bvh_snapshot.json";
    viz_bvh.export_snapshot_json(json_path, 5);

    std::cout << "\nSaved CSV to: " << csv_path << "\n";
    std::cout << "Saved snapshot JSON to: " << json_path << "\n";
    return 0;
}
