#pragma once

#include <stdint.h>

#ifdef _WIN32
  #if defined(BVH_BUILD_DLL)
    #define BVH_API __declspec(dllexport)
  #elif defined(BVH_USE_STATIC)
    #define BVH_API
  #else
    #define BVH_API __declspec(dllimport)
  #endif
#else
  #define BVH_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define BVH_ABI_VERSION 1

typedef struct BvhWorld BvhWorld;

typedef enum BvhAlgorithm {
    BVH_ALGO_BRUTE_FORCE = 0,
    BVH_ALGO_POINTER_BVH = 1,
    BVH_ALGO_FLAT_MEDIAN = 2,
    BVH_ALGO_FLAT_SAH = 3,
    BVH_ALGO_FLAT_BINNED_SAH = 4
} BvhAlgorithm;

typedef struct BvhAabb {
    float min_x;
    float min_y;
    float min_z;
    float max_x;
    float max_y;
    float max_z;
} BvhAabb;

typedef struct BvhPair {
    int32_t a;
    int32_t b;
} BvhPair;

typedef struct BvhNodeInfo {
    BvhAabb bounds;
    int32_t depth;
    int32_t is_leaf;
} BvhNodeInfo;

typedef struct BvhRunStats {
    double build_ms;
    double query_ms;
    int32_t pair_count;      /* Total collision pairs detected (may exceed max_pairs if truncated). */
    int32_t truncated;       /* 1 if output buffer was too small, 0 otherwise. */
    int32_t node_count;
    int32_t leaf_count;
    int32_t max_depth;
    int32_t node_size_bytes;
} BvhRunStats;

/* Returns BVH_ABI_VERSION so hosts (e.g. Unity C#) can verify DLL compatibility. */
BVH_API int32_t bvh_abi_version(void);

/* Lifecycle: create and destroy an opaque engine world instance. */
BVH_API BvhWorld* bvh_world_create(void);
BVH_API void bvh_world_destroy(BvhWorld* world);

/*
 * Builds the selected acceleration structure from caller-owned AABB array.
 * Returns 0 on success, < 0 on error.
 */
BVH_API int32_t bvh_world_build(
    BvhWorld* world,
    const BvhAabb* objects,
    int32_t count,
    int32_t algo,
    int32_t max_leaf_size,
    BvhRunStats* out_stats);

/*
 * Queries all overlapping pairs on the last built world.
 * Writes up to max_pairs entries into out_pairs (may be NULL if max_pairs == 0).
 * Returns the number of pairs written to out_pairs, or < 0 on error.
 * Check out_stats->pair_count for total found and out_stats->truncated for overflow.
 */
BVH_API int32_t bvh_world_query_all_pairs(
    BvhWorld* world,
    BvhPair* out_pairs,
    int32_t max_pairs,
    BvhRunStats* out_stats);

/*
 * Combined per-frame helper: builds and runs all-pairs broadphase in one native call.
 * Returns the number of pairs written to out_pairs, or < 0 on error.
 */
BVH_API int32_t bvh_world_update_and_query(
    BvhWorld* world,
    const BvhAabb* objects,
    int32_t count,
    int32_t algo,
    int32_t max_leaf_size,
    BvhPair* out_pairs,
    int32_t max_pairs,
    BvhRunStats* out_stats);

/*
 * Queries all object indices overlapping query_box.
 * Returns the number of indices written to out_indices, or < 0 on error.
 */
BVH_API int32_t bvh_world_query_aabb(
    BvhWorld* world,
    const BvhAabb* query_box,
    int32_t* out_indices,
    int32_t max_indices);

/*
 * Exports BVH node bounds up to max_depth (inclusive) for debug rendering (e.g. Gizmos).
 * Currently exports nodes for FlatBVH modes; returns 0 for BruteForce / PointerBVH.
 * Returns the number of nodes written to out_nodes, or < 0 on error.
 */
BVH_API int32_t bvh_world_export_nodes(
    const BvhWorld* world,
    int32_t max_depth,
    BvhNodeInfo* out_nodes,
    int32_t max_nodes);

#ifdef __cplusplus
}
#endif
