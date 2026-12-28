#include "c_api.h"

#include "brute_force.hpp"
#include "flat_bvh.hpp"
#include "math_types.hpp"
#include "pointer_bvh.hpp"
#include "sphere_physics.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <new>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

static_assert(sizeof(BvhAabb) == sizeof(bvh::AABB), "BvhAabb must match bvh::AABB size (24 bytes)");
static_assert(sizeof(BvhPair) == sizeof(bvh::CollisionPair), "BvhPair must match bvh::CollisionPair size (8 bytes)");
static_assert(sizeof(BvhNodeInfo) == 32, "BvhNodeInfo should be tightly packed (32 bytes)");
static_assert(sizeof(BvhVec3) == sizeof(bvh::Vec3), "BvhVec3 must match bvh::Vec3 size (12 bytes)");
static_assert(sizeof(BvhSphereBody) == 32, "BvhSphereBody must be tightly packed (32 bytes)");
static_assert(sizeof(BvhContact) == 36, "BvhContact must be tightly packed (36 bytes)");
static_assert(sizeof(BvhPhysConfig) == 56, "BvhPhysConfig must be tightly packed (56 bytes)");
static_assert(sizeof(BvhPhysStepStats) == 48, "BvhPhysStepStats must be tightly packed (48 bytes)");

inline double elapsed_ms(Clock::time_point start, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

inline bool is_valid_algo(int32_t algo) {
    return algo >= BVH_ALGO_BRUTE_FORCE && algo <= BVH_ALGO_FLAT_BINNED_SAH;
}

inline bool is_flat_algo(int32_t algo) {
    return algo == BVH_ALGO_FLAT_MEDIAN ||
           algo == BVH_ALGO_FLAT_SAH ||
           algo == BVH_ALGO_FLAT_BINNED_SAH;
}

inline bvh::SplitStrategy to_split_strategy(int32_t algo) {
    switch (algo) {
        case BVH_ALGO_FLAT_MEDIAN:     return bvh::SplitStrategy::Median;
        case BVH_ALGO_FLAT_SAH:        return bvh::SplitStrategy::SAH;
        case BVH_ALGO_FLAT_BINNED_SAH: return bvh::SplitStrategy::BinnedSAH;
        default:                       return bvh::SplitStrategy::BinnedSAH;
    }
}

inline BvhAabb to_c_aabb(const bvh::AABB& box) {
    return BvhAabb{box.min.x, box.min.y, box.min.z, box.max.x, box.max.y, box.max.z};
}

inline bvh::AABB to_cpp_aabb(const BvhAabb& box) {
    return bvh::AABB{{box.min_x, box.min_y, box.min_z},
                     {box.max_x, box.max_y, box.max_z}};
}

inline BvhVec3 to_c_vec3(const bvh::Vec3& v) {
    return BvhVec3{v.x, v.y, v.z};
}

inline bvh::Vec3 to_cpp_vec3(const BvhVec3& v) {
    return bvh::Vec3{v.x, v.y, v.z};
}

inline int32_t export_flat_nodes(
    const bvh::FlatBVH& tree,
    int32_t max_depth,
    BvhNodeInfo* out_nodes,
    int32_t max_nodes) {
    if (max_nodes == 0 || max_depth < 0) return 0;
    const auto& nodes = tree.nodes();
    if (nodes.empty()) return 0;

    struct Entry {
        int32_t idx;
        int32_t depth;
    };
    std::vector<Entry> stack;
    stack.reserve(64);
    stack.push_back({0, 0});

    int32_t written = 0;
    while (!stack.empty() && written < max_nodes) {
        const Entry e = stack.back();
        stack.pop_back();
        if (e.idx < 0 || static_cast<size_t>(e.idx) >= nodes.size()) continue;

        const auto& n = nodes[static_cast<size_t>(e.idx)];
        out_nodes[written].bounds = to_c_aabb(n.bounds);
        out_nodes[written].depth = e.depth;
        out_nodes[written].is_leaf = (n.prim_count > 0) ? 1 : 0;
        written++;

        if (n.prim_count == 0 && e.depth < max_depth) {
            stack.push_back({n.second_child_idx, e.depth + 1});
            stack.push_back({e.idx + 1, e.depth + 1});
        }
    }
    return written;
}

} // namespace

struct BvhPhysWorld {
    bvh::SpherePhysicsWorld sim;
};

struct BvhWorld {
    bvh::BruteForceBroadphase brute_force;
    bvh::PointerBVH pointer_bvh;
    bvh::FlatBVH flat_bvh;

    // Reused scratch buffers to avoid per-frame heap allocations.
    std::vector<bvh::AABB> objects;
    std::vector<bvh::CollisionPair> pairs;
    std::vector<int32_t> hits;

    int32_t current_algo = BVH_ALGO_FLAT_BINNED_SAH;
    bool built = false;
    BvhRunStats last_stats{};
};

extern "C" {

BVH_API int32_t bvh_abi_version(void) {
    return BVH_ABI_VERSION;
}

BVH_API BvhWorld* bvh_world_create(void) {
    try {
        return new BvhWorld();
    } catch (...) {
        return nullptr;
    }
}

BVH_API void bvh_world_destroy(BvhWorld* world) {
    delete world;
}

BVH_API int32_t bvh_world_build(
    BvhWorld* world,
    const BvhAabb* objects,
    int32_t count,
    int32_t algo,
    int32_t max_leaf_size,
    BvhRunStats* out_stats) {
    if (!world || count < 0 || !is_valid_algo(algo)) return -1;
    if (count > 0 && !objects) return -1;
    if (max_leaf_size <= 0) max_leaf_size = 4;

    try {
        world->objects.resize(static_cast<size_t>(count));
        for (int32_t i = 0; i < count; ++i) {
            world->objects[static_cast<size_t>(i)] = to_cpp_aabb(objects[i]);
        }

        world->current_algo = algo;
        world->last_stats = BvhRunStats{};
        world->pairs.clear();

        const auto t0 = Clock::now();
        bvh::BvhStats s{};
        if (algo == BVH_ALGO_BRUTE_FORCE) {
            world->brute_force.build(world->objects);
        } else if (algo == BVH_ALGO_POINTER_BVH) {
            world->pointer_bvh.build(world->objects, max_leaf_size);
            s = world->pointer_bvh.stats();
        } else {
            world->flat_bvh.build(world->objects, to_split_strategy(algo), max_leaf_size);
            s = world->flat_bvh.stats();
        }
        const auto t1 = Clock::now();

        world->built = true;
        world->last_stats.build_ms = elapsed_ms(t0, t1);
        world->last_stats.node_count = static_cast<int32_t>(s.node_count);
        world->last_stats.leaf_count = static_cast<int32_t>(s.leaf_count);
        world->last_stats.max_depth = static_cast<int32_t>(s.max_depth);
        world->last_stats.node_size_bytes = static_cast<int32_t>(s.node_size_bytes);

        if (out_stats) *out_stats = world->last_stats;
        return 0;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_world_query_all_pairs(
    BvhWorld* world,
    BvhPair* out_pairs,
    int32_t max_pairs,
    BvhRunStats* out_stats) {
    if (!world || !world->built || max_pairs < 0) return -1;
    if (max_pairs > 0 && !out_pairs) return -1;

    try {
        const auto t0 = Clock::now();
        if (world->current_algo == BVH_ALGO_BRUTE_FORCE) {
            world->brute_force.query_all_pairs(world->pairs);
        } else if (world->current_algo == BVH_ALGO_POINTER_BVH) {
            world->pointer_bvh.query_all_pairs(world->pairs);
        } else {
            world->flat_bvh.query_all_pairs(world->pairs);
        }
        const auto t1 = Clock::now();

        const int32_t total = static_cast<int32_t>(world->pairs.size());
        const int32_t written = std::min(total, max_pairs);
        if (written > 0) {
            std::memcpy(out_pairs, world->pairs.data(), static_cast<size_t>(written) * sizeof(bvh::CollisionPair));
        }

        world->last_stats.query_ms = elapsed_ms(t0, t1);
        world->last_stats.pair_count = total;
        world->last_stats.truncated = (total > max_pairs) ? 1 : 0;

        if (out_stats) *out_stats = world->last_stats;
        return written;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_world_update_and_query(
    BvhWorld* world,
    const BvhAabb* objects,
    int32_t count,
    int32_t algo,
    int32_t max_leaf_size,
    BvhPair* out_pairs,
    int32_t max_pairs,
    BvhRunStats* out_stats) {
    const int32_t build_rc = bvh_world_build(world, objects, count, algo, max_leaf_size, nullptr);
    if (build_rc < 0) return build_rc;
    return bvh_world_query_all_pairs(world, out_pairs, max_pairs, out_stats);
}

BVH_API int32_t bvh_world_query_aabb(
    BvhWorld* world,
    const BvhAabb* query_box,
    int32_t* out_indices,
    int32_t max_indices) {
    if (!world || !world->built || !query_box || max_indices < 0) return -1;
    if (max_indices > 0 && !out_indices) return -1;

    try {
        const bvh::AABB query = to_cpp_aabb(*query_box);
        if (world->current_algo == BVH_ALGO_BRUTE_FORCE) {
            world->brute_force.query_aabb(query, world->hits);
        } else if (world->current_algo == BVH_ALGO_POINTER_BVH) {
            world->pointer_bvh.query_aabb(query, world->hits);
        } else {
            world->flat_bvh.query_aabb(query, world->hits);
        }

        const int32_t written = std::min(static_cast<int32_t>(world->hits.size()), max_indices);
        if (written > 0) {
            std::memcpy(out_indices, world->hits.data(), static_cast<size_t>(written) * sizeof(int32_t));
        }
        return written;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_world_export_nodes(
    const BvhWorld* world,
    int32_t max_depth,
    BvhNodeInfo* out_nodes,
    int32_t max_nodes) {
    if (!world || !world->built || max_nodes < 0) return -1;
    if (max_nodes > 0 && !out_nodes) return -1;
    if (!is_flat_algo(world->current_algo)) return 0;

    try {
        return export_flat_nodes(world->flat_bvh, max_depth, out_nodes, max_nodes);
    } catch (...) {
        return -2;
    }
}

BVH_API BvhPhysWorld* bvh_phys_create(void) {
    try {
        return new BvhPhysWorld();
    } catch (...) {
        return nullptr;
    }
}

BVH_API void bvh_phys_destroy(BvhPhysWorld* world) {
    delete world;
}

BVH_API void bvh_phys_clear(BvhPhysWorld* world) {
    if (!world) return;
    world->sim.clear();
}

BVH_API int32_t bvh_phys_set_config(
    BvhPhysWorld* world,
    const BvhPhysConfig* config) {
    if (!world || !config || !is_valid_algo(config->algo)) return -1;

    try {
        bvh::PhysicsConfig& cfg = world->sim.config();
        cfg.gravity = to_cpp_vec3(config->gravity);
        cfg.restitution = config->restitution;
        cfg.slop = config->slop;
        cfg.correction_percent = config->correction_percent;
        cfg.world_bounds = to_cpp_aabb(config->world_bounds);
        cfg.broadphase = static_cast<bvh::BroadphaseKind>(config->algo);
        cfg.max_leaf_size = (config->max_leaf_size > 0) ? config->max_leaf_size : 4;
        return 0;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_phys_add_body(
    BvhPhysWorld* world,
    const BvhSphereBody* body) {
    if (!world || !body) return -1;

    try {
        bvh::SphereBody b{};
        b.position = to_cpp_vec3(body->position);
        b.velocity = to_cpp_vec3(body->velocity);
        b.radius = body->radius;
        b.inv_mass = body->inv_mass;
        return world->sim.add_body(b);
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_phys_body_count(const BvhPhysWorld* world) {
    if (!world) return -1;
    return static_cast<int32_t>(world->sim.bodies().size());
}

BVH_API int32_t bvh_phys_step(
    BvhPhysWorld* world,
    float dt,
    BvhPhysStepStats* out_stats) {
    if (!world || dt < 0.0f) return -1;

    try {
        world->sim.step(dt);
        if (out_stats) {
            const bvh::PhysicsStepStats& s = world->sim.last_stats();
            out_stats->broadphase_ms = s.broadphase_ms;
            out_stats->narrowphase_ms = s.narrowphase_ms;
            out_stats->solver_ms = s.solver_ms;
            out_stats->candidate_pairs = static_cast<int32_t>(s.candidate_pairs);
            out_stats->contact_count = static_cast<int32_t>(s.contact_count);
            out_stats->node_count = static_cast<int32_t>(s.bvh_stats.node_count);
            out_stats->leaf_count = static_cast<int32_t>(s.bvh_stats.leaf_count);
            out_stats->max_depth = static_cast<int32_t>(s.bvh_stats.max_depth);
            out_stats->node_size_bytes = static_cast<int32_t>(s.bvh_stats.node_size_bytes);
        }
        return 0;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_phys_get_bodies(
    const BvhPhysWorld* world,
    BvhSphereBody* out_bodies,
    int32_t max_bodies) {
    if (!world || max_bodies < 0) return -1;
    if (max_bodies > 0 && !out_bodies) return -1;

    try {
        const auto& bodies = world->sim.bodies();
        const int32_t written = std::min(static_cast<int32_t>(bodies.size()), max_bodies);
        for (int32_t i = 0; i < written; ++i) {
            const auto& b = bodies[static_cast<size_t>(i)];
            out_bodies[i].position = to_c_vec3(b.position);
            out_bodies[i].velocity = to_c_vec3(b.velocity);
            out_bodies[i].radius = b.radius;
            out_bodies[i].inv_mass = b.inv_mass;
        }
        return written;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_phys_get_contacts(
    const BvhPhysWorld* world,
    BvhContact* out_contacts,
    int32_t max_contacts) {
    if (!world || max_contacts < 0) return -1;
    if (max_contacts > 0 && !out_contacts) return -1;

    try {
        const auto& contacts = world->sim.contacts();
        const int32_t written = std::min(static_cast<int32_t>(contacts.size()), max_contacts);
        for (int32_t i = 0; i < written; ++i) {
            const auto& c = contacts[static_cast<size_t>(i)];
            out_contacts[i].a = c.a;
            out_contacts[i].b = c.b;
            out_contacts[i].normal = to_c_vec3(c.normal);
            out_contacts[i].penetration = c.penetration;
            out_contacts[i].point = to_c_vec3(c.point);
        }
        return written;
    } catch (...) {
        return -2;
    }
}

BVH_API int32_t bvh_phys_export_nodes(
    const BvhPhysWorld* world,
    int32_t max_depth,
    BvhNodeInfo* out_nodes,
    int32_t max_nodes) {
    if (!world || max_nodes < 0) return -1;
    if (max_nodes > 0 && !out_nodes) return -1;
    const auto bp = world->sim.config().broadphase;
    if (!is_flat_algo(static_cast<int32_t>(bp))) return 0;

    try {
        return export_flat_nodes(world->sim.flat_bvh(), max_depth, out_nodes, max_nodes);
    } catch (...) {
        return -2;
    }
}

} // extern "C"
