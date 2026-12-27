#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace bvh {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    float& operator[](int axis) {
        return axis == 0 ? x : (axis == 1 ? y : z);
    }

    float operator[](int axis) const {
        return axis == 0 ? x : (axis == 1 ? y : z);
    }

    Vec3 operator+(const Vec3& rhs) const { return {x + rhs.x, y + rhs.y, z + rhs.z}; }
    Vec3 operator-(const Vec3& rhs) const { return {x - rhs.x, y - rhs.y, z - rhs.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& rhs) { x += rhs.x; y += rhs.y; z += rhs.z; return *this; }
    Vec3& operator-=(const Vec3& rhs) { x -= rhs.x; y -= rhs.y; z -= rhs.z; return *this; }
};

inline float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline float length_sq(const Vec3& v) {
    return dot(v, v);
}

inline float length(const Vec3& v) {
    return std::sqrt(length_sq(v));
}

// 轴对齐包围盒 (Axis-Aligned Bounding Box)
// 24 bytes: min (12B) + max (12B)
struct AABB {
    Vec3 min{std::numeric_limits<float>::max(),
             std::numeric_limits<float>::max(),
             std::numeric_limits<float>::max()};
    Vec3 max{std::numeric_limits<float>::lowest(),
             std::numeric_limits<float>::lowest(),
             std::numeric_limits<float>::lowest()};

    bool is_valid() const {
        return min.x <= max.x && min.y <= max.y && min.z <= max.z;
    }

    Vec3 center() const {
        return {(min.x + max.x) * 0.5f,
                (min.y + max.y) * 0.5f,
                (min.z + max.z) * 0.5f};
    }

    Vec3 extent() const {
        return {max.x - min.x, max.y - min.y, max.z - min.z};
    }

    // 分离轴定理 (SAT) 的最简特例：三个轴同时存在重叠才相交
    // 边界接触 (<=) 计入相交，避免浮点贴边时漏检
    bool overlaps(const AABB& other) const {
        return (min.x <= other.max.x && max.x >= other.min.x) &&
               (min.y <= other.max.y && max.y >= other.min.y) &&
               (min.z <= other.max.z && max.z >= other.min.z);
    }

    void expand(const Vec3& p) {
        min.x = std::min(min.x, p.x);
        min.y = std::min(min.y, p.y);
        min.z = std::min(min.z, p.z);
        max.x = std::max(max.x, p.x);
        max.y = std::max(max.y, p.y);
        max.z = std::max(max.z, p.z);
    }

    void expand(const AABB& other) {
        min.x = std::min(min.x, other.min.x);
        min.y = std::min(min.y, other.min.y);
        min.z = std::min(min.z, other.min.z);
        max.x = std::max(max.x, other.max.x);
        max.y = std::max(max.y, other.max.y);
        max.z = std::max(max.z, other.max.z);
    }

    static AABB merge(const AABB& a, const AABB& b) {
        AABB out = a;
        out.expand(b);
        return out;
    }

    // SAH (Surface Area Heuristic) 的核心度量：表面积越大，被射线/查询盒命中的概率越高
    float surface_area() const {
        if (!is_valid()) return 0.0f;
        const Vec3 e = extent();
        return 2.0f * (e.x * e.y + e.y * e.z + e.z * e.x);
    }

    int longest_axis() const {
        const Vec3 e = extent();
        if (e.x >= e.y && e.x >= e.z) return 0;
        if (e.y >= e.z) return 1;
        return 2;
    }
};

struct CollisionPair {
    int32_t a = 0;
    int32_t b = 0;

    static CollisionPair make(int32_t i, int32_t j) {
        return i < j ? CollisionPair{i, j} : CollisionPair{j, i};
    }

    bool operator==(const CollisionPair& rhs) const {
        return a == rhs.a && b == rhs.b;
    }

    bool operator<(const CollisionPair& rhs) const {
        return (a < rhs.a) || (a == rhs.a && b < rhs.b);
    }
};

struct BvhStats {
    size_t node_count = 0;
    size_t leaf_count = 0;
    size_t max_depth = 0;
    size_t node_size_bytes = 0;
};

static_assert(sizeof(Vec3) == 12, "Vec3 should be tightly packed (12 bytes)");
static_assert(sizeof(AABB) == 24, "AABB should be tightly packed (24 bytes)");

} // namespace bvh
