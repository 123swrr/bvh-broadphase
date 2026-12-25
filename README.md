# bvh-broadphase

基于 **C++17** 实现的 3D 宽相碰撞检测（Broadphase Collision Detection）与空间加速结构项目，完整对比了从暴力检测到高性能扁平数组 BVH 的演进过程：

1. **BruteForce**：`O(N²)` 暴力检测（性能基线与正确性 Oracle，保证 **0% 漏检 / 0% 误检**）
2. **PointerBVH**：传统堆分配指针树（`48 B / node`）+ 中位数切分 + 递归遍历
3. **FlatBVH (Median)**：面向数据设计（DOD）的 **32-byte 前序线性数组 BVH** + 非递归显式栈遍历
4. **FlatBVH (SAH)**：3 轴 × 11 分割线全扫描表面积启发式切分基线
5. **FlatBVH (BinnedSAH)**：单遍装填 **3 × 12 桶直方图** + 前缀/后缀包围盒合并，在保持树结构完全一致的前提下大幅加速建树

## 核心设计

- **32-byte 节点内存布局**：通过 `int32_t` 数组下标替代 64 位指针、前序 DFS 隐式左孩子（`idx + 1`）、`union` 复用叶子 `first_prim` 与内部节点 `second_child_idx`，将单节点压至 `32 B`（1 条 64 B Cache Line 恰好容纳 2 个节点），相对 `PointerBVH`（`48 B`）节省 **33.3%** 节点内存。
- **零堆分配迭代查询**：使用栈上定长 `std::array<int32_t, 64>` 显式栈替代递归及 `std::stack`，消除查询热路径中的堆内存分配。
- **单遍分桶直方图 SAH**：将每个节点内 `33 × N` 次重复扫描降低为 `1 × N` 装桶（同时填充 3 轴共 36 个桶）+ 常数次桶合并 + `1 × N` `std::partition`。

## 目录结构

```text
bvh-broadphase/
├── CMakeLists.txt
├── include/
│   ├── math_types.hpp       # Vec3 / AABB (24B) / CollisionPair
│   ├── scene.hpp            # Uniform & Clustered 确定性场景生成器
│   ├── brute_force.hpp      # O(N²) 基线与正确性标尺
│   ├── pointer_bvh.hpp      # 指针式 BVH（48 B/node）
│   └── flat_bvh.hpp         # 32-byte 扁平数组 BVH（Median / SAH / BinnedSAH）
├── src/
│   ├── scene.cpp
│   ├── brute_force.cpp
│   ├── pointer_bvh.cpp
│   ├── flat_bvh.cpp
│   └── main_bench.cpp       # Release 基准测试 + CSV/JSON 导出
├── tests/test_bvh.cpp       # 单元测试与边界退化校验（空/单/全重合/随机）
└── scripts/visualize.py     # Python (matplotlib) 曲线与层级框可视化
```

## 快速构建与运行（Windows MinGW）

```powershell
cmake -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
.\build\bvh_tests.exe
.\build\bvh_bench.exe results
python scripts\visualize.py --results-dir results
```

也可直接使用 `g++` 编译：

```powershell
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Iinclude src/scene.cpp src/brute_force.cpp src/pointer_bvh.cpp src/flat_bvh.cpp tests/test_bvh.cpp -o build/bvh_tests.exe
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Iinclude src/scene.cpp src/brute_force.cpp src/pointer_bvh.cpp src/flat_bvh.cpp src/main_bench.cpp -o build/bvh_bench.exe
```

## Benchmark 对比结果（N = 10,000）

> 测试环境：Windows MinGW `g++ 15.2.0 -std=c++17 -O3`；`RangeQ` 为 2,000 次随机范围查询总耗时，所有 BVH 实现均通过与 `BruteForce` Oracle 的精确一致性校验。

### Uniform 均匀分布场景（502 碰撞对）

| 实现 | Build (ms) | AllPair (ms) | RangeQ (ms) | Nodes | Depth | 节点大小 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| BruteForce | 0.027 | 136.991 | 68.061 | 0 | 0 | 24 B |
| PointerBVH | 2.560 | 2.523 | 0.970 | 7711 | 13 | 48 B |
| FlatBVH Median | 2.350 | 2.389 | 0.925 | 7711 | 13 | 32 B |
| FlatBVH SAH *(33-scan)* | 22.660 | 2.255 | 0.818 | 6637 | 15 | 32 B |
| **FlatBVH BinnedSAH** | **3.247** | **2.193** | **0.807** | **6637** | **15** | **32 B** |

### Clustered 聚类分布场景（8,941 碰撞对）

| 实现 | Build (ms) | AllPair (ms) | RangeQ (ms) | Nodes | Depth | 节点大小 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| BruteForce | 0.052 | 146.743 | 54.197 | 0 | 0 | 24 B |
| PointerBVH | 2.567 | 4.869 | 0.934 | 7711 | 13 | 48 B |
| FlatBVH Median | 2.796 | 4.982 | 0.852 | 7711 | 13 | 32 B |
| FlatBVH SAH *(33-scan)* | 24.858 | 3.929 | 0.611 | 6623 | 18 | 32 B |
| **FlatBVH BinnedSAH** | **3.540** | **3.797** | **0.579** | **6623** | **18** | **32 B** |

### 关键收益汇总（N = 10,000）

- **BinnedSAH vs BruteForce**：`Uniform` 全量碰撞 **62.5×** / 范围查询 **84.3×**；`Clustered` 全量碰撞 **38.6×** / 范围查询 **93.6×**。
- **BinnedSAH vs SAH (33-scan)**：生成 **100% 相同** 的树结构（`Nodes` / `Depth` 完全一致），建树耗时降低 **7.0×**（`24.858 ms → 3.540 ms`）。
- **BinnedSAH vs PointerBVH**：单节点内存减少 **33.3%**（`48 B → 32 B`），`Clustered` 范围查询耗时降低 **38.0%**（`0.934 ms → 0.579 ms`）。

## 路线图

- **C ABI 桥接层 & Unity 实时 3D 沙盒**：导出 C 接口构建原生插件（`.dll`），在 Unity 中实现动态物体碰撞与 BVH 包围盒可视化对比
- **射线检测（Raycast）**：Slab 相交测试与基于 `LinearNode::axis` 的近远序遍历剪枝
- **动态更新**：Fat AABB + 自底向上 `Refit` 与局部树旋转
- **并行与 SIMD**：Morton Code（LBVH）与 4 叉 BVH（SSE/AVX）
