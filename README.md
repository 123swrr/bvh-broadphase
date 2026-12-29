# bvh-broadphase

基于 **C++17** 实现的 3D 宽相碰撞检测与轻量化球体物理引擎，完整覆盖 **Broadphase → Narrowphase → Solver** 三层管线，并通过纯 **C ABI 动态库** 接入 Unity 6 进行实时可视化与性能对比（配套演示仓库：[bvh-unity-demo](https://github.com/123swrr/bvh-unity-demo)）。

## 架构概览

1. **Broadphase（宽相碰撞检测）**
   - `BruteForce`：`O(N²)` 暴力检测（性能基线与正确性 Oracle，确保 **0% 漏检 / 0% 误检**）
   - `PointerBVH`：堆分配指针树（`48 B / node`）+ 中位数切分 + 递归遍历
   - `FlatBVH (Median)`：面向数据设计（DOD）的 **32-byte 前序线性数组 BVH** + 非递归显式栈遍历
   - `FlatBVH (SAH)`：3 轴 × 11 分割线全扫描表面积启发式切分基线
   - `FlatBVH (BinnedSAH)`：单遍装填 **3 × 12 桶直方图** + 前缀/后缀包围盒合并
2. **Narrowphase（窄相碰撞检测）**
   - 球-球精确解析判定：平方距离提前剔除开方、完全重合防 `NaN` 退化保护、完全吞没接触点保护，统一输出从 `a` 指向 `b` 的单位法线、穿透深度与接触点
3. **Solver（碰撞响应）**
   - 基于动量守恒与恢复系数的冲量反弹（仅在法向相对速度 `vn < 0` 时施加）
   - `inv_mass` 加权线性位置修正（带 `slop` 容差与修正比例防抖）+ 6 面边界墙约束
4. **C ABI v2 跨语言接口（`bvh_broadphase.dll`）**
   - 不透明句柄（`BvhWorld*` / `BvhPhysWorld*`）、POD 结构体与 `static_assert` 字节对齐校验、零异常跨边界泄漏、调用方预分配缓冲，并静态链接 MinGW 运行时以消除外部 DLL 依赖

## 核心设计亮点

- **32-byte 节点内存布局**：使用 `int32_t` 下标替代 64 位指针、前序 DFS 隐式左孩子（`idx + 1`）、`union` 复用叶子 `first_prim` 与内部节点 `second_child_idx`，单节点精确压至 `32 B`（1 条 64 B Cache Line 可容纳 2 个节点），较 `PointerBVH`（`48 B`）节省 **33.3%** 节点内存。
- **零堆分配迭代查询**：使用栈上定长 `std::array<int32_t, 64>` 显式栈替代递归与 `std::stack`，消除查询热路径中的堆内存分配。
- **单遍分桶直方图 SAH**：将每个节点内 `33 × N` 次重复扫描降低为 `1 × N` 装桶（同时填充 3 轴共 36 个桶）+ 常数次桶合并 + `1 × N` `std::partition`。

## 目录结构

```text
bvh-broadphase/
├── CMakeLists.txt
├── include/
│   ├── math_types.hpp       # Vec3 / AABB (24B) / CollisionPair / 向量工具
│   ├── scene.hpp            # Uniform & Clustered 确定性场景生成器
│   ├── brute_force.hpp      # O(N²) 基线与正确性标尺
│   ├── pointer_bvh.hpp      # 指针式 BVH（48 B/node）
│   ├── flat_bvh.hpp         # 32-byte 扁平数组 BVH（Median / SAH / BinnedSAH）
│   ├── narrowphase.hpp      # 球-球窄相检测与接触信息 Contact
│   ├── sphere_physics.hpp   # 三层球体物理世界 SpherePhysicsWorld
│   └── c_api.h              # 纯 C ABI v2 导出头文件
├── src/
│   ├── scene.cpp
│   ├── brute_force.cpp
│   ├── pointer_bvh.cpp
│   ├── flat_bvh.cpp
│   ├── narrowphase.cpp
│   ├── sphere_physics.cpp
│   ├── c_api.cpp
│   └── main_bench.cpp       # 离线基准测试 + CSV/JSON 导出
├── tests/
│   ├── test_bvh.cpp         # 宽相 Oracle 校验与边界退化测试
│   ├── test_narrowphase.cpp # 窄相假阳性/相切/重合/吞没测试
│   └── test_sphere_physics.cpp # 动量/动能守恒、位置修正与多帧积分测试
├── docs/images/
│   └── unity_physics_n5000.png
└── scripts/visualize.py     # Python (matplotlib) 曲线与层级框可视化
```

## 快速构建与测试（Windows MinGW）

```powershell
# CMake 构建
cmake -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# 运行全部单元测试
.\build\bvh_tests.exe
.\build\narrowphase_tests.exe
.\build\sphere_physics_tests.exe

# 运行离线基准测试并绘图
.\build\bvh_bench.exe results
python scripts\visualize.py --results-dir results
```

直接使用 `g++` 编译静态链接动态库（用于 Unity Native Plugin）：

```powershell
g++ -shared -O3 -std=c++17 -DBVH_BUILD_DLL -static -static-libgcc -static-libstdc++ -Wall -Wextra -Wpedantic -Iinclude src/scene.cpp src/brute_force.cpp src/pointer_bvh.cpp src/flat_bvh.cpp src/narrowphase.cpp src/sphere_physics.cpp src/c_api.cpp -o build/bvh_broadphase.dll
```

## 离线宽相 Benchmark（N = 10,000）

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

- **BinnedSAH vs BruteForce**：`Uniform` 全量碰撞 **62.5×** / 范围查询 **84.3×**；`Clustered` 全量碰撞 **38.6×** / 范围查询 **93.6×**。
- **BinnedSAH vs SAH (33-scan)**：生成完全一致的树结构，建树耗时降低 **7.0×**（`24.858 ms → 3.540 ms`）。
- **BinnedSAH vs PointerBVH**：单节点内存减少 **33.3%**，`Clustered` 范围查询耗时降低 **38.0%**。

## 实时三维球体物理对比（Unity 6，N = 550 → 5,000）

通过 [bvh-unity-demo](https://github.com/123swrr/bvh-unity-demo) 实测，对齐口径为：**单次求解迭代、零摩擦、关闭 `OnCollisionEnter` 回调、开启重力、全动态球体**。

![Real-Time 3D Sphere Physics Benchmark](docs/images/unity_physics_n5000.png)

| `N` | Unity PhysX | BruteForce | FlatSAH *(33-scan)* | FlatBinnedSAH | PointerBVH | FlatMedian |
|---:|---:|---:|---:|---:|---:|---:|
| `1000` | `3.64 ms` | `1.42 ms` | `2.15 ms` | `0.68 ms` | `0.77 ms` | **`0.58 ms`** |
| `2500` | `9.94 ms` | `9.53 ms` | `6.65 ms` | `2.38 ms` | `2.62 ms` | **`2.26 ms`** |
| `3500` | `15.98 ms` | `17.93 ms` | `9.93 ms` | `3.83 ms` | `3.87 ms` | **`3.45 ms`** |
| **`5000`** | **`24.86 ms`** | **`38.46 ms`** | **`14.41 ms`** | **`5.80 ms`** | **`5.54 ms`** | **`5.38 ms`** |

- **`BruteForce` 在 `N = 2750` 反超 `Unity PhysX`**，并于 `N = 3350` 突破 `16.67 ms` 帧预算线；`Unity PhysX` 于 `N = 3650` 突破；自研 4 种 BVH 后端在 `N = 5000` 下仍全部低于 `16.67 ms`。
- 在每帧全量重建树的热路径中，**`FlatBinnedSAH` 较 `FlatSAH` 提速 2.48×**，较 `BruteForce` 提速 **6.63×**；由于该场景球体分布相对均匀，建树最轻的 `FlatMedian` 达到最低耗时 **`5.38 ms`**（较 `BruteForce` 提速 **7.15×**）。
- *说明：Unity PhysX 为通用刚体引擎（含旋转、摩擦、睡眠、场景查询与 Transform 同步等完整管线），此处自研引擎为专精纯平移球体的轻量化管线，两者定位不同。*

## 后续方向

- **射线检测（Raycast）**：基于 Slab 求交与 `LinearNode::axis` 的近远子节点序遍历剪枝
- **动态更新**：Fat AABB + 自底向上 `Refit` 与局部树旋转，降低每帧全量重建开销
- **并行与 SIMD**：Morton Code（LBVH）与 4 叉 BVH（SSE/AVX）
