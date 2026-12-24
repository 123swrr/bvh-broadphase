# bvh-broadphase

基于 **C++17** 实现的 3D 宽相碰撞检测（Broadphase Collision Detection）与空间加速原型项目，用于量化对比：

1. **BruteForce**：`O(N²)` 暴力检测（Baseline + 正确性 Oracle，保证 **0% 漏检 / 0% 误检**）
2. **PointerBVH**：传统堆分配指针树 + 递归遍历
3. **FlatBVH (Median / SAH)**：面向数据设计（DOD）的 **32-byte 前序线性数组 BVH** + 分桶 SAH + 非递归显式栈遍历

## 目录结构

```text
bvh-broadphase/
├── CMakeLists.txt
├── include/
│   ├── math_types.hpp       # Vec3 / AABB (24B) / CollisionPair
│   ├── scene.hpp            # Uniform & Clustered 确定性场景生成器
│   ├── brute_force.hpp      # O(N²) 基线与正确性标尺
│   ├── pointer_bvh.hpp      # 指针式 BVH（含 TODO Step 1-2）
│   └── flat_bvh.hpp         # 32-byte 扁平数组 BVH（含 TODO Step 3-5）
├── src/
│   ├── pointer_bvh.cpp
│   ├── flat_bvh.cpp
│   └── main_bench.cpp       # Release 基准测试 + CSV/JSON 导出
├── tests/test_bvh.cpp       # 单元测试与边界退化校验
├── scripts/visualize.py     # Python (matplotlib) 曲线与层级框可视化
└── docs/LEARNING_GUIDE.md   # 5 步实现引导与面试追问
```

## 快速构建与运行（Windows MinGW）

```powershell
cmake -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
.\build\bvh_tests.exe
.\build\bvh_bench.exe results
python scripts\visualize.py --results-dir results
```

> 说明：项目初始脚手架已包含完整数学库、场景生成器、暴力基线、单元测试、压测框架与可视化脚本；`PointerBVH` 与 `FlatBVH` 核心算法保留为 5 个引导式 TODO（详见 [docs/LEARNING_GUIDE.md](docs/LEARNING_GUIDE.md)），完成后即可解锁完整对比数据。

## Benchmark 对比结果（实测数据，持续更新）

> 环境：Windows MinGW `g++ -std=c++17 -O3`；表中格式为 `AllPair / RangeQ`（单位 `ms`，RangeQ 为 2000 次随机范围查询）。  
> *注：当前 `FlatBVH (SAH)` 分支尚未实现，后续补全后更新对应列并补充可视化图。*

| 分布 | N | BruteForce | PointerBVH (48B) | FlatBVH Median (32B) | FlatBVH SAH (32B) | FlatBVH-Median 加速比 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| Uniform | 10000 | 128.557 / 72.953 | 2.581 / 0.935 | 2.441 / 0.875 | *待实现 SAH* | **52.7× / 83.4×** |
| Clustered | 10000 | 148.567 / 50.709 | 4.846 / 0.885 | 6.015\* / 0.716 | *待实现 SAH* | **24.7× / 70.8×** |

*\*注：`Clustered` 单次全量碰撞存在运行时抖动（同版 Median 两次运行在 4.598–6.015 ms 之间），后续将补充多次取中位数结果。*

## 后续扩展方向（面试可聊）
- **动态更新**：AABB Fat Bounds + Refit 自底向上更新 / 树旋转（参考 Box2D `b2DynamicTree`）
- **并行建树**：Morton Code（Z-order 曲线）+ LBVH
- **SIMD 加速**：一次并行检测 4/8 个子包围盒（SSE/AVX）
