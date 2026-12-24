# BVH 3D 宽相碰撞检测：5 步亲手实现与面试拆解指南

这份指南带你**关掉 AI 自动补全**，亲手补齐 `src/pointer_bvh.cpp` 与 `src/flat_bvh.cpp` 中的 5 个核心 TODO。完成后，你不仅能跑出三组真实对比 Benchmark，还能扛住引擎面试官 3 层追问。

---

## Step 1：`PointerBVH::build_recursive` & `destroy_recursive`
文件：`src/pointer_bvh.cpp`

- **要实现什么**：堆分配二叉树节点 + `std::nth_element` 按物体中心点最长轴中位数划分 + 后序遍历 `delete`。
- **关键坑点**：
  1. **防无限递归**：如果所有物体中心点重合（`centroid_bounds` 最长轴跨度 `< 1e-6f`），即使 `count > max_leaf_size` 也必须直接做成叶子！`tests/test_bvh.cpp` 里专门有 `identical` 退化用例在等你。
  2. **内存安全**：`~PointerBVH()` 调 `clear()` 释放整棵树，并删除拷贝构造/拷贝赋值（思考：为什么不删就会 Double Free？）。
- **高频面试追问**：
  - 为什么用 `std::nth_element` 而不是 `std::sort`？（平均 `O(N)` vs `O(N log N)`，总建树复杂度分别是 `O(N log N)` vs `O(N log² N)`）

## Step 2：`PointerBVH::query_aabb_recursive`
文件：`src/pointer_bvh.cpp`

- **要实现什么**：包围盒不相交立即剪枝；到叶子逐个精确测试 `objects_[idx].overlaps(query)`。
- **验证方法**：把 `PointerBVH::is_implemented()` 改为 `true`，重新编译运行 `bvh_tests.exe`，确认 **`[PASS] PointerBVH oracle & edge-case tests`**！
- **里程碑**：到这里你已经拥有 **0% 漏检、0% 误检** 的第一版 BVH，且能看到它相比 `BruteForce` 的第一波巨大加速比！

## Step 3：`FlatBVH::split_primitives`（Median + SAH）
文件：`src/flat_bvh.cpp`

- **先写 `Median`**：逻辑和 Step 1 相同，但返回 `mid`（或退化时返回 `-1`）。
- **再写 `SAH`（分桶近似，推荐 `kBuckets = 12`）**：
  - 直观理解：**包围盒表面积越大，未来被查询盒或射线命中的概率越高**。
  - 代价公式：`Cost = C_trav + (Area(L) / Area(P)) * N_L + (Area(R) / Area(P)) * N_R`（`C_trav` 常取 `0.125f` 或 `1.0f`）。
  - 用 `std::partition` 把物体分到最优桶两侧；若出现一侧为空，回退到 `Median` 或返回 `-1`。
- **高频面试追问**：
  - 为什么 **Clustered（聚类）** 场景里 SAH 赢过 Median？（Median 会强行把“远处的孤立物体”和“密集小镇”塞进同一个巨大包围盒，导致每次查询都穿透大量空地；SAH 会倾向在空地处切开！）
  - 为什么工业界用 **Binned SAH (12~16 桶)** 而不是精确排序枚举所有切分点？（建树快得多，质量几乎一致。）

## Step 4：`FlatBVH::build_node`（32-Byte 前序线性布局）
文件：`src/flat_bvh.cpp`

- **最关键的设计（务必吃透！）**：
  - `LinearNode` 通过 `union` + `alignas(32)` 精确压成 **32 bytes**，一条 64-byte CPU Cache Line 刚好装下 **2 个节点**！
  - 前序 DFS 布局下，内部节点的左孩子永远是 `my_idx + 1`，所以根本不需要存 `left_child_idx`，只存 `second_child_idx`！
- **致命 Bug 警告**：
  - 在递归调用 `build_node(...)` **之前**绝对不要长期持有 `LinearNode& ref = nodes_[my_idx];`！因为 `vector` 扩容会让引用悬垂（哪怕我们 `reserve` 了，用下标 `nodes_[my_idx]` 也是更安全的好习惯）。

## Step 5：`FlatBVH::query_aabb`（无递归显式栈）
文件：`src/flat_bvh.cpp`

- **要实现什么**：用 `std::array<int32_t, 64>` 替代函数调用栈，遇到内部节点把右孩子压栈，直接 `current = current + 1` 访问紧挨在内存里的左孩子！
- **验证方法**：把 `FlatBVH::is_implemented()` 改为 `true`，重新编译运行：
  1. `bvh_tests.exe` 全部 `[PASS]`
  2. `bvh_bench.exe` 跑出 `BruteForce` vs `PointerBVH` vs `FlatBVH_Median` vs `FlatBVH_SAH` 全量表格
  3. `python scripts/visualize.py` 生成性能曲线图和 BVH 层级可视化图！

---

## 完成后的简历自检（必须全是真实数字）
- [ ] Release 模式下 `sizeof(LinearNode) == 32` 且无编译器警告
- [ ] 全部 4 个用例在 `Uniform`、`Clustered`、`identical`、`empty`、`single` 上与 `BruteForce` 逐项一致（0% 漏检）
- [ ] 能用自己的话画出 `LinearNode` 32B 内存布局并解释 Cache Line 友好性
- [ ] 能解释为什么 `Clustered` 场景下 `FlatBVH_SAH` 比 `FlatBVH_Median` 查询更快，以及代价（建树稍慢）
- [ ] 知道本项目目前是**静态 BVH**，能说出动态场景下的改进方案（Refit、LBVH/Morton Code、动态树旋转/插入删除如 Box2D `b2DynamicTree`）
