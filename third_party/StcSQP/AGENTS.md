# Agent 工作指南

## 关键文档索引

本项目所有 Agent 必须首先阅读并遵循以下两份文档：

- **设计文档** [design_document.md](design_document.md)
  - 描述 StcSQP 的整体架构、模块接口、CasADi 代码生成规范、HPIPM 配置以及 Agent 强制指令（避坑清单）。
  - 已补充 `HPIPMQPSolver` 跨迭代热启动、`SQPSolverOptions::use_qp_warm_start` 开关及 IPM 迭代统计接口说明。
- **C++ 编程规范** [主仓库规范](../../.agents/instructions/cpp-style.md)
  - 规定本仓库的 C++17 编码风格、命名规范、注释语言（中文优先）、垂直空白密度、访问控制（`protected` 优先）、RAII、异常处理、现代 C++ 特性等强制要求。

本 `AGENTS.md` 仅作为上述两份文档的**摘要与补充**，若存在冲突，以原始文档为准。

> **`Constraint`/`CostTerm` 去虚拟化评估说明**：曾评估将 `Constraint`/`CostTerm` 从虚函数多态迁移到 closed-set `std::variant` 并实现、编译、测试通过，但 `third_party/StcSQP/bench/bench_performance_profiling.cpp` 的 Release 端到端数据未观测到可解释的性能收益；最终结论为**不合并**，已回退到原有虚函数机制，相关实验代码已从工作树移除。

## 项目定位

StcSQP 是一个面向自动驾驶轨迹优化的**量产级 C++ SQP 数值优化框架**。核心设计哲学是：

- **SQP 引擎对物理世界“一无所知”**：只识别固定维度的矩阵与梯度。
- **静态维度，动态参数**：所有业务语义通过通用参数向量 `p` 注入，C++ 层不解释语义。
- **极简、高效、内存安全**：遵循 C++17 标准，优先使用 RAII、预分配、Eigen Map 视图，禁止裸指针。

## 强制避坑清单（来自设计文档第 9 章）

1. **四角点维度**：凸走廊约束 `g` 为 40 维（4 角点 × 10 半空间），`Cx` 为 40×5；HPIPM 每步 `ng = 40`。
2. **筛选半径语义**：`selection_radius` 必须基于 **GJK 车辆轮廓距离**，而非后轴中心距离。
3. **cond_N 语义**：HPIPM 的 `cond_N` 是凝聚后的**宏观步数**（`N / block_size`），不是块大小。
4. **Jacobian 非线性**：凸走廊 `Cx` 含 `theta` 非线性项，每次迭代需通过 CasADi 函数重算。
5. **内存对齐**：详见下文【内存对齐专节】。
6. **角度安全**：任何 `theta` 更新必须走 `retract()`，禁止裸 `+=`。
7. **线程安全**：OpenMP 并行时，每个线程必须持有独立的 `CasADiFunction` / `CostTerm` 实例（均通过 `clone()`）。`SQPSolver` 在 `linearize()` 与 `assembleQP()` 中分别维护 `thread_constraint_clones_` 与 `thread_cost_clones_` 两个 per-thread 克隆池。
8. **求解器失败兜底**：`solve_qp()` 非 `SUCCESS` 时，`delta_traj_` 不可用，禁止应用到 `current_traj_`。
9. **RTI 限制**：泊车含换挡点时 `use_rti = false`，检测到换挡点自动降级为 Full SQP。
10. **CMake 依赖**：修改 `common.py` 后需通过 `COMMON_DEPS` 触发重新生成。

## 分阶段建模契约

- 状态差由模型的 difference 给出，顺序为预测减打靶。默认欧氏分量无环绕。含角度的模型必须成对实现局部差和回缩。
- 运行步从 stepSize 和 stage_params 构造 CostContext。显式末点只求一次，控制向量为空，约束的控制雅可比为零列。未声明末点时保留末段代价加零控制的行为。
- 按约束声明顺序记录软行。使用 QPData 的 active_rows 和 softAt，不能由最大行数假定各步布局相同。末点 C 和 d 也使用对齐内存池。HPIPM 映射一般行时，末点偏移只计状态盒。
- 软行绑定失败应通过宿主日志指明全局配置错误，或报告零基节点号及具体冲突。运行步和末点分别标记，填充行不允许绑定。
- 分层策略按累计时间插值和传播，具有独立节点盒的组合在粗化前拒绝。细化后的第二段从第一段的传播终点继续。
- [通用回归](test/test_stage_model.cpp)覆盖非均匀网格、末点、混合约束及两个后端。详见[设计说明](design_document.md#stage-contract)。

## 求解与诊断

- 每次 solve 重建步索引和软行绑定。SoftRow.integrate 在绑定时对指定过程行的两项罚权乘实际时长。各后端直接读取 softAt(k)，不得重复缩放。monitor 汇总指定行的原始超限。
- iterate 先记录本轮 before，acceptStep 再预测模型下降。过程与末点的常数项均从同一基准点读取。
- 预测与试步均用一般软行正部的最小可行松弛。硬行、打靶等式与盒违反独立计罚。关闭回溯也要拒绝非有限试步。
- HPIPM 只消费单次显式初值。未凝聚时设置工作区的参数副本。不得从迭代次数推断实际启动模式。
- 查看 [SolveReport](src/sqp/iteration_report.h) 的退出原因与最后接受序号。RTI 单步完成不代表 Full SQP 收敛。详见[引擎契约](design_document.md#迭代与返回契约)。

## 内存对齐专节（设计文档第 9 章第 5 点）

### 为什么必须对齐

`QPData` 的 `memory_pool_` 是一块连续的双精度浮点内存池，上面通过 `Eigen::Map` 映射出大量矩阵/向量视图。Eigen 在开启向量化（SSE/AVX2/AVX512）时，会对满足对齐条件的地址使用 SIMD 加载/存储指令：

- AVX2 要求 32 字节对齐。
- AVX512 要求 64 字节对齐。

如果 `Eigen::Map` 的起始地址未对齐，轻则触发未对齐访问的性能惩罚，重则直接产生 **Segfault（段错误）**。在实时轨迹优化场景中，这种崩溃是不可接受的。

### 对齐策略

设计文档要求使用 `AlignSize(num_doubles)` 将每个块的**元素个数**向上取整到 4 的倍数：

```cpp
inline size_t AlignSize(size_t num_doubles) {
    return (num_doubles + 3) & ~3;  // 4 doubles = 32 bytes
}
```

由于每个 `double` 占 8 字节，4 个 double 正好是 32 字节，满足 AVX2 对齐要求。若未来启用 AVX512，应改为 `(num + 7) & ~7`（64 字节）。

### 必须同时出现的两个地方

1. **总容量计算**：每个矩阵/向量块占用的元素数量都要经过 `AlignSize`。
2. **偏移量推进**：每次 `offset += ...` 也必须经过 `AlignSize`。

禁止直接写 `offset += nx * nx` 或 `offset += nx`，否则后续 `Eigen::Map` 的起始地址可能落在非 32 字节边界上。

### 示例

```cpp
size_t total = 0;
total += N * AlignSize(nx * nx);      // A
total += N * AlignSize(nx * nu);      // B
total += N * AlignSize(ng_max * nx);  // C (一般约束状态 Jacobian)
total += N * AlignSize(ng_max * nu);  // D (一般约束控制 Jacobian)
// ... 其它块

memory_pool_.resize(total, 0.0);

size_t offset = 0;
A.reserve(N);                         // 预留精确容量，避免重分配触发 Map 的拷贝/移动
for (int k = 0; k < N; ++k) {
    A.emplace_back(&memory_pool_[offset], nx, nx);
    offset += AlignSize(nx * nx);     // 必须对齐推进
}
// ... 其它块

if (offset != total) {
    throw std::logic_error("Memory pool allocation mismatch");
}
```

### 分配器选择

`memory_pool_` 的类型是：

```cpp
AlignedVector<double> memory_pool_;
```

其中 `AlignedVector` 定义为：

```cpp
template<typename T>
using AlignedVector = std::vector<T, Eigen::aligned_allocator<T>>;
```

`Eigen::aligned_allocator` 保证 `std::vector` 内部缓冲区的起始地址满足 Eigen 的对齐要求（通常至少 16/32 字节）。结合 `AlignSize` 的偏移填充，池中每个 `Eigen::Map` 块都能获得独立的对齐起始地址。


### 拷贝语义

`QPData` 包含自引用的 `Eigen::Map` 视图（指向 `memory_pool_` 内部），因此必须彻底禁止拷贝和移动：

```cpp
QPData(const QPData&) = delete;
QPData& operator=(const QPData&) = delete;
QPData(QPData&&) = delete;
QPData& operator=(QPData&&) = delete;
```

若误用值语义，Map 会指向已被释放或移动的内存，导致段错误。

### 设计约定（补充）

1. **角度规范化**：`math_util::Wrap` 统一将角度映射到 **(-π, π]**；`±π` 统一表示为 `π`，避免同一角度存在两个等价表示。
2. **SE2 位姿组合**：`se2::Compose` 对组合后的 `theta` 调用 `math_util::Wrap`，保证位姿表示唯一性。
3. **离散状态传播中的 theta**：`BicycleModelKappa` 与 `BicycleModelDelta` 的 `discretizeAndLinearize()` 在 RK4 积分结束后对 `x_next` 的 `theta` 维度调用 `math_util::Wrap`，确保预测状态不越界。SQP 外层对状态的正式更新仍必须通过 `so2::Retract()` 完成。
4. **CasADi 生成代码维度检查**：`autogen/generate_dynamics.py` 在生成 C 代码后通过 `_assert_signature` 断言输入输出维度，防止未来模型维度变化时静默生成错误头注释。

### 代码风格补充约定

1. **命名空间**：统一使用最外层命名空间 `stc_SQP`。
2. **常量管理**：数学与工程常量统一从 `src/util/constants.h` 获取。
3. **`static constexpr` 常量命名**：与 `.github/copilot-instructions.md` 保持一致，`static constexpr` 的整型/浮点/枚举常量使用 `k` 前缀小驼峰（如 `kParameterDim`、`kVehicleLf`），运行期静态成员变量使用 `MACRO_CASE`。
3. **相关变量合并初始化**：当多个变量在语义上紧密相关且由同类表达式初始化时，优先写在一行并用逗号分隔。例如：
   ```cpp
   const double c = std::cos(theta), s = std::sin(theta);
   const double dx = p(0) - pose(0), dy = p(1) - pose(1);
   ```
   这样比拆成多行更能体现变量间的耦合关系。

### 单元测试注释规范（强制）

本项目所有 GTest 单元测试用例必须包含**中文注释**，明确说明以下三点：

1. **测试目的**：该用例要验证什么功能或约束。
2. **测试流程**：用例经过哪些步骤（构造数据、调用接口、做何种比较）。
3. **预期效果**：期望的输出、误差范围或系统行为。

注释应直接放在 `TEST(...)` 或 `TEST_F(...)` 宏之后、具体代码之前，格式如下：

```cpp
TEST(Math, WrapNormalizesAngle) {
    // 测试目的：验证 wrap 函数将任意角度映射到 [-π, π] 区间
    // 流程：输入超过 2π 的角度，检查输出是否在预期区间且与原始角度等价
    // 预期效果：wrap(3π) = π，wrap(-3π) = -π
    EXPECT_NEAR(...);
}
```

### 测试要求

对应单元测试 `test_memory_pool.cpp` 需要验证：

- 内存池中各 `Eigen::Map` 的起始地址满足 32 字节对齐。
- `raw_A(k)`、`raw_B(k)` 等返回的裸指针与 Map 数据一致。
- `reset()` 归零后池内数据全为 0，但不重新分配内存。
- 构造后 `offset == total` 断言成立。
