# 系统设计文档

## 1. 问题定义

APAPostProcessor 是一个 **APA（Automated Parking Assist，自动泊车辅助）路径规划后处理器**：
输入上游路径搜索模块（如 Hybrid A*）产出的一条粗糙泊车路径、占据栅格环境与车辆物理参数，
输出一条经过平滑、满足车辆运动学约束、且与环境保持安全裕度的可执行轨迹。

明确边界（不做什么）：

- 不做感知、定位、地图构建：环境以离线的占据栅格（`GridMap`）形式给定。
- 不做上游路径搜索（不实现 Hybrid A* 等前端规划器），只接收其产出的初始 `Path` 作为输入。
- 不做实时闭环控制执行：输出的是离线优化后的轨迹，不负责下发给车辆控制器。
- 按场景配置选择后处理算法，聚焦比较不同后处理算法在同一场景下的表现，
  各算法之间是并列的实现（详见第 4 节模块划分），而非插件式运行时策略。

## 2. 设计思路

整体是一条**分层流水线**：

1. **数据加载**：从 json 配置 + protobuf（`proto/apa_post_process.proto`）反序列化出车辆参数、
   环境栅格与初始路径（`util/data_loader.hpp` + 各数据结构的 `FromProto`）。
2. **环境建模**：占据栅格 `GridMap` → 连续符号距离场 `ESDFMap`（双线性插值 + 梯度），
   为后续碰撞约束/代价提供可微分的距离查询。
3. **车辆几何建模**：`VehicleParams`（物理参数）→ `VehicleFootprintModel`
   （用多个圆近似车辆内外轮廓，按航向角离散化为查找表），把非凸的车身多边形碰撞检测
   转化为多个"点到最近障碍物距离"查询，兼顾精度与求解效率。
4. **路径表示与预处理**：初始路径被组织为 `Path`（有序 `Maneuver` 序列，`Maneuver` 内部是
   同一运动方向下的 `PathPoint` 序列）。`Path::addPoint` 在插入时自动完成：
   过近点去重、超距点线性插值、前进/后退/原地转向的方向推断；曲率估计则延后到
   `finalize()` 中统一批量完成。
5. **NMPC 优化**：核心后处理算法之一，复用 `third_party/StcSQP`（一个与业务无关的通用 SQP/OCP
   数值优化引擎）。业务层只负责"物理语义 → 数值参数"的转换：
   - `PathToOcpConverter` 把 `Path` 转成 `MultiStageOCP` 描述 + 初始猜测轨迹；
   - `ApaEsdfMapAdapter` 把 `ESDFMap` 适配成 StcSQP 的 `EsdfMapInterface`；
   - `vehicle_circle_geometry::ExtractLocalCircleCenters` 把 `VehicleFootprintModel` 的圆心
     转成 StcSQP 碰撞约束所需的局部坐标；
   - `NmpcSolver` 编排整个求解流程，并在求解后执行机动段裁剪（合并 Hybrid A* 产生的冗余换挡）。
6. **可视化/导出**：`Visualizer` 用于调试期绘制路径、车辆轮廓等；结果最终可通过 `Path::toProto`
   导出。针对预处理管线（第 5 步 5 个阶段）自身的排障需求，`Visualizer` 另外提供一个
   面向管线全断面的诊断入口 `plotPipelineDiagnostics`：把此前封装在
   `PreprocessingPipeline::run` 局部变量中、执行完即销毁的各阶段中间产物（B 样条密集配点、
   逐点速度/加速度/转角/转角速度、重采样时间步长、静态走廊松弛量）按需透传出来，以
   2 行 3 列子图统一在同一物理弧长/索引轴上平行对比，替代此前只能靠打印日志或单独写
   一次性脚本排查管线内部数值问题的方式。该能力默认关闭（`enable_debug_output = false`），
   仅在显式开启时填充调试数据，不影响生产路径的内存占用，详见
   [docs/visualizer_for_preprocessing_pipeline.md](visualizer_for_preprocessing_pipeline.md) 完整设计。
   轨迹对比画布的曲率信号带与 `main.cpp` 的曲率统计共用 `src/util/trajectory.h` 中
   `Trajectory::ComputeWindowKappa` 的加宽窗
   几何曲率（κ=Δθ/Δs，半窗 0.1m），并在图上叠加车辆物理上限 ±κ_max 参考线，因此三种算法与
   原始路径的曲率曲线口径一致、可直接判读超限。交付轨迹的 `TrajectoryPoint` 字段层面同样
   统一为该几何口径：`kappa` 由 `Trajectory::finalizeKappa()` 用同一 `Trajectory::ComputeWindowKappa` 填充
   （对外唯一曲率口径），运动学口径 tanδ/L 以独立字段 `kappa_kinematic` 保留、仅供内部
   动力学相关消费；`Path` 内部 `Path::finalize()` 的逐点窄窗估计是内部中间量，分工详见
   [docs/known-limitations.md](known-limitations.md) 的 κ 口径条目。

关键设计取舍：

- **复用通用数值优化引擎而不重复造轮子**：StcSQP 对物理世界"一无所知"，只认识固定维度的矩阵/参数
  向量；所有泊车业务语义都在 `src/core/NMPC/` 里以"适配器"的形式单向注入，避免把业务概念污染进
  通用优化内核。
- **多圆近似代替精确多边形碰撞检测**：用有限个圆到最近障碍物的距离约束/代价近似车身占据区域，
  在数值优化中可微、计算量可控。
- **碰撞约束用软代价而非硬约束**：真实数据的初始猜测可能已经贴着障碍物（甚至瞬时违反安全裕度），
  硬约束会导致 QP 在第 0 次迭代就因不可行而直接求解失败；软代价保证可行域非空，只是违反时支付
  高额代价（详见 `NmpcSolverConfig::esdf_penalty_weight` 注释）。
- **路径的方向切分与曲率完全由 `Path` 自己用几何启发式推导**（纵向投影 + 角度差分法），不依赖
  上游标注，因为上游 Hybrid A* 等前端不保证提供这些信息、且格式可能不统一。
- **"位姿"与"路径点"是两个不同的领域概念，不应该用同一个类型承担**：`Pose` 是任意时刻/任意场景下
  的几何位姿（车辆瞬时位姿、可视化标注等），`PathPoint` 才是"路径规划输出的轨迹点"，多出的曲率
  `kappa` 是 `Path` 对外的派生量而非通用位姿属性。这一区分是 2026-07-06 讨论后确立的重构目标，
  详见第 3 节。
- **碰撞安全裕度已移除，改为纯数值容差**：外圆（Outer Circles）本身已超出车辆矩形轮廓边界，因此全管线统一移除物理安全裕度（原 5cm/8cm），改为仅使用数值容差（`EPSILON_PRECISE = 1e-6`，作为碰撞 margin 默认值生效）兜底浮点误差。详见 [docs/NMPC.md](NMPC.md) 2.1 节 $F_{collision}$ 条目。
- **`third_party/StcSQP` 按第三方依赖对待的原则存在一处显式例外**：第 4 节模块划分表已注明该引擎
  "不计入本仓库业务代码规范"，但 3.5 节所述的一段专项内部工程优化需要直接修改其内部实现以提升
  NMPC 求解性能。这类改动不修改其对外的 `MultiStageOCP`/`SQPSolver` 使用方式，且必须同步更新
  `third_party/StcSQP/design_document.md`/`AGENTS.md`（该框架自身的权威文档），因此按本仓库的
  常规变更流程跟踪、但不改变"StcSQP 内部编码风格由其自身 `AGENTS.md` 治理"这一前提——两边
  文档都要改，不能只登记在一处。
- **去虚拟化方案选 `std::variant` 而非 CRTP**：复核 acados（业界成熟 SQP/OCP 框架）架构后发现，其
  "零开销热循环"依赖的是离线 CasADi 代码生成（把具体问题在生成期固化为专属 C 代码），而非 C++
  模板；其运行时仍保留可配置的 module 类型选择（函数指针分发，与虚函数开销量级相当）。CRTP 要求
  某个位置的具体类型在编译期唯一确定，这与本仓库"运行时任意组合 box/corridor/ESDF 等约束类型、
  比较不同场景表现"的定位（见第 1 节）直接冲突；`Constraint`/`CostTerm` 的具体子类目前是一个很小的
  封闭集合（约束 4 个、代价 3 个），改用 `std::variant` + `std::visit` 能在保留运行时组合能力的同时，
  让编译器对分发出的具体类型函数体做完整内联，收益与 CRTP 同量级但改动面小得多。该方案已实际
  实现并 benchmark，但未观测到可解释的性能收益，最终评估结论为不采纳，详见 [docs/interfaces.md](interfaces.md) 与 [docs/known-limitations.md](known-limitations.md) 对应记录。

## 3. 抽象建模

### 3.1 基础几何类型的层次

```mermaid
classDiagram
    class Position {
        +double x
        +double y
    }
    class Pose {
        +double x
        +double y
        +double theta
    }
    class PathPoint {
        #double kappa_
        #double v_
        #double delta_
        #double a_
        #double delta_dot_
        +hasKappa() bool
        +getKappa() double
        +setKappa(double)
        +hasV()/getV()/setV()
        +hasDelta()/getDelta()/setDelta()
        +hasA()/getA()/setA()
        +hasDeltaDot()/getDeltaDot()/setDeltaDot()
    }
    Pose --|> Position : 概念上更丰富（含朝向），非代码继承
    PathPoint --|> Pose : public 继承
```

- `Position`：二维坐标，用于占据栅格/ESDF 的原点、栅格中心等纯位置场景。
- `Pose`：位置 + 朝向 `theta`，代表"某一时刻的几何位姿"，例如可视化中车辆的瞬时姿态。
  用 `struct` 声明、字段全公开，代表这三个量**必然存在**，**不应该包含任何路径规划语境下
  才有意义的派生量**（如曲率、速度）。
- `PathPoint`：`public` 继承 `Pose`，新增一组**不一定存在**的派生量：
  - `kappa`（有向几何曲率，1/m）：**对外统一的曲率口径**（Δθ/Δs，不随方向
    签名）。`Path` 上由 `Path::finalize()` 的角度差分估计填充（逐点窄窗，
    内部中间量）；**交付轨迹与 `Trajectory(Path)` 补全轨迹**上一律由
    `Trajectory::finalizeKappa()` 用加宽窗 `Trajectory::ComputeWindowKappa` 填充（与绘图层/
    曲率统计同源，全仓库唯一计算点），窗口不足的点保持未设置；
  - `kappa_kinematic`（运动学曲率 tanδ/L，1/m）：仅供内部动力学相关计算与诊断
    消费，有 `delta` 的点由 `Trajectory::finalizeKappa()` 一并填充；与 `kappa`
    的逐点差异即几何-运动学自洽性诊断信号（倒退段还存在方向符号约定差异）；
  - `v`（纵向速度，m/s）、`delta`（前轮转角，rad）：对应 NMPC 优化轨迹的状态量；
  - `a`（纵向加速度，m/s²）、`delta_dot`（前轮转角变化率，rad/s）：对应 NMPC 优化轨迹的
    控制量（每段最后一个点通常没有对应的控制量）。

  这些派生量默认值均为 `std::numeric_limits<double>::quiet_NaN()`（代表"尚未提供"，不用
  `0.0` 兼任哨兵值），且不裸露字段，只能通过 `hasXxx()`/`getXxx()`/`setXxx()` 三件套访问：
  `hasXxx()` 判断是否已设置，`getXxx()` 未设置时抛出 `std::logic_error`（未检查 `has` 就
  `get` 视为调用方逻辑错误）。`PathPoint` 用 `class`（而非 `struct`）声明并把这些字段放在
  `protected`，与 `Pose` 的 `struct` 全公开字段形成对比——用不同的语言机制表达
  "必然存在"与"不一定存在"这两种不同的存在性语义。

  proto 层（`proto/apa_post_process.proto`）中 `Path`/`Maneuver` 携带的点始终只使用
  `apa::post_processor::Pose`（`x`/`y`/`theta`），不新增字段承载这些派生量——它们只在
  C++ 进程内产生和消费，不需要持久化或跨进程传递。`Path::FromProto`/`toProto` 负责在
  `Pose`（proto 反序列化产物）与 `PathPoint`（`Path`/`Maneuver` 的内部存储类型）之间转换。

### 3.2 路径与机动段

- `Maneuver`：同一运动方向（`Direction::FORWARD`/`BACKWARD`/`PIVOT`/`UNKNOWN`）下的
  `PathPoint` 有序序列，是 `Path` 的最小分段单元。
- `Path`：`Maneuver` 的有序序列。对外提供基于"逐点追加"的构造方式（`addPoint`），内部维护：
  - 去重/插值：过近的点忽略，过远的点线性插值补点；
  - 方向推断：基于纵向投影与位移阈值，推断当前点相对上一参考点是前进/后退/原地转向；
  - 曲率估计：基于角度差分法（逐点窄窗，内部点中心差分、段端点单侧差分，
    κ=wrap(Δθ)/Δs）。**计算时机在所有点追加完成后，由 `finalize()` 统一批量完成**
    （而非 `addPoint()` 时增量刷新），避免"草稿曲率/最终曲率"两套状态并存的复杂度；
    `addPoint()` 追加的点在 `finalize()` 之前 `hasKappa() == false`。

### 3.3 环境与车辆几何

- `GridMap`：离散占据栅格（0/1），提供物理坐标 ↔ 栅格索引的双向映射。
- `ESDFMap`：基于 `GridMap` 构建的欧式符号距离场（Felzenszwalb & Huttenlocher 算法），
  对外提供任意物理坐标处的符号距离与梯度（双线性插值），供 NMPC 碰撞约束/代价使用。
- `VehicleParams`：车辆物理参数（长宽轴距、最大转向角等），并派生出最大曲率 `max_kappa`。
- `VehicleFootprintModel`：把车身用内圈（保守近似，供内缩/软代价场景）与外圈
  （完整覆盖车身，供硬碰撞安全裕度场景）两组圆的查找表来近似，按航向角离散采样预先构建，
  运行时对任意 `(x, y, theta)` 做插值即可得到圆心坐标与对应的雅可比。

### 3.4 NMPC 优化领域模型

```mermaid
flowchart LR
    Path -->|PathToOcpConverter| OCP[MultiStageOCP + 初始猜测]
    ESDFMap -->|ApaEsdfMapAdapter| EsdfIface[stc_SQP::EsdfMapInterface]
    VehicleFootprintModel -->|vehicle_circle_geometry| Circles[局部圆心坐标]
    OCP --> Solver[NmpcSolver]
    EsdfIface --> Solver
    Circles --> Solver
    Solver -->|裁剪短机动段| Result[优化后 Trajectory + 分段信息]
```

`NmpcSolver::Result` 携带优化后的状态/控制轨迹、每段步数与方向符号，供调用方按段切回
`Maneuver` 结构（如 `NmpcSolver::ToPath` 的逆向组装）。

### 3.5 StcSQP 框架内部工程优化

对 [docs/NMPC.md](NMPC.md) 第 5 章"C++ 框架底层工程优化指南"逐条核对 `third_party/StcSQP` 实际
代码后发现：RK4 积分精度（5.1 节）、HPIPM 原生软约束（5.3 节）、`linearize()` 的 OMP 并行（5.4 节
上半）均已落地；真正存在的具体缺口是文档未提及、但代码复核中确认的三处，按风险从低到高拆分为
三项独立的优化工作：

| 名称 | 核心内容 | 风险 |
|---|---|---|
| StcSQP 热循环基础设施优化 | 补齐 `stc_SQP_core_lib` 的 `-march=native`；`CostTerm` 新增组合求值接口消除 `CircleFootprintEsdfPenaltyCost` 等重复 ESDF 查询；`assembleQP()`/`assembleCost()` 补齐与 `linearize()` 对称的 OMP 并行 | 低（无对外语义变化） |
| HPIPM IPM 跨迭代热启动 | `HPIPMQPSolver::setWarmStart()` 从空实现改为真正的 IPM warm start，`SQPSolver::solveQP()` 在 Full SQP 循环内跨迭代复用上一次解 | 中（涉及数值收敛行为，需 benchmark 佐证） |
| `Constraint`/`CostTerm` 虚函数多态迁移到 closed-set `std::variant` | 见上方"去虚拟化方案选 `std::variant`"设计取舍 | 高（架构级改动，是否合入以 benchmark 数据为唯一判据） |

三项工作均以 `third_party/StcSQP/bench/bench_performance_profiling.cpp`（**StcSQP 框架自身的
benchmark，与主仓库 `bench/bench_apa_post_processor` 是两套独立的压测目标，不要混淆**）的实测数据
作为"是否达成优化目标"的唯一依据，不预设具体的性能提升百分比指标。详见
[docs/interfaces.md](interfaces.md) 中登记的 StcSQP 框架内部接口变更记录。

### 3.6 NMPC 算法最终重构：接入预处理参考轨迹与四数据集调参收敛

预处理管线与 `third_party/StcSQP` 内部工程优化均已完成，但 `src/core/NMPC/`
（`NmpcSolver`/`PathToOcpConverter`）与 `src/main.cpp` 生产入口至今仍未真正消费预处理管线的产出——
`PathToOcpConverter::convert()` 内部仍自行对每个 Maneuver 重新猜测一条简化的三次多项式速度剖面并由
曲率反推前轮转角，完全没有使用 `SpeedProfilePlanner`/`DifferentialFlatnessSolver` 已经算好的、精度
更高的速度/转角/非均匀时间步长（`delta_t`）；`stc_SQP::StageSegment` 已原生支持的 `dt_array`（非均匀
步长）字段也从未被业务层使用过（详见 [docs/known-limitations.md](known-limitations.md)"`main.cpp`
生产入口尚未接入 `PreprocessingPipeline`"条目）。这是本次重构系列要弥合的核心架构差距。

启动本系列前，对 [docs/NMPC.md](NMPC.md) 第 2~4 节问题定义与数学建模做了一次新的复核，确认此前一次
全局质量校验（碰撞安全裕度统一、静态走廊信赖域约束）修复的问题仍然有效；具体的逐条复核结论已落地
为代码变更，记录于 [docs/interfaces.md](interfaces.md) 的变更记录中，而非在本文件重复展开。

按"先体检现有框架、再接线、再调参、最后收尾"的顺序拆分为四个存在严格前置依赖的阶段：

| 名称 | 核心内容 |
|---|---|
| NMPC 现有实现框架代码质量与架构复核重构 | 不接入预处理管线的纯内部重构：确认 `PathToOcpConverter`/`NmpcSolver` 的职责边界（简化初始猜测 vs 精确 Warm Start 的职责重叠）、为 `NmpcSolver` 补一个接受预装配 OCP/初始猜测的扩展点、核对 cpp-style.md 合规性；行为不变，全量既有测试保持通过 |
| 预处理管线接入 NMPC（Warm Start 重构与失败兜底） | 新增消费 `PreprocessingPipelineResult`（`z_ref`/`delta_t`/`c_matrix`/`d_vector`）的转换路径，通过上一阶段的扩展点接入 `NmpcSolver`；`main.cpp` 切换为 `Path → PreprocessingPipeline → NmpcSolver` 完整链路；实现"NMPC 失败但预处理成功时回退使用预处理轨迹"的兜底 |
| 四数据集调参与自适应间隔重试 | 在四份真实数据集上调参收敛（换挡数/长度/可视化三重判据）；实现"预处理密集采样间隔拉长重试、用完必须恢复默认值（不得污染共享默认配置）"的自适应策略 |
| 端到端验收与收尾 | 系列级端到端回归 + 相关文档收尾 |

四份代表性数据（对应用户"尽量在四个问题中都取得较好表现"的验收诉求）为：
[data/mid_park/data3.json](../data/mid_park/data3.json)、
[data/rub_park/data1.json](../data/rub_park/data1.json)、
[data/rub_park/data7.json](../data/rub_park/data7.json)、
[data/long_park/data6.json](../data/long_park/data6.json)。"较好的表现"用
`main.cpp` 已有的日志（换挡数与总长度前后对比）+ `Visualizer` 生成的路径对比图（`fig/` 目录）
综合判定，具体量化阈值由四数据集调参阶段结合实测结果确定。

模块依赖关系图（第 4 节）已随预处理管线接入 NMPC 完成更新为真实链路：
NMPC 路径的数据流经由 `preprocessing` 摄入 `PreprocessingPipeline` 的输出，再由
`core/NMPC/PreprocessingToOcpConverter` 转换为 `MultiStageOCP` + Warm Start 后交给
`NmpcSolver`。`main.cpp` 生产入口已改为只接入 MINCO_THETA_S 路径（见 3.7 节），不再直接消费
NMPC 链路的任何产出，编译期依赖图中不再保留 `nmpc --> main`/`preprocess --> main` 边，
NMPC 路径继续由 `NMPCPlanningScene`、单元测试与 benchmark 独立调用。

### 3.7 MINCO_THETA_S 分块运动与时间交付

[正式详情文件](../data/minco_theta_s_config.json)选择分块联合求解。原单链 PHR-ALM 作为对照保留。其他算法使用各自路由，默认算法仍由全局配置决定。

```mermaid
flowchart LR
    Path --> P[原路径与可选初值]
    P --> J[全部行驶块联合求解]
    ESDFMap --> J
    J --> R[MINCO 插值重建与整块赋时]
    R --> V[速度根与连续物理界]
    V --> D[停车打轮与换挡]
    D --> G[样本一致性与碰撞复核]
    G --> A[仅在已验证候选中选取]
    A -->|短段重接有预算| J
    A --> Result[Path 与 Trajectory]
```

- [拓扑编排](../src/core/MINCO_THETA_S/theta_route.cpp)先验证保留前端所有方向段的解，融合、几何短接和后端重接分别记录。尝试失败时保持上一个可行解。首末方向受保护，无法表达的 PIVOT 明确拒绝。
- [联合建模](../src/core/MINCO_THETA_S/theta_joint.cpp)在最小跃度插值空间中引入非负的速度基，按块优化里程和航向的增量系数。位置、航向和雅可比跨块累计。保持角时换向左右使用同一边界系数。搜索时外圆距离和偏导使用同一双线性插值。
- [交付时钟](../src/core/MINCO_THETA_S/theta_delivery.cpp)按真实速度根和边界单侧符号确认驻留接缝。对交付曲线执行区间物理复验、整格连续扫掠、外圆、终点及逐对动力学检查。前轮角和角速率在停车时遵守单独声明的能力，位置与航向不变。输出与报告共用这一份轨迹。细节见[数学原理](MINCO_THETA_S.md#timed)。

#### 原单链求解对照

以下为旧实现和开发沿革，适用于未启用 `delivery.enabled` 的配置。

作为与 3.4 节 NMPC 并列的第二条后处理算法路径，`src/core/MINCO_THETA_S/` 面向同一 APA 场景实现一套
完全独立的时空轨迹优化方法：把车辆轨迹参数化在“运动状态空间”（朝向角 $\theta$、弧长 $s$）
而非笛卡尔坐标下，用 MINCO 多项式降维 + PHR-ALM（Powell-Hestenes-Rockafellar 增广拉格朗日）
外层精确收紧终点误差，彻底改造自浙江大学 FAST Lab 的通用差速机器人轨迹优化框架（arXiv:2409.07924），
并针对本仓库的阿克曼自行车模型、齿轮挡位、Hybrid A* 前端重新推导。完整数学原理见
[自行车模型](MINCO_THETA_S.md#bicycle)与[最小跃度插值](MINCO_THETA_S.md#minco)，本节
只做架构层面的领域模型概述。

```mermaid
flowchart LR
    Path -->|MincoThetaSManeuverSegmenter| Init[初始 M 段估计 p_w0/s_m/theta_m/tau_m]
    Init --> Preproc[MincoThetaSPreprocessor 粗优化 Jpre]
    Preproc -->|MincoThetaSTrajectory 初值| Solver[MincoThetaSSolver 内层 L-BFGS]
    ESDFMap -->|MincoThetaSEsdfPenalty| Solver
    VehicleFootprintModel -->|MincoThetaSEsdfPenalty 外圆集合| Solver
    Solver -->|BicycleKinematicsExtractor| Kinematics[v/a/delta/delta_dot 解析]
    Solver -->|外层 lambda/rho 更新| Solver
    Solver --> Melter[机动融化与拓扑修剪]
    Melter -->|复用 TopologyCleaner| Result[优化后 Trajectory]
```

领域模型划分（与 3.4 节 NMPC 一一对照，体现两条算法路径职责边界一致但内部实现完全独立）：

- `MincoThetaSTrajectory`：$\theta_i(t)/s_i(t)$ 多项式段表示，封装 $K(T)c=b$ 装配、块 Thomas
  求解、时间重参数化 $\tau \leftrightarrow T$ 双射以及终点弧长 $s_f$ 的伴随梯度（对应
  [MINCO 插值条件](MINCO_THETA_S.md#minco)）。
- `BicycleKinematicsExtractor`：从 `MincoThetaSTrajectory` 的 $\theta,s$ 各阶导数解析阿克曼状态/控制量
  （$v,a,\delta,\dot\delta$）与对应的防奇异物理约束惩罚（对应 2.2/2.3 节）。
- `MincoThetaSManeuverSegmenter`：复用 `Path`/`Maneuver`，实现换挡打断（宏观段）与空间等距降采样（微观段），
  产出初始 $M$ 段估计（对应 2.1 节）。
- `MincoThetaSEsdfPenalty`：复用 `ESDFMap`/`VehicleFootprintModel` 外圆集合，实现 `margin_safe`/`margin_comf`
  双重松弛罚函数与梯度反传（对应 2.4 节）。
- `MincoThetaSPreprocessor`：两阶段优化流程的第一阶段，松收敛阈值下把初值拉近前端路径（对应 1.2/2.1 节
  “两阶段优化流程”）。
- `MincoThetaSSolver`：与 `NmpcSolver` 并列的求解器编排入口，内层 L-BFGS（复用 `third_party/LBFGSpp`，
  参照 `BSplineSmoother` 的 `operator()(x, grad)` 手写解析梯度范式）+ 外层 PHR-ALM 乘子/惩罚权重
  更新，输出满足终点精度与无碰撞/无奇异要求的解析轨迹（对应 1.4/2.5 节）。
- 机动融化后的拓扑修剪直接复用既有 `util::topology_cleaner`（对应 2.6.3 节红线：“绝不合并方向
  相反的相邻段”，与 NMPC 侧共享同一套判据）。

该路径已全部落地并接入生产后处理器：`PostProcessor::optimizeMincoThetaS()` 把上述组件编排为
`Path → MincoThetaSManeuverSegmenter → MincoThetaSPreprocessor → MincoThetaSSolver → MincoThetaSManeuverMelter` 完整链路，
与既有 NMPC 路径并列、互不影响（运动学配置由 `VehicleParams` 统一派生，碰撞质量门 0.02 m
两条路径共享）。旧单链的四例结果见分阶段回放。
`main.cpp` 生产入口只构造并执行 `MincoThetaSPlanningScene`，用 `Visualizer` 生成 **MINCO_THETA_S 预处理粗优化
轨迹（优化前）与 MINCO_THETA_S 主优化 + 机动融化后轨迹（优化后）** 的对比图：两条轨迹由同一套离散化
工具（`SampleMincoThetaSTrajectory`，
`src/core/MINCO_THETA_S/minco_theta_s_trajectory_sampler.h`）产出，是同一条 θ-s
管线内部真正意义上的"优化前/优化后"对比；`main.cpp` 不再构造或调用 `NMPCPlanningScene`
（NMPC 路径本身保留，仍可经 `NMPCPlanningScene`/`PostProcessor::optimize` 独立调用）。

**收尾与独立化进展（见 [docs/milestones.md](milestones.md)）**：一次代码
复核发现 `MincoThetaSManeuverMelter` 的 `PIVOT` 处理与自行车模型自相矛盾（详见
[docs/known-limitations.md](known-limitations.md) 对应条目与
[自行车运动学](MINCO_THETA_S.md#bicycle)），
该问题已修复；`main.cpp` 此前需要运行一次完整 NMPC 求解才能获取其预处理管线
产出作为对比基线，现已改为直接对比 MINCO_THETA_S 自身"预处理粗优化轨迹"与"主优化+机动
融化后轨迹"（离散化能力从 `MincoThetaSManeuverMelter` 拆出为独立工具 `SampleMincoThetaSTrajectory`），
`main.cpp` 不再依赖 `NMPCPlanningScene`，MINCO_THETA_S 成为真正独立的优化器；
此外已为 `Trajectory::validate()` 补充基于梯形配点残差的运动学可行性校验，与既有
碰撞安全/终点收敛两项校验并列（Δt 过大的换挡停驻补丁步因 O(Δt³) 截断主导而跳过，
标定依据见 [docs/interfaces.md](interfaces.md) 变更记录）；
最后完成四数据集调参：MINCO_THETA_S 采样轨迹补齐时间戳使运动学门对其生效、
运动学门适配换挡尖点低速伪影后，`weight_jerk_s`（1.0→5.0）与 `weight_gear_cusp`
（1000.0→50.0）经 25 组变体扫描标定为新默认值——四数据集全部满足"运动学可行 +
碰撞安全 + 终点收敛"三门，段数 ≤ 既有基线（3/2/2/4 段）、长度全面低于既有基线
（11.77/6.98/13.87/27.80 m）。

**θ–s 离线积分实验。** 旧对照默认使用原始离散化。可选的[共用求值器](../src/core/MINCO_THETA_S/theta_model.h)在相同决策向量上保留两阶段的目标差异。[位置网格](../src/core/MINCO_THETA_S/theta_quadrature.h)支持成对二次速度积分、片内查询和转置反传，地图求导只在 θ–s 外圆罚中选择。原始轨迹记录和正式交付状态保持独立，实验不修改全局路由或停车模型。

**固定方向运动段实验。** [行驶段求解](../src/core/MINCO_THETA_S/theta_leg.h)沿用 θ–s 分片和块消元，复用成对积分及转置投影。逐片求解时可比较原物理罚和局部尺度归一化残差，保留起止位置与 PVA 梯度。[连续物理复验](../src/core/MINCO_THETA_S/theta_motion.h)从速度多项式识别方向事件和停车端共同因子，通过有理 Bernstein 界检查整片极值。逐片实验只评估局部恢复。分块路由复用连续检查器，另行联合优化接点。

### 3.8 iLQR（MS-iLQR + AL）优化领域模型

`PostProcessor::optimizeiLQR()` 接收几何路径，使用多重打靶 iLQR 优化时间轨迹。
模型推导与当前参数见 [iLQR 原理](iLQR.md)，局部反例见[核查记录](iLQR_review.md)。

- **时间网格与车辆模型。** 按路径长度和标称间距 0.06 m 确定区间数 $N$，每次求解期间固定步长 $h=0.1$ s。
  状态为 $[p_x,p_y,\theta,v,a,\delta,\omega]^\top$，控制为纵向跃度与前轮转角加速度 $[j,\eta]^\top$。
  半隐式积分先更新 $a,\omega$ 再更新 $v,\delta$，位移使用中点航向。详见[离散动力学](iLQR.md#vehicle)。
- **内层。** 初始状态可在打靶点注入。回推考虑段间缺陷并用 Box-QP 求前馈和局部反馈。
  普通模式使用稀疏打靶，线搜索用增广代价加缺陷范数罚，步长 $\alpha$ 下保留 $(1-\alpha)d$ 的缺陷。
  虚拟控制默认关闭。[联合模式](iLQR.md#virtual-seed)逐点打靶，将缺陷剩余长度和真实控制一起回推。
  全部适用的代价从首次计算就参与，两个模式共用原评价器。联合模式要求残差清零、固定初态复演与交付时钟上的累计航向检查通过。
- **约束与避障。** AL 外层更新含末点的状态幅值、终点等式及阶段二门控的乘子和罚系数。前轮角在规划时为 AL 残差预留空间。ESDF 另用外圆安全、舒适双余量三次罚。
  外层收敛后仍须进行[交付检查](iLQR.md#delivery)。
- **换向。** 阶段一允许有符号车速跨越原换向点而不变号。后处理按速度滞回恢复方向，识别短段。
  阶段二重建参考，增加段内方向、接缝零速和驻留窗速度限制。候选按转向与换挡并行的时间预算拉伸接缝窗口。
  交付层比较整体伸缩和局部变速方案，按实际时钟复验状态、一阶和二阶差分，含末点与停驻。低速窗允许移动，详见[阶段二与重定时](iLQR.md#seams)。

- **可选精修。** `dual_candidate_select=true` 时，在首遍通过检查的级别执行一次[同网格热启动](iLQR.md#refinement)。局部弦线只改变位置参考，保留原有动力学、完整代价和换向门控。仅当重定时后长度缩短、段数与时长不增、两类控制平方积分均不增，且近障及整格检查通过时才替换原解。

下图展示一次求解尝试。当前[路由配置](../data/ilqr_config.json)允许在阶段一跟踪权重降至下限时先验收阶段一候选。
若该候选未通过，继续尝试阶段二。启用短接且整次尝试失败时，入口会关闭短接，用原路径重试一次。

```mermaid
flowchart TD
    A["输入路径与可选 RS 短接"] --> B["重采样、构造初值和打靶节点"]
    B --> C["阶段一求解、方向恢复与短段检查"]
    C -->|未收敛或检出 PIVOT| F["本次尝试失败"]
    C -->|其余情况| P{"可优先验收阶段一且已通过？"}
    P -->|是| D["交付阶段一候选"]
    P -->|否| S["尝试阶段二门控精化"]
    S -->|收敛且重定时后通过| O["交付阶段二候选"]
    S -->|不可用或未通过| V{"阶段一候选重定时后通过？"}
    V -->|是| D
    V -->|否| F
    D --> R{"开启额外精修？"}
    O --> R
    R -->|否| B0["保留首遍"]
    R -->|是| H["同级热启动并重新验收"]
    H -->|未通过或不占优| B0
    H -->|通过且占优| B1["替换同级输出"]
```

两级成功分别记录来源。启用精修且首遍完全失败时保留一次慢退火冷启动救援。所有尝试均不可用时对外返回失败，回退路径不计为优化成功。
历史实验与已知边界保留在[已知限制](known-limitations.md)中。

### 3.9 MINCO_XY（x-y 微分平坦，Dftpav）优化领域模型（第四条算法路径，已接入）

默认配置运行 `minco_xy_spatial`，允许并行停车打轮。以下为 `minco_xy` 路由保留的[时间域基线](MINCO_XY_baseline.md)。以车辆后轴中心为平坦输出，
每个 maneuver 单独进行 MINCO 消元，换挡位置与方向在同一次 L-BFGS 中联合求解。
静态避障使用 ESDF、车辆外圆和 safe/comfort 双重罚。未引入动态障碍和走廊凸分解。
首末和换挡蠕行只保护指定端点。带转角换挡时由边界曲率派生加速度，停驻时保持转角。
现有[接口](interfaces.md)和[历史记录](milestones.md)中的旧设计节号对应时间域版本。

```mermaid
flowchart LR
    Path --> Segment[方向切分与分片]
    Segment --> Solver[多段时间域 MINCO 联合优化]
    ESDF[外圆与 ESDF] --> Solver
    Solver --> Melt[修剪与局部拼接]
    Melt --> Dwell[换挡斜坡与停驻]
    Dwell --> Retime[交付重定时]
    Retime --> Gate[独立交付门]
    Gate --> Result[轨迹或失败诊断]
```

**空间路线**　可选的 minco_xy_spatial 从 SpatialPlanningScene 经 PostProcessor::optimizeSpatial 调用 SpatialPlanner::plan。正式程序与回放工具共用场景工厂及报告格式。[多段设计](MINCO_XY.md)将曲线参数和真实时间分开。
同一换挡点共享后轴位置和车头航向，分别验证保持转角与停车打轮。用弧长域速度平方
规划处理首末停车和相邻短段。单段无换挡也应可交付。短段删除须经过重接和复验，
现有求解器与接口签名保持不变。使用[独立场景集](../scenarios/minco_xy/README.md)
区分输入分段、优化收敛、样本可执行性和拓扑意图。

## 4. 模块划分

| 模块 | 路径 | 职责 |
|---|---|---|
| 基础工具层 | `src/util/` | `Position`/`Pose`/`PathPoint`/`Maneuver`/`Path` 等核心数据结构，`Logger`、`DataLoader`、`Visualizer`、`Trajectory`（含交付曲率填充 `finalizeKappa` 与加宽窗几何曲率函数 `Trajectory::SplitDirectionSpans`/`Trajectory::ComputeWindowKappa`，轨迹对比画布与日志统计共用）、常量定义 |
| 环境表示 | `src/spatial/` | `GridMap`（占据栅格）、`ESDFMap`（符号距离场）；`sfc_corridor.h/.cpp` 当前为空文件，是规划中的安全飞行走廊（Safe Flight Corridor）模块，**尚未实现** |
| 车辆几何 | `src/vehicle/` | `VehicleParams`（物理参数）、`VehicleFootprintModel`（多圆近似车身占据） |
| 后处理算法核心 | `src/core/` | 承载具体后处理算法实现；`obb_inflator.h/.cpp` 当前为空文件，是规划中的 OBB（有向包围盒）膨胀算法模块，**尚未实现** |
| NMPC 子模块 | `src/core/NMPC/` | `ApaEsdfMapAdapter`（ESDF 适配器）、`vehicle_circle_geometry`（圆心几何提取）、`PathToOcpConverter`（Path→OCP 转换）、`PreprocessingToOcpConverter`（预处理管线输出 → OCP + Warm Start）、`NmpcSolver`（求解编排 + 机动段裁剪）、`ThetaTrustRegionConstraint`（信赖域约束）、`StaticCorridorLinearConstraint`（静态走廊线性不等式约束），基于 `third_party/StcSQP` 实现 |
| 预处理管线 | `src/preprocessing/` | NMPC 预处理管线：分 5 个独立阶段类（`BSplineSmoother`/`SpeedProfilePlanner`/`DifferentialFlatnessSolver`/`AdaptiveResampler`/`StaticCorridorBuilder`）+ 1 个组装类（`PreprocessingPipeline`），对应 [docs/NMPC.md](NMPC.md) 第 3 节，把 Hybrid A* 粗糙路径转换为动力学平滑、拓扑安全的 Warm Start；各阶段均已落地 |
| MINCO_THETA_S 子模块 | `src/core/MINCO_THETA_S/` | 与 `NMPC` 子模块并列的第二条后处理算法路径（已落地并接入 `PostProcessor::optimizeMincoThetaS`）：`MincoThetaSTrajectory`（多项式轨迹与 $K(T)$ 求解）、`BlockTridiagonalSolver`（块 Thomas 求解器）、`BicycleKinematicsExtractor`（阿克曼状态解析）、`MincoThetaSManeuverSegmenter`（前端解析与分段）、`MincoThetaSEsdfPenalty`（双重安全惩罚）、`MincoThetaSPreprocessor`（预处理粗优化）、`MincoThetaSSolver`（PHR-ALM 主求解器）、`SampleMincoThetaSTrajectory`（θ-s 轨迹离散化工具）、`MincoThetaSManeuverMelter`（机动融化与拓扑修剪），详见 3.7 节与 [docs/MINCO_THETA_S.md](MINCO_THETA_S.md) |
| iLQR 子模块 | `src/core/iLQR/` | 与 NMPC/MINCO_THETA_S 并列的第三条后处理算法路径（已接入 `PostProcessor::optimizeiLQR`）：`iLQRReferenceBuilder`（预处理/参考构建）、`BicycleDynamics`（七维自行车动力学与解析雅可比）、`BoxQpSolver`（投影牛顿）、`iLQRCostEvaluator`/`iLQREsdfConstraint`（代价/约束求值层）、`MsIlqrSolver`（内层）、`AlOuterLoop`/`ApaILQRSolver`（AL 外层与求解编排）、`iLQRPostStage`（后处理与门控精化），详见 3.8 节与 [docs/iLQR.md](iLQR.md) |
| MINCO_XY 时间域子模块 | `src/core/MINCO_XY/` | 与 NMPC/MINCO_THETA_S/iLQR 并列的第四条后处理算法路径（**已全部落地并接入** `PostProcessor::optimizeMincoXy`：轨迹表示层 `MincoXyTrajectory`、可行性罚 `MincoXyFeasibilityPenalty`、前端解析 `MincoXyManeuverSegmenter`、`MincoXyConfig`、ESDF 双标准罚 `MincoXyEsdfPenalty`、L-BFGS 编排 `MincoXySolver`、机动融化与停驻重定时 `MincoXyManeuverMelter` 与稠密交付门 `MincoXyDeliveryGate`；开发计划见 [docs/milestones.md](milestones.md)）：`MincoXyTrajectory`（x-y 分片多项式与 $M_i(T_i)c_i=b_i$ 消元，复用 `BlockTridiagonalSolver`）、`MincoXyFeasibilityPenalty`（$v/a_t/a_n/\kappa/\dot\delta$ 可行性罚）、`MincoXyManeuverSegmenter`（前端解析与分片初值）、`MincoXyEsdfPenalty`（ESDF safe/comfort 双重罚）、`MincoXySolver`（L-BFGS 编排）、`MincoXyManeuverMelter`（机动融化、拓扑修剪与换挡停驻重定时）、`MincoXyDeliveryGate`（交付轨迹的稠密独立复验），详见 3.9 节与 [docs/MINCO_XY.md](MINCO_XY.md) |
| MINCO_XY 空间曲线 | [src/core/MINCO_XY/spatial/](../src/core/MINCO_XY/spatial/spatial_curve.h) | 单挡位五次分片插值、空间导数、弧长和正则性及转角区间检查。复用块三对角分解，供空间候选和独立验证使用。 |
| MINCO_XY 联合几何优化 | [spatial_optimizer.h](../src/core/MINCO_XY/spatial/spatial_optimizer.h) | 同挡位恢复观测、保持或分离两侧转角，各段块消元与转置伴随，L-BFGS 回溯接受后独立区间验证。交付已验证的多项式或原始解析弧，按段内弧长查询。正式候选与消融工具复用几何实现。 |
| MINCO_XY 固定几何时间轴 | [spatial_timing.h](../src/core/MINCO_XY/spatial/spatial_timing.h) | 复核选中几何，按整区间曲率与转角空间导数上界规划速度平方。以弧长反演运动，拼入可并行或串行的换挡和停车打轮，再由独立脚本复验最终样本。已接入可选空间路由。 |
| MINCO_XY 静态避障与拓扑 | [spatial_topology.h](../src/core/MINCO_XY/spatial/spatial_topology.h) | ESDF 外圆代价及共享变量伴随、曲率与矩形分离轴约束修复、连续扫掠证明。按原始段号传播保护要求，逐一重建拓扑并赋时，复核样本后择优。正式候选和内部实验共用该入口。 |
| 场景组装 | `src/scene/` | PlanningScene::LoadFromFile 按详情文件的 algorithm 分派五条路线。新增 [SpatialPlanningScene](../src/scene/spatial_planning_scene.h)，严格校验车辆、地图、位姿、能力、预算和场景约束。复用工厂的外圆模型，交付 PostProcessorResult 中的统一轨迹、连续时间轴及候选诊断。其余路由的配置保持原有语义。 |
| 通用 SQP/OCP 引擎（第三方） | `third_party/StcSQP/` | vendored 的通用数值优化框架，对物理世界无感知，通过固定维度参数向量与业务层交互；按第三方依赖对待，不计入本仓库业务代码规范（该框架自身的编码风格由 `third_party/StcSQP/AGENTS.md`/`design_document.md` 治理）；3.5 节所述的一段内部工程优化是本仓库主动发起、对其内部实现的性能优化，改动需同步更新该框架自身文档 |
| 测试 | `test/` | 单元测试，命名 `*.t.cpp` |
| 压测 | `bench/` | 性能压测，命名 `bench_*.cpp`，入口 `bench/main.bench.cpp` |

模块依赖关系：

```mermaid
flowchart TB
    util[util: Position/Pose/PathPoint/Maneuver/Path] --> spatial[spatial: GridMap/ESDFMap]
    util --> vehicle[vehicle: VehicleParams/VehicleFootprintModel]
    spatial --> preprocess[preprocessing: BSplineSmoother/SpeedProfilePlanner/DifferentialFlatnessSolver/AdaptiveResampler/StaticCorridorBuilder/PreprocessingPipeline]
    vehicle --> preprocess
    util --> preprocess
    preprocess --> nmpc[core/NMPC]
    spatial --> nmpc
    vehicle --> nmpc
    util --> nmpc
    nmpc --> stcsqp[third_party/StcSQP]
    spatial --> minco_theta_s[core/MINCO_THETA_S]
    vehicle --> minco_theta_s
    util --> minco_theta_s
    spatial --> ilqr[core/iLQR]
    vehicle --> ilqr
    util --> ilqr
    spatial --> minco_xy[core/MINCO_XY]
    vehicle --> minco_xy
    util --> minco_xy
    minco_theta_s --> scene[scene: PlanningScene 及其五种场景实现]
    ilqr --> scene
    minco_xy --> scene
    nmpc --> scene
    scene --> main[main.cpp]
    util --> main
    spatial --> main
    vehicle --> main
```

`scene --> main` 边为编译期直接依赖：`main.cpp` 只包含 `MincoThetaSPlanningScene`
（`minco_theta_s_planning_scene.h`）与 `util` 头文件，经场景层接入 MINCO_THETA_S 路径；`minco_theta_s --> scene`/
`nmpc --> scene` 为场景层对两条算法路径的并列依赖（`planning_scene.h` →
`post_processor.h` → MINCO_THETA_S/NMPC 头文件）。`main.cpp` 不再直接调用 NMPC 链路，
`nmpc --> main`/`preprocess --> main`/`minco_theta_s --> main` 边已随 `main.cpp` 去除 NMPC 依赖的改造移除；
NMPC 路径继续由 `NMPCPlanningScene`、单元测试与 benchmark 独立调用。

`preprocessing_pipeline` 内部 5 个阶段严格按 [docs/NMPC.md](NMPC.md) 第 3.1~3.5 节顺序单向依赖，最终由组装阶段的 `PreprocessingPipeline` 编排：

```mermaid
flowchart LR
    B1["3.1 BSplineSmoother"] --> B2["3.2 SpeedProfilePlanner"]
    B2 --> B3["3.3 DifferentialFlatnessSolver"]
    B1 --> B3
    B3 --> B4["3.4 AdaptiveResampler"]
    B1 --> B4
    B4 --> B5["3.5 StaticCorridorBuilder"]
    B1 --> B5
    B5 --> Assembly["PreprocessingPipeline<br/>(组装阶段)"]
    B2 --> Assembly
    B3 --> Assembly
    B4 --> Assembly
```

## 5. 核心接口契约

详见 [docs/interfaces.md](interfaces.md)（本节只做概述性索引，具体签名以该文件链接的头文件为唯一真值，不在此重复代码）。

## 变更记录

| 日期 | 变更内容 |
|---|---|
| 2026-07-06 | 首次补全全系统架构文档；确立 `Pose`（纯位姿）与 `PathPoint`（`Pose` + 曲率）的职责拆分设计，替代此前 `Pose` 直接承载 `kappa` 的耦合方案 |
| 2026-07-06 | `PathPoint` 设计细化：新增 `v`/`delta`/`a`/`delta_dot` 四个 NMPC 状态/控制派生量（默认 NaN，`has/get/set` 三件套访问）；确认 proto 层不携带这些派生量；`Path` 的曲率计算时机从 `addPoint()` 增量刷新改为 `finalize()` 统一批量计算 |
| 2026-07-06 | 新增"预处理管线"规划：`src/preprocessing/` 模块划分（5 个独立阶段 + 1 个组装阶段），对应 [docs/NMPC.md](NMPC.md) 第 3 节；新增模块依赖流程图 |
| 2026-07-07 | 复核 `docs/NMPC.md` 第 3 节数学原理，发现碰撞安全裕度跨阶段数值不自洽（3.1 节 5cm vs 3.5/4.3 节 8cm）与静态走廊线性化缺少信赖域约束两项问题；已在 `docs/NMPC.md` 补充统一符号与 $\Delta\theta$ 信赖域推导 |
| 2026-07-07 | 新增"预处理管线可视化诊断"设计：`Visualizer` 扩展 `plotPipelineDiagnostics` 入口，2x3 子图统一排障预处理管线 5 个阶段的中间产物；`PreprocessingPipelineConfig`/`PreprocessingPipelineResult` 新增调试数据透传开关；完整设计见 [docs/visualizer_for_preprocessing_pipeline.md](visualizer_for_preprocessing_pipeline.md) |
| 2026-07-09 | benchmark 排查确认预处理管线耗时大头在 `BSplineSmoother`（第 5 节"预处理管线"模块）：落地文档 5.5 节已设计但未落地的密集配点 OMP 并行化，并对 L-BFGS 收敛参数（`lbfgs_max_iterations`/`lbfgs_max_linesearch`）按调参-验证-回滚流程做安全范围内的收紧探索；纯内部实现优化，不改变 `BSplineSmoother`/`BSplineSmootherConfig` 对外签名 |
| 2026-07-09 | 启动"NMPC 算法最终重构"系列：新增第 3.6 节（框架审查重构→预处理管线接入 NMPC→四数据集调参与自适应间隔重试→端到端验收收尾），弥合"预处理管线已完成但 `main.cpp`/`NmpcSolver` 从未真正消费其输出"的架构差距 |
| 2026-07-09 | 完成 `src/core/NMPC/` 框架审查与解耦重构：`PathToOcpConverter` 拆分为 `computeSegmentProfiles()`/`generateInitialGuess()`/`buildOcp()`，`NmpcSolver` 新增 `optimize(MultiStageOCP, Trajectory, ESDFMap)` 扩展点；非均匀 `delta_t` 已预留 `SegmentProfile::dt_array`/`StageSegment::dt_array` 但未接入，留给后续接线 |
| 2026-07-19 | 新增第二条后处理算法路径规划：3.7 节 MINCO_THETA_S/MINCO/PHR-ALM 优化领域模型（与 3.4 节 NMPC 并列，彻底改造自 arXiv:2409.07924）；第 4 节模块划分表新增 `src/core/MINCO_THETA_S/` 行；具体 Milestone 拆分见 [docs/milestones.md](milestones.md)，接口规划见 [docs/interfaces.md](interfaces.md) |
| 2026-07-21 | MINCO_THETA_S 路径全部落地并接入 `PostProcessor`：3.7 节标题移除"规划中"标记、收尾段落更新为真实链路（`PostProcessor::optimizeMincoThetaS` 编排五大组件，与 NMPC 路径并列互不干扰，`main.cpp` 生产入口行为不变）；第 4 节模块划分表 `src/core/MINCO_THETA_S/` 行更新为已实现组件清单；模块依赖图新增 `core/MINCO_THETA_S` 节点与 `minco_theta_s --> main` 传递依赖边；四数据集验收对比见 [docs/MINCO_THETA_S.md](MINCO_THETA_S.md) 第三章 |
| 2026-07-21 | `main.cpp` 生产入口接入 MINCO_THETA_S 路径：新增 `MincoThetaSPlanningScene`（效仿 `NMPCPlanningScene`），main 同时执行两条路径并生成三条轨迹对比图；第 4 节模块划分表"场景组装"行更新为 `PlanningScene` 基类 + 两个并列场景实现（顺带修正该行"空文件尚未实现"的过期描述）；3.7 节收尾段落同步更新 |
| 2026-07-21 | `main.cpp` 对比图内容调整：只绘制预处理轨迹与 MINCO_THETA_S 优化轨迹两条，NMPC 优化结果不再纳入横向对比（NMPC 场景仅为产出预处理轨迹保留）；3.7 节收尾段落同步 |
| 2026-07-22 | 一次代码复核发现 `MincoThetaSManeuverMelter` 的 `PIVOT` 处理与自行车模型自相矛盾，立项"收尾与独立化"系列改造（PIVOT 修复→`main.cpp` 改为对比 MINCO_THETA_S 自身预处理/优化后轨迹并去除对 NMPC 的依赖→`Trajectory::validate()` 新增运动学可行性校验→四数据集调参）；3.7 节收尾段落新增规划说明，接口层面的计划变更登记见 [docs/interfaces.md](interfaces.md)，PIVOT 问题分析见 [docs/known-limitations.md](known-limitations.md) 与 [docs/MINCO_THETA_S.md](MINCO_THETA_S.md) 3.4 节 |
| 2026-07-22 | `main.cpp` 移除对 `NMPCPlanningScene` 的依赖：离散化能力从 `MincoThetaSManeuverMelter` 拆出为独立纯函数工具 `SampleMincoThetaSTrajectory`（新增 `src/core/MINCO_THETA_S/minco_theta_s_trajectory_sampler.h/.cpp`），`PostProcessorResult` 新增 `minco_theta_s_preprocessed_traj` 字段、`MincoThetaSPlanningScene` 新增 `mincoThetaSPreprocessedTraj()` 访问器；对比图改为 MINCO_THETA_S 自身"预处理粗优化轨迹（优化前） vs 主优化+机动融化后轨迹（优化后）"；3.7 节收尾段落与规划进展、3.6 节依赖说明、第 4 节模块划分表（MINCO_THETA_S 行新增离散化工具）与模块依赖图（新增 `scene` 节点，移除 `nmpc --> main`/`preprocess --> main`/`minco_theta_s --> main` 边）同步更新 |
| 2026-07-22 | `Trajectory::validate()` 新增第三门"运动学可行性"校验（梯形配点残差，详见 [docs/interfaces.md](interfaces.md) 变更记录的标定依据）；前置修复：`NmpcSolver::ToPath`/`PostProcessor::runSingleAttempt` 对状态增广结果的 `a`/`delta_dot` 回填张冠李戴（误从控制序列取 jerk/转向角加速度）按状态维度分支修正，`VehicleFootprintModel` 新增 `getWheelbase()` 只读访问器 |
| 2026-07-22 | 四数据集调参完成：MINCO_THETA_S 采样轨迹补齐时间戳（运动学门对 MINCO_THETA_S 产出生效的前置）、运动学门新增低速跳过适配换挡尖点伪影、`MincoThetaSConfig::weight_jerk_s`（1.0→5.0）与 `weight_gear_cusp`（1000.0→50.0）默认值标定，四数据集全部满足三门合法性且段数/长度全面优于既有基线；新增 `tool/tune_minco_theta_s.cpp` 调参驱动工具与 `apa_tune_minco_theta_s` 构建目标，[docs/MINCO_THETA_S.md](MINCO_THETA_S.md) 第四章验收总表同步更新（新增"运动学可行"列） |
| 2026-07-28 | 新增第三条后处理算法路径规划：3.8 节 iLQR（MS-iLQR + AL）优化领域模型（与 3.4 节 NMPC、3.7 节 MINCO_THETA_S 并列，理论与工程约定见 [docs/iLQR.md](iLQR.md)）；第 4 节模块划分表新增 `src/core/iLQR/` 行、模块依赖图新增 `core/iLQR` 节点；Milestone 拆分（开发计划）见 [docs/milestones.md](milestones.md)，接口规划见 [docs/interfaces.md](interfaces.md) |
| 2026-07-30 | iLQR 路径启动「效果攻坚」系列：3.8 节标题从「端到端调参进行中」改为「效果攻坚进行中」，新增「当前效果状态与攻坚方向」段落（四数据集 2 收敛 + 2 回退，关键判断是「回退不等于数值优化失败」——`data1` 阶段一干净收敛却因阶段二未收敛被整体丢弃），三阶段流程图新增分级降级出口分支；第 4 节模块划分表 `src/core/iLQR/` 行同步。先审计并重构后处理与通过性校验口径（修剪判据 Δδ/Δθ 量纲错配、剔除阈值与网格量纲不匹配、MINCO_THETA_S 3 项 vs iLQR 12 项的校验不对称、`maneuver_count` 逻辑倒挂、缺分级降级）；再在正确口径上做四层方案与参数优化。接口层面的计划变更登记见 [docs/interfaces.md](interfaces.md) |
| 2026-09-23 | 新增第四条后处理算法路径规划：3.9 节 MINCO_XY（x-y 微分平坦，Dftpav，arXiv:2208.13160）优化领域模型（与 3.4 节 NMPC、3.7 节 MINCO_THETA_S、3.8 节 iLQR 并列，设计契约见 [docs/MINCO_XY.md](MINCO_XY.md)）；立项前已确认三项前置：底层依赖全部就位（LBFGSpp/BlockTridiagonalSolver/Eigen3，无新第三方依赖）、蠕行法可解决换挡奇异（数值刚性边界见 MINCO_XY.md 2.3 节）、机动融化机制可迁移但存在三处本质差异（MINCO_XY.md 第 3 节）。三处人工裁剪裁决：碰撞检测不走论文走廊方案、复用 ESDF + 外圆 + safe/comfort 双标准（与既有路径同口径）；不实现动态避障；换挡奇异用蠕行法。第 4 节模块划分表新增 `src/core/MINCO_XY/` 行、模块依赖图新增 `minco_xy` 节点；Milestone 拆分（历史规划，末轮为四数据集系统调参与默认值定稿，含蠕行速度 $\bar v$ 定稿）见 [docs/milestones.md](milestones.md)，接口规划见 [docs/interfaces.md](interfaces.md) |
| 2026-09-23 | MINCO_XY 第二轮设计复核收口：① 换挡过渡（停驻）契约落地——求解层理想化 cusp 的速度跳变 $2\bar v$ 不是可执行瞬间，交付轨迹在每个换挡点插入停驻窗口（减速至 0、停驻 $T_{shift}$、加速回 $\bar v$，只重定时不改空间），下游接口无跳变，验收覆盖窗口内部（MINCO_XY.md 2.7 节）；② 转向速率约束补齐——论文只限转角幅值，本路径按 $\dot\delta=L\dot\kappa/(1+(L\kappa)^2)\le$ `VehicleParams::max_steer_rate` 同时进入优化罚与交付门（$\dot\delta$ 与 $\dot\kappa$ 非同一上限，MINCO_XY.md 2.6 节），可行性约束集扩为 $\{v,a_t,a_n,\kappa,\dot\delta\}$；③ `docs/milestones/` 纳入版本控制（`.gitignore` 移除 `milestones/` 忽略规则），历史任务书与评审记录随仓库提交；④ $\bar v$ 采纳规则修正——机制先行参数豁免"至少一项实质改善"，机制性收益（梯度量级/迭代数/条件数/时长健康）即可作为采纳依据；⑤ 与 MINCO_THETA_S 的比较基线口径锁定（同一 `outer_row_num=2` 碰撞模型、固定命令、验收时本机重跑，不引用历史数字）；⑥ 3.9 节数据流图同步"修剪 → 局部拼接 → 换挡停驻 → 稠密复验"完整链路 |
| 2026-09-23 | MINCO_XY 第三轮设计复核收口：① 停驻窗口状态构造定义——停驻段（$v\equiv0$，微分平坦无定义处）的 $\theta/\delta/\dot\delta$ 按两侧极限构造：$\theta$ 恒为 cusp 共享航向（跳变条件 + 方向反转使两侧解析一致）、$\delta\equiv0$（换挡约束 $\ddot\sigma=0\Rightarrow\kappa=0$）、$\dot\delta\equiv0$；斜坡段按所在侧多项式取值；"只重定时、不改空间轨迹"边界明确为空间位置逐点不变 + 构造值不新增空间自由度（MINCO_XY.md 2.7 节）；② 转向速率判定统一为绝对值对称门 $|\dot\delta|\le$ `VehicleParams::max_steer_rate`，$\dot\kappa$ 公式补回方向签名 $\eta$，前进/倒车段均须被 FD 对拍与交付测试覆盖（MINCO_XY.md 2.6 节）；③ $T_{shift}$ 明列入历史开发轮次默认值扫描（机制先行参数：候选 $\{0.3,0.5,1.0\}$ s，单侧判据取满足执行器时间下限与窗口门的最小值）；④ 3.9 节数据流图 `MincoXyFeasibilityPenalty` 标签补齐 $\dot\delta$ |
| 2026-09-24 | MINCO_XY 第四轮设计复核收口：① 换挡停驻重定时落成可实现算法——斜坡空间范围由标量定点迭代确定（$\rho\leftarrow v_{orig}(s^g\mp\rho)^2/(2a_{ramp})$，边界速度与原多项式严格连续），时间律为匀减速斜坡 → 停驻 $T_{shift}$ → 匀加速斜坡；速度全接口连续为硬要求，加速度分段常值、接口跳变明确接受（"刹车保持"语义，窗口内不声称保持 min-jerk）；$v/a/\theta/\delta/\dot\delta$ 一律按重定时映射重算（$\dot\delta=(d\delta/ds)\cdot v_{new}$ 链式法则，停驻段为构造值），禁止沿用原多项式时间导数——堵住"位置/航向通过但速度/加速度/转向速率实际超限"的假通过；失败语义：定点不收敛或斜坡空间不足（相邻换挡过近）经加速度上限重试仍不可行 → 显式失败 + 结构化诊断并记录为修剪阈值调参证据（MINCO_XY.md 2.7 节）；② `MincoXyConfig` 规划补入 $T_{shift}$ 与 `shift_ramp_accel`（004 标定初值、005 定稿），避免冻结接口时遗漏换挡停驻契约的配置组成 |
| 2026-09-24 | MINCO_XY 第五轮设计复核收口：① 斜坡空间范围由定点迭代改为**有界区间根求解**——$h(\rho)=2a_{ramp}\rho-v_{orig}^2=0$（$h(0^+)=-\bar v^2<0$），扫描变号成区间 + 二分/Brent、取最小根、残差容差、可行上界；区间内无根时先以加速度上限重试、仍无根才显式失败，消除定点迭代"不收敛"对可行窗口的误判路径；明确 $v_{orig}\equiv\lVert\dot\sigma\rVert$ 为非负速率（方向由 $\eta$ 另行处理），斜坡时长非负恒成立（MINCO_XY.md 2.7 节）；② `shift_ramp_accel` 补入历史开发轮次默认值扫描（机制先行参数，单侧判据取"全部停驻窗口区间根存在且斜坡空间可行"的最小值，与 $T_{shift}$ 联合验收）；③ 停驻时长口径修正——$T_{shift}$ 记为停驻开销，总时长增量 $\Delta T=T_{shift}+(t^{new}_{ramps}-t^{old}_{ramps})$ 分开记录 |
| 2026-09-24 | MINCO_XY 第六轮设计复核收口：① 根判定口径修正为**可括根**——变号扫描只能成区间括根，相切的不变号根与窄于扫描分辨率的正值区间根被刻意排除（边界连续在测不准区间成立的刀刃窗口不可交付）；失败语义改为"可行区间内无可括根"，不表述为数学无根（MINCO_XY.md 2.7 节）；② 斜坡加速度上限按方向分离——减速斜坡 $\le\lvert max\_decel\rvert$、加速斜坡 $\le max\_accel$，统一幅值按 $\min(max\_accel,\lvert max\_decel\rvert)$ 保守校验，前进/倒车停驻窗口测试均钉住；③ $t^{old}_{ramps}$ 取值规则补齐——沿原轨迹自身时间参数化反查两弧长边界点的时刻取差（跨片按片时长累加；区间内不得含其它换挡点；弧长非单调时取首次通过时刻并注明），停驻开销与总时长增量分开记录 |
| 2026-09-24 | MINCO_XY 第七轮设计复核收口：① 斜坡加速度验收改为方向相对形式——减速斜坡 $\eta\,a_t\in[max\_decel,\,0]$、加速斜坡 $\eta\,a_t\in[0,\,max\_accel]$（$a_t$ 为交付轨迹带符号纵向加速度，与既有 `TimeProfileConfig` 口径一致；倒车时制动对应 $a_t>0$），并明确斜坡幅值 $a_{ramp}$ 与带符号 $a_t$ 的区分；② 连续性措辞统一为"在指定数值容差内连续"（$v$ 用 $\epsilon_v$、$\theta/\delta$ 用角度容差），004 验收引用同一容差；③ 扫描采样点恰好命中根时按端点根接受（$\lvert h(\rho_k)\rvert\le\epsilon_h$，再按既定容差验根），严格"两端异号"检测不得据此误判无可括根 |
| 2026-09-24 | MINCO_XY 第八轮设计复核收口：① 斜坡段转向角公式明确曲率口径——$\delta=\arctan(L\kappa_{path})$，$\kappa_{path}=\eta\,\kappa_{geom}$ 为带转向方向符号的路径几何曲率（对前进/倒车遍历同一几何路径不变——**该"不变"论断经第九轮复核证伪**，正确口径见下一条 2026-09-24 第九轮条目），消除倒车段转向角/转向速率符号歧义；② 交付速度门改为幅值门 $\lvert v\rvert\le v_{max}$（与 $\mathcal{G}_v$ 同一阈值来源；倒车带符号速度为负，单侧比较会漏检），窗口内部速率用非负速率 $v_\ell$、与交付轨迹带符号 $v$ 字段 $=\eta\,v_\ell$ 区分命名；③ 端点根验根规则补齐——采样节点命中根须同时满足 $\lvert h(\rho_k)\rvert\le\epsilon_h$ 且局部斜率 $\lvert h'\rvert\ge h'_{min}=\epsilon_h/\tau_\rho$ 才接受，位置不确定度上界 $\epsilon_h/\lvert h'\rvert$、速度连续性按 $\epsilon_v$ 直接求值验证，近切触形态不接受 |
| 2026-09-24 | MINCO_XY 第九轮设计复核收口：① **纠正第八轮"转向角对前进/倒车遍历同一几何路径不变"的错误论断**——转向角符号同时取决于挡位 $\eta$ 与空间遍历方向：同一左弯圆弧，前进通过 $\kappa=+1/R$；倒车沿同空间方向通过 $\kappa=-1/R$（倒车跟随左弯须向右打轮）；倒车沿反空间方向通过（换挡真实情形）$\kappa=+1/R$ 与前进同号。曲率口径锁定为**有向运动曲率** $\kappa=d\theta/ds_{motion}$（论文式 1f，与本仓库"运动方向签名曲率" $\sigma\cdot\kappa_{geom}$ 同一量），由所在 maneuver 自身时间参数化求值，不是与遍历方向无关的纯几何量（MINCO_XY.md 2.7 节）；② 端点根验根规则收紧——命中节点扩展单步区间验证变号：两端异号才确认并按普通括根走二分/Brent，两端同号按近切触排除；一阶局部估计 $\epsilon_h/\lvert h'\rvert$ 降级为仅作诊断记录、不作位置误差上界 |
| 2026-09-24 | MINCO_XY 第十轮设计复核收口：① 有向运动曲率的坐标定义写透——$\kappa:=d\theta/ds_{signed}=\eta\cdot d\theta/d\ell$，$s_{signed}$ 为带符号纵向距离（$\dot s_{signed}=v=\eta\,v_\ell$），$\ell$ 为沿行驶方向的非负弧长；与论文式 (1f) 恒等，圆弧判例按此坐标自洽（左弯：前进 $+1/R$；倒车沿同空间方向 $-1/R$；倒车沿反空间方向 $+1/R$），消除"非负弧长下的 $d\theta/d\ell$ 与式 (1f) 符号不符"的歧义（MINCO_XY.md 2.7 节）；② 端点命中根的扩展区间按可行域裁剪 $[\max(0,\rho_k-\tau_\rho),\min(\rho_{max},\rho_k+\tau_\rho)]$，裁剪后两端异号才确认并按普通括根走二分/Brent，两端同号或无有效区间按无可括根处理；域边命中 $\lvert h(\rho_{max})\rvert\le\epsilon_h$ 按饱和根接受（斜坡用满可行域、记入诊断；**注：此接受条件已由下一条第十一轮条目补充为双门——还须同时满足** $\lvert v_{new}-v_{orig}\rvert\le\epsilon_v$ **速度连续性验证，单独读本条不得作为当前规则**） |
| 2026-09-24 | MINCO_XY 第十一轮设计复核收口：域边命中（饱和根）分支补齐同一速度连续性验证——$\lvert h(\rho_{max})\rvert\le\epsilon_h$ 且 $\lvert v_{new}(\rho_{max})-v_{orig}(\rho_{max})\rvert\le\epsilon_v$ 同时满足才接受（$\epsilon_h$ 为速度平方量纲残差，不自动蕴涵 $\epsilon_v$；不满足走上限重试/失败通道） |
| 2026-09-24 | MINCO_XY 第十二轮设计复核收口：① 总目标写成求解器实际最小化的单一公式（MINCO_XY.md §1"总目标"条目）——jerk 能量（$W\equiv I_2$）+ 时间正则 + 可行性罚（$\mathrm{L}_1$ + 梯形积分）+ ESDF 双标准罚（$\max(0,C)^3$），决策变量/求和索引/梯形权重/罚权重作用范围全部固定，无 ALM 外环；② jerk 权重矩阵裁决为 $W\equiv I_2$ 且不设配置项（与参考实现 `getTrajJerkCost()` 的 `squaredNorm()` 口径一致）；③ §2.2 约束集合同步为 $\{v,a_t,a_n,\kappa,\dot\delta,\zeta_{ESDF}\}$；④ jerk-交付口径声明：jerk 能量只按分片多项式积分、不含换挡 cusp 的 $2\bar v$ 跳变冲击，停驻重定时后不重新计算全程 jerk，"最小 jerk"只描述求解层分片目标 |
| 2026-09-29 | MINCO_XY 实现收口（段 6-2）：① 3.9 节标题移除"实现中"、模块划分表 `src/core/MINCO_XY/` 行更新为全部组件落地，数据流图由"稠密独立验证复验"改为真实组件名 `MincoXyDeliveryGate` 并补出 `PostProcessor::optimizeMincoXy → MincoXyPlanningScene` 接入边；场景组装行补入第四个场景类与第四份配置详情 JSON（`data/minco_xy_config.json`），模块依赖图 `minco_xy` 节点移除"规划中"标记；② 交付门新增"动力学上限相对容差"（`kinematic_cap_ratio_tolerance`，默认 1e-3）——软约束优化解在约束边界上必然留有残差（实测相对残差 1e-6~1e-2 量级），精确比较会把物理可行的交付轨迹判为不合格；该容差只作用于速率/纵横向加速度/前轮转角/转角速率四项，碰撞侵入、停驻窗口契约与终点精度一律保持精确判定；③ 修复机动融化器交付轨迹的 κ̇ 装配口径缺陷（第二项分母误为 ‖σ̇‖²，正确为 ‖σ̇‖，蠕行速度下把 δ̇ 放大一个数量级并导致交付门误判）；④ 四数据集管线跑通面板与 MINCO_THETA_S 同口径对照登记于历史开发轮次评审记录 |
| 2026-12-19 | 接入可选空间路由 minco_xy_spatial。场景工厂、PostProcessor、外圆模型及诊断报告同源。保留 minco_xy 时间域与用户配置，实车能力和时延准入另行确认。 |
| 2026-12-19 | 对照 [iLQR 原理](iLQR.md) 修订 3.8 节的网格、打靶缺陷、控制限值、ESDF 罚和分级输出说明。仅更新文档。 |
| 2026-12-19 | iLQR 重构统一控制盒、打靶航向、换向初值与驻留时间变换，见前后对照。 |
| 2026-12-19 | iLQR 改为全节点约束、双时间轴候选及严格控制复验。统一参数的帕累托筛选记录选型与适用边界。 |
| 2026-12-19 | iLQR 虚拟控制改为独立初值求解，正式路径只接受原模型解。阶段二在启用 VC 时防止有效网格随路径缩短而过度压缩。见残差复验。 |
| 2026-12-19 | 虚拟控制与多重打靶统一建模。删除独立的松弛预求解，两个模式均从首次迭代使用完整代价。 |
| 2026-12-19 | 统一打靶与虚拟控制替代独立初值拟合，保持任务代价从首次迭代起参与。 |
| 2026-12-19 | iLQR 额外精修改为同级热启动，增加完整栅格和控制平方积分复核，见对照记录。 |
| 2026-12-20 | MINCO_THETA_S 增加分块联合求解、真实驻留与连续复核，正式详情文件启用时间轨迹。保留原单链配置入口。 |
