# 已知坑与边界条件

> 记录调试过程中踩过的坑、设计上的已知限制、Review 中未采纳的 📝 建议等，避免不同 Agent/不同 Session 重复踩雷。

## 记录格式约定

每条记录建议包含：现象、根因、当前应对方式、是否有后续解决计划、来源（哪次调试/评审）。

## 记录

### NMPC 的倒车初值、区间转角与回退输出（2026-12-20）

本条补充下文 data1 几何曲率尖峰与起始对齐补丁的历史记录。当前装配和判停条件以 [NMPC 原理](NMPC.md) 为准。下列问题均保留在实现中。

- **倒车转角。** 样条按行驶次序求导，倒车时车头与切向相反。[转角恢复](NMPC.md#steering)中转角缺少方向符号，角速度已用带符号的速度。现有同导数、反速度用例只检验函数当前行为。应以车头航向和纵向速度代回横摆方程检查。
- **起步和换向。** 速度 QP 用左端加速度递推，从静止且首加速度为零出发会令前两个速率都为零。[补丁装配](NMPC.md#padding)在起始补丁有多个区间时也省去第一步。输入转角为零、目标 0.16 rad、设定转速 0.32 rad/s、分五步时，实际首点已为 0.032 rad，剩余时长为 0.4 s。OCP 固定的是这个首状态。
- **节点盒与车辆限值。** [复算 data1 的样本 116→117](NMPC.md#long-step) 时，两端转角都满足 0.47728 rad 的限值，恒角加速度下区间内部却达到 −0.81024 rad。该步长 2.6932 s，单步 RK4 能复现导出航向，保持控制细分为 512 步后航向增量相差 0.20530 rad。这一处的几何尖峰可以在单个正时长区间内重现。区间极值和积分误差需要分开检查。
- **求解状态与输出。** [返回逻辑](NMPC.md#delivery)按几何路径非空设置 `success`。求解失败回退时可缺少时间轨迹，因碰撞回退时还可能保留被拒绝的轨迹。后者由控制流确认，本次四例未触发。共享节点按段重复导出，检查差分前需辨别同一时刻的状态是否一致。

本次使用 `build/Release/apa_scenario_export`、`OMP_NUM_THREADS=4` 和[两排外圆配置](../data/nmpc_config.json)。[导出样本](../src/scene/scene_report.cpp)的第八列是前轮转角速度。三条非空轨迹均超过车辆上限 0.4 rad/s，仍在 OCP 的 1 rad/s 盒内。表中的同刻相邻点均为完全相同的状态，缺少样本时不计算峰值。

| 数据 | 返回消息含义 | 时间样本数 | 同刻相邻对数 | 最大绝对转角速度 (rad/s) |
|---|---|---:|---:|---:|
| [data1](../data/rub_park/data1.json) | 收敛 | 184 | 9 | 0.494535 |
| [data3](../data/mid_park/data3.json) | 收敛 | 249 | 8 | 0.467787 |
| [data7](../data/rub_park/data7.json) | 使用未完全收敛的末次迭代 | 226 | 5 | 0.642727 |
| [data6](../data/long_park/data6.json) | 求解失败，回退到预处理路径 | 0 | — | — |

### 两阶段"信赖域硬约束改软代价"计划完整执行后仍未实现机动段削减（已被六次重构推翻，历史记录保留）

- **现象**：用户设计的两阶段计划——第一阶段把位置信赖域从硬约束改为软代价跟踪（`docs/NMPC.md` 6.8 节），第二阶段把航向信赖域同样改为软代价并默认弃用静态走廊（`docs/NMPC.md` 6.9 节）——均已完整执行，理论分析在两个阶段都被合成场景单元测试证实成立（软约束确实能让 SQP 探索硬约束下不可达的解，如 65.5% 长度压缩），但在四个真实数据集（data1/data3/data6/data7）上，**两轮重构均未实现哪怕一个机动段的削减**。
- **根因（六次重构才定位到）**：问题不在信赖域是硬是软，而在于此前从二次重构起就引入、四/五次重构中只是软化但从未质疑过的 $J_{process}$ —— 该代价项持续跟踪参考轨迹 $Z_{ref}$ 本身，而 $Z_{ref}$ 恰恰就是包含冗余换挡的粗糙路径，等价于持续奖励"保持冗余换挡的原始几何形状"，与"熔化冗余换挡"目标方向相反。参考 Zhang et al.(Sci Rep 2025) 论文的代价函数设计后发现：该论文的粗路径只提供 warm start 初值，优化开始后代价函数里根本没有对粗路径的持续跟踪项。
- **已排查过的错误方向**：权重量级排查（10→1e3→1e4）两轮均无变化；`max_iter` 翻倍（300→600）结果完全不变（排除迭代预算不足）——这些排查在"信赖域硬/软"这个维度上是正确的，但问题根本不在这个维度，而在 $J_{process}$ 这个此前从未被质疑过的代价项本身。
- **解决方案**：默认关闭 $J_{process}$（`position_tracking_weight`/`theta_tracking_weight` 默认改为 0.0），新增全程目标牵引代价 $J_{target}$（对每一步施加向**常量**停车目标的二次牵引，而非向粗参考轨迹），四数据集广泛调参后 `data1`/`data3` 均达成"至少削减 3 个机动段"验收目标，详见 `docs/NMPC.md` 6.10 节。
- **来源**：经过对该问题的多轮重构考虑，本 repo 依次在 `docs/NMPC.md` 6.8 节、6.9 节记录的重构中排查，最终在 6.10 节记录的重构中给出解决方案。

### 位置跟踪软代价上线后，`data7` 终点精度出现回归（已在六次重构中彻底解决）

- **现象**：经过对可行域灵活性的考虑，本 repo 在一轮重构中把位置信赖域从硬约束改为 HPIPM 原生软约束（纯 L2 二次跟踪代价，详见 `docs/NMPC.md` 6.8 节）后，`data7.json` 的终点位置误差从此前 <0.07m 恶化到 0.347m、航向误差恶化到 3.24°（均超出质量门）。后续一轮重构后收窄到 0.118m/0.07°（仅位置误差仍超标）。
- **根因与解决**：六次重构定位到真正根因是 $J_{process}$（持续跟踪包含冗余换挡的粗参考轨迹）本身与新增的终端/全程目标代价产生数值竞争；默认关闭 $J_{process}$（`position_tracking_weight`/`theta_tracking_weight` 改回 0.0）并改用全程目标牵引代价（`global_target_position_weight`=0.001）后，`data7` 终点位置误差回到 0.0000m、航向误差 0.00°，完全达标。

### `data6`/`data7` 在六次重构后仍未达成"至少削减 3 个机动段"目标（新记录，非本轮回归）

- **现象**：经过对全程目标牵引代价的设计考虑，本 repo 在一轮重构中（详见 `docs/NMPC.md` 6.10 节）在 `data1`/`data3` 上均达成"至少削减 3 个机动段"验收目标，但 `data6`（6→6，无变化）与 `data7`（最好 6→5，仅 -1）仍未达标。四数据集共 14 组权重（`global_target_position/heading_weight` 从 0.001 到 100 不等，含 `interior_speed_weight` 交叉扫描）与更高迭代预算（`max_iter=600`）对这两个数据集均无实质改善。
- **根因（已诊断，非全新问题）**：`data6` 从相关重构立项之初就被诊断为"无冗余换挡几何"的不同问题类别——其最后 3 个机动段是贴着终点车位右侧墙体（净空约 1.5m）做的真实航向修正（K 字形三点调头，航向从约 118° 连续修正到 82.5°），删除其中任意一段都会导致车辆以错误航向停在错误位置，不存在可直接裁剪的冗余重复段。`data7` 的揉库串几何诊断（`docs/NMPC.md` 6.8.1 节）早已计算出其所需偏移量远超 `data1`，本轮牵引代价在合理权重范围内不足以提供这个量级的"熔化压力"；继续加大权重（20/50/100）已验证无效，且部分权重（0.1）在 `data1` 上会引入真实的 HPIPM 求解失败风险，不是安全的通用方向。
- **⚠️ 上述"`data6` 无冗余几何"的根因结论已于 2026-08-04 被部分推翻**：该结论只在"保持前端 A\* 给出的同伦类"这一**隐含前提**下成立。iLQR 链路引入 Reeds-Shepp 换挡点几何短接（允许换挡位姿本身移动、主动更换同伦类）后，`data6` 实测得到 **6→3 段 / 14.66 m 的无碰撞合法解**（原始 A\* 路径 36.86 m，而起终点直线距离仅 6.39 m——前端白白绕了约 30 m 的空旷区）。完整根因分析、二十余项证伪方法清单与最终解法见 [docs/iLQR.md](iLQR.md) 3.4 节。本条目保留作为"不要从一个求解器的失败推断解不存在"的反例记录。
- **`data6` 精确失败信号（2026-07-16 复测确认）**：实测日志显示 NMPC 在 SQP 第 2 轮外层迭代时，`StcSQP: QP solve failed with status code:1`——对应 `third_party/StcSQP/src/qp/qp_solver.h` 的 `QPSolverStatus::MAX_ITER_REACHED`（HPIPM 内点法未在其硬编码的 `iter_max=1000` 次迭代预算内收敛），而非 `INFEASIBLE`(2) 或历史记录的 `UNKNOWN_ERROR`(5)。`PostProcessor` 的兜底行为正常：`success=true`，安全回退到预处理轨迹，不是崩溃。
- **`data6` QP 病态专项排查结论（2026-07-16，临时插桩诊断，已清理不留代码）**：在 `SQPSolver::solveQP()` 临时插入诊断代码，逐步导出每一步普通约束的 `d`（约束余量，`d<0` 表示当前线性化点已违反）与动力学残差 `b` 的模长，定位到：
  1. **`[C D]` 条件数在单步内恒为无穷大是结构性假象，与病态无关**——碰撞约束（`IterativeCorridorConstraint`）只依赖 x/y/theta 三个状态分量，`D`（控制 Jacobian）恒为 0，限制在真正非零的列上重新计算后，绝大多数步的条件数是合理的个位数到两位数。
  2. **iteration 0（原始 warm start）完全无违反**——B样条平滑+碰撞预推产出的预处理轨迹本身是无碰撞的，问题出在 SQP 优化过程本身。
  3. **iteration 0→1 的第一次全步长牛顿更新，把轨迹大范围推入实质性碰撞违反**（多处 `d_min` 低至 -0.4~-0.7m，涉及步数远多于最终阶段），到 iteration 2 时收敛/回退到一个更集中但依然真实存在的违反区间：步 211~221（共 11 步）连续违反 -0.12~-0.78m，对应的世界坐标从 (-4.06,0.27) 斜向下延伸到 (2.54,-6.48)，直接穿过地图中央一片此前从未纳入分析范围的密集障碍物簇（约 300+ 个占据栅格，`x∈[-3,3], y∈[-7,-3]`）——这片障碍物正是 Hybrid A* 最初绕一个大圈（M0/M1/M2）刻意避开的区域；NMPC 在移除了此前重构引入的"贴合参考轨迹"信赖域/软代价后，中段轨迹完全失去了"沿原路线走"的约束力，只剩 `J_effort`/`J_smooth`/全程目标牵引这些"求直求短"的代价，会自然地把中段往地图中央捷径拉，直接撞上这片障碍物簇。
  4. **已排除的假设**：（a）该违反与后续新增的 `global_target_position_weight` 无关——把该权重临时改为 0（等价于关闭全程目标牵引，只保留 `J_effort`/`J_smooth`）复测，违反区间/数值几乎完全相同（步 211~221，误差在小数点后 3~4 位内一致），说明就算没有目标牵引代价，中段轨迹依然会被"求直/求短"的其它代价拉向该障碍物簇；（b）临时开启 `use_line_search=true` 不能解决，反而在 iteration 0 就以另一种失败模式退出（`QP directional derivative positive, not a descent direction`，与 `nmpc_solver.h` 现有注释"开启后首迭代不可行"一致，属已知的另一权衡，并非本次新发现）。
  5. **初步结论**：这更像是 SQP 全局化（globalization）问题——移除信赖域约束、默认关闭线搜索后，长视野（336 步）、强非凸（大范围回环+终点大角度修正）问题的首次全步长牛顿更新缺乏阻尼，容易把轨迹中段甩出到远离原参考路径的区域，一旦甩到障碍物密集区就形成需要跨多步协同修正的真实碰撞违反，而走廊是硬约束，HPIPM 必须精确满足，此类跨步耦合的大幅修正在 1000 次内点迭代内难以收敛。真正的修复需要重新设计 SQP 的步长阻尼/信赖域机制（例如按步长比例回退、或对长视野问题分段降级为更保守的更新策略），而不是调整现有的软代价权重，工作量与风险都明显超出"调参"范畴，本次专项排查到此为止，留待用户决策是否投入。
- **（2026-07-16）四轴独立实验交叉验证，锁定"非代价权重可修复"结论**：先复核确认 `data6` 真实、可复现的失败模式是**第 2 次迭代 HPIPM QP 求解失败**（连续 5 次重跑 100% 一致；此前一次"iteration 0 not a descent direction"的观察经排查确认是终端 scrollback 缓冲区混杂历史命令输出造成的假象，非真实行为，`options_.use_line_search` 运行时确认为 `false`）。随后代码走读确认 `third_party/StcSQP` 当前**完全没有自适应正则化/信赖域机制**（`SQPSolverOptions::reg_min` 仅在某 stage 完全无代价时才作为结构性兜底生效，`reg_max`/`reg_factor` 声明但从未被引用）。为验证"缺乏步长阻尼"假说，新增 `SQPSolverOptions::hessian_regularization`（默认 0.0，无条件叠加到每个 stage 的 Q/R 对角，`assembleCostImpl()` 实现）并扫描 `1e-4~10`。连同此前已完成的走廊软约束二次项权重（Zu）、静态舒适走廊软约束、ESDF 直接引导代价三组独立实验，**四个独立维度全部对 `data6` 零效果**（`max_intrusion_depth`/机动段数/失败迭代号完全不变），且 Hessian 正则化在多数取值下反而让 `data1` 从 10→7 退化为 10→9（不满足"其它数据不退化"前提）。**结论：`data6` 的失败不是任何代价函数权重或步长阻尼参数能修复的问题**；`sqp_hessian_regularization` 代码保留（默认 0.0，不采纳为默认改动）。当时推测根因"大概率是 `IterativeCorridorConstraint` 梯度查询退化/多圆共线导致约束子块秩亏"——**该推测已在后续实地验证中被证伪，见下**。
- **（2026-07-16）实地验证上述两个候选假设，均被证伪**：在 `IterativeCorridorConstraint::computeCircleConstraint` 临时加环境变量门控诊断（逐圆打印 global_step/dist/grad/g_val/完整 3 维 `a_row`），强制串行 linearize（`short_n_threshold=1000`）+ `max_iter=3` + 禁用重试，只保留 iteration 0/1/2 三轮完整线性化日志，排查后已完整清理（`grep CORRIDOR_DIAG|TEMP DIAG src/` 零匹配，全量测试560/561通过）。结果：
  1. **梯度真退化假设证伪**：真实违反窗口（步 205~225）内，12 个圆在所有步上 `valid=true`，**零退化行**——梯度退化（越界或梯度范数 < 1e-12）根本没有发生在这个关键区域；
  2. **多圆共线假设证伪，且此前"cond(C_active)高达3~8万"的分析方法有缺陷**：只用 2D 梯度算逐圆两两夹角确实测得违反窗口内大量接近 0° 的夹角，但这遗漏了 `a_row` 真正参与 QP 的第三分量——航向 `theta` 偏导（每个圆的力臂不同，该分量并不相同）。补上这一维用完整 3 维 `a_row` 重新做 SVD：**违反窗口内每步 12×3 约束子块秩恒为 3（满秩），条件数只有个位数到约 55**，完全良性，不构成数值病态；
  3. **新发现（未完全定位）**：两个假设都被排除后，说明病态不是任何单一 stage 局部约束块的秩亏问题，更可能是**跨越 211~221 这 11 个连续耦合 stage 的全局/时序层面现象**——这些步的约束方向模式持续相似、且都携带真实违反（`g_val` 0.12~0.67），这种"长时间窗口持续、方向高度相关的真实违反"可能影响 HPIPM 沿时间轴 Riccati 递推的数值稳定性，但已超出约束线性化单步打印能诊断的范围，需要 HPIPM/StcSQP 内部 IPM 迭代级别诊断（如逐次内点迭代对偶间隙/步长/正则化触发情况）才能进一步定位。
  4. **教训**：分析约束矩阵"共线性/秩亏"必须使用完整的、真正参与 QP 的行向量（含所有非零列），只看部分分量会得出误导性结论。
- **当前应对方式**：暂无进一步的 NMPC 内部调参计划（14 组权重扫描 + 插桩排查 + 实地验证已充分排查，继续在代价权重维度盲目调参边际收益存疑，按 debug-circuit-breaker 精神停止）。若要继续推进，方向是 HPIPM/StcSQP 内部 IPM 迭代级别诊断，或跨多 stage 耦合的数值稳定性专项分析（工作量明显更大，需按依赖变更流程评估），而非继续调权重；`iter_max=1000` 是 `third_party/StcSQP` 内部硬编码值，单独调大大概率无效（本身已经很宽裕）。留待用户决策：是否接受 `data6`/`data7` 在当前架构下的能力边界，还是投入上述更深层的 SQP/HPIPM 内部诊断或 warm start/预处理层拓扑合并等方案。
- **来源**：本 repo 在 `docs/NMPC.md` 6.10.4/6.10.5 节记录的一轮重构中排查；`data6` 精确状态码诊断与插桩专项排查均为 2026-07-16 用户复测触发的补充调查；四轴交叉验证、实地验证同为 2026-07-16。

### `IterativeCorridorConstraint`/`StaticCorridorLinearConstraint` 硬编码状态维度为 5，状态增广后触发维度不匹配（已修复）

- **现象**：经过对跨 stage 顺滑代价的实现考虑，本 repo 在一轮重构中把 NMPC 状态从 5 维（`[x,y,theta,v,delta]`）增广为 7 维（新增 `a`、`ddelta` 状态分量，见下一条记录）后，四数据集调参工具与部分单元测试立即报错 `constraint linearization received invalid dimension output`：`IterativeCorridorConstraint::evaluateAndJacobian/jacobian`（ESDF 兜底路径唯一避障约束）与 `StaticCorridorLinearConstraint::jacobian`（生产主链路走廊约束）内部都把 `Cx` 硬编码为 `Matrix::Zero(ng, 5)`，与实际 7 维状态不匹配。
- **根因**：这两处约束类是在状态维度恒为 5 的历史假设下实现的，从未参数化为"按 `x.size()` 动态构造"。`StaticCorridorLinearConstraint` 的构造函数校验此前已改为"至少 5 列"，但 `jacobian()` 内部实际构造 `Cx` 的代码被遗漏未同步修改，是本轮排查中定位到的一处真实遗留 bug。
- **发现方式的教训**：现有单元测试（如 `MapsDtArrayAndInitialGuess`/`TruncatesStaticCorridorToTotalSteps`）只检查 `PreprocessingToOcpConverter` 的转换结果（走廊系数矩阵本身的维度），从未真正驱动 NMPC 完整求解一次，因此从未触发过这两个约束类 `jacobian()` 的实际调用，长期未被覆盖。**验证 OCP 装配正确性的单元测试必须至少覆盖一次端到端求解，仅检查中间产物维度不足以捕获约束求值阶段的 bug。**
- **当前应对方式**：两处均改为 `Cx = Matrix::Zero(ng, x.size())`（或等价动态构造），走廊/ESDF 约束本身只依赖 `x,y,theta`（`IterativeCorridorConstraint` 的 `a_row` 固定 5 列语义不变，只是外层 `Cx` 按 `x.size()` 动态构造后只写入前 5 列），新增的状态分量梯度保持为 0，语义与原 5 维行为完全一致。
- **来源**：本 repo 在 `docs/NMPC.md` 6.7.4 节记录的一轮重构中排查（详见该节）。

### `TruncatesStaticCorridorToTotalSteps` 测试比较维度不匹配崩溃（已修复）

- **现象**：状态增广重构为 `PreprocessingToOcpConverter::TruncateCorridor` 增加了"走廊系数矩阵从 5 列补齐到 7 列"的逻辑（新增 `a`、`ddelta` 两列全零系数），但 `test/preprocessing_to_ocp_converter.t.cpp` 的 `TruncatesStaticCorridorToTotalSteps` 用例仍直接用 `Eigen::isApprox` 比较补齐后的 7 列结果与原始 5 列 `pipe_result.c_matrix`，维度不匹配触发 Eigen 断言崩溃（`aLhs.cols() == aRhs.cols()` 失败）。该回归在状态增广落地时未被察觉，是在后续一轮重构（本文档 6.9 节）跑全量测试时才被发现。
- **根因**：`TruncateCorridor` 的列补齐逻辑与该测试的比较逻辑分别由不同轮次的改动引入，缺少一次覆盖两者交互的完整测试运行来及时暴露。
- **当前应对方式**：测试改为只比较原始 5 列范围（`leftCols(src_cols)`），新增列的补零语义已由 `TruncateCorridor` 自身实现保证，无需重复验证。
- **来源**：本 repo 在 `docs/NMPC.md` 6.9.2 节记录的一轮重构中排查（详见该节）。

### NMPC 状态维度从 5 增广到 7（控制量升阶实现 J_smooth）对 HPIPM `UNKNOWN_ERROR` 的敏感性（新证据，根因仍未定位）

- **现象**：经过对跨 stage 顺滑代价的实现考虑，本 repo 在一轮重构中把 `a`、`delta_dot` 从控制量升级为状态量（`BicycleModelJerk`，7 维状态）以实现真正的跨 stage 顺滑代价 $J_{smooth}$ 后，`data3.json` 在默认配置下从"移除终端硬约束后完全收敛"（6.6 节记录）**回归为**首次 SQP 迭代即报 HPIPM `UNKNOWN_ERROR`（状态码 5）。
- **排查过的假设**：把新增的 `smoothing_jerk_weight`/`smoothing_steer_accel_weight` 从 1e-1 调低到 1e-3 并未修复该回归，说明不是新增代价权重量级的问题，而是状态/控制维度的结构性变化本身改变了 HPIPM 内部数值条件。
- **与既有记录的关系**：这是下方"静态走廊+终端硬约束组合导致 HPIPM UNKNOWN_ERROR，根因未定位"条目的新证据——本轮进一步确认该数值不稳定性问题不仅对终端约束/信赖域/走廊模式敏感，也对状态/控制维度敏感，说明触发条件比此前设想的更广泛。
- **当前应对方式**：按 `.agents/prompts/debug-circuit-breaker.md` 精神，该问题此前已在一轮重构中尝试 3 种独立假设未解决根因、已暂停排查；本轮验证新假设（权重量级）后同样未解决，不再做进一步盲目尝试，留待专项调试 Round（建议下一轮把"状态/控制维度"也列入排查变量矩阵）。
- **来源**：本 repo 在 `docs/NMPC.md` 6.7.5 节记录的一轮重构中排查（详见该节）。

### `BSplineSmoother` L-BFGS 精修失败时错误回退到预推前状态，导致预处理管线在"已经足够安全"的合并几何上无谓拒绝（已修复）

- **现象**：经过对剪枝合并流程的诊断考虑，本 repo 在一轮重构中诊断"剪枝合并短机动段后重新求解为何总是失败"时发现，失败根本没有到达 NMPC/HPIPM 阶段，而是在 `BSplineSmoother::smooth()` 内部：碰撞预推（`pre-push`，50 次纯梯度下降）能把合并后新引入的尖锐局部几何的侵入深度从米级压到毫米级（如 0.69m→7.2mm），但精修阶段的 L-BFGS 经常在这类几何上线搜索失败（抛异常）；此时代码把控制点 `x` 整体回退到**预推之前**的 `initial_x`（0.69m 侵入），而不是**预推之后**的检查点，导致最终碰撞校验永远针对未逃生的原始高侵入深度判定失败，`BSplineSmoother::success=false` 进而拖垮整条预处理管线，NMPC 根本没有机会运行。此前多轮调参一直在 HPIPM/NMPC 侧寻找根因，实际上大部分失败案例的真正瓶颈在这里。
- **根因**：`x = initial_x;` 的回退目标选错——设计意图应该是"精修失败时保留预推的逃生成果，只丢弃精修阶段本身的进度"，但实现上错误地把回退点选在了预推之前。
- **当前应对方式**：新增预推后的检查点 `prepushed_x`，L-BFGS 精修失败时回退到 `prepushed_x` 而非 `initial_x`。"双倍碰撞权重重试"这一步的重新出发点保持为 `initial_x` 不变——修复过程中曾尝试把这一步也改成从 `prepushed_x` 出发，但实测导致 L-BFGS 在更陡峭的罚函数地形上从更靠近边界的起点直接发散（控制点飞出到数千米外，触发大量 `ESDFMap query out of bounds` 告警），因此保留该步骤从更安全、验证充分的 `initial_x` 重新出发，只有"最终失败兜底"这一处改为 `prepushed_x`。
- **实测效果**：修复后全量单元测试从 337/338 变为 338/338（长期记录在案的脆弱测试 `BSplineSmootherTest.RetriesWithDoubledCollisionWeightAndSucceeds` 意外转为通过，但仍属临界状态，非稳定修复，见下一条记录）；四数据集调参工具复测显示 `data1`/`data3` 不再在预处理阶段被无谓拒绝，`data1` 能产出轨迹（此前直接失败），`data3` 变为完全收敛。但四数据集的最终机动段数削减效果本轮仍未达标（详见 `docs/NMPC.md` 6.6.7 节），说明该 bug 修复解决的是"被错误拒绝"这一类失败，而非全部失败原因。
- **后续解决计划**：本轮四数据集具体剪枝候选的碰撞残余在当前预推+精修流程下仍有一部分确实收敛不到位（不是被错误拒绝，是真的没收敛好）。建议后续评估：(1) 剪枝合并逻辑本身是否需要在合并点附近插入过渡采样/局部顺滑；(2) 针对"大幅初始侵入+尖锐局部曲率"场景设计专门的多阶段递增碰撞权重或分段预推策略。
- **来源**：本 repo 在 `docs/NMPC.md` 6.6.3/6.6.4 节记录的一轮重构中排查（详见该节）。

### `BSplineSmootherTest.OmpParallelProducesSameResultAsSerial` 揭示碰撞预推阶段固有的 OMP 浮点非确定性（已改为同线程数确定性检测机制）

- **现象**：修复上述预推回退 bug 后，该测试从长期稳定通过变为失败，串行/4 线程结果差异最大达 0.018m（此前容差为 1e-6）。ESDFMap 切换 double 存储后，跨线程控制点分歧进一步确定性地放大到米级（最大 1.08m），0.05m 容差机制彻底失效。
- **根因**：排查确认不是并行归约的数据竞争 bug（`thread_collision_grads` 按线程独立缓冲区累加、循环外统一合并，符合仓库既有的并行归约范式；double 切换后失败值在多次重跑间逐位一致，排除竞争）。真正原因是浮点加法不满足结合律：`reduction(+ : f_collision)` 与分线程梯度累加在不同线程数下的求和顺序不同，经过 50 次预推迭代 + 完整 L-BFGS 精修的链式放大后收敛到不同局部极小。这个非确定性此前一直存在，只是被"回退到与线程数无关的 `initial_x`"bug 意外掩盖——回退发生时结果退化为同一个确定性值，测试因此"巧合地"一直通过；float 存储的 ESDF 量化噪声（~1e-7）进一步充当了"快照网格"：小于量化步长的串并行差异不改变查询到的代价/梯度值，两条轨迹被吸附在同一路径上，double 切换后该掩盖机制消失，混沌敏感性完全暴露。
- **当前应对方式**：✅ 已由人工决策改为新机制（测试更名为 `BSplineSmootherTest.OmpParallelDeterministicAcrossRuns`）：相同线程数（4 线程）重复运行结果必须逐位一致（数据竞争/索引错误的直接探测器）；跨线程（1 vs 4）只比较 `success` 与 `max_intrusion_depth`（0.05m），不再逐点比较控制点几何——优化轨迹对归约舍入顺序的混沌敏感性与正确性无关，两条轨迹均为满足安全门的可行解。
- **后续解决计划**：暂无。如果未来需要严格的跨线程数确定性（如需要逐字节复现调试），需要考虑改用固定顺序的串行归约或 Kahan 求和等方案，但会牺牲当前的并行加速收益，本次不作为默认方案。
- **来源**：本 repo 在 `docs/NMPC.md` 6.6.5 节记录的一轮重构中排查（详见该节）；ESDF double 切换后的机制改为 2026-07-20 人工决策。

### NMPC 优化后轨迹在内部机动段呈现折线/直线（缺少中间打靶点的位置跟踪），已通过信赖域解耦修复

- **现象**：用户报告可视化对比图中，红色（预处理管线产出的 Z_ref）路径平滑，蓝色（NMPC 优化后）路径的每个 maneuver 却近似折线甚至直线，明显丢失了曲线形状。
- **根因**：`PreprocessingToOcpConverter::buildSegment`（生产入口）与 `PathToOcpConverter::buildSegment`（直接 Path 入口）的代价函数设计中，非终端（内部）机动段的状态代价矩阵 `Q` 仅在 v/delta 两维施加极小权重，`x/y/theta` 三维权重恒为 0（这是早期阶段的既有设计，注释写明"避免多段同时争夺端点导致收敛困难"）。这意味着中间打靶点完全不受任何代价函数约束，SQP 在控制效果代价（仅惩罚 `a`/`delta_dot`）驱动下自然收敛到"用最少的转向/加速度连接首尾点"的解，即分段直线。唯一能够把中间点"拉回"参考曲线附近的机制——`ThetaTrustRegionConstraint`/`PositionTrustRegionConstraint`——此前被硬编码为仅在 `use_static_corridor=true` 时才注入（`use_theta_trust_region = use_static_corridor && ...`），而 `max_position_deviation_from_ref` 默认值又是 0.0（关闭）；当静态走廊因下方"HPIPM UNKNOWN_ERROR"问题回退到迭代走廊（动态 ESDF）模式时，这两个信赖域约束完全不生效，中间点毫无约束，直线化现象最明显。
- **当前应对方式**（经过对该问题的考虑，本 repo 采用了以下实现）：
  1. 将 `ThetaTrustRegionConstraint`/`PositionTrustRegionConstraint` 的注入条件从 `use_static_corridor && ...` 改为仅取决于配置值本身（`config_.max_theta_deviation_from_ref > 0.0` / `config_.max_position_deviation_from_ref > 0.0`），任意走廊模式下都生效。
  2. `max_position_deviation_from_ref` 默认值从 0.0 改为 0.15（历史调参验证值），与已有的 `max_theta_deviation_from_ref=0.06` 配合，使中间打靶点被强制约束在参考轨迹附近的一个紧邻带状区域内，视觉上能贴合 Z_ref 曲线。
  3. 修复 `PathToOcpConverter::buildSegment`（直接 Path 入口）此前从未填充 `stage_params.p(3)/p(4)`（x_ref/y_ref）的缺口——`buildSegment` 签名扩展为额外接受 `x_refs`/`y_refs`，与已有 `theta_refs` 参数并列传入，否则该入口下启用位置信赖域会错误地把轨迹约束到坐标原点附近。
  4. 已知代价：该修复放大了下方"HPIPM UNKNOWN_ERROR"问题的影响面——之前迭代走廊（动态 ESDF）回退路径不受信赖域约束时，虽然耗时长（约 24~30s）但通常能收敛出一条机动段数略有削减的轨迹（如 data7 6→5）；解耦后该路径新增了信赖域约束行，四数据集回归显示 `data1`/`data6`/`data7` 从"慢但基本可用"变为"HPIPM 在第 0 次迭代即失败，快速回退到预处理轨迹"（约 200~300ms），机动段数不再被 NMPC 削减（但也不会被拓扑清洗 bug 放大，参见下方 fallback 拓扑清洗记录）；`data3` 则从"未完全收敛但机动段数 9→8"变为"完全收敛（`converged=true`）但机动段数保持 9"。净效果：折线视觉缺陷在四个数据集上均已消除（要么 NMPC 收敛且贴合参考曲线，要么直接回退到本就平滑的预处理曲线），但代价是暂时牺牲了部分数据集的机动段削减效果，这与下方 UNKNOWN_ERROR 问题是同一个根因链条上的两个表现。
- **后续解决计划**：核心仍然是定位并修复下方记录的 HPIPM `UNKNOWN_ERROR` 数值稳定性问题；一旦解决，预计信赖域约束能与走廊/剪枝机制正常协同，同时获得平滑轨迹与机动段削减。若需要在此之前进一步权衡，可考虑：让信赖域约束的容差随重试轮次自适应放宽（类似 `AdaptiveRetryConfig` 的思路），或为迭代走廊回退路径单独设置更宽松的信赖域默认值。
- **来源**：一轮实测截图反馈诊断。

### 静态走廊 + 终端硬约束组合在 HPIPM 上出现非确定性 `UNKNOWN_ERROR`（状态码 5），跨数据集复现，根因未定位

- **现象**：经过诊断 `data6.json` 静态走廊路径首次 SQP 迭代即失败（`QPSolverStatus::UNKNOWN_ERROR`，状态码 5）时发现，该失败模式并非 `data6.json` 独有——`data1.json`/`data3.json` 在相同默认配置（`use_static_corridor=true` + `TerminalPoseBoxConstraint` + `TerminalFinalStateConstraint` + `ThetaTrustRegionConstraint` + `PositionTrustRegionConstraint` 同时启用）下同样会在多数重试尝试中于 SQP 迭代 0 复现同一状态码；但并非每次都失败——例如 `data3.json` 在 `dense_step_dist` 加倍重试、`total_steps` 从 174 变为 240 时曾一次性收敛成功（`converged=true`），随后紧邻的下一次剪枝重求解（`total_steps=300`，其余配置不变）又立刻复现失败。这种"仅因总步数/离散粒度发生微小变化就在失败/成功之间切换"的表现，指向 HPIPM 内部 IPM 迭代在当前约束组合下处于数值条件边缘（很可能是 `mapHpipmStatus()` 中的 `MIN_STEP` 分支，即 IPM 步长退化到数值下限），而非真正意义上的约束不可行。
- **已排除的假设**（逐条验证，均未解决）：
  1. **静态走廊在参考点自身违反安全边界处产生不可行约束** —— 已实现 `StaticCorridorBuilder::computeDScalar` 自洽性修正（补偿违反深度使约束在 `Z_ref` 处取等号），复测后 `data6.json` 仍复现同一状态码，说明这不是（至少不是唯一）根因。
  2. **`ng_max` 手工计算与实际装配的约束行数不一致** —— 已确认存在真实 bug（终端位姿盒约束关闭时手工公式仍无条件加 6 行，导致 `INVALID_ARGUMENT`），已修复为直接调用 `stc_SQP::strategy_internal::computeOcpNgMax()` 动态求和；修复后 `INVALID_ARGUMENT` 消失，但默认配置（终端约束启用）下的 `UNKNOWN_ERROR` 依然存在，说明 ng_max 不是这里的根因。
  3. **`ThetaTrustRegionConstraint`/`PositionTrustRegionConstraint` 信赖域约束与走廊/终端约束冲突** —— 关闭两者后单独在 `data6.json` 上复测仍复现同一 `UNKNOWN_ERROR`，排除信赖域为根因。
- **根因**：尚未定位。合理猜测方向（未验证）：`terminal_position_weight`/`terminal_heading_weight`（1e5）与走廊硬约束、终端硬 box 约束叠加后使 QP 的 KKT 系统条件数在特定问题规模下急剧恶化；或 `TerminalPoseBoxConstraint` 与 `TerminalFinalStateConstraint` 两者同时作用在最后一段导致的约束冗余/近似线性相关。
- **当前应对方式**：`PostProcessor`/`AdaptiveRetryConfig` 现有的"关闭静态走廊重试"兜底机制可以绕过这个问题（回退到迭代走廊 + 动态 ESDF 代价，虽然更慢但数值上更稳健），因此当前不会导致业务层整体失败，只是会牺牲静态走廊本应提供的“哪怕未收敛也绝对安全”的强保证与更快的求解速度。
- **后续解决计划**：按 `.agents/prompts/debug-circuit-breaker.md` 的精神，本轮已对该 bug 尝试 3 种独立假设均未解决根因，暂停继续排查，留待专项调试 Round：建议后续（1）尝试降低 `terminal_position_weight`/`terminal_heading_weight` 数量级并观察 `UNKNOWN_ERROR` 出现频率是否下降；（2）尝试仅保留 `TerminalPoseBoxConstraint` 或仅保留 `TerminalFinalStateConstraint`（不同时启用两者）；（3）在 HPIPM 侧开启更详细的 IPM 诊断日志（若 `third_party/StcSQP`/HPIPM 提供），确认具体是哪一步 IPM 迭代触发 `MIN_STEP`。
- **来源**：一轮实测诊断（`data1.json`/`data3.json`/`data6.json` 均复现）。

### `static_corridor_builder.h` 中 `soft_margin > hard_margin` 约束无代码级强制校验

- **现象**：`StaticCorridorBuilder` 构造函数（`static_corridor_builder.cpp:27-28`）只校验了 `hard_margin >= 0`、`soft_margin >= 0` 且均为有限值，但未检查 `soft_margin > hard_margin`。当前默认值（0.18 > 0.0）自然满足，但若未来有人将 `hard_margin` 设为大于 `soft_margin` 的值，系统不会在构造期报错，而是静默产生语义错误的走廊约束。
- **根因**：这是早期设计 `StaticCorridorBuilderConfig` 时遗漏的约束校验。
- **当前应对方式**：默认值下自然满足（0.18 > 0.0），`PreprocessingPipeline` 构造函数中增加了对 `collision_safety_margin` 的非负有限校验。
- **后续解决计划**：建议在后续战术改动中为 `StaticCorridorBuilder` 构造函数增加 `soft_margin > hard_margin` 的显式校验。
- **来源**：一次复审（⚠️ 严重，既存问题，非本次改动引入，不阻塞本次收敛）。

### 三次方碰撞惩罚在 `collision_margin = 0` 时存在近零梯度消失

- **现象**：碰撞检测物理安全裕度移除后（`collision_margin = 0`），三次方碰撞惩罚 `max(0, R - d)^3 * weight` 在侵入深度接近 0 时梯度趋于 0（梯度 ∝ `intrusion²`），低碰撞权重下优化器几乎"看不见"轻微侵入。`collision_validation_tolerance` 已从 2cm 调整为 1e-4（0.1mm），但低权重场景（如 weight < 10）下优化器仍可能无法将侵入压到该阈值以下。
- **根因**：三次方惩罚的数学特性——对近零侵入的梯度消失是设计使然（防止 L-BFGS 在已足够安全的区域浪费迭代），而非缺陷。
- **当前应对方式**：默认碰撞权重（500）足够推动优化器将侵入压到 1e-4 以下；`BSplineSmootherTest.RetriesWithDoubledCollisionWeightAndSucceeds` 已更新为显式设置 `collision_validation_tolerance = 0.05` 以隔离默认容忍度变更。生产路径不受影响。
- **后续解决计划**：暂无。如果未来需要支持极低碰撞权重的场景，可考虑引入 L1/L2 混合惩罚或 hinge loss 替代纯三次方形式。
- **来源**：2026-07-10 碰撞检测重大更新（移除物理安全裕度，改为纯数值容差）。

### ~~`main.cpp` 生产入口尚未接入 `PreprocessingPipeline`，预处理管线产出仍局限于测试/benchmark~~（已解决）

- **现象**：~~`src/main.cpp` 直接调用 `NmpcSolver::optimizeWithPruning(init_path, esdf_map)`，全程未构造或调用 `PreprocessingPipeline`；预处理管线产出的固定维数 Z_ref/U_ref、静态走廊系数 `C_matrix`/`d_vector` 目前只在 `test/preprocessing_pipeline.t.cpp`（含 `PipelineOutputFeedsNmpcSolverEndToEnd` 端到端验证测试）与 `bench/bench_preprocessing_pipeline.cpp` 中被消费，生产可执行路径仍使用 `PathToOcpConverter` 的简化初始猜测生成逻辑。~~
- **根因**：~~`third_party/StcSQP` 现有 SQP 框架尚未扩展到能直接消费 `PreprocessingPipeline` 的输出结构——`NmpcSolver::optimize()` 内部的 `MultiStageOCP` 构建/热启动机制仍按 `PathToOcpConverter` 的简化插值假设组织；`NmpcSolverConfig::static_corridor_C/d` 字段虽已登记，但 `optimize()` 内部尚未消费。~~
- **当前应对方式**：✅ 已解决。`src/main.cpp` 已切换为 `Path → PreprocessingPipeline → PreprocessingToOcpConverter → NmpcSolver` 完整链路，直接消费 `PreprocessingPipelineResult` 的 `z_ref`/`delta_t`/`c_matrix`/`d_vector`；新增 `PreprocessingToOcpConverter` 把非均匀 `delta_t` 通过 `StageSegment::dt_array` 接入，并同步截断静态走廊系数到 OCP 总步数。
- **后续解决计划**：无。该条目已关闭，保留记录供追溯。
- **来源**：一次全局质量校验（原 ⚠️ 严重，已解决）。

### PathPoint 派生量"不一定存在"，下游必须先 `hasXxx()` 再 `getXxx()`

- **现象**：`PathPoint::getKappa()` / `getKappaKinematic()` / `getV()` / `getDelta()` / `getA()` / `getDeltaDot()` 在对应派生量未设置时会抛出 `std::logic_error`，导致下游代码在忘记检查的情况下直接崩溃。
- **根因**：`PathPoint` 设计为 `Pose` + 一组"不一定存在"的派生量，用 `std::numeric_limits<double>::quiet_NaN()` 作为"未提供"哨兵，并通过 `has/get/set` 三件套强制调用方显式确认可用性。不同来源的 `PathPoint` 只会携带其来源天然具备的派生量：
  - `kappa`（对外统一的几何口径，不随方向签名）：`Path` 上由 `Path::finalize()` 的角度差分估计填充（逐点窄窗，内部中间量）；交付轨迹与 `Trajectory(Path)` 补全轨迹上由 `Trajectory::finalizeKappa()` 用加宽窗 `Trajectory::ComputeWindowKappa` 统一填充（2026-09-21 起），窗口不足的点保持未设置；
  - `kappa_kinematic`（运动学口径 tanδ/L）：仅供内部动力学相关消费，有 `delta` 的点由 `Trajectory::finalizeKappa()` 一并填充；与 `kappa` 的逐点差异即几何-运动学自洽性诊断信号（倒退段还存在方向符号约定差异）；
  - `v` / `delta`：来自 `NmpcSolver::ToPath()` / `pruneShortestSegment()` 对优化状态的回填；
  - `a` / `delta_dot`：来自上述 NMPC 方法对优化控制的回填，且每段最后一个点通常没有对应控制量，因此保持未设置；
  - 直接从 proto 反序列化或由 `Pose` 构造的 `PathPoint` 则全部派生量均未设置。
- **当前应对方式**：
  - 所有下游读取前必须先调用 `hasXxx()` 判断，例如 `PathToOcpConverter::interpolateAtArcLength` 在读取 `kappa` 时会对端点分别调用 `hasKappa()`，缺失时回退为 `0.0`；`Visualizer` 的 Path 详情画布在读取 `kappa` 前同样先 `hasKappa()`（轨迹对比画布自 2026-09-21 起改由 `Trajectory::ComputeWindowKappa` 按几何量统一计算，不再读取该字段）。
  - 如果下游确实需要给没有 `kappa` 的 `PathPoint` 补曲率（例如 NMPC 输出），可以将其重新组织为 `Path` 并调用 `Path::finalize()`，由 `Path` 统一批量估计曲率。
- **后续解决计划**：暂无。这是 `has/get/set` 设计本身的预期行为，不是缺陷；后续新增消费 `PathPoint` 派生量的代码时，应继续遵守"先 has 后 get"的契约。
- **来源**：早期 Pose/PathPoint 重构收尾审计。

### NMPC data1 交付轨迹的几何伪影：几何 κ 尖峰与 xchk 分叉同源（与是否收敛无关）

- **现象**：`main.cpp` 曲率统计中，NMPC data1 的交付轨迹 `kappa[geom]` 出现远超物理上限的尖峰，而 `kappa[kin]` 全部在限内（×1.00）——**Release 收敛解**（"NMPC converged"）实测 max 0.4545（×2.64）、xchk（驱动段过滤后，过滤规则见 `docs/interfaces.md` 2026-09-21 `LogKappaStats` 条目）0.0942（×0.55，argmax i=117 v=-0.769 m/s、geom=0.267 vs kin=-0.172，行驶速度下几何与转向反向）；Debug 未收敛 last-iterate 上更极端（max 5.41 / p99 2.68，尖峰主体集中在蠕行段、被驱动段过滤按设计排除）。两种求解结局下尖峰位置同源（换挡/分段边界附近的同一段伪影几何）。
- **根因**：交付轨迹在换挡/分段边界附近的几何抖动（非物理可执行的朝向突变），运动学量（δ）并未跟踪该几何——这是真实几何-运动学不自洽，与"停驻区 δ 与几何解耦"的良性现象不同类（后者发生在 v≈0 且 geom 不形成持续尖峰）；与求解是否收敛无关（Release 收敛解同样携带），NMPC 收敛性本身是另一既有问题，此处仅登记其交付几何的判读口径。
- **当前应对方式**：以 `kappa[xchk]` 作为该类伪影的量化告警——iLQR 四数据集实测 ≤0.25× κ_max，NMPC data1（0.55×）显著超出；MINCO_THETA_S data6/3 读数 0.7× 的候选解释是低 ṡ 区 δ 经 ε_g 正则化失真（README §2 注脚与 MINCO_THETA_S cusp 条目），两类读数须按算法链路分别判读；不对输出做几何滤波（避免掩盖求解层问题）。
- **后续解决计划**：单独立项排查（候选：分段边界处的状态跳变、低速段 θ 变化与 v·tanδ/L 不同步——与既有"新暴露的现象"条目同址）；xchk 读数可作为该排查的验收指标之一。
- **来源**：2026-09-21 曲率双口径统一后的生产入口实测（main.cpp `LogKappaStats`，Release/Debug 双口径复测）。

### MINCO_THETA_S data1 预处理在 Debug 构建下失败（Release 正常）：L-BFGS 的构建类型数值差异

- **现象**：同一份代码、同一份配置，MINCO_THETA_S 路径在 data1 上——Release 构建收敛
  （10.967 m / 4 段，"MINCO_THETA_S converged"），Debug 构建预处理阶段即失败
  （"MINCO_THETA_S preprocessing failed (max endpoint error 0.106293 m)"，逐位确定性复现）。
- **根因**：预处理 L-BFGS 的迭代轨迹对浮点求值路径敏感（-O0 vs -O3/`-march=native`
  下的 FMA 与向量化合约差异），终点误差恰好压在收敛阈值（0.1 m）附近，构建类型
  成为压线案的裁决者。属边界数值案例，非某次提交引入的逻辑回归（stash 全部未提交
  改动后 Debug 下逐位一致复现）。
- **当前应对方式**：MINCO_THETA_S 路径的端到端验证与调参一律使用 Release 构建；Debug 构建
  仅用于单元测试（单测中的 MINCO_THETA_S 用例不依赖该压线场景）。
- **后续解决计划**：如需 Debug 下也可复现生产行为，单独立项评估——候选方向：
  预处理终点容差按实测分布重标定、L-BFGS 求值核的浮点合约固定（`-ffp-contract=off`
  对业务目标的影响需 benchmark）、或预处理初值/权重去压线化调参。
- **来源**：2026-09-21 曲率双口径工作中三数据集 xchk 验证时发现（人工指出
  "MINCO_THETA_S data1 之前是能够优化出来的"后定位）。

### 项目级编译配置未启用 `-Wall`/`-Wextra` 等额外警告标志

- **现象**：`CMakeLists.txt` 中未配置任何 `-Wall`/`-Wextra`/`-Wpedantic` 或等价编译器警告选项；此前各阶段评审中"无新增编译告警"的结论均基于默认警告级别，可能遗漏一些本可被更严格警告捕获的问题（如隐式类型转换、未使用变量等）。
- **根因**：这是项目早期遗留的基线构建配置，不在早期 Pose/PathPoint 重构范围内；直接开启更严格警告可能会一次性暴露大量历史遗留告警，需要单独规划清理工作。
- **当前应对方式**：本次全局质量校验中不处理该基线配置变更；Dev Agent 在新增/修改代码时仍按现有规范保持逻辑清晰、避免明显可Warning的写法。
- **后续解决计划**：建议后续单独立项评估是否开启 `-Wall`/`-Wextra` 并将历史告警清零，避免与本次重构混为一谈。
- **来源**：一次全局质量校验（📝 建议，未采纳在该次审计中处理）。

### `ESDFMap::getDistAndGrad` 越界查询返回 `(0.0, Zero)`，会被碰撞校验误判为刚好在障碍物边界

- **现象**：在 `BSplineSmoother` 的 `SmoothsCurvedManeuverWithContinuousHeading` 测试中，车身外圆局部偏移后的圆心 `y≈7.01`，超出 `MakeEmptyEsdfMap()` 原地图 `max_y=7.0`，`ESDFMap::getDistAndGrad` 越界返回距离 `0.0`，被碰撞校验计算为 `intrusion = outer_radius + margin - 0.0 ≈ 0.67 m`，导致 `success=false`、L-BFGS 未启动。
- **根因**：`ESDFMap` 对越界坐标统一返回 `(0.0, Eigen::Vector2d::Zero())`，该哨兵值恰好与"距离障碍物边界 0 m"无法区分；车身 footprint 模型叠加转弯时的横向偏移后，圆心很容易落在测试地图边缘外。
- **当前应对方式**：
  - 单元测试与 benchmark 中构造的 ESDF/GridMap 必须完整覆盖被测车身包络，并留有一定余量；本次将 `MakeEmptyEsdfMap()` 的高度从 `100` 扩大到 `150`，使 `max_y` 从 `7.0 m` 提升到 `12.0 m`。
  - 真实数据 benchmark 直接使用 `OptimizeRequest.environment()` 构建 `GridMap`/`ESDFMap`，地图范围由上游保证覆盖车辆可行区域。
  - 碰撞校验在 `dist=0` 时仍按侵入处理，这是保守行为；若未来需要区分"未知/越界"与"真实零距离"，应在 `ESDFMap` 层引入独立哨兵（如 `NaN` 或可选返回值），但属于冻结接口变更，需单独评估。
- **后续解决计划**：暂无。当前在测试/使用侧保证地图覆盖范围即可；如后续在真实场景边界频繁触发误报，再讨论是否修改 `ESDFMap` 越界语义。
- **来源**：一次调试 `SmoothsCurvedManeuverWithContinuousHeading` 失败。

### OSQP CSC 矩阵必须严格按列号递增填充，否则 `osqp_setup` 报数据校验错误

- **现象**：`SpeedProfilePlanner` 首个测试 `PlansForwardStraightSegment` 中 `OsqpSolver::setup()` 返回 `exitflag=1`（`OSQP_DATA_VALIDATION_ERROR`），调试发现 Hessian `P` 的 `P_i` 中出现 `row > col`。
- **根因**：CSC 格式要求非零元按列顺序存放。实现 `P` 时曾因把同一循环内先填 `b_i` 列再填 `a_i` 列误当成列递增，但实际上 `a_i` 的列号（`n_points + i`）远大于后续 `b_{i+1}` 列号（`i+1`），导致 `P_p` 与 `P_i` 错位。
- **当前应对方式**：`SpeedProfilePlanner::solveQp` 中把 `P` 的填充拆为“先全部 `b` 列、再全部 `a` 列”两个循环；`A` 矩阵仍用 `std::vector<std::vector<std::pair<int, double>>>` 按列收集后统一排序输出，保证每列内行号递增。
- **后续解决计划**：暂无。新增通过 `OsqpSolver` 调用 OSQP 的代码时，应沿用“列优先、同列行号递增”的 CSC 构造方式，并在单元测试中覆盖 setup 成功路径。
- **来源**：一次调试 `SpeedProfilePlannerTest.PlansForwardStraightSegment` 失败。

### `RetriesWithDoubledCollisionWeightAndSucceeds` 测试含合谋参数，默认值变更时可能失效

- **现象**：该测试依赖 `weight_collision=10`（远低于默认 500）与障碍物位置 `(2.5, 1.1)` 恰好使首次优化碰撞校验失败、翻倍到 20 后成功。若 `VehicleFootprintModel` 参数、`collision_margin` 或 `outer_circle_radius_` 默认值发生变化，这个"恰好"条件可能被打破，导致测试误失败（首次直接成功）或误通过（重试后仍失败）。
- **参数收紧影响**：一轮调参将 `lbfgs_max_iterations` 默认值从 100 经多数据集验证后最终确定为 80，`lbfgs_max_linesearch` 确定为 20；断言已修复为 `EXPECT_GT(result.lbfgs_iterations, config.lbfgs_max_iterations)`，使断言随参数变化自动适应。当前语义为首次+重试两轮总迭代次数大于 80。
- **根因**：重试逻辑的正确性验证需要一个可控的"先失败后成功"场景，当前通过精心调谐的轻障碍物 + 低碰撞权重实现，参数间存在隐式耦合。
- **当前应对方式**：测试命名为 `RetriesWithDoubledCollisionWeightAndSucceeds` 并在注释中说明了场景构造意图；后续修改 `VehicleFootprintModel` 或 `BSplineSmootherConfig` 默认值时，需同步检查该测试是否仍按预期通过。
- **后续解决计划**：暂无。这是测试脆弱性（test brittleness）而非业务逻辑缺陷；若将来频繁因无关变更导致该测试失败，可考虑重构为 mock L-BFGS 求解器直接控制收敛/失败行为的白盒测试。
- **来源**：一次复审（📝 建议）。

### `AdaptiveResampler` 起始对齐补丁在 `n_pad=1` 时静默丢弃

- **现象**：当转向过渡极快（`t_steer ≤ delta_t_min`，对应角度差 ≤ 0.016 rad ≈ 0.9°）导致 `n_pad = 1` 时，`buildSteerPaddingSegment` 产生 0 个内部点、1 条 `delta_t`。`assembleFinalTrajectory` 因 `start_padding.points.empty()` 跳过整个起始补丁块，该条 `delta_t` 也随之丢弃。此时从 `initial_steer_angle` 到第一个打靶点 `delta` 的过渡时间未被记录在输出序列中。
- **根因**：`n_pad=1` 意味着整个转向过渡可在单步内完成（≤ 0.05s），补丁段没有内部桥接点的存在价值。但 `assembleFinalTrajectory` 的"空 points → 跳过整个起始补丁块"逻辑没有区分"不需要补丁"（角度差 ≤ epsilon）和"需要补丁但 n_pad=1"（角度差很小但非零）这两种情况。
- **当前应对方式**：实际影响极低。`delta_t_min` 有 `kSteerPaddingDeltaTMin = 0.05s` 下限约束，`n_pad=1` 仅发生在角度差 ≤ 0.016 rad 的场景，此量级下 NMPC 首步求解即可自然覆盖。当前代码依赖此事实，不做额外处理。
- **后续解决计划**：暂无。若未来下游 NMPC 求解器对首步时间精度要求提高，可考虑在 `assembleFinalTrajectory` 中为 `n_pad=1` 场景单独插一条兜底 `delta_t`。
- **来源**：一次复审（📝 建议）。

### Benchmark 管线组装代码在 `bench_adaptive_resampler.cpp`、`bench_differential_flatness_solver.cpp` 与 `bench_static_corridor_builder.cpp` 之间大量重复

- **现象**：`bench_adaptive_resampler.cpp`、`bench_differential_flatness_solver.cpp`、`bench_static_corridor_builder.cpp` 三个文件各自包含 ~150 行几乎相同的预处理管线各阶段组装代码（`DirectionToSign`、`ComputeMinEsdfDistAtPoint`、`BuildSpeedProfileInput`、`BuildDifferentialFlatnessInput`、`BSplineSmootherBenchmarkAccessor`；`BuildAdaptiveResamplerSegmentInput` 在两个文件中重复）。`bench_bspline_smoother.cpp` 因测试的是最上游阶段本身、无需构造上游管线，不在此列；`bench_preprocessing_pipeline.cpp` 已正确复用 `PreprocessingPipeline` 一体化调用，同样不存在此问题。
- **根因**：每个预处理阶段的 benchmark 都需要单独跑通前置管线以获取本阶段的输入数据，当前各 benchmark 独立实现了管线的上游部分，未抽取公共工具函数。
- **当前应对方式**：各 benchmark 独立维护自己的管线组装代码；基准测试均能正常运行。一次全局质量校验中已将上述公共工具函数提取到 `bench/bench_preprocessing_utils.h`，供 `bench_adaptive_resampler.cpp`、`bench_differential_flatness_solver.cpp`、`bench_static_corridor_builder.cpp` 三者复用。
- **后续解决计划**：已解决（一次全局质量校验）。
- **来源**：一次复审（📝 建议，未采纳，记录为后续技术债）；一次全局质量校验复审（📝 建议，发现遗漏 `bench_differential_flatness_solver.cpp` 并实际解决）。

### `PreprocessingPipeline::buildSpeedProfileInput` 与 `buildDifferentialFlatnessInput` 各自独立计算 B 样条基函数（重复计算）

- **现象**：`PreprocessingPipeline` 的两个 build 方法（`preprocessing_pipeline.cpp`）在对同一组 `dense_points` 构造 `SpeedProfileInput` 和 `DifferentialFlatnessInput` 时，各自独立调用 `buildKnotVector` 并逐点 `computeBasisAtU`，对同一组密集配点遍历了两遍、各做了一次完整的基函数求值。两者需要的导数阶数不同（前者需要 d1/d2，后者需要 d0/d1/d2/d3），但 knot vector 和 basis indices 完全相同。
- **根因**：当前设计以代码清晰度优先，两个 build 方法职责独立、各自完成自己的输入构造。理想情况下 `BSplineSmoother` 可在 `Result` 中提供预计算的 `BasisPack` 缓存，或管线在两个 build 方法间共享 knot vector + basis 中间结果。
- **当前应对方式**：维持现状，不做优化。离线后处理场景下两次遍历的额外开销可忽略。
- **后续解决计划**：若未来需要在线部署或性能敏感场景，可考虑在 `BSplineSmoother::Result`（已冻结接口）中新增预计算 `BasisPack` 缓存字段，或由 `PreprocessingPipeline` 在两个 build 方法间共享中间结果。该变更涉及冻结接口修改，需单独评估。
- **来源**：一次复审（📝 建议，不采纳，登记到 known-limitations）。

### `PreprocessingPipeline::run()` 中 `per_maneuver_outputs` 持有全部中间结果拷贝导致内存峰值

- **现象**：`PreprocessingPipeline::run()`（`preprocessing_pipeline.cpp`）将所有 maneuver 的 `smooth_result`（含 `dense_points` 全部子圆数据）、`speed_result`、`diff_flat_result` 均保存在 `per_maneuver_outputs` vector 中直到 `run()` 结束才释放。对于真实数据（数十个 maneuver，每个数百 dense_points），内存峰值可能达到数十 MB。
- **根因**：当前设计以代码清晰度优先——先收集全部中间结果再做统一的自适应重采样处理，逻辑简单直观。若改为逐 maneuver 立即构造 `AdaptiveResamplerSegmentInput` 并释放中间结果，可降低内存峰值但会降低代码可读性。
- **当前应对方式**：维持现状，不做优化。离线后处理场景下数十 MB 的内存峰值可接受。
- **后续解决计划**：若未来需要在线部署或内存受限环境，可考虑在处理完每个 maneuver 后立即构造 `AdaptiveResamplerSegmentInput` 并释放中间结果，而非全部攒到循环结束后再统一处理。
- **来源**：一次复审（📝 建议，不采纳，登记到 known-limitations）。

### `SQPSolver::assembleCostImpl` 产出的标量代价 `cost_value` 被丢弃，`computeMerit()` 仍独立调用 `CostTerm::evaluate()`

- **现象**：`CircleFootprintEsdfPenaltyCost::evaluateGradientAndHessian()` 在装配 QP 时一次性产出了 cost/gradient/hessian，但其中标量 `cost` 在 `assembleCostImpl` 中计算后即被丢弃；后续 `SQPSolver::lineSearch()` → `computeMerit()` 路径仍会逐步调用 `segment.cost->evaluate()`。对 `CircleFootprintEsdfPenaltyCost` 而言，这意味着每步 SQP 迭代中 `computeViolations()` 仍会被调用 2 次（装配 1 次 + merit 1 次），而非理论上的 1 次。
- **根因**：`QPData` 只存储梯度与 Hessian，没有保留 per-step 标量代价字段；`Trajectory` 也没有 per-step cost 缓存，`computeMerit()` 必须重新计算。
- **当前应对方式**：维持现状。此前一轮优化的范围是"补齐组合求值接口 + 消除装配阶段的重复查询"，merit 路径的重复查询属于超出范围的进一步优化机会；当前已从旧模型的每步 3~4 次 `computeViolations()` 降为 2 次。
- **后续解决计划**：若未来需要彻底消除 merit 路径的重复查询，可考虑扩展 `Trajectory` 增加 per-step cost 缓存字段，并让 `assembleCostImpl` 写入、`computeMerit()` 读取。该变更涉及 `Trajectory` 数据结构扩展与 `computeMerit` 重构，需单独评估，可能作为后续性能优化项落地。
- **来源**：一次复审（📝 建议，当时未处理，登记为后续优化机会）。

### `HPIPMQPSolver` 热启动求解失败后的缓存清空路径缺少单元测试覆盖

- **现象**：`HPIPMQPSolver::solve()` 在 `status != SUCCESS` 时执行 `clearWarmStartCache()`，保证脏解不会污染下一次求解。但当前没有测试用例构造一个必然失败的 QP（如不可行的硬约束组合）并验证后续正常 QP 的 `solve()` 仍能成功（证明缓存已被正确清空）。
- **根因**：此前新增的 4 个测试覆盖了 Happy Path（相同 QP 复用、维度不匹配退化、Partial Condensing 路径、SQP 集成），但未覆盖失败清空缓存的 Sad Path。
- **当前应对方式**：代码逻辑本身正确（失败 → `clearWarmStartCache()` → 返回错误码），人工审查已确认该路径不会被绕过；缺少的测试用例不影响功能正确性。
- **后续解决计划**：后续战术改动中可补充 `HpipmWarmStartClearsCacheOnFailedSolve` 测试用例。
- **来源**：一次复审（📝 建议，不阻塞收敛，登记到 known-limitations）。

### `HPIPMQPSolver::totalIterations()` 跨多次 solve 累计语义缺少单元测试覆盖

- **现象**：`totalIterations()` 是后续新增的公开接口，仅在 benchmark 中被间接使用（读取差值计算单次 solve 的 IPM 迭代数），没有单元测试验证其跨多次 `solve()` 调用的累计行为是否正确。
- **根因**：`totalIterations()` 的实现极简（成功时 `total_iter_ += last_iter_`），Dev Agent 判断单独为其写测试的投入产出比不高。
- **当前应对方式**：benchmark 中已通过 `totalIterations() - total_iter_before` 间接验证了单次 solve 的迭代计数；跨多次 solve 的累计语义依赖代码审查确认正确。
- **后续解决计划**：若未来 `totalIterations()` 的实现逻辑变复杂（如引入重置/溢出处理），应补充单元测试。
- **来源**：一次复审（📝 建议，不阻塞收敛，登记到 known-limitations）。

### `Constraint`/`CostTerm` 去虚拟化（`std::variant`）已评估不采纳

- **现象**：曾尝试将 `third_party/StcSQP` 的 `Constraint`/`CostTerm` 从虚函数多态迁移到 closed-set `std::variant`，并改造 `StageSegment`/`SQPSolver` 全部分派点使用 `std::visit`。实现已编译、测试通过，但 `third_party/StcSQP/bench/bench_performance_profiling.cpp` 的 Release 端到端基准（`BM_Data3RealScenario_MultiSegmentBicycleCorridor`，data3.json 全段，N=493）显示：variant 实现（mean ~802 ms）与 HEAD 原始虚函数实现（mean ~726 ms）处于同一数量级，variant 没有可解释的性能提升。
- **根因**：真实泊车场景的总耗时主要由 HPIPM IPM 求解、CasADi 凸走廊 Jacobian 计算、RK4 动力学线性化占据，约束/代价接口的分派开销在端到端耗时中占比过低；`-march=native` 与 OpenMP 并行化已使虚函数调用本身的延迟被进一步摊薄。
- **当前应对方式**：经 Dev Agent 实现 + Review Agent 评审（确认 🚨=0 ⚠️=0），最终结论为**不采纳**。在一次全局质量校验中，人工确认选择路径 A：已将 `third_party/StcSQP` 的 `Constraint`/`CostTerm`/`StageSegment`/`SQPSolver` 相关代码真正回退到之前版本完成时的虚函数 + `clone()` 池版本，从工作树中移除了 `constraint_variant.h`/`cost_variant.h`，并同步恢复了主仓库 `src/core/NMPC/nmpc_solver.cpp`、`path_to_ocp_converter.cpp` 及相关测试/benchmark 的调用方式。当前代码库 100% 运行在虚函数机制上，与文档描述一致。
- **后续解决计划**：本次评估结论与回退动作已登记在 `docs/interfaces.md`、`docs/known-limitations.md` 与 `third_party/StcSQP/design_document.md` 中，避免未来重复调研同一个问题。若未来硬件架构或求解器构成发生重大变化（如引入 GPU 加速使分派开销占比上升），可重新评估。
- **来源**：一次评估（已关闭，不采纳）；一次全局质量校验的回退动作。

### 四数据集 NMPC 均未在 300 次迭代内完全收敛

- **现象**：在四个目标真实数据集（`20260525202558684/data3.json`、`20260605220906669/data1.json`、`20260605220906669/data7.json`、`20260608184048757/data6.json`）上，使用默认 `NmpcSolverConfig`（`max_iter=300`、`use_line_search=false`、静态走廊默认开启）运行完整后处理链路，NMPC 均未触发 `converged` 标志，最终返回末次迭代轨迹。
- **根因**：
  - 真实泊车场景 maneuver 较多、OCP 总步数大，SQP 在 300 次迭代内无法将 KKT 残差压到收敛阈值；
  - 尝试启用 `max_theta_deviation_from_ref` θ 信赖域、调整 `esdf_penalty_weight`、切换 `use_line_search`、提升 HPIPM 软约束 L2 权重等参数均未带来收敛突破，部分参数反而触发首迭代失败或导致终端精度恶化；
  - `data6.json` 的静态走廊 hard 约束与 Warm Start 存在不兼容，导致首迭代 QP 不可行；`data3.json` 的静态走廊过紧导致优化后长度异常增加且存在侵入。
- **当前应对方式**：
  - 接受“未完全收敛但返回可用末次迭代”作为当时的可收尾结论；
  - 在 `NmpcSolver::solveOcp()` 中实现混合求解策略：先尝试 hard-only 静态走廊，再尝试 HPIPM 原生软约束（`ns > 0`，`L2` 权重 `1e5`），然后 dynamic-ESDF，三者均不满足统一质量门时返回空轨迹，由 `PostProcessor` 关闭静态走廊重试或最终回退到预处理轨迹；
  - 制定量化准出判据：优化后 maneuver 数不增加、总路径长度相对增幅不超过 +5%、最大侵入深度不超过 0.02m、终端误差（若启用）不超过 0.1m/1°、曲率无明显异常跳变；四数据集均满足；
  - `data3.json` 通过关闭静态走廊重试，路径长度从 24.582m 降至 23.514m（-4.34%），最大侵入深度 0m，终端误差 0.0152m/0.11°；
  - `data1.json` 采用 soft-corridor 模式，路径长度从 12.988m 降至 12.476m（-3.94%），最大侵入深度 0m，终端误差 0.0492m/0.05°；
  - `data7.json` 因初始猜测已超出 hard 走廊边界，直接采用 ESDF 模式，路径长度从 18.744m 降至 18.708m（-0.20%），最大侵入深度 0m，终端误差 0.0254m/0.45°；
  - `data6.json` 在 hard/soft/ESDF 三种模式下均无法满足质量门，最终回退到经 BSplineSmoother 碰撞预推的预处理轨迹，长度 36.859m（-0.01%），最大侵入深度 0m，终端误差 0m/0°。
- **后续解决计划**：后续收尾阶段可评估是否将“提升 NMPC 收敛率”作为遗留技术债继续优化；候选方向包括：更大 `max_iter`、分段级联求解、针对未收敛场景继续细化代价权重/信赖域调参，或探索更鲁棒的终端约束机制。HPIPM 软约束禁用 partial condensing 导致的耗时问题（`data6.json` 约 20s）也列为后续性能优化项。
- **来源**：一轮四数据集调参实测、补充迭代（HPIPM 软约束 + 混合求解策略）、续补充迭代（ESDF 质量门 + 预处理兜底）。

### 主仓库业务日志宏与 `third_party/StcSQP` 内部日志宏重定义

- **现象**：同时包含 `src/util/logger.h`（业务层日志宏）与 `third_party/StcSQP/src/core/logger.h` 的翻译单元（典型如 `test/preprocessing_pipeline.t.cpp`，通过 `nmpc_solver.h` 间接引入两套头文件），编译时出现 `LOG_TRACE`/`LOG_DEBUG`/`LOG_INFO`/`LOG_WARN`/`LOG_ERROR` 宏重定义警告。
- **根因**：两套日志系统各自独立定义同名宏导致的长期结构性问题，非近期改动引入。
- **当前应对方式**：这是一个已知的非阻塞性编译警告，不影响功能正确性；已在此前一次全局质量校验中登记，避免未来被误判为新增回归。
- **后续解决计划**：未来可通过统一日志抽象层、命名空间化宏前缀或调整头文件包含顺序来解决；属于跨仓库集成层面的长期技术债务，不在本次全局校验范围内。
- **来源**：一次全局质量校验评审（📝 建议）。

### HPIPM 原生软约束（`ns > 0`）禁用 partial condensing，导致 soft-corridor 场景求解耗时显著增加

- **现象**：`NmpcSolver::solveOcp()` 在 `data6.json` 上启用 HPIPM 原生软约束（`ns > 0`）后，300 次 SQP 迭代耗时约 37s；而无软约束的 ESDF 模式（`ns == 0`）在同样数据集上仅需约 10s。耗时差异主要源于 HPIPM 在 `ns > 0` 时无法使用 partial condensing。
- **根因**：
  - `third_party/StcSQP/src/qp/hpipm_solver.cpp` 原已实现 `use_partial_condensing = (cond_N > 0 && cond_N < N && ns == 0)`，明确在 `ns > 0` 时回退到无凝聚路径；
  - 补充迭代中曾尝试移除 `&& ns == 0` 条件以启用 partial condensing + 软约束，但 `third_party/StcSQP/test/test_qp_solvers.cpp` 中的 `QPSolvers.HpipmPartialCondensingMatchesDenseLDLTWithSoftConstraints` 测试失败，确认当前 HPIPM/StcSQP 版本不支持该组合。
- **当前应对方式**：
  - 保持 `ns > 0` 时禁用 partial condensing；
  - 在 `NmpcSolver::solveOcp()` 中为 soft 模式设置 `max_iter = min(config_.max_iter, 150)`，将 `data6.json` 耗时从约 37s 降至约 20s，同时保持优化质量（31.331m，最大侵入深度 0m）。
- **后续解决计划**：若未来升级 HPIPM 或 StcSQP 后支持 partial condensing + 软约束，可重新评估是否开启；或改用自定义二次惩罚代价替代 HPIPM 原生软约束，以保留 partial condensing 加速。
- **来源**：一轮调参补充迭代调试。

### 终端位姿硬约束在 StcSQP/HPIPM 当前接口下难以实现

- **现象**：曾尝试通过 `TerminalPoseConstraint` 在最后一段最后一步施加 `|x_N - x_goal| <= 0.1m`、`|theta_N - theta_goal| <= 1°` 的 box 约束；在真实数据集及合成多段测试（如 `PreprocessingToOcpConverterTest.SplitsCorridorAcrossSegmentsWithoutFirstIterationFailure`、`EndToEndSwitchbackManeuver`）上均触发 HPIPM 首迭代失败/UNKNOWN_ERROR。
- **根因**：StcSQP 的 `HPIPMQPSolver` 按单一 `ng_max` 构造所有阶段的普通约束维度，而终端约束仅作用于最后一段；对非最后一段无论填充零行还是引入冗余约束，都会破坏 HPIPM 内部数值条件，导致 QP 求解失败。
- **当前应对方式**：回退硬约束实现，改为通过高终端代价权重（`terminal_position_weight = terminal_heading_weight = 1e4`）将终点误差压到目标范围；`apa_tune_post_processor` baseline 变体已采用该权重，`data1`/`data7`/`data3(ESDF)` 的终端位置误差均 < 0.05m、航向误差均 < 0.5°，满足 `< 0.1m / 1°` 验收指标。
- **后续解决计划**：若未来 StcSQP/HPIPM 支持每阶段独立 `ng` 或更友好的阶段约束接口，可重新引入硬终端约束；当前通过代价权重方案已满足数据验收。
- **来源**：一轮调参延续（终端精度调参）。

### `data6.json` 通过预处理轨迹兜底满足质量门

- **现象**：在 `apa_tune_post_processor` baseline 变体（`terminal_weight = 1e4`、质量门含终端误差）下，`data6.json` 的 soft-corridor 结果因 `max_intrusion_depth = 0.7272m` 与终端误差超标被质量门拒绝；回退到 ESDF 模式后得到 `max_intrusion_depth = 0.7319m`、`terminal_pos_err = 0.1986m`、`terminal_head_err = 11.60°`，仍不满足目标。
- **根因**：`data6.json` 场景对 ESDF 软代价权重/安全裕度敏感，当前 `esdf_penalty_weight = 500` 与 `esdf_safety_margin = 0.2m` 的组合不足以在关闭静态走廊后同时保证无碰撞与高精度终点；实验性将 HPIPM 软约束 L2 权重提升到 `1e6` 可将侵入压至约 0.03m，但终端误差恶化到约 1.03m/20°，无法同时满足侵入与终端精度。
- **当前应对方式**：在 T2 续补充迭代中将统一质量门扩展到 dynamic-ESDF 模式。当 `data6.json` 的 hard/soft/ESDF 三种模式均不满足质量门时，`NmpcSolver` 返回空轨迹，`PostProcessor` 最终回退到经 BSplineSmoother 碰撞预推的预处理轨迹（`z_ref`）：长度 36.859m（相对初始路径 -0.01%）、最大侵入深度 0m、终端误差 0m/0°，满足全部量化准出判据。
- **后续解决计划**：`data6.json` 当前依赖预处理轨迹兜底，未获得 NMPC 优化带来的路径缩短收益；若未来需要在该数据集上实现 NMPC 收敛，可继续探索：更大 `max_iter`、分段级联求解、调整 `esdf_penalty_weight`/`esdf_safety_margin`、或更鲁棒的终端约束机制。
- **来源**：一轮四数据集调参与续补充迭代（ESDF 质量门 + 预处理兜底）。

### `data3.json` 优化后 maneuver 段数未减少

- **现象**：`data3.json` 初始路径含 9 个 maneuver，优化后仍为 9 个 maneuver；优化前后方向序列为完全相同的 `后退/前进/...` 交替模式，最短 maneuver 长度约 0.996m，无相邻同向段可合并。
- **根因**：当前 `MultiStageOCP` 由 `PreprocessingToOcpConverter` 按 `z_ref` 速度符号固定分段，优化器只能在给定段结构内调整状态/控制，无法消除已有换向尖点；`NmpcSolver::ToPath()` 按 `segment_v_signs` 一对一还原，逻辑无 bug。
- **当前应对方式**：根因已在评审中记录；本轮验收将“优化后 maneuver 数不多于优化前”作为通过标准（`data3` 保持 9 段，未增加）。
- **后续解决计划**：若未来需要真正减少 maneuver 数，需在更上游改动，例如：允许优化器跨段合并同向短段、在预处理阶段基于几何/曲率阈值预合并冗余换挡、或引入 maneuver 数量惩罚代价。属于后续可选遗留项。
- **来源**：一轮调参延续（`data3` 段数分析）。


### MINCO K(T) 块三对角矩阵在段时长悬殊时条件数恶化（已知边界，设计文档已预见）

- **现象**：`MincoThetaSTrajectory`（`src/core/MINCO_THETA_S/minco_theta_s_trajectory.h`）在单条轨迹内混合极短段（如 0.05s）与极长段（如 30s）时，K(T) 条件数显著恶化，系数求解精度下降；单元测试 `ExtremeDurationsStayFinite` 以端点还原误差 < 1e-2 作为该退化场景的验收线（常规场景为 1e-9）。
- **根因**：K(T) 的导数行含 1/T_i^n 缩放，段时长比值悬殊导致各块量级差异大；局部归一化时间（τ=t/T_i∈[0,1]）只能将条件数与绝对时长解耦，无法消除段间时长比的影响（即 docs/MINCO_THETA_S.md 2.6.2 节"风险二"）。
- **当前应对方式**：`BlockTridiagonalSolver` 对每个 6x6 对角块使用部分主元 LU（`PartialPivLU`，2026-09-22 起；此前为完全主元 `FullPivLU`——火焰图实测每块双分解自占 8.4% 后按 profiling 建议降级，`ExtremeDurationsStayFinite` 与四数据集验收确认稳健性不受损），奇异块以对角线零元/非有限值检查显式抛 `std::runtime_error` 而非静默产生 NaN 解；块间传递用上一块的 LU 直接求解、不显式求逆。
- **后续解决计划**：后续机动融化功能会主动把冗余段时长压向极小值，若 `MincoThetaSSolver` 在该场景出现系数精度/收敛问题，应优先排查此来源；候选方向包括按段分组缩放、配合 `T_min` 软下限限制时长比，或在伴随梯度路径上做行均衡。
- **来源**：早期开发自测（评审时登记为已知边界）。

### ~~float ESDF 场下有限差分梯度对拍存在 ~1e-5 精度下限，两点中心差分无法达到 1e-6~~（已解决：ESDFMap 已切换 double 存储）

- **现象**：对依赖 `ESDFMap` 查询的代价/梯度类（如 `MincoThetaSEsdfPenalty`）做"解析梯度 vs 中心差分数值梯度"对拍时，两点中心差分在任意步长下都无法稳定达到仓库惯用的相对误差 < 1e-6 验收线：步长缩小被 float 噪声按 ~1/h 放大，步长放大被截断误差按 ~h² 放大，实测最优仅 ~1e-5 量级。
- **根因**：`ESDFMap` 以 float（`PhysicalDist`）存储并插值距离/梯度，单次查询噪声约为查询坐标 ×6e-8（float 24 位尾数），该噪声与查询点呈确定性锯齿关系而非光滑函数，任何有限差分都会将其放大；此外在符号距离场存在折点的栅格（如障碍物边界外侧第一个自由栅格）上，"双线性插值的梯度场"与"双线性插值距离场的真实导数"不一致（如直墙场景第一自由列梯度为 1.5 而非 1.0），解析链式法则与数值差分在这些区域会出现 O(场曲率) 的系统性偏差。
- **当前应对方式**：✅ 已解决。经性能实测确认 double 化代价可接受（查询持平、构造慢 15~25%、内存翻倍）后，`ESDFMap` 底层存储与插值计算已切换为 double（公开接口签名不变，见 `docs/interfaces.md` 变更记录 2026-07-20 条目），量化噪声消除，新增 `ESDFMapTest.BilinearQueryMaintainsDoublePrecision` 钉住 1e-13 精度。以下历史策略仍有参考价值：(1) 折点污染区（障碍物边界外侧第一个自由栅格）的梯度失真与存储精度无关，测试场景仍应避开；(2) 数值差分模板不得跨越 `max(0,C)^3` 的 C=0 折点（双精度下该效应反而暴露得更明显，历史上场景 B 曾因模板跨越舒适边界折点失败）。
- **后续解决计划**：无。若未来对更大坐标场景做数值梯度对拍，double 存储下常规两点中心差分即可达 1e-6。
- **来源**：早期开发期数值标定实验（当时评审记录的判断点 1/2）；double 切换为后续人工决策。

### 辛普森节点世界坐标必须含起点锚点偏移：相对位移与绝对坐标混用会把 ESDF 求值点整体平移出地图（已修复）

- **现象**：一次 MINCO_THETA_S 主求解器实现中，`computeSimpsonNodeData` 的逐节点世界坐标从 `(0,0)` 起累计（与段位移 `segment_displacements` 同一基准，后者本就是为不含起点的相对量设计的），而代价函数把节点坐标直接当作世界坐标喂给 ESDF 惩罚求值。起点锚点非零（如 `(1.05, 0.6)`）时，ESDF 求值点被整体平移，圆心落入墙内/地图外触发 `(0, 零梯度)` 哨兵非光滑区；表现为解析梯度与中心差分对拍在全部 8 个决策变量上出现 0.5%~8% 的系统性偏差（且代价量级正常、无 NaN，极具迷惑性）。
- **根因**：同一缓存结构里"相对位移"与"绝对坐标"两种语义共存，新消费方（ESDF 逐节点求值）误用了相对量。此前预处理器只消费段位移（相对量，显式加起点后使用），从未暴露该问题；教训是**凡涉及世界坐标的缓存字段，要么在产出侧统一为绝对坐标，要么在命名/注释上与相对量严格区分**，靠消费方自觉加偏移迟早会漏。
- **当前应对方式**：✅ 已修复。节点世界坐标改为从 `start_position` 锚点起累计（产出侧统一为绝对坐标），段位移保持相对量语义不变（指标计算显式加起点）；修复后解析梯度 vs 中心差分 8 变量全量对拍 < 1e-6。
- **来源**：开发期 FD 梯度对拍失败排查。

### ~~`MincoThetaSManeuverMelter::sampleToManeuvers` 每采样点 6 次 `evaluateSegment` 调用~~（已解决：批量求值接口落地，2026-09-22）

- **现象**：`src/core/MINCO_THETA_S/minco_theta_s_maneuver_melter.cpp` 的轨迹离散在 each 采样点分别调用 6 次 `MincoThetaSTrajectory::evaluateSegment`（θ/θ̇/θ̈/s/ṡ/s̈ 各一次），存在 6 倍函数调用开销。同一模式同样存在于 `MincoThetaSPreprocessor::evaluateCostAndGradient` 与 `MincoThetaSSolver::evaluateCostAndGradient` 的物理约束惩罚梯形积分循环（每个辛普森/采样点同样逐分量调用 6 次），且后者采样密度更高（`physics_samples_per_segment` 默认 5 点/段 × 段数）、主优化每次 L-BFGS 梯度求值都会触发，调用频次远高于 melter 的一次性离散。
- **根因**：`MincoThetaSTrajectory`（已冻结接口）当前只提供单阶导数查询，无"一次返回 0~2 阶全部导数"的批量接口；要消除该开销需扩展冻结接口。
- **当前应对方式**：✅ 已解决（2026-09-22）。`MincoThetaSTrajectory` 新增批量接口 `evaluateSegmentOrders02`（0~2 阶一次返回，三行基函数共享幂次链、无 pow 调用）与静态 `DerivativeBasisRows012`；`MincoThetaSSolver`/`MincoThetaSPreprocessor` 的物理约束采样并入辛普森偶数节点（新增"（物理采样数-1）整除辛普森子区间数"构造校验），前向求值产出的节点采样同时供物理惩罚/换挡点惩罚/ESDF 后缀反传消费；`minco_theta_s_trajectory_sampler.cpp` 同步切换批量调用。四数据集输出与基线逐位一致，交错 A/B 中位数耗时 −9%~−13%；变更记录见 docs/interfaces.md 2026-09-22 条目。melter 当前实现仅剩端点 0 阶查询（每机动段 4 次、冷路径），不在批量范围内。
- **来源**：一轮评审（📝 建议，不采纳并登记为后续优化机会）；一次全局质量校验评审（📝 建议，确认同一模式在 preprocessor/solver 中同样存在并补充登记）；2026-09-21 perf 火焰图（`evaluateSegment` 自占 16.4%）触发落地。

### `MincoThetaSPreprocessor` 与 `MincoThetaSSolver` 的代价装配存在成片结构性重复代码（后续战术改动机会，暂不处理）

- **现象**：`src/core/MINCO_THETA_S/minco_theta_s_preprocessor.cpp` 与 `src/core/MINCO_THETA_S/minco_theta_s_solver.cpp` 的 `evaluateCostAndGradient()` 中，"物理约束惩罚"梯形积分循环（约 60 行）与"段时长平衡约束"循环（约 25 行）逐字重复（仅代价累加变量名 `cost`/`j_s_prime` 不同）；`computeSimpsonNodeData()` 的核心离散逻辑与 `SimpsonUnitWeights()` 也高度重复（`SimpsonUnitWeights` 两文件完全一致）；角度归一化（wrap 到 $(-\pi,\pi]$）存在三处语义相同的独立实现：`MincoThetaSSolver::NormalizeAngle`、`src/core/collision_check.h` 的自由函数 `NormalizeAngle`、`src/core/iLQR/ilqr_reference_builder.h` 的自由函数 `WrapAngle`（iLQR 模块后新增，NMPC 路径另有 `third_party/StcSQP::math_util::NormalizeAngle`）。
- **根因**：`MincoThetaSSolver` 在 `MincoThetaSPreprocessor` 落地之后新增，复用同一套决策变量布局与代价装配模式，但两者是各自独立的 `protected` 方法，未抽取公共基础设施（与 bench 管线组装代码曾经重复、后提取到 `bench/bench_preprocessing_utils.h` 解决的是同一类模式）。
- **当前应对方式**：维持现状（全局质量校验评审 📝 建议，本轮不采纳）。不影响正确性——两处实现经独立单元测试与有限差分对拍验证一致；但增加了同步维护成本：若未来修改物理约束惩罚公式或辛普森积分方案，需同时改两处，遗漏会导致两者静默产生不一致的梯度公式。本轮不处理的原因：两者调用签名不完全相同（`MincoThetaSSolver` 额外需要 ESDF 惩罚与节点世界坐标），公共接口形态需要专门设计，且涉及两个已冻结接口类的内部重构，不适合在全局质量校验的修复轮次中仓促落地。
- **后续解决计划**：后续战术改动中可提取共享的 `namespace minco_theta_s_cost_shared` 或独立工具类，封装"物理约束惩罚积分""段时长平衡惩罚""辛普森权重/节点求值"三段逻辑，供两个求解器共同调用；设计时需同时满足两者的签名需求。
- **来源**：一次全局质量校验评审（📝 建议，不采纳本轮处理并登记为技术债）；后续一次全局质量校验复核确认三处角度归一化实现仍建议维持现状（提取公共工具的收益低于跨模块新增依赖的成本），仅补充登记 iLQR 模块新增的第三处同语义实现 `WrapAngle` 以保持记录完整性。

### ~~`MincoThetaSManeuverMelter` 的 PIVOT 处理"冻结位置+清零速度"与自行车模型自相矛盾~~（已解决）

- **现象**：~~`MincoThetaSManeuverMelter::meltAndPrune`（[src/core/MINCO_THETA_S/minco_theta_s_maneuver_melter.cpp](../src/core/MINCO_THETA_S/minco_theta_s_maneuver_melter.cpp)）对判定为 `MincoThetaSMeltClass::PIVOT` 的 Maneuver，会把该段全部采样点的 $x,y$ 压平到段首点坐标、$v,a$ 强制清零，但 $\theta,\delta,\dot\delta$ 原样保留（沿用 `topology_cleaner` 第一遍的 PIVOT 重置语义）。这意味着输出结果里同一个 Maneuver 内 $v\equiv0$ 但 $\theta$ 却在变化。~~
- **根因**：~~这与整套 MINCO_THETA_S 实现唯一承认的运动学方程——$\dot\theta=v\tan\delta/L_{base}$（`docs/MINCO_THETA_S.md` 2.2 节，`BicycleKinematicsExtractor::extract`）——直接矛盾：$v=0$ 时 $\dot\theta$ 必须恒为 0，不论 $\delta$ 取值如何。这不是"车辆缺少某种硬件能力所以做不到"的问题，而是在数学上违反了系统自己定义的运动学关系；哪怕车辆具备原地转向能力（如独立轮毂电机），只要仍遵循这套 $\theta$-$s$/阿克曼参数化输出状态量，"$v=0$ 且 $\dot\theta\neq0$" 也不是这套模型能产出的合法解。该处理是从 `util::topology_cleaner`（服务于差速/滑移转向语境，天然支持原地旋转）不加区分地照搬到纯阿克曼模型下产生的不自洽，迁移到 MINCO_THETA_S 时没有重新审视这个约定在纯阿克曼模型下是否仍然物理自洽。~~
- **一个重要的旁证**：`meltAndPrune` 动手前，PHR-ALM 收敛出的 $\theta(t),s(t)$ 多项式轨迹本身必然满足 $\dot\theta=v\tan\delta/L$（因为 $v,\delta$ 是从 $\theta,s$ 反解出来的，不可能自相矛盾）。也就是说"$|\Delta s|$ 很小但 $|\Delta\theta|$ 较大"这一几何事实，在真实阿克曼车辆上对应的物理行为很可能是**一次压缩到极短时间/极小空间内的"多点掉头"式微动**（前进一点点、打死方向盘、倒退一点点，如此往复，净位移趋近于 0 但朝向已调整），是标准前轮转向车能做到的真实动作，不需要特殊硬件；真正引入物理不自洽的是 `meltAndPrune` 把这段本来自洽的微小折返轨迹强行拍扁成"定点+速度清零"这一步。
- **当前应对方式**：✅ 已解决。`meltAndPrune` 已彻底移除 PIVOT 分支的位置压平与 $v,a$ 清零逻辑：`PIVOT` 收窄为纯分类标签（`MincoThetaSManeuverMeltInfo::classification`）+ 输出 `Path` 上的 `Direction::PIVOT` 方向标签（单独保留、不参与合并），不再改写任何采样点的 $x,y,v,a,\delta,\dot\delta$——直接保留 PHR-ALM 连续优化产出的真实折返轨迹。`direction` 选择保留改写为 `Direction::PIVOT` 而非保持原方向，理由：`ReconstructPath` 对该方向既不剔除也不合并，保留标签可维持这段微动机动的拓扑独立性与 `pivot_count`/可视化等下游观测能力，且改动面最小；该选择已登记 [docs/interfaces.md](../docs/interfaces.md) 变更记录。单元测试层面：重写 `PivotSegmentIsPreserved` 为"与阈值压到不可能触发 PIVOT 的对照组逐位一致"的数据不改写校验，新增 `PivotSegmentSatisfiesBicycleKinematics` 钉住修复后任意采样区间满足 $\dot\theta\approx v\tan\delta/L_{base}$（有限差分梯形近似，容差 5e-3 rad/s，实测偏差 ~5e-4）。
- **来源**：一次代码复核（用户提出，2026-07-22）；随后修复（2026-07-22）。

### `ReconstructPath` 兜底分支（全部段剔除时保留首段）在首尾段保护下不可达

- **现象**：`util::topology_cleaner` 的 `ReconstructPath` 含"所有 Maneuver 均被标记 UNKNOWN 时保留第一个段"的兜底分支，但 `MincoThetaSManeuverMelter` 的首尾段保护使首/末 Maneuver 永远不会被标记 MELTED，合法输入下该分支不可达，亦无测试能触发它。
- **根因**：兜底分支服务于 NMPC 侧无段保护的场景；MINCO_THETA_S 侧引入首尾段保护后该路径成为防御性死代码（对 MINCO_THETA_S 调用方而言）。
- **当前应对方式**：维持现状（不删除共享代码路径，NMPC 侧仍依赖该兜底）。若未来有人移除首尾段保护，该分支行为会变化而现有测试不会报警，届时需补充覆盖。
- **来源**：一轮评审（📝 建议，登记为低优先级技术债）。

### MINCO_THETA_S 路径四数据集验收的已知边界（data3 终点余量小、软惩罚残余碰撞、data6 耗时）

- **现象**：MINCO_THETA_S 路径（`PostProcessor::optimizeMincoThetaS`）在四数据集上全部收敛并满足验收门（碰撞 ≤ 0.02m、终点 ≤ 0.05m/1.5°），但存在三个值得记录的边界：
  1. `data3` 的终点位置误差 0.0456m，距 0.05m 判据仅约 10% 余量——MINCO_THETA_S 终点位置靠 PHR-ALM 外层乘子收紧，精度量级受软惩罚机制天然限制，与 NMPC 高终端代价权重的 µm 级精度不属同一机制；
  2. `data3`/`data6` 存在 0.012~0.015m 的残余碰撞深度——软惩罚平衡态稳定落在惩罚区边缘是 $\max(0,C)^3$ 形态在 $C\to0$ 梯度消失（∝C²）的固有特性（与上方"三次方碰撞惩罚在 `collision_margin = 0` 时存在近零梯度消失"条目同源），NMPC 侧迭代走廊硬约束则无此残余；验收前 `MincoThetaSConfig::weight_safe` 默认值已按 $C\propto1/\sqrt{W}$ 从 1.0 标定到 100.0（1.0 时 data3/data6 侵入 0.029/0.072m 超门），详见 [docs/MINCO_THETA_S.md](../docs/MINCO_THETA_S.md) 3.3 节；
  3. `data6`（M≈60 段，决策变量 ~180）MINCO_THETA_S 耗时约 27s，为四数据集最慢，主要来自 L-BFGS 内层在大决策变量下的迭代开销；离线后处理场景可接受。
- **当前应对方式**：全部满足验收门，按现状接收；对比数据已记录到 [docs/MINCO_THETA_S.md](../docs/MINCO_THETA_S.md) 第三章。
- **后续解决计划**：若未来需要提高 MINCO_THETA_S 终点精度余量，可考虑增大 `max_outer_iterations`（当前 20）或收紧 `terminal_position_tolerance` 后按四数据集复测；若需要压耗时，候选方向是辛普森子区间数按段长自适应、或内层 L-BFGS warm start 复用外层迭代解（当前已部分复用）。
- **来源**：开发期四数据集验收实测（评审时有记录）。

### 生产场景层与测试/调参约定的 footprint 外圈行数不一致（既有问题，低优先级技术债）

- **现象**：`PlanningScene::init`（`src/scene/planning_scene.cpp:33-35`）构造 `VehicleFootprintModel` 时硬编码 `outer_row_num=2`，而四数据集验收测试与 `tool/tune_minco_theta_s.cpp` 均使用类默认构造（`outer_row_num=4`），`test/post_processor_minco_theta_s.t.cpp` 中的注释"与生产入口一致的 footprint 默认构造（233/2/4）"与生产场景实际取值并不一致。两套约定下优化结果存在 ~1% 量级的路径长度差异（如同为 data7 默认参数：场景入口 13.751 m vs 调参工具 13.866 m），其余指标（段数/收敛/合法性）一致。
- **根因**：场景类创建时选定了与类默认值不同的外圈行数，后续测试/调参体系均以类默认值（4 行）为准，两处从未对齐。
- **当前应对方式**：维持现状。四数据集验收、运动学标定与后续调参结论全部建立在 233/2/4 约定上（`docs/MINCO_THETA_S.md` 第四章已注明该约定）；生产入口的 233/2/2 行为同样收敛且合法，但数值不可与验收表直接对比。
- **后续解决计划**：建议后续战术改动统一两处 `outer_row_num` 取值（倾向对齐到验收约定的 4 行，并同步修正验收测试中的过期注释），统一前任何"生产入口 vs 验收表"的数值对比都应注明口径。
- **来源**：调参交叉核对（2026-07-22）。

### 换挡曲率爆炸：θ-s 参数化缺少"ṡ=0 ⇒ θ̇=0"约束（已通过三件套根治，含完整权衡记录）

- **现象**：MINCO_THETA_S 产出轨迹在换挡点邻域 κ=tanδ/L 峰值达 28~170（车辆物理上限 ~0.172），绘图上呈 ±π/2 的 δ 翻转尖峰；分阶段统计确认预处理（211/545 点超标）→ 主求解（344）→ 融化（215/416）全链路携带，原始 Hybrid A* 路径本身仅骑行于 ~0.186（不超 8%），问题为 MINCO_THETA_S 内部引入。
- **根因**：换挡点 ṡ 必然过零（s(t) 反转的数学必然），θ-s MINCO_THETA_S 把 θ(t)/s(t) 作为独立多项式优化，缺少"ṡ=0 ⇒ θ̇=0"的有效约束——硬边界加不了（内部航点只有 0 阶自由变量），`C_δ` 的 max(0,C)³ 形态在该处梯度 ∝C² 消失（实测违反 C~1e-3、加权惩罚 ~1e-6）。**微段级 |Δθ|/|Δs| ≤ 0.19 完全合规**证明宏观几何没变紧，尖峰是时间参数化把朝向变化涂抹在 ṡ≈0 邻域所致，与浮点精度无关。
- **权衡记录（重要）**：单纯加重 `weight_steer_angle`（1e4~1e6）无效且破坏段数/长度/预处理收敛；hinge 形态 C_δ 虽能压垮 κ，但**机动融化正是利用 ṡ≈0 且 θ̇≠0 的 pivot 压缩实现的，与转向绑定根本对立**——任何有效 C_δ 权重都显著牺牲融化收益（data1 2→4 段、长度 +10~50%）。最终解是组合而非单参数：hinge（主求解 wsa=15.0、预处理关闭）+ 换挡航点 θ̇² 点态惩罚（wct=200.0，不改全局地形、实测助融）+ 停驻窗口合法化后处理 + weight_safe 600.0 配套 + 运动学门转向残差阈值按 MINCO_THETA_S 轨迹族重标（0.02→0.05）。
- **当前应对方式**：✅ 已根治（见 [docs/MINCO_THETA_S.md](../docs/MINCO_THETA_S.md) 3.6 节与 [docs/interfaces.md](../docs/interfaces.md) 变更记录）：四数据集全程 κ ≤ 0.178（上限 ~1.03 倍）、|δ̇| ≤ 0.4 rad/s、段数不增于原始路径、长度缩短 11~19%、合法性三门全过。
- **遗留边界**：`ApplySteerPadding` 只处理净 Δθ ≤ 0.02 rad 的停驻窗口；净旋转更大的真实 pivot（如贴墙 K 字掉头）对普通阿克曼车辆只能以多点掉头合法执行，光滑 θ-s 参数化无法表达——需要多点掉头合成时应在更上游（分段器/前端）处理，当前如实跳过并计数。
- **来源**：一次可视化复核（κ 绘图尖峰）引发的分阶段诊断与方案迭代（2026-07-22）。

### 原始 Hybrid A* 路径以 ~8% 超车辆物理上限的曲率骑行（预处理关闭 C_δ 的直接原因）

- **现象**：四数据集原始输入路径的最大曲率（circumcircle 估计）为 0.1725~0.187，而车辆 max_kappa=tan(0.48)/3.0≈0.172——data1/data3/data7 的前端路径以超上限 ~8% 的曲率骑行（data6 恰好压线）。
- **根因**：前端 Hybrid A* 的曲率限值与 MINCO_THETA_S 运动学配置（δ_max=0.48）不完全一致（或 circumcircle 估计的固有噪声），预处理粗优化的逐段终点跟踪又以该路径为跟踪目标。
- **当前应对方式**：`MincoThetaSConfig::pre_weight_steer_angle=0.0`（预处理关闭 C_δ）——否则 hinge C_δ 与终点跟踪冲突导致预处理收敛失败（实测 endpoint error 0.11~0.29 m）；合法性由主求解的 hinge C_δ（wsa=15.0）在优化后段保证，最终轨迹 κ ≤ 0.178 不再继承前端的超限。
- **后续解决计划**：若未来需要预处理阶段也具备转向约束，应先将 segmenter 锚点或 J_pre 跟踪目标按 max_kappa 过滤/软化，而非直接对原始路径施加 C_δ。
- **来源**：换挡曲率补救调参（2026-07-22）。

### 运动学可行性校验的转角残差对换挡尖点假阳性（已通过低速跳过解决）

- **现象**：`Trajectory::validate()` 的梯形配点残差门（δ̇=δdot）直接应用于 MINCO_THETA_S 产出轨迹时，四数据集全部误判为运动学不可行（`max_kinematic_steer_residual` 恒达 ~3.14 rad ≈ π），而同一轨迹的位置/航向/速度残差仅 1e-14 m / 0.13° / 1.5e-5 m/s，物理上完全自洽。
- **根因**：θ-s 参数化下 δ=atan(L·θ̇·ṡ/(ṡ²+ε_g)），换挡尖点（ṡ→0）附近 δ 可在 atan 值域（±π/2）内跳变——这是参数化的固有奇异特征而非轨迹不可行：近零速度下 θ̇=v·tanδ/L≈0，δ 取任何值都不影响车辆运动，δ/δ̇ 在该区域不承载可行性信号。相邻采样点跨越该跳变时，梯形公式（端点导数平均）与真实积分之差是截断伪影，与 dt 门覆盖的"长 Δt 截断主导"属同一类问题。
- **当前应对方式**：✅ 已解决。`TrajectoryValidationConfig` 新增 `kinematic_low_speed_epsilon`（默认 0.05 m/s）：相邻两点 |v| 均低于该值时跳过转角残差评估；位置/航向/速度残差在低速下照常评估（"v≡0 但 θ 变化"类矛盾仍由航向残差检出），行驶速度下的 δ 跳变仍被拒绝（`SteerFlipAtDrivingSpeedIsRejected` 与 `CuspSteerFlipAtStandstillIsNotPenalized` 两个对照测试钉住两侧语义）。标定依据见 [docs/interfaces.md](../docs/interfaces.md) 变更记录。
- **后续解决计划**：暂无。若未来需要覆盖"停驻期间方向盘实际打角速度是否超限"（物理执行器约束，而非运动学一致性），应在 MINCO_THETA_S 求解侧的 C_δ̇ 物理惩罚通道核查，而非用采样域梯形残差。
- **来源**：调参基线实测（批次 1）。

### 调参方向实测否决记录（MINCO_THETA_S 路径）

- **`epsilon_time`（0.05/0.1）**：data3/data6 碰撞深度 0.027~0.069 m 超出 0.02 m 质量门被直接拒绝——时间正则增强会压缩段时长，间接放大 ESDF 惩罚区的停留违约；**不要**为压缩时长单独调大该权重。
- **`weight_jerk_theta`（5/20）**：四数据集长度多数变长、data6/data7 段数恶化；角跃度权重不是削减段数/长度的有效杠杆。
- **`weight_jerk_s` ≥10**：data6（M≈60 段）段数从 4 回升到 6——过强的纵向抗点头会阻碍该数据集的段间压缩，存在收益拐点。
- **`weight_gear_cusp` 5000**：全面恶化（换挡点过死，data3 回到 9 段）；1000（原默认）也过死（data7 保持 4 段、data6 长度超基线）。
- **melter 两阈值（melt_arc 0.05~0.20 / melt_heading）**：连续优化已把冗余段 |Δs| 压到远小于 0.05 m，阈值在该区间不敏感，无需调整。
- **来源**：四批次 25 组变体扫描。

### `Config` 基类约 80% 字段为 NMPC 专有，`MincoThetaSConfig` 继承但不消费（架构级技术债，跨 Milestone）

- **现象**：`src/util/config.h` 的 `Config` 基类承载约 30 个字段，其中绝大部分（Cost 权重/轨迹跟踪/迭代步长等）只对 NMPC 有意义；`MincoThetaSConfig` 继承 `Config`（为复用场景基类 `std::unique_ptr<Config>` 的统一管理）但不消费这些字段，MINCO_THETA_S 的等价概念分布在 `MincoThetaSConfig` 自己的五个子结构体里。一个名为 `Config` 的基类实际上接近 `NMPCConfig` 的实现细节外泄。
- **当前应对方式**：接受现状（评审建议不阻塞收敛）；`MincoThetaSConfig` 继承带来的拷贝切片风险已另行修复（基类拷贝/移动收缩为 protected，见 `test/config.t.cpp` 静态断言）。
- **后续解决计划**：后续架构级变更时可考虑：(1) 将 `Config` 拆分为真正的共享子集（如仅含三组门禁阈值的 `TerminalGateConfig`）与 NMPC 专有子集；(2) 或让 `MincoThetaSConfig` 不继承 `Config`、各算法独立持有门禁字段，场景基类改为模板/variant 管理。两者均涉及 `NMPCConfig` 既有使用点的迁移，需单独立项评估。
- **关联既有模式**：`NMPCPlanningScene::nmpcConfig()` 与 `MincoThetaSPlanningScene::mincoThetaSConfig()` 同为基类 `Config&` 下行转换取回派生配置；MINCO_THETA_S 侧已改为委托构造期零转换捕获（`MakeMincoThetaSConfig` + `TypedMincoThetaSConfig`），NMPC 侧的 `static_cast` 为既有未加固点，当时未触动，可在对齐时一并处理。
- **来源**：一轮评审（📝 建议，不采纳本轮处理并登记为技术债）。

### `BicycleDynamics::hessians()` 未利用 Hessian 对称性减半计算（已知可优化点，评审建议不改动）

- **现象**：`src/core/iLQR/bicycle_dynamics.cpp` 的 `hessians()` 对全部 81 个 (i,k) 组合求二阶导元，包括对称对 (i,k)/(k,i)；利用 Schwarz 对称性（∂²f/(∂z_i∂z_k)=∂²f/(∂z_k∂z_i)）可只算上三角再镜像填充，运算量减半。
- **根因**：实现优先选择「合并索引 + 单套通式全量计算」的清晰写法，避免对称填充引入的非对称索引维护成本。
- **当前应对方式**：维持现状（评审结论为「建议不做改动，仅记录为已知可优化点」）。实测全轨迹（N=399）张量求值约 111 μs/轮，重复计算部分约 1 μs 量级，优化收益微乎其微；且该函数默认不被消费（完整二阶开关 `ILQR_ENABLE_FULL_HESSIAN` 默认关闭）。**（后续：`hessians()` 已随 2026-08-04 证伪清除与完整二阶路径一并删除，本条目仅留档。）**
- **后续解决计划**：若未来启用完整二阶开关且 profiling 显示该路径变热（或状态维度上升），再评估上三角计算 + 镜像填充。
- **来源**：iLQR 模块一次评审（📝 建议，评审方明确建议不改动并登记）。

### `BoxQpSolver::NewtonStep` 未复用外层预计算梯度（已知可优化点，评审建议不改动）

- **现象**：`src/core/iLQR/box_qp.h` 的 `NewtonStep` 内部为每个自由索引重新累加 `problem.gradient(fi)`（装配右端 $q_f + H_{fc}x_c$ 时的 $q_f$ 部分），而 `solve()` 主循环在同一次迭代中已计算过一次完整梯度 `Gradient(problem, x)`；把预计算梯度传入可省去 $m$ 次向量读操作。
- **根因**：`NewtonStep` 的右端语义是 $q_f + H_{fc}x_c$ 而非梯度分量 $g_f = q_f + (Hx)_f$（后者还含 $H_{ff}x_f$ 项），直接复用梯度需要改写为 $g_f - H_{ff}x_f$ 形式，会增加一处代数变形与注释负担；实现优先选择右端语义直写的清晰写法。
- **当前应对方式**：维持现状（评审结论为「不建议为此增加接口复杂度，仅记录为已知可优化点」）。$m=2$ 时该节省为亚纳秒级，单 QP 全程约 58 ns（benchmark 实测），占比可忽略。
- **后续解决计划**：若未来控制维度上升（如引入附加输入）且 profiling 显示该路径变热，再评估把预计算梯度经参数传入 `NewtonStep`。
- **来源**：iLQR 模块一次评审（📝 建议，评审方明确建议不改动并登记）。

### `iLQREsdfConstraint::evaluate` 的 3×3 Hessian 外积未使用 `selfadjointView::rankUpdate`（已知可优化点，评审建议不改动）

- **现象**：`src/core/iLQR/esdf_constraint.cpp` 的 `evaluate` 以 `hess3 += (6W·C)·(g·gᵀ)` 生成完整 3×3 外积矩阵，外积理论对称但写法未利用对称性；改用 `hess3.selfadjointView<Eigen::Upper>().rankUpdate(g, 6W·C)` 可省约一半乘加。
- **根因**：`rankUpdate` 只更新上三角，全部圆累加完成后需补一次对称化（`hess3 = hess3.selfadjointView<Eigen::Upper>()`）才能得到完整矩阵——为 3×3 微优化引入「对称化前下半三角无效」的隐性约定，可读性代价大于收益；benchmark 实测本层瓶颈在 ESDF 查询（占比 ~98%），Hessian 装配不在热路径上。
- **当前应对方式**：维持现状（评审 📝 建议，不采纳并登记为已知可优化点）。
- **后续解决计划**：若未来外圆数量或查询频次显著上升且 profiling 显示装配路径变热，再评估对称化写法。
- **来源**：iLQR 模块一次评审（📝 建议，不采纳并登记）。

### 盒约束饱和方向不随 ρ_reg 增大而收缩，可致线搜索反复失败（box-DDP 固有性质）

- **现象**：MS-iLQR 内层在控制盒严重饱和（bang-bang）的迭代点上，前馈 δũ 被钳制在盒边界（δũ = bound − ū），不随 ρ_reg 增大而收缩；线搜索实际/预期下降比可能始终低于 Armijo 阈值，导致「线搜索失败 → 增大 ρ_reg → 重跑回推」链路空转直至 ρ_reg 超限上报 `REGULARIZATION_OVERFLOW`。
- **根因**：ρ_reg 通过 `Q_uu + ρI` 收缩的是自由子空间的牛顿步；被钳制的控制分量钉死在边界、其增益行恒为零，正则化对这部分方向无缩放作用。这是 box-DDP 的固有性质，非实现缺陷（调试中经白盒分解计数确认重跑/重分解链路本身行为正确）。
- **当前应对方式**：内层按设计上报失败状态，名义轨迹保持最后一次接受状态（anytime 性质），由外层/回退逻辑消费；单元测试以超宽盒场景演示线搜索失败触发正则化重试的完整链路。
- **后续解决计划**：~~若端到端集成后发现该路径频发，可在外层评估兜底策略（如内层失败时降低跟踪权重重解、或直接走回退出口），届时按实测数据决策。~~ **已在落地**：阶段一编排层对内层溢出实施"冷重启重试一次"兜底（全新 MsIlqrSolver 实例在同一起点/乘子下重解，μ_m 与 ρ_reg 重置回初值），实测同一轮次冷启动可通过而热启动实例溢出（终点直线场景第 7 轮白盒复现），重试仍失败才上报 `INNER_SOLVER_FAILED`。
- **来源**：内层求解器开发中端到端调试记录；阶段一集成落地冷重启兜底。

### `iLQRCostEvaluator::evaluate` 按值返回导致每次调用一次整体堆分配（冻结接口约束）

- **现象**：MS-iLQR 内层每次非线性 rollout（线搜索每个候选 α）都需调用 `iLQRCostEvaluator::evaluate` 求候选总代价；该接口按值返回 `iLQRCostEvaluation`（内含 `iLQRAlignedVec<iLQRStageCostDerivatives>`，N+1 阶段约 260 KB @ N=399），每次调用内部产生一次整体 vector 分配/释放，无法复用预分配缓冲。
- **根因**：接口在冻结，按值返回是其既定契约；验收标准要求不修改任何冻结接口，故内层只能在约束下接受该分配（求解器自身回推/滚动/线搜索路径已做到零堆分配，这是唯一例外）。
- **当前应对方式**：接受现状并文档化（评审记录已注明）；实测非线性 rollout（含求值、无 ESDF）约 37 μs @ N=399，分配开销暂未构成瓶颈。
- **后续解决计划**：若后续 profiling 显示该分配变热，可按接口变更流程登记后新增 evaluate-into-buffer 重载（`evaluate(..., iLQRCostEvaluation* out)`），调用方预分配复用；属战术改动候选，不阻塞当前收敛。
- **来源**：内层求解器开发中评审记录登记。

### 换挡区 tanδ 奇异区漏洞：v≈0 处 δ→±π/2「原地免费转头」（已通过热启动投影 + λ 内屏障根治）

- **现象**：阶段一在真实数据集 data3 上，首轮内层迭代第 1 步就把某个换挡区节点的 δ 甩到 ≈1.5716 rad（π/2，tanδ 奇异点），轨迹卡死在奇异盆地：内层线性化失效、后续所有外层轮次停滞（幅值违反冻结在 1.02 不变），最终 μ 被分组门控推到 1e6 后内层溢出。
- **根因**：AL 不等式在 g<0 且 λ=0 时零曲率零梯度（对约束完全不可见），而 cusp 区 v≈0 时 tanδ→∞ 允许优化器以 δ→±π/2 换取"免费"的偏航率来修复朝向缺陷——这是动力学模型的结构性漏洞，任何强度的初始罚权重都无法在首次越界前阻止它（首次越界总是在 g<0 的不可见区发生）。
- **当前应对方式**：编排层（ApaILQRSolver）在外层轮次间对热启动轨迹做 δ 物理边界投影（clamp 到 ±δ_max），把下轮内层起点拉回良态区；已被违反的节点经 λ 累积（λ>0 时 AL 项对 g<0 同样产生内屏障，约束中心位于边界内侧 λ/μ 处）在重解中保持有界；投影引入的缺陷由 MS 打靶机制自然吸收。实测 data3 阶段一第 8 轮收敛，max|δ| 压回 0.55+0.004 边界内。
- **后续解决计划**：阶段二门控精化（符号门控/接缝静止窗）实施后需复测该漏洞是否在门控约束下仍有残留路径。
- **来源**：阶段一集成中端到端调试记录（白盒逐迭代前缀复现：越界发生在首轮第 1 次接受迭代）。
- **⚠️ 前提修正（2026-08-03）**：「投影引入的缺陷由 MS 打靶机制自然吸收」这一前提在病态区**不成立**——投影量直接变成新的打靶缺陷（解析估计 1.6e-2 与实测 1.64e-2 同量级吻合），在 μ 触顶、内层被尺度盲判据提前放行时吸收速率归零、每轮被重新注入，是 data6 阶段一死锁的注入源。修复尝试（投影后级联重积分使热启动动力学自洽）已**实测证伪并回滚**：投影在健康轮次同样激活（AL 平衡残余使打靶节点 |δ| 每轮都有 0.005 级超限），级联重积分每轮把收敛解携带的打靶修正整段丢弃，热启动质量被持续破坏——data1 由成功翻转为回退、data6 nomelt 候选轮 2 即发散（defect 7.22），四数据集全面回归（证据 `build/log/accept_q2.txt`）。**现行结论**：注入量本身有界（被投影节点 + 一个下游节点），在内层可行性守卫（见下方同名条目）强制真实迭代后可自然愈合——不再构成死锁驱动；**不得再尝试任何「投影+重积分」变体**（非打靶节点本就被 setNominalTrajectory 覆写，「只投影打靶节点」与投影全部节点效果逐位等价，不构成修复）。

### merit μ_m 自适应规则在真实数据上棘轮爆炸，放行破坏性缺陷修复（编排层钉住 μ_m 应对）

- **现象**：阶段一在 data3 上，内层第 8 次迭代的自适应罚 μ_m = μ₀+|EC(1)|/((1−ρ)‖d‖) 随 ‖d‖ 降到 0.5 量级而棘轮冲到 8.0e4，merit 判据放行了一步 ΔJ=+14737 的"以任意代价歼灭残余缺陷"操作（v 冲到 −2.41 m/s、轨迹穿障碍、终点被打飞 1.83 m/165°），后续外层轮次全部用于灾难恢复。
- **根因**：该自适应公式（Unified MS-DDP 论文/Nocedal Chp18.3 动机）在小缺陷下把预期变化放大为巨额罚权重，只升不降的棘轮使其跨迭代持续生效；合成小问题（单测）不触发，真实长视窗（N=492、29 打靶节点）首次暴露。
- **当前应对方式**：编排层默认配置把 `merit_kappa_d` 取为天文数字（1e9）使自适应规则永不触发，μ_m 钉住在 μ₀=100（缺陷修复与代价下降的交换比固定、有界）；实测 data3 首轮内层不再发生灾难性交易。
- **后续解决计划**：端到端调参时可重新评估是否恢复自适应规则（或为其增加 μ_m 上限 cap 配置项，需走接口的战术改动流程）。
- **来源**：阶段一集成中端到端调试记录（逐迭代 merit 历史对拍定位）。
- **⚠️ 后果补登（2026-08-03）**：`merit_kappa_d=1e9` 的代价此前未登记——当 AL 罚权重达到 1e6 量级时，钉住的 100·‖d‖ 项相对增广代价可忽略，**线搜索事实上不再为「修复缺陷」付任何价钱**（缺陷修复与代价下降的交换比失衡，是病态区缺陷不愈合的机制根源）。后续处置：新增 `merit_mu_al_ratio`（µ_m = max(µ_m0, c·max(µ_terminal, µ_amp))，不用 ‖d‖ 作触发/分母——小缺陷不放大、棘轮爆炸机理不成立，配 `merit_mu_max` 封顶；**挂钩量取终端/幅值两组罚权重的较大者**——初版只挂终端罚是机制实现缺陷，幅值组主导的场景（如 data6）会低估交换比，评审发现后修正），按 c=1e-3/cap=1e3 采纳进生产默认：data3 阶段二（对偶热启动种子 μ=1e6 的病态情形）由不收敛变为收敛（9→5/17.35 m/全门合法），data1 逐位不变、data7 同级合法。与已证伪的 L3.4′（论文原式 + 绝对 κ_d 触发）是不同机制，L3.4′ 的证伪结论不覆盖本形态。

### MS-iLQR 内层相对代价收敛判据在 AL 罚权重放大后是尺度盲（编排层收紧容差应对）

- **现象**：外层轮次后期（μ_term ≳ 1e4）增广总代价 J_aug 量级达 1e5+，内层默认 `cost_change_tol=1e-6` 会在只前进了微步（α≈1e-15 的"空步"被 Armijo  trivially 接受）时误报收敛（1 次迭代即退出），λ 累积来不及把顽固约束拉回。
- **根因**：相对变化判据 |ΔJ|/|J| 的灵敏度随 |J| 增大而线性下降，AL 罚权重越大、判据越盲；且线搜索对任意小的 α 恒满足 Armijo（真实斜率≈模型斜率时），不存在"步长过小拒绝"的下限。
- **当前应对方式**：编排层默认把 `cost_change_tol` 收紧到 1e-9，让内层在后续轮次持续做功；实测与 1e-6 同等轮数收敛且终态违反度余量更大。
- **后续解决计划**：暂无；如后续 profiling 显示内层空转耗时过多，再评估加绝对步长下限（属战术改动）。
- **来源**：阶段一集成中端到端调试记录。

### μ_min=1e2 的下限 clip 在小尺度问题上把 AL 首轮过冲放大到病态（测试侧调低应对）

- **现象**：小尺度合成场景（J_s′ 量级 0.1~10，如 3 m 直线/微 maneuver 融化用例）中，自适应标定 μ⁰ = clip(J_s′/‖c‖², μ_min, μ_max) 被下限 clip 到 100，λ=100·c 比问题代价本身大 3 个数量级，AL 首轮过冲瞬变（以 −c_prev 为中心的二次罚）直接把内层淹死（ρ_reg 溢出）。
- **根因**：参数表 μ_min=1e2 按真实数据集量级（J_s′ ~ 1e2~1e4）标定，不适用于合成小场景；首轮更新后的罚中心 −λ/μ = −c_prev 与 μ 无关，但 λ 量级决定瞬变刚度。
- **当前应对方式**：合成场景单测把 `outer.mu_min` 覆写为 1.0（真实数据集 J_s′/‖c‖² 量级在 1e2 以上、不触及下限，生产默认配置不受影响）；测试注释中已说明覆写理由。
- **后续解决计划**：暂无；若未来出现 J_s′ 量级居中的真实场景，可在场景层按问题量级自适应 μ_min（属 /调参范围）。
- **来源**：阶段一集成中端到端调试记录。

### 阶段二门控精化的三个编排陷阱：跟踪权重重置、对偶冷启动、bang 剖面热启动（已根治）

- **现象**：阶段二重解在修剪后参考上收敛异常缓慢（8 轮外层预算内终端误差仅从 0.15 降到 0.056，未达 0.05 阈值），三项独立缺陷叠加：① 跟踪权重若取 w_ref,0（不退火=重置），阶段二终端误差在首轮后反而从 0.087 涨到 0.14；② 乘子 λ=0/μ=first_round_mu 冷启动时，阶段一已收敛的终端平衡被重新打开（首轮漂移 0.148 m）；③ 热启动若用前端初值提取的 bang 速度剖面（v≡±0.5、v_N≠0），与静止终端等式矛盾，精化被迫重建整个终端瞬态（首轮终端误差 0.147）。
- **根因**：① "不再退火"的语义是冻结在阶段一末轮退火值而非重置回基准值——强跟踪（w_ref,0·dt=1/点）与合成小问题上标定出的终端 μ≈1 形成失衡平衡；② 已收敛 AL 平衡由 λ/μ 承载（μ 小但 λ 累积量大），丢弃对偶变量等价于推倒重来；③ builder 初值是给阶段一全局软化用的"只知其形"猜测，不是精化语义的热启动。
- **当前应对方式**：阶段二跟踪权重由调用方显式传入（后处理取阶段一末轮退火值）；`ApaILQRStageOneResult` 携带 `final_multipliers`，`solveStageTwo` 支持 `dual_seed` 对偶热启动（终端 λ/μ 直接续接、μ⁰ 标定下限抬到种子 μ、幅值乘子仅在网格尺寸一致时续接）；后处理新增"阶段一解→阶段二网格"热启动映射（按累积弧长查表插值 v/a/δ/ω，控制由差分反解裁剪进盒）。实测融化场景阶段二 3 轮外层收敛（终端 0.0005 m）。
- **后续解决计划**：真实数据集复测时确认三者在长视窗下同样成立。
- **来源**：阶段二集成中端到端调试记录。

### 驻留速度帽的约束形态选择：|v|−cap 线性形态的平衡残差远小于 v²−cap² 平方形态

- **现象**：阶段二驻留窗边沿点（窗内 |v|≤0.05 与窗外 |v|≈0.5 的交界处，受 |Δv|≤a_max·dt 动力学限制）在平方形态 g=v²−cap² 下平衡残差顽固（8 轮外层后 |v| 仍 0.085~0.099，超窗帽 70%~98%），即使门控 μ 初值 ×10 也只降到 0.026。
- **根因**：平方形态在活动区的梯度模为 2|v|（窗边沿 ~0.17），同 μ 下 AL 平衡残差 ∝ 1/|∂g|；线性形态 g=|v|−cap 在活动区梯度模恒为 1（~6 倍），且 ½μg² 的二阶导在活动区精确（平方形态 GN 要丢弃 2μg 项）。纽结 v=0 位于非活动区内部（g=−cap<0），|v| 形式不产生数值问题。
- **当前应对方式**：驻留帽取 g=|v|−cap（与 δ 幅值约束的双侧线性形态同族），配合门控 μ 初值 10，实测合成 reversal 场景 8 轮内收敛（窗内 |v|≤0.06）。
- **后续解决计划**：暂无。
- **来源**：阶段二集成中端到端调试记录。

### box-DDP 前向滚动不截断控制：最终控制序列可经反馈项产生盒过冲（复检需专项容差）

- **现象**：阶段二收敛解的控制序列中 |j| 实测冲到 1.727（盒限 1.5，过冲 0.227），出现在终点静止等式收紧的边界层（末段减速把 a 从 0.167 一步压到 −0.006）；阶段一同场景 max|j|=1.5（恰好饱和），阶段二对偶热启动把终端 v_N 从 −0.042 收到 −0.0009 时付出了这次过冲。
- **根因**：box-QP 只在后向传递的 Bellman 子问题精确处理盒约束（前馈 δũ 与被钳制行 K=0），前向滚动的闭环更新 u'=ū+αδũ+K(x'−x̄) 不截断（截断会破坏下降方向，iLQR.md 2.2 节红线明确禁止 naive clamping）；终端 AL 拉力经反馈项把末步控制推出盒外。
- **当前应对方式**：后处理校验清单第④项把状态量（v/a/δ/ω，AL 渐硬压回，复检容差 0.05）与控制量（j/η）分开复检，控制量设盒过冲专项容差（默认 0.3，约实测最大过冲的 1.3 倍）——拦截目标是求解器发散级超限，平衡态过冲由下游执行限幅兜底。
- **后续解决计划**：端到端调参若实测过冲普遍逼近容差，再评估内层滚动后接盒投影的可行性（属冻结行为的战术改动，需先登记）。
- **来源**：阶段二集成中端到端调试记录。

### 接缝共享边界点的 δ 归属：转向需求量测必须从边界点内侧起扫

- **现象**：按 iLQR.md 2.3 节"δ_left/δ_right 取接缝前后最后一个 |v|>v_dwell 采样点"量测转向需求时，若从 maneuver 首/尾点（即接缝共享边界点）起扫，Δδ 恒为 0（左右两侧扫到的是同一个边界点）。
- **根因**：游程/maneuver 元数据的边界点共享约定下，接缝索引处的点同时是前段末点与后段首点，且其 v 已带新 maneuver 的符号；它属于"接缝本身"而非任何一侧的行驶段。
- **当前应对方式**：两侧扫描均从边界点内侧一个点起（路径层 `measureSeamDeltaDelta` 与网格层 `MeasureSeamDeltaDeltaFromStates` 同一约定）；全段低速时退化为边界点 δ。
- **后续解决计划**：暂无。
- **来源**：门控计划构建单测对拍定位。

### 阶段二门控精化在真实长视窗数据集上默认参数不收敛（回退语义已验证，收敛性属端到端调参待办）

- **现象**：四数据集（`data/ilqr_config.json` 默认参数）端到端接入验证：阶段一在 data3/data1/data7 可收敛（data3 实测 8 轮外层、终点 0.0006 m/0.008°，与既有阶段一冒烟一致），但后处理全部触发回退——data3 阶段二 8 轮外层预算耗尽（`STAGE_TWO_NOT_CONVERGED`/MAX_OUTER_ITERATIONS）；data7（Release 构建）阶段二收敛但校验清单第⑥项 `dwell_window_end_omega` 实测 0.357 > 0.1（驻留窗定宽不足的典型信号）；data6 阶段一或阶段二内层 ρ_reg 溢出（`INNER_SOLVER_FAILED`）。全部回退均携带结构化诊断（失败阶段 + 失败项 + 量化值/阈值），生产入口（main.cpp）与单测两种路径行为一致。
- **根因**：阶段二的三项编排修复（跟踪权重冻结在阶段一末轮退火值/对偶热启动/阶段一解→阶段二网格热启动映射）此前只在合成小场景（N≈30、单接缝）验证收敛（本文件条目已登记"真实数据集复测时确认"）；真实长视窗（N≈400~700、接缝多、修剪后网格重构）下阶段二外层预算（8 轮）、门控 μ 调度与驻留窗定宽参数均未标定；data6 阶段一内层溢出为独立待排查项。
- **当前应对方式**：端到端接入验收口径为"允许回退但回退必须带诊断"（接入任务明确不做参数精调）；四数据集回退语义完整验证，诊断信息足以定位失败阶段。
- **后续解决计划**：端到端调参——阶段二外层预算/门控 μ 调度/驻留窗定宽在真实数据集标定；data6 阶段一内层 ρ_reg 溢出专项排查。
- **备注**：同一数据集在 Debug 与 Release 构建下失败模式可不同（如 data1：Debug 阶段一收敛/阶段二预算耗尽，Release 阶段一内层溢出）——非线性优化对浮点级扰动的正常敏感性（与本文件既有 NMPC 条目同性质），不构成构建缺陷。
- **来源**：四数据集端到端接入验证（Debug/Release 双构建 + 生产入口 main.cpp 对照）。

### 场景层对同一算法配置详情 JSON 做两次文件解析（技术债，择机统一重构）

- **现象**：`ILQRPlanningScene::loadConfigDetails` 对同一详情 JSON 解析两次——`LoadBaseConfigOverrides` 内部读一次（基类字段），随后 `DataLoader::LoadJsonFile` 再读一次（iLQR 专有字段）；`NMPCPlanningScene`（基类覆盖 + proto 解析）同样是两次读取。
- **根因**："基类覆盖项统一入口 `LoadBaseConfigOverrides`"与"算法专有字段解析"分两步落地的历史形态（MINCO_THETA_S/NMPC 场景既有模式），iLQR 场景为保持一致而沿用。
- **当前应对方式**：不处理——场景初始化路径（非热路径）多一次小文件读取，开销可忽略；三条场景链路保持同一模式比单独优化其中一条更重要。
- **后续解决计划**：择机统一重构（如 `LoadBaseConfigOverrides` 改为接收已解析 JSON 的重载，三条场景链路共用一次文件读取）。
- **来源**：评审 📝 建议（不采纳，登记为技术债）。

### iLQR 模块合入提交中 `src/core/iLQR/esdf_constraint.h` 为空文件（HEAD 不可编译，已重建）

- **现象**：iLQR 求解器合入提交（`58187e2`）中 `esdf_constraint.h` 为空 blob（e69de29），但 `esdf_constraint.cpp`/`ilqr_cost.h`/多个测试与 bench 均包含该头并引用 `iLQREsdfConstraint`/`iLQREsdfConstraintConfig`/`iLQREsdfPoseCost`/`iLQREsdfCircleConstraint`/`iLQRStateHessian`——工作区从该提交检出后全量构建必然失败。
- **根因**：大提交合入时头文件内容未被一并提交（`tool/tune_ilqr.cpp` 同为该提交引入的空占位文件）。
- **当前应对方式**：按 .cpp 实现、单元测试用法与 interfaces.md 冻结清单逐字段重建头文件（`iLQRStateHessian` 定长类型、配置结构体默认值与 `data/ilqr_config.json` 一致、构造函数第三参数带默认值、`evaluateCircle` protected 供白盒对拍），670/670 单测通过验证重建语义正确。
- **后续解决计划**：无；该事件本身作为"大提交必须全量构建验证"的流程教训留存。
- **来源**：开发进场时的构建阻断修复。

### `MincoThetaSManeuverSegmenter({})` 花括号二义调用导致 HEAD 测试编译失败（已修复，配置扁平化后自然消除）

- **现象**：`test/minco_theta_s_solver.t.cpp`/`test/minco_theta_s_preprocessor.t.cpp` 共 4 处 `MincoThetaSManeuverSegmenter({})` 在当前编译器（GCC，C++17）下报 `call of overloaded ... is ambiguous`——`{}` 既可匹配 `explicit MincoThetaSManeuverSegmenter(MincoThetaSManeuverSegmenterConfig config = {})` 又可匹配拷贝/移动构造。
- **当前应对方式**：改为 `MincoThetaSManeuverSegmenter()`（默认实参构造，语义逐位不变）。MINCO_THETA_S 配置扁平化为单一 `MincoThetaSConfig` 后，构造签名统一为 `explicit MincoThetaSManeuverSegmenter(const MincoThetaSConfig&)`（不再有默认实参），调用方显式传 `MincoThetaSConfig{}` 即默认配置，二义性自然消除。
- **来源**：开发进场时的构建阻断修复（与空头文件同属 HEAD 不可编译问题）。

### 阶段二对偶热启动的种子 μ 抬升无上限：种子=μ_max 时阶段二被冻死（data1 根因，后续改进项）

- **现象**：data1（10 maneuver、9 接缝）阶段一干净收敛但终态罚权重爬到 μ_max=1e6；对偶热启动把阶段二首轮罚权重与 μ⁰ 标定下限抬到种子水平后，内层从第 0 轮即强病态：前 5 轮 1~2 次迭代"收敛"（merit 线搜索拒绝一切移动、打靶缺陷恒 0.58 降不动），门控 μ 按 ×10/轮追到 1e6 后与终端 μ 同量级对拉，终点误差反弹至 0.07 m/1.8° 振荡耗尽外层预算，最终回退（STAGE_TWO_NOT_CONVERGED，结构化诊断在案）。
- **根因**：种子 μ 抬升机制（为保住合成小问题上已收敛的终端平衡而设）未考虑种子达到 μ_max 的情形——data3/data7 的种子（173k/100k）量级正常，抬升是收敛的必要条件（实测移除后 data3 阶段二立即不收敛）；data1 的种子=1e6，抬升等价于把阶段二首轮即推入病态。阶段一对 μ_max 的需求又是真实的（μ_max 全局截断 1e5 会让 data1 阶段一在违反度 0.0102 处饿死）。
- **当前应对方式**：参数空间内无解（μ 截断/门控截断/容差放松/merit μ₀ 降档/移除抬升均已实测证伪）；默认参数下 data1 回退原始 A* 路径并携带结构化诊断。
- **后续解决计划**：在抬升路径上加与量级自适应的上限（如 `min(seed_μ, κ·μ⁰_calibrated)` 或按阶段二参考代价量级重标定），属求解器调度层改进项，建议单独立项。
- **来源**：四数据集调参（11 批约 30 组变体扫描）根因定位。

### 参考构建的换挡拐角 V 形折点曲率伪影：data6 阶段一 AL 门控死亡螺旋（后续改进项）

- **现象**：data6（36.9 m 长视窗、738 节点）阶段一在第 447 节点处顽固违反 δ 幅值约束（实测 δ=−1.21 rad @ v=−1.53 m/s，曲率需求 ≈0.88/m，为车辆物理上限 0.17/m 的 5 倍）；幅值 AL 渐硬途中航向误差卡在 1.379° 不下降，终点 μ 被充分下降门控触发指数增长（136→1362→13621→136211），内层 Riccati 病态、线搜索全拒（inner_iter=1 冻结），最终 ρ_reg 溢出回退（STAGE_ONE_NOT_CONVERGED）。
- **根因**：混合 A* 换挡拐角的 V 形折点在 0.05 m 等弧长重采样网格上产生曲率伪影（κ=wrap(Δθ)/Δs 巨大），参考轨迹局部不可达；阶段一的退火跟踪释放了几何跟踪压力，但平滑/AL 的数值耦合把求解器拖入"渐硬→病态→冻结"循环。
- **当前应对方式**：margin_safe=0.05 可让阶段一收敛（ESDF 罚边界外移给急弯腾挪空间），但 data3 阶段一首轮会因罚梯度过刚直接溢出，且 data6 自身阶段二随后也溢出——单一全局 margin 无法兼顾，未采纳；μ 增长放缓/内层加预算/段间惩罚/w_θ 降档/打靶加密/merit μ₀ 降档均实测证伪。默认参数下 data6 回退并携带结构化诊断。
- **后续解决计划**：参考构建期对 V 形折点做曲率上限平滑（前端语义层面消除不可达急弯，而非靠求解器硬扛），属预处理/参考构建层改进项，建议单独立项。
- **来源**：四数据集调参根因定位（最大幅值违反定位诊断直接量测）。

### 驻留窗端点 ω≈0 的设计前提在真实弯曲参考几何上不成立（dwell_omega_tol 已按 AL 平衡包络标定）

- **现象**：iLQR.md 2.4 节校验清单假设"优化器把转向摆动完整排入静止窗（窗口按 T_resteer 定宽）、窗端 ω≈0"；真实数据集大 Δδ 接缝（0.5~0.9 rad）实测窗端 |ω| 普遍 0.34~0.50（≈ω_max），摆动以低速滚动出窗完成。
- **根因**：平滑代价 ∫η²dt∝Δδ²/T³ 决定优化器总偏好把摆动摊出窗口；窗口加宽（κ_pad 定宽 1.2/1.5/1.8 三档实验）对该偏好无影响，反而降低阶段二收敛鲁棒性并引入运动学残差（实验已干净回退）。物理可执行性由校验④的 |ω|≤ω_max、|η|≤η_max 硬限独立保证（残余摆角 ≤0.13 rad 在蠕行出窗段完成，与 iLQR.md 2.4 节的 v_roll 可选变体同一物理图像）。
- **当前应对方式**：`dwell_omega_tol` 标定为 omega_max + amplitude_check_tol（0.55），与校验④共用同一 AL 平衡包络；窗端探针退化为求解器发散级检测。四数据集标定结果：data3（9→7/14.94 m）与 data7（6→2/14.47 m）全门通过。
- **后续解决计划**：若底盘规范要求严格静止转向，实现 iLQR.md 2.4 节的 v_roll 变体（窗口速度帽放宽为 |v|≤v_roll）或在窗端施加 ω=0 的 AL 等式门控，而非收紧本容差。
- **来源**：四数据集调参（κ_pad 窗宽实验证伪 + 接缝级报告量测）。

### ESDF 罚刚度上限：weight_safe≥200 或 margin_safe≥0.03 会让贴障初值的首轮内层直接溢出（iLQR 路径调参雷区）

- **现象**：iLQR 路径下 weight_safe=200/400 或 margin_safe=0.03/0.05 均使 data3 阶段一在第 0 轮外层即 INNER_SOLVER_FAILED（λ=0、首轮弱终端罚下 ESDF 罚梯度主导，GN 方向过冲、线搜索全面拒绝）。
- **当前应对方式**：weight_safe=100/margin_safe=0.02 是阶段一可存活的上限并保持默认；阶段一收敛解的平衡侵入（data3 0.016 m、data7 0.009 m）已满足 0.02 m 碰撞质量门，无需上调。MINCO_THETA_S 侧 weight_safe=600 的标定不可移植（求解器结构不同）。
- **❗ 悬置声明**：本条上限是在 **ESDF 地图边界零梯度缺陷**未修复时
  测得的。关键在于：上调 weight_safe/margin_safe 加强的是**图内**罚，而 data6 的
  逃逸发生在**图外**（那里梯度恒为零，加多少权都乘出 0）——把图内变陡只会
  更容易把解弹出边界。**L8 修复后必须重测本条上限。**
- **来源**：四数据集调参扫描（批次 3/4/9 实测）。

### ~~驻留插入窗口边界的重定时缩放断点伪影：窗速未受帽约束的候选可顶穿运动学速度门~~（已解决：边缘斜坡重定时）

- **现象**：驻留插入对窗内内容做线性时间拉伸（v/a/ω 按 1/r、1/r² 缩放），窗口左边界存在缩放断点——窗外最后一个点为原始 v/a、窗内首点为 v/r、a/r²，梯形配点速度残差 |Δv−Δt/2·(a₀+a₁)| 在边界点对上被放大。阶段二精化候选窗内 |v|≤0.05 受帽，残差实测 0.045 以内（门限 0.05，通过）；阶段一降级候选未施加驻留帽（窗速实测可达 0.14~0.37），边界点对残差实测 0.061~0.068，超出 0.05 门限（data3/data7 的假设性降级候选实测，argmax 定位于窗口左边界点对）。
- **根因**：时间拉伸是窗口局部的时间重参数化，v 在拼接点处的连续性是"空间连续、时间不连续"——窗外按 1× 时间流速、窗内按 r× 流速，两侧 v 剖面在边界不可微；只有窗边界 |v|≈0 时断点才不可观测（阶段二门控正是为此对驻留窗施加速度帽）。
- **当前应对方式**：生产路径（阶段二候选）窗速受帽不受影响，data1 降级候选实测残差 0.027 通过；不做 steer padding 类额外处理（运动学航向残差 0.03~0.06°，无"v≈0 但 θ 在变"伪影）。
- **后续解决计划**：✅ 已按选项 (ii) 修复（边缘斜坡重定时，窗口两端 2 步内 ρ 从 1 平滑过渡到 r），详见本文件末尾「驻留窗重定时边界速率阶跃伪影已通过边缘斜坡修复」条目；选项 (i) 经分析不可行（窗口外沿只会更快）。
- **来源**：四断点审计（`apa_audit_ilqr_post` 的 [AUDIT-KINV] argmax 定位）。

### 控制盒过冲的终端边界层尖峰是结构产物而非发散信号（j/η 不过输出契约）

- **现象**：已收敛解的 j/η 盒过冲实测集中出现在**最后一个控制步**（如 data1 阶段一：过冲 0.609，node 259/260）——终端静止等式（v_N=a_N=0，μ 达 1e6）要求 a 在最后一个 dt 内精确归零，末步 jerk 结构性放大。
- **根因**：前向滚动按设计不截断控制（截断会破坏下降方向，盒约束由后向传递的 box-QP 精确处理），最终控制序列经反馈项 K(x'−x̄) 与终端等式边界层产生有限盒过冲；j/η 不进入输出轨迹契约（下游执行消费 v/a/δ/ω 剖面），物理可执行性由状态幅值门（v/a/δ/ω 全时限值）独立保证。
- **当前应对方式**：控制盒过冲不再作为合法性门（曾把 data1 的干净收敛解挡在输出外），作为求解器发散级质量指标记录（参考阈值 0.3）；状态幅值门保持不放宽。
- **来源**：四断点审计（[AUDIT-CTRL] argmax 定位）与校验口径分层重构。

### 修剪环节在四数据集上零触发：融化有效性由阶段一连续优化承载（勿再"修复"修剪判据数值）

- **现象**：四数据集收敛阶段一解的非保护游程弧长全部 ≥0.91 m（最小 data3 run7 0.91 m），修剪环节（Δs<0.05 m 剔除判据）实测零剔除、零 PIVOT——修剪前后 maneuver 数恒等。
- **根因**：ε_v=0.02 滞回在符号游程分析层已吸收融化残余的速度涟漪（残余微段不以游程形式出现）；无效 maneuver 的消除发生在阶段一连续优化内部（w_j·Δs²/T⁵ 平衡），后处理修剪只是残余微段的安全网。阶段一游程数本身即为融化效果的真实量测（data1 10→4、data7 6→5）。
- **当前应对方式**：剔除弧长阈值保持 0.05 m（与 countDirectionRuns 位移过滤口径一致；实测分布在 (0, 0.91) 区间任何取值行为等价，不支持更大取值）；不再尝试通过"修复"修剪判据数值来提升融化效果——效果层优化归 （方案层/参数层）。
- **来源**：四断点审计（[AUDIT-S1RUN]/[AUDIT-PRUNE] 逐游程量测）。

### 驻留窗裁剪以"前一接缝"为界时窗口可重叠：近距接缝（≤2m_j 格点）下装配重复发射状态点（已修复）

- **现象**：`buildGatingPlan`/`buildStageOneSeamPlans` 的窗口裁剪原先以前一**接缝**位置为下界（`seam_{j-1}+1`），注释声称"保证逐接缝处理互不重叠"但实现并未兑现——当两个接缝距离 ≤2m_j 格点（如中间保留一段弧长 ≥0.05 m 的微型 maneuver）时，相邻驻留窗重叠；`assembleRetimedTrajectory` 按窗口顺序装配，重叠区状态点被两个窗口各发射一次，产生重复轨迹点与相同时间戳（违反严格单调）。
- **触发条件**：两个 cusp 在重采样网格上相距 2 格点以内且 m_j≥2（shift_delay=0.4 s 下恒成立）——即弧长 0.05~0.1 m 的保留 maneuver。生产四数据集接缝相距 ≥20 格点，未激活；属潜在缺陷。
- **根因**：裁剪语义把"不跨接缝"误当"互不重叠"——窗口右端以下一接缝点为界、左端以前一接缝点为界，两个不等式都不约束窗口之间的相对位置。
- **当前应对方式**：裁剪改为以前一**窗口右边界+1** 为左端下界（右端仍不跨下一接缝点），窗口严格互不重叠且恒包含自身接缝（前一窗口右端 ≤ 本接缝−1 保证下界不超接缝）；回归测试 `iLQRDwellInsertTest.ClippedWindowsOfCloseSeamsStayMonotonic` 钉住该语义。生产四数据集逐位无变化。
- **来源**：评审建议（评审意见：多接缝时间戳单调性测试）驱动发现，先写测试复现重叠再修复。

### iLQR 换挡代理 ℓ_shift 与全局/局部退火调度（已证伪方向，勿重试）

- **现象**：对「maneuver 数显著降低」做方案层优化时，以下方向经四数据集全部实测证伪（逐组数据见历史开发记录实验流水账与 `build/log/tune_m011_*.txt` 留档）：
  1. **换挡代理代价 ℓ_shift**（已证伪删除，见 iLQR.md 3.4.2 节证伪清单）：精确 Hessian 与 PSD 投影两种曲率形态 × w_g∈{0.1,0.5,2,10} 全部出局——w_g=0.1 即令 data3 阶段一发散（终点航向误差 90°）、data6 穿出障碍（碰撞 0.63 m），cusp 处 |v| 峰值不响应。机理：该项对「保留的换挡」与「待融的换挡」无差别惩罚，且 v≈0 区与 tanδ 奇异区相互作用；PSD 投影排除负曲率嫌疑后仍失稳，证伪在机制层面成立。`weight_shift` 保持默认 0。
  2. **全局权重比调整**（退火率 γ=0.4、平滑权重 w_j=8）：全局抓手同时松开「该融的段」和「不该动的段」——data1 阶段一发散（同伦类丢失）、data3/data6 首轮内层溢出。
  3. **逐 maneuver 差异化退火**（候选段深退火掩码）：局部释放候选段跟踪造成「锚点冲突」——上下游强跟踪把轨迹钉在原同伦类，被释放段被拉拽（长度+49%）而非压缩。融化本质上是全局重锚事件。
  4. **分段常数退火**（前 k 轮保持 w_ref,0 再快速退火）：保持期推迟深退火使其错过收敛轮前的融化窗（data3 9→9），且未能阻止 data1 发散。
- **根因（已定量证实）**：融化平衡式 w_j·Δs²/T⁵ vs w_ref·Δs²·n_pts·dt 成立，实际融化阈值 ≈2×crit（crit=T⁵·n_pts·dt）；基线收敛轮处的 w_j/w_ref（25~51）全部低于残余内部段的临界比（≥90），而收敛判据（终点双指标+缺陷）在退火到达融化阈值前就终止外层循环——「收敛-退火赛跑」是阶段一融化的结构性上限。
- **当前应对方式**：接受基线融化水平；候选掩码、β 退火、退火保持轮数等调度机制曾默认关闭保留，供后续结构性方案复用——**均已于 2026-08-04 证伪清除中删除实现（γ_cand 配置漂移事件同步证实「默认关闭」语义失效的隐患，见 iLQR.md 3.4.2 补记）**。
- **来源**：L1 层实验（实验流水账）。

### ESDF 地图边界外语义为「距离 0 + 梯度 0」：制造无出口的平坦陷阱（发现，**确凿缺陷，非证伪方向**）

> **本条目不是「某个方向行不通」，而是「实现本身是错的」。在修复之前，
> **data6 上的全部否决结论都是在一个「有洞的可行域」上取得的**。

- **代码事实**：`src/spatial/esdf_map.cpp` 三个查询入口
  （`getDistAndGrad` L42–45、`getDist` L155–158、`getDistAndGradBatch`
  L124–128）对地图外查询一律返回 $d=0,\ \nabla d=\mathbf 0$；而约束值为
  $C_{safe}=r_{outer}+margin_{safe}-d$。同时 `BuildSignedDistData` 的 EDT
  **只在图内做、不把地图边界当障碍**。
- **双重错误的边界**：图内贴边界处 $d$ 很大（data6 西侧≨19 m，因为最近
  障碍在 $x\approx1.6$）⇒ $C_{safe}<0$ **约束未激活、零斥力**；图外 $d=0$
  ⇒ $C_{safe}>0$ **永久激活、违反度恒为常数、梯度恒为零**。距离场在边界上是
  一道 **~19 m 的断崖**，内侧无排斥、外侧是无限大的平坦陷阱。
- **后果链**：轨迹无阻力穿出边界 → ineq 被钉在常数且梯度为零（**原理上永远
  降不下来**）→ 外层按「违反未下降」指数抬 $\mu$，但 $\mu\times0=0$（**增长
  完全无效，只制造 Riccati 病态**）→ 线搜索无下降 → $\rho_{reg}$ 溢出 →
  `INNER_SOLVER_FAILED`。与 data6 失败症状**逐字对应**。
- **实测规模**（单次 data6 运行 `build/log/log_20260731162332.2.log`）：
  越界查询 **78,986 次**（同批次其余日志 65k~79k）；坐标
  $x\in[-1.04\times10^9,\,2.76\times10^7]$、$y\in[-3.32\times10^8,\,9.77\times10^8]$；
  越界深度 P10=1.98 m、P50=22.98 m、P99=4.5e7 m、**max=1.04e9 m**。
  而 data6 输入路径仅占 $x\in[-8.60,3.79],y\in[0,9.34]$、地图为 $[-18,18)^2$
  （`origin=(-18,-18)`、$360\times360$、`res=0.1`）——**边界离路径 9 m 以上，
  合法解根本不该接近**。
- **代码注释的设计判断是反的**：`iLQREsdfConstraint` 写「越界/非有限查询时为
  零（**不引入虚假恢复方向**）」——对优化器而言，零梯度不是「不引入虚假方向」，
  而是**造了一个没有出口的平坦陷阱**。`docs/interfaces.md` 中
  `MincoThetaSEsdfPenalty`/`iLQREsdfConstraint` 的契约描述把该行为写成了正式约定，
  **该约定本身即缺陷**。
- **设计文档缺口**：`docs/iLQR.md` 中「边界外/越界/可行域有界/inMap」**零命中**
  ——2.4 节把 ESDF 当作无条件可用的距离场，从未定义过定义域之外的语义。
- **跨模块**：MINCO_THETA_S 路径（`minco_theta_s_esdf_penalty.cpp:59`）与
  `ilqr_reference_builder.cpp:118`（`getDist`）共用同一查询，**MINCO_THETA_S 同样带着这个
  缺陷**，只是它的解从未跑出地图所以未暴露。修复时必须全量回归 MINCO_THETA_S。
- **另一个独立缺口**：AL 幅值约束只覆盖 $v/a/\delta/\omega$，Box-QP 只约束控制
  $(j,\eta)$，**位置 $(x,y)$ 不受任何约束**；`ms_ilqr.cpp` 前向 rollout 无任何
  定义域守卫。唯一「看住」位置的是跟踪项，而它被退火到 $w_{ref}=0.078$。
- **修复方向**（人工已确认：地图边界默认就是障碍物，越过深浅不同效果应不同）：
  令 $p=\mathrm{clamp}(q,\text{map})$，则 $d(q)=-\lVert q-p\rVert$、
  $\nabla d(q)=(p-q)/\lVert p-q\rVert$（指向图内）；并在 EDT **之前**把地图最外圈
  栅格标记为占据，使图内 $d$ 在边界自然衰减到 0。两者叠加，详见 spec **L8 层**。
- **方法论教训（可移植）**：**热路径上逐次打印的告警等于没有告警**——单次运行
  刷 8 万行，持续三个 Milestone 无人查看。告警应改为**计数 + 单次汇总**并升为
  结构化诊断字段。同时，**标量化的 ineq 违反度无法区分「图内贴障」与「图外平台」**，
  这直接导致了多轮评审把出界平台误读为碰撞并据此否决一批方向。
- **来源**：评审（人工提供告警线索）。
- **✅ 已修复（2026-07-31，Dev Agent 落地 L8.1~L8.5）**：图外按实心障碍
  处理（d=d_map(p)−‖q−p‖、∇d 恒指向图内）+ EDT 前最外圈标记占据
  （全场构造性连续）+ 前向定义域守卫（`domain_guard_margin`=2 m，越界
  试探候选直接回溯）+ 越界查询原子计数与分项归因诊断（tune 的
  `oom_pts`/`inmap_coll` 列、audit 的 [AUDIT-OOM]、生产单次汇总日志）。
  契约细节见 docs/iLQR.md 2.1 节「ESDF 定义域之外的语义」。**修复后
  重判（L8.6）**：data6 阶段一由溢出/不收敛变为形式收敛（越界查询
  78,986→1,895 次且有界，守卫拒绝 94 次）；L6.1/L7.1 证伪结论复测后
  **仍然成立**（原碰撞数字含图外误报成分但判定不变）；「data6 无解」
  类否决在封闭可行域上仍然成立，失败形态变为「形式收敛但解跑飞」；
  MINCO_THETA_S 四数据集全量回归通过（maneuver 逐位不变、长度 −0.7%~+1.9%）。
  逐项证据见 review-log 回应。

### iLQR L7 层机制（结论，勿重试/采纳项各一）

1. **时域 T 解耦（L7.1，作废）**：单改 `reference.dt`（0.07/0.05）缩
   T 的探针两档四数据集全灭——T = L_ref/v_nominal 与初值 bang 剖面
   速率 v_nominal = sample_dist/dt **锁定耦合**，缩 T 必然同时移动
   初值盆地并收紧 v/a 松弛度，「干净缩 T」在本构建器结构里不存在。
   不要以任何 dt/v_max/初值剖面同族形态重启（v_max 帽、斜坡初值
   此前亦已证伪）。**（L8.6 重判：L8 修复后复测 dt 两档四集仍全灭，
   真实碰撞 0.045~0.18——作废结论不变。）**
2. **projected-Newton polishing（L7.3，探针证伪）**：data1/data7
   阶段二的 AL 约束残余（终点/门控/幅值）实测已全部在容差内
   （gating_ok=1，sign_viol ≤2.5e-4）——**无可清残余**；失败的
   collision 门是 ESDF **惩罚代价平衡**（不在 AL 约束集内），投影
   Newton 步不触碰代价平衡。治碰撞需把 ESDF 侵入改硬约束组，与
   L6.3a 的「几何不相容」证据冲突，不要重启。
3. **异构回退 MINCO_THETA_S（L7.4）**：**人工裁决不批准**——iLQR 路径保持纯
   iLQR 语义，失败回退原始 A*，不输出 MINCO_THETA_S 解。本项为产品口径决策，
   后续不得由 Agent 自行重提。
4. **融化开/关双候选择优（L7.2，已采纳进生产默认）**：
   `dual_candidate_select=true`——同一输入跑「融化开/关」两遍完整
   链路按「成功 → maneuver 少 → 长度短」择优。实测：data7
   16.74→15.54 m（−7.2%）且升阶段二、碰撞 0.019→0；data3/data1
   逐位不变；耗时 +100%。**方法论要点**：判 L4.1「不实施」
   的唯一前置（无可行候选来源）被关融化对照解的出现推翻——调度
   候选不是几何候选。

### iLQR L6 层机制（已全部证伪/留档，勿重试）

> **❗ 悬置声明**：下述全部结论均在 **ESDF 地图边界零梯度缺陷未修复**
> 的前提下取得（见上方同名条目）。其中涉 data6 的否决、以及任何以「碰撞/
> 穿墙」为判据的否决（尤其 L6.1 的「穿墙 0.13~0.73 m」），**必须在 L8 修复后
> 重测才算数**。健康集（data3/data1/data7）上不涉越界的结论不受影响。

> 逐项假设/实测/结论见历史开发记录「— Dev Agent
> 回应」；留档日志 build/log/tune_m011_l61|l62|l62b.txt 与
> tune_l64|l63a|l62b2.log。全部机制实现已于 2026-08-04 证伪清除删除
> （记录时为保留、默认关闭）。

1. **弧长惩罚 ℓ_v=w_v·v²（L6.1）**：w_v∈{0.11,0.45,1.8} 跨两个量级
   四数据集全灭——固定时域下罚 v² 与固定位移需求直接对拉，优化器把
   代价转嫁 ESDF 安全余量（穿墙 0.13~0.73 m）或幅值门（δ/ω 超 0.2%
   相对容差）。不要以任何「软罚弧长/速度」同族形态重启（含 v 帽：
   v_max=0.6/0.8/1.0 亦已全灭）。**（L8.6 重判：L8 修复后复测
   vp_w0.11 四集仍全灭，真实图内碰撞 0.035/δ 0.017 超门——原穿墙
   数字含图外误报成分，但证伪结论不变。）**
2. **逃逸冻结（L6.2/L6.2b）**：环比/绝对长度比两种触发都实现了
   「冻结退火」，且绝对比触发（`anneal_freeze_ref_length_ratio`=1.2）
   对健康集逐位零副作用；但**冻结不能把已进入跑飞盆地的解拉回**——
   冻结时缺陷/不等式已失衡，μ 螺旋先杀内层。作为 data6 对策证伪；
   触发器基础设施已于 2026-08-04 证伪清除删除（记录时为保留、默认关闭）。
3. **阶段二 ESDF 独立标定（L6.3a）**：weight_safe×3 / margin_safe
   0.05 两档——阶段二 collision 门失败不是 ESDF 标定问题，加强罚只
   把失败搬到 δ 幅值门或收敛性门（门控钉死换挡位置 vs 避障是几何
   不相容，加强任何一侧只是更换失败模式）。
4. **参考曲率投影（L6.4）**：cap_ratio∈{1.0,0.95} 两档——θ 口径钳制
   +航向守恒摊派把超限航向压进本可直行的 flank 段，参考 θ/位置矛盾
   引发跟踪项对拉（data3 失收敛或 δ 超门、data1 κ 超门或出现碰撞、
   data7 回退）。**输入贴限不是阶段一病态/阶段二碰撞的上游原因**——
   不要再试图通过「治理参考曲率」间接求解（与已证伪的 L2.1、曲率
   正则 entries 互证：贴顶是环境硬性要求）。另注意位置重构形态在
   几何上不可行（均匀超限弧段保持端点位姿时不存在 κ≤cap 的连接
   曲线，min-max κ 下界 = |Δθ|/L）。
5. **时域分解（L6.5）**：探针级证伪（未做结构性实现）——data6 逐
   maneuver 子问题（N≤285）原样复现跑飞（m2 长度 1.81×、v 越上限、
   内层溢出）；时域裕量比 $v_{max}/v_{nominal}$ 在分解下不变，视窗
   长度不是跑飞的决定因素。**注：原记录写的裕量“=1/v_nominal=2”
   数值有误，按 $v_{max}=1.5$ / $v_{nominal}=\texttt{sample\_dist}/\texttt{dt}
   =0.5$ 应为 **3 倍**（评审更正）。该纠正不影响“分解下
   不变”结论，但直接导出了下方「时域 $T$ 从未被标定」条目。

### 时域 $T$ 是两个空间离散参数的副产物，从未被标定过（登记，**未证伪，待验**）

- **恒等式事实**（可从参考构建器直接推出）：
  $N = L_{ref}/\texttt{sample\_dist}$、$T = N\cdot\texttt{dt}$
  $\Rightarrow T = L_{ref}\cdot\texttt{dt}/\texttt{sample\_dist} = L_{ref}/v_{nominal}$。
  当前 $v_{nominal}=0.05/0.1=\mathbf{0.5}$ m/s，而 $v_{max}=1.5$ m/s
  ⇒ **求解器可达行程预算 $=v_{max}T=3L_{ref}$，时域裕量 3 倍**。
- **意义**：data6 跑飞解 58.8/36.9 = 1.6× 落在 3 倍预算**之内**——
  $v$ 幅值约束**从未作为长度限制器起过作用**。
- **两个结构性问题**：① `sample_dist`/`dt` 都是按空间分辨率与积分
  步长选定的，**配置中不存在任何一处表达“这段泊车应该花多长时间”**；
  ② $T$ 不是决策变量，而 **MINCO_THETA_S 侧 MINCO_THETA_S 的段时长 $T$ 本身就是决策
  变量并带时间正则**——这是两条链路最根本且从未被审视的结构差异。
- **重要的可操作性**：$N$ **与 `dt` 无关**，因此单改 `reference.dt`
  即可在不改变 $N$、不改变计算量的前提下直接缩放 $T$。
- **与已证伪项的区分（关键）**：`sample0.10` 变体同时把 `sample_dist`
  0.05→0.10、`dt` 0.1→0.2，$N$ 减半而 `dt` 加倍 ⇒ **$T$ 实际未变**，
  它测的是空间分辨率而非时域。**缩短 $T$ 从未被尝试过。**
- **与 L6.1（罚 $v^2$，已证伪）的区分**：固定 $T$ 下罚 $v^2$ 等价于
  罚“完成任务”本身，代价只能转嫁给 ESDF/幅值门（实测穿墙 0.13~0.73 m）；
  缩 $T$ 是**移除冗余**而非加罚项，泄压阀方向完全不同。
- **未验证**：本条目只登记**事实与推论**，尚未有实测。缩短 $T$ 会同时
  收紧 $v/a$ 幅值约束的松弛度，可能挤压 data3/data1/data7 现有可行余量。
- **来源**：评审（由 L6.5 探针取证逆向定位）；原任务书对应条目。

### data7 的「融化」在现行平衡点上是净负收益（登记）

- **实测**（`build/log/tune_m011_vmax.txt`，真值幅值上限口径）：
  `nomelt_control`（关融化）在 data7 上给出 **6→4 / 15.54 m /
  阶段二 / 碰撞 0 / term_pos 0.00023**；而生产默认（开融化）为
  **6→4 / 16.74 m / 阶段一降级 / 碰撞 0.0190（门 0.02，仅剩 5% 余量）**。
  即多花 7.7% 长度、掉一个降级级别、碰撞余量从 100% 降到 5%，
  换来的 maneuver 数**完全相同**。
- **但不得全局翻转配置**：同一对照在 data3/data1 上均**回退**。
  两个配置**严格互补**。
- **推论**：L4.1（多候选择优）当初判「不实施」的唯一理由是「无可行的
  候选来源」（L2.2 剔枝证明残余 maneuver 非几何冗余）。**该前置条件已
  变更**——`nomelt_control` 是现成的、实测有效的第二候选，且它是
  **调度候选**而非几何候选。重启 L4.1 合法（见下方方法论教训条目）。
- **来源**：Dev 自报 + 评审独立复核；原任务书对应条目。

### iLQR 求解器数值层调度（已证伪方向，勿重试）

- **证伪清单**（逐项实测证据同上）：
  1. **完整二阶 iLQR**（`APA_ILQR_FULL_HESSIAN` 编译开关）：Li 2023 的局部二次收敛收益在本问题上被病态化代价抵消——四数据集中三个阶段一直接不收敛，data7 收敛但 6→4 变劣。
  2. **对偶热启动种子 μ 上限**（`seed_mu_cap_ratio`，spec 公式 min(seed, κ·μ̂_阶段二自标定)）：病态种子（data1=1e6）与正常种子（data3=173k）相对各自阶段二自标定值的比值为 9.5 vs 13.3——**不存在能区分两者的 κ**；且 data1 阶段二把首轮 μ 截到 1e5 后仍不收敛，种子量级不是其瓶颈。
  3. **merit μ_m 自适应规则 + 上限**（κ_d=1.0 + cap=1e3）：健康数据集的求解瞬态缺陷同样越过 κ_d=1.0，规则无法只在病态求解上触发（灾难发生在 ‖d‖≈0.5 的判据假设不成立）。µ_m=100 钉住 + κ_d=1e9 的既有编排保持默认。
  4. **打靶稀疏化 n_s=40/60 与重采样加粗 0.10 m**：四数据集阶段一全灭——n_s=25 / 0.05 m 间距是负载结构，双向（加密 n_s=15 亦证伪）均不可动。
  5. **δ 奇异区光滑铰链护栏**（|δ|>0.7 罚）：健康求解的中间迭代同样越界（data7 首轮即被击穿），护栏无法区分「逃逸」与「合法的大转角探索」。
  6. **margin_safe 0.05 及其变体**（weight 50 软化、延续救援 0.05→0.02 热精化）：data6 的唯一收敛路径，但其解侵入 0.63 m（ESDF 罚边界外移给出穿障自由）——必然不过合法性门，从根上不是合法输出候选。**（L8.6 重判：「首轮溢出/唯一收敛路径」的机理是图外零梯度平台，L8 修复后该形态已不存在；rescue_0.05 复测健康集逐位不变、data6 依旧回退——条目结论保持，但「data6 不收敛」部分已被 L8 推翻，现行形态为「形式收敛但解跑飞」。）**
- **幅值组独立 μ 上限（`amplitude_mu_max`）为零回归可用机制**：健康数据集逐位不变（其幅值组从未触及上限）；data6 的「终端/幅值 μ 指数攀升死亡螺旋」被打破（终端收敛到 0.006 m/0.00004°），但打靶缺陷随之不愈合（µ_m 钉住下无力支付缺陷修复），仍无合法输出——默认不启用；机制实现已于 2026-08-04 证伪清除删除。
- **来源**：L3 层实验。

### ~~data6（long_park，N=738）阶段一收敛性：结构性封闭结论~~（**已作废，根因谱系已变更**）

> **本条目已被后续实测推翻，保留仅作历史记录。下述「结构性封闭」
> 判定与「不得重试」清单在真值幅值上限口径下均已失效。** 后来者不得据此
> 跳过 data6 的重新攻坚——但重启任一旧方向时，必须显式说明其前置条件
> （幅值上限）发生了什么变化。data6 的现行根因见下方「data6 阶段一形式
> 收敛但解跑飞」条目。

- **原现象**：~两个 Milestone 的全部机制变体（信赖域/权重/μ 调度/merit/打靶密度/参考平滑/margin 系列/初值剖面/完整二阶/救援重试）均无法让 data6 阶段一在默认参数下收敛。
- **原根因（已推翻）**：首轮内层即发生 δ→±π/2 奇异区逃逸（data3 同样逃逸但经 λ 累积内屏障 + δ 投影愈合）；长视窗（738 节点、35 打靶节点）下逃逸不愈合，外层进入「μ 指数攀升 → Riccati 病态 → 线搜索冻结 → ρ_reg 溢出」循环。
- **推翻依据**：L5.0 把 δ_max 从假值 0.55 钳到车辆真值 0.47728 后，δ 奇异区逃逸形态**不再出现**；data6 阶段一改为 10 轮形式收敛（终点 0.0012 m/0.006°、缺陷 0）。上述全部变体实验都是在被放大 15% 的假边界上做的，其否决结论不具备可移植性。
- **来源**：实验流水账（原记录）；L5.3 / 评审（推翻依据）。

### data6 阶段一「形式收敛但解跑飞」（真值上限下的现行根因，登记）

- **现象**：真值幅值上限下 data6 阶段一 10 轮形式收敛（终点 0.0012 m/0.006°、缺陷 0），但产出不可用解——**58.8 m vs 输入 36.9 m（+59%）、10 游程、v 全程贴 1.5 上限的 bang-bang 形态**；γ=0.3 时逃逸更狠（单游程 38.8 m、缺陷 0.80 不愈）。后处理无法挽救（阶段二 16 轮耗尽、门控违反 0.435；降级候选运动学速度残差 0.079）。
- **机理（评审判断）**：网格 N=738、dt 固定 ⟹ **总时长是常数**；平滑项 $w_j j^2 + w_\eta \eta^2$ 对「a 恒定 + ω 恒定」的轨迹恰为零；跟踪项已退火到 $w_{ref}=0.078$。**在固定时域里「绕大圈跑 58.8 m」与「老实走 36.9 m」代价完全相同，前者甚至更平滑**——代价函数里不存在任何反对跑飞的项。这是可直接施策的**代价缺项**，不是求解器能力缺口。
- **相关定量事实**：data3 的融化只在末轮 $w_{ref}\lesssim 0.002$ 发生（融化平衡式阈值），data6 的解可用性需要末轮 $w_{ref}\gtrsim 0.3$——单一全局退火率的需求相差约 150 倍。该冲突说明问题在于**退火调度是开环的**，而非 γ 该取哪个值。
- **当前应对方式**：默认参数下回退原始 A\* 路径并携带结构化诊断（分级出口语义）。
- **L6 层结局（2026-07-30 更新）**：L6.1 弧长惩罚（三档全灭：罚 v² 与固定位移需求对拉，代价转嫁安全/幅值门）、L6.2/L6.2b 逃逸冻结（机制落地且健康集零副作用，但冻结不能把已进入跑飞盆地的解拉回——拉回需要在失衡前重新深跟踪，而 μ 螺旋先杀内层）、L6.5 时域分解（探针级证伪：maneuver 粒度子问题原样复现跑飞——时域裕量比在分解下是不变式，决定去留的是局部几何而非视窗长度）全部留档失败。**data6 在 L6 机制集合内无解**。
- **评审补充（本条机理判断的修正）**：上述「固定时域下代价缺项」的表述**不完整**——真正的上游是 **$T$ 本身从未被标定过**：$T=L_{ref}/v_{nominal}$ 且 $v_{nominal}=0.5$ 而 $v_{max}=1.5$，行程预算高达 $3L_{ref}$，data6 的 1.6× 跑飞落在预算**之内**。详见上方「时域 $T$ 是两个空间离散参数的副产物」条目。下一轮应先验证缩短 $T$（原任务书对应条目，零代码探针）而非继续在代价项上加罚。
- **重判结论（2026-07-31，L8 修复后复测）**：「待 L8 修复后重测
  重判」的悬置已结算——L8 修复后 data6 阶段一**可以形式收敛**（边界
  缺陷确系收敛杀手），但收敛解仍是 ~69 m/8 游程的跑飞形态、过不了合法
  性门，生产依旧回退。**「代价缺项」由此重新成为唯一在案根因**（它不再
  只是解释形式收敛解的形态，而是阻断合法输出的直接原因）；L6 层各项否决
  与「data6 在 L6 机制集内无解」复测后**维持成立**（L6.1/L7.1 原碰撞数字
  含图外误报成分，但判定不变）。L7.2 双候选择优对 data6 无效（双候选
  均败）。
- **来源**：L5.3 实测 + 评审机理判断 + Dev Agent 回应（L6 层实验）+ 评审（根因修正）+ Dev Agent 回应（L8 重判）。
- **⚠️ 形态再次变更（2026-08-03）**：「跑飞/代价缺项是唯一在案
  根因」的结论在内层可行性守卫（见下方新增条目）上线后**也不成立**——
  data6 阶段一现行形态为：第 1 轮缺陷注入 1.03e-01 但第 2 轮即愈合归零、
  终端 0.0007 m/0.004° 达标、违反度 1.09→0.087 **单调磨降**，第 7 轮内层
  ρ_reg 溢出致死（restarts=2 后仍溢出）。解在稳步磨向可行而非绕远，
  「代价缺项」叙事失去现象支撑。**现行唯一阻塞 = 病态区 ρ_reg 溢出**
  （评审的定量复核：磨降速率约 ×0.646/轮，外推到容差仅需
  ~3~7 轮、远在 20 轮预算内——「磨降过慢/预算不够」在数据上不成立；
  且 box-DDP 固有性质决定 ρ_reg 对盒钳制分量无收缩作用，提高 reg_max
  理论上无效，责任指向增广 Hessian 本身的病态/控制盒饱和）。对症方向：
  逐约束罚参数/前馈信赖域盒/罚参数回退（第七节 N1~N3 候选）或
  δ→κ 基变换（离线可行性论证见 review-log，建议排在前三者之后）。
- **⚠️ 形态第三次变更（2026-08-03，N1~N3 上线后复测，上方「唯一阻塞 =
  ρ_reg 溢出」已作废）**：N1/N2/N3（逐元素罚参数、前馈信赖域、罚参数
  回退）合入后 data6 阶段一现行形态为**两个候选各自不同的失败**：
  - **熔化候选**：外层 18 轮 **CONVERGED**（终端 0.0002 m/0.005°、
    ineq 0.0144、defect 0、μ 到顶 1e6），但**解侵入障碍 0.4643 m**
    （阈值 0.020），且融化把段数做**多**了（6→8）；重锚候选被 Q3
    判据正确否决（侵入 0.7779 m）。
  - **控制（nomelt）候选**：第 4 轮 `INNER_SOLVER_FAILED`，δ 逃逸到
    −1.388 rad（δ_max=0.477，已在 tanδ 奇点盆地内），μ 涨不上去
    （回退预算 2 次耗尽）。
  双候选择优取控制，最终报 `STAGE_ONE_NOT_CONVERGED`。**结论：阻塞点
  已从"数值求不动"变为"求得动但求错了地方"——AL 各组全部达标而解深度
  侵入障碍**，说明代价里避障项的相对权重不足，而非内层病态。
- **根因（2026-08-03 定位）：固定权重 ESDF 软代价 vs 每轮 ×10 增长的
  AL 罚，交换比随轮次单调向 AL 倾斜**。ESDF 在本架构里是固定权重软
  代价（不是 AL 组），而 AL 罚权重从 1 涨到 1e6；长场景跑到第 18 轮时
  "少侵入 1 cm"能换到的 AL 违反度改善已经微不足道，优化器理性地选择
  牺牲避障。**全局提高 ESDF 权重不是解**（已证伪：weight_safe 300 起
  首轮即因三次罚梯度过大把状态打飞，1000 时阶段一 outer=0 当场死，
  10000 时 v 冲到 −8.04；margin_safe 0.10 四数据集全灭）——首轮 μ≈1
  时 ESDF 已经足够强，问题只出在后期相对比例。

### 驻留窗重定时边界速率阶跃伪影（登记）已通过边缘斜坡修复

- **原记录**：「驻留插入窗口边界的重定时缩放断点伪影」条目（窗速未受帽约束的降级候选可顶穿运动学速度门，实测 0.061~0.068）。
- **修复**：`assembleRetimedTrajectory` 改为边缘斜坡重定时——局部时间倍率 ρ(τ) 在窗口两端经 2 步斜坡从 1 平滑过渡到 r（σ(τ)=∫ρ 逆映射闭式求解），边界点对的梯形配点残差退回原轨迹一致值；基线输出运动学速度残差全面改善（data3 0.0453→0.0176、data1 0.0269→0.0136、data7 0.0222→0.0098），长度/段数/合法性逐位保持。回归测试 `FastWindowFlanksKeepBoundaryResidualBelowGate` 钉住（窗缘 |v|=0.35 剖面下阶跃版本残差 0.15~0.2、斜坡版本 ≤0.05）。
- **备注**：原记录的两个备选方向中的 (i)（窗口外延到自然低速点）经分析不可行——窗口外沿只会更快；斜坡方案即原记录的 (ii)。
- **来源**：。

### iLQR 曲率正则与 κ 门（L5 层已证伪方向与口径事实，勿重试）

- **曲率正则 ℓ_κ=w(tanδ/L)² 按 spec 三档 {22,67,225} 全部碰撞出局**：
  该三档以平滑项为对拉参照，把 ESDF 安全罚在 margin 处的梯度压过一个
  数量级，优化器宁穿障碍也不转弯；细化档 {1,2,5} 不移动 max κ、P95
  仅微降而长度爆炸（data3 +1.4%~+14%），且对超上限参考明确有害
  （data7 碰撞随权重单调恶化 0.028→0.036）。**连续贴顶是前端参考的
  固有形态（四数据集输入 P50=0.172~0.185），惩罚 κ 就是惩罚环境可达性
  本身**——机制实现已随 2026-08-04 证伪清除删除（记录时为 `weight_curvature=0` 保留），不建议后续再试
  同族形态（含 δ² 类罚项）。
- **κ 门的口径事实（测量结论，非可调参数）**：
  1. 四数据集原始 A* 路径在大部分弧长上贴着/超过车辆物理上限
     （P50=0.172~0.185 /m vs κ_max=0.1724）——「输出曲率贴顶」是前端
     路径的固有形态而非求解器退化；形态门（P95≤0.8·κ_max）在这些
     数据集上物理不可达。
  2. AL 不等式的平衡残余使输出可能落在幅值上限之上，但**最终标定下实测
     残余极小**：最终配置的 max κ ratio 为 1.00015 / 0.99655 /
     0.99295（data3/data1/data7），实质已满足严格 1.0。把求解侧 δ 边界
     内缩 2.5% 则四数据集全部不可行（环境处处要求贴限转弯），故**边界
     只能取车辆真值、不得再内缩**。
     - **验收包络裁决**：`tool/tune_ilqr.cpp` 中期采用的
       **1.04 包络已被否决**，收紧为 **1.002**（纯数值容差带）。1.04 会
       放行真正 4% 的超限（δ 达 0.494 rad）而不报警，既掩盖回归，也与
       「输出必须对真实车辆可执行」的前提冲突。
     - **生产侧仍存缺口（待修）**：`post_stage.amplitude_check_tol = 0.05`
       是所有量共用的**绝对**容差，对 δ 而言等价于允许 0.527 rad →
       κ=0.195 = **113% κ_max**——**校验门比验收门还松**。应改为按量分设
       相对容差（δ/ω 用 ~0.2% 相对值），否则 clampToVehicleParams 的口径
       修正在校验层仍有 13% 的漏洞。
  3. 输入路径超上限时，「参考重锚一轮」（把阶段一解重建为新参考并
     热启动重解）能把 ESDF 平衡残余压回门内（data7 0.031→0.0098、
     data1 0.0116→0）；多轮迭代实测可发散，必须限一轮
     （`reanchor_intrusion_threshold` 默认 0.01 m，触发式、健康数据集
     侵入为 0 不触发）。**（后续：2026-08-05 消融复验证实该机制在
     ESDF 逐轮调度使阶段一侵入恒归零后再不触发，关闭与开启逐位一致，
     已按证据删除实现，见文末第二轮消融条目。）**
- **真值上限下的新坑**：data6 阶段一从「δ 奇异区逃逸不愈」变为
  「形式收敛但解不可用」（10 游程/58.8 m 的 bang-bang 形态、v 贴
  1.5 上限）——弱退火末轮跟踪过弱导致解逃向便宜盆地；γ=0.3 时
  逃逸更狠（单游程 38.8 m、缺陷 0.80 不愈）。保持强跟踪与融化所需
  深退火在单一全局调度下需求相差约 150 倍，不可兼得。
- **来源**：L5 层实验（review-log 回应）。

### iLQR 幅值上限曾长期与车辆物理参数脱钩（已修复：clampToVehicleParams）

- **现象**：iLQR 链路的 δ/ω 幅值上限曾以 JSON 硬编码值运行
  （0.55/0.5），比车辆物理参数（0.47728/0.4）放大 15%/25%，对应
  曲率上限被放大 18.5%（0.2044 vs 0.1724 /m）；全部「合法」输出实际
  贴着被放大的假边界运行（κ≈0.2 = 113% 真值上限），对真实车辆不可
  执行。三道校验全部漏检：`validateOutput` 的幅值复检取同一被放大
  的配置值（自检自）、`Trajectory::validate` 的运动学门只查配点自洽
  残差不查绝对上限、`tool/tune_ilqr` 从未量测曲率（对照
  `tool/tune_minco_theta_s.cpp` 一直在报 `kappa_ratio`）。
- **根因**：iLQR 链路从零处引用 `VehicleParams::max_steer_angle`/
  `max_steer_rate`（对照：MINCO_THETA_S 链路经 `DeriveKinematicsConfig` 显式
  同源）；`synchronizeAmplitudeBounds()` 把 JSON 值单向传播为唯一权威
  来源，没有任何车辆参数收口。
- **当前应对方式**：`iLQRConfig::clampToVehicleParams` 已落地（δ_max/
  ω_max/a_max 只准收紧到车辆真值并注入轴距），`optimizeiLQR` 单一
  收口点先钳制再同步；结构体默认值与 `data/ilqr_config.json` 已改为
  车辆真值；`tool/tune_ilqr.cpp` 已接入 `max_kappa`/`kappa_p95`/
  `kappa_ratio`/`max_omega` 量测与门检；`audit_ilqr_post` 的 `kappa_cap`
  改用车辆真值。历史四数据集数字（/各表）均为假上限口径，
  真值口径见 docs/iLQR.md 3.8 节。
- **后续解决计划**：无；若新增算法路径，幅值边界一律经
  DeriveKinematicsConfig/clampToVehicleParams 同源，不得再以 JSON 硬编码。
- **来源**：前置复审发现 1（评审记录）与 L5.0 落地。

### 方法论教训：错误的物理边界会系统性污染所有基于它的方案裁决（跨 Milestone）

> 这一条不是某个具体机制的坑，而是**如何解读历史否决记录**的元规则。
> 与「反复失败即触发 debug-circuit-breaker」并列，属于流程级约束。

- **事实**：/与累计 20+ 个变体的否决结论，全部是在
  δ_max=0.55（车辆真值的 115%）的假边界上取得的。边界修正后，其中至少两条
  裁决直接翻转：
  1. **γ=0.3 + 阶段二跟踪权重地板**：判「data3 融化到 9→5 但长度
     +7.5% 超帽，不可采纳」；真值上限下同一配置给出 **9→7 且长度 17.56 ≈
     未融化基线 17.55（几乎零长度代价）**，成为最终采纳配置。
  2. **L4.3 迭代式融化**：判「不实施」；以「侵入量触发的单轮重锚」
     形态复活后，是 data7 从回退翻到合法输出的唯一功臣。
  3. **L2.1「参考曲率伪影不存在」**：该结论用 `kappa_cap = tan(0.55)/L`
     判定，按真值 0.17239 重判则 data1/data7 参考峰值超限 8%/9%、data3
     超 2%——结论反转。
- **规则**：
  1. 任何「已证伪方向」记录都必须**同时记录当时的物理边界/量测口径**。
     本仓历史条目若缺该信息，视为「口径未知」，不得作为拒绝重试的依据。
  2. 发现口径缺陷后，**必须重跑（而非沿用）该口径下的全部效果结论**，
     包括看似无关的收敛性判定——data6 的根因谱系就是这样整体变更的。
  3. 重启一个已登记的否决方向**不算重复踩雷**，但必须在 review-log 中
     显式说明「前置条件发生了什么变化」，否则按重复踩雷处理。
- **根本预防**：任何进入代价/约束/校验的物理量边界，其唯一权威来源必须是
  `VehicleParams`（或等价的物理参数结构），配置文件只允许**收紧**。
  调参工具必须量测并上报该量的实际取值与上限比值——iLQR 侧这个问题拖了
  三个 Milestone 才暴露，直接原因就是 `tool/tune_ilqr.cpp` 从未量测曲率，
  而 `tool/tune_minco_theta_s.cpp` 一直在报 `kappa_ratio`。
- **第二个实例（把本规则从「边界」推广到「可行域」）**：
  ESDF 地图外返回「距离 0 + 梯度 0」使**可行域上出现了一个没有出口的洞**，
  同样系统性污染了 data6 上 30+ 个变体的否决结论。它与 δ_max 假边界的
  区别只在于：前者错的是**约束边界的数值**，后者错的是**约束在定义域
  之外的语义**。**推广后的规则**：证伪记录必须同时留档「当时的物理边界
  **与可行域定义**」；且**任何看似不可解的病态，先怀疑可行域被实现缺陷
  破坏，再怀疑算法能力不足**。
- **配套的诊断规则（追加）**：
  1. **热路径上逐次打印的告警等于没有告警**——本次缺陷的告警从起
     每次运行刷约 8 万行，三个 Milestone 无人查看。告警一律改为
     **计数 + 单次汇总**，并升为结构化诊断字段。
  2. **标量化的违反度必须可分解**——单一 `ineq` 数字无法区分「图内轻微
     贴障」与「图外常数平台」，这直接导致多轮评审把出界误读为碰撞。
     任何聚合指标都必须同时输出其分项归因。
- **来源**：前置复审 + 评审归因核实 + 评审
  （ESDF 可行域缺陷）。

### iLQR 幅值违反度（ineq）数值在 Q4 归一化前后不可直接比较（口径登记）

- **现象**：`AlConstraintSnapshot::max_amplitude_violation` 与 `violation_norm`（日志中的 `ineq=` 字段、审计工具输出）在 2026-08-03（Q4）之前是**原始物理量纲**（v²/a²/ω² 平方形态与 δ 线性形态混合的 max(0,g)），之后是**归一化量**（各约束残差除以其自然尺度——平方形态 2×上限²、δ 线性形态上限，数值即「相对上限的比例」）。同一物理状态在两个口径下的读数不同（例：δ 绝对违反 0.0053 rad，旧口径读 0.0053、新口径读 0.0053/0.47728 ≈ 0.0111）。
- **影响**：历史留档日志（~与复测基线）中的 `ineq=` 数值与 Q4 之后产出的同名字段**不可直接比较**；`inequality_tol` 同步从 0.01 改为 0.021 以保持 δ 的判决口径（0.021×0.47728 ≈ 0.0100 rad，四数据集行为逐位不变）。λ 更新与 μ⁰ 标定公式仍消费原始残差（不受影响）；终点组门控比较量（‖c‖）未归一化，不受本条影响。
- **当前应对方式**：新口径以 `al_outer_loop.h` 的结构体注释为准（原始残差字段 vs 归一化聚合字段已分别标注）；判读历史日志时按上例换算。
- **来源**：评审 B2/B3（快照契约漂移与混合量纲修复）。

### iLQR 内层收敛判据不检查可行性（已根治：内层可行性守卫）

- **现象**：AL 罚权重极大（μ 达 1e6）时增广 Hessian 病态、线搜索只接受 α→0 的微步，`MsIlqrSolver` 的相对代价判据（`cost_change_tol`，尺度盲）在 1~9 次迭代后即报 `CONVERGED_COST` 退出——缺陷完全未愈合却被外层当成「子问题已解」，是 data6 阶段一「注入恒定、吸收归零」死锁的直接触发器；梯度判据出口同样不看可行性。
- **根因**：两个收敛出口（`CONVERGED_COST`/`CONVERGED_GRADIENT`）都没有「‖d‖ 必须小」的守卫；`gradient_tol=1e-8` 过紧从不先触发，实际只剩尺度盲的代价判据在起作用。
- **当前应对方式（已根治）**：`MsIlqrConfig::convergence_defect_tol`（默认 1e-3，inf 范数）——两个收敛出口仅在打靶缺陷已愈合时允许触发，否则继续迭代（超限按 MAX_ITERATIONS 如实上报）。实测：data7 由回退翻转为合法输出（6→4/16.73 m），data1 逐位不变，data3 无结局回归；data6 的缺陷死锁形态随之消失（缺陷第 2 轮即愈合，见「data6 形式收敛但解跑飞」条目的形态再变更记录）。
- **来源**：spec §2.3/§10.2 根因分析与修复（`build/log/accept_q1a3.txt`）。

### iLQR ALTRO 式外层门控与线搜索 α 下限（已证伪方向，勿重试）

- **ALTRO 稳定性门控**（子问题没解好时不加罚：只更新 λ、μ/退火冻结，连续 K 轮无改善熔断；`AlOuterLoopConfig::stationarity_gating_enabled` 默认关闭）：四数据集实测全员阶段一失败——健康求解在违反度磨降期**需要 μ 升级**继续压残余（旧排程 ×10 升级恰好是正确处置），冻结 μ 直接饿死修复；「需要升级的暂时停滞」与「结构性死锁」在单轮可观测量（退出状态/本轮代价下降/违反度改善）上**无法区分**（该判据问题与 L3.1「无有效 κ 分离区间」同源）。机制实现已于 2026-08-04 证伪清除删除（含单测），不建议以任何单轮可观测量形态重启。
- **线搜索 α 下限**（候选步长低于下限按失败处理；`MsIlqrConfig::line_search_alpha_min` 默认 0 关闭）：1e-8 误杀健康首轮（合法步 < 1e-8 首轮即 INNER_SOLVER_FAILED）；1e-12 误杀对偶热启动的病态阶段二（种子 μ=1e6 合法需要 α < 1e-12，data1 由成功翻转为回退）。任何高于自然回溯末端（β^50 ≈ 1e-15）的下限都会误杀——机制实现已于 2026-08-04 证伪清除删除，不建议再试。
- **δ 投影后级联重积分**（消除投影缺陷注入）：见「换挡区 tanδ 奇异区漏洞」条目的前提修正——四数据集全面回归，已回滚，勿重试。
- **来源**：Q1.a/Q2 实验流水账（`build/log/accept_q1a.txt`、`accept_q1a2.txt`、`accept_q2.txt`）。

### iLQR 重锚步骤曾缺少接受判据（已根治：ShouldAcceptReanchor；机制整体已于 2026-08-05 消融后删除）

- **现象**：阶段一解侵入超阈触发参考重锚重解时，接受条件只判 `status == CONVERGED`，不判它要治的那个指标是否真的下降——data3 实测重锚把碰撞侵入 0.0157 m（在 0.02 门内）恶化成 0.0380 m（越门）仍被无条件接受，代码注释写的「任何出口都不比原解更差」与实测矛盾，直接造成 data3 整体回退。
- **当前应对方式（已根治）**：`PostProcessor::ShouldAcceptReanchor`——仅当重锚收敛**且侵入确实下降**才接受，未收敛或侵入不降（含持平）一律保留原解；接受/拒绝均如实记日志。实测 data3 的重锚恶化被拦截（`reanchor rejected`），data1/data7 的改善型重锚（0.0317→0.0194 等）行为逐位保持。链路其它「重解后接受」位置已复核：rescue 延续救援的接受条件是「替代解收敛而原解未收敛」（严格改善判据），无需改动。
- **来源**：spec §2.6 与 Q3 修复（`build/log/accept_q3.txt`）。

### iLQR `amplitude_delta` 校验门曾与 AL 交付能力口径失配（已根治：口径对齐 0.021）

- **现象**：合法性门 `amplitude_delta` 要求行驶点 |δ|/δ_max−1 ≤ 0.002（0.2%），而 δ 上界在 iLQR 里是 **AL 软不等式**，只保证残余违反收敛到 `inequality_tol`（0.01 rad 绝对 ≈ 2.1% 相对）——外层认为已达标的解被后处理门判死（data7 实测 1.62% 即回退）。横向对照：MINCO_THETA_S 四数据集交付的 κ 超限 0.27%~1.16%，同一 `Trajectory::validate()` 判合法——把 iLQR 的 0.2% 门套到 MINCO_THETA_S 的解上，MINCO_THETA_S 四个数据集全部被判不合法。
- **根因**：门标定错误（注释称 0.2% 是「数值容差带，不是工程让步」，与 AL 的实际交付能力不符）；同时 `inequality_tol` 存在量纲错配——0.01 的绝对容差对 v² 平方形态等价 0.22% 相对、对 δ 线性形态等价 2.1% 相对，同一容差对 v 的严格程度是对 δ 的 10 倍。
- **当前应对方式（已根治）**：① 校验门与 AL 终止判据取同一包络——`amplitude_check_rel_tol` 0.002→**0.021**（物理论证：δ 相对超限 ε 映射 κ 相对超限 ≈1.17ε，2.1% 对应对最不利弯半径收缩 13 cm，低速下由下游执行限幅吸收；≥ MINCO_THETA_S 实际交付 1.16%）；② 幅值违反度全维**归一化**（各约束残差除以其自然尺度），`inequality_tol` 0.01→0.021（保持 δ 的既有判决口径，λ 更新仍用原始残差，四数据集行为逐位不变）；③ MINCO_THETA_S/iLQR 合法性口径统一（tune_minco_theta_s 的 `legal` 新增幅值硬限复检，与 tune_ilqr/生产校验门同包络 κ 2.47%/ω 2.1%）。collision/终点/amplitude(v/a) 门未动（不在授权范围）。
- **来源**：spec §2.7/§10.6 与 Q4 修复（`build/log/accept_q4b.txt`）。

### MINCO_THETA_S 链路换挡 cusp 处的 δ̇（ω）单点尖峰（门口径统一时发现，未修复，后续专项）

- **现象**：统一 MINCO_THETA_S/iLQR 合法性口径（新增幅值硬限复检）后发现：MINCO_THETA_S 四数据集中三个的最终轨迹 max|δ̇| 超车辆 max_steer_rate（0.4 rad/s）——data3 0.445、data6 0.417、data7 **1.116**（2.8 倍上限），均为**单点**且位于换挡 cusp 的蠕行速度区（|v| 0.025~0.28 m/s）。MINCO_THETA_S 侧 κ 复检（1.0027~1.0116）全部通过；此前「MINCO_THETA_S 四数据集全部合法」是在「只查 `Trajectory::validate()` 三门、不含幅值复检」的较弱定义下成立的。
- **根因**：θ-s 参数化下 δ̇=L(θ̈ṡ−θ̇s̈)/(ṡ²+L²θ̇²+ε_g)，换挡尖点 ṡ≈0 处分母近奇异、解析反解的 δ̇ 被放大（防奇异只由 ε_g 与软惩罚兜底，无硬限）；蠕行速度下该尖峰不承载位置级可行性信号（θ̇=vκ≈0），但**时间口径上确实超出了执行器速率规范**——下游若按时间戳执行，执行器无法跟踪该瞬间的转角指令。
- **当前应对方式**：不处理（属 MINCO_THETA_S 链路新缺陷，不在范围）；tune_minco_theta_s 已输出 `omega_over`/`omega_worst` 取证列（超限点数与最不利点上下文），统一口径下 MINCO_THETA_S 合法性为 1/4（仅 data1 全过）。
- **后续解决计划**：单独立项评估——候选方向：cusp 窗口内 δ̇ 硬限重定时（与驻留插入同族的时间拉伸）、`MincoThetaSSolver` 防奇异惩罚的硬通化、或输出侧对 cusp 单点尖峰的物理滤波（保留几何、放宽时间戳）；评估前不得为通过门而简单调大容差。
- **来源**：Q4 门口径统一实测（`apa_tune_minco_theta_s` 的 `omega_over` 取证）。

### iLQR 求解器数值层调度（复测结论，勿重试）

- **完整二阶 iLQR（`APA_ILQR_FULL_HESSIAN`）**：前置条件变更（真值幅值上限 + L8 修复 + 内层可行性守卫 + merit 量级挂钩）后复测——data3/data1 阶段一直接不收敛（两个回归），data7 略优（16.54 vs 16.75），data6 依旧回退；与 L3.3 原判一致，**维持证伪**（`build/log/tune_q8_fullhessian.txt`）。两次独立边界下同向证据表明关闭是稳健的算法性质。
- **幅值组 μ 上限（`amplitude_mu_max`=1e4）**：前置条件变更后复测——健康集逐位不变、data6 违反度磨降期延长（1.09→0.087）但第 7 轮仍 ρ_reg 溢出，结局零变化；与 L3.5 同结论，**零收益不采纳**。
- **来源**：Q1.b/Q8 实验流水账。

### iLQR 终端弧长不等式守卫（Q5 已证伪方向，勿重试）与 ℓ 簿记状态的缺陷隔离（保留）

- **现象/机制**：第 8 维簿记状态 ℓ（ℓ⁺=ℓ+√(v⁺²+ε)·dt）+ 终端 AL 不等式（ℓ_N ≤ ratio·L₀），假设是按住「绕远无成本」让 data6 收敛到短合法解。实测三档比值（1.05/1.10/1.15）data6 全灭：三档墙全部被自然解压线吸附（融化盆地自然解 ℓ ≥ 42.4 m ≈ 1.15×~1.5× 参考），λ_ell 每轮 += μ·g 无界累积使终端 ℓ 梯度追上终端位姿 μ=1e6，Riccati 在终端牺牲航向换长度（航向 2.5°→65° 逐轮爆炸）、打靶缺陷撕开、内层 ρ_reg 溢出。墙是单向屏障——当前点 g<0 时对越墙试探点仍激活，basin 从墙设定起即被塑形。
- **裁决**：证伪不采纳，且**已整体回退**（2026-08-03 人工裁决）——第 8 维 ℓ 状态即使守卫默认关闭也扰动刀刃案例（data3 段数 5→7、data7 +0.49 m，均合法但更差），「关闭零成本」不成立，代码/测试/JSON 映射全部移除、恢复 7 维（accept 双跑与 accept_n1s2.txt 逐位一致）。侦测正确、执法失稳——任何「终端 AL 硬墙」变体（含改 λ 更新规则的同族形态）都不要重试；若未来重提绕远守卫，应走运行代价（Σw|v|dt）类平滑形态并先小范围验证不引入新失效模式。
- **保留的部分**：无（缺陷隔离与 `arc_res` 取证字段随整体回退一并移除——簿记状态本身已不存在）。经验教训留档：ℓ 类簿记状态的打靶缺陷是结构性产物，若未来再做状态增广，缺陷范数/merit/收敛判据必须同步考虑「不为簿记量付款」的隔离设计。
- **来源**：review-log Q5 条目（`build/log/tune_q5b.txt`/`tune_q5c.txt`）。

### iLQR 退火逃逸冻结在「收敛但侵入」形态下重试仍证伪（Q5b，勿再重试第三形态）

- **现象**：`anneal_freeze_ref_length_ratio`（生产默认 0=全关）在 data6 新形态下重试：data6 第 2 轮触发冻结（w_ref 锁 0.900）后终端迅速达标（0.002 m/0.05°），但 ineq 停在 1.75~3.19 磨不动、第 5 轮内层溢出——「贴参考」与「幅值可行」不可兼得；1.02 档在 data3 上被阶段一瞬态（解长度短暂 >1.02×参考）误触发，w_ref 锁死高位、阶段二失活（9→7/17.66 → 9→9/24.73 质量大退）。
- **裁决**：与 L6.2b（旧「跑飞」形态证伪）合并——两种形态下冻结都不是解；健康集存在瞬态误触发的固有风险，阈值没有安全档。
- **来源**：review-log Q5b 条目（`build/log/tune_q5freeze.txt`）。

### data6 综合诊断（收尾形态：三方向收敛后的最终结论）

- **最终形态**：data6 阶段一在现行机制下不存在同时满足「贴参考 ∧ 幅值可行 ∧ 碰撞合法」的 basin——自由 basin 收敛但绕远侵入（ℓ 1.2~1.5×、侵入 0.44 m、3 万级域外查询）；弧长墙 basin 被 AL 压墙失稳；高 w_ref basin 死于幅值不可行（ω 需求 1.4~1.8 rad/s vs 上限 0.4，源于内层第 0 轮利用 tanδ ±π/2 奇点「原地免费转头」后收不回盒，`[AUDIT-R0DELTA]` 取证 δ=±1.569 rad/v≈−0.1）。唯一产出过的合法改进解（N2 信赖域变体 55.93 m）越长度门 1.05×——**幅值可行性要求的长度与长度门互斥**。参考自身 κ 仅微超 0.12%（远在输出门包络内），几何上不是主要障碍。
- **结论**：配置级候选全部穷尽；回退到输入在现行约束合同下是正确答案而非求解器缺陷。剩余结构性方向只有 Q6（δ→κ 基变换，消除 tanδ 奇点，候选，多日工作量且 spec 已明示可能无效）。
- **来源**：review-log Q5/Q5b 条目与 `[AUDIT-*]` 取证。

### iLQR data6 配置级扫描终局与 ESDF 逐轮调度的边界（留档，勿重试）

- **ESDF 逐轮量级调度已采纳落盘**（`esdf_scale_growth=1.5`/`esdf_scale_max=50`，配套 `cost_change_tol` 1e-6/`gradient_tol` 1e-5/`mu_growth_factor` 3.0/`max_outer_iterations` 30）：四数据集阶段一侵入全部归零，data3 9→5/17.078（阶段二）、data1 11.687、data7 6→4/15.489。**边界**：它只是「ESDF 提升为真正 AL 约束组」的开环近似；继续加大 γ/上限（1.8/100、2/100、3/1000、10/1e6）单调退化，勿再扫。
- **本轮证伪（勿重试）**：`steer_domain_guard` 全档（0.6~1.2，对 data6 无效且使 data3 退化，机制实现已于 2026-08-04 证伪清除删除）；全局 `weight_safe` 抬权（300 毁 data6 双候选、1e3 当场死、1e4 全灾难）与 `margin_safe=0.10`（四数据集全灭）；`weight_delta_guard` {1,10}；`candidate_anneal_gamma` 0.8/0.1/0.25；`anneal_freeze_lateral_deviation=0.5`；`trust_region_initial=0.5`（从不 binding——Δ_max=2.0 大于控制盒，输出与基线逐位一致）；`shooting_interval` 10/12/15/40（仅 10 单独可 legal 但 +31% 长度且对减段零价值，脆弱的偶然分支）；内层迭代上限 100/200；`reg_increase` 2/3/5；`merit_mu_al_ratio` 0.01 / `merit_mu_max` 1e5；`mu_growth_factor` 2/2.5/5；`mu_gate_kappa` 0.99；`melt_crit_threshold` 1e3/2e4/1e5；内层容差 (1e-5,1e-4)；`max_mu_backoffs` 6/10（同一轮内耗光——真·病态而非预算不足）。
- **data6 最终诊断（架构自由度问题，非调参问题）**：终点/缺陷/侵入均达标后，唯一阻塞是单节点 δ 超限（~15%~20%、v 压线）——该处几何要求的转弯半径超出车辆能力。后续机制候选（按推荐序，均超出范围）：② ESDF 提升为真正 AL 约束组（自带 λ/μ）；③ δ→κ 基变换（离线论证见 review-log）。~~① 自由时间/局部时间缩放变量~~ **已在 E2 证伪**（见下条）。
- **来源**：review-log 各节（评审方亲自实现的完整实测记录）。

### iLQR 时间缩放第 3 控制维「真·自由时间」（E2 已证伪并整体回退，勿重试同族形态）

- **机制与评测**：s 作第 3 控制维（物理步长 dt·s，Box-QP 硬盒），完整 TDD 落地（s 维动力学/雅可比/Hessian 全切片 FD 对拍）。钉死态（s≡1）与基线**不逐位一致**（data3 阶段二丢失 9→7/22.65、data7 +0.23 m）——维度增广改变 Eigen 求值核的每个乘积路径，刀刃盆地（阶段二对偶种子 μ=1e6）对构建级扰动的敏感使「关闭零成本」两轮修补后仍不可达；开盒（[0.5,2.0]/[0.3,3.0]）后 data3/data1 双双回退、**data6 依旧死于同型单节点 δ 病态**（δ=-0.550 vs 上限 0.477）。
- **裁决**：证伪并整体回退（回退后 735/735 + accept 与 R2 基线逐位一致）。机理：自由时间对治「时间预算不足」，但 data6 终局病态是**几何 δ 超限**（车辆 κ 上限 vs 局部几何需求），时间自由度买不来转向角。
- **方法论红线（Q5 弧长状态 + E2 时间控制维两次同型失效后固化）**：**任何「加维度」（状态维/控制维）的提案，必须先给出钉死态逐位零扰动的可信论证再开工**——本求解器的健康集解坐在构建级扰动可翻转的刀刃上，维度增广即使逻辑默认关闭也必然扰动它们；参考侧（数据/配置）变更与求解器侧（维度/数值路径）变更的扰动风险有本质差别，优先选择前者。
- **附带留档**：3 维改造曾暴露「按索引逐项赋值构造控制量」的初始化陷阱（未赋值分量携带垃圾值）——2 维时代恰好全覆盖无害、增维即致命；随回退消失，但同类构造在新维度引入时仍会复活，值得在下一次维度变更时优先排查。
- **来源**：review-log E1b/E2 条目（`build/log/tune_m013_e1b.txt`/`tune_m013_e2.txt`）。

### iLQR 在 `data6` 上的能力边界：解逃逸而非"几何 δ 超限"（2026-08-04 修正旧诊断）

- **现象**：iLQR 两阶段管线在 `data6_long_park` 上双候选（melt / control）均不收敛，
  最终 `STAGE_ONE_NOT_CONVERGED` 并回退到原始路径（6→6，长度 36.8623 不变）。
- **根因（本轮 `[AUDIT-OOM]` / `[AUDIT-R0DELTA]` 实测定位，推翻此前"几何 δ 超限、
  时间自由度买不来转向角"的叙事）**：
  1. `data6` 的 ESDF 越界查询达 11809 次，data3/data1/data7 分别为 0/10/0，相差三个
     数量级。而几何核对表明原始路径含车身外接圆（R=4.01 m）后仅占
     x[−12.61,7.80] y[−4.01,13.35]，完全落在 36 m×36 m 地图内——越界完全由**解逃逸**
     造成：失败解到达 x≈−16.03，相对参考横向偏离约 7.4 m，叠加外接圆后越出 −18 边界，
     越界点全部走 L8.1 恢复场，产生与逃逸对抗的人工拉力，进一步恶化条件数。
  2. 逃逸的触发点在**第 0 轮**即出现：node=407 处 δ=−1.56886 rad（tanδ 奇点 ±1.5708），
     该处 v=−0.16。低速段 θ̇=v·tanδ/L≈0 使 δ 成为弱可观测方向，首轮幅值罚 μ=1.0 过弱，
     δ 自由漂移至奇点后 Hessian 病态。
- **关键裁决：回退是正确保护，不是缺陷**。全量搜索中唯一能让 `data6` 收敛的配置是
  `amplitude_mu_initial=1000`（含与 `anneal_gamma` 0.2/0.15 的组合），但其解为
  6→10/46.80 m、6→8/54.22 m、6→10/46.80 m——**段数与长度均劣于原始路径（6 段/36.86 m）**，
  且会连带使 data3/data7 塌陷。即在 `data6` 上「iLQR 收敛」与「iLQR 解更优」并不等价。
- **已证伪的修复路线**（详表见历史开发记录 E4 节）：
  退火深度 `anneal_gamma`、跟踪权重 `weight_ref_base`、首轮幅值罚 `amplitude_mu_initial`、
  δ 软护栏 `delta_guard`×`weight_delta_guard`、转向域硬守卫 `steer_domain_guard`、
  冗余折返修剪 `cusp_prune.max_prune_arc`、margin 救援 `rescue_margin_safe`、
  参考曲率投影 `curvature_projection.cap_ratio`——**全部对 `data6` 无效或净负**。
- **能力边界判断**：`data6` 的困难是问题本身的（长距离泊车 + 车身外接圆 4.01 m +
  36 m 见方小地图），融化后中段的可行空间不足以容纳最小转弯半径约 5.6 m 的绕行，
  不是调参可解的数值问题。按 debug-circuit-breaker 精神停止在该方向继续投入。

### data6 的处置结论：回退是正确保护，而非缺陷（2026-08-04 定案）

> **2026-08-04 晚间修正（本条定案的两处论断已被证伪，保留原文仅供追溯）**
>
> 1. 「data6 的参考邻域内不存在既可行又更优的解」**是错的**。MINCO_THETA_S 在同一
>    场景给出 6→4 / 32.52 m（短于原路径 36.86 m）且与初值同伦的解——解
>    存在，是 iLQR 找不到。当时把「本求解器找不到」误当成了「不存在」。
> 2. 「必须大幅偏离参考才可能可行」**也是错的**。启用参考管道后阶段一解
>    的总弧长为 37.17 m，与参考 36.86 m 基本重合，vmax 从越界的 1.50238
>    回落到 1.16，图外查询 11809→135。几何贴合完全可以做到。
>
> 修正后的认识：data6 的真实失败链是「逃逸 → 阶段一弧长膨胀到 67.4 m →
> 时间网格由参考钉死（73.7 s 不变）→ v/a 被迫超限 → ineq=0.2516 不达标」，
> 终点误差（1.1e-4 m）与 defect（0）始终完美。管道已消除其中的弧长膨胀，
> 剩余阻塞是内层求解器在该规模下第 0 轮的收敛能力（末端裂出碎段、换挡处
> a 超限 55%），属**求解器鲁棒性**问题，不是问题结构问题。
>
> 回退分支目前仍是正确的保护行为（它拒绝的确实是更差的解），但 `legal=0`
> **应当**作为待解决的求解器缺陷跟踪，而非「场景固有局限」。详见
> 历史开发记录的 E7~E9 条目。

在 data6 上做过的全部尝试（幅值罚初值、退火、逃逸冻结、cusp 剪枝、曲率
投影、ESDF 罚形状 Huber 化、tanδ 奇点线性化、定义域守卫、转角软罚及其
两两组合）中，**唯一**能让 iLQR 在 data6 上收敛的是 `amplitude_mu_initial`
≈1000 一族；而该族给出的解无一例外**同时更差**：段数 6→8 或 6→10、长度
36.86→46.80~54.22 m（+27%~+47%），且会连带摧毁 data3/data7。

因此在 data6 上「iLQR 收敛」与「iLQR 解更优」是两件事。当前落到原始 A* 路径
的回退分支是**正确的保护行为**：它拒绝的是一个比输入更差的解，不是在掩盖
求解失败。判据 `legal=0` 应据此解读，不应作为必须消除的缺陷跟踪。

根因是场景几何而非参数：data6 到障碍的中位/最大净距为 3.19/6.04 m，远超
车辆覆盖圆半径，存在大片 ESDF 代价与梯度**双零**的区域；跟踪权重退火到
0.024 后该段几乎无约束，「向外甩」同时降低跟踪代价并放松转角限制，是一个
真实的下降方向。data1/data3/data7 之所以稳定，是因为其最大净距（2.15~
2.68 m）小于覆盖圆半径，ESDF 处处非零把解钉住——这是**场景偶然赋予的**
空间稳定性，不是架构提供的。任何足够开阔的场景都会失去它。

要结构性解决需要引入与障碍无关的空间锚定（如逐节点参考管道软代价，管道
内零代价、越界才罚），属架构级改动，已超出本 Milestone 范围。

### iLQR 证伪机制实现的第二轮整体清除（2026-08-04，人工指令）与 γ_cand 配置漂移事件

- **现象**：iLQR 调参历程（~）在代码库中积累了一层「已证伪、生产默认关闭」的实验机制（代价项/调度开关/编译路径/编排分支），损害可读性与可维护性。按人工指令「彻底清理，四数据集不退化」执行第二轮整体清除（第一轮见历史评审记录「证伪机制实现的整体清除」）。
- **清除范围**：换挡代理代价与 β 调度、候选待融段掩码退火、δ 奇异区护栏、曲率正则、弧长惩罚、退火保持轮数、退火逃逸冻结、幅值组独立 μ 上限、对偶种子 μ 上限、ALTRO 式外层稳定性门控（含 STALLED 熔断）、阶段一逐元素门控 JSON 入口、线搜索 α 下限、前馈步信赖域盒、steer_domain_guard、merit 自适应规则、段间惩罚、margin 延续救援、cusp 预剪枝、保形曲率投影、阶段二 ESDF 独立标定、完整二阶编译开关（含动力学二阶张量）。本文件中凡早期条目称这些机制「保留默认关闭」的表述，均以本条为准（实现已删、仅留记录）。
- **γ_cand 配置漂移事件（最重要的教训）**：`candidate_anneal_gamma` 的设计语义是「等于全局 γ 时机制等价关闭」，但全局 γ 由 0.5 改标为 0.3 时该键未同步——被证伪的机制在后续全部生产基线中**隐形激活且极性反转**（γ_cand>γ 把「深退火候选段」变成「保护候选段」），data3 的 9→5 战绩部分依赖该意外效应。机制真正关闭后 data3 为 9→7/19.544，经人工裁决接受下修并删除机制。固化的三条规则：①「等价关闭」类参数的默认值必须与所跟随的主参数**联动标定**；②任何「默认关闭即零成本」的论断必须以显式对照实验验证（逐位或钉死等价）；③验收基线的每一个配置键都应能回答「这个值是谁、在什么依据下定的」。
- **数值口径注记**：本求解器处于刀刃盆地，`-O3 -march=native` 下热 TU 文本变化可经 FMA 布局扰动放大为 ~1e-16 级求解路径分叉（本次清除中仅 ms_ilqr.cpp 一处触发，经全恢复/钉死等价/三次确定性实验证实非语义变化）。跨源码改动的验收口径因此是「质量指标无退化（legal/段数/门检/输出级别逐项一致）」，逐位一致只在未触碰热 TU 时可达；同一二进制双跑逐位一致（确定性）始终成立。
- **验证**：全量重建无新增警告、936/936 单测全绿、`tool/accept_ilqr.sh` 双跑逐位一致；四数据集 legal 4/4、sum_maneuvers=18（必达项 <19 仍满足）、全部碰撞 0。逐项删除清单与逐批验收记录见历史评审记录；验收总表与 MINCO_THETA_S 对照已重录于 docs/iLQR.md 3.3 节。
- **来源**：2026-08-04 人工指令的 iLQR 代码彻底清理任务（Dev Agent 执行）。

### iLQR 在用机制的消融复验（2026-08-05，第二轮精简）：「已采纳」记录同样有保质期

- **现象**：第一轮清除（2026-08-04）只删了文档已证伪的机制；仍留在生产配置里的机制仅靠「当时采纳」的文档记录背书，而这些记录的前提可能已被后续机制改变。
- **方法**：对 6 个在用机制逐项做关闭消融变体（同一二进制、四数据集全量验收、与基线逐行对照），不轻信文档。
- **裁决与处置**：
  - **参考重锚**（`reanchor_intrusion_threshold`/`ShouldAcceptReanchor`）：关闭后与基线**逐位一致**——ESDF 逐轮量级调度使阶段一侵入恒为零后，重锚的触发条件在体系内不可达（生产日志零触发证据）。**已删除**（配置键/编排分支/判据/测试）。若未来场景绕过 esdf_scale 或侵入重新出现，按 L5/Q3 的历史记录重新评估。
  - **溢出后罚参数回退**（`max_mu_backoffs`/`backoffMu`）：关闭后与基线**逐位一致**——仅在注定失败的短接遍触发，从不影响最终输出；其历史功绩（data6 阶段一首次收敛）已由 RS 短接接管。**已删除**；内层韧性封装保留「溢出→冷重启一次→判死」。
  - **保留项（实测承重）**：阶段二跟踪权重地板 0.015（关闭后 data3 融化失效 9→9）、ESDF 逐轮量级调度 1.5/50（关闭后 data1 +3.9%、data7 +5.9% 且降级）。
  - **保留项（判断）**：阶段二幅值罚逐元素门控、merit-AL 挂钩（消融变化 ≤1%，在刀刃噪声带内；保留以覆盖病态种子场景）。
- **配置精简**：`data/ilqr_config.json` 裁掉全部取值等于结构默认的字段（加载语义「缺席即默认」，零行为变化），91 行→28 行，只承载与默认值不同的标定项。
- **验证**：全量重建无新增警告、933/933 单测全绿、`tool/accept_ilqr.sh` 双跑逐位一致且与 2026-08-04 末态逐位一致。全过程见历史评审记录。
- **教训固化**：④「已采纳」记录同样有保质期——机制采纳时的病灶被后续机制根治后，原机制可能已悄悄变成死重；定期用「关闭消融 + 逐位对照」复验在用机制，比相信文档更可靠。
- **来源**：2026-08-05 人工指令的 iLQR 参数/机制第二轮精简（Dev Agent 执行）。

### Eigen 固定尺寸连乘的求值结合方向即数值契约：物化公共子表达式会致输出漂移

- **现象**：在 `MsIlqrSolver::backwardPass` 中把 `Bᵀ·H·B`、`Kᵀ·Q_uu·K` 等连乘的公共中间量（Bᵀ·H、Kᵀ·Q_uu）显式物化为局部变量以消除重复乘积后，iLQR 四数据集输出出现漂移——长度/级别在 1e-3 相对量级内波动（合法性不变，部分数据集更好、部分更差），不是 ulp 级无痕：AL 罚权重与线搜索对初值的敏感性把舍入差异混沌放大成迭代路径分歧。
- **根因**：Eigen 对固定小尺寸连乘按成本启发式选择求值结合方向（未物化时可能从右往左算），物化后强制左结合；浮点乘法不具结合性，两种顺序的舍入不同。即「看似纯重构的公共子表达式提取」对本求解器是数值变更。
- **当前应对方式**：backwardPass 内不做跨表达式的公共子表达式物化；只做有逐位等价证明的删减（如与零矩阵的乘积整体跳过——已采纳的零缺陷跳过属此类）。后续若重提此类优化，必须按数值变更对待（全量质量门 + 人工裁决），不得当重构合入。
- **来源**：2026-08-05 iLQR 效率优化（历史评审记录）实验证伪项。

### RS 词族是原典 48 词的充分子集：方向约束求解不保证完备

- **现象**：`ComputeShortestReedsShepp` 的 `start_forward` 约束模式对部分构型返回
无解（随机构型实测约 1%），尽管物理上「先前进再绕回」的同向起步路径必然存在。
- **根因**：本仓库只实现五族充分子集（约 36 个候选词），对**无约束最短路径**完备
（随机对拍测试保证），但**对固定首段方向**的约束问题不完备——部分构型全部可行词
的首段方向都与约束相反。
- **当前应对方式**：调用方（DP 短接）把约束模式的无解视为「该节点对不可直连」，
回退沿用原路径；约束模式只要有解，其终点正确性与首段方向一致性由单元测试保证
（`ConstrainedPathReachesGoalForRandomPoses`，有效解逐点对拍终点）。
- **后续解决计划**：若未来需要完备的方向约束求解，需补全原典 48 词族的全部对称
变体（当前约 36 词）。暂无计划。
- **来源**：2026-08-13 DP 短接实验（历史评审记录）。

### 外圆分解的有效口径是「方向性外凸 R−δ」：以最大外凸为优化目标会误入歧途

- **现象**：外圆平衡布局实验（端距=行偏移、最小化最大外凸）把最大外凸从 0.215
压到 0.199，iLQR 端到端却退化——data6 长度 +1.01 m、data7 +0.70 m，总耗时 +9%。
- **根因**：外圆检查对距车身侧面 d 的障碍物的判定是 `ESDF(圆心) ≥ R`，即
`d ≥ R−δ`（δ=圆心到该侧边的距离）——有效保守量是**方向性**外凸，不是最大值。
平衡化把侧向外凸从 0.157 抬到 0.199（+27%），而泊车场景绑定方向是侧向（窄通道/
贴墙），于是更保守、轨迹被推远。初步归因「半径变大更保守」是错的：R 与 δ 同时变，
净效果才是外凸。
- **当前应对方式**：维持现状网格方案。现状「方形格子」启发式（col = ceil(L/(W/row)）
让角点/内部中点/边中点三个临界距离恰好相等，在 2 行等半径网格族内最小化了 R——
即 12 圆成本点的侧向外凸已最优。今后评估任何外圆改动，必须同时报告侧向/端向
外凸与 R，并用 iLQR 端到端四数据集回归裁决，不得只看几何指标。
- **遗留方向**（未实验）：14 圆（7 列）档侧向外凸 0.157→0.119（−24%），以圆数
+17% 换侧向精度；变半径分解需改 API 契约。
- **来源**：2026-08-13 外圆分解实验（历史评审记录）。

### 阶段二跳过判据不能用「阶段一候选的幅值余量」：方向与机制因果相反

- **现象**：为省时设计「阶段一候选 δ 相对违反度 ≤ 阈值才跳过阶段二」，实测
  四数据集全部退化为无条件跳过，且无法保护 data6——判据无区分度。
- **根因**：data6 的阶段二收益（15.74 m）来自融化**关闭**的对照候选，其阶段一
  候选 δ 违反度（0.0066）是四候选中最小的——「违反度小 = 健康 = 可跳」恰好把
  收益最大的候选跳过；而违反度最大的融化候选（0.0150）的阶段二收敛解反而更差
  （23.85 m）。判据方向与机制因果完全相反，阈值（0.6×容差）只能靠四数据集拟合。
- **当前应对方式**：改用「阶段一末轮跟踪权重是否退火到地板」判据
  （`skip_stage_two_when_weight_exhausted`），判据量与阈值都是融化调度里语义
  独立的既有量，不依赖数据拟合；四数据集质量与全跑阶段二逐位一致。
- **来源**：2026-08-14 阶段二准入门控实验（docs/iLQR.md 2.4 节 ⑧）。

### build 根目录残留旧 protobuf 生成文件导致编译命中旧头（已处理）

- **现象**：proto 改用 `google.protobuf.DoubleValue` 后，`cmake --build
  build/Release` 编译报错 `request for member 'value' ... of non-class type
  'double'`——被编译的 `apa_post_process.pb.h` 仍是旧版（`optional double`
  生成的 getter 返回 `double`），尽管 `protobuf_generate` 已在新路径
  `build/Release/proto/apa_post_process.pb.h` 重新生成了含 `DoubleValue` 的新版。
- **根因**：`CMakeLists.txt` 的 `target_include_directories` 中
  `${CMAKE_CURRENT_BINARY_DIR}`（build 根）排在 `${CMAKE_CURRENT_BINARY_DIR}/proto`
  之前，而 build 根目录残留了历史配置输出的旧 `apa_post_process.pb.h/.cc`
  （孤儿文件，不在 ninja 目标内），include 优先命中了旧头。
- **当前应对方式**：删除 build 根目录的旧残留 `apa_post_process.pb.{h,cc}` 后
  重新编译即正常；正式生成文件以 `build/<config>/proto/` 为准。
- **来源**：2026-08-21 proto optional → DoubleValue wrapper 改造。

### iLQR 交付轨迹末点/停驻点 δ 可超幅值校验门（|v| 豁免漏检）

- **现象**：data7 交付轨迹末点（停驻 v=0.0009 m/s）δ=0.49397 rad，超物理
  上限 0.47728 达 +3.50%（等效 κ=tanδ/L ratio 1.0413），超生产校验门等效
  包络（δ 相对容差 2.1% → κ ratio ≈1.0247），但仍以「完全成功」交付。
- **根因**：后处理 δ 幅值门对 |v|<post_v_dwell（0.05 m/s）的状态直接豁免
  （src/core/iLQR/ilqr_post_stage.cpp:659）——设计意图是停驻点转角不参与
  瞬时运动，但交付轨迹仍携带该值：下游直接使用 δ 或由 δ 换算 κ 时会读到
  超机械上限的指令（真实执行器只能饱和）。运动中（|v|≥0.05 m/s）的点四
  数据集均在包络内（最大 +1.79%，data3）。
- **工程后果评估（2026-09-01，人工裁决 + 实测，定性降级）**：末点 δ 超限
  在泊车场景下无实际运动学后果——四数据集 × 开/关虚拟控制共 8 次运行，
  末点位置误差 ≤0.007 m（门 0.05 m）、航向误差 ≤0.17°（门 1.5°），全部
  达标；末点停驻后无后续运动指令，末样本的 δ 不驱动任何位移（实测末段
  爬行点：v=0.015~0.045 m/s 时 δ 尚在限内，超限只出现在 v≈0 的最后
  1~2 个样本）。据此定性由「超生产校验门的合规缺陷」降级为「交付物
  整洁性缺陷」（携带执行器不可达但不会被轨迹跟踪消耗的 δ 值）。关虚拟
  控制后该现象仍在且 data3 末点 δ=-0.50037（+4.84%）更差，证实其与
  虚拟控制无关（终端等式约束只管 (x,y,θ) 不管 δ + 幅值门速度豁免）。
- **当前应对方式**：无（四数据集双口径核验曾用一次性诊断工具完成，
  结论已固化到本条目，工具本身按一次性使用原则已删除；复现路径为
  生产场景链路 + 逐点 tanδ/L 与 Δθ/Δs 双口径统计）。
- **后续解决计划**：低优先级整洁性清理——交付前把停驻点（|v|<
  post_v_dwell）的 δ 钳制到 [-δ_max, δ_max]（同时同步 κ=tanδ/L 字段），
  避免下游无速度门控的消费者读到不可执行值；待裁决是否顺带实施。
- **来源**：2026-09-01 曲率双口径独立核验（历史评审记录）。

### iLQR 交付轨迹在换挡过渡段几何-状态不自洽（单步残差被 3° 运动学门放行）

- **现象**：交付轨迹在 v 过零的 cusp 过渡段，每步实际 Δθ 比 v·tanδ/L·dt
  系统性单边偏大 ~0.004 rad（≈0.25°），20 余步单向累计 ≈5.7°/0.21 m
  （data6 实测），加宽窗（半窗 ≥0.1 m）几何曲率达 0.48 1/m（物理上限
  0.17239 的约 2.8 倍）；远离过渡段的匀速段两种口径吻合（偏差 <3%）。
  单步残差远在运动学门（3°）内，交付门不拦。
- **根因（2026-09-01 代码走查 + 逆向动力学定量验证，已定位）**：
  **ALTRO 虚拟控制稳态残留**。① 内层 MS-iLQR 默认开启虚拟控制增广，
  rollout/名义建立交付的是增广动力学 x⁺=f(x,u)+w（ms_ilqr.cpp
  `nonlinearRollout`/`setNominalTrajectory`），w 为逐状态步的 7 维附加
  增量，软代价 ½·R_inf‖w‖²·dt（R_inf=1e4 固定、无递增调度）；② 编排层
  明确不要求 w 趋零（apa_ilqr_solver.cpp `virtual_ok` 硬编码 true，
  注释「w 稳态随对偶残差缩放」），外层可行性只看打靶缺陷（≤1e-3、
  仅存在于打靶节点）与幅值/终点，w 不在任何收敛/交付判据内；③ 初值在
  cusp 处动力学不可行（v_init 恒 ±v_nominal=0.5 m/s 符号跳变、无减速
  过渡，ilqr_reference_builder.cpp 初值提取），首轮 w 反解初始化即把
  全部违反吸入，cusp 过渡段的跟踪/门控代价使 w_θ 以稳态残留留存
  （每步买 0.1°~0.3° 朝向转动的成本仅 ~1e-2，远低于不跟踪的罚）。
  定量对拍：由交付轨迹经逆向动力学重建等效 w（a/ω 差分反解控制量后
  逐级预测 v/δ/θ/x/y），cusp 过渡段 |w_θ| 持续单边 0.002~0.005 rad/步
  （干净段背景 0.0005~0.0009），与观测 Δθ 超额逐项吻合；打靶缺陷
  （≤1e-3、仅打靶节点、25 步一遇）在量级与形态上都无法解释该持续偏置。
  附带观察：cusp 窗内另有 |w_v|~0.016、|w_δ|~0.005 尖峰（驻留窗重定时
  叠加）。此前「后处理接缝窗改写未重积分」的假设被该证据取代。
- **决定性对照（2026-09-01，`use_virtual_control=false` 四数据集重测）**：
  关 w 后逐对航向残差 max 降至 0.0006 rad（打靶缺陷量级），口径一/口径二
  统计逐项重合，加宽窗几何 κ 最大比值全部回落到 ≤1.01（data6 0.99）——
  cusp 区几何超限归零，坐实 w 残留是唯一来源。注意修正一个易错表述：
  原始逐对差商的爆炸并非「密集采样固有波动」，而是 w_θ 残余被 ds→0
  放大；w≈0 时 Δθ 与 Δs 同步趋零，差商有界。但关 w 的代价是四数据集
  全部退化为降级输出（阶段二不可用）、长度全面变长（最大 +39%，
  data6 12.71→17.65 m）、data7 段数 2→4——虚拟控制承担着「从不可行
  初值起步、升阶段二收敛」的结构职能，正确方向是管住残留而非关闭。
- **当前应对方式（2026-09-02 人工裁决，已生效）**：**默认关闭虚拟控制**
  （`iLQRConfig::inner_use_virtual_control` 与 `data/ilqr_config.json` 同步
  置 false）——人工权衡后接受关 w 的代价（四数据集全部降为阶段一降级
  输出、长度变长、data7 段数 2→4）换取交付轨迹的纯动力学一致性（关 w
  后逐对航向残差 ≤0.0006 rad、加宽窗几何 κ 全部 ≤1.01× 上限）。开启仅
  作实验对照。几何口径判读须知：开 w 时原始逐对差商在 cusp 邻域被
  ds→0 放大到 1.9~10.1 1/m（放大的是 w 残余而非采样噪声），该口径
  原始形态无判决价值，必须用加宽窗形态判读。
- **后续解决计划**（仅当未来重新启用虚拟控制时适用，互斥/可组合）：① 把 ‖w‖∞（或按分量
  w_θ/w_pos）纳入外层可行性判据与 post-stage 校验门，使 w 残留过大的
  解不可交付；② R_inf 随 AL 外层轮次递增，压低 w 稳态量级；③ 参考构建
  侧消化：cusp 邻域朝向剖面按 v 剖面重定时，让参考本身动力学可行，
  不逼求解器用 w；④ 运动学门对低速段收紧（3°/对在 |v|→0 时等效 κ
  无界）。注意勿与已证伪的「δ 投影+级联重积分热启动」变体混淆（那条
  红线针对打靶缺陷修复，不适用于 w 的处理）。
- **来源**：2026-09-01 曲率双口径独立核验与根因走查（历史评审记录）。

### 曲率有两套口径：`PathPoint::kappa`（逐点窄窗）与绘图/统计口径（加宽窗）

- **背景**：仓库里长期并存两种"曲率"，此前由不同消费者各取所需，结果是同一张对比图上
  三条曲线的口径互不相同——iLQR/NMPC 画的是求解器状态 $\tan\delta/L$、MINCO_THETA_S 画的是逐点
  差商 Δθ/Δs、原始路径画的是 σ·Δθ/Δs；换挡点邻域的差商尖峰被当成"超限"，而真正的
  几何-运动学不自洽（如虚拟控制残余）在状态量曲线上反而完全隐身。
- **两套口径与分工（2026-09-21 起）**：
  1. `PathPoint::kappa`：`Path::finalize()` 的角度差分，**逐点窄窗**（内部点中心差分、
     段端点单侧差分，窗口即相邻采样点间距）。它是算法内部消费（`PathToOcpConverter` 的
     δ 初值、`ComputeTimeProfile` 的侧向加速度限速等）与数据契约的一部分，保持原样；
  2. 绘图/统计口径：`src/util/trajectory.h` 的 `Trajectory::ComputeWindowKappa`（2026-09-21 初版位于
     `src/util/kappa_metrics.h`，同日并入 `trajectory.h`）——沿弧长以
     **0.1m 半窗**计算（双侧中心差分，段端单侧差分），只依赖交付几何量 (x, y, θ)，
     **不依赖求解器状态量 δ**，因此三种算法与原始路径天然可比；方向段按 v 符号游程切分、
     换挡点不跨越；`Visualizer` 的轨迹对比画布与 `main.cpp` 的 `LogKappaStats` 共用该实现，
     图上另叠加 ±κ_max 参考线（参考线纳入 band 量程）供直接判读超限。
- **半窗取 0.1m 的依据**：iLQR 虚拟控制残余诊断中，"加宽窗（半窗 ≥0.1m）"已被验证能把
  ds→0 的放大效应压掉并保住判决力（原始逐对差商 1.9~10.1 /m 无判读价值，加宽窗 0.48
  = 2.8× 上限可判读）；它同时天然抑制换挡折返处的差商尖峰——统一口径后 MINCO_THETA_S 四数据集
  几何 κ 收敛到 1.00~1.04 倍上限（此前 data1 逐点差商达 0.25、data6 曾达 0.96）。
- **判读须知**：几何 κ 取**几何符号**（倒车段与 tanδ/L 相反），判超限只看幅值；加宽窗会
  把单点窄窗尖峰按窗宽摊薄，故它回答的是"这段路面对转向的要求"而非"某一点的瞬时需求"；
  需要逐点形态时应直接看 `PathPoint::kappa`。
- **新暴露的现象（待定位）**：NMPC `data1` 的几何 κ 最大值 0.4545（2.64× 上限，7/184 点
  超限），而同一条轨迹的 tanδ/L 仅 1.00×。两者分叉说明该处交付几何与运动学状态不一致
  （候选原因：分段边界处的状态跳变，或低速段 θ 变化与 v·tanδ/L 不同步），此前用状态量
  口径完全看不到。建议后续用"独立积分器重放 + 段边界 θ 连续性核对"定位，勿直接归因于
  某一个算法。
- **来源**：2026-09-21 曲率口径统一（绘图与统计改用加宽窗几何曲率，新增
  `Trajectory::ComputeWindowKappa`（初版在 `src/util/kappa_metrics.h/.cpp`，同日并入
  `src/util/trajectory.h/.cpp`）与 10 个单元测试）。

### MINCO_THETA_S 主求解逐目标求值的热点构成（2026-09-21 perf 火焰图定量，更新若干"暂不处理"条目的前提）

- **测量口径**：`tool/profile.py minco_theta_s --repeats 5`（RelWithDebInfo `-O3 -g -fno-omit-frame-pointer -march=native`，perf cpu-clock @999Hz，`--call-graph fp`，OMP_NUM_THREADS=4），四数据集各 5 次共 6048 个样本；火焰图 `fig/minco_theta_s_flame.svg`，原始数据 `build/Profile/perf_minco_theta_s.data`。端到端均值：data1 108 ms / data3 495 ms / data6 228 ms / data7 302 ms（生产口径 `outer_row_num=2`，12 外圆；注意与验收测试的 233/2/4 口径不一致，见既有条目）。
- **总量分布**：`MincoThetaSSolver::solve` 占 84.1%（其中 L-BFGS 目标函数求值 ≈81%，求解器簿记仅 ~2.7%——**耗时几乎全部由"求值次数 × 单次求值成本"决定**）；`MincoThetaSPreprocessor::preprocess` 8.6%；场景初始化（含 ESDF 建图）仅 1.1%，**不是瓶颈**。
- **单次求值内部的热点**（占总运行时比例）：`setTrajectory`（K(T) 装配+分解+两次前向解）≈24.3%，其中 `BlockTridiagonalSolver::factorize` ≈14.6%——**每个 6×6 对角块每次求值做 2 次 `Eigen::FullPivLU`**（正向+转置各一份，`computeInPlace` 自身即占 8.4%），叠加块三角求解 `triangular_solve_*` ≈12%；`ESDFMap::interpolateDistAndGrad` ≈16.6%（每辛普森节点 × 12 外圆 × 3 场（dist/grad_x/grad_y）全量双精度插值，无惰性短路）；`MincoThetaSTrajectory::evaluateSegment` ≈16.4%（逐阶逐点调用，见上方既有条目——**其"若未来 profiling 显示该路径变热再评估批量接口"的前提现已成立**）；`computeSimpsonNodeData` ≈12%（每节点 2 次 `evaluateSegment`，且节点基行在 ESDF 反传循环中被 `DerivativeBasisRow` 重算第二遍）；`solveAdjoint`×2 ≈8.6%；堆分配（malloc/free）≈2.9%（每次求值重建 K 块 vector、SimpsonNodeData 的 3M 个 vector、梯度矩阵等）；`std::pow(duration, 5)` 与 `DerivativeBasisRow` 内的 `pow` ≈1.3%。
- **与参考实现（`reference/Universal_Trajectory_Optimization_Framework_for_Differential_Drive_Robot_Class/code/back_end`，论文报告单次优化 11~68 ms）的结构性差距**：① 参考实现的物理约束采样点与辛普森积分节点复用（约束仅在偶数节点评估，β 基/σ 各阶导数每节点只算一次），本地为 5 点梯形物理采样 + 9 节点辛普森**两套独立求值**且基行重复构造；② 参考 footprint 只查车心 1 点、距离安全时免梯度，本地 12 外圆每点全量 dist+grad（`ESDFMap` 已有的 `getDistAndGradIfCloser` 惰性梯度与 `getDistAndGradBatch` 批量接口均未被 `MincoThetaSEsdfPenalty` 使用）；③ 参考用无主元带状 LU、θ/s 双右端项一次分解、伴随复用同一分解，本地块 Thomas + 每块 2 次 FullPivLU（选 FullPivLU 是为病态 K(T) 的稳健性，见"K(T) 条件数恶化"条目——降为 PartialPivLU/无主元需先验证 `ExtremeDurationsStayFinite` 不退化）；④ 参考内层 L-BFGS 用 past-delta 宽松收敛 + Lewis-Overton 线搜索早退、ALM 通常 2~4 轮，本地 epsilon=1e-5 严格梯度判据 + Armijo 回溯、最多 500 迭代 × 20 轮。
- **当前应对方式**：仅登记与建议，代码未改动（用户明确指示先分析后动手）。候选优化按预估收益排序：ESDF 惰性/批量查询与圆数治理 → `evaluateSegment` 批量导数接口（冻结接口变更，需登记 docs/interfaces.md）→ 块分解瘦身（单分解+转置求解复用）→ 热循环预分配消除堆分配 → 迭代调度（内层收敛判据/线搜索/ρ 增长）。任何一项落地后须四数据集全门复测（碰撞/终点/κ/δ̇ 口径见既有验收条目）。
- **来源**：2026-09-21 用户发起的 MINCO_THETA_S 性能 profiling 专项（对比论文参考实现定位慢的原因）。
- **⚠️ 后续实测更新（2026-09-22，ESDF 惰性化+批量查询已实施并回退）**：按上述排序第一候选项做了完整落地实验，结论为**证伪回退**，源代码与 HEAD 逐位一致（仅保留新增的 `MincoThetaSEsdfPenaltyTest.EvaluateMatchesPerCircleFullEvaluationBitExact` 特征化测试作为后续改造的回归基线）：
  1. **逐点惰性化（`getDistAndGradIfCloser`，与 2026-08-05 iLQR 侧同构、同阈值语义）**：四数据集输出与基线**逐位一致**（Release：data1 10.967m/4 段、data3 22.114m/7 段、data6 32.475m/4 段、data7 16.580m/4 段），但交错 A/B 计时（各 6 轮中位数）全面变慢：data1 +4% / data3 +14% / data6 +13% / data7 +10%；火焰图显示 ESDF 查询占比不降反升（16.6% → `getDistAndGradIfCloser` 21.9% + `calBilinearParams` 独立成帧 6.8%——条件查询函数体变大后未被内联，分支与结构体返回开销超过省下的梯度插值）。**机理**：泊车窄场景下 12 外圆的舒适阈值（r+margin_comf≈0.83 m）在轨迹大部分位姿上恒有圆活跃，惰性跳过几乎不触发——与 iLQR 侧同构改动 −19% 的收益场景不同（该收益在其自身求解结构与数据分布上成立，不可直接移植）。
  2. **批量查询（`ESDFMap::getDistAndGradBatchIfCloser` 新增 + `MincoThetaSEsdfPenalty` 改为圆心批量变换 + 分批提交）**：单元级与逐点全量查询逐位一致（Debug/Release 双口径 DOUBLE_EQ），但**把逐圆查询从 `accumulateCircle` 内提升到批量循环这一纯结构重组改变了 FP 求值上下文（FMA 收缩等），四数据集输出偏离基线**（10.909/22.094/31.943/16.600 m）且 data6 收敛路径变慢约 2×——与既有"刀刃盆地"条目同族（构建级扰动翻转收敛路径）。批量 API 已随回退删除。
  3. **附带结论**：「仅新增未调用的 `ESDFMap` 成员函数」的惰性扰动对照实验结果与基线逐位一致——纯代码增量不翻转结果，翻转来自热路径函数体的重组；后续对 `MincoThetaSEsdfPenalty::evaluate`/`accumulateCircle` 的任何改造都应预期端到端结果可能翻转，验收口径须以"质量门 + 逐位等价测试"双轨判读。
  基线留档 `build/log/minco_theta_s_esdf_lazy_baseline.log`；基线火焰图 `fig/minco_theta_s_flame_base.svg`（`fig/minco_theta_s_flame.svg` 已于 2026-09-22 随批量化落地重刷为当前实现口径）。
- **✅ 候选第二项已落地（2026-09-22，多项式批量求值 + 物理采样并入辛普森偶数节点）**：`MincoThetaSTrajectory` 新增 `evaluateSegmentOrders02`/`DerivativeBasisRows012`（冻结接口变更已登记 docs/interfaces.md）；solver/preprocessor 物理约束采样并入辛普森偶数节点、换挡点与反传复用前向采样、sampler 切批量调用。四数据集输出与基线**逐位一致**，交错 A/B（各 6 轮中位数）耗时 data1 −10.8% / data3 −10.4% / data6 −12.9% / data7 −8.9%。**冷路径 pow 保留**：jerk 项 `pow(T,5)` 与 K(T) 装配的 3/4 阶行曾尝试乘法化，实测 1 ulp 级差异即翻转收敛路径（data1/3/7 或 data6/7 分别在不同变体下偏离基线 1~8cm），收益不足 1% 不值得扰动——热路径 pow 已由 Rows012 消除，冷路径保留。
- **✅ 候选第三项已落地（2026-09-22，K(T) 块分解瘦身）**：`BlockTridiagonalSolver` 每块 2×`FullPivLU`（正向+转置）降为 1×`PartialPivLU` + `transpose().solve()` 转置复用（奇异守卫由 `isInvertible()` 改为 LU 对角线零元/非有限值显式检查）；`solve`/`solveTranspose` 支持多组右端项（θ/s 拼接 6×2M 一次前解/一次伴随，`MultiRhsGroupSolveMatchesSeparateSolves` DOUBLE_EQ 钉住）。**数值路径预期内变更**（换主元策略 ⟹ 输出不逐位一致）：四数据集全部 "MINCO_THETA_S converged"、段数不变、长度偏差 ±1% 内（10.860/22.119/32.354/16.653 m）；交错 A/B 对优化前基线加速 data1 1.15×/data3 1.52×/data6 1.23×/data7 1.16×（data3 含翻转后迭代数减少的运气成分）；`FullPivLU` 火焰图自占 8.4% → `PartialPivLU` 4.0%。Eigen 陷阱：`transpose().solve()` 的 Assignment 特化只覆盖 `dst = dec.transpose().solve(rhs)` 直接赋值形态，嵌套在二元表达式中会落到无 `_solve_impl` 的泛型求值路径（编译期报错而非运行期，见 block_tridiagonal_solver.cpp 回代段注释）。病态 K(T) 的 `ExtremeDurationsStayFinite` 与 `ThrowsOnUnfactoredOrSingular`（零块抛 runtime_error）语义不变。Debug 下两个既有压线失败用例（`ObstacleSceneRespectsSafeMargin`/`ConflictingLimitsReturnFailure`）随数值路径变更转为通过（刀锋翻转的另一侧，`ApaILQRSolverTest.InfeasibleTerminalHeadingFailsWithDiagnostics` 仍失败——Debug/Release 敏感性既有问题，与本改动无关）。
- **⚠️ 候选第四项以缩减形态落地（2026-09-22，热循环预分配；完整工作区方案翻车回退）**：最终保留两项——辛普森节点缓存扁平化（`vector<vector<>>` → 扁平单块 + `node_stride`，每求值 ~120 次小分配 → 3 次，malloc 系火焰图 2.9% → 1.4%）与 `MincoThetaSTrajectory` 的 K 装配 vector/合并右端项成员化。**翻车记录（重要）**：按完整方案给求解器加 `trajectory_ws_`/`simpson_ws_`/`dJ_dc_*_ws_`/`adjoint_ws_`/`end_positions_ws_` 等 mutable 工作区成员后，data6 输出从 32.354 m 翻转到 31.595 m 且收敛路径变慢。逐层 diff（临时插桩 + 全量 %a dump，干净双二进制）显示：轨迹系数/辛普森数据/端点位置全部逐位一致，分歧起于 dJ_dc 累加的 1~2 ulp 级差异——**成员存储重构改变了编译器对同一表达式的 FMA 代码生成**（不是逻辑 bug），被 data6 的刀刃路径放大为不同局部最优；回退全部工作区成员、仅留扁平辛普森缓存（局部对象）+ 轨迹装配成员后，四数据集与 LU 版**逐位一致**。教训：① 对 MINCO_THETA_S 求解器，「纯内存层面的改动」只要落在热路径求值链上就必须按"可能翻转收敛路径"预案验收；② 定位这类问题的有效流程是"二分实现形态 + 首个调用点的全量十六进制 dump"（先证输入逐位一致，再证输出差异即代码生成差异）；③ 分配削减的端到端收益在该场景小于计时噪声（A/B 中位数 data1 −0.6% / data3 +2.9% / data6 −3.5% / data7 −5.6%），价值在内存压力而非墙钟——**工作区成员方案不得再以同形态重试**（若未来要做求值级预分配，只能走"局部对象 + 形状守卫 resize"路线并重新验证四数据集）。Release 全量 778/778。

- **⚠️ 二轮实测更新（2026-09-22 专项复测，四个方向的实测裁决：仅 cos/sin 复用落地）**：本轮以「受控交替 A/B + 逐位等价输出」为口径复核四个方向，结论如下：
  1. **门控 ESDF 查询（候选 1 同形态）再次证伪并回退**：受控交替（4 轮，user CPU 中位数）显示单独引入即变慢约 8~9%（1.22 s → 1.33 s），与上轮结论一致（泊车窄场景下 12 外圆的舒适阈值常活跃，门控跳过几乎不触发，只额外付出分支与去内联的 `calBilinearParams` 调用）。**该方向勿再以同形态重试**。
  2. **手写固定尺寸转置块解（`solveTranspose`：U^T 前代 + L^T 回代 + P^T 置换）收益真实但不可用**：离线微基准 1.38~1.75×（49 块 × 98 右端项），落地后四数据集输出翻转、**data1 直接失去收敛**（终点误差 0.062 m > 0.05 m，5/5 拒绝；`INNER_LBFGS_FAILED`，内层打满 500 次上限），data6 clearance 0.165→0.153 m。属既有"刀刃盆地"家族：伴随解（梯度链）的算术顺序扰动等价于 1 ulp 级扰动，足以翻转收敛路径；需先解决收敛鲁棒性才可再谈。
  3. **收敛判据/迭代预算配置扫描"无可复现收益"的结论不成立（2026-09-23 复核修正）**：该扫描报告称内层 `epsilon` 1e-5→1e-3、`rho_increase_factor` 1→3/9、`max_outer_iterations` 20→10 全部输出逐位一致。复核裁决实验：将 `rho_increase_factor` 默认值直接改为 9.0 重跑生产链路，**data1 直接求解失败、data3 输出 22.887→23.840 m、data7 16.830→16.744 m**——与"逐位一致"不可能相容，说明当时扫描所用的 JSON `solver` 节映射未真正生效（该映射已随条目删除，无残留风险）。**正确结论**（以同日 A/B/C 系统扫描为准，工具已随结论归档）：内层 epsilon 放宽确实无影响（梯度判据从不触发、内层恒打满上限——此半句成立）；但 ρ 增长因子是强旋钮（γ≥4 时 data1 高 ρ 刚性 landscape 第 2 轮线搜索失败），四数据集不存在统一更优的全局配置，当前默认（梯度判据 + Armijo + ρ×2 + 20 轮）已是全局约束下的局部最优。专用配置入口（`LoadMincoThetaSConfigOverrides` 的 `solver` 节映射）连同对应测试与临时分析工具已删除：`data/` 下无任何配置使用该节（`data/ilqr_config.json` 的 `solver` 节属 iLQR 解析器，与本函数无关），删除后生产行为不变。
  4. **✅ 落地项「同一节点 cos/sin 复用」**：`MincoThetaSEsdfPenalty` 新增 4 参重载（三参版本委托，逐位等价），`MincoThetaSSolver::computeSimpsonNodeData` 缓存每节点 cos/sin 供位移积分、外圆旋转与梯度反传共用。受控交替测量稳定更快 **5~8%**；Release 781/781 全绿；四数据集输出与基线**逐位一致**（10.759/22.887/32.298/16.830 m、4/7/4/4 段、clearance 0.065/0.118/0.165/0.134 m、κ 不变）。
  5. **⚠️ 测量方法论教训**：本机负载波动足以让同一二进制读数漂移 ±20%，且"先跑后打标签"的 shell 循环曾使 base/opt 读数**错配**（由此产生的"门控 −16% 收益"后被自证伪）。凡 ±10% 量级的性能结论，必须用「同一时段多轮交替 + 取中位数/min」的口径，禁用单次顺序测量定论；对等价的实现变体，可用 perf `cpu-clock` 样本数（∝ 进程 CPU 时间）作旁证，但硬件指令/周期计数器在本机不可用。

- **⚠️ 三轮实测更新（2026-09-23 粗筛/锚圆复用专项：全部证伪并整体回退）**：目标
是让 ESDF 侧"命中时一次查询顶 12 次"，两个形态都做了完整落地与隔离实验，结论是
**在保持逐位等价的前提下，这个收益拿不到**：
  1. **前缀式粗筛（额外一次锚点查询 + 循环体完全不动）逐位安全，但收益 ≈0**：构造
  期按圆心集 mid-range 取锚点、阈值取"偏移上界 + r_outer + margin_comf + 2 格"，
  命中即返回零结果。784/784 全绿、四数据集输出与基线**逐位一致**，但归一化 CPU 仅
  −1.4%（每节点 ESDF 查询数 2.961→2.522，触发率约 15%）——触发一次只省 11 次查询、
  未触发时反而多付 1 次，且查询本身不是求值主项（见 2026-09-21 定量条目）。收益
  低于测量分辨率，不采纳。
  2. **锚圆复用（选"到其余外圆最大距离最小"的那个圆当锚，命中时仅 1 次查询、未命中
  时复用它的查询结果）判定可靠、数值不可采纳**：最小最大选锚 + 阈值 = √2·最大跨度
  + r_outer + margin_comf + 2 格（本车型 4.81 m）本身是可靠的（独立扫描 608 次触发、
  **0 次**"触发但逐圆全量评估非零"）；但"复用一个圆的查询结果"要求**前置世界坐标与
  循环内世界坐标逐位相同**，实测**不同**（例：y = 4.8143364420180337 vs …328，
  1 ulp，FMA 收缩上下文差异）⇒ 缓存探针取自 1 ulp 偏移的点 ⇒ 被内层 L-BFGS 刀刃
  放大：`MincoThetaSSolverTest.ObstacleSceneRespectsSafeMargin` 在第二轮外层迭代线搜索
  打满（`INNER_LBFGS_FAILED`），生产输出 data1 10.759→10.819 m、data7 16.830→
  16.796 m、clearance 0.134→0.123 m。
  3. **隔离流程（可复用）**：① 短路条件置 false / 阈值置 ∞ ⇒ 仍失败（排除"跳过"
  本身）；② 关闭复用、循环内全部重查 ⇒ **与基线逐位一致且用例通过**（锁定"复用"
  为唯一变量）；③ 在 `k == anchor_index` 处逐位比较前置与循环内锚圆世界坐标 ⇒ 直接
  抓到 1 ulp 分歧。**结论：`MincoThetaSEsdfPenalty::evaluate`/`accumulateCircle` 的算术
  路径是位冻结契约——凡改变查询与累加的耦合方式（含"省一次查询"这类纯去重），端到
  端结果就可能翻转。**
  4. **ESDF 查询侧的方向至此全部关闭**：惰性梯度（2026-09-22 条目 1）、批量查询
  （条目 2 的结构性重组）、前缀粗筛、锚圆复用四种形态均已实测证伪或不可采纳，
  **勿再以同族形态重试**；要动 ESDF 侧只能先解决"收敛鲁棒性"（刀刃盆地）这一前置
  问题。粗筛代码（API + 3 个用例）已整体回退，工作区回到"仅 D1 落地"状态；Release
  781/781。
  5. **测量噪声底（本轮新增口径）**：同源两二进制交替 5 轮，单次读数 841.9~1061.1
  ms（±12%），而两中位数之差仅 0.4% ⇒ 「多轮交替取中位数」可分辨 ~1% 级差异，
  单次读数无判读价值。锚圆复用版的墙钟因轨迹本身已不同（长度/段数/clearance 变化）
  **不构成同源对比**，不得据此下性能结论。

- **✅ 段端点高阶段数批量化落地（2026-09-23，评估侧批量化专项，逐位等价）**：perf 归因（`fig/minco_theta_s_flame.svg`）显示残余最大可动簇是**逐阶 `evaluateSegment` 自占 2.91% + `__ieee754_pow_fma` 1.69%**（节点采样的 `evaluateSegmentOrders02` 5.45% 另计），且集中在两处 ∂J/∂T 装配（`MincoThetaSSolver` 与 `MincoThetaSPreprocessor` 各一处、结构完全同构）：每段逐阶求值 8 次（段首/段末 × 1~4 阶）。本轮先做**离线先导微基准**（`bench_minco_theta_s_trajectory.cpp`，临时原型已删）再决定是否动生产代码：
  1. **段内节点采样"按段批处理 + 段内量提升"：实测 0.87~1.15×，无可测收益 ⇒ 放弃**。原因：单节点成本由 `DerivativeBasisRows012` 内约 9 次除法（分母分别为 T、T²，IEEE 除法无法用倒数乘法替代而不改舍入）主导，公开接口调用/入参校验的开销占比很小；该结论同时解释了为什么"批量接口"在这条路径上不成立。
  2. **段端点 1~4 阶"一次算全"原型：1.6~1.9×**（自检 `memcmp` 证明与逐阶调用逐位一致）⇒ 只落地这一半。
  - **落地形态**：① `MincoThetaSTrajectory` 新增 `MincoThetaSSegmentEndOrders34` + `evaluateSegmentEndOrders34(i)`（两端 3/4 阶，两端共享 T³/T⁴，**T^order 保留 `std::pow`**——乘法化 1 ulp 漂移的历史教训，见上方候选第二项条目；tau 幂次链照搬逐阶实现以保证位模式相同）；② 端点 **1/2 阶不再求值**，直接复用辛普森首末节点样本——该复用成立的前提（两条求值路径在 τ=0/τ=1 处逐位一致）由 `EndpointNodeSamplesMatchPerOrderCalls` 单独钉住；③ 两个 ∂J/∂T 装配的累加顺序、调用序列与 `dT` 累加表达式一字未改。
  - **收益（受控口径）**：微基准每段 191 ns → 51 ns（**3.3~3.8×**）；成对 user CPU（6 对，`/usr/bin/time -f "%U"`）中位数 **−5.9%**（6 对中 5 对同向；单次读数 ±10% 噪声，故只看成对与中位数）；perf 叶子：目标簇 **4.60% → 2.25%**（逐阶 `evaluateSegment` 归零、新接口 0.82%、`pow` 1.69% → 1.21%）。
  - **等价性**：Release 782/782；四数据集输出与基线**逐位一致**（10.759 / 22.887 / 32.298 / 16.830 m、4/7/4/4 段、clearance 0.065 / 0.118 / 0.165 / 0.134 m、κ 不变）。
  - **同族但未动**：`AssembleK` 每段仍有约 10 次 `DerivativeBasisRow`（K 行构造），其 T³/T⁴ 同样受 pow 敏感性约束；共享 pow 的收益上限 ~0.5%，而该处是历史翻车点（"K(T) 装配的 3/4 阶导数行对 1 ulp 级差异敏感"），本轮不触碰。

### 标称段长 d_seg 调参记录（2026-09-22：0.6 m → 0.75 m，扫描驱动）

- **扫描方法与结论**：`tool/sweep_segment_length.cpp` 对四数据集 × 7 档段时长（0.4/0.6/0.8/1.0/1.2/1.5/2.0 s，对应标称段长 0.2~1.0 m）× 3 次取中位数完整跑通生产链路。关键规律：① 耗时随段数 M 近似线性；② 过细分段因预处理终点误差累计发散而失败（data1 <0.8 s、data3 <0.6 s、data6 <1.0 s 全部倒在预处理 0.1 m 收敛门上，data6 0.4 s 档误差 0.76 m）——**段时长下限受预处理收敛性约束，并非越细越好**；③ κ_max 与段时长非单调（data1/data3 在 1.0 s 档分别冲 1.298/1.229，0.75 m 档四数据集全部 ≤ 旧默认水平），段时长-κ 关系存在局部甜点；④ 0.75 m（标称 1.5 s）为四数据集均衡点：全部收敛、κ 不劣于旧默认、耗时 −2%~−25%、长度互有胜负（data1 10.759 m 更短 / data3 22.887 m、data7 16.830 m 略长 / data6 32.298 m 持平）。
- **验收**：Release 全量 778/778（`StraightSingleManeuverConverges` 段数断言随默认结构 4→3 更新；`RunPreprocessor` 压线场景分段器显式固定 0.6 m 与默认解耦——Debug 下该场景曾随默认变化翻转，钉住后 Debug 仅剩 iLQR 既有失败一个）；四数据集 10 次中位数耗时 data1 134 / data3 413 / data6 255 / data7 308 ms；κ_max 比值 ≤1.04。
- **注意**：调参结论建立在「PHR-ALM/预处理/融合阈值等其余配置不变」前提下；若未来改动力学约束权重或融合阈值，0.75 m 的均衡性需重新扫描确认。

### MINCO_THETA_S 主求解采样密度扫描（2026-09-23：评估后**不落地**，方向关闭）

- **扫描设计**：对四数据集 × 8 组合法组合（`solver_simpson_subintervals` × `solver_physics_samples_per_segment`，满足辛普森偶数且被 physics−1 整除：s8p5 基线、s8p3、s6p4、s6p3、s4p5、s4p3、s4p2、s2p2）× 3/5 次交错中位数完整跑通生产链路（临时工具已随结论删除）。验收口径为质量门（碰撞 clearance、κ ≤1.03~1.04×、δ̇ 不劣于基线），离散化变更不追求逐位一致。
- **结论**：**唯一接近全活的降档是 s6p4**（辛普森 8→6、物理 5→4），其余全部出局——s4p5 提速最大（−17~−23%）但 data1 κ_max 1.047 超 ≤1.04 先例；s8p3/s6p3 使 data1 终点误差 0.086~0.125 m 被拒；s4p3/s4p2/s2p2 κ 失控（1.6~11.9×）。s6p4 中位提速 −4~−11%（data3 两次复测 −3%/+23% 不稳定），代价是 data1 质量余量收窄：κ 1.017→1.038、δ̇ 0.74→顶到 1.00 上限（clearance 不变）。
- **裁决**：收益不足以抵消 data1 质量余量损失，**人工裁决不落地**，维持 s8p5 默认。
- **机理（与判据/ρ 两轮同族，第三个"data1 独卡"的方向）**：降采样密度削弱约束压实强度（辛普森节点同时是 ESDF/物理惩罚与反传节点），而 data1 的刀刃几何需要满密度细磨；四数据集不存在统一更优的采样密度。
- **复扫提示**：若未来外圆数量、段长或权重变化，本结论前提改变，需重新扫描；合法组合受"辛普森偶数且被 physics−1 整除"约束。


### MINCO_XY 蠕行换挡框架下，冗余 maneuver 的"融化"停在有限平衡态而非归零（2026-09-23 立项前设计评审登记；同日数值修正）

- **现象（理论预判，实现前登记）**：MINCO_XY（Dftpav 体系）换挡点速度被钉死在 $\lVert v^g\rVert=\bar v>0$（蠕行法），净位移 $\approx0$ 的冗余 maneuver 物理上是"折返弹跳"，其 jerk 代价随 $T\to0$ **发散**——不会像 MINCO_THETA_S 那样代价随 $\Delta s^2/T^5\to0$ 一路融到 $T_{min}$。
- **量级估计（基准假设：单片五次、两端位置相同、两端速度同向大小 $\bar v$、两端加速度为零、$W=I$）**：唯一最小 jerk 解的代价 $J=720\,\bar v^2/T^3$；与 $w_T T$ 平衡得 $T^*=(2160\,\bar v^2/w_T)^{1/4}$。代入 $\bar v=0.05$、$w_T=50$：$T^*\approx0.57\ \mathrm s$、名义空间尺度 $\bar v T^*\approx2.9\ \mathrm{cm}$（本条目初版误记为 0.1 s / 5 mm，2026-09-23 复核修正）。多片、ESDF 罚、可行性罚都会移动平衡点——解析估计只是基准，**修剪距离阈值必须由历史开发轮次的可复现合成实验按实测分布标定**。
- **"段内速度过零"的适用边界**：只在上述共线极限的一维最小 jerk 解中必然发生（$\tau\approx0.24/0.76$ 两次过零）；二维下速度方向可以旋转绕过零点（小环），ESDF/几何约束也会扰动共线假设——"段内出现近零速区"是预期行为而非保证。近零速区不受蠕行保护，$\kappa$ 罚在该区域顶住进一步压缩，冗余段收敛比 MINCO_THETA_S 更噪声化——调参阶段须有预期，不要把该噪声误判为实现错误。
- **当前应对方式（设计契约，见 [docs/MINCO_XY.md](MINCO_XY.md) 第 3 节）**：① 段数削减的唯一出口是**硬修剪**（复用 `util::topology_cleaner` 第二遍）；② 合并判据必须写成"通过方向"形式（$\mathrm{angle}(v_{i-1}^g,-v_i^g)\approx0$，含 $\pi$ 偏移），不得照搬 MINCO_THETA_S 的 $\lvert\Delta\theta\rvert$ 阈值；③ 虚拟时间双射不是时长下限保护（无有限地板），时长健康由条件数/病态诊断与极短段验收承担（历史开发记录）。
- **来源**：2026-09-23 MINCO_XY 立项前设计评审（人工与 Agent 讨论）及同日数值复核，完整论证见 [docs/MINCO_XY.md](MINCO_XY.md) 3.2 节。

### MINCO_XY 蠕行速度 $\bar v$ 是"近似停车 vs 条件数"的折中，取值须经敏感性验证（2026-09-23 立项前设计评审登记；同日参数谱系修正）

- **现象（理论预判，实现前登记）**：MINCO_XY 的可行性约束（$\mathcal{G}_{a_t}/\mathcal{G}_{a_n}/\mathcal{G}_\kappa$）及其梯度含 $\lVert\dot\sigma\rVert^{-2}\sim\lVert\dot\sigma\rVert^{-6}$ 项；蠕行法把换挡点与首末点钉在 $\lVert\dot\sigma\rVert=\bar v$ 使这些项有界，但代价是数值刚性。
- **参数谱系（2026-09-23 复核修正，本条目初版只记了论文值）**：论文实车取 $\bar v=0.05\ \mathrm{m/s}$；参考源码默认 `non_sinv=0.24`（`traj_optimizer.h:68`），其随附 config `max_nonsv=0.1`。三者差异不可忽略——刚性 $\propto\bar v^{-6}$，0.24→0.05 放大约 $1.2\times10^4$ 倍。本项目以论文值 0.05 为 bring-up 初值，**最终默认值由历史开发轮次四数据集系统调参定稿**（候选含 0.05/0.1/0.24 及必要邻域；三档扫描仅确认初值可用性，不定稿）。另外：参考实现对显式输入的首末零速度仅做 `vel=1e-5` 兜底（`traj_manager.cpp:151`），该写法在 $\bar v^{-6}$ 语义下不可用（$10^{-5}\Rightarrow\lVert\dot\sigma\rVert^{-6}\approx10^{30}$），本仓库首末边界统一按 $\bar v$ 蠕行表达（MINCO_XY.md 2.4 节），不使用该兜底。
- **当前应对方式（设计契约，见 [docs/MINCO_XY.md](MINCO_XY.md) 2.3–2.5 节）**：$\bar v$ 默认 $0.05\ \mathrm{m/s}$，不经敏感性验证不得调小——调小 $\bar v$ 按 $\bar v^{-6}$ 恶化条件数；蠕行覆盖换挡点与首末点，段内 $\dot\sigma\to0$ 不受其保护（见上一条）。
- **后续解决计划**：若实测触发病态（如梯度数量级爆炸、L-BFGS 线搜索失效），分母 $\varepsilon$ 正则化属语义变更，须按战术改动流程评估并同时作用于函数值与梯度推导（discretize-then-differentiate 红线），不得作为静默修复。
- **来源**：2026-09-23 MINCO_XY 立项前设计评审及同日参数谱系复核；论文论证见 `reference/An_Efficient_SpatialTemporal_Trajectory_Planner_for_Autonomous_Vehicles_in_Unstructured_Environments/note.md` 式 (1) 奇异性处理一节。

### 归一化时间基下的段时长梯度口径（照抄论文式 12/13 会得到"看起来合理但错"的梯度）

- **现象**：论文式 (12)(13) 的 $\partial J/\partial T_i$ 推导建立在**实时间基**上（该基的系数含 $T_i$ 的显式幂）；本仓库 MINCO 系列统一采用**局部归一化时间** $\tau=t/\delta T$（多项式系数定义在 $\tau\in[0,1]$ 上）。两种基下同一目标函数对 $T_i$ 的偏导相差一个补偿项，直接照抄论文公式不会报错、也不会产生 NaN，只会在有限差分校验中系统性失败，并让依赖该梯度的优化收敛显著变差。
- **根因**：归一化基下节点值 $\sigma(\tau)$ 不显含 $T$，$G$ 仅通过 $\tau$ 依赖 $T$，故
  $\partial G/\partial T=(1/T)\cdot(\partial G/\partial t\ \text{口径项})-(1/T)\cdot\sum_{\bar d}\bar d\,(\partial G/\partial\sigma^{(\bar d)})\,\sigma^{(\bar d)}$；
  第二项即"归一化补偿项"，实时间基下恰好不出现。MINCO_THETA_S 的既有实现已按此口径书写（`minco_theta_s_preprocessor.cpp`：`D^k∝T^{-k}` 贡献 `weight·Σ g_k·(-k/T)·D^k`）。
- **当前应对方式**：MINCO_XY 可行性惩罚的时长梯度按归一化口径实现，并在单测中与有限差分逐位对拍（式 10–14 链条：$\partial/\partial c$、$\partial/\partial T$、$\partial/\partial Q^g$、$\partial/\partial\theta^g$）。
- **后续解决计划**：任何"照论文新增惩罚项/代价项"的工作，先确认该论文的基是实时间还是归一化时间；判别方法是看 $\partial G/\partial T$ 是否含 $-\bar d/T\cdot(\partial G/\partial\sigma^{(\bar d)})\sigma^{(\bar d)}$ 补偿项。
- **来源**：MINCO_XY 可行性惩罚首次按论文式 12/13 书写后有限差分校验失败，对照 MINCO_THETA_S 既有实现定位。

### MINCO_XY 可行性罚的节点级基函数行重复求值（未优化，登记为战术改动机会）

- **现象**：`MincoXyFeasibilityPenalty::accumulate()` 每个采样节点调用 6 次
  `MincoXyTrajectory::DerivativeBasisRow`（3 次求值 + 3 次系数梯度行），每次各含一次
  `std::pow(duration, order)`；θ-s 路径同族问题已由批量求值接口消除（见本文件
  `MincoThetaSManeuverMelter::sampleToManeuvers` 条目与 2026-09-22 落地记录）。
- **实测**：16 段四片问题下单次聚合 56 μs 量级（`bench_minco_xy_trajectory` 可行性罚基线），
  当前可接受、不阻塞收敛；无正确性影响（同一公式、同一采样点集合）。
- **后续解决计划**：同一 maneuver 内各片时长相同（δT=T/M），可先按段算一次
  `pow(duration, order)` 再按 τ 批量装配各阶行；优化后需复跑四数据集确认与基线一致
  （θ-s 先例：必须逐位一致，冷路径 `pow` 的乘法化替换实测会翻转收敛路径）。
- **来源**：MINCO_XY 可行性罚首次提交评审的性能维度建议（不阻塞、本轮仅登记）。

### ESDF 相关梯度对拍的前提（圆心区域 + 车头方向自洽 + 折点）

- **现象**：ESDF 罚的解析梯度用插值场的 $\nabla D$，差分对拍测的是代价的真实导数，
  二者只在"同一光滑单元内"一致。实测踩坑：构造 2 maneuver 测试轨迹时把倒车段写成
  "$\eta=-1$ 但沿同一方向行驶"，车头方向 $\hat v=\eta\dot\sigma/\lVert\dot\sigma\rVert$
  在段内翻转 180°，前外圆被甩到地图角点附近/图外，$D$ 与 $\nabla D$ 进入折点污染区
  → 差分与解析值相差 8%；且差分在 $h=10^{-6}\sim10^{-3}$ 内数值稳定，极易被误判成
  实现缺陷（实际是测试几何不自洽）。
- **根因**：该层的几何链依赖 $\hat v$（车头方向）而非仅位置；"倒车"在建模上是
  车头朝前、速度反向，测试轨迹必须让 $\eta$ 与航向/行驶方向自洽。
- **当前应对方式**：ESDF 罚的单测统一用直墙场（$x\ge2\cdot\text{resolution}$ 时
  $D=x$、$\nabla D=(1,0)$ 精确成立），并把全部**外圆圆心**（不只是车辆位姿）限制在
  该区域；对拍前先核对"多步长差分稳定性 + 圆心区域归属"两项前提。
- **来源**：MINCO_XY ESDF 罚首次提交时一条聚合链差分用例失败，定位为测试几何问题
  （实现无缺陷），修正后 17 例全绿。

### MINCO_XY ESDF 罚单测的残留未使用循环变量（告警级，待清理）

- **现象**：`test/minco_xy_esdf_penalty.t.cpp` 的手推闭式用例中逐外圆循环的循环变量
  未在循环体内使用（`center_x` 直接取 `position.x()`），测试编译单元存在
  `-Wunused-variable` 告警；项目基线未开 `-Wall`，不影响构建与全量回归（838/838）。
- **处置**：关闭流程中**未改动**（保持评审验证过的产物与交付产物逐字一致），
  登记为告警级技术债；后续清理时建议把 `center_x` 改为按真实圆心公式取
  （车头朝 +y 时 $c_x=\sigma_x-l_y$，恰好用上循环变量，并顺带钉住 $l_y=0$ 的几何前提），
  或改为按索引循环。
- **来源**：MINCO_XY ESDF 罚复审（📝 评审意见，不阻塞收敛）。

### 消元硬边界姿态自身碰撞时，三次 ESDF 罚的残余侵入无法清零（2026-09-24 实测）

- **现象**：当**起点/终点姿态的车身外圆本身就在障碍内**（位移/航向由消元硬边界固定、
  不参与优化）时，最终轨迹在该姿态处的侵入深度与初值**完全相同**——实测在
  $w_{safe}=2000/10^4/5\times10^4/2\times10^5/10^6$ 五档权重下残余恒定（0.1351 m），
  即权重不改变该处的平衡点。反之若违约只出现在**路径中段**（起终点姿态自身无碰撞），
  默认 2000 已足以把残余压成负值（实测 −0.062 m）。
- **根因**：三次罚在小违约深处梯度极弱（$\Phi'(C)=3C^2$），而该处自由度被消元硬边界
  完全冻结，梯度再小也无法移动它——这不是权重标定问题，而是"硬边界上的不可达约束"。
- **当前应对方式**：验收场景（含障碍）按"起终点姿态自身无碰撞、障碍被路径中段擦过"
  构造；求解器对该情形的行为是**如实的**——残余侵入会出现在 `violations.esdf_safe`
  与稠密抽查中，由交付门判定，而不是被罚权重掩盖。
- **后续解决计划**：若真实数据集出现起终点姿态即碰撞（实际会发生：前端路径的首末点
  来自车辆当前/目标位姿），需要由融化/重规划或对首末姿态的位置自由化处理，
  不属于主求解器职责。
- **来源**：MINCO_XY 主求解器（2026-09-24 提交评审）标定实验，见
  历史开发记录
  第 3 节第 3 条与第 4 节第 3 条。

### 真实数据集换挡点邻域的 κ̇/δ̇ 病态：初值罚梯度达 $10^{13}$ 量级（2026-09-24 实测）

- **现象**：合成场景全部收敛，但真实数据集在 $\bar v\in\{0.05,0.1,0.24\}$ 三档下
  **均不收敛**（2000 次迭代 + 3 次重启的预算内）。归因证据
  （历史开发记录）：data1 在 $\bar v=0.05$
  下初值可行性罚 $3.57\times10^9$，其中**转向速率罚的系数梯度范数达 $1.2\times10^{13}$**
  （曲率项 $1.5\times10^5$）；合成场景同类梯度恰为 0（无违反），故合成场景
  **没有覆盖这一工况**。
- **根因（已定位、未根治）**：蠕行边界把换挡点两侧速率钉在 $\bar v$（0.05 m/s 量级），
  而用"标称 0.75 m 片长等分 + 五次多项式"插出的初值在换挡点邻域要求的 $\dot\kappa$/
  $\dot\delta$ 远超物理上限；分母 $\lVert\dot\sigma\rVert$ 的幂次在近零速处放大
  （`epsilon_g = 0` 与论文原式逐位一致）。求解器能把该罚降低约 $4.6\times10^4$ 倍，
  但预算内到不了零。
- **已做的探针**：$\varepsilon_g=10^{-3}$ 使 data1 初值罚再降 2.7 倍（$1.3\times10^9$），
  **不改变收敛结论**，且让 $\bar v=0.10$ 档的转向速率违反反向恶化（211→1106）；
  $\bar v=0.24$ 使初值罚降到 $3.11\times10^6$、残余违反 $\kappa$ 59.3→4.36，仍不收敛
  ——即调这两项都只是缓解，不是解法。
- **当前应对方式**：本 Milestone 验收范围只要求合成场景收敛；真实数据集在此仅作
  $\bar v$ 敏感性报告，求解器对失败给出显式状态 + 结构化诊断（迭代数/重启数/
  代价分解/违反定位），不输出轨迹。
- **后续解决计划**：属机制依赖项——融化/拓扑修剪（换挡点邻域的可重构性）、
  片长/路径点布置自适应（换挡点附近加密）、以及 $\varepsilon_g$ 的战术改动评估
  （需先做一次性先导实验再动默认值）。
- **来源**：MINCO_XY 主求解器（2026-09-24 提交评审）第 5 节扫描结论。

### MINCO_XY 主求解器每次目标求值重建问题结构（性能，登记为优化机会）

- **现象**：`bench_minco_xy_solver.cpp` 实测——四个组件（轨迹重建 9.5 µs + jerk
  0.38 µs + 可行性罚 9.9 µs + ESDF 罚 22.5 µs + 伴随 9.8 µs）之和约 52 µs/迭代，
  而完整求解约 185 µs/迭代（3 maneuver 场景），差额来自每次求值都重建
  `MincoXySolverProblem`（`unpackVariables` 整份 maneuver 向量拷贝）等固定开销。
- **当前应对方式**：不阻塞验收（不属本 Milestone 范围），登记为后续优化机会
  （预期 3~4 倍余量）；优化时必须保持"目标/梯度逐位不变"这条既有回归红线。
- **来源**：MINCO_XY 主求解器（2026-09-24 提交评审）第 6 节 benchmark 分解。

### 打满迭代上限时的目标变化判据是"近似重演"：重建序列可能含插入项/缺失项（2026-09-24 评审登记）

- **背景**：LBFGSpp 的三个收敛出口（梯度绝对/梯度相对/past-delta 目标变化）与"打满
  迭代上限"出口**共用同一返回值**，调用方无法从返回值区分"打满未收敛"与"恰好在上限步
  收敛"，故求解器在预算出口处自行重查这三个判据（`ObjectiveStagnated`）。
- **根因**：目标回调只能观测 `(x, f, ∇f)`，**无法观测接受决策**——库的接受/拒绝逻辑
  在线搜索内部（`LineSearchBacktracking`），回调看不见。因此 past-delta 判据只能基于
  "破纪录点序列"（比本轮已见最小代价更低的求值点）做**近似**重演，而该序列与库内部的
  `m_fx` 接受序列并不严格相等，两类偏差方向相反：
  - **插入项**（偏向假收敛）：回溯的拒绝条件是"下降不足"——Armijo 薄带
    `(f0-step·ftol·|dg|, f0)` 内的试探点有下降但被拒，却满足破纪录条件而入列，使
    `past` 步之前的参照比库的真实参照更近、差值更小；
  - **缺失项**（偏向假失败）：同一次线搜索内若先出现更低的被拒试探点，随后真正被接受
    的点因不破纪录而**缺席**序列，使参照槽保留更低的被拒值、差值更大。
- **触发条件（三者同时成立，属刀锋条件）**：恰好打满迭代上限进入复算 + 最后 `past` 条
  记录内发生薄带事件（`ftol=1e-4`）+ 单步差恰好跨越 `delta·scale`（默认 `past=3`、
  `delta=1e-9`）。实测：五组真实数据集失败行（`status=1`，打满预算、restarts=3）走过
  该复算路径，未发生误判（另有 `data1@v̄=0.05` 一组走 `status=3` 的异常出口，不经预算
  复算）；合成场景与全部单测无影响。
- **为何不修机制**：精确重演需要库暴露接受决策（改第三方源码，超出本仓库范围）；
  而另一个极端（边界一律判未收敛）会产生**假失败**——白耗重启预算、并在重启耗尽后
  拒发一个库认为已收敛的轨迹，代价明显高于本近似。故只修正声明口径（代码注释与
  接口文档已如实描述近似性），机制保持。
- **兜底**：① 假收敛方向上，被输出的点是库的末步接受点（重建判据在该点成立，但库自身
  判据并未触发——参照项来自近似序列），该点仍受稠密独立复验约束；② 假失败
  方向上，失败路径有显式状态码 + 结构化诊断且不输出轨迹，调用方可复验后再决策。
- **来源**：MINCO_XY 主求解器评审（评审意见：仅声明级修正，机制保留）。

### MINCO_XY 真实数据集的收敛阻塞是 cusp 邻域 κ/δ̇ 的结构性病态（2026-09-29 立项登记）

- **背景**：MINCO_XY 主求解器在 bring-up 初值参数下对四个真实数据集均不收敛
  （历史开发记录：data1/data6 各档蠕行速度
  全部 `status=1/3`，初值可行性罚 1e9~1e12 量级）。
- **根因**：cusp（换挡点）邻域的 $\kappa=\eta(\dot\sigma\times\ddot\sigma)/\lVert\dot\sigma\rVert^3$
  与 $\dot\delta$ 随近零速三次发散——**结构性病态，与罚权重无关**。先导实验的消融臂
  （仅关闭曲率与转向速率两项罚）仍 8000 次迭代不收敛，终态违反 $\kappa=4.11\ \mathrm{m^{-1}}$、
  $\dot\delta=3305\ \mathrm{rad/s}$；且 data1 输入路径 `min_chord=0.2999 m` 远高于修剪
  阈值 0.05 m，拓扑修剪机制在真实数据集上**无作用面**。
- **当前应对方式**：第 6 项验收已修订为"合成场景过交付门 + 四数据集管线跑通"，
  四数据集交付门验收移交系统调参；但调参无法绕过结构性病态，故立项 **历史开发轮次**
  （cusp 邻域收敛机制，执行顺序先于系统调参）在求解器/参数化层面处理。
- **边界**：不要试图用罚权重/迭代预算/蠕行速度调参"硬扛"该问题（已有完整否定证据）；
  任何机制方案须先设计评审 + gating 先导实验（预登记判据）再实现。
- **来源**：历史开发记录（预登记判据 + 两臂对照 +
  对照有效性核查 + 消融证据的完整记录）。

### MINCO_XY 交付门的精确阈值与软罚活跃约束的交互（2026-09-29 登记）

- **现象**：合成场景（前 1.0m-倒 0.6m-前 1.6m、蠕行 0.4、转角速度上限 0.4）求解收敛
  且融化成功，但稠密交付门以"转向速率 0.400009 rad/s 超过对称门 0.4 rad/s"拒绝
  （超出量 9e-6）。求解器自身诊断确认该场景的最优解骑在转向速率约束边界上
  （violations.steer_rate.max_violation=6.9e-6，位于起点蠕行边界的零速邻域）。
- **根因**：可行性约束是 $\mathrm{L}_1$ 软罚——最优解骑在约束边界上时，罚的平衡态
  必然带微小正残差（量级 ∝ 1/权重）；而交付门按**精确阈值**判定、不设数值容差，
  因此"骑边界的软罚解"会被精确门拒绝。自由空间合成场景的近零速换挡/蠕行邻域
  对 $\dot\delta$、$\kappa$ 的自然需求恰好容易骑在限额上，属预期内的场景类别。
- **当前应对方式**：单测以"内点解"场景作为 Happy Path（转角速度上限放宽到 0.8 使
  最优解落在约束内点），骑边界的场景作为交付门显式拒绝路径的覆盖输入（拒绝行为
  本身是设计要求：无兜底回退、不输出未过门轨迹）。
- **后续计划**：系统调参与真实数据集验收前，需要明确"软罚残差 vs 精确门"
  的处置口径（候选：调参使最优解内点化；或经设计评审为交付门引入有据可查的数值
  容差——属交付门口径变更、须单独评审）。不得在实现中私自放宽阈值。
- **来源**：早期开发阶段编排入口单测构造过程（`test/post_processor_minco_xy.t.cpp`）。
- **2026-09-29 更新（早期开发阶段）**：已按"有据可查的数值容差"路线处置——交付门对
  速率/纵横向加速度/转角/转角速率四项引入 1e-3 相对容差
  （`kinematic_cap_ratio_tolerance`），碰撞侵入、停驻窗口契约与终点精度仍精确判定；
  实测残差量级带与拒绝边界见本文件"交付门动力学上限的相对容差与软约束残差的量级带"
  条目。

### MINCO_XY 融化平衡对场景的强敏感性（2026-09-29 登记）

- **现象**：修剪阈值标定实验（`tool/sweep_minco_xy_melt.cpp`，前 2m-倒 L-前 3m 共线
  场景族）显示冗余倒车段的收敛几何随场景类型大幅变化：无障碍场景收敛到
  0.4~1.0 mm（全部低于修剪阈值、被硬修剪）；含障碍场景（舒适层障碍带）既有
  30~36 mm 的被修剪样本，也有被保留并以停驻窗口成功交付的 54 mm / 0.37 m 样本；
  另有两组（0.20 m / 0.40 m）出现"停驻窗口不可行"的显式失败。此外在固定初值
  1.0/0.6/1.6 m 与蠕行 0.4 的另一场景族中，冗余段收敛到 0.045~0.074 m——恰好落在
  "高于修剪阈值（不被修剪）"与"低于窗口可行边界（无法开窗）"之间的窄带内。
- **根因**：融化平衡是 jerk 代价、时间正则、ESDF 罚与蠕行边界共同作用的折中，对
  场景几何与障碍布局敏感；停驻窗口的可行性还取决于 cusp 出口速率与原多项式的
  接近速率（速率上升快于 $\sqrt{2a\rho}$ 时在可行弧长内无可括根）。窄带失败是
  "修剪阈值 + 窗口可行性判据 + 蠕行速度"三者联合标定的问题，不是单一参数能消除。
- **当前应对方式**：修剪阈值经标定确认保留 0.05 m（无障碍冗余段 50× 余量）；
  窄带与窗口不可行样本作为后续调参（$\bar v$、`shift_ramp_accel`、阈值复核）与
  真实数据集验收的输入证据；失败均为显式诊断、不静默降级。
- **后续计划**：调参扫描时把"窄带样本比例"纳入记录口径；若真实数据集落入窄带，
  按分段计划回流设计层（候选：窗口加速上限自适应、修剪阈值与蠕行的联合
  设计），不得以放宽交付门收场。
- **来源**：早期开发阶段阈值标定实验（`build/Release/sweep_minco_xy_melt.txt` 完整面板）
  与编排入口单测构造过程。

### `MincoXyManeuverMelter` 对单 maneuver 输入的显式拒绝（2026-09-29 登记）

- **现象**：仅含一个机动段的路径（如单段直行）经 `PostProcessor::optimizeMincoXy()`
  会在融化层被显式拒绝（`failure_detail="修剪后不足两个机动段，无法构造停驻窗口"`），
  求解与交付门均未执行即失败。
- **根因**：融化器的构造前提是"至少两个保留段才可能开停驻窗口"，保留段不足 2 时
  整体拒绝；该守卫对"无换挡点的单段输入"（本可零窗口直通）一并生效。
- **当前应对方式**：行为符合既有冻结接口的既定语义（显式失败 + 诊断、无兜底），
  编排入口按失败语义如实透传；单测以该行为钉住失败路径。
- **后续计划**：属产品口径问题而非缺陷——单段输入在 MINCO_XY 路径上的可交付性
  需在调参与验收复盘时决定（候选：放宽为"无窗口直通"——冻结接口行为变更，须单独
  立项评审；或在上游场景层保证多段输入）。不得在 6-x 内擅自变更冻结行为。
- **来源**：早期开发阶段编排入口单测（`test/post_processor_minco_xy.t.cpp`）。

### 交付轨迹 δ̇ 装配的 κ̇ 公式分母口径（2026-09-29 实测修复）

- **现象**：含保留 cusp 的合成场景（车道走廊内 5 段共线往返）求解收敛、
  停驻窗口构造成功，但交付门以"转向速率 1.5~6.3 rad/s 超过对称门 0.8 rad/s"
  拒绝；而同一条轨迹按解析式与 2 ms 细网格有限差分独立复算均只有 0.74~0.80
  rad/s（骑在上限上但未超）。
- **根因**：机动融化器装配交付轨迹点 δ̇ 时，κ̇ 的第二项写成
  `3κa/‖σ̇‖²`，正确化简结果是 `3κa/‖σ̇‖`
  （`3ρν/‖σ̇‖⁵ = 3κ‖σ̇‖³·a_ℓ‖σ̇‖/‖σ̇‖⁵`）；蠕行速度（0.05~0.1 m/s）下
  该项被放大 `1/‖σ̇‖` 倍，实测放大一个数量级（6.19 vs 0.60 rad/s）。
  可行性罚侧公式正确，故求解解与交付门判据不一致。
- **当前应对方式**：已修正为与可行性罚同一解析式
  （`minco_xy_maneuver_melter.cpp` 的 `MakeSample`），端到端证据为验收场景
  单测（修复前交付门拒绝、修复后通过）。
- **后续计划**：无（已修复）；新增低速率段装配公式时，一律与
  `MincoXyFeasibilityPenalty::steerRateTerms` 的解析式逐项对齐。
- **覆盖形态（2026-09-29 补充，供评估回归强度用）**：单测层面直接对拍交付轨迹
  δ̇ 幅值不可行——本轮实测"带曲率低速段"的融化器单测无区分度（合成近直行/小曲率
  场景在蠕行速度下 δ̇ 本身就达 $10^1$ rad/s 量级，窗口边界的 δ 构造跳变又把有限
  差分上界抬高，缺陷态与修复态都能通过）；δ̇ 幅值的有效回归只能落在端到端验收
  场景（`test/post_processor_minco_xy.t.cpp` 的验收用例对公式敏感），若后续该场景
  被削弱，则本口径失去护栏。
- **来源**：早期开发阶段验收场景先导实验（先导工具已删除，结论固化于
  `test/post_processor_minco_xy.t.cpp` 的验收用例）。

### 交付门动力学上限的相对容差与软约束残差的量级带（2026-09-29 登记）

- **现象**：求解收敛的交付轨迹在动力学上限上普遍带有正向残差：合成场景实测
  相对残差 1e-6（δ̇=0.800001/0.8）~ 1e-2（η·a=1.007/1.0）~ 1e-1（保留 cusp
  场景 η·a=1.106/1.0）；真实数据集 data6 的拒绝项是 δ̇ 2.59 rad/s 对 0.4
  rad/s（实质超限 6 倍）。
- **根因**：可行性约束以 C² 一阶松弛罚软化（权重 1000），最优解可以停在约束
  边界外侧，残差量级由目标项与罚项的边际权衡决定，不是数值噪声。
- **当前应对方式**：交付门对速率/纵横向加速度/转角/转角速率四项引入
  `kinematic_cap_ratio_tolerance`（默认 1e-3 相对容差），把 1e-6~1e-3 量级的
  残差按数值级放行；≥1% 的残差仍按实质超限拒绝（data6 的 δ̇ 6 倍超限照旧被
  拒）。碰撞侵入、停驻窗口契约与终点精度保持精确判定，不参与容差。
- **后续计划**：残差带的收紧属参数标定问题（罚权重 / L-BFGS 精度），随后续
  四数据集系统调参一并处理；若后续要恢复精确判定，须先把残差压到 1e-6 量级。
- **来源**：早期开发阶段交付门验收场景筛选（先导实验）+ 四数据集面板
  （`tool/report_minco_xy_datasets.cpp` 输出 `build/Release/report_minco_xy_datasets.txt`）。

### 四数据集 MINCO_XY 管线现状与 MINCO_THETA_S 对照（2026-09-29 实测，005 入口基线）

- **现象**（同一 `outer_row_num=2` 碰撞模型、同一车辆参数与 ESDF、默认配置）：
  `data/mid_park/data3.json` 求解达迭代上限（8000 次 ×3 重启，可行性罚 1.87e4）；
  `data/rub_park/data1.json` 线搜索失败（4000 次 ×3 重启）；
  `data/rub_park/data7.json` 求解收敛（170 次迭代）但停驻窗口不可行（可括根
  区间内无根）；`data/long_park/data6.json` 求解收敛（7515 次迭代、3 次重启）、
  融化成功（5 个停驻窗口）但交付门拒绝（δ̇ 2.59 rad/s > 0.4、前轮转角
  0.507 rad > 0.477、碰撞侵入 0.0233 m > 0.02 m）。
  四条数据集均无崩溃、失败时给出显式诊断，不静默降级。
- **根因**：真实数据集的换挡点邻域 κ/δ̇ 结构性病态（另见本文件"cusp 邻域 κ/δ̇
  的结构性病态"条目）与近零速换挡对转向速率的需求叠加。
- **当前应对方式**：按早期开发阶段的裁决，四数据集"过全部交付门"移交系统调参
  系统调参；本面板登记为调参入口基线（含 MINCO_THETA_S 同口径对照：data3
  22.887 m/7 段、data1 10.769 m/4 段、data7 16.830 m/4 段、data6 32.298 m/4 段，
  四条全部成功，耗时 86.6~379.0 ms）。
- **后续计划**：后续以本面板为起点做系统调参（罚权重、蠕行速度、停驻参数），
  比较基线口径固定为"同一 `outer_row_num=2`、固定命令、验收时本机重跑，不引用
  历史文档数字"。
- **来源**：`tool/report_minco_xy_datasets.cpp`（Release 运行，
  输出 `build/Release/report_minco_xy_datasets.txt`）。

### MINCO_XY 前端路径换挡邻域的几何缺口：均匀贴限 + 弦长界必要非充分（2026-09-29 实测，早期开发阶段R）

- **现象**：换挡邻域几何前置重塑（`MincoXyCuspReshaper`）在四个真实数据集上
  **机制不可行**：46 个触发侧中仅 3 侧存在满足 cap 的"弧₁+直线+弧₂"构造，
  按"任一侧不可行即整体显式失败"的语义，四数据集全部落显式失败
  （不再进入求解臂）。
- **两条可复用的几何事实**（对前端回流有直接含义）：
  1. **均匀贴限**：data1/data7 的贴换挡点窗口在 $0.25/0.45/0.65/1.0/1.19$ m
     各档上，窗口弧一致曲率比
     $\kappa_{\text{arc}}/\kappa_{\max}$ 恒定在 $1.074$ 附近；data3/data6 为
     $1.000$ 附近。即前端几何在换挡点邻域**均匀**达到/超过物理上限，
     **扩窗不消除**（与弦长界的单调性分析一致）。
  2. **弦长界必要非充分**：贴换挡点最短窗口（0.25 m 档）一旦含弯折，
     弦长界 $\frac{2\sin(|\Delta\varphi|/2)}{c}\le\kappa_{\max}$ 放行的窗口
     仍可能无可行构造——弯折二阶项（bow）决定实际需求，实测"直线+急弯"窗口
     需约 $1.09\kappa_{\max}$；只有构造搜索能判定可行性，比值判别会给出假阳性。
- **失败侧分布**：43 个不可行侧中，36 侧属"窗口均值超限"（各档
  $\kappa_{\text{arc}}$ 比均 $\ge0.9$，即前端几何本身就是瓶颈），7 侧属
  "弯折二阶项主导"（存在 $\kappa_{\text{arc}}$ 比低至 $0.077$ 的窗口档仍无构造）。
  **43/43 侧的逐档候选数恒为 0**：失败发生在解析/采样门阶段，与"最大偏离
  0.10 m""ESDF 无新增侵入"两道安全门无关——不是被安全余量挡掉。
- **可重塑侧画像**（供后续机制/前端改造参照）：窗口弧 $w\approx1.0\sim1.15$ m、
  末档 $\kappa_{\text{arc}}$ 比 $0.48\sim0.70$、重塑后差商峰值比
  $0.886\sim0.893$（cap 0.9）、最大偏离 $3.9\sim5.3$ mm。
- **当前应对方式**：登记为**前端回流证据**（spec §2.2），出口三选一
  （前端回流 / charter 修订 / 维持现状）待人工裁决；组件默认关闭、开启时
  失败即显式报错、不静默降级，四数据集在关闭态逐位不变。
- **来源**：早期开发阶段R gating（历史开发记录
  §11 预登记 + §12 结果，面板同名 `.txt`）+ `src/core/MINCO_XY/minco_xy_cusp_reshaper.*`。

### MINCO_XY 停驻窗口的 δ̇ 尖峰不能靠"冻结"保住：窗口等比缩放与锚点封顶（2026-09-30 实测修复）

- **现象**：融化器停驻窗口的斜坡段按重定时映射继承多项式的空间转向率
  （$\dot\delta=(d\delta/d\ell)\cdot v_\ell$），真实数据集上斜坡内 δ̇ 尖峰
  实测达 6.5 rad/s（上限 0.4）；重定时器初版把窗口整段"逐位冻结"（构造
  速度律由交付门复验、不动），尖峰原样漏进交付轨迹。
- **根因**：冻结只能保住斜坡剖面律（$v^2=2ad$），对 δ̇ 无封顶能力——δ̇
  超限是窗口内的固有残留，必须动窗口自己的时间律。
- **处置**：窗口块整体等比减速 $s=\dot\delta_{max}/\max|\dot\delta|$
  （v×s、a×s²、δ̇×s、块内时长 ÷s、窗口元数据同步缩放）。斜坡剖面律与
  可括根条件 $\sqrt{2ad}=v_{边界}$ 在 s² 缩放下自洽（两边同乘 s²），交付门
  复算口径不变；重叠跨度合并为块共享缩放因子；未超限窗口逐位不变
  （s=1 走原冻结路径）。
- **连带缺口（同轮已修）**：轨迹首末锚点的 δ̇ 是多项式残留值，原先"锚定
  原值"豁免封顶——λ=8 配方下末点 δ̇=1.30 rad/s 漏出（λ=4 时碰巧在限
  内）。现锚点速率同受 δ̇ 封顶（首末点速率允许低于 $\bar v$，交付门无蠕行
  下界检查）。
- **教训**："窗口不动"的正确语义是"窗口的构造律自洽"，不是"窗口逐位
  不变"；任何保留原值的豁免通道（冻结块、锚点）都要过一遍限值检查。
- **来源**：`src/core/MINCO_XY/minco_xy_delivery_retimer.cpp`（窗口缩放与
  锚点封顶）、`test/minco_xy_delivery_retimer.t.cpp`
  （`ScalesDwellWindowBlockWhenSteerRateExceeds` 与
  `CapsSteerRateAtTrajectoryEndpoints` 两例钉住）。

### MINCO_XY 交付 κ 残差终版定案：自由几何重导的过渡区涟漪（2026-09-30，早期开发阶段R）

- **最终现象**（生产口径、退火链+融化+重定时+交付门全链路）：四数据集
  全部收敛、融化成功、重定时 δ̇ 全部封顶（≤0.34）、碰撞侵入 0、终点误差 0、
  停驻窗口契约全过；**唯一未过项是转角 δ：交付峰值 0.62~0.72 rad（上限
  0.47728，超 30~50%），位于换挡点后 0.15~0.34 m 的过渡区**。注意交付门
  按类只报首个超限点（0.478~0.484，仅超 0.1~1.5%）——真实峰值须看稠密
  网格 diag。
- **根因（经多轮证伪后的最终归因）**：前端路径是 Reeds-Shepp 式"最小半径
  弧+换挡点"序列（持续弧段恰好压线 ×1.0006）；本路径把几何用自由 x-y
  多项式重新导出，过渡区在"蠕行边界 → 贴限弧"的衔接处产生 κ 涟漪
  （位置偏差仅 0.4~4.5 cm、曲率超 1.3~1.5 倍）。对照：MINCO_THETA_S 是
  参考锚定的 θ-s 优化（几何不重新导出），同路径交付 ×1.00~1.01。
- **证伪记录（全部勿重试；均为交付侧峰值口径）**：罚权重 wk / 时间正则
  w_T / 采样加密 λ / κ_max 同伦链 / 峰值形态罚 Φ(G)³ / cusp 靶向点态罚 /
  位置锚定 w·Σ|q−q⁰|²（位置本来就准，对 κ 涟漪是盲的）/ κ 剖面跟踪
  w·Σ(κ−κ_ref)²（锚定也不动——涟漪是该目标结构下的平衡形状）/
  段前平滑两臂（BSpline 切角；θ 加窗对常值曲率弧结构性无效）。
- **本轮真实落地的修正**（早期开发阶段R，皆有独立价值故保留）：
  ① 换挡边界 σ̈=0 钉零 → 派生 a^g=κ*·v̄²·u⊥(θ^g)（κ* 由分段器实测前端
  几何曲率、±κ_max 封顶）：消除"自由 a^g 在蠕行速度下经 1/v̄² 杠杆画出
  超锁急弯"的 cusp 尖峰（钉零与自由两端都被证伪，派生值是正解）；
  ② `min_piece_arc` 0.3→0.08：时间均匀分片的低速加密只在片时长足够小
  时成立，0.3 上限把短腿压成 4 片使首片覆盖整个加速段、κ 在约束网格外
  跑飞（3~8mm 处 δ 达 1.0）；代价：冗余腿压碎边界从 0.6m 降到
  0.15~0.6m 之间（细片削弱融化压力，已在合成场景登记）；
  ③ 停驻契约物理化：停驻段 δ≡0 → δ≡δ_cusp=atan(L·κ_cusp)（停车保持
  转向角不回正），交付门按元数据 dwell_delta 复验；窗口航向连续契约
  改为 κ_max·Δs 感知（κ(cusp)≠0 后相邻点航向差含物理曲率项）。
- **出口**：涟漪在仓内目标/离散化/边界三层均已穷尽——剩余道路只有
  **前端余量**（仓外：按 ≤0.7×κ_max 重生成可压住 1.3~1.5 倍涟漪）；
  人工批准的"包络对齐例外"（Q4 先例 0.021 量级）**未动用**——实测残差
  是 30~50% 而非预期的几个百分点，包络无权吸收，已如实保留严格门。
- **来源**：`tool/exp_minco_xy_solver.cpp` 生产同构面板（`--chain` 默认
  配方；`diag:`/`diag profile:`/`gear[k]` 诊断行）+ 历史评审记录段
  6-5R 记录。

### MINCO_XY 多段换挡的数学边界与反例（2026-12-19 设计审阅）

本条只审阅 [MINCO_XY.md](MINCO_XY.md) 和 [README](../README.md) 的设计依据。
下列反例来自公式推导，未检查程序行为，也不改变已冻结接口或验收标准。

**换挡边界与伴随梯度**（第 2.3、2.7、4 节及 [接口约定](interfaces.md)）

- 先合并相邻同向段或拒绝这种输入。只有 $\eta_+=-\eta_-$ 时，速度反号才保持车身航向。
  记车头方向为 $u(\psi)$，左法向为 $n(\psi)$。求解层两侧应共享位置与车身航向，
  $\dot\sigma_\pm=\eta_\pm\bar v u(\psi)$。文档的 $\theta^g$ 是入段末速度方向，
  故 $u(\psi)=\eta_-u(\theta^g)$。[原论文式 (66c)](https://arxiv.org/pdf/2208.13160#page=9)
  只约束 2 到 $s-1$ 阶。五次最小 jerk 取 $s=3$，只钉二阶，不钉 jerk 及更高阶。
- 正文的零加速度边界要求换挡时回正，接口文档另有带转角停驻的约定。若保持转角，
  令 $\kappa_g=\tan\delta_g/L$，两侧零切向加速度时应有
  $\ddot\sigma_\pm=\bar v^2\kappa_g n(\psi)=\eta_-\bar v^2\kappa_g n(\theta^g)$。
  若直接用 $n(\theta^g)$ 而省略 $\eta_-$，则乘数须为入侧 $d\psi/d\ell$。
  例如倒车进入、前进驶出，期望 $\kappa_g=+0.16\ \mathrm{m}^{-1}$，
  把该数直接乘速度左法向会在两侧都得到 $-0.16\ \mathrm{m}^{-1}$。
  若允许停车打轮，另定义 $\delta_-,\delta_+$ 与停驻转角曲线，固定车身位姿，
  停驻时长至少覆盖 $|\delta_+-\delta_-|/\dot\delta_{\max}$ 和换挡时间，并说明两动作能否并行。
- 以实际边界速度为自变量，令 $g_-,g_+$ 分别为两侧代价对末、首速度的梯度。
  由 $(v^g,-v^g)$ 得 $\nabla_{v^g}J=g_- -g_+$，位置贡献相加。
  引用论文式 (68)、(71) 的加号时须说明负号是否已吸收进矩阵行。
  若两侧共享派生加速度 $a^g$，角度梯度还须加
  $(\partial a^g/\partial\theta^g)^\mathsf T(\nabla_{a_-}J+\nabla_{a_+}J)$。
  验算应覆盖两个换挡方向、非零转角及非对称前后段。

**段内正则性与修剪**（第 2.3、3.2、3.3 节）

- 边界蠕行只保证端点分母非零。两端位置相同、速度同向等幅、加速度为零的单片解，
  归一化时间 $z=t/T$ 下纵向速度为 $\bar v[1-30z^2(1-z)^2]$，在约 0.2403 和 0.7597 处过零。
  共线段在零点外曲率恒零，曲率罚拦不住这类段内折返。建议对每片
  $w=\|\dot\sigma\|^2$ 在端点和 $w'=2\dot\sigma^\mathsf T\ddot\sigma=0$ 的所有内点取最小值，
  常值单列。求解试探点须有未定义值处理，保留段须检查正则性，停驻另行构造。
- 同一单片模型若两端沿速度方向相距 $d$，则 $J_{\rm jerk}=720(d-\bar v T)^2/T^5$。
  $d=0$ 时文档的 $T^*$ 成立。若两换挡点可移动，取 $d=\bar v T$ 得匀速直线，
  jerk 为零且时间代价随 $T$ 趋零。邻段耦合可能阻止压缩，有限平衡尺度没有普遍保证。
- 换挡点弦长和通过方向只适合筛选。前进、倒车、前进三段共线时，删除短倒车段会让第二个
  换挡点落在第一个后方，无法直接向前连接。应在两侧退让后重接，核验位置、行驶切向、
  转角连续性、转向速率及碰撞。拼接失败时保留原拓扑候选复验。比较候选时计入真实停驻时间。

**停车和重定时**（第 2.4、2.7、5 节）

- 停车任务的交付速度须覆盖首末点及每个换挡点，明确起步转角和目标转角要求。
  求解层 $\bar v$ 不能替代交付零速。斜坡边界速度应为 $v_{\rm orig}(s^\pm)$，
  $v^2$ 的端值应为其平方。累计弧长 $\ell=\int\|\dot\sigma\|dt$ 在回折时也不会减少。
- 两换挡点间若原速率恒为 0.05 m/s，允许加减速幅值均为 0.2 m/s²，段长为 8 mm，
  两侧接回原速所需长度共 12.5 mm。整段从零加速至 0.04 m/s 再减至零只需 8 mm。
  因此局部斜坡重叠不能推出该段冗余。可对整段用 $b(\ell)=v_\ell^2$ 重定时，
  以 $b=0$ 为停车边界，同时检查
  $b'/2\in[max\_decel,max\_accel]$、$b|\kappa|\le a_{n,\max}$、
  $\sqrt b\,|d\delta/d\ell|\le\dot\delta_{\max}$。减速无法修复 $|\kappa|$ 超限。

**几何与安全结论的适用范围**（第 5、6.6 节）

- 弦长下界依赖切向扇区假设，且只给必要条件。第 6.6.4 节末尾的充分性结论与第 6.6.2 节矛盾。
  弧线弧方程对有符号半径 $1/\kappa_i$ 线性。系数行列式为
  $4\sin(t_1/2)\sin(t_2/2)\sin(\Delta\varphi/2)$，同航向也会退化。
  固定端点、有限构造族和网格下未找到解，不能推广为换挡位姿可动的联合问题无解。
- 双线性 ESDF 跨栅格通常不具备连续梯度，插值预存梯度也未必等于插值距离的导数。
  光滑标量罚不能保证总目标全域 $C^2$。README 第 4 节的软罚收敛不能保证无碰撞。
  允许外圆侵入 0.02 m 的比较标准和离散复验都不能单独证明连续无碰撞。
  可按圆心位移界与地图误差界自适应细分，或复核连续扫掠体。

### MINCO_XY 合成场景回放的交付样本差异（2026-12-19）

- **复现**　按[场景说明](../scenarios/minco_xy/README.md)运行 Release 回放，使用 4 个 OpenMP 线程。12 例输入的方向均与场景清单一致。
- **未交付**　straight、reverse、max_left、max_right_rev、parallel 均报修剪后不足两个机动段。prune 报线搜索超过迭代上限。首项应覆盖合法单段的零窗口路径。
- **有输出**　hold_fr、hold_rf、resteer、short_keep、near_wall、wrap_angle 均有首末非零速率、输出分辨率不足和相邻样本转角变化过快的问题。以 hold_fr 为例，首两个样本相隔约 0.1643 s，前轮转角从 0 变为约 0.3758 rad，平均约 2.288 rad/s，而输出速率字段峰值约 0.4 rad/s。即使只判断相邻端点，也无法在该时间内按给定上限完成这次转动。须检查时间律与角度样本的一致性。
- **范围**　该回放检查交付样本，无法判断内部稠密网格是否看到了同一峰值。场景额外指定的转角、挡位和保留短段要求尚未通过协议下发。结果用于设计对照，未修改求解器或历史验收标准。

### MINCO_XY 满舵圆弧的空间五次插值仍会局部超限

- 2026-12-19 单段几何实验中，左右两种满舵案例在 16 片、每片 0.25 m 时位置误差仅 3.399e-12 m，转角峰值仍超过 0.47728 rad 约 2.09e-9 rad。零基片 1 的右端即可见超限。两条 0.7 倍曲率对照均可行。
- 非平凡圆弧无法由普通五次多项式精确表示。插值误差达标不能抵扣物理超限，细分或降速也不保证消除超限。当前保留拒绝结论，后续固定拓扑优化需单独验证保留原弧的策略。区间预算耗尽且无法定性时同样不得放行。

### MINCO_XY 空间伸缩率靠近正则阈值时可能未判定

探针在最小 h 为 1e-6 + 2.9e-14 时得到未判定，增至 1e-6 + 1e-12 后得到可行。对该组量级为 1 的幂基系数，w = h² 转换后的控制量区间宽度约 2e-18，换算到 h 的不确定度约为 Δw/(2h) ≈ 1e-12，半宽约 5e-13。该量级依赖系数、相消和平台精度，不能作为通用容差。继续二分无法消除初始区间宽度。保留未判定结论，禁止按估计半宽放宽正则阈值。

### 固定拓扑几何实验的伸缩率、观测与候选边界

- 008 开放换挡位姿实验中，固定网格目标倾向缩短段长。初版在 h 低于 0.1 时施加软罚，第二段最小 h 降至 0.00209032。弧长中点转角导数的独立复算差约 1.176e-4 rad/m。改为 h 低于 0.5 时开始施罚后通过同一精度门。该软罚不保证所有输入远离退化，正则和曲率仍由闭区间检查决定。
- 现有 Path 方向判定的 0.01 m 纵向投影门可能吞掉 8 mm 反向腿。显式 FRF 输入可保留，已经压成 F 的扁平路径无法仅凭段标签还原。欠定角保留空值。真实数据按 0.2 m 窗口估计的峰值与越限位置仅供排查，不能充当连续几何或实际转向测量证明。
- 原弧保留要求显式曲率来源和几何一致性。无此元数据时使用多项式路线，满舵贴限风险仍存在。线搜索失败时可能已有可行接受点，后续只读取选中解。当前实验没有验证速度、停驻、碰撞或实车执行。

### 固定拓扑优化初始区间和检查开销

折返用例在 16 等分求积节点上有有限代价，内部仍有零导数点。初始区间非正则或未判定时返回 INVALID，不进入迭代；其中未判定不等于已证明不可行。正则且明确超限的初值仍可优化。每个接受点均检查全段，评审探针的 10 段 100 步约 295 ms，不能据此承诺实时性。Armijo 接受点的目标单调下降，按是否优于此前可行目标过滤几乎无法减少检查。若后续需要降耗，须同时验证最后接受点诊断和最优可行点保留语义。

### 固定几何时序的输入与离散化边界

- 009 固定拓扑实验对 data1、data3、data6、data7 重跑几何求解，四例均在 100 步预算后仍有明确转角超限。保留失败区间，不进入时序。减速无法消除几何超限。十组合成输入验证通过不代表真实数据具备可交付解。
- 几何检查记录的转角见证是实点值。时序若使用更严的转角限值，仅与见证比较可能漏判，现按时序硬限重新做区间检查。多项式用细分区间的曲率和空间转角导数上界限速，可能保守。达到最大深度仍无法证明正则性时拒绝。未约束加速度跳变或 jerk，后续改变运动控制模型须重新验证。
- 既有 0.164265 s 内转角变化 0.375837 rad 的反例现已加入独立故障注入。即使角速度列全零，区间平均速率仍超限。保留速率字段和相邻角差两项检查。样本碰撞复验仅覆盖离散位姿。

### 无原弧元数据的毫米短腿须核对选中段长

009 对照中，8 mm 往返直线不带原弧元数据。固定共享位姿时每段峰值仍为 0.04 m/s、用时 0.4 s。开放位姿后几何目标倾向缩短路径，共享点移至约 5.8293 mm，每段峰值约 0.034145 m/s、用时约 0.341446 s。两组均符合实际选中弧长的对称三角速度公式。比较拓扑时长时同时记录优化前后弧长、换挡位姿及速度约束，不能仅凭原始行程判断限速是否保守。若物理任务要求保持原行程，需在几何层固定对应边界。

### 静态扫掠、几何修复和候选比较的边界

- 010 实验中，data1 每片 12 等分修复后仍在片内 z≈0.79317 返回 0.47929 rad 超限见证。单纯增加迭代没有解决。改用每片 32 等分构造修复残差后四份输入均有可交付候选。有限网格用于搜索，最终仍以独立区间检查为准。
- 外圆与 ESDF 用于搜索。车身扫掠按车辆矩形和完整占据格计算，给出的正值是最坏已证明下界。data3 开启删段时约 4.89e-5 m，不等于最近实测距离，不能当作定位、地图或车辆外形误差预算。仅处理静态栅格，未验证动态障碍和实车能力。
- 输入片宽和弧长可能不同。明确参数跨度 2 m、实际行程 3 m 的直线曾被误判长度退化。现按单侧观测估计输入行程，无观测时对初始曲线积分。优化点低于受保护最短段长时须重新核验原解。筛选、重接和求解均有预算，不保证找到全局最优拓扑。
- data1 删除原段 4 的候选在短速度区间复核中得到约 −3.000006 m/s²，超过 −3 m/s² 制动界。该候选被拒绝，未调整硬限。后续应区分极短区间数值抵消与实际超限。data6 开启删段后总时间略增，这是换挡优先和允许退化门共同作用的结果。
- 真实回放统一假设换挡可与打轮并行，不能推广到仅允许保持角的执行器。多候选评估在本机可达数秒，尤其是多项式弧长反演、区间复验和多候选联合求解。目前按离线实验使用。

### 空间候选生产入口与性能边界

- 生产验收的启用打轮组只是仿真假设。旧请求里没有完整的停车打轮能力、原弧或保护字段。缺省执行器限值来自 VehicleParams。原弧须由调用方显式提供并通过观测校验，不能靠普通多项式的微小拟合误差抵扣满舵超限。显式段以 Path 去重与补点后的边为单位，必须逐边核对方向。
- 正式候选使用工厂构造的两行外圆，独立拓扑基线保留四行。外圆行数影响搜索代价，不替代矩形扫掠。正下界只覆盖已给出的静态占据格和车辆形状，不覆盖地图误差、动态障碍或实车跟踪误差。
- 本机开发回放可耗时数秒。5 次测量的最近秩 P95 等于本轮最大值，缺少目标硬件与时延门，不能据此承诺实时性能。上线与默认路由切换应另行决策。
- 旧 MINCO_THETA_S 的 data1 在两个 Release 可执行程序中各自稳定，但输出长度相差约 0.01034 m。两边均为 FRFR，均因时间戳未严格递增而未过独立门。已保留两个版本的原始样本和独立结论。不同链接产物的数值路径可能有影响，尚未证实根因。该差异不能作为放宽新候选一致性检查的理由。

### 关闭时保留的核查项

- 旧 MINCO_THETA_S 的 data1 在正式程序中报告 10.768878965 m，诊断程序报告 10.758540875 m，差约 0.010338090 m。两份原生输出都是 FRFR，独立复验均在零基样本 91→92、117→118 发现时间戳未严格递增。已复现这一差异，尚未定位数值分歧根因。排查应保留两份输出、编译参数与链接产物，空间候选的双入口一致性要求保持不变。
- 正式时延验收前需先明确目标硬件、负载、计时范围和准入阈值，再扩大独立重复测量次数，预先规定分位数估计方法与不确定性报告。现有每例预热一次、计时五次的最近秩 P95 只是样本最大值，不能外推尾部时延。换挡与静止转向能否并行、执行器限值来源及实车跟踪能力仍需确认。
- 注释核查覆盖 src、test、bench、tool 内的 272 个 .h、.hpp 和 .cpp 文件。以独占行双斜杠注释为对象，制表符按 8 列展开，宽字符和全角字符计两列。post_processor.h 和 post_processor.cpp 整理后，两文件的超 70 列行、连续超三行块及行尾注释均为零。其余 202 个文件仍有 1992 行超宽、403 个超长块，本轮未批量改写。统计不含第三方、生成代码或字符串内的双斜杠。

<a id="ilqr-math-audit"></a>

### iLQR 原理核查发现的实现偏差（2026-12-19，旧版记录）

以下四项对应 `65948d2`，重构后的修正与复验见实测记录。

- **受限回推。** 纵向跃度钳制、前轮角加速度自由时，`SolveFreeExpanded` 需要压紧后的自由行，调用方传入满矩阵。普通和虚拟控制分支均需核对。独立二次模型得到的自由行反馈为 −0.5，解析值为 −2。
- **闭环前推。** 盒内前馈叠加反馈后可以越界，常规线搜索与增益复用均缺少逐控制拒绝条件。`control_amplitude` 只作记录。[隔离实验](iLQR_review.md)已验证即便临时修正自由行，仍有被接受的越限步。该证据只覆盖内层。
- **倒车初值。** 参考构建按无符号弧长反解前轮角，倒车弯段与有符号车速模型方向相反。[圆弧对照](iLQR.md#checks)已在 Release 独立复现。首点作为固定初态，初值符号还会影响边界条件。对实际数据的影响待测。
- **驻留重定时。** 设伸缩率 $b=dt/d\tau$。连续模型的新加速度为 $a/b^2-vb'/b^3$，旧版重定时只取第一项。非零速度和变化伸缩率并存时有偏差。尚未量化实际交付误差。

### iLQR 第一轮重构后的交付边界（2026-12-19，旧版记录）

- 旧版四项偏差均已修正。初始方向跨越 ±π 时按最近分支对齐打靶航向和缺陷。内部换向点不沿用跨方向差分产生的加速度与角速率。常规前推和增益复用统一先投影控制再积分。192 组内层首步探针越限由 76 组降至 0 组。
- 重定时对称斜坡的导数在中点取左右平均值，两端保留原状态。控制盒只约束求解网格。在交付样本上，data6 的加速度和前轮角速率差分峰值分别为 2.761 m/s³ 和 1.585 rad/s²，data7 的加速度差分峰值为 1.803 m/s³。现有运动学残差门不覆盖这两项。
- 四例的前轮角和角速率峰值仍超过名义限值。运行状态有 AL 容差，低速点的前轮角检查有豁免，末点缺少幅值 AL。data6 末点前轮角 0.505318 rad，超过 0.47728 rad 的名义值约 5.87%。data1、data3、data7 是按跟踪权重提前跳过阶段二的降级候选，接缝和窗速诊断超阈。详见实测。
- data1 内层累计 225→534 次，求解中位数增加 48.3%。单例 P95 取 20 次测量的第 19 项，仅用于本机比较。合成高权重用例也表明控制投影可能明显增加达到给定精度所需的迭代数。

<a id="ilqr-delivery-clock"></a>

### iLQR 交付硬限与帕累托选型后的边界（2026-12-19）

- 首轮的四例控制超限已通过全状态幅值约束、规划转角预留、时间重建及硬门处理，详见独立验算。现阶段只证明离散时间戳上的控制与规定差分，未证明连续时间极值。data1、data3 转角速率接近 0.4 rad/s，data7 加速度接近 1 m/s²，数值余量不能作为实车工程裕度。
- 下游必须用交付的实际时间戳。重定时可改变初速，不能直接用于必须匹配已知实测初态的在线控制。原求解网格上的窗口速度与角速率仍单独记录。data1、data3、data7 以阶段一候选通过，接缝速度和驻留窗速度诊断未达标，不能推断为静止打轮。data6 进入阶段二。
- 四个真实输入的采样矩形最小间隙均比上轮小，最小约 0.0579 m。当前位置、朝向和采样碰撞检查均通过，仍缺连续扫掠及定位误差预算。data1、data7 分别增加约 0.835 m、0.224 m。四例已用于参数选择，端到端泛化和目标机时延需独立验证。

<a id="vc-seed"></a>

### VC 初值续解与复杂模型迁移边界（2026-12-19，历史对照）

- 开启 `solver.inner.use_virtual_control` 后，VC 只在初值求解中出现。初值阶段暂不使用地图，可能碰撞，必须以完整代价、原动力学和全部硬门重新求解。禁止把初值当作交付候选。此前记录的非零 VC 稳态残差属于旧链路。
- 初值最大单步偏差、从固定初态连续重放的最大偏差、交付时钟上的累计航向偏差是三个不同指标。真实重放不在打靶点重置。重定时后用梯形积分检查每个航向前缀，容差沿用终点航向上限。
- 实验仅覆盖现有七维车型。未知的车辆状态不能任意替代实测首点。压力实验保留了参考位姿中的航向。不同量纲的状态目前共享数值范数与标量权重。迁移需按模型定义状态误差、尺度、离散步进与雅可比，并更新依赖七维稀疏结构的回推内核和交付检查。
- 在已有可靠估计的 #771 上开 VC 增加约 35% 求解开销，机动段没有减少。初值差时的收益见压力测试及对照。短路径要注意修剪后网格收缩，关 VC 时的行为未改。

<a id="joint-vc"></a>

### 统一打靶与虚拟控制的适用边界（2026-12-19）

- 新实现从第一步使用完整代价。每个非零缺陷至多开放原方向上的一维剩余量，不能任意改变虚拟运动方向。参数按当前车型、状态单位与数据标定，不能把局部方向限制、最大对角项及保留比例直接外推到其他模型。
- 12 组初值包含调参输入，最困难一组仍然保留了代价中的目标航向。联合方案 12/12 交付，固定原始阻尼时航向拉平组 0/4，保留曲率标定但全步强制闭合时该组 3/4。结果说明阻尼、注入网格与有界自由度都需要对照，不能将全部收益归给 VC。
- 同机对照显示相对独立 VC 的计算开销降低。相对普通打靶，两批计时的快慢顺序有变化，默认保持关闭。data3 略长、data7 略慢。非均匀交付时钟、换向点低速诊断和离散验证边界仍适用。详见实验报告。

<a id="refinement-limit"></a>

### iLQR 额外精修的近障与换向边界（2026-12-19）

- 旧精修只按成功、方向段数和长度择优。data7 上外圆侵入 5.5 mm 在原容差内，独立车身矩形和占据格复算却有 14.4 mm 重叠。新候选须通过[整格检查](iLQR.md#refinement)，仍以离散交付点为限。首遍沿用已有检查，拒绝精修不会增强首遍的几何保证。
- 统一参数复测中，data3 的矩形采样间隙由 11.24 cm 降至 3.19 cm。若将单侧窗口从 3.6 s 调至 3.4 s，四例最小采样间隙为 4.86 cm，data1 保留首遍解。未验证实车偏差与跨模型泛化。
- 额外精修保持首遍输出级别。三例阶段一的换向与驻留窗速度仍超过其诊断线。data7 重定时前接缝速度从 0.0673 增至 0.0915 m/s。控制幅值检查和平方积分下降均不能证明严格停稳。

<a id="theta-s-delivery"></a>

### MINCO_THETA_S 的避障采样和最终控制复验（2026-12-20）

- 主求解器将整段辛普森节点的加权位移按顺序累加，包含当前节点。段末遵循复合辛普森公式，内部值通常与节点时刻的积分不同。距离和格点差分梯度分别插值，也可能导致目标值的数值导数与传入求解器的梯度不同。见离散映射与反例。
- 使用 `1cbdf5d`、Release、两行外圆和 `data/minco_theta_s_config.json` 重放四组输入，主求解均报告收敛。最终样本最大绝对转角为 0.48105 至 0.51364 rad，均超过车辆限值 0.47728 rad。即使只统计正时间间隔，每例最大转角差分速率仍为 2.586 至 4.878 rad/s，高于 0.4 rad/s。data1 还含两对时间戳相等、航向及转角不同的相邻样本。以上量测与只统计 `delta_dot` 字段的历史记录口径不同。
- 旧单链在弧长重采样与展平前完成验收，未对最终时钟和转角序列作上述硬性复核。重切方向时复制边界点，低速改写按方向段独立执行，展平时保留两份样本。见[旧单链复现方法](../scenarios/minco_theta_s/README.md)。
- 同一版本分阶段回放，插桩与正式程序的最终八列样本逐点一致。按限值加 1e-8 的计数容差，四例最终 114 个转角超限点的车速绝对值均至少为 0.05 m/s。11 对正时间间隔上的转角差分速率超限均跨越方向段边界。data1 在方向重切后出现两对同时间同转角样本，分段打轮后同一时刻最大转角差为 0.72628 rad。上述定位仅适用于这四条输出，不能据此断定其他输入的段内速率一定合格。
- 2026-12-20 用同一 Release 导出器开关诊断，四例八列与改动前正式程序逐位相同。4 次预处理和 9 次主求解内层均达到预算，末梯度高于阈值。外层终点达标不能证明内层达到梯度阈值。data1 改写后仍有 3 对段内转角差分超限，重采样后消失。最终诊断只覆盖离散点，不能推断连续控制或扫掠安全。
- data6 原解析点保存展开角，重采样插值新建 `Pose` 时航向取主值。直接相减可产生 2π 的假误差。复算插值和配点时按最短角差，开关一致性仍对照原始字段。data7 速率最大点对 252→253 位移 0.586 mm，4.011 mm 对应 149→150。见逐例复算。

<a id="theta-s-discrete"></a>

### θ–s 离线离散模型的数值与交付边界（2026-12-20）

- 同点核验显示共用旧映射与原装配在固定变量上的梯度差很小，完整迭代仍会进入不同分支。data1 的 shared 消融组在接受 440 步后连续 20 次线搜索失败，恢复的预处理解有碰撞，已被原门拒绝。[固定向量反例](../test/minco_theta_s_model.t.cpp)中，含避障时旧模型给出下降方向，实际代价沿该方向增加。关闭避障后斜率分歧消失。不能将此处的失败推广成所有初值的结论。
- [地图](../src/spatial/esdf_map.cpp)对图外深度不超过 0.001 m 的点仅取投影值，越过该阈值才减去完整深度，切换处有跳变。格线、角点应按选定单元作单侧检查。新模型仅在 θ–s 实验分支对激活外圆求解析插值偏导，保留公共地图行为。固定归一化片内时刻的导数不能直接用于固定绝对时间的查询。
- exact 模式下四例原门均通过，独立验收仍为 0/4。合计 93 处转角超限、13 对正时间接缝速率越限，data1 保留两对同时间冲突。未验证连续物理极值、静态扫掠、实车打轮能力或目标机时延。原始配置与对照入口继续保留。
- data3 已有两项回退。四模式对照中，从 baseline 切换到 exact 后，最终位置误差由 34.997 mm 增至 36.009 mm，仍在 50 mm 门限内。跨段转角差分速率超限由 5 对增至 6 对，峰值由 2.586 增至 3.490 rad/s。后续行驶段验证应按同一离散模式对照逐例记录，区分既有接缝问题与新增回归。

<a id="theta-s-motion"></a>

### θ–s 固定方向片的零点与交付边界（2026-12-20）

- 低速点的原角速率罚会随速度尺度的十二次方衰减。v=0.01 m/s、r=a=0、α=0.01 rad/s²、L=3 m 时真实速率为 3 rad/s，原加权三次罚只有 6.91e−19。固定双零端直接在 u=1 递推会受相消影响。只在已声明且系数一致的边界恢复公共因子，近重根、非消奇异和区间预算耗尽均不得放行。
- 逐例复验的 exact 输入共有 127 个原片，固定边界下归一化组有 90 片通过。15 片含新变号且转向不可消，另有 22 片的固定边界已经超限。二者均需重新处理边界或拓扑。局部修复可能产生约 10 mm 的终点误差，不能直接拼接，独立通过的片段没有跨段时钟、连续扫掠或实车能力保证。
- 归一化试探仍有 24 次内层预算退出，且部分转角峰值距上限仅数微弧度。区间算术约束的是复原边界后的浮点多项式。额外见证点仅在当前内层固定，改变零点重数时不沿用原分支的导数。
- GCC 13.3 在扩充运动段测试后出现链接期优化内部错误（RTL ce1，try_forward_edges）。当时对新增两个实验实现及其测试翻译单元单独关闭 LTO，原有生产代码继续启用 IPO。升级编译器后应复跑完整链接、原轨迹逐位对照及运动片复验。
- **关闭时登记（评审建议补录，2026-12-20）**：内插零点由 80 步二分近似（误差 ~2⁻⁸⁰），公共因子余项检查要求精确为零，因此真实数据中"内插可消换向/相切"事件几乎总会判 UNRESOLVED 而非 removable——方向保守不会误放行，但换向连接器不得假设内插可消事件可走可消路径（本次 127 片的内插换向全部不可消，该路径未被真实数据暴露）。另：`theta_motion::Series` 的 `long double` 宽度是平台属性（本机 x86-64 GCC 为 80 位扩展精度），在退化为 64 位的平台上近重根判定带会收窄，移植时需复跑运动片复验。

<a id="theta-s-route"></a>

### 分块 θ–s 的运行与压力边界（2026-12-20）

- **单次求解的候选评分。** [编排器](../src/core/MINCO_THETA_S/theta_route.cpp#L291)只比较通过交付检查的候选，取 `3 × 方向段数 + 弦长(m) + 0.35 × 含停驻的时长(s)` 最小者，同分保留先通过者。少一个方向段相当于少 3 m，每节省一秒相当于少 0.35 m。这两个权重固定在代码中。跨配置的帕累托比较单列五个目标，但它的输入取决于每次求解选出的轨迹。修改内部权重后须重新生成候选、计时并复核前沿。
- **优化与交付的位置积分。** [优化器](../src/core/MINCO_THETA_S/theta_joint.cpp#L164)每片用 `2 × intervals` 个子区间，按两端航向均值累加带符号位移。[交付](../src/core/MINCO_THETA_S/theta_delivery.cpp#L454)按实际采样步用十点 Gauss 积分。固定 #2150 的运动片时，四例两种算法的终点位置相差 2.76～7.50 mm。[1 mm 配点门](../src/core/MINCO_THETA_S/theta_delivery.cpp#L202)只约束相邻交付点的梯形残差，累计误差仍须按[原始目标与交付末点](../src/core/MINCO_THETA_S/theta_delivery.cpp#L329)独立检查。调高 `penalty` 只改变目标权衡。排查终点偏差时宜先固定系数加密积分，再判断是否需要调整罚权。
- [正式配置](../data/minco_theta_s_config.json)假设车能停车打轮、打轮与 0.5 s 换挡并行，四例仿真通过。相同设置直接禁止停车打轮时四例在扫掠中均拒绝。更密的[保持角对照](../scenarios/minco_theta_s/route/hold.json)在同一四例上通过，尚未针对该能力单独定时选型。
- **待办 · 保持角独立选型。** 若确认车辆只能保持前轮角，固定 `resteer=false`，按实际换挡延迟独立扫参、筛选可行组并复核跟踪。每个入围组合每例预热一次，交错串行测量至少 20 次，报告逐例中位数和最近秩 P95，再按同一组质量与时延目标重算该能力组的非支配集。#2150 的 15.164 / 24.102 ms 是允许停车打轮时四例中位数之和与 P95 之和，不能外推到保持角组。
- 内层迭代预算与交付成功独立。四个选中解都达到 18 轮预算。目标 y 改变 1 cm 能使 data6 从四段变六段。该例主配置末段为 0.08 m，处于普通长段允许缩短到的搜索下界，终点误差 28.77 mm。小于 0.08 m 的短输入保留其自身下界。没有最短可控行程、控制周期和实车时延证据。
- 交付可出现 1.5 ms 的短间隔和前轮速率跳变。前轮角在部分圆弧达到物理限值。绘图日志直接比较几何窗曲率和 tanδ/L，未使用交付舍入容差，满舵时也会打印超限计数。四例最终 tanδ/L 高出上限最多约 7.5e−14 /m，几何窗还受折线弦长和插值影响。解析转角、差分和实际执行时钟须另行检查。相对未调参组，纵向跃度差分平方积分上升约 10%，data6 上升约 66%。
- 第一次平衡选型 #1236 在额外右偏 5 mm 跟踪的 data3 出现整格接触。10 ms 步端都未接触，线段中部实测分轴值 −0.259 mm。已补入独立的步间扫掠，在既有非支配候选中复核后选择 #2150。四条计划的细分证明均超过 5 mm，但跟踪实验最小保守下界约 2.70 mm。仿真不含执行器滞后、车辆几何和环境误差。详见闭环对照。
- GCC 13.3 将三个新实现跨文件链接优化时改变旧离散化实验主求解分支。所有预处理系数一致，data1 shared 从 440 步搜索退出变为 500 步预算退出。固定旧分片输入复算一致。仅对三个实现独立编译后原 16 份实验和 127 片运动证据逐字节恢复，该隔离仅用于当时的 GCC 13 构建。提交前恢复全局 LTO，当前代码在 GCC 13.3 上链接通过，四例正式轨迹不变。旧离散化实验仍可能改变求解分支。未证明具体哪条浮点指令产生首个差异。更换工具链要重做对照。
