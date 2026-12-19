#pragma once

#include <Eigen/Core>
#include <vector>

#include "../MINCO_THETA_S/block_tridiagonal_solver.h"

namespace apa_post_processor {
// 单片多项式系数矩阵的列式布局：6 行（5 阶多项式的 6 个归一化系数）、
// 列数为该 maneuver 的片数 M_i。x/y 两个分量各持一份同形矩阵，装配时
// 拼接为 6×2M_i 的右端项并按同一份 K(T) 分解联合求解
using MincoXyCoeffMatrix = Eigen::Matrix<double, 6, Eigen::Dynamic>;
// 首末蠕行边界条件（设计契约 2.4 节）：位置取 Path 首/末点、航向取该点
// 航向，速度按 σ̇=η·v̄·u(θ)、σ̈=0 合成——首末停车态一律按蠕行机制表达，
// 不读取 Path 点自带的速度字段，也不用 1e-5 兜底
struct MincoXyBoundaryCondition {
    // 边界位置 (m)
    Eigen::Vector2d position{0.0, 0.0};
    // 边界航向角 θ (rad)
    double heading{0.0};
    // 运动方向签名 η：+1 前进、-1 倒车
    double direction_sign{1.0};
};
// 换挡点（设计契约 2.3 节）：位置 p^g 与换挡前速度方向角 θ^g，换挡前
// 速度 v^g=v̄·u(θ^g)（即前侧 maneuver 的末速度，后侧 maneuver 的首速度
// 为 -v^g，跳变条件 σ_i⁽¹⁾(T_i)=-σ_{i+1}⁽¹⁾(0)=v^g）。θ^g 是优化变量，
// 极坐标参数化把 ‖v^g‖=v̄ 写成定义域结构而非外加约束
struct MincoXyGearPoint {
    // 换挡位置 p^g (m)
    Eigen::Vector2d position{0.0, 0.0};
    // 换挡前速度方向角 θ^g (rad)
    double heading{0.0};
    // cusp 处目标有向运动曲率 κ* (1/m)：换挡边界加速度由它派生——
    // a^g=κ*·v̄²·u⊥(θ^g)（u⊥ 为 θ^g 的左法向），使多项式在换挡点的
    // κ(cusp)=η(a^g×v^g)/v̄³=κ* 严格成立（两侧 η 与 σ̇ 同时反号，κ 连续
    // 穿过换挡点）；取 0 时 a^g=0，即旧的钉零行为。取值由分段器按前端
    // 路径实测几何曲率给出并封顶 ±κ_max——贴限泊车场景下钉零会把转弯
    // 需求挤出换挡点并放大峰值（挤出效应）
    double cusp_curvature{0.0};
};
// 单个 maneuver（换挡打断得到的宏观段）的片结构与时序
struct MincoXyManeuverInput {
    // 片数 M_i（>=1）
    int num_pieces{1};
    // 段总时长 T_i (s)，片时长 δT_i=T_i/M_i
    double duration{0.0};
    // 内部路径点 q_i（M_i-1 个，世界系 x-y）
    std::vector<Eigen::Vector2d> waypoints;
    // 运动方向签名 η：+1 前进、-1 倒车（换挡必然反向，故相邻段相反）
    double direction_sign{1.0};
};
// 代价对多项式系数与段时长的梯度载体：x/y 各一份逐 maneuver 的 6×M_i
// 矩阵，外加逐 maneuver 的段时长偏导。jerk 项与各罚项共用该布局，
// 装配方按 maneuver 逐项累加后再统一走伴随反传
struct MincoXyCoefficientGradients {
    // ∂J/∂c 的 x 分量（第 i 个元素对应第 i 个 maneuver）
    std::vector<MincoXyCoeffMatrix> x;
    // ∂J/∂c 的 y 分量
    std::vector<MincoXyCoeffMatrix> y;
    // ∂J/∂T_i：段时长偏导（仅该项自身贡献的显式部分）
    std::vector<double> durations;
};
// jerk 能量的闭式代价与解析梯度（式 6/7 的归一化时间基口径：每片
// ∫‖σ⁽³⁾‖²dt=Q(c)/δT⁵，Q 为归一化系数的解析二次型）
struct MincoXyJerkTerms {
    // jerk 能量积分之和 Σ_i Σ_j ∫₀^{δT_i}‖σ⁽³⁾‖²dt
    double cost{0.0};
    // 对系数与段时长的解析梯度
    MincoXyCoefficientGradients gradients;
};
// 伴随反传结果（式 70/71）：给定 ∂J/∂c，返回代价对决策变量
// (q,p^g,v^g,a^g) 的偏导与段时长的隐式分量（经系数 c(T) 的那一部分；
// 显式部分由各项在装配时各自累加）
struct MincoXyAdjointGradients {
    // ∂J/∂q_i：第 i 个元素为该 maneuver 的 M_i-1 个内部路径点梯度
    std::vector<std::vector<Eigen::Vector2d>> waypoints;
    // ∂J/∂T_i：仅含经系数 c(T) 的隐式部分
    std::vector<double> durations;
    // ∂J/∂p_i^g：n-1 个换挡位置梯度
    std::vector<Eigen::Vector2d> gear_positions;
    // ∂J/∂v_i^g：n-1 个换挡速度梯度
    std::vector<Eigen::Vector2d> gear_velocities;
    // ∂J/∂a_i^g：n-1 个换挡边界加速度梯度（前侧末片行 5 + 后侧首片行 2，
    // 双侧同号——a^g 以同一值进入两侧右端项）
    std::vector<Eigen::Vector2d> gear_accelerations;
};
// MINCO_XY 轨迹表示层：多 maneuver 的 x-y 分片五次多项式。每个 maneuver
// 独立装配块三对角系统 M_i(T_i)c_i=b_i（复用 BlockTridiagonalSolver 的
// 6×6 块结构）并求解；换挡点与首末边界按蠕行机制消奇异（速度幅值恒为
// v̄、方向由 θ^g 或航向唯一确定）；换挡边界的二阶导数为两侧共享的自由
// 决策变量 a^g（式 66c 的钉零放松——贴限泊车场景下 κ(cusp)≡0 会把转弯
// 需求挤出换挡点并放大峰值，见设计与实测记录），首末边界的二阶导数仍
// 钉零（停车态）。本类只负责表示层：系数装配与按时刻求 0~5 阶导、jerk
// 闭式代价与式 6/7 梯度、式 70/71 伴随反传与式 72 极坐标梯度、式 73/75
// 时间双射
class MincoXyTrajectory {
   public:
    // 单片多项式系数个数（5 阶多项式）
    static constexpr int COEFFS_PER_PIECE = 6;
    // 构造：creep_speed 为蠕行速度 v̄ (m/s)，非正或非有限抛
    // std::invalid_argument
    explicit MincoXyTrajectory(double creep_speed);
    // 由决策变量构建全部 maneuver 的多项式系数。约束：maneuvers 非空；
    // gear_points 数量为 maneuver 数减一；逐 maneuver 的 waypoints 数量
    // 等于 num_pieces-1、时长为正有限值、方向签名为 ±1 且相邻相反；
    // 首末边界的方向签名与首/末 maneuver 一致。非法输入抛
    // std::invalid_argument；K(T_i) 奇异抛 std::runtime_error
    void setTrajectory(const MincoXyBoundaryCondition& start,
                       const MincoXyBoundaryCondition& end,
                       const std::vector<MincoXyGearPoint>& gear_points,
                       const std::vector<MincoXyManeuverInput>& maneuvers);
    // 求值全局时刻 t 处 σ 的 order 阶实时间导数，返回 (x 分量, y 分量)。
    // t 允许在 [0,totalDuration] 端点处有数值级微小越界（内部截断），明显
    // 越界抛 std::out_of_range；order 超出 [0,5] 抛 std::invalid_argument
    Eigen::Vector2d evaluate(double t, int order) const;
    // 求值指定片内局部时刻处的 order 阶实时间导数；
    // 索引越界抛 std::out_of_range，未构建轨迹抛 std::logic_error；
    // local_time 数值级越界时截断到 [0,δT]（同 evaluate 的容差语义）
    Eigen::Vector2d evaluatePiece(int maneuver_index, int piece_index,
                                  double local_time, int order) const;
    // maneuver 数量；未调用 setTrajectory 时为 0
    int numManeuvers() const;
    // 第 i 个 maneuver 的片数 M_i；越界抛 std::out_of_range
    int numPieces(int maneuver_index) const;
    // 第 i 个 maneuver 的段时长 T_i (s)；越界抛 std::out_of_range
    double maneuverDuration(int maneuver_index) const;
    // 第 i 个 maneuver 的片时长 δT_i=T_i/M_i (s)；越界抛 std::out_of_range
    double pieceDuration(int maneuver_index) const;
    // 第 i 个 maneuver 的全局起始时刻；越界抛 std::out_of_range
    double maneuverStartTime(int maneuver_index) const;
    // 整条轨迹总时长 T_s=ΣT_i
    double totalDuration() const;
    // 第 i 个 maneuver 的运动方向签名 η；越界抛 std::out_of_range
    double directionSign(int maneuver_index) const;
    // 第 i 个 maneuver 的归一化系数（6×M_i，x 分量）；越界抛
    // std::out_of_range
    const MincoXyCoeffMatrix& coeffsX(int maneuver_index) const;
    // 第 i 个 maneuver 的归一化系数（6×M_i，y 分量）；越界抛
    // std::out_of_range
    const MincoXyCoeffMatrix& coeffsY(int maneuver_index) const;
    // 蠕行速度 v̄ (m/s)
    double creepSpeed() const;
    // jerk 能量闭式代价与式 6/7 解析梯度；未构建轨迹抛 std::logic_error
    MincoXyJerkTerms jerkTerms() const;
    // 式 70/71 伴随反传：给定 ∂J/∂c 的 x/y 分量（逐 maneuver 的 6×M_i
    // 矩阵），返回对 (q,p^g,v^g) 的偏导与 ∂J/∂T 的隐式分量。数量或形状与
    // 轨迹不符抛 std::invalid_argument，未构建轨迹抛 std::logic_error
    MincoXyAdjointGradients propagateAdjoint(
        const std::vector<MincoXyCoeffMatrix>& gradient_x,
        const std::vector<MincoXyCoeffMatrix>& gradient_y) const;
    // 归一化时刻 τ∈[0,1] 处 order 阶实时间导数的基函数行（含 1/T^order
    // 缩放）。纯函数、不触碰内部状态，公开供罚项装配对多项式的系数梯度
    // 复用，避免下游重复实现同一公式
    static Eigen::Matrix<double, 1, COEFFS_PER_PIECE> DerivativeBasisRow(
        double tau_norm, int order, double duration);
    // 式 72：把 ∂J/∂v^g 转到换挡方向角 θ^g 的偏导，
    // ∂J/∂θ^g=(-v̄sinθ^g, v̄cosθ^g)·∂J/∂v^g
    static double GearAngleGradient(double creep_speed, double gear_heading,
                                    const Eigen::Vector2d& velocity_gradient);
    // θ^g 的完整链式梯度：式 72 极坐标速度项 + 派生边界加速度项——
    // a^g=κ*·v̄²·u⊥(θ^g) 随 θ^g 旋转，∂a^g/∂θ^g=−κ*·v̄²·u(θ^g)
    // （u⊥ 对 θ 的导数为 −u）
    static double GearAngleGradientComposed(
        double creep_speed, double gear_heading, double cusp_curvature,
        const Eigen::Vector2d& velocity_gradient,
        const Eigen::Vector2d& accel_gradient);
    // 虚拟时间双射 T=T(τ)（式 73，与 θ-s 路径共用同一份映射实现）
    static double TauToDuration(double tau);
    // 双射逆映射 τ=τ(T)，要求 T>0，否则抛 std::invalid_argument
    static double DurationToTau(double duration);
    // dT/dτ 解析导数
    static double TauToDurationDerivative(double tau);
    // dτ/dT 解析导数，要求 T>0，否则抛 std::invalid_argument
    static double DurationToTauDerivative(double duration);

   protected:
    // 蠕行交界面的位置-速度-加速度三元组（速度幅值恒为 v̄、方向按首末
    // 边界或换挡点唯一确定；首末边界加速度钉零，换挡边界加速度由 cusp
    // 目标曲率 κ* 派生）
    struct CreepState {
        // 交界面位置 (m)
        Eigen::Vector2d position{0.0, 0.0};
        // 交界面速度 (m/s)
        Eigen::Vector2d velocity{0.0, 0.0};
        // 交界面加速度 (m/s²)：首末边界恒为零向量；换挡边界取
        // κ*·v̄²·u⊥(θ^g)
        Eigen::Vector2d acceleration{0.0, 0.0};
    };
    // 装配 K(T) 的下/主/上三条块对角线（输出参数先清空再填充）
    static void AssembleK(const std::vector<double>& piece_durations,
                          std::vector<BlockTridiagonalSolver::Block>& lower,
                          std::vector<BlockTridiagonalSolver::Block>& diagonal,
                          std::vector<BlockTridiagonalSolver::Block>& upper);
    // 装配单个 maneuver 的合并右端项（6×2M_i：左半 x、右半 y）。首端
    // PVA、M-1 个内部路径点位置、末端 PVA 按块行布局填入
    static void AssembleRhs(const CreepState& start, const CreepState& end,
                            const std::vector<Eigen::Vector2d>& waypoints,
                            MincoXyCoeffMatrix* rhs_merged);
    // 首末蠕行边界 → 交界面三元组：位置取边界位置，速度取
    // η·v̄·u(θ)，加速度取零向量
    CreepState BoundaryCreepState(
        const MincoXyBoundaryCondition& boundary) const;
    // 换挡点 → 交界面三元组：side 取 +1 得换挡前速度 v^g=v̄·u(θ^g)，
    // 取 -1 得换挡后速度 -v^g；位置取换挡位置、加速度由 cusp 目标曲率
    // 派生（a^g=κ*·v̄²·u⊥(θ^g)，κ*=0 即旧钉零行为）
    CreepState GearCreepState(const MincoXyGearPoint& gear, double side) const;
    // 校验 maneuver 索引并返回其下标，越界抛 std::out_of_range
    std::size_t ManeuverIndex(int maneuver_index) const;
    // 校验已构建轨迹且求导阶数在 [0,5] 内
    void checkEvaluable(int order) const;
    // 定位全局时刻 t 所属 maneuver 索引；明显越界抛 std::out_of_range
    int locateManeuver(double t) const;

   protected:
    // 蠕行速度 v̄ (m/s)
    double creep_speed_{0.0};
    // 逐 maneuver 的段时长 T_i
    std::vector<double> durations_;
    // 逐 maneuver 的片数 M_i
    std::vector<int> num_pieces_;
    // 逐 maneuver 的运动方向签名 η
    std::vector<double> direction_signs_;
    // n+1 个累计时刻（首元素恒为 0），供按全局时刻定位 maneuver
    std::vector<double> cumulative_durations_;
    // 逐 maneuver 的 x 分量归一化系数（6×M_i）
    std::vector<MincoXyCoeffMatrix> coeffs_x_;
    // 逐 maneuver 的 y 分量归一化系数（6×M_i）
    std::vector<MincoXyCoeffMatrix> coeffs_y_;
    // 逐 maneuver 保留的 K(T_i) 块 LU 分解，供伴随反传复用
    std::vector<BlockTridiagonalSolver> solvers_;
    // K(T) 装配的中间块：置为成员以跨 maneuver、跨 setTrajectory 调用
    // 复用堆容量，每次装配前清空重填，不携带跨调用状态
    std::vector<BlockTridiagonalSolver::Block> k_lower_;
    // 同上：主对角块
    std::vector<BlockTridiagonalSolver::Block> k_diagonal_;
    // 同上：上对角块
    std::vector<BlockTridiagonalSolver::Block> k_upper_;
    // 单个 maneuver 的合并右端项缓冲（6×2M_i），同样跨调用复用堆容量
    MincoXyCoeffMatrix rhs_merged_;
};
}  // namespace apa_post_processor
