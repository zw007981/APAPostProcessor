#pragma once

#include <Eigen/Core>
#include <vector>

#include "minco_xy_config.h"
#include "minco_xy_trajectory.h"

namespace apa_post_processor {
// 单时刻可行性约束的求值输入：平坦输出的 1~3 阶导数与所在 maneuver 的
// 方向签名（对应论文式 (1) 的扁平输出导数栈，σ⁽⁰⁾ 不参与任何约束）
struct MincoXyFeasibilitySample {
    // σ̇ (m/s)
    Eigen::Vector2d velocity{0.0, 0.0};
    // σ̈ (m/s²)
    Eigen::Vector2d acceleration{0.0, 0.0};
    // σ⁽³⁾ (m/s³)
    Eigen::Vector2d jerk{0.0, 0.0};
    // 运动方向签名 η：+1 前进、-1 倒车；有向运动曲率 κ 与 κ̇ 的符号来源
    double direction_sign{1.0};
};
// 单类约束的求值结果：约束值 G_d（≤0 为满足）与对 (σ̇,σ̈,σ⁽³⁾) 的
// 解析梯度
struct MincoXyConstraintValue {
    // 约束值 G_d
    double value{0.0};
    // ∂G_d/∂σ̇
    Eigen::Vector2d d_velocity{0.0, 0.0};
    // ∂G_d/∂σ̈
    Eigen::Vector2d d_acceleration{0.0, 0.0};
    // ∂G_d/∂σ⁽³⁾
    Eigen::Vector2d d_jerk{0.0, 0.0};
};
// 五类动力学可行性约束的求值集合（式 15–24 + 转向速率补充约束）
struct MincoXyConstraintValues {
    // 速度约束 G_v=σ̇ᵀσ̇-v_max²（式 15，梯度式 16）
    MincoXyConstraintValue velocity;
    // 纵向加速度约束 G_a_t=(σ̈ᵀσ̇)²/‖σ̇‖²-a_t,max²（式 17，梯度式 19/21）
    MincoXyConstraintValue tangential_accel;
    // 侧向加速度约束 G_a_n=(σ̈ᵀBσ̇)²/‖σ̇‖²-a_n,max²（式 18，梯度式 20/21）
    MincoXyConstraintValue normal_accel;
    // 曲率约束 G_κ=(σ̈ᵀBσ̇)²/‖σ̇‖⁶-κ_max²（式 22，梯度式 23/24）
    MincoXyConstraintValue curvature;
    // 转向速率约束 G_δ̇=δ̇²-δ̇_max²（论文缺失，本路径补充，见设计
    // 契约 2.6 节）
    MincoXyConstraintValue steer_rate;
    // 空间转向梯度约束（多项式形态，无奇异性）：L²v̄²N²-δ̇_max²(w³+L²ρ²)²，
    // N=μw−3ρν；等价于 |dδ/ds| ≤ δ̇_max/v̄（"转向梯度以蠕行速度可交付"），
    // 专攻比值形态在蠕行邻域条件数失效的转向尖峰；仅当
    // weight_steer_spatial_rate>0 时计入累加（默认关闭，关闭时逐位不变）
    MincoXyConstraintValue steer_spatial_rate;
};
// 有向运动曲率与转向速率的中间量及其解析梯度（供白盒对拍与诊断）：
// κ=ηρ/‖σ̇‖³、κ̇=η[σ⁽³⁾ᵀBσ̇/‖σ̇‖³-3ρ(σ̈ᵀσ̇)/‖σ̇‖⁵]、
// δ̇=Lκ̇/(1+(Lκ)²)，其中 ρ=σ̈ᵀBσ̇、B 为 90° 反对称阵；全部分母按 ε_g
// 正则化（ε_g→0 时退化为上式原形）
struct MincoXySteerRateTerms {
    // 有向运动曲率 κ（带运动方向签名 η）
    double curvature{0.0};
    // 曲率的实时间导数 κ̇
    double curvature_rate{0.0};
    // 前轮转角速率 δ̇
    double steer_rate{0.0};
    // ∂κ/∂σ̇
    Eigen::Vector2d curvature_d_velocity{0.0, 0.0};
    // ∂κ/∂σ̈
    Eigen::Vector2d curvature_d_acceleration{0.0, 0.0};
    // ∂κ̇/∂σ̇
    Eigen::Vector2d curvature_rate_d_velocity{0.0, 0.0};
    // ∂κ̇/∂σ̈
    Eigen::Vector2d curvature_rate_d_acceleration{0.0, 0.0};
    // ∂κ̇/∂σ⁽³⁾
    Eigen::Vector2d curvature_rate_d_jerk{0.0, 0.0};
};
// 沿轨迹聚合的可行性罚结果：代价为五类约束的加权 L1 罚对时间的梯形
// 积分之和（式 62/63），梯度为对多项式系数与段时长的式 (10)–(14) 链反传
struct MincoXyFeasibilityResult {
    // Σ_d w_d Σ_i Σ_j (δT_i/λ)Σ_k ω̄_k L1(G_d)
    double cost{0.0};
    // 对系数与段时长的解析梯度（显式与链式两部分已合并）
    MincoXyCoefficientGradients gradients;
};
// 动力学可行性约束惩罚层：五类约束（速度/纵侧向加速度/曲率/转向速率）
// 的值与对 (σ̇,σ̈,σ⁽³⁾) 的解析梯度，以及沿轨迹的 L1 罚梯形积分聚合与
// 式 (10)–(14) 梯度链反传。含 ‖σ̇‖ 负次幂的分母统一由 w=‖σ̇‖²+ε_g
// 派生：默认 ε_g=0 与论文原式逐位一致，取正值后段内近零速区（融化
// 平衡态下预期出现）不产生 NaN/Inf——是否收紧按实测证据决定，取值后
// 值与解析梯度必须同一公式正则化。
// 本类只负责惩罚与梯度，不含任何采样网格以外的离散化假设；采样点集合
// 与梯度求值集合严格一致（discretize-then-differentiate）
class MincoXyFeasibilityPenalty {
   public:
    // 构造并校验配置：几何与极限参数必须为正有限值、五个权重非负有限、
    // 采样区间数不小于 1、ε_g 非负、a_0 为正；非法抛 std::invalid_argument
    explicit MincoXyFeasibilityPenalty(const MincoXyConfig& config);
    // 单时刻五类约束的值与解析梯度
    MincoXyConstraintValues evaluateSample(
        const MincoXyFeasibilitySample& sample) const;
    // 单时刻五类约束的**乘法形态**等价判据与其解析梯度（良态重构）：把
    // 比值形态整体乘上正则化平方速率的适当幂次，可行集逐点一致，而解析
    // 梯度不再含负幂次分母（`feasibility_penalty_form=1` 时由 accumulate
    // 消费）；`evaluateSample` 始终返回比值形态，诊断报告口径不随形态变化
    MincoXyConstraintValues evaluateSampleMultiplicative(
        const MincoXyFeasibilitySample& sample) const;
    // 单时刻有向曲率/转向速率中间量及其解析梯度（白盒对拍与诊断用）
    MincoXySteerRateTerms evaluateSteerRateTerms(
        const MincoXyFeasibilitySample& sample) const;
    // 沿轨迹按式 (62) 的梯形积分聚合五类 L1 罚（式 63），并把梯度经
    // 式 (10)–(14) 链反传到多项式系数与段时长
    MincoXyFeasibilityResult accumulate(
        const MincoXyTrajectory& trajectory) const;
    // L1 罚（式 63）：非负、C² 连续、大违反区梯度趋常数。本路径全部
    // 可行性罚的唯一实现点（含后继罚项的复用），分界点 boundary=a_0
    static double L1Penalty(double violation, double boundary);
    // L1 罚的一阶导（式 63 的分段解析导数）
    static double L1PenaltyDerivative(double violation, double boundary);
    // 由配置派生的曲率上限 κ_max=tan(δ_max)/L（与 VehicleParams::max_kappa
    // 同口径），供交付门与诊断复用
    double maxCurvature() const;
    // 当前配置（只读）
    const MincoXyConfig& config() const;

   protected:
    // 单时刻求值的共享中间量：把正则化平方速率、三个旋转向量与
    // ρ/μ/ν 一次算清，供五类约束与转向速率中间量共用——可行性的
    // 采样热路径上每个节点都会同时走这两处，重复求值无意义
    struct SampleIntermediates {
        // 正则化后的平方速率 w=σ̇ᵀσ̇+ε_g
        double speed_squared{0.0};
        // w 的平方根（与 w 组合出各次幂）
        double root_speed_squared{0.0};
        // Bu（σ̇ 的 90° 旋转）
        Eigen::Vector2d rotated_velocity{0.0, 0.0};
        // Bᵀσ̈（σ̈ 的 90° 反向旋转）
        Eigen::Vector2d rotated_acceleration{0.0, 0.0};
        // Bᵀσ⁽³⁾（σ⁽³⁾ 的 90° 反向旋转）
        Eigen::Vector2d rotated_jerk{0.0, 0.0};
        // ρ=σ̈ᵀBσ̇（有向曲率量的分子）
        double rho{0.0};
        // μ=σ⁽³⁾ᵀBσ̇（κ̇ 分子的第一项）
        double mu{0.0};
        // ν=σ̈ᵀσ̇（纵向加速度分子，亦参与 κ̇）
        double nu{0.0};
    };
    // 空间转向梯度约束（多项式形态，无 1/w 奇异）：dδ/ds=L·N/D，
    // N=μw−3ρν、D=w³+L²ρ²；约束 |dδ/ds|≤δ̇_max/v̄（蠕行邻域可交付的物理
    // 含义）两侧同乘正量得 L²v̄²N² ≤ δ̇_max²D²。两个形态路径共用同一实现
    MincoXyConstraintValue evaluateSteerSpatialRate(
        const MincoXyFeasibilitySample& sample,
        const SampleIntermediates& intermediates) const;
    // 求值共享中间量（不含方向签名校验，由调用方先校验）
    SampleIntermediates buildIntermediates(
        const MincoXyFeasibilitySample& sample) const;
    // 由共享中间量装配 κ/κ̇/δ̇ 与解析梯度（调用方已校验方向签名）
    MincoXySteerRateTerms steerRateTerms(
        const MincoXyFeasibilitySample& sample,
        const SampleIntermediates& intermediates) const;
    // 正则化后的平方速率 w=σ̇ᵀσ̇+ε_g（全程非负，ε_g>0 时严格为正）；
    // κ/κ̇ 等含负次幂的分母一律由它派生，避免段内近零速处分母奇异
    double regularizedSpeedSquared(const Eigen::Vector2d& velocity) const;

   protected:
    // 配置副本（构造期已完成全部校验）
    MincoXyConfig config_;
    // 派生曲率上限 κ_max (1/m)
    double max_curvature_{0.0};
};
}  // namespace apa_post_processor
