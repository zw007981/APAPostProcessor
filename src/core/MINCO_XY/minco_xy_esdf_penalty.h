#pragma once

#include <Eigen/Core>
#include <vector>

#include "../../spatial/esdf_map.h"
#include "../../vehicle/vehicle_footprint_model.h"
#include "minco_xy_config.h"
#include "minco_xy_penalty_chain.h"
#include "minco_xy_trajectory.h"

namespace apa_post_processor {
// 单约束点的 ESDF 双标准罚求值结果：全部外圆的混合罚值与对 (σ,σ̇) 的
// 解析梯度（位置与速度是平坦输出中唯一进入碰撞几何的两个量）
struct MincoXyEsdfPointCost {
    // Σ_e [w_safe·Φ(C_safe,e)+w_comf·Φ(C_comf,e)]，Φ(C)=max(0,C)³
    double cost{0.0};
    // ∂cost/∂σ（Σ_e 的反传：-Σ_e factor_e·∇D(c_e)）
    Eigen::Vector2d d_position{0.0, 0.0};
    // ∂cost/∂σ̇（-Σ_e factor_e·F(l_e)∇D(c_e)，F 为论文式 (31) 辅助雅可比）
    Eigen::Vector2d d_velocity{0.0, 0.0};
};
// 沿轨迹聚合的 ESDF 罚结果：与可行性罚同布局（同一组采样节点、同一
// 系数/段时长梯度载体），便于求解器按 maneuver 逐项累加后统一反传
struct MincoXyEsdfResult {
    // 混合罚值按式 (62) 梯形积分之和
    double cost{0.0};
    // 对多项式系数与段时长的解析梯度
    MincoXyCoefficientGradients gradients;
};
// 单约束点的双标准约束值：全部外圆中 C_safe 与 C_comf 的最大值（正值
// 表示该标准被违反，量纲为侵入深度）。违反定位诊断与交付门复检共用
// 同一几何口径，避免在罚层之外重复实现圆心公式
struct MincoXyEsdfMarginViolation {
    // max_e(r_e+margin_safe-D(c_e))
    double safe{0.0};
    // max_e(r_e+margin_comf-D(c_e))
    double comfort{0.0};
};
// ESDF 双重安全惩罚层：复用 `ESDFMap`/`VehicleFootprintModel` 外圆集合与
// 既有路径同一碰撞模型（safe + comfort 双标准），对单约束点 (σ,σ̇) 求混合
// 罚值与解析梯度，并沿轨迹按式 (62) 梯形积分聚合、经式 (10)–(14) 反传到
// (c,T)。外圆圆心由平坦输出解析给出 c_e=σ+l_x·v̂+l_y·Bv̂（v̂=ησ̇/‖σ̇‖ 为
// 车头方向单位向量、B 为 90° 反对称阵、η 为 maneuver 方向签名）——与论文
// 式 (25)(26) 同一形式，仅把"顶点"换成"圆心"，无需显式航向状态量。
// 梯度链与论文式 (31) 同构、把走廊法向换成 ESDF 梯度：
// ∂C/∂σ=-∇D(c_e)、∂C/∂σ̇=-F(l_e)∇D(c_e)。图外查询沿用 `ESDFMap` 的实心
// 障碍契约（穿透深度线性增长、恢复梯度恒指向图内）。
class MincoXyEsdfPenalty {
   public:
    // 构造时提取外圆集合（车身局部圆心与半径）并校验配置与几何前提：
    // 0<=margin_safe<margin_comf、两权重非负有限、外圆集合非空、半径为正
    // 有限值；非法抛 std::invalid_argument
    MincoXyEsdfPenalty(const ESDFMap& esdf_map,
                       const VehicleFootprintModel& footprint_model,
                       const MincoXyConfig& config);
    // 单约束点求值：σ=position、σ̇=velocity、η=direction_sign（±1）。
    // 位置与速度必须为有限值、速度必须严格非零（蠕行机制保证边界速度
    // 不低于蠕行速度，零速下车头方向未定义），否则抛 std::invalid_argument
    MincoXyEsdfPointCost evaluatePoint(const Eigen::Vector2d& position,
                                       const Eigen::Vector2d& velocity,
                                       double direction_sign) const;
    // 单约束点的双标准约束值（罚值/梯度之外的独立出口）：供违反定位
    // 诊断与稠密安全复检复用同一圆心公式与同一 margin 口径
    MincoXyEsdfMarginViolation evaluateMarginViolation(
        const Eigen::Vector2d& position, const Eigen::Vector2d& velocity,
        double direction_sign) const;
    // 沿轨迹聚合双标准罚：采样节点（λ 与 τ 网格）与可行性罚完全相同，
    // 代价与梯度共用同一组采样点（discretize-then-differentiate）
    MincoXyEsdfResult accumulate(const MincoXyTrajectory& trajectory) const;
    // 当前配置（只读）
    const MincoXyConfig& config() const;
    // 外圆数量（诊断与配置核对用）
    int circleCount() const;
    // 外圆半径 r_outer (m)
    double circleRadius() const;

   protected:
    // 约束点入口的公共校验（点求值、违反定位两个出口共用）：位置与速度
    // 有限、方向签名为 ±1、速率严格为正；非法抛 std::invalid_argument
    static void CheckPointInput(const Eigen::Vector2d& position,
                                const Eigen::Vector2d& velocity,
                                double direction_sign);
    // 单个外圆的世界系圆心：车身局部圆心按车头方向单位向量旋转后平移到
    // σ 上（c_e=σ+l_x v̂+l_y Bv̂）。罚值累加与违反定位共用同一实现
    static Eigen::Vector2d CircleCenter(const Eigen::Vector2d& local_center,
                                        const Eigen::Vector2d& position,
                                        const Eigen::Vector2d& heading);
    // 单个外圆的双标准违约深度：C=r_outer+margin−D(c_e)，正值表示被违反。
    // 罚值/梯度累加与违反定位两个出口共用同一公式（两处各写一遍会漂移）
    static MincoXyEsdfMarginViolation MarginViolation(
        double circle_radius, double distance, const MincoXyConfig& config);
    // 单个外圆的罚值与梯度累加。heading=ησ̇/‖σ̇‖（车头方向单位向量）、
    // speed=‖σ̇‖ 由调用方一次算好后传入（同一约束点的全部外圆共用）
    void accumulateCircle(const Eigen::Vector2d& local_center,
                          const Eigen::Vector2d& position,
                          const Eigen::Vector2d& heading, double speed,
                          double direction_sign,
                          MincoXyEsdfPointCost* result) const;
    // 论文式 (31) 的辅助雅可比 F(l)（等价展开式、分母布局）：
    // F(l)=(η/‖σ̇‖)(I-v̂v̂ᵀ)(l_x I-l_y B)。F 不对称，必须按矩阵左乘作用于
    // ∇D(c_e)；非法输入（方向签名非 ±1、非有限值、速率非正）抛
    // std::invalid_argument（与点级入口同一口径，作为白盒入口的防御纵深）
    static Eigen::Matrix2d RotationJacobian(
        const Eigen::Vector2d& heading, double speed, double direction_sign,
        const Eigen::Vector2d& local_center);

   protected:
    // ESDF 地图（外部持有，本类只查询）
    const ESDFMap& esdf_map_;
    // 配置副本（构造期已完成全部校验）
    MincoXyConfig config_;
    // 外圆圆心的车身局部坐标（构造时一次性提取，求值时按车头方向解析旋转，
    // 与 NMPC/MINCO_THETA_S 使用同一套几何约定）
    std::vector<Eigen::Vector2d> circle_local_centers_;
    // 外圆半径 r_outer (m)
    double circle_radius_{0.0};
};
}  // namespace apa_post_processor
