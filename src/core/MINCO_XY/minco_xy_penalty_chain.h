#pragma once

#include <Eigen/Core>
#include <array>

#include "minco_xy_trajectory.h"

namespace apa_post_processor {
// 单个采样节点上 σ 的 0~3 阶导数（d=0 为位置 σ 本身）；未参与某次罚的阶
// 保持零向量（如可行性罚不含位置项、ESDF 罚不含二阶及以上导数）
using MincoXyNodeDerivatives = std::array<Eigen::Vector2d, 4>;
// 把单个采样节点的罚值与其对 σ 的 0~3 阶导数梯度反传到多项式系数与
// 段时长梯度（设计契约式 (10)–(14) 的归一化时间基口径），供各罚项共用，
// 全仓唯一实现点。参数语义：
// - node_scale：该节点的时间积分系数 = 梯形权重 ω̄×δT/λ×该次罚的常数权重；
//   代价本身由调用方按同一 node_scale 累加，保证采样点集合与梯度求值
//   集合严格一致（discretize-then-differentiate 红线）
// - node_cost：该节点的罚值（未乘 node_scale）
// - piece/tau_norm：片下标与归一化时刻 τ∈[0,1]（差分模板与代价同点）
// - sigma_derivatives/d_sigma：按阶索引的 σ⁽ᵈ⁾ 与 ∂G/∂σ⁽ᵈ⁾（精确零的阶跳过）
// - duration_gradient：累加该 maneuver 的段时长偏导（含显式项与补偿项）
void AccumulateMincoXyNodePenaltyGradients(
    double node_scale, double node_cost, int piece, double tau_norm,
    double piece_duration, double maneuver_duration,
    const MincoXyNodeDerivatives& sigma_derivatives,
    const MincoXyNodeDerivatives& d_sigma, MincoXyCoeffMatrix* gradient_x,
    MincoXyCoeffMatrix* gradient_y, double* duration_gradient);
}  // namespace apa_post_processor
