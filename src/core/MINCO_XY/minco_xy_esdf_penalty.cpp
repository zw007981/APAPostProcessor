#include "minco_xy_esdf_penalty.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "../NMPC/vehicle_circle_geometry.h"

namespace apa_post_processor {
MincoXyEsdfPenalty::MincoXyEsdfPenalty(
    const ESDFMap& esdf_map, const VehicleFootprintModel& footprint_model,
    const MincoXyConfig& config)
    : esdf_map_(esdf_map),
      config_(config),
      circle_local_centers_(vehicle_circle_geometry::ExtractLocalCircleCenters(
          footprint_model, CircleType::OUTER)),
      circle_radius_(footprint_model.getOuterRadius()) {
    // 配置校验的单一入口（含双 margin 相对关系与权重非负性）
    config_.validate();
    // 外圆集合与半径是本层几何链的结构前提，缺一不可
    if (circle_local_centers_.empty()) {
        throw std::invalid_argument("外圆集合不能为空");
    }
    if (!std::isfinite(circle_radius_) || circle_radius_ <= 0.0) {
        throw std::invalid_argument("外圆半径必须为正有限值");
    }
}

MincoXyEsdfPointCost MincoXyEsdfPenalty::evaluatePoint(
    const Eigen::Vector2d& position, const Eigen::Vector2d& velocity,
    double direction_sign) const {
    MincoXyEsdfPenalty::CheckPointInput(position, velocity, direction_sign);
    const double speed = velocity.norm();
    // 车头方向单位向量 v̂=ησ̇/‖σ̇‖：同一约束点全部外圆共用，只算一次
    const Eigen::Vector2d heading = direction_sign * velocity / speed;
    MincoXyEsdfPointCost result;
    for (const Eigen::Vector2d& local_center : circle_local_centers_) {
        this->accumulateCircle(local_center, position, heading, speed,
                               direction_sign, &result);
    }
    return result;
}

MincoXyEsdfMarginViolation MincoXyEsdfPenalty::evaluateMarginViolation(
    const Eigen::Vector2d& position, const Eigen::Vector2d& velocity,
    double direction_sign) const {
    MincoXyEsdfPenalty::CheckPointInput(position, velocity, direction_sign);
    const double speed = velocity.norm();
    const Eigen::Vector2d heading = direction_sign * velocity / speed;
    MincoXyEsdfMarginViolation violation;
    bool initialized = false;
    for (const Eigen::Vector2d& local_center : circle_local_centers_) {
        const Eigen::Vector2d center =
            MincoXyEsdfPenalty::CircleCenter(local_center, position, heading);
        const double dist = esdf_map_.getDist(center.x(), center.y());
        const MincoXyEsdfMarginViolation circle_violation =
            MincoXyEsdfPenalty::MarginViolation(circle_radius_, dist, config_);
        if (!initialized) {
            violation = circle_violation;
            initialized = true;
            continue;
        }
        violation.safe = std::max(violation.safe, circle_violation.safe);
        violation.comfort =
            std::max(violation.comfort, circle_violation.comfort);
    }
    return violation;
}

MincoXyEsdfResult MincoXyEsdfPenalty::accumulate(
    const MincoXyTrajectory& trajectory) const {
    const int num_maneuvers = trajectory.numManeuvers();
    // 未构建轨迹属于调用方的逻辑错误：与轨迹层、可行性罚保持同一异常类型
    if (num_maneuvers == 0) {
        throw std::logic_error("MincoXyTrajectory 尚未构建轨迹");
    }
    const int lambda = config_.feasibility_sample_intervals;
    MincoXyEsdfResult result;
    result.gradients.x.resize(static_cast<std::size_t>(num_maneuvers));
    result.gradients.y.resize(static_cast<std::size_t>(num_maneuvers));
    result.gradients.durations.assign(static_cast<std::size_t>(num_maneuvers),
                                     0.0);
    for (int i = 0; i < num_maneuvers; ++i) {
        const std::size_t maneuver = static_cast<std::size_t>(i);
        const int num_pieces = trajectory.numPieces(i);
        result.gradients.x[maneuver] = MincoXyCoeffMatrix::Zero(
            MincoXyTrajectory::COEFFS_PER_PIECE, num_pieces);
        result.gradients.y[maneuver] = MincoXyCoeffMatrix::Zero(
            MincoXyTrajectory::COEFFS_PER_PIECE, num_pieces);
        const double duration = trajectory.maneuverDuration(i);
        const double piece_duration = trajectory.pieceDuration(i);
        const double direction_sign = trajectory.directionSign(i);
        // 式 62 的时间积分系数：δT/λ（每节点，与可行性罚同一节点网格）
        const double weight_scale = piece_duration / lambda;
        for (int piece = 0; piece < num_pieces; ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                const double trapezoid = (k == 0 || k == lambda) ? 0.5 : 1.0;
                const Eigen::Vector2d position =
                    trajectory.evaluatePiece(i, piece, local_time, 0);
                const Eigen::Vector2d velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                const MincoXyEsdfPointCost point =
                    this->evaluatePoint(position, velocity, direction_sign);
                const double node_scale = weight_scale * trapezoid;
                result.cost += node_scale * point.cost;
                // 节点级罚梯度经式 (10)–(14) 反传到系数与段时长；位置与
                // 速度两项均参与（0/1 阶），二阶及以上导数不进入碰撞几何
                const MincoXyNodeDerivatives sigma_derivatives{
                    position, velocity, Eigen::Vector2d::Zero(),
                    Eigen::Vector2d::Zero()};
                const MincoXyNodeDerivatives d_sigma{
                    point.d_position, point.d_velocity,
                    Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};
                AccumulateMincoXyNodePenaltyGradients(
                    node_scale, point.cost, piece, tau, piece_duration,
                    duration, sigma_derivatives, d_sigma,
                    &result.gradients.x[maneuver],
                    &result.gradients.y[maneuver],
                    &result.gradients.durations[maneuver]);
            }
        }
    }
    return result;
}

const MincoXyConfig& MincoXyEsdfPenalty::config() const {
    return config_;
}

int MincoXyEsdfPenalty::circleCount() const {
    return static_cast<int>(circle_local_centers_.size());
}

double MincoXyEsdfPenalty::circleRadius() const {
    return circle_radius_;
}

void MincoXyEsdfPenalty::CheckPointInput(const Eigen::Vector2d& position,
                                         const Eigen::Vector2d& velocity,
                                         double direction_sign) {
    if (!position.allFinite() || !velocity.allFinite()) {
        throw std::invalid_argument("约束点的位置与速度必须是有限值");
    }
    if (direction_sign != 1.0 && direction_sign != -1.0) {
        throw std::invalid_argument("方向签名必须是 ±1");
    }
    const double speed = velocity.norm();
    if (!(speed > 0.0)) {
        throw std::invalid_argument("速度必须严格非零（零速下车头方向未定义）");
    }
}

Eigen::Vector2d MincoXyEsdfPenalty::CircleCenter(
    const Eigen::Vector2d& local_center, const Eigen::Vector2d& position,
    const Eigen::Vector2d& heading) {
    // 圆心 c_e=σ+l_x v̂+l_y Bv̂（Bv̂ 为 v̂ 的 90° 逆时针旋转）
    const Eigen::Vector2d rotated_heading(-heading.y(), heading.x());
    return position + local_center.x() * heading +
           local_center.y() * rotated_heading;
}

MincoXyEsdfMarginViolation MincoXyEsdfPenalty::MarginViolation(
    double circle_radius, double distance, const MincoXyConfig& config) {
    MincoXyEsdfMarginViolation violation;
    violation.safe = circle_radius + config.margin_safe - distance;
    violation.comfort = circle_radius + config.margin_comf - distance;
    return violation;
}

void MincoXyEsdfPenalty::accumulateCircle(
    const Eigen::Vector2d& local_center, const Eigen::Vector2d& position,
    const Eigen::Vector2d& heading, double speed, double direction_sign,
    MincoXyEsdfPointCost* result) const {
    const Eigen::Vector2d center =
        MincoXyEsdfPenalty::CircleCenter(local_center, position, heading);
    const auto [dist, grad] = esdf_map_.getDistAndGrad(center.x(), center.y());
    const MincoXyEsdfMarginViolation circle_violation =
        MincoXyEsdfPenalty::MarginViolation(circle_radius_, dist, config_);
    const double c_safe = circle_violation.safe;
    const double c_comf = circle_violation.comfort;
    // 两段三次外点罚共享同一个空间梯度方向（仅边界值不同），合并为
    // 对距离的标量梯度系数
    // ∂I_e/∂d=-(3w_safe·max(0,C_safe)²+3w_comf·max(0,C_comf)²)
    double factor = 0.0;
    if (c_safe > 0.0) {
        result->cost += config_.weight_safe * c_safe * c_safe * c_safe;
        factor += config_.weight_safe * 3.0 * c_safe * c_safe;
    }
    if (c_comf > 0.0) {
        result->cost += config_.weight_comf * c_comf * c_comf * c_comf;
        factor += config_.weight_comf * 3.0 * c_comf * c_comf;
    }
    if (factor <= 0.0) {
        return;
    }
    // 论文式 (31)–(33) 的链式法则（走廊法向换成 ∇D）：
    // ∂I/∂σ=-factor·∇D、∂I/∂σ̇=-factor·F(l)·∇D
    result->d_position -= factor * grad;
    const Eigen::Matrix2d jacobian =
        MincoXyEsdfPenalty::RotationJacobian(heading, speed, direction_sign,
                                            local_center);
    result->d_velocity -= factor * (jacobian * grad);
}

Eigen::Matrix2d MincoXyEsdfPenalty::RotationJacobian(
    const Eigen::Vector2d& heading, double speed, double direction_sign,
    const Eigen::Vector2d& local_center) {
    if (direction_sign != 1.0 && direction_sign != -1.0) {
        throw std::invalid_argument("方向签名必须是 ±1");
    }
    if (!heading.allFinite() || !local_center.allFinite() ||
        !std::isfinite(speed) || speed <= 0.0) {
        throw std::invalid_argument(
            "F(l) 的输入必须为有限值且速率严格为正");
    }
    // 论文式 (31) 的等价展开式（由 Rl=η(l,Bl)σ̇/‖σ̇‖ 代入原式约简得到）：
    // F(l)=(η/‖σ̇‖)(I-v̂v̂ᵀ)(l_x I-l_y B)，其中 (l_x I-l_y B)=(l,Bl)ᵀ
    const Eigen::Matrix2d projected =
        Eigen::Matrix2d::Identity() - heading * heading.transpose();
    Eigen::Matrix2d local_matrix;
    local_matrix << local_center.x(), local_center.y(), -local_center.y(),
        local_center.x();
    return (direction_sign / speed) * projected * local_matrix;
}
}  // namespace apa_post_processor
