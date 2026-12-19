#include "minco_xy_feasibility_penalty.h"

#include <cmath>
#include <stdexcept>

#include "minco_xy_penalty_chain.h"

namespace apa_post_processor {
MincoXyFeasibilityPenalty::MincoXyFeasibilityPenalty(const MincoXyConfig& config)
    : config_(config) {
    // 配置校验的单一入口：非法字段抛出带字段名的 std::invalid_argument
    config_.validate();
    // 曲率上限与 VehicleParams::max_kappa 同口径：κ_max=tan(δ_max)/L
    this->max_curvature_ = std::tan(config_.max_steer_angle) / config_.wheelbase;
}

MincoXySteerRateTerms MincoXyFeasibilityPenalty::evaluateSteerRateTerms(
    const MincoXyFeasibilitySample& sample) const {
    if (sample.direction_sign != 1.0 && sample.direction_sign != -1.0) {
        throw std::invalid_argument("方向签名必须是 ±1");
    }
    return this->steerRateTerms(sample, this->buildIntermediates(sample));
}

MincoXyFeasibilityPenalty::SampleIntermediates
MincoXyFeasibilityPenalty::buildIntermediates(
    const MincoXyFeasibilitySample& sample) const {
    const Eigen::Vector2d& velocity = sample.velocity;
    const Eigen::Vector2d& acceleration = sample.acceleration;
    SampleIntermediates intermediates;
    intermediates.speed_squared = this->regularizedSpeedSquared(velocity);
    intermediates.root_speed_squared = std::sqrt(intermediates.speed_squared);
    intermediates.rotated_velocity =
        Eigen::Vector2d(-velocity.y(), velocity.x());
    intermediates.rotated_acceleration =
        Eigen::Vector2d(acceleration.y(), -acceleration.x());
    intermediates.rotated_jerk = Eigen::Vector2d(sample.jerk.y(), -sample.jerk.x());
    intermediates.rho = acceleration.dot(intermediates.rotated_velocity);
    intermediates.mu = sample.jerk.dot(intermediates.rotated_velocity);
    intermediates.nu = acceleration.dot(velocity);
    return intermediates;
}

MincoXySteerRateTerms MincoXyFeasibilityPenalty::steerRateTerms(
    const MincoXyFeasibilitySample& sample,
    const SampleIntermediates& intermediates) const {
    const double sign = sample.direction_sign;
    const Eigen::Vector2d& velocity = sample.velocity;
    // 正则化后 w=‖σ̇‖²+ε_g：w^{3/2}/w^{5/2}/w^{7/2} 由 w 与 sqrt(w) 派生
    const double w = intermediates.speed_squared;
    const double root_w = intermediates.root_speed_squared;
    const double w_three_halves = w * root_w;
    const double w_five_halves = w * w * root_w;
    const double w_seven_halves = w * w * w * root_w;
    // 共享中间量：Bu（90° 旋转）、Bᵀa、Bᵀj、ρ=aᵀBu、μ=jᵀBu、ν=aᵀu
    const double rho = intermediates.rho;
    const double mu = intermediates.mu;
    const double nu = intermediates.nu;
    MincoXySteerRateTerms terms;
    // κ=ηρ/‖σ̇‖³；∂κ/∂σ̇、∂κ/∂σ̈ 为式 1f 的解析链（含 η）
    terms.curvature = sign * rho / w_three_halves;
    terms.curvature_d_velocity =
        sign * (intermediates.rotated_acceleration / w_three_halves -
                3.0 * rho * velocity / w_five_halves);
    terms.curvature_d_acceleration =
        sign * intermediates.rotated_velocity / w_three_halves;
    // κ̇=η[μ/‖σ̇‖³-3ρν/‖σ̇‖⁵]（论文缺该式，由 κ 对时间求导并利用
    // σ̈ᵀBσ̈=0 得到）
    terms.curvature_rate =
        sign * (mu / w_three_halves - 3.0 * rho * nu / w_five_halves);
    terms.curvature_rate_d_velocity =
        sign * (intermediates.rotated_jerk / w_three_halves -
                3.0 * mu * velocity / w_five_halves -
                3.0 * (nu * intermediates.rotated_acceleration +
                       rho * sample.acceleration) /
                    w_five_halves +
                15.0 * rho * nu * velocity / w_seven_halves);
    // ∂κ̇/∂σ̈ 只经 ρ、ν 两条路径（w 仅依赖 σ̇，不含 w 的导数项）
    terms.curvature_rate_d_acceleration =
        sign * (-3.0 *
                (nu * intermediates.rotated_velocity + rho * velocity) /
                w_five_halves);
    terms.curvature_rate_d_jerk =
        sign * intermediates.rotated_velocity / w_three_halves;
    // δ̇=Lκ̇/(1+(Lκ)²)：δ 的链式法则（与 κ̇ 不是同一量，相差该因子）
    const double wheelbase = config_.wheelbase;
    const double denominator =
        1.0 + wheelbase * wheelbase * terms.curvature * terms.curvature;
    terms.steer_rate = wheelbase * terms.curvature_rate / denominator;
    return terms;
}

MincoXyConstraintValues MincoXyFeasibilityPenalty::evaluateSample(
    const MincoXyFeasibilitySample& sample) const {
    if (sample.direction_sign != 1.0 && sample.direction_sign != -1.0) {
        throw std::invalid_argument("方向签名必须是 ±1");
    }
    const Eigen::Vector2d& velocity = sample.velocity;
    const Eigen::Vector2d& acceleration = sample.acceleration;
    // 共享中间量一次算清：w、旋转向量与 ρ/μ/ν 同时供五类约束与转向速率
    // 中间量使用，同一采样点不重复求值
    const SampleIntermediates intermediates = this->buildIntermediates(sample);
    const double w = intermediates.speed_squared;
    const double max_velocity = config_.max_velocity;
    MincoXyConstraintValues values;
    // 速度约束（式 15/16）：无分母、无需正则化
    values.velocity.value = velocity.squaredNorm() - max_velocity * max_velocity;
    values.velocity.d_velocity = 2.0 * velocity;
    // 纵向加速度约束（式 17，梯度式 19/21）
    const double tangential = intermediates.nu;
    values.tangential_accel.value =
        tangential * tangential / w -
        config_.max_acceleration * config_.max_acceleration;
    values.tangential_accel.d_velocity =
        2.0 * tangential * acceleration / w -
        2.0 * tangential * tangential * velocity / (w * w);
    values.tangential_accel.d_acceleration = 2.0 * tangential * velocity / w;
    // 侧向加速度约束（式 18，梯度式 20/21）
    const double rho = intermediates.rho;
    const double w_cubed = w * w * w;
    const double w_fourth = w_cubed * w;
    values.normal_accel.value =
        rho * rho / w -
        config_.max_lateral_acceleration * config_.max_lateral_acceleration;
    values.normal_accel.d_velocity =
        2.0 * rho * intermediates.rotated_acceleration / w -
        2.0 * rho * rho * velocity / (w * w);
    values.normal_accel.d_acceleration =
        2.0 * rho * intermediates.rotated_velocity / w;
    // 曲率约束（式 22，梯度式 23/24；平方形态对 η 不敏感）
    values.curvature.value =
        rho * rho / w_cubed - this->max_curvature_ * this->max_curvature_;
    values.curvature.d_velocity =
        2.0 * rho * intermediates.rotated_acceleration / w_cubed -
        6.0 * rho * rho * velocity / w_fourth;
    values.curvature.d_acceleration =
        2.0 * rho * intermediates.rotated_velocity / w_cubed;
    // 转向速率约束：G_δ̇=δ̇²-δ̇_max²，梯度经 (κ,κ̇) 两路链式传播
    const MincoXySteerRateTerms terms =
        this->steerRateTerms(sample, intermediates);
    const double wheelbase = config_.wheelbase;
    const double denominator =
        1.0 + wheelbase * wheelbase * terms.curvature * terms.curvature;
    const double rate_scale = wheelbase / denominator;
    const double curvature_scale = -2.0 * wheelbase * wheelbase * wheelbase *
                                  terms.curvature * terms.curvature_rate /
                                  (denominator * denominator);
    const double factor = 2.0 * terms.steer_rate;
    values.steer_rate.value = terms.steer_rate * terms.steer_rate -
                              config_.max_steer_rate * config_.max_steer_rate;    values.steer_rate.d_velocity =
        factor * (rate_scale * terms.curvature_rate_d_velocity +
                  curvature_scale * terms.curvature_d_velocity);
    values.steer_rate.d_acceleration =
        factor * (rate_scale * terms.curvature_rate_d_acceleration +
                  curvature_scale * terms.curvature_d_acceleration);
    values.steer_rate.d_jerk =
        factor * rate_scale * terms.curvature_rate_d_jerk;
    // 空间转向梯度约束（定义见 evaluateSteerSpatialRate 实现处注释）：
    // 值与梯度恒填充（诊断与白盒对拍用），仅权重 >0 时才计入累加
    values.steer_spatial_rate =
        this->evaluateSteerSpatialRate(sample, intermediates);
    return values;
}

MincoXyConstraintValue MincoXyFeasibilityPenalty::evaluateSteerSpatialRate(
    const MincoXyFeasibilitySample& sample,
    const SampleIntermediates& intermediates) const {
    const double w = intermediates.speed_squared;
    const double wheelbase = config_.wheelbase;
    const double creep = config_.creep_speed;
    const Eigen::Vector2d& velocity = sample.velocity;
    const Eigen::Vector2d& acceleration = sample.acceleration;
    // N=μw−3ρν、D=w³+L²ρ²；约束 |dδ/ds|≤δ̇_max/v̄ 两侧同乘正量得
    // L²v̄²N² ≤ δ̇_max²D²（多项式形态，无 1/w 奇异）
    const double numerator =
        intermediates.mu * w - 3.0 * intermediates.rho * intermediates.nu;
    const double denominator =
        w * w * w +
        wheelbase * wheelbase * intermediates.rho * intermediates.rho;
    MincoXyConstraintValue value;
    value.value = wheelbase * wheelbase * creep * creep * numerator *
                      numerator -
                  config_.max_steer_rate * config_.max_steer_rate *
                      denominator * denominator;
    const Eigen::Vector2d numerator_d_velocity =
        intermediates.rotated_jerk * w + 2.0 * intermediates.mu * velocity -
        3.0 * (intermediates.nu * intermediates.rotated_acceleration +
               intermediates.rho * acceleration);
    const Eigen::Vector2d numerator_d_acceleration =
        -3.0 * (intermediates.nu * intermediates.rotated_velocity +
                intermediates.rho * velocity);
    const Eigen::Vector2d numerator_d_jerk = intermediates.rotated_velocity * w;
    const auto denominator_derivative = [&](const Eigen::Vector2d& w_der,
                                            const Eigen::Vector2d& rho_der) {
        return 3.0 * w * w * w_der +
               2.0 * wheelbase * wheelbase * intermediates.rho * rho_der;
    };
    const auto gradient_of = [&](const Eigen::Vector2d& n_der,
                                 const Eigen::Vector2d& d_der) {
        return wheelbase * wheelbase * creep * creep * 2.0 * numerator *
                   n_der -
               config_.max_steer_rate * config_.max_steer_rate * 2.0 *
                   denominator * d_der;
    };
    value.d_velocity =
        gradient_of(numerator_d_velocity,
                    denominator_derivative(2.0 * velocity,
                                           intermediates.rotated_acceleration));
    value.d_acceleration =
        gradient_of(numerator_d_acceleration,
                    denominator_derivative(Eigen::Vector2d::Zero(),
                                           intermediates.rotated_velocity));
    value.d_jerk = gradient_of(numerator_d_jerk, Eigen::Vector2d::Zero());
    return value;
}

// 乘法形态的等价判据与解析梯度（良态重构）：把比值形态整体乘上正则化平方
// 速率 w 的适当幂次——纵向/侧向加速度乘 w、曲率乘 w³、转向速率乘
// (w³+L²ρ²)²/w；可行集逐点一致（w>0，且转向速率两侧同乘正量），而解析
// 梯度不再含 1/w 的负幂次，换挡邻域等近零速处的系数放大随之消失。
// 仅当 feasibility_penalty_form=1 时被 accumulate 消费
MincoXyConstraintValues MincoXyFeasibilityPenalty::evaluateSampleMultiplicative(
    const MincoXyFeasibilitySample& sample) const {
    if (sample.direction_sign != 1.0 && sample.direction_sign != -1.0) {
        throw std::invalid_argument("方向签名必须是 ±1");
    }
    const Eigen::Vector2d& velocity = sample.velocity;
    const Eigen::Vector2d& acceleration = sample.acceleration;
    const SampleIntermediates intermediates = this->buildIntermediates(sample);
    const double w = intermediates.speed_squared;
    const double w_squared = w * w;
    const double rho = intermediates.rho;
    const double mu = intermediates.mu;
    const double nu = intermediates.nu;
    MincoXyConstraintValues values;
    // 速度约束无负幂次分母，两形态同一表达式
    const double max_velocity = config_.max_velocity;
    values.velocity.value =
        velocity.squaredNorm() - max_velocity * max_velocity;
    values.velocity.d_velocity = 2.0 * velocity;
    // 纵向加速度：G_×=ν²-a_t,max²·w（= w × 比值形态）
    const double max_accel = config_.max_acceleration;
    values.tangential_accel.value = nu * nu - max_accel * max_accel * w;
    values.tangential_accel.d_velocity =
        2.0 * (nu * acceleration - max_accel * max_accel * velocity);
    values.tangential_accel.d_acceleration = 2.0 * nu * velocity;
    // 侧向加速度：G_×=ρ²-a_n,max²·w（= w × 比值形态）
    const double max_lateral = config_.max_lateral_acceleration;
    values.normal_accel.value = rho * rho - max_lateral * max_lateral * w;
    values.normal_accel.d_velocity =
        2.0 * rho * intermediates.rotated_acceleration -
        2.0 * max_lateral * max_lateral * velocity;
    values.normal_accel.d_acceleration =
        2.0 * rho * intermediates.rotated_velocity;
    // 曲率：G_×=ρ²-κ_max²·w³（= w³ × 比值形态）
    const double curvature_limit = this->max_curvature_;
    values.curvature.value =
        rho * rho - curvature_limit * curvature_limit * w_squared * w;
    values.curvature.d_velocity =
        2.0 * rho * intermediates.rotated_acceleration -
        6.0 * curvature_limit * curvature_limit * w_squared * velocity;
    values.curvature.d_acceleration =
        2.0 * rho * intermediates.rotated_velocity;
    // 转向速率：δ̇=L·N·w^{1/2}/(w³+L²ρ²)（N=μw-3ρν），故
    // G_×=L²N²w-δ̇_max²(w³+L²ρ²)²（两侧同乘正量 (w³+L²ρ²)²，等价）
    const double wheelbase = config_.wheelbase;
    const double wheelbase_squared = wheelbase * wheelbase;
    const double curvature_denominator =
        w_squared * w + wheelbase_squared * rho * rho;
    const double numerator = mu * w - 3.0 * rho * nu;
    const double max_rate = config_.max_steer_rate;
    values.steer_rate.value =
        wheelbase_squared * numerator * numerator * w -
        max_rate * max_rate * curvature_denominator * curvature_denominator;
    // ∂N/∂σ̇、∂N/∂σ̈、∂N/∂σ⁽³⁾（N=μw-3ρν）：∂μ/∂σ̇=rotated_jerk、
    // ∂ρ/∂σ̇=rotated_acceleration、∂ν/∂σ̇=σ̈、∂ρ/∂σ̈=rotated_velocity、
    // ∂ν/∂σ̈=σ̇、∂μ/∂σ⁽³⁾=rotated_velocity（其余旋转向量对不在 N 内）
    const Eigen::Vector2d numerator_velocity_derivative =
        intermediates.rotated_jerk * w + 2.0 * mu * velocity -
        3.0 * (nu * intermediates.rotated_acceleration + rho * acceleration);
    const Eigen::Vector2d numerator_acceleration_derivative =
        -3.0 * (nu * intermediates.rotated_velocity + rho * velocity);
    const Eigen::Vector2d numerator_jerk_derivative =
        intermediates.rotated_velocity * w;
    // ∂(L²N²w)/∂x=L²(2N·∂N/∂x·w+N²·∂w/∂x)，其中 ∂w/∂σ̇=2σ̇、
    // ∂w/∂σ̈=∂w/∂σ⁽³⁾=0
    const Eigen::Vector2d first_velocity_derivative =
        wheelbase_squared * (2.0 * numerator * numerator_velocity_derivative * w +
                             numerator * numerator * 2.0 * velocity);
    const Eigen::Vector2d first_acceleration_derivative =
        wheelbase_squared * 2.0 * numerator *
        numerator_acceleration_derivative * w;
    const Eigen::Vector2d first_jerk_derivative =
        wheelbase_squared * 2.0 * numerator * numerator_jerk_derivative * w;
    // ∂(δ̇_max²(w³+L²ρ²)²)/∂x=2δ̇_max²(w³+L²ρ²)(3w²·∂w/∂x+2L²ρ·∂ρ/∂x)
    const auto second_derivative = [&](const Eigen::Vector2d& w_derivative,
                                       const Eigen::Vector2d& rho_derivative) {
        return 2.0 * max_rate * max_rate * curvature_denominator *
               (3.0 * w_squared * w_derivative +
                2.0 * wheelbase_squared * rho * rho_derivative);
    };
    values.steer_rate.d_velocity =
        first_velocity_derivative -
        second_derivative(2.0 * velocity,
                          intermediates.rotated_acceleration);
    values.steer_rate.d_acceleration =
        first_acceleration_derivative -
        second_derivative(Eigen::Vector2d::Zero(),
                          intermediates.rotated_velocity);
    // ∂w/∂σ⁽³⁾=0 且 ∂ρ/∂σ⁽³⁾=0：第二项对 jerk 无贡献
    values.steer_rate.d_jerk = first_jerk_derivative;
    // 空间转向梯度项与形态无关（同一多项式形态），两个路径同口径填充
    values.steer_spatial_rate =
        this->evaluateSteerSpatialRate(sample, intermediates);
    return values;
}

MincoXyFeasibilityResult MincoXyFeasibilityPenalty::accumulate(
    const MincoXyTrajectory& trajectory) const {
    const int num_maneuvers = trajectory.numManeuvers();
    // 未构建轨迹属于调用方的逻辑错误：与轨迹层对同名状态的处理保持同一
    // 异常类型（jerkTerms/propagateAdjoint 抛 std::logic_error）
    if (num_maneuvers == 0) {
        throw std::logic_error("MincoXyTrajectory 尚未构建轨迹");
    }
    const int lambda = config_.feasibility_sample_intervals;
    MincoXyFeasibilityResult result;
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
        // 式 62 的时间积分系数：δT/λ（每节点）
        const double weight_scale = piece_duration / lambda;
        for (int piece = 0; piece < num_pieces; ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                const double trapezoid = (k == 0 || k == lambda) ? 0.5 : 1.0;
                MincoXyFeasibilitySample sample;
                sample.velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                sample.acceleration =
                    trajectory.evaluatePiece(i, piece, local_time, 2);
                sample.jerk =
                    trajectory.evaluatePiece(i, piece, local_time, 3);
                sample.direction_sign = direction_sign;
                // 形态开关：默认比值形态（逐位不变）；乘法形态仅换判据
                // 的代数表达，可行集不变
                const MincoXyConstraintValues values =
                    (config_.feasibility_penalty_form == 1)
                        ? this->evaluateSampleMultiplicative(sample)
                        : this->evaluateSample(sample);
                const auto accumulate_one = [&](double weight,
                                                const MincoXyConstraintValue&
                                                    constraint) {
                    const double penalty = MincoXyFeasibilityPenalty::L1Penalty(
                        constraint.value, config_.l1_boundary);
                    const double derivative =
                        MincoXyFeasibilityPenalty::L1PenaltyDerivative(
                            constraint.value, config_.l1_boundary);
                    const double scale = weight * weight_scale * trapezoid;
                    result.cost += scale * penalty;
                    // 节点级罚梯度（L1 导数 × 各阶约束梯度）经式 (10)–(14)
                    // 反传到系数与段时长；链与 ESDF 罚共用同一实现
                    // （位置项不参与可行性罚，故 0 阶导数传零）
                    const MincoXyNodeDerivatives sigma_derivatives{
                        Eigen::Vector2d::Zero(), sample.velocity,
                        sample.acceleration, sample.jerk};
                    const MincoXyNodeDerivatives d_sigma{
                        Eigen::Vector2d::Zero(),
                        derivative * constraint.d_velocity,
                        derivative * constraint.d_acceleration,
                        derivative * constraint.d_jerk};
                    AccumulateMincoXyNodePenaltyGradients(
                        scale, penalty, piece, tau, piece_duration, duration,
                        sigma_derivatives, d_sigma,
                        &result.gradients.x[maneuver],
                        &result.gradients.y[maneuver],
                        &result.gradients.durations[maneuver]);
                };
                accumulate_one(config_.weight_velocity, values.velocity);
                accumulate_one(config_.weight_tangential_accel,
                               values.tangential_accel);
                accumulate_one(config_.weight_normal_accel,
                               values.normal_accel);
                accumulate_one(config_.weight_curvature, values.curvature);
                accumulate_one(config_.weight_steer_rate, values.steer_rate);
                // 空间转向梯度项只在启用时计入（默认关闭，关闭时成本与
                // 梯度逐位不变）
                if (config_.weight_steer_spatial_rate > 0.0) {
                    accumulate_one(config_.weight_steer_spatial_rate,
                                   values.steer_spatial_rate);
                }
            }
        }
    }
    return result;
}

double MincoXyFeasibilityPenalty::L1Penalty(double violation,
                                            double boundary) {
    if (!std::isfinite(boundary) || boundary <= 0.0) {
        throw std::invalid_argument("L1 罚分界点必须为正有限值");
    }
    if (violation <= 0.0) {
        return 0.0;
    }
    if (violation <= boundary) {
        // 松弛段：-x⁴/(2a_0³)+x³/a_0²（在 0 与 a_0 处值/一阶/二阶导连续）
        const double boundary_squared = boundary * boundary;
        const double boundary_cubed = boundary_squared * boundary;
        return violation * violation * violation *
               (1.0 / boundary_squared -
                0.5 * violation / boundary_cubed);
    }
    // 大违反段：线性增长、梯度恒为 1
    return violation - 0.5 * boundary;
}

double MincoXyFeasibilityPenalty::L1PenaltyDerivative(double violation,
                                                      double boundary) {
    if (!std::isfinite(boundary) || boundary <= 0.0) {
        throw std::invalid_argument("L1 罚分界点必须为正有限值");
    }
    if (violation <= 0.0) {
        return 0.0;
    }
    if (violation <= boundary) {
        const double boundary_squared = boundary * boundary;
        const double boundary_cubed = boundary_squared * boundary;
        return 3.0 * violation * violation / boundary_squared -
               2.0 * violation * violation * violation / boundary_cubed;
    }
    return 1.0;
}

double MincoXyFeasibilityPenalty::maxCurvature() const {
    return this->max_curvature_;
}

const MincoXyConfig& MincoXyFeasibilityPenalty::config() const {
    return config_;
}

double MincoXyFeasibilityPenalty::regularizedSpeedSquared(
    const Eigen::Vector2d& velocity) const {
    return velocity.squaredNorm() + config_.epsilon_g;
}
}  // namespace apa_post_processor
