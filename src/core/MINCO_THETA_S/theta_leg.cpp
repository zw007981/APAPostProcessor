#include "theta_leg.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "minco_theta_s_trace.h"

namespace apa_post_processor::theta_motion {
namespace {
// 同时校验直接调用和诊断工具提供的预算。
int Intervals(const MincoThetaSConfig& config) {
    if (config.leg_intervals < 2 || config.leg_intervals > 4096 ||
        config.leg_intervals % 2 || config.leg_rounds < 1 ||
        config.leg_rounds > 1000 || config.leg_iterations < 1 ||
        !(config.leg_radius >= 0 && std::isfinite(config.leg_radius)) ||
        !(config.leg_fraction >= 0 && config.leg_fraction <= 1)) {
        throw std::invalid_argument("固定方向段预算非法");
    }
    return config.leg_intervals;
}
constexpr double REFERENCE = 1e-4;
constexpr double TOLERANCE = 1e-8;

// 试探在限值前预留百分之一，最终仍使用原限值。
void AddHinge(Trial& trial, double residual, const Eigen::Vector4d& gradient) {
    if (residual > 0) {
        trial.cost += 0.5 * residual * residual;
        trial.gradient += residual * gradient;
    }
}

// 试探转向残差也用于停车端点的首个非零阶。
void AddSteering(Trial& trial, const MincoThetaSConfig& c, double v, double r,
                 double a, double alpha) {
    // 无量纲化同时微分局部尺度，不能把分母当常量。
    const double length = c.wheelbase;
    const double tangent = std::tan(0.99 * c.max_steer_angle);
    const double d = v * v + length * length * r * r + 1e-10;
    const Eigen::Vector4d dd(2 * length * length * r, 0, 2 * v, 0);
    const double coeff = length * length / (tangent * tangent);
    const double angle = (coeff * r * r - v * v) / d;
    AddHinge(trial, angle,
             (Eigen::Vector4d(2 * coeff * r, 0, -2 * v, 0) - angle * dd) / d);
    const double scale = length / (0.99 * c.max_steer_rate);
    const double rate = scale * (alpha * v - r * a) / d;
    const Eigen::Vector4d gradient =
        (scale * Eigen::Vector4d(-a, v, alpha, -r) - rate * dd) / d;
    AddHinge(trial, std::abs(rate) - 1, (rate > 0 ? 1.0 : -1.0) * gradient);
}

// 每个双零端的v和r先同时除去局部时间平方。
// 同乘二后，约分曲线的值为三阶导数，斜率为四阶导数的三分之一。
double RestCost(const MincoThetaSTrajectory& curve, int piece, double u,
                const MincoThetaSConfig& c,
                MincoThetaSTrajectory::CoeffMatrix& dc, LegEvaluation& result) {
    const double duration = curve.duration(piece);
    const Eigen::Vector2d jerk = curve.evaluateSegment(piece, u * duration, 3);
    const Eigen::Vector2d next =
        curve.evaluateSegment(piece, u * duration, 4) / 3;
    Trial term;
    AddSteering(term, c, jerk.y(), jerk.x(), next.y(), next.x());
    const auto& g = term.gradient;
    result.cost += term.cost;
    const auto third =
        MincoThetaSTrajectory::DerivativeBasisRow(u, 3, duration);
    const auto fourth =
        MincoThetaSTrajectory::DerivativeBasisRow(u, 4, duration);
    dc.col(piece) += g[0] * third.transpose() + (g[1] / 3) * fourth.transpose();
    dc.col(curve.numSegments() + piece) +=
        g[2] * third.transpose() + (g[3] / 3) * fourth.transpose();
    return -(3 * (g[0] * jerk.x() + g[2] * jerk.y()) +
             4 * (g[1] * next.x() + g[3] * next.y())) /
           duration;
}

// 明确声明静止起步或末端停车时才能恢复双零条件。
int StopOrder(const MincoThetaSBoundaryCondition2d& end) {
    if (end.s.vel != 0 || end.theta.vel != 0) {
        return 0;
    }
    return end.s.acc == 0 && end.theta.acc == 0 ? 2 : 1;
}

// 固定边界能直接确定的违反量无需进入数值迭代。
bool Possible(const MincoThetaSBoundaryCondition2d& end, int sign,
              const MincoThetaSConfig& c) {
    const double v = end.s.vel, r = end.theta.vel;
    const double a = end.s.acc, alpha = end.theta.acc;
    if (sign * v < 0 || std::abs(v) > c.max_velocity + TOLERANCE ||
        std::abs(a) > c.max_acceleration + TOLERANCE) {
        return false;
    }
    if (v == 0) {
        return r == 0 &&
               (a == 0 ? alpha == 0
                       : std::abs(std::atan(c.wheelbase * alpha / a)) <=
                             c.max_steer_angle + TOLERANCE);
    }
    const double delta = std::atan(c.wheelbase * r / v);
    const double omega = c.wheelbase * (alpha * v - r * a) /
                         (v * v + c.wheelbase * c.wheelbase * r * r);
    return std::abs(delta) <= c.max_steer_angle + TOLERANCE &&
           std::abs(omega) <= c.max_steer_rate + TOLERANCE;
}

// 每次解包都沿用原始的内部航点、时长原像和末端里程。
void Validate(const Problem& problem, int sign) {
    if ((sign != 1 && sign != -1) || !problem.cusp_segment_indices.empty() ||
        !problem.start_position.allFinite() ||
        !problem.target_position.allFinite() ||
        !std::isfinite(problem.target_theta)) {
        throw std::invalid_argument("固定方向运动段的边界或换向标记无效");
    }
}
}

Trial Penalty(const ThetaSSample& sample,
              const BicycleKinematicsExtractor& model, int direction,
              bool normalized) {
    if (direction != 1 && direction != -1) {
        throw std::invalid_argument("运动罚要求明确方向");
    }
    const auto& c = model.config();
    const double v = sample.s_dot;
    const double r = sample.theta_dot;
    const double a = sample.s_ddot;
    const double alpha = sample.theta_ddot;
    Trial trial;
    // 两组都对显式反向施加同一惩罚，硬判定由速度根负责。
    AddHinge(trial, -direction * v, {0, 0, -static_cast<double>(direction), 0});
    if (!normalized) {
        const auto terms = model.evaluatePenalties(sample);
        const auto add = [&](const ConstraintPenalty& term, double weight) {
            trial.cost += weight * term.penalty;
            const auto& g = term.gradient;
            trial.gradient +=
                weight * Eigen::Vector4d(g.d_theta_dot, g.d_theta_ddot,
                                         g.d_s_dot, g.d_s_ddot);
        };
        add(terms.velocity, c.solver_weight_velocity);
        add(terms.acceleration, c.solver_weight_acceleration);
        add(terms.steer_angle, c.solver_weight_steer_angle);
        add(terms.steer_rate, c.solver_weight_steer_rate);
        return trial;
    }
    const double max_v = 0.99 * c.max_velocity;
    const double max_a = 0.99 * c.max_acceleration;
    AddHinge(trial, v * v / (max_v * max_v) - 1,
             {0, 0, 2 * v / (max_v * max_v), 0});
    AddHinge(trial, a * a / (max_a * max_a) - 1,
             {0, 0, 0, 2 * a / (max_a * max_a)});
    AddSteering(trial, c, v, r, a, alpha);
    return trial;
}

LegEvaluation EvaluateLeg(const Problem& p, const Eigen::VectorXd& x,
                          int direction, const MincoThetaSConfig& config,
                          const State& state, bool normalized,
                          const std::vector<Witness>& witnesses,
                          double radius) {
    Validate(p, direction);
    if (!(state.rho > 0) || !std::isfinite(state.rho)) {
        throw std::invalid_argument("终点罚权非法");
    }
    const BicycleKinematicsExtractor model(config);
    const int count = p.numSegments();
    const int intervals = Intervals(config);
    const auto curve = theta_model::Build(p.start, p.end, count, x);
    const theta_model::Grid grid(curve, p.start_position, intervals);
    LegEvaluation result;
    result.residual = grid.nodes().back().position - p.target_position;
    const Eigen::Vector2d lambda(state.lambda_x, state.lambda_y);
    // 消去终点圆盘内的松弛变量，半径为零时退化为原等式。
    if (!(radius >= 0 && radius <= config.terminal_position_tolerance)) {
        throw std::invalid_argument("终点目标圆超过交付门");
    }
    const Eigen::Vector2d shifted = result.residual + lambda / state.rho;
    const double distance = shifted.norm();
    const double gap = std::max(0.0, distance - radius);
    result.start_gradient =
        shifted * (distance > radius ? state.rho * gap / distance : 0.0);
    result.target_gradient = -result.start_gradient;
    const Eigen::VectorXd offset = x - p.initialGuess();
    result.cost =
        0.5 * REFERENCE * offset.squaredNorm() + 0.5 * state.rho * gap * gap;
    theta_model::Vectors seeds(grid.nodes().size(), Eigen::Vector2d::Zero());
    seeds.back() = result.start_gradient;
    const auto forces = grid.pullback(std::move(seeds));
    auto dc = MincoThetaSTrajectory::CoeffMatrix::Zero(6, 2 * count).eval();
    Eigen::VectorXd dt = Eigen::VectorXd::Zero(count);
    for (int i = 0; i < count; ++i) {
        const double duration = curve.duration(i);
        for (int j = 0; j <= intervals; ++j) {
            const int k = i * (intervals + 1) + j;
            const auto& node = grid.nodes()[k];
            const auto& e = node.sample;
            const auto term = Penalty(
                {e.d0.x(), e.d1.x(), e.d2.x(), e.d0.y(), e.d1.y(), e.d2.y()},
                model, direction, normalized);
            const double fraction =
                (j == 0 || j == intervals ? 0.5 : 1.0) / intervals;
            const double weight = duration * fraction;
            result.cost += weight * term.cost;
            // 导数阶数决定时长显式项，位置项的速度与积分尺度抵消。
            const auto& g = term.gradient;
            dt[i] += fraction * (term.cost - g[0] * e.d1.x() - g[2] * e.d1.y() -
                                 2 * (g[1] * e.d2.x() + g[3] * e.d2.y()));
            Eigen::Matrix<double, 1, 6> basis, first, second;
            MincoThetaSTrajectory::DerivativeBasisRows012(
                static_cast<double>(j) / intervals, duration, &basis, &first,
                &second);
            const double heading = node.velocity.x() * forces[k].y() -
                                   node.velocity.y() * forces[k].x();
            dc.col(i) +=
                heading * basis.transpose() +
                weight * (g[0] * first.transpose() + g[1] * second.transpose());
            dc.col(i + count) +=
                (node.direction.dot(forces[k]) + weight * g[2]) *
                    first.transpose() +
                weight * g[3] * second.transpose();
        }
    }
    // 见证时刻在一次内层优化中固定，点态罚不含时间求积权重。
    for (const auto& [i, u] : witnesses) {
        if (i < 0 || i >= count || !(u >= 0 && u <= 1)) {
            throw std::invalid_argument("物理复验补点越界");
        }
        const double duration = curve.duration(i);
        const auto e = curve.evaluateSegmentOrders02(i, duration * u);
        const auto term = Penalty(
            {e.d0.x(), e.d1.x(), e.d2.x(), e.d0.y(), e.d1.y(), e.d2.y()}, model,
            direction, normalized);
        const auto& g = term.gradient;
        result.cost += term.cost;
        dt[i] -= (g[0] * e.d1.x() + g[2] * e.d1.y() +
                  2 * (g[1] * e.d2.x() + g[3] * e.d2.y())) /
                 duration;
        const auto first =
            MincoThetaSTrajectory::DerivativeBasisRow(u, 1, duration);
        const auto second =
            MincoThetaSTrajectory::DerivativeBasisRow(u, 2, duration);
        dc.col(i) += g[0] * first.transpose() + g[1] * second.transpose();
        dc.col(i + count) +=
            g[2] * first.transpose() + g[3] * second.transpose();
    }
    if (normalized && StopOrder(p.start) == 2) {
        dt[0] += RestCost(curve, 0, 0, config, dc, result);
    }
    if (normalized && StopOrder(p.end) == 2) {
        dt[count - 1] += RestCost(curve, count - 1, 1, config, dc, result);
    }
    result.gradient = theta_model::ProjectWithBoundary(
        curve, dc, dt, x, grid, intervals, result.boundary);
    result.gradient += REFERENCE * offset;
    result.boundary(3, 1) = result.gradient[x.size() - 1];
    if (!std::isfinite(result.cost) || !result.gradient.allFinite() ||
        !result.boundary.allFinite()) {
        throw std::domain_error("行驶段目标或梯度非有限");
    }
    return result;
}

Leg VerifyLeg(const Problem& p, const Eigen::VectorXd& x, int sign,
              const MincoThetaSConfig& c) {
    Validate(p, sign);
    Leg leg;
    leg.sign = sign;
    const int count = p.numSegments();
    leg.curve = theta_model::Build(p.start, p.end, count, x);
    const theta_model::Grid grid(leg.curve, p.start_position, Intervals(c));
    leg.pieces.reserve(count);
    leg.positions.reserve(count + 1);
    leg.positions.push_back(p.start_position);
    leg.message = "accepted";
    for (int i = 0; i < count; ++i) {
        const auto rates =
            PieceRates(leg.curve, i, i == 0 ? StopOrder(p.start) : 0,
                       i + 1 == count ? StopOrder(p.end) : 0);
        const auto evidence = Inspect(rates, sign, c);
        if (leg.message == "accepted" && evidence.status != Status::PASS) {
            leg.message = "physical";
        }
        if (i > 0 && leg.message == "accepted" &&
            std::abs(evidence.start.delta - leg.pieces.back().end.delta) >
                TOLERANCE) {
            leg.message = "steering_jump";
        }
        leg.pieces.push_back(evidence);
        leg.positions.push_back(grid.position(i, 1.0));
    }
    leg.position_error = (leg.positions.back() - p.target_position).norm();
    leg.heading_error = std::abs(std::remainder(
        leg.curve.evaluate(leg.curve.totalDuration(), 0).x() - p.target_theta,
        2 * PI));
    if (leg.message == "accepted" &&
        (!(leg.position_error <= c.terminal_position_tolerance) ||
         !(leg.heading_error <= c.terminal_heading_tolerance_deg * DEG2RAD))) {
        leg.message = "terminal";
    }
    leg.accepted = leg.message == "accepted";
    return leg;
}

Leg SolveLeg(const Problem& p, int sign, const MincoThetaSConfig& config,
             bool normalized) {
    Validate(p, sign);
    const BicycleKinematicsExtractor validated(config);
    auto x = p.initialGuess();
    auto candidate = VerifyLeg(p, x, sign, config);
    if (!Possible(p.start, sign, config) || !Possible(p.end, sign, config)) {
        candidate.accepted = false;
        candidate.message = "fixed_boundary";
        return candidate;
    }
    const auto invalid = [](const Evidence& evidence) {
        return evidence.status != Status::PASS &&
               evidence.status != Status::EXCESS;
    };
    if (std::any_of(candidate.pieces.begin(), candidate.pieces.end(),
                    invalid)) {
        candidate.message = "invalid_motion";
        return candidate;
    }
    if (candidate.accepted) {
        candidate.message = "initial";
        return candidate;
    }
    // 两组共用初值和终点更新，归一化组还检查停车极限并补点。
    State state{0, 0, 100};
    LBFGSpp::LBFGSParam<double> parameters;
    parameters.max_iterations = config.leg_iterations;
    parameters.max_linesearch = 60;
    parameters.epsilon = 1e-8;
    parameters.epsilon_rel = 1e-9;
    parameters.linesearch = 1;
    std::vector<Attempt> attempts;
    attempts.reserve(config.leg_rounds);
    std::vector<Witness> witnesses;
    witnesses.reserve(4 * config.leg_rounds * candidate.pieces.size());
    std::optional<theta_trace::Capture> local;
    if (!theta_trace::Active()) {
        local.emplace();
    }
    for (int iteration = 0; iteration < config.leg_rounds; ++iteration) {
        // 首轮瞄准等式，之后给恢复物理可行性留下配置的圆盘。
        const double radius =
            iteration == 0 ? 0
                           : std::min(config.leg_radius,
                                      config.leg_fraction *
                                          config.terminal_position_tolerance);
        const auto objective = [&](const Eigen::VectorXd& vars,
                                   Eigen::VectorXd& gradient) {
            auto value = EvaluateLeg(p, vars, sign, config, state, normalized,
                                     witnesses, radius);
            gradient = std::move(value.gradient);
            return value.cost;
        };
        bool failed = false;
        double cost = 0;
        try {
            theta_trace::Minimize(parameters, objective, x, cost, state);
            candidate = VerifyLeg(p, x, sign, config);
        } catch (const std::exception&) {
            failed = true;
        }
        const auto& round = theta_trace::Active()->get().rounds.back();
        attempts.push_back({round.steps, round.trials, round.reason,
                            static_cast<int>(witnesses.size()), state, radius,
                            candidate.position_error});
        if (failed || candidate.accepted) {
            break;
        }
        // 改变行驶方向的试探不进入乘子更新。切换目标圆时只重启一次。
        const auto problem = std::find_if(candidate.pieces.begin(),
                                          candidate.pieces.end(), invalid);
        if (problem != candidate.pieces.end()) {
            attempts.back().discarded = true;
            attempts.back().rejected.emplace(
                static_cast<int>(problem - candidate.pieces.begin()), *problem);
            if (iteration > 0) {
                break;
            }
            x = p.initialGuess();
            state = {0, 0, 100};
            candidate = VerifyLeg(p, x, sign, config);
            continue;
        }
        // 只有完整检查的数值峰值才作为下一轮的补点。
        if (normalized) {
            for (int i = 0; i < p.numSegments(); ++i) {
                const auto& evidence = candidate.pieces[i];
                if (evidence.status != Status::EXCESS) {
                    continue;
                }
                for (int j = 0; j < 4; ++j) {
                    if (evidence.crossings[j]) {
                        witnesses.emplace_back(i, evidence.peaks[j].u);
                    }
                }
            }
        }
        const Eigen::Vector2d residual =
            candidate.positions.back() - p.target_position;
        const Eigen::Vector2d dual =
            state.rho * residual +
            Eigen::Vector2d(state.lambda_x, state.lambda_y);
        const double length = dual.norm();
        const double scale =
            length > state.rho * radius ? 1 - state.rho * radius / length : 0;
        state.lambda_x = scale * dual.x();
        state.lambda_y = scale * dual.y();
        if (residual.norm() > radius) {
            state.rho *= 2;
        }
    }
    candidate.rounds = std::move(attempts);
    return candidate;
}
}
