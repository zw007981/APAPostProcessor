#include "theta_model.h"

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <type_traits>

#include "minco_theta_s_trace.h"

namespace apa_post_processor::theta_model {
namespace {
using Curve = MincoThetaSTrajectory;
using Matrix = Curve::CoeffMatrix;
using Clock = std::chrono::steady_clock;

// 跃度二次型按实时间缩放。左右两组列分别是航向和里程。
double Jerk(const Curve& curve, const MincoThetaSConfig& config, Matrix& dc,
            Eigen::VectorXd& dt) {
    double total = 0;
    const int count = curve.numSegments();
    for (int i = 0; i < count; ++i) {
        const double duration = curve.duration(i);
        const double inverse = 1.0 / std::pow(duration, 5);
        for (int dim = 0; dim < 2; ++dim) {
            const auto& c = dim == 0 ? curve.coeffsTheta() : curve.coeffsS();
            const double weight =
                dim == 0 ? config.weight_jerk_theta : config.weight_jerk_s;
            const double a = c(3, i);
            const double b = c(4, i);
            const double d = c(5, i);
            const double scale = weight * inverse;
            const int col = i + dim * count;
            dc(3, col) += scale * (72 * a + 144 * b + 240 * d);
            dc(4, col) += scale * (144 * a + 384 * b + 720 * d);
            dc(5, col) += scale * (240 * a + 720 * b + 1440 * d);
            const double energy =
                scale * (36 * a * a + 192 * b * b + 720 * d * d + 144 * a * b +
                         240 * a * d + 720 * b * d);
            dt[i] -= 5 * energy / duration;
            total += energy;
        }
    }
    return total;
}

// 对均值的梯度全局相同，先累加，再一次分发给所有时长。
double Balance(const Curve& curve, double lower, double upper, double weight,
               Eigen::VectorXd& dt) {
    const double mean = curve.totalDuration() / curve.numSegments();
    double shared = 0;
    double value = 0;
    for (int i = 0; i < curve.numSegments(); ++i) {
        const double t = curve.duration(i);
        const double lo = std::max(0.0, lower * mean - t);
        const double hi = std::max(0.0, t - upper * mean);
        value += weight * (lo * lo * lo + hi * hi * hi);
        dt[i] += 3 * weight * (hi * hi - lo * lo);
        shared += 3 * weight * (lower * lo * lo - upper * hi * hi);
    }
    dt.array() += shared / curve.numSegments();
    return value;
}

// 四个物理项共享同一组导数和梯形权重。
// 固定归一化系数时，k阶导数对时长的偏导为自身乘以-k/T。
double Physics(const BicycleKinematicsExtractor& kinematics, const Node& node,
               const std::array<double, 4>& weights, double quadrature,
               double duration, Eigen::Vector2d& first, Eigen::Vector2d& second,
               double& dt) {
    const auto& sample = node.sample;
    const auto penalties = kinematics.evaluatePenalties(
        {sample.d0.x(), sample.d1.x(), sample.d2.x(), sample.d0.y(),
         sample.d1.y(), sample.d2.y()});
    double value = 0;
    const auto add = [&](const ConstraintPenalty& penalty, double weight) {
        value += weight * penalty.penalty;
        const auto& grad = penalty.gradient;
        first += weight * Eigen::Vector2d(grad.d_theta_dot, grad.d_s_dot);
        second += weight * Eigen::Vector2d(grad.d_theta_ddot, grad.d_s_ddot);
    };
    add(penalties.velocity, weights[0]);
    add(penalties.acceleration, weights[1]);
    add(penalties.steer_angle, weights[2]);
    add(penalties.steer_rate, weights[3]);
    dt +=
        quadrature * (value - first.dot(sample.d1) - 2 * second.dot(sample.d2));
    first *= duration * quadrature;
    second *= duration * quadrature;
    return duration * quadrature * value;
}

// 一次转置解同时覆盖两个维度。分片时间项包含K对T的导数。
Eigen::VectorXd Project(const Curve& curve, const Matrix& dc,
                        const Eigen::VectorXd& dt, const Eigen::VectorXd& x,
                        const Grid& grid, int intervals,
                        std::optional<std::reference_wrapper<BoundaryGradient>> boundary = std::nullopt) {
    const int count = curve.numSegments();
    const Matrix adjoint = curve.solveAdjoint(dc);
    if (boundary) {
        for (int dim = 0; dim < 2; ++dim) {
            boundary->get().col(dim).head<3>() = adjoint.col(dim * count).head<3>();
            boundary->get().col(dim).tail<3>() = adjoint.col((dim + 1) * count - 1).tail<3>();
        }
    }
    const auto row = [&](int r, int i) {
        return Eigen::Vector2d(adjoint(r, i), adjoint(r, count + i));
    };
    Eigen::VectorXd gradient(x.size());
    for (int i = 0; i < count; ++i) {
        // 内节点是左段终值与右段初值两条约束的共同右端。
        if (i + 1 < count) {
            gradient.segment<2>(2 * i) = row(3, i) + row(2, i + 1);
        }
        const int base = (intervals + 1) * i;
        const auto& left = grid.nodes()[base].sample;
        const auto& right = grid.nodes()[base + intervals].sample;
        const auto high = curve.evaluateSegmentEndOrders34(i);
        double implicit = row(4, i).dot(right.d1) + 2 * row(5, i).dot(right.d2);
        if (i == 0) {
            implicit += row(1, 0).dot(left.d1) + 2 * row(2, 0).dot(left.d2);
        } else {
            implicit -= row(4, i - 1).dot(left.d1) +
                        2 * row(5, i - 1).dot(left.d2) +
                        3 * row(0, i).dot(high.start_order3) +
                        4 * row(1, i).dot(high.start_order4);
        }
        if (i + 1 < count) {
            implicit += 3 * row(0, i + 1).dot(high.end_order3) +
                        4 * row(1, i + 1).dot(high.end_order4);
        }
        const int time = 2 * (count - 1) + i;
        gradient[time] = (dt[i] + implicit / curve.duration(i)) *
                         Curve::TauToDurationDerivative(x[time]);
    }
    gradient[x.size() - 1] = row(3, count - 1).y();
    return gradient;
}

// 各位置的种子经W转置回传，外圆旋转还直接依赖节点航向。
// 速度对时间的显式项与积分权重的时间项抵消。
void DifferentiateNodes(const Curve& curve, const Grid& grid, Vectors seeds,
                        const Eigen::VectorXd& rotation,
                        const std::vector<int>& cusps,
                        const BicycleKinematicsExtractor& kinematics, bool pre,
                        Matrix& dc, Evaluation& result) {
    const auto& c = kinematics.config();
    const int n =
        pre ? c.pre_simpson_subintervals : c.solver_simpson_subintervals;
    const int m = (pre ? c.pre_physics_samples_per_segment
                       : c.solver_physics_samples_per_segment) -
                  1;
    const int count = curve.numSegments();
    const std::array<double, 4> weights{
        pre ? c.pre_weight_velocity : c.solver_weight_velocity,
        pre ? c.pre_weight_acceleration : c.solver_weight_acceleration,
        pre ? c.pre_weight_steer_angle : c.solver_weight_steer_angle,
        pre ? c.pre_weight_steer_rate : c.solver_weight_steer_rate};
    const Eigen::Vector2d cusp_weights(
        pre ? c.pre_weight_gear_cusp_theta : c.solver_weight_gear_cusp_theta,
        pre ? c.pre_weight_gear_cusp : c.solver_weight_gear_cusp);
    const auto sensitivity = grid.pullback(std::move(seeds));
    std::size_t next_cusp = 0;
    for (int i = 0; i < count; ++i) {
        const double duration = curve.duration(i);
        double& dt = result.explicit_time[i];
        for (int j = 0; j <= n; ++j) {
            const int k = i * (n + 1) + j;
            const auto& node = grid.nodes()[k];
            Eigen::Vector2d first = Eigen::Vector2d::Zero();
            Eigen::Vector2d second = Eigen::Vector2d::Zero();
            if (j % (n / m) == 0) {
                const double quadrature = (j == 0 || j == n ? 0.5 : 1.0) / m;
                result.terms[2] +=
                    Physics(kinematics, node, weights, quadrature, duration,
                            first, second, dt);
            }
            // 原模型只在换向左片末端加点罚。
            if (j == n && next_cusp < cusps.size() && cusps[next_cusp] == i) {
                const auto& rates = node.sample.d1;
                const Eigen::Vector2d weighted =
                    cusp_weights.cwiseProduct(rates);
                const double cost = weighted.dot(rates);
                result.terms[4] += cost;
                first += 2 * weighted;
                dt -= 2 * cost / duration;
                ++next_cusp;
            }
            const auto& force = sensitivity[k];
            const double heading = rotation[k] + node.velocity.x() * force.y() -
                                   node.velocity.y() * force.x();
            first.y() += node.direction.dot(force);
            Eigen::Matrix<double, 1, 6> basis, velocity, acceleration;
            Curve::DerivativeBasisRows012(static_cast<double>(j) / n, duration,
                                          &basis, &velocity, &acceleration);
            dc.col(i) += heading * basis.transpose() +
                         first.x() * velocity.transpose() +
                         second.x() * acceleration.transpose();
            dc.col(i + count) += first.y() * velocity.transpose() +
                                 second.y() * acceleration.transpose();
        }
    }
    if (next_cusp != cusps.size()) {
        throw std::invalid_argument("换向片号应递增且位于网格内");
    }
}

// 两阶段共用装配。预处理跟踪各段终点，主求解使用终端等式和避障。
template <typename TProblem>
Evaluation EvaluateCommon(
    const TProblem& problem, const BicycleKinematicsExtractor& kinematics,
    const Eigen::VectorXd& x, const MincoThetaSMultiplierState& state = {},
    std::optional<std::reference_wrapper<const MincoThetaSEsdfPenalty>> field =
        std::nullopt) {
    constexpr bool PRE =
        std::is_same_v<TProblem, MincoThetaSPreprocessorProblem>;
    const auto& c = kinematics.config();
    const int n =
        PRE ? c.pre_simpson_subintervals : c.solver_simpson_subintervals;
    const int m = (PRE ? c.pre_physics_samples_per_segment
                       : c.solver_physics_samples_per_segment) -
                  1;
    if (m < 1 || n < 2 || n % m || n % 2 ||
        c.discretization == ThetaDiscretization::BASELINE) {
        throw std::invalid_argument("共用求值器的离散化选项错误");
    }
    const auto capture = theta_trace::Active();
    const auto now = [&]() {
        return capture ? Clock::now() : Clock::time_point{};
    };
    const auto start = now();
    const int count = problem.numSegments();
    const auto curve = Build(problem.start, problem.end, count, x);
    const auto solved = now();
    const Grid grid(curve, problem.start_position, n,
                    c.discretization == ThetaDiscretization::SHARED);
    const auto sampled = now();
    Evaluation result;
    Matrix dc = Matrix::Zero(6, 2 * count);
    result.explicit_time = Eigen::VectorXd::Zero(count);
    Vectors seeds(grid.nodes().size(), Eigen::Vector2d::Zero());
    Eigen::VectorXd rotation = Eigen::VectorXd::Zero(seeds.size());
    if constexpr (PRE) {
        if (problem.track_positions.size() != static_cast<std::size_t>(count)) {
            throw std::invalid_argument("跟踪目标数量与分片不符");
        }
        for (int i = 0; i < count; ++i) {
            const int k = i * (n + 1) + n;
            const Eigen::Vector2d diff =
                grid.nodes()[k].position - problem.track_positions[i];
            result.terms[5] += c.weight_endpoint_track * diff.squaredNorm();
            seeds[k] = 2 * c.weight_endpoint_track * diff;
        }
    } else {
        result.terms[0] = Jerk(curve, c, dc, result.explicit_time);
        const Eigen::Vector2d lambda(state.lambda_x, state.lambda_y);
        const Eigen::Vector2d residual =
            grid.nodes().back().position - problem.target_position;
        result.terms[7] =
            0.5 * state.rho * (residual + lambda / state.rho).squaredNorm();
        seeds.back() = state.rho * residual + lambda;
    }
    const double time_weight = PRE ? c.pre_epsilon_time : c.solver_epsilon_time;
    result.terms[1] = time_weight * curve.totalDuration();
    result.explicit_time.array() += time_weight;
    result.terms[3] = Balance(
        curve,
        PRE ? c.pre_duration_balance_lower : c.solver_duration_balance_lower,
        PRE ? c.pre_duration_balance_upper : c.solver_duration_balance_upper,
        PRE ? c.pre_weight_duration_balance : c.solver_weight_duration_balance,
        result.explicit_time);
    const auto before_field = now();
    if constexpr (!PRE) {
        const auto& penalty = field.value().get();
        for (int i = 0; i < count; ++i) {
            for (int j = 0; j <= n; ++j) {
                const int k = i * (n + 1) + j;
                const auto& node = grid.nodes()[k];
                const auto pose =
                    penalty.evaluate(node.position.x(), node.position.y(),
                                     node.direction.x(), node.direction.y());
                const double fraction = (j == 0 || j == n ? 0.5 : 1.0) / n;
                const double weight = curve.duration(i) * fraction;
                result.terms[6] += weight * pose.cost;
                result.explicit_time[i] += fraction * pose.cost;
                seeds[k] += weight * pose.gradient.head<2>();
                rotation[k] = weight * pose.gradient.z();
            }
        }
    }
    const auto reverse = now();
    DifferentiateNodes(curve, grid, std::move(seeds), rotation,
                       problem.cusp_segment_indices, kinematics, PRE, dc,
                       result);
    result.gradient = Project(curve, dc, result.explicit_time, x, grid, n);
    const auto end = now();
    result.cost.esdf_penalty = result.terms[6];
    result.cost.minco_theta_s_terminal = result.terms[7];
    result.cost.j_s_prime =
        std::accumulate(result.terms.begin(), result.terms.end() - 1, 0.0);
    result.cost.total = result.cost.j_s_prime + result.terms[7];
    if (!std::isfinite(result.cost.total) || !result.gradient.allFinite()) {
        throw std::domain_error("代价或约化梯度非有限");
    }
    if (capture) {
        auto& trace = capture->get();
        if (!trace.rounds.empty()) {
            trace.rounds.back().terms = result.terms;
        }
        auto& profile = trace.profiles[PRE ? 0 : 1];
        ++profile.calls;
        profile.build += solved - start;
        profile.sample += sampled - solved;
        profile.field += reverse - before_field;
        profile.reverse += end - reverse;
        profile.total += end - start;
    }
    return result;
}
}

Eigen::VectorXd ProjectWithBoundary(
    const Curve& curve, const Matrix& dc, const Eigen::VectorXd& dt,
    const Eigen::VectorXd& x, const Grid& grid, int intervals, BoundaryGradient& boundary) {
    const int count = curve.numSegments();
    if (count < 1 || dc.cols() != 2LL * count || dt.size() != count ||
        x.size() != 3LL * count - 1 || intervals < 2 ||
        grid.nodes().size() != static_cast<std::size_t>(count) * (intervals + 1LL)) {
        throw std::invalid_argument("边界投影维度不匹配");
    }
    return Project(curve, dc, dt, x, grid, intervals, std::ref(boundary));
}

Eigen::VectorXd Pack(const Vectors& points,
                     const std::vector<double>& durations, double final_arc) {
    if (durations.empty() || points.size() != durations.size() - 1 ||
        durations.size() > std::numeric_limits<int>::max() / 3) {
        throw std::invalid_argument("时长和内部航点数量不匹配");
    }
    const int count = static_cast<int>(durations.size());
    Eigen::VectorXd x(3 * count - 1);
    for (int i = 0; i < count; ++i) {
        if (i + 1 < count) {
            x.segment<2>(2 * i) = points[i];
        }
        x[2 * (count - 1) + i] = Curve::DurationToTau(durations[i]);
    }
    x[x.size() - 1] = final_arc;
    if (!x.allFinite()) {
        throw std::invalid_argument("初始变量非有限");
    }
    return x;
}

Curve Build(const MincoThetaSBoundaryCondition2d& start,
            MincoThetaSBoundaryCondition2d end, int count,
            const Eigen::VectorXd& x) {
    if (count < 1 || x.size() != 3LL * count - 1 || !x.allFinite()) {
        throw std::invalid_argument("变量维数或取值非法");
    }
    Vectors waypoints;
    waypoints.reserve(count - 1);
    std::vector<double> durations;
    durations.reserve(count);
    for (int i = 0; i < count; ++i) {
        if (i + 1 < count) {
            waypoints.emplace_back(x[2 * i], x[2 * i + 1]);
        }
        durations.push_back(Curve::TauToDuration(x[2 * (count - 1) + i]));
    }
    end.s.pos = x[x.size() - 1];
    Curve curve;
    curve.setTrajectory(start, end, waypoints, durations);
    return curve;
}

Evaluation Evaluate(const MincoThetaSPreprocessorProblem& problem,
                    const BicycleKinematicsExtractor& kinematics,
                    const Eigen::VectorXd& x) {
    return EvaluateCommon(problem, kinematics, x);
}

Evaluation Evaluate(const MincoThetaSSolverProblem& problem,
                    const BicycleKinematicsExtractor& kinematics,
                    const Eigen::VectorXd& x,
                    const MincoThetaSEsdfPenalty& field,
                    const MincoThetaSMultiplierState& state) {
    // 地图可由调用方独立提供，罚权随外层迭代变化。
    // 在构建轨迹前校验本次输入，避免将配置错误误报为数值失败。
    if (field.config().discretization != kinematics.config().discretization) {
        throw std::invalid_argument("地图与运动学离散化不一致");
    }
    if (!std::isfinite(state.rho) || state.rho <= 0.0) {
        throw std::invalid_argument("终端罚权必须为正有限值");
    }
    return EvaluateCommon(problem, kinematics, x, state, std::cref(field));
}
}
