#include "spatial_optimizer.h"

#include <LBFGSpp/BFGSMat.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <unsupported/Eigen/AutoDiff>

#include "spatial_obstacles.h"
#include "spatial_system.h"

namespace apa_post_processor {
namespace {
using Point = Eigen::Vector2d;
using Vector = Eigen::VectorXd;
using Matrix = BlockTridiagonalSolver::BlockMatrix;
using Differential = Eigen::AutoDiffScalar<Eigen::Matrix<double, 6, 1>>;

// 曲率由实车转角给定，参数端点单位伸缩率。
SpatialBoundary Boundary(const SpatialEnd& end, double base) {
    const double angle = end.steer.value_or(0);
    if (!(std::abs(angle) < M_PI_2)) {
        throw std::domain_error("转角越出正切主支");
    }
    return {end.position, end.heading, std::tan(angle) / base};
}

// 按弧长精确积分车头方向，零曲率使用直线极限。
SpatialSample ArcSample(const SpatialSegment& segment, double s) {
    const auto& start = segment.start;
    const double k = start.curvature;
    const double half = segment.gear * k * s / 2;
    const double chord =
        segment.gear * s * (half == 0 ? 1 : std::sin(half) / half);
    const double psi = start.heading + 2 * half;
    const Point tangent(std::cos(psi), std::sin(psi));
    const Point normal(-tangent.y(), tangent.x());
    const Point position =
        start.position + chord * Point(std::cos(start.heading + half),
                                       std::sin(start.heading + half));
    return {position,
            segment.gear * tangent,
            k * normal,
            -segment.gear * k * k * tangent,
            s,
            1,
            std::atan2(tangent.y(), tangent.x()),
            segment.gear * k,
            k,
            std::atan(segment.wheelbase * k),
            0};
}

// 解析候选需逐点核验，不使用场景名称。几何容差不作用于曲率硬限。
std::optional<SpatialCandidate> Preserve(const SpatialProblem& problem) {
    SpatialCandidate result;
    result.cost = 0;
    result.segments.reserve(problem.legs.size());
    for (const auto& leg : problem.legs) {
        if (!leg.arc_curvature || leg.observations.size() < 3) {
            return std::nullopt;
        }
        const double k = *leg.arc_curvature;
        const double angle = std::atan(problem.wheelbase * k);
        const auto matches = [&](const SpatialEnd& end) {
            return !end.steer ||
                   (end.fixed ? *end.steer == angle
                              : std::abs(*end.steer - angle) < 1e-10);
        };
        if (!(std::abs(k) <= std::tan(problem.limit) / problem.wheelbase) ||
            !matches(leg.start) || !matches(leg.finish)) {
            return std::nullopt;
        }
        if (!result.segments.empty()) {
            const auto& previous = result.segments.back();
            if (!problem.legs[result.segments.size() - 1].resteer &&
                previous.finish.curvature != k) {
                return std::nullopt;
            }
        }
        SpatialSegment segment{leg.gear,
                               0,
                               problem.wheelbase,
                               {leg.start.position, leg.start.heading, k},
                               {leg.finish.position, leg.finish.heading, k},
                               std::nullopt,
                               {}};
        // 检验原始位姿、实际弧长及所有内点，保留完整绕转信息。
        const auto& samples = leg.observations;
        double length = 0;
        for (size_t i = 0; i < samples.size(); ++i) {
            if (i > 0) {
                const auto delta = samples[i] - samples[i - 1];
                const double half = delta.z() / 2;
                length += delta.head<2>().norm() *
                          (half == 0 ? 1 : half / std::sin(half));
            }
            const auto expected = ArcSample(segment, length);
            if (!samples[i].allFinite() ||
                (expected.position - samples[i].head<2>()).norm() > 1e-9 ||
                std::abs(std::remainder(expected.heading - samples[i].z(),
                                        2 * M_PI)) > 1e-10) {
                return std::nullopt;
            }
        }
        for (size_t i = 0; i < leg.widths.size(); ++i) {
            segment.length += leg.widths[i];
            const auto expected = ArcSample(segment, segment.length);
            const auto& target =
                i < leg.points.size() ? leg.points[i] : leg.finish.position;
            if ((expected.position - target).norm() > 1e-9) {
                return std::nullopt;
            }
        }
        if (!std::isfinite(length) ||
            std::abs(segment.length - length) > 1e-9 ||
            segment.length > leg.max_length ||
            std::abs(std::remainder(
                ArcSample(segment, length).heading - leg.finish.heading,
                2 * M_PI)) > 1e-10) {
            return std::nullopt;
        }
        segment.check.status = SpatialStatus::FEASIBLE;
        segment.check.min_h = 1;
        segment.check.peak_curvature = std::abs(k);
        segment.check.peak_steer = std::abs(angle);
        segment.check.excess = 0;
        segment.check.end = 0;
        result.cost += segment.length * (1 + 4 * k * k);
        result.segments.push_back(std::move(segment));
    }
    result.feasible = true;
    return result;
}

// 给局部六个导数分量播种，避免按全局变量扩展微分维度。
Differential Density(const SpatialPiece& piece, double z, double base,
                     double limit, Differential& h) {
    std::array<Differential, 6> values;
    for (int order = 1; order <= 3; ++order) {
        const Point derivative = piece.derivative(z, order);
        for (int axis = 0; axis < 2; ++axis) {
            const int index = 2 * (order - 1) + axis;
            values[index] = Differential(derivative[axis], 6, index);
        }
    }
    const auto& [x, y, a, b, c, d] = values;
    h = sqrt(x * x + y * y);
    if (!(h.value() > SpatialCurve::MIN_H)) {
        throw std::domain_error("求积点非正则");
    }
    // 曲率和转角导数均取平方，挡位符号在代价中抵消。
    const Differential k = (x * b - y * a) / (h * h * h);
    const Differential dk =
        ((x * d - y * c) / (h * h * h) - 3 * k * (x * a + y * b) / (h * h));
    const Differential rate = base * dk / (h * (1 + base * base * k * k));
    Differential density = 1 + 4 * k * k + 0.2 * rate * rate;
    const Differential excess = abs(k) - std::tan(limit) / base;
    if (excess.value() > 0) {
        density += 1000 * excess * excess;
    }
    // 共用同一缺口判断和计价，阈值处代价与一阶导连续。
    const Differential deficit = 0.5 - h;
    if (deficit.value() > 0) {
        density += 1000 * deficit * deficit;
    }
    return density * h;
}

// 固定梯形节点累加代价和系数导数，再解一次双坐标伴随。
Matrix Adjoint(const SpatialLeg& leg, const SpatialCurve& curve, double base,
               double limit, double& cost,
               const std::shared_ptr<const SpatialObstacles>& obstacles) {
    const int count = static_cast<int>(leg.widths.size());
    Matrix partial = Matrix::Zero(6, 2 * count);
    Matrix length_partial = Matrix::Zero(6, 2 * count);
    double length = 0;
    constexpr int GRID = 16;
    for (int i = 0; i < count; ++i) {
        const auto& piece = curve.pieces()[i];
        for (int j = 0; j <= GRID; ++j) {
            const double z = double(j) / GRID;
            const double weight =
                piece.width / GRID * ((j == 0 || j == GRID) ? 0.5 : 1);
            Differential h;
            auto term = Density(piece, z, base, limit, h);
            if (obstacles) {
                SpatialSample sample{};
                sample.position = piece.derivative(z, 0);
                const Point v = piece.derivative(z, 1);
                sample.heading = std::atan2(leg.gear * v.y(), leg.gear * v.x());
                const auto penalty = obstacles->penalty(sample);
                // h的微分和航向对切向量的微分分别累加。
                term += h * penalty.cost;
                term.derivatives().head<2>() +=
                    Point(-v.y(), v.x()) * (penalty.gradient.z() / h.value());
                const auto basis = spatial_detail::Basis(z, 0, piece.width);
                for (int axis = 0; axis < 2; ++axis) {
                    partial.col(axis * count + i) += weight * h.value() *
                                                     penalty.gradient[axis] *
                                                     basis.transpose();
                }
            }
            cost += weight * term.value();
            length += weight * h.value();
            for (int order = 1; order <= 3; ++order) {
                const auto row = spatial_detail::Basis(z, order, piece.width);
                for (int axis = 0; axis < 2; ++axis) {
                    const int index = axis * count + i;
                    partial.col(index) +=
                        weight * term.derivatives()[2 * (order - 1) + axis] *
                        row.transpose();
                    if (order == 1) {
                        length_partial.col(index) +=
                            weight * h.derivatives()[axis] * row.transpose();
                    }
                }
            }
        }
    }
    if (length > leg.max_length) {
        const double excess = length - leg.max_length;
        cost += 1000 * excess * excess;
        partial += 2000 * excess * length_partial;
    }
    return spatial_detail::Factor(leg.widths).solveTranspose(partial);
}

// 每段两个端点对位姿和转角的贡献加到全局共享列。
void Accumulate(const SpatialEnd& end, int gear, double base, int pose,
                int angle, const Point& position, const Point& first,
                const Point& second, Vector& gradient) {
    const Point tangent(std::cos(end.heading), std::sin(end.heading));
    const Point normal(-tangent.y(), tangent.x());
    const double k = Boundary(end, base).curvature;
    if (pose >= 0) {
        gradient.segment<2>(pose) += position;
        gradient[pose + 2] +=
            gear * first.dot(normal) - k * second.dot(tangent);
    }
    if (angle >= 0) {
        gradient[angle] +=
            second.dot(normal) * (1 + base * base * k * k) / base;
    }
}
}

SpatialOptimizer::SpatialOptimizer(SpatialProblem problem,
                                   SpatialOptions options)
    : problem_(std::move(problem)), options_(options) {
    auto& legs = problem_.legs;
    if (legs.empty() ||
        !(problem_.wheelbase > 0 && std::isfinite(problem_.wheelbase)) ||
        !(problem_.limit > 0 && problem_.limit < M_PI_2) ||
        options.iterations < 0 || options.trials < 1 ||
        !(options.armijo > 0 && options.armijo < 1)) {
        throw std::invalid_argument("几何问题或预算非法");
    }
    indices_.reserve(legs.size());
    std::vector<double> values;
    size_t capacity = 5 * legs.size();
    for (const auto& leg : legs) {
        capacity += 2 * leg.points.size();
    }
    values.reserve(capacity);
    const auto angle = [&](const SpatialEnd& end) {
        if (end.fixed) {
            return -1;
        }
        values.push_back(end.steer.value_or(0));
        return static_cast<int>(values.size() - 1);
    };
    for (size_t i = 0; i < legs.size(); ++i) {
        auto& leg = legs[i];
        const auto location = [i]() { return "段 " + std::to_string(i); };
        const auto junction = [&]() {
            return location() + " → 段 " + std::to_string(i + 1);
        };
        const auto valid = [](const SpatialEnd& end) {
            return end.position.allFinite() && std::isfinite(end.heading) &&
                   (!end.fixed || end.steer) &&
                   std::abs(end.steer.value_or(0)) < M_PI_2;
        };
        if (!valid(leg.start) || !valid(leg.finish) || !(leg.max_length > 0) ||
            leg.points.size() + 1 != leg.widths.size() ||
            (leg.gear != 1 && leg.gear != -1)) {
            throw std::invalid_argument(location() + " 边界、方向或维数非法");
        }
        for (double width : leg.widths) {
            if (!(width > 0 && std::isfinite(width))) {
                throw std::invalid_argument(location() + " 非法片宽");
            }
        }
        // 交界约束在参数化阶段消去，不另加位姿一致性罚。
        const int start = i == 0 ? -1 : indices_.back()[1];
        int finish = -1;
        if (i + 1 < legs.size()) {
            auto& next = legs[i + 1];
            if (!valid(next.start) || leg.gear == next.gear ||
                (next.start.position - leg.finish.position).norm() > 1e-9 ||
                std::abs(std::remainder(next.start.heading - leg.finish.heading,
                                        2 * M_PI)) > 1e-9) {
                throw std::invalid_argument(junction() + " 交界不连续");
            }
            next.start.position = leg.finish.position;
            next.start.heading = leg.finish.heading;
            if (options.move_junctions) {
                finish = static_cast<int>(values.size());
                values.insert(values.end(),
                              {leg.finish.position.x(), leg.finish.position.y(),
                               leg.finish.heading});
            }
            if (!leg.resteer) {
                auto& a = leg.finish;
                auto& b = next.start;
                if (a.fixed && b.fixed && a.steer != b.steer) {
                    throw std::invalid_argument(junction() + " 保持转角硬冲突");
                }
                if (!a.fixed && !b.fixed && a.steer && b.steer) {
                    a.steer = (*a.steer + *b.steer) / 2;
                } else if (b.fixed || !a.steer) {
                    a.steer = b.steer;
                }
                a.fixed = a.fixed || b.fixed;
                b.steer = a.steer;
                b.fixed = a.fixed;
            }
        }
        const int points = static_cast<int>(values.size());
        for (const auto& point : leg.points) {
            if (!point.allFinite()) {
                throw std::invalid_argument(location() + " 内点非有限");
            }
            values.insert(values.end(), {point.x(), point.y()});
        }
        const int in = i > 0 && !legs[i - 1].resteer ? indices_.back()[4]
                                                     : angle(leg.start);
        indices_.push_back({start, finish, points, in, angle(leg.finish)});
    }
    initial_ = Eigen::Map<const Vector>(values.data(), values.size());
}

SpatialProblem SpatialOptimizer::decode(const Vector& variables) const {
    if (variables.size() != initial_.size() || !variables.allFinite()) {
        throw std::invalid_argument("优化变量非法");
    }
    auto result = problem_;
    for (size_t i = 0; i < indices_.size(); ++i) {
        auto& leg = result.legs[i];
        const auto [start, finish, points, in, out] = indices_[i];
        const auto update = [&](SpatialEnd& end, int pose, int angle) {
            if (pose >= 0) {
                end.position = variables.segment<2>(pose);
                end.heading = variables[pose + 2];
            }
            if (angle >= 0) {
                end.steer = variables[angle];
            }
        };
        update(leg.start, start, in);
        update(leg.finish, finish, out);
        for (size_t j = 0; j < leg.points.size(); ++j) {
            leg.points[j] = variables.segment<2>(points + 2 * j);
        }
    }
    return result;
}

double SpatialOptimizer::objective(const Vector& variables,
                                   Vector& gradient) const {
    const auto problem = this->decode(variables);
    const double base = problem.wheelbase;
    gradient = Vector::Zero(variables.size());
    double cost = 0;
    for (size_t i = 0; i < indices_.size(); ++i) {
        const auto& leg = problem.legs[i];
        const SpatialCurve curve(leg.gear, base, problem.limit, leg.widths,
                                 leg.points, Boundary(leg.start, base),
                                 Boundary(leg.finish, base));
        const Matrix lambda =
            Adjoint(leg, curve, base, problem.limit, cost, obstacles_);
        const int count = static_cast<int>(leg.widths.size());
        const auto value = [&](int row, int col) {
            return Point(lambda(row, col), lambda(row, col + count));
        };
        const auto [start, finish, points, in, out] = indices_[i];
        Accumulate(leg.start, leg.gear, base, start, in, value(0, 0),
                   value(1, 0), value(2, 0), gradient);
        Accumulate(leg.finish, leg.gear, base, finish, out, value(3, count - 1),
                   value(4, count - 1), value(5, count - 1), gradient);
        for (int j = 1; j < count; ++j) {
            gradient.segment<2>(points + 2 * (j - 1)) =
                value(3, j - 1) + value(2, j);
        }
    }
    if (!std::isfinite(cost) || !gradient.allFinite()) {
        throw std::overflow_error("非有限目标或梯度");
    }
    return cost;
}

SpatialSample SpatialSegment::atLength(double distance) const {
    if (!(distance >= 0 && distance <= length)) {
        throw std::out_of_range("段内弧长越界");
    }
    if (!polynomial) {
        return ArcSample(*this, distance);
    }
    const auto& curve = polynomial.value();
    double lower = 0;
    double upper = 0;
    for (const auto& piece : curve.pieces()) {
        upper += piece.width;
    }
    if (distance == 0 || distance == length) {
        return curve.evaluate(distance == 0 ? 0 : upper);
    }
    // 只对已验证的正则段反演，单调弧长允许跨片二分。
    for (int i = 0; i < 55; ++i) {
        const double mid = (lower + upper) / 2;
        if (curve.evaluate(mid).length < distance) {
            lower = mid;
        } else {
            upper = mid;
        }
    }
    return curve.evaluate(upper);
}

SpatialCandidate SpatialOptimizer::inspect(const Vector& variables,
                                           double cost) const {
    const auto problem = this->decode(variables);
    SpatialCandidate result;
    result.cost = cost;
    result.variables = variables;
    result.segments.reserve(problem.legs.size());
    for (const auto& leg : problem.legs) {
        const auto start = Boundary(leg.start, problem.wheelbase);
        const auto finish = Boundary(leg.finish, problem.wheelbase);
        SpatialCurve curve(leg.gear, problem.wheelbase, problem.limit,
                           leg.widths, leg.points, start, finish);
        const auto check = curve.check();
        const double length = curve
                                  .evaluate(std::accumulate(
                                      leg.widths.begin(), leg.widths.end(), 0.))
                                  .length;
        if (result.failure.empty() &&
            (check.status != SpatialStatus::FEASIBLE ||
             length > leg.max_length)) {
            const auto index = std::to_string(result.segments.size());
            if (check.status == SpatialStatus::FEASIBLE) {
                result.failure = "length " + index;
            } else {
                constexpr std::array STATUS = {"FEASIBLE", "SINGULAR", "EXCESS",
                                               "UNRESOLVED"};
                result.failure = "geometry " + index + " " +
                                 STATUS.at(static_cast<size_t>(check.status));
            }
        }
        result.segments.push_back({leg.gear, length, problem.wheelbase, start,
                                   finish, std::move(curve), check});
    }
    result.feasible = result.failure.empty() && std::isfinite(cost);
    return result;
}

SpatialResult SpatialOptimizer::solve() const {
    SpatialResult result;
    if (auto original = Preserve(problem_)) {
        result.original = *original;
        result.selected = *original;
        result.choice = SpatialChoice::ORIGINAL;
        result.stop = SpatialStop::PRESERVED;
        return result;
    }
    Vector x = initial_, gradient;
    double cost = std::numeric_limits<double>::infinity();
    try {
        cost = this->objective(x, gradient);
    } catch (const std::domain_error&) {
        result.stop = SpatialStop::INVALID;
        result.original = this->inspect(x, cost);
        return result;
    }
    result.original = this->inspect(x, cost);
    // 求积点可能漏掉内部折返。逐段检查，避免前段超限遮蔽后段退化。
    for (const auto& segment : result.original.segments) {
        const auto status = segment.check.status;
        if (status == SpatialStatus::SINGULAR ||
            status == SpatialStatus::UNRESOLVED) {
            result.stop = SpatialStop::INVALID;
            return result;
        }
    }
    result.last = result.original;
    if (result.original.feasible) {
        result.selected = result.original;
        result.choice = SpatialChoice::ORIGINAL;
    }
    if (x.size() == 0) {
        result.stop = SpatialStop::FIXED;
        return result;
    }
    LBFGSpp::BFGSMat<double> memory;
    memory.reset(static_cast<int>(x.size()), 8);
    while (result.accepted < options_.iterations) {
        if (gradient.lpNorm<Eigen::Infinity>() <= 1e-7) {
            result.stop = SpatialStop::GRADIENT;
            break;
        }
        Vector direction;
        memory.apply_Hv(gradient, -1, direction);
        const double slope = gradient.dot(direction);
        if (!(slope < 0 && std::isfinite(slope))) {
            result.stop = SpatialStop::LINE_SEARCH;
            break;
        }
        double step = std::min(1., 1 / direction.norm());
        bool accepted = false;
        for (int trial = 0; trial < options_.trials; ++trial, step *= 0.5) {
            const Vector next = x + step * direction;
            if (!next.allFinite()) {
                continue;
            }
            Vector derivative;
            double value;
            try {
                value = this->objective(next, derivative);
            } catch (const std::domain_error&) {
                continue;
            } catch (const std::overflow_error&) {
                continue;
            }
            if (value > cost + options_.armijo * step * slope) {
                result.rejected_cost = std::min(result.rejected_cost, value);
                continue;
            }
            // 只有满足充分下降的点才能参与交付比较。
            const Vector delta = next - x;
            const Vector change = derivative - gradient;
            if (delta.dot(change) > 1e-12 * delta.norm() * change.norm()) {
                memory.add_correction(delta, change);
            }
            result.last = this->inspect(next, value);
            if (result.last.feasible && value < result.selected.cost) {
                result.selected = result.last;
                result.choice = SpatialChoice::OPTIMIZED;
            }
            accepted = true;
            ++result.accepted;
            const bool stalled =
                cost - value <= 1e-12 * std::max(1., std::abs(cost));
            x = next;
            cost = value;
            gradient = derivative;
            if (stalled) {
                result.stop = SpatialStop::STAGNATION;
                return result;
            }
            break;
        }
        // 线搜索失败后保留此前接受的结果，禁止返回最后一次试探。
        if (!accepted) {
            result.stop = SpatialStop::LINE_SEARCH;
            break;
        }
    }
    return result;
}
}
