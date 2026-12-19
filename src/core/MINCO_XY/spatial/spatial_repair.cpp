#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

#include "spatial_obstacles.h"
#include "spatial_system.h"

namespace apa_post_processor {
namespace {
using Point = Eigen::Vector2d;
using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;
using Solver = BlockTridiagonalSolver;

// 同一组固定片宽，按x、y和全局变量分组求系数灵敏度。
Matrix Sensitivity(const SpatialLeg& leg, double base,
                   const std::array<int, 5>& indices, int size) {
    const auto [start, finish, points, in, out] = indices;
    const int count = static_cast<int>(leg.widths.size());
    Solver::BlockMatrix rhs = Solver::BlockMatrix::Zero(6, 2 * size * count);
    const auto set = [&](int piece, int row, int variable,
                         const Point& derivative) {
        for (int axis = 0; axis < 2; ++axis) {
            rhs(row, (axis * size + variable) * count + piece) =
                derivative[axis];
        }
    };
    const auto boundary = [&](const SpatialEnd& end, int pose, int angle,
                              int piece, int row) {
        const Point tangent(std::cos(end.heading), std::sin(end.heading));
        const Point normal(-tangent.y(), tangent.x());
        const double steering = std::tan(end.steer.value_or(0));
        if (pose >= 0) {
            set(piece, row, pose, Point::UnitX());
            set(piece, row, pose + 1, Point::UnitY());
            set(piece, row + 1, pose + 2, leg.gear * normal);
            set(piece, row + 2, pose + 2, -steering / base * tangent);
        }
        if (angle >= 0) {
            set(piece, row + 2, angle,
                (1 + steering * steering) / base * normal);
        }
    };
    boundary(leg.start, start, in, 0, 0);
    boundary(leg.finish, finish, out, count - 1, 3);
    for (int i = 1; i < count; ++i) {
        for (int axis = 0; axis < 2; ++axis) {
            const int variable = points + 2 * (i - 1) + axis;
            set(i - 1, 3, variable, Point::Unit(axis));
            set(i, 2, variable, Point::Unit(axis));
        }
    }
    const auto solution = spatial_detail::Factor(leg.widths).solve(rhs);
    return Eigen::Map<const Matrix>(solution.data(), 6 * count, 2 * size);
}
}

// 只在违反软内缩界时激活残差。网格用于搜索，最终用独立闭区间裁决。
double AvoidanceOptimizer::linearize(const Vector& x, Matrix& jacobian,
                                     Vector& residual) const {
    const auto problem = this->decode(x);
    constexpr int GRID = 32;
    const int size = static_cast<int>(x.size());
    int capacity = 0;
    for (const auto& leg : problem.legs) {
        capacity += static_cast<int>(leg.widths.size()) * (GRID + 1) * 3;
    }
    jacobian.resize(capacity, size);
    residual.resize(capacity);
    int row = 0;
    const double limit = 0.975 * std::tan(problem.limit) / problem.wheelbase;
    for (size_t index = 0; index < problem.legs.size(); ++index) {
        const auto& leg = problem.legs[index];
        const auto end = [&](const SpatialEnd& point) {
            const double angle = point.steer.value_or(0);
            if (std::abs(angle) >= M_PI_2) {
                throw std::domain_error("试探转角越界");
            }
            return SpatialBoundary{point.position, point.heading,
                                   std::tan(angle) / problem.wheelbase};
        };
        const SpatialCurve curve(leg.gear, problem.wheelbase, problem.limit,
                                 leg.widths, leg.points, end(leg.start),
                                 end(leg.finish));
        const auto derivatives =
            Sensitivity(leg, problem.wheelbase, indices_[index], size);
        for (size_t i = 0; i < leg.widths.size(); ++i) {
            const auto& piece = curve.pieces()[i];
            for (int j = 0; j <= GRID; ++j) {
                const double z = double(j) / GRID;
                const Point v = piece.derivative(z, 1);
                const Point a = piece.derivative(z, 2);
                const double h = v.norm();
                if (!(h > SpatialCurve::MIN_H)) {
                    throw std::domain_error("修复试探退化");
                }
                const Point normal(-v.y(), v.x());
                const double scale = leg.gear / (h * h * h);
                const double k = scale * normal.dot(a);
                SpatialSample sample{};
                sample.position = piece.derivative(z, 0);
                sample.heading = std::atan2(leg.gear * v.y(), leg.gear * v.x());
                const auto gap = obstacles_->clearance(sample);
                // 从位移、切向和二阶导的偏导构造一行全局雅可比。
                const auto add = [&](double error, const Point& position,
                                     const Point& first, const Point& second) {
                    if (error <= 0) {
                        return;
                    }
                    residual[row] = error;
                    jacobian.row(row).setZero();
                    for (int axis = 0; axis < 2; ++axis) {
                        const auto weights =
                            (position[axis] *
                                 spatial_detail::Basis(z, 0, piece.width) +
                             first[axis] *
                                 spatial_detail::Basis(z, 1, piece.width) +
                             second[axis] *
                                 spatial_detail::Basis(z, 2, piece.width))
                                .eval();
                        jacobian.row(row).noalias() +=
                            weights *
                            derivatives.block(6 * i, axis * size, 6, size);
                    }
                    ++row;
                };
                const double sign = k >= 0 ? 1 : -1;
                add(std::abs(k) - limit, Point::Zero(),
                    sign * (scale * Point(a.y(), -a.x()) - 3 * k * v / (h * h)),
                    sign * scale * normal);
                add(0.55 - h, Point::Zero(), -v / h, Point::Zero());
                add(0.04 - gap.margin, -gap.gradient.head<2>(),
                    -gap.gradient.z() * normal / (h * h), Point::Zero());
            }
        }
    }
    jacobian.conservativeResize(row, size);
    residual.conservativeResize(row);
    return residual.squaredNorm();
}

SpatialResult AvoidanceOptimizer::plan() const {
    auto result = this->solve();
    const auto safe = [&](const SpatialCandidate& candidate) {
        return candidate.feasible &&
               obstacles_->sweep(candidate).status == SweepStatus::CLEAR;
    };
    if (safe(result.selected)) {
        return result;
    }
    result.choice = SpatialChoice::FAILED;
    result.selected = {};
    if (safe(result.original)) {
        result.selected = result.original;
        result.choice = SpatialChoice::ORIGINAL;
        return result;
    }
    if (!initial_.size() || result.stop == SpatialStop::INVALID) {
        return result;
    }
    // 阻尼高斯牛顿以独立硬限复验为退出条件，回溯只接受残差下降点。
    Vector x = initial_, residual;
    Matrix jacobian;
    double loss = this->linearize(x, jacobian, residual);
    double damping = 1e-3;
    for (int iteration = 0; iteration < options_.iterations && loss > 1e-18;
         ++iteration) {
        Matrix system = jacobian.transpose() * jacobian;
        system.diagonal().array() += damping;
        const Vector step =
            system.ldlt().solve(-jacobian.transpose() * residual);
        bool accepted = false;
        for (double alpha = 1; alpha >= 1. / 64; alpha *= 0.5) {
            const Vector trial = x + alpha * step;
            Matrix next_jacobian;
            Vector next_residual, gradient;
            try {
                const double next =
                    this->linearize(trial, next_jacobian, next_residual);
                if (!(next < loss)) {
                    continue;
                }
                result.last =
                    this->inspect(trial, this->objective(trial, gradient));
                ++result.accepted;
                if (safe(result.last)) {
                    result.selected = result.last;
                    result.choice = SpatialChoice::OPTIMIZED;
                    result.stop = SpatialStop::REPAIRED;
                    return result;
                }
                x = trial;
                jacobian.swap(next_jacobian);
                residual.swap(next_residual);
                loss = next;
                accepted = true;
                break;
            } catch (const std::domain_error&) {
                continue;
            }
        }
        damping = accepted ? std::max(1e-6, damping * 0.5) : damping * 10;
        if (damping > 1e6) {
            break;
        }
    }
    return result;
}
}
