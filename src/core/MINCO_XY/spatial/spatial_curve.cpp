#include "spatial_curve.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "spatial_system.h"

namespace apa_post_processor {
namespace spatial_detail {
using Solver = BlockTridiagonalSolver;
using Point = Eigen::Vector2d;

// 局部幂基按u求导，装配和求值共用同一尺度。
Eigen::Matrix<double, 1, 6> Basis(double z, int order, double width) {
    Eigen::Matrix<double, 1, 6> row = Eigen::Matrix<double, 1, 6>::Zero();
    double power = 1;
    for (int i = order; i <= 5; ++i) {
        double weight = power;
        for (int j = 0; j < order; ++j) {
            weight *= (i - j) / width;
        }
        row[i] = weight;
        power *= z;
    }
    if (!row.allFinite()) {
        throw std::overflow_error("空间导数尺度溢出");
    }
    return row;
}

Solver Factor(const std::vector<double>& widths) {
    const int count = static_cast<int>(widths.size());
    std::vector<Solver::Block> diagonal(count),
        lower(count - 1, Solver::Block::Zero()),
        upper(count - 1, Solver::Block::Zero());
    for (int i = 0; i < count; ++i) {
        const double width = widths[i];
        auto& block = diagonal[i];
        if (i == 0) {
            for (int j = 0; j < 3; ++j) {
                block.row(j) = Basis(0, j, width);
            }
        } else {
            block.row(2) = Basis(0, 0, width);
            for (int j = 0; j < 2; ++j) {
                block.row(j) = -Basis(0, j + 3, width);
                lower[i - 1].row(j) = Basis(1, j + 3, widths[i - 1]);
                upper[i - 1].row(j + 4) = -Basis(0, j + 1, width);
            }
        }
        // 后三行是右端位置及一、二阶导数约束。
        for (int j = 0; j < 3; ++j) {
            block.row(j + 3) = Basis(1, j, width);
        }
    }
    Solver solver;
    solver.factorize(lower, diagonal, upper);
    return solver;
}
}
using spatial_detail::Basis;
using spatial_detail::Solver;
namespace {
using Point = Eigen::Vector2d;
// 边界三行依次为位置、切向量和二阶导，法向项不随挡位翻转。
Eigen::Matrix<double, 3, 2> BoundaryRows(const SpatialBoundary& boundary,
                                         int gear) {
    const auto& [position, heading, curvature, h, dh] = boundary;
    if (!(h > 0)) {
        throw std::invalid_argument("端点h须为正");
    }
    const Point tangent(std::cos(heading), std::sin(heading));
    const Point normal(-tangent.y(), tangent.x());
    Eigen::Matrix<double, 3, 2> rows;
    rows.row(0) = position.transpose();
    rows.row(1) = gear * h * tangent.transpose();
    rows.row(2) =
        (gear * dh * tangent + h * h * curvature * normal).transpose();
    if (!rows.allFinite()) {
        throw std::invalid_argument("非有限边界");
    }
    return rows;
}

// 对给定局部区间做八点Gauss积分，成对利用节点对称性。
double Gauss(const SpatialPiece& piece, double left, double right) {
    constexpr double NODES[] = {0.1834346424956498, 0.525532409916329,
                                0.7966664774136267, 0.9602898564975363};
    constexpr double WEIGHTS[] = {0.362683783378362, 0.3137066458778873,
                                  0.2223810344533745, 0.1012285362903763};
    const double half = (right - left) / 2;
    const double mid = (right + left) / 2;
    double sum = 0;
    for (int i = 0; i < 4; ++i) {
        const double offset = half * NODES[i];
        sum += WEIGHTS[i] * (piece.derivative(mid - offset, 1).norm() +
                             piece.derivative(mid + offset, 1).norm());
    }
    return sum * half * piece.width;
}

// 以整区间和两半积分差控制弧长误差，折返点附近允许继续细分。
double Length(const SpatialPiece& piece, double left, double right,
              double whole, int depth = 0) {
    const double mid = (left + right) / 2;
    const double a = Gauss(piece, left, mid);
    const double b = Gauss(piece, mid, right);
    if (!std::isfinite(a + b)) {
        throw std::overflow_error("弧长非有限");
    }
    if (depth >= 24 || std::abs(a + b - whole) <= 1e-12 * (1 + a + b)) {
        return a + b;
    }
    return Length(piece, left, mid, a, depth + 1) +
           Length(piece, mid, right, b, depth + 1);
}
}

Point SpatialPiece::derivative(double z, int order) const {
    if (!(z >= 0 && z <= 1) || order < 0 || order > 4) {
        throw std::out_of_range("局部参数或导数阶次越界");
    }
    return coefficients.transpose() * Basis(z, order, width).transpose();
}

SpatialCurve::SpatialCurve(int gear, double wheelbase, double limit,
                           const std::vector<double>& widths,
                           const std::vector<Point>& points,
                           const SpatialBoundary& start,
                           const SpatialBoundary& finish)
    : gear_(gear), wheelbase_(wheelbase), limit_(limit) {
    if ((gear != 1 && gear != -1) ||
        !(wheelbase > 0 && std::isfinite(wheelbase)) ||
        !(limit > 0 && limit < M_PI_2) || widths.empty() ||
        widths.size() != points.size() + 1 ||
        widths.size() > std::numeric_limits<int>::max() / 2) {
        throw std::invalid_argument("车辆参数或分片维数非法");
    }
    const int count = static_cast<int>(widths.size());
    knots_.reserve(count + 1);
    knots_.push_back(0);
    for (double width : widths) {
        const double next = knots_.back() + width;
        if (!std::isfinite(next) || next <= knots_.back()) {
            throw std::invalid_argument("片宽非法或节点不可分辨");
        }
        knots_.push_back(next);
    }
    // 两组右端按坐标分列，减去起点减少大坐标相消。
    Solver::BlockMatrix rhs = Solver::BlockMatrix::Zero(6, 2 * count);
    const auto first = BoundaryRows(start, gear);
    const auto last = BoundaryRows(finish, gear);
    for (int i = 0; i < count; ++i) {
        Eigen::Matrix<double, 6, 2> targets =
            Eigen::Matrix<double, 6, 2>::Zero();
        if (i == 0) {
            targets.topRows<3>() = first;
            targets.row(0).setZero();
        } else {
            targets.row(2) = (points[i - 1] - start.position).transpose();
        }
        if (i + 1 == count) {
            targets.bottomRows<3>() = last;
            targets.row(3) -= start.position.transpose();
        } else {
            targets.row(3) = (points[i] - start.position).transpose();
        }
        rhs.col(i) = targets.col(0);
        rhs.col(i + count) = targets.col(1);
    }
    if (!rhs.allFinite()) {
        throw std::invalid_argument("非有限插值数据");
    }
    const auto solver = spatial_detail::Factor(widths);
    const auto solution = solver.solve(rhs);
    if (!solution.allFinite()) {
        throw std::runtime_error("空间系数求解失败");
    }
    pieces_.reserve(count);
    lengths_.reserve(count + 1);
    lengths_.push_back(0);
    for (int i = 0; i < count; ++i) {
        SpatialPiece piece{widths[i], {}};
        piece.coefficients.col(0) = solution.col(i);
        piece.coefficients.col(1) = solution.col(i + count);
        piece.coefficients.row(0) += start.position.transpose();
        pieces_.push_back(piece);
        lengths_.push_back(lengths_.back() +
                           Length(piece, 0, 1, Gauss(piece, 0, 1)));
    }
}

SpatialSample SpatialCurve::evaluate(double u) const {
    if (!(u >= 0 && u <= knots_.back())) {
        throw std::out_of_range("段参数越界");
    }
    const size_t index =
        std::upper_bound(knots_.begin() + 1, knots_.end() - 1, u) -
        knots_.begin() - 1;
    const auto& piece = pieces_[index];
    const double z = u == knots_.back()
                         ? 1
                         : std::min(1., (u - knots_[index]) / piece.width);
    const Point first = piece.derivative(z, 1);
    const double h = first.norm();
    if (!(h > MIN_H && std::isfinite(h))) {
        throw std::domain_error("非正则点无航向或曲率");
    }
    const Point second = piece.derivative(z, 2);
    const Point third = piece.derivative(z, 3);
    const Point normal(-first.y() / h, first.x() / h);
    const double geometric = normal.dot(second) / (h * h);
    const double curvature = gear_ * geometric;
    const double gradient =
        gear_ * (normal.dot(third) - 3 * geometric * first.dot(second)) /
        (h * h);
    const double tangent = wheelbase_ * curvature;
    const double rate = wheelbase_ * gradient / (h * (1 + tangent * tangent));
    const double length =
        lengths_[index] + Length(piece, 0, z, Gauss(piece, 0, z));
    if (!std::isfinite(rate) || !std::isfinite(tangent)) {
        throw std::overflow_error("空间转角或导数非有限");
    }
    return {piece.derivative(z, 0),
            first,
            second,
            third,
            length,
            h,
            std::atan2(gear_ * first.y(), gear_ * first.x()),
            geometric,
            curvature,
            std::atan(tangent),
            rate};
}
}
