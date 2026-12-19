#include <gtest/gtest.h>

#include <Eigen/LU>
#include <cmath>

#include "../src/core/MINCO_XY/spatial/spatial_curve.h"

namespace apa_post_processor {
namespace {
using Point = Eigen::Vector2d;
using Status = SpatialStatus;
constexpr double LIMIT = 0.47728;

// 用解析横移生成边界和内点，反向时保持车头指向。
SpatialCurve Shift(bool reverse, double scale, double angle, Point origin,
                   bool split) {
    const auto position = [&](double u) -> Point {
        const double z = u / 5;
        return origin +
               Eigen::Rotation2Dd(angle) *
                   Point(u, 0.5 * z * z * z * (10 - 15 * z + 6 * z * z));
    };
    const auto boundary = [&](double u) {
        return SpatialBoundary{position(u), angle, 0, 1 / scale, 0};
    };
    std::vector<Point> points;
    points.reserve(3);
    if (split) {
        for (double u : {0.8, 2.1, 3.7}) {
            points.emplace_back(position(reverse ? 5 - u : u));
        }
    }
    std::vector<double> widths{5 * scale};
    if (split) {
        widths = {0.8 * scale, 1.3 * scale, 1.6 * scale, 1.3 * scale};
    }
    return SpatialCurve(reverse ? -1 : 1, 3, LIMIT, widths, points,
                        boundary(reverse ? 5 : 0), boundary(reverse ? 0 : 5));
}

// 解析微分独立检查归一化片宽、航向包角和空间转角导数。
TEST(SpatialCurve, QuinticAndTransforms) {
    for (bool reverse : {false, true}) {
        for (bool split : {false, true}) {
            const double angle = split ? 3.1 : 0;
            const double scale = split ? 2 : 1;
            const Point origin = split ? Point(-4, 2) : Point(0, 0);
            const auto curve = Shift(reverse, scale, angle, origin, split);
            EXPECT_EQ(curve.check().status, Status::FEASIBLE);
            const Eigen::Rotation2Dd undo(-angle);
            const double sign = reverse ? -1 : 1;
            for (int i = 0; i <= 100; ++i) {
                const double z = i / 100.0;
                const double slope = 3 * z * z * (1 - z) * (1 - z);
                const double second = 1.2 * z * (1 - z) * (1 - 2 * z);
                const double third = 0.24 * (1 - 6 * z + 6 * z * z);
                const double h = std::hypot(1, slope);
                const double kappa = second / std::pow(h, 3);
                const double rate =
                    3 *
                    (third / std::pow(h, 4) -
                     3 * slope * second * second / std::pow(h, 6)) /
                    (1 + 9 * kappa * kappa);
                const auto sample =
                    curve.evaluate(5 * scale * (reverse ? 1 - z : z));
                const Point expected(
                    5 * z, 0.5 * z * z * z * (10 - 15 * z + 6 * z * z));
                EXPECT_LT((undo * (sample.position - origin) - expected).norm(),
                          1e-8);
                EXPECT_LT((undo * sample.first * scale * sign - Point(1, slope))
                              .norm(),
                          1e-8);
                EXPECT_LT(
                    (undo * sample.second * scale * scale - Point(0, second))
                        .norm(),
                    1e-8);
                EXPECT_LT((undo * sample.third * sign * std::pow(scale, 3) -
                           Point(0, third))
                              .norm(),
                          1e-8);
                EXPECT_NEAR(
                    std::remainder(sample.heading - angle - std::atan(slope),
                                   2 * M_PI),
                    0, 1e-8);
                EXPECT_NEAR(sample.geometric_curvature, sign * kappa, 1e-8);
                EXPECT_NEAR(sample.curvature, kappa, 1e-8);
                EXPECT_NEAR(sample.steer, std::atan(3 * kappa), 1e-8);
                EXPECT_NEAR(sample.steer_gradient, sign * rate, 1e-7);
            }
            for (size_t j = 1; j < curve.pieces().size(); ++j) {
                for (int order = 0; order <= 4; ++order) {
                    EXPECT_LT((curve.pieces()[j - 1].derivative(1, order) -
                               curve.pieces()[j].derivative(0, order))
                                  .norm(),
                              1e-8);
                }
            }
            // 复合中点公式独立积分。
            double length = 0;
            for (int i = 0; i < 10000; ++i) {
                const double z = (i + 0.5) / 10000;
                length += 0.0005 * std::hypot(1, 3 * z * z * (1 - z) * (1 - z));
            }
            EXPECT_NEAR(curve.evaluate(5 * scale).length, length, 1e-7);
        }
    }
}

// 正倒直线反转参数方向，切向二阶导与弧长应保持一致。
TEST(SpatialCurve, LinesAndTangentialAcceleration) {
    for (int gear : {1, -1}) {
        for (double acceleration : {0.0, 0.2}) {
            const double length = 1 + acceleration / 2;
            SpatialBoundary start{{0, 0}, 0, 0, 1, acceleration};
            SpatialBoundary end{
                {length, 0}, 0, 0, 1 + acceleration, acceleration};
            if (gear < 0) {
                std::swap(start, end);
                start.dh = end.dh = -acceleration;
            }
            SpatialCurve curve(gear, 3, LIMIT, {1}, {}, start, end);
            EXPECT_EQ(curve.check().status, Status::FEASIBLE);
            EXPECT_NEAR(curve.evaluate(1).length, length, 1e-9);
            const auto sample = curve.evaluate(0.3);
            EXPECT_NEAR(sample.second.x(), acceleration, 1e-9);
            EXPECT_NEAR(sample.heading, 0, 1e-9);
            EXPECT_NEAR(sample.steer_gradient, 0, 1e-9);
        }
    }
}

// 共线折返和偶重根都会使航向失效，必须检出两类零点。
TEST(SpatialCurve, HiddenZeros) {
    SpatialBoundary start{{0, 0}};
    SpatialCurve fold(1, 3, LIMIT, {1}, {}, start, start);
    EXPECT_EQ(fold.check().status, Status::SINGULAR);
    const auto cubic = [](double t) {
        return SpatialBoundary{{t * t * t, 0}, 0, 0, 3 * t * t, 6 * t};
    };
    SpatialCurve touch(1, 3, LIMIT, {1}, {}, cubic(-0.37), cubic(0.63));
    EXPECT_EQ(touch.check().status, Status::SINGULAR);
    EXPECT_THROW(touch.evaluate(0.37), std::domain_error);
}

// 四等分采样会漏掉偏心峰值，预算不足时禁止放行。
TEST(SpatialCurve, HiddenPeakAndUnresolved) {
    const double peak = 1.0001 * std::tan(LIMIT) / 3;
    const auto parabola = [&](double t) {
        const double h = std::hypot(1, peak * t);
        return SpatialBoundary{{t, peak * t * t / 2},
                               std::atan(peak * t),
                               peak / std::pow(h, 3),
                               h,
                               peak * peak * t / h};
    };
    SpatialCurve curve(1, 3, LIMIT, {1}, {}, parabola(-0.37), parabola(0.63));
    for (double u : {0., 0.25, 0.5, 0.75, 1.}) {
        EXPECT_LT(curve.evaluate(u).steer, LIMIT);
    }
    EXPECT_EQ(curve.check(0).status, Status::UNRESOLVED);
    const auto result = curve.check();
    EXPECT_EQ(result.status, Status::EXCESS);
    EXPECT_NEAR(result.peak_curvature, peak, 1e-9);
    EXPECT_NEAR(result.peak_z, 0.37, 1e-4);
    EXPECT_GT(result.excess, 0);
}

// 临界端点不许以容差放行，非正则点也不能返回零转角。
TEST(SpatialCurve, CriticalEndpoints) {
    const double threshold = SpatialCurve::MIN_H;
    SpatialCurve slow(1, 3, LIMIT, {1}, {}, {{0, 0}, 0, 0, threshold},
                      {{threshold, 0}, 0, 0, threshold});
    EXPECT_NE(slow.check().status, Status::FEASIBLE);
    EXPECT_THROW(slow.evaluate(0), std::domain_error);
    const double peak = std::tan(LIMIT) / 3;
    const double h = std::hypot(1, peak);
    SpatialCurve touching(1, 3, LIMIT, {1}, {}, {{0, 0}, 0, peak},
                          {{1, peak / 2},
                           std::atan(peak),
                           peak / std::pow(h, 3),
                           h,
                           peak * peak / h});
    const auto report = touching.check();
    EXPECT_EQ(report.status, Status::UNRESOLVED);
    EXPECT_EQ(report.begin, 0);
    EXPECT_GT(report.end, 0);
}

// 独立按局部u升幂装配稠密系统，隔离归一化尺度与块行排列错误。
TEST(SpatialCurve, DensePhysicalBasisReference) {
    const std::vector<double> widths{0.8, 1.3, 0.9, 1.4};
    const std::vector<Point> points{{-0.7, 0.1}, {-2.2, 0.35}, {-3, 0.2}};
    const SpatialBoundary start{{0, 0}, -0.2, 0.11, 1.1, 0.05};
    const SpatialBoundary finish{{-4.3, 0.1}, 0.1, -0.08, 0.9, -0.04};
    const SpatialCurve curve(-1, 3, LIMIT, widths, points, start, finish);
    constexpr int SIZE = 24;
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(SIZE, SIZE);
    Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(SIZE, 2);
    int row = 0;
    // 直接在物理片宽上对单项式求导，按约束顺序填行。
    const auto add = [&](int piece, double u, int order, double sign) {
        for (int power = order; power <= 5; ++power) {
            double term = sign * std::pow(u, power - order);
            for (int k = 0; k < order; ++k) {
                term *= power - k;
            }
            matrix(row, 6 * piece + power) = term;
        }
    };
    const auto boundary = [&](int piece, double u,
                              const SpatialBoundary& value) {
        const Point tangent(std::cos(value.heading), std::sin(value.heading));
        const Point normal(-tangent.y(), tangent.x());
        add(piece, u, 0, 1);
        rhs.row(row++) = value.position.transpose();
        add(piece, u, 1, 1);
        rhs.row(row++) = -value.h * tangent.transpose();
        add(piece, u, 2, 1);
        rhs.row(row++) =
            (-value.dh * tangent + value.h * value.h * value.curvature * normal)
                .transpose();
    };
    boundary(0, 0, start);
    boundary(3, widths.back(), finish);
    for (int i = 0; i < 3; ++i) {
        add(i, widths[i], 0, 1);
        rhs.row(row++) = points[i].transpose();
        add(i + 1, 0, 0, 1);
        rhs.row(row++) = points[i].transpose();
        for (int order = 1; order <= 4; ++order) {
            add(i, widths[i], order, 1);
            add(i + 1, 0, order, -1);
            ++row;
        }
    }
    ASSERT_EQ(row, SIZE);
    const Eigen::FullPivLU<Eigen::MatrixXd> solver(matrix);
    ASSERT_EQ(solver.rank(), SIZE);
    const Eigen::MatrixXd physical = solver.solve(rhs);
    for (int i = 0; i < 4; ++i) {
        for (int power = 0; power <= 5; ++power) {
            const auto expected =
                physical.row(6 * i + power) * std::pow(widths[i], power);
            EXPECT_LT(
                (curve.pieces()[i].coefficients.row(power) - expected).norm(),
                1e-10);
        }
    }
}

// 抛物线顶点在第二片正中，分别验证通过、超限及预算不足的定位。
TEST(SpatialCurve, MultiPieceDiagnostics) {
    const auto boundary = [](double t) {
        const double h = std::hypot(1, 0.2 * t);
        return SpatialBoundary{{t, 0.1 * t * t},
                               std::atan(0.2 * t),
                               0.2 / std::pow(h, 3),
                               h,
                               0.04 * t / h};
    };
    for (double limit : {0.54, 0.6}) {
        const SpatialCurve curve(
            1, 3, limit, {1, 1, 1},
            {boundary(-0.5).position, boundary(0.5).position}, boundary(-1.5),
            boundary(1.5));
        const auto result = curve.check();
        EXPECT_EQ(result.status,
                  limit < 0.55 ? Status::EXCESS : Status::FEASIBLE);
        EXPECT_NEAR(result.min_h, 1, 1e-10);
        EXPECT_NEAR(result.peak_curvature, 0.2, 1e-10);
        EXPECT_EQ(result.min_piece, 1u);
        EXPECT_EQ(result.peak_piece, 1u);
        EXPECT_EQ(result.piece, 1u);
        EXPECT_NEAR(result.min_z, 0.5, 1e-7);
        EXPECT_NEAR(result.peak_z, 0.5, 1e-7);
        EXPECT_EQ(result.begin, result.peak_z);
        EXPECT_EQ(result.end, result.peak_z);
        if (result.status == Status::EXCESS) {
            const auto pending = curve.check(0);
            EXPECT_EQ(pending.status, Status::UNRESOLVED);
            EXPECT_EQ(pending.piece, 1u);
            EXPECT_EQ(pending.begin, 0);
            EXPECT_EQ(pending.end, 1);
        }
    }
    // 立方函数在第二片中点有偶重零导数，不能继续计算曲率。
    const SpatialCurve touch(1, 3, LIMIT, {1, 1, 1}, {{-0.125, 0}, {0.125, 0}},
                             {{-3.375, 0}, 0, 0, 6.75, -9},
                             {{3.375, 0}, 0, 0, 6.75, 9});
    const auto report = touch.check();
    EXPECT_EQ(report.status, Status::SINGULAR);
    EXPECT_EQ(report.piece, 1u);
    EXPECT_EQ(report.min_piece, 1u);
    EXPECT_NEAR(report.min_h, 0, 1e-6);
    EXPECT_EQ(report.begin, report.min_z);
    EXPECT_EQ(report.end, report.min_z);
    EXPECT_TRUE(std::isnan(report.peak_curvature));
}

// 非法车辆参数、分片及查询须抛出对应异常。
TEST(SpatialCurve, RejectsInvalidInput) {
    const SpatialBoundary a{{0, 0}}, b{{1, 0}};
    EXPECT_THROW(SpatialCurve(1, 3, LIMIT, {}, {}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(SpatialCurve(1, 3, LIMIT, {1, 1}, {}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(SpatialCurve(0, 3, LIMIT, {1}, {}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(SpatialCurve(1, 0, LIMIT, {1}, {}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(SpatialCurve(1, 3, 1.6, {1}, {}, a, b), std::invalid_argument);
    for (double value : {0., -1., double(NAN), double(INFINITY)}) {
        EXPECT_THROW(SpatialCurve(1, 3, LIMIT, {value}, {}, a, b),
                     std::invalid_argument);
        EXPECT_THROW(
            SpatialCurve(1, 3, LIMIT, {1}, {}, {{0, 0}, 0, 0, value}, b),
            std::invalid_argument);
    }
    SpatialCurve curve(1, 3, LIMIT, {1}, {}, a, b);
    EXPECT_THROW(curve.evaluate(-0.1), std::out_of_range);
    EXPECT_THROW(curve.evaluate(1.1), std::out_of_range);
    EXPECT_THROW(curve.evaluate(NAN), std::out_of_range);
    EXPECT_THROW(curve.check(53), std::invalid_argument);
    EXPECT_THROW(SpatialCurve(2, 3, LIMIT, {1}, {}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(SpatialCurve(1, NAN, LIMIT, {1}, {}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(SpatialCurve(1, 3, NAN, {1}, {}, a, b), std::invalid_argument);
    EXPECT_THROW(SpatialCurve(1, 3, LIMIT, {1e-310}, {}, a, b),
                 std::overflow_error);
    EXPECT_THROW(curve.check(-1), std::invalid_argument);
    EXPECT_THROW(curve.pieces().front().derivative(1.1, 2), std::out_of_range);
    EXPECT_THROW(curve.pieces().front().derivative(0, 5), std::out_of_range);
    EXPECT_THROW(SpatialCurve(1, 3, LIMIT, {1, 1}, {{NAN, 0}}, a, b),
                 std::invalid_argument);
    EXPECT_THROW(
        SpatialCurve(1, 3, LIMIT, {1}, {}, a, {{1, 0}, 0, 0, 1, INFINITY}),
        std::invalid_argument);
}
}
}
