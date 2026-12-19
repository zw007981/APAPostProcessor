#include <gtest/gtest.h>

#include "../src/core/MINCO_XY/spatial/spatial_obstacles.h"

namespace apa_post_processor {
namespace {
// 固定世界栅格，车身两侧都有非零偏置外圆。
std::shared_ptr<SpatialObstacles> Wall(double y) {
    std::vector<Position> cells;
    cells.reserve(161);
    for (int i = -80; i <= 80; ++i) {
        cells.emplace_back(i * 0.1, y);
    }
    return std::make_shared<SpatialObstacles>(
        GridMap(0.1, 241, 241, {-12, -12}, cells),
        VehicleParams(5, 1.9, 3, 0.47728, 1.1));
}

// 测试时只用已知共线边界，保证中间漏碰来自扫掠。
SpatialResult Straight(double length) {
    SpatialLeg leg;
    leg.start = {{0, 0}, 0, 0., true};
    leg.finish = {{length, 0}, 0, 0., true};
    leg.widths = {length};
    return SpatialOptimizer({3, 0.47728, {leg}}).solve();
}

// 两个运动方向共享非零姿态。逐列对照位置、旋转、权重及接缝梯度。
TEST(SpatialObstacles, SharedGradient) {
    const auto map = Wall(1.1);
    for (double angle : {0.013, -0.027}) {
        const auto point = [&](double x, double y) -> Eigen::Vector2d {
            return Eigen::Rotation2Dd(angle) * Eigen::Vector2d(x, y) +
                   Eigen::Vector2d(0.031, 0.027);
        };
        SpatialLeg a, b;
        a.start = {point(0, 0), angle, 0., true};
        a.finish = {point(3, 0), angle, 0.03, false};
        a.points = {point(1.3, 0.002)};
        a.widths = {1.3, 1.7};
        b.gear = -1;
        b.start = a.finish;
        b.finish = {point(1, 0.01), angle, 0., true};
        b.widths = {2};
        const SpatialProblem input{3, 0.47728, {a, b}};
        const AvoidanceOptimizer solver(input, map);
        const auto x = solver.initial();
        Eigen::VectorXd gradient, unused;
        EXPECT_GT(solver.objective(x, gradient),
                  SpatialOptimizer(input).objective(x, unused));
        for (int j = 0; j < x.size(); ++j) {
            constexpr double STEP = 1e-6;
            const auto f = [&](int n) {
                Eigen::VectorXd trial = x;
                trial[j] += n * STEP;
                return solver.objective(trial, unused);
            };
            const double fd =
                (f(-2) - 8 * f(-1) + 8 * f(1) - f(2)) / (12 * STEP);
            EXPECT_LE(std::abs(fd - gradient[j]) /
                          std::max({1., std::abs(fd), std::abs(gradient[j])}),
                      1e-6);
        }
    }
}

// 端点安全但中部相交、接触、越界及保守外圆交叠。
TEST(SpatialObstacles, IndependentSweep) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const SpatialObstacles obstacle(
        GridMap(0.1, 301, 301, {-15, -15}, {{5, 0}}), car);
    const auto geometry = Straight(8);
    const auto& leg = geometry.selected.segments.front();
    EXPECT_GT(obstacle.clearance(leg.atLength(0)).margin, 0);
    EXPECT_GT(obstacle.clearance(leg.atLength(8)).margin, 0);
    EXPECT_EQ(obstacle.sweep(geometry.selected).status, SweepStatus::CONTACT);
    EXPECT_EQ(Wall(1)->sweep(geometry.selected).status, SweepStatus::CONTACT);
    EXPECT_EQ(Wall(1.1)->sweep(geometry.selected, 0).status,
              SweepStatus::UNRESOLVED);
    EXPECT_EQ(Wall(1.1)->sweep(geometry.selected).status, SweepStatus::CLEAR);
    EXPECT_GT(Wall(1.1)->penalty(leg.atLength(0)).cost, 0);
    EXPECT_EQ(Wall(3)->sweep(Straight(10).selected).status,
              SweepStatus::OUTSIDE);
}

// 墙边直线矩形安全但外圆罚活跃，搜索应降低罚项并保持扫掠安全。
TEST(SpatialObstacles, PenaltyGuidesSafePath) {
    const auto map = Wall(1.1);
    SpatialLeg leg;
    leg.start = {{-6, 0}, 0, 0., true};
    leg.finish = {{6, 0}, 0, 0., true};
    leg.widths = {3, 3, 3, 3};
    leg.points = {{-3, 0}, {0, 0}, {3, 0}};
    const auto result = AvoidanceOptimizer({3, 0.47728, {leg}}, map).plan();
    ASSERT_EQ(map->sweep(result.original).status, SweepStatus::CLEAR);
    ASSERT_EQ(result.choice, SpatialChoice::OPTIMIZED);
    ASSERT_EQ(map->sweep(result.selected).status, SweepStatus::CLEAR);
    // 直接沿弧长作复合中点积分，隔离曲率、长度和速度相关项。
    const auto penalty = [&](const SpatialCandidate& candidate) {
        const auto& segment = candidate.segments.front();
        constexpr int INTERVALS = 120;
        const double step = segment.length / INTERVALS;
        double cost = 0;
        for (int i = 0; i < INTERVALS; ++i) {
            const auto pose = segment.atLength((i + 0.5) * step);
            cost += step * map->penalty(pose).cost;
        }
        return cost;
    };
    const double initial = penalty(result.original);
    EXPECT_GT(initial, 0);
    EXPECT_LT(penalty(result.selected), initial);
}

// 不允许换挡或删段。原直线被阻挡，显式绕行仅作独立可行对照。
TEST(SpatialObstacles, FixedBypass) {
    const auto map = std::make_shared<SpatialObstacles>(
        GridMap(0.1, 401, 241, {-10, -12}, {{8, 0.9}}),
        VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    SpatialLeg leg;
    leg.start = {{0, 0}, 0, 0., true};
    leg.finish = {{16, 0}, 0, 0., true};
    leg.widths = {4, 4, 4, 4};
    leg.points = {{4, -0.35}, {8, -0.7}, {12, -0.35}};
    const auto witness =
        SpatialOptimizer({3, 0.47728, {leg}}, {false, 0}).solve();
    ASSERT_EQ(map->sweep(witness.selected).status, SweepStatus::CLEAR);
    leg.points = {{4, 0}, {8, 0}, {12, 0}};
    const auto result = AvoidanceOptimizer({3, 0.47728, {leg}}, map).plan();
    EXPECT_EQ(map->sweep(result.original).status, SweepStatus::CONTACT);
    EXPECT_EQ(result.choice, SpatialChoice::OPTIMIZED);
    ASSERT_EQ(result.selected.segments.size(), 1u);
    EXPECT_EQ(map->sweep(result.selected).status, SweepStatus::CLEAR);
}

// 位于格点时保留有限的单侧导数，图外场不构成放行依据。
TEST(SpatialObstacles, GridEdge) {
    const auto map = Wall(1.1);
    SpatialSample pose{};
    for (double y : {-0.000001, 0., 0.000001}) {
        pose.position = {0, y};
        const auto value = map->penalty(pose);
        EXPECT_TRUE(value.gradient.allFinite());
        EXPECT_GT(value.gradient.y(), 0);
    }
    pose.position = {14, 0};
    EXPECT_TRUE(map->penalty(pose).outside);
    EXPECT_TRUE(map->clearance(pose).outside);
}
}
}
