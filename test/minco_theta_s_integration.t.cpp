#include <gtest/gtest.h>

#include <iostream>

#include "../src/core/MINCO_THETA_S/minco_theta_s_solver.h"
#include "../src/core/MINCO_THETA_S/minco_theta_s_trajectory_sampler.h"
#include "../src/core/MINCO_THETA_S/theta_map.h"
#include "../src/core/MINCO_THETA_S/theta_quadrature.h"

namespace apa_post_processor {
namespace {
// 从旧求解器真实缓存取样，避免用待验证公式构造反例。
class LegacyNodes : public MincoThetaSSolver {
   public:
    // 继承原配置校验。
    using MincoThetaSSolver::MincoThetaSSolver;
    // 读取原避障求值位置。
    using MincoThetaSSolver::computeSimpsonNodeData;
};

// 每秒一米直线的真实起点为零，首内点在八分之一米处。
TEST(ThetaIntegration, PrefixCounterexample) {
    MincoThetaSTrajectory curve;
    curve.setTrajectory({{}, {0, 1, 0}}, {{}, {1, 1, 0}}, {}, {1.0});
    const auto old =
        LegacyNodes(MincoThetaSConfig{}).computeSimpsonNodeData(curve, {0, 0});
    EXPECT_NEAR(old.node_positions.at(0).x(), 1.0 / 24, 1e-14);
    EXPECT_NEAR(old.node_positions.at(1).x() - 0.125, 1.0 / 12, 1e-14);
    const theta_model::Grid grid(curve, {0, 0}, 8);
    EXPECT_NEAR(grid.nodes().at(0).position.x(), 0.0, 1e-14);
    EXPECT_NEAR(grid.nodes().at(1).position.x(), 0.125, 1e-14);
    EXPECT_THROW(theta_model::Grid(curve, {0, 0}, 3), std::invalid_argument);
    EXPECT_THROW(grid.position(0, 1.1), std::out_of_range);
}

// 解析三次里程跨非均匀分片，全局坐标锚点不为零。
TEST(ThetaIntegration, PolynomialVelocityAndSeams) {
    for (int power : {1, 2, 3}) {
        MincoThetaSTrajectory curve;
        const auto boundary = [power](double t) {
            MincoThetaSBoundaryCondition2d state;
            state.s.pos = std::pow(t, power);
            state.s.vel = power * std::pow(t, power - 1);
            state.s.acc =
                power == 1 ? 0.0 : power * (power - 1) * std::pow(t, power - 2);
            return state;
        };
        curve.setTrajectory(boundary(0), boundary(2),
                            {{0, boundary(0.5).s.pos}}, {0.5, 1.5});
        const theta_model::Grid grid(curve, {3, -2}, 8);
        EXPECT_EQ(grid.nodes().at(8).position, grid.nodes().at(9).position);
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j <= 32; ++j) {
                const double u = j / 32.0;
                const auto point = grid.position(i, u);
                const double time = 0.5 * i + u * curve.duration(i);
                EXPECT_NEAR(point.x(), 3 + boundary(time).s.pos, 1e-11);
                EXPECT_NEAR(point.y(), -2, 1e-13);
            }
        }
    }
}

// 独立圆弧闭式真值比加密数值积分更严格，覆盖正倒车和跨π。
TEST(ThetaIntegration, ArcAndDelivery) {
    for (const double sign : {1.0, -1.0}) {
        double maximum = 0.0;
        MincoThetaSTrajectory curve;
        curve.setTrajectory({{3, 0.4, 0}, {0, sign, 0}},
                            {{3.8, 0.4, 0}, {2 * sign, sign, 0}},
                            {{3.2, sign * 0.5}}, {0.5, 1.5});
        MincoThetaSConfig config;
        config.discretization = ThetaDiscretization::EXACT;
        config.solver_simpson_subintervals = 64;
        const theta_model::Grid grid(curve, {1, 2}, 64);
        MincoThetaSManeuverEstimate estimate;
        estimate.direction =
            sign > 0 ? Direction::FORWARD : Direction::BACKWARD;
        estimate.segments.resize(2);
        const auto samples = SampleMincoThetaSTrajectory(
            curve, {estimate}, {1, 2}, BicycleKinematicsExtractor(config), 137);
        for (int j = 0; j <= 274; ++j) {
            const int i = std::min(j / 137, 1);
            const double u = (j - 137 * i) / 137.0;
            const double angle = 3 + 0.4 * (0.5 * i + u * curve.duration(i));
            const Eigen::Vector2d exact(
                1 + sign * (std::sin(angle) - std::sin(3.0)) / 0.4,
                2 + sign * (std::cos(3.0) - std::cos(angle)) / 0.4);
            const auto point = grid.position(i, u);
            maximum = std::max(maximum, (point - exact).norm());
            EXPECT_LT((point - exact).norm(), 1e-9);
            EXPECT_NEAR(samples.front().points.at(j).x, point.x(), 1e-13);
            EXPECT_NEAR(samples.front().points.at(j).y, point.y(), 1e-13);
        }
        std::cout << "ARC " << sign << ' ' << maximum << '\n';
    }
}

// 用内积恒等式验证转置算子，奇数点要回传到右侧速度。
TEST(ThetaIntegration, TransposeIncludesFutureAndOtherPieces) {
    MincoThetaSTrajectory curve;
    curve.setTrajectory({{}, {}}, {{1, 0, 0}, {3, 0, 0}}, {{0.5, 1}}, {1, 2});
    const theta_model::Grid grid(curve, {0, 0}, 4);
    theta_model::Vectors seed(10, Eigen::Vector2d::Zero());
    seed[6] = {1, -2};
    const auto transpose = grid.pullback(seed);
    EXPECT_NEAR(transpose[7].x(), -0.5 / 12, 1e-14);
    EXPECT_NEAR(transpose[0].x(), 1.0 / 12, 1e-14);
    seed[3] = {-1, 3};
    seed[5] = {0.3, -0.7};
    const auto gradient = grid.pullback(seed);
    double lhs = 0.0;
    double rhs = 0.0;
    for (std::size_t i = 0; i < seed.size(); ++i) {
        const auto& node = grid.nodes()[i];
        lhs += seed[i].dot(node.position);
        rhs += gradient[i].dot(node.velocity);
    }
    EXPECT_NEAR(lhs, rhs, 1e-13);
    EXPECT_THROW(grid.pullback({}), std::invalid_argument);
}

// 非仿射单元、内格线、角点、地图两端及越界切向梯度。
TEST(ThetaIntegration, InterpolatedDistance) {
    const GridMap grid(1, 11, 12, {0, 0}, {{4, 5}, {1, 4}});
    const ESDFMap map(grid);
    constexpr double H = 1e-6;
    for (const Eigen::Vector2d& p :
         std::vector<Eigen::Vector2d>{{5.3, 6.4},
                                      {6, 6.2},
                                      {5, 6},
                                      {0, 3.3},
                                      {10.5, 3.3},
                                      {11, 4.2},
                                      {-0.2, 3.3},
                                      {-0.0005, 3.3},
                                      {-0.4, -0.3}}) {
        const auto gradient = theta_model::DistanceGradient(map, p.x(), p.y());
        for (int axis : {0, 1}) {
            const Eigen::Vector2d delta = H * Eigen::Vector2d::Unit(axis);
            const double forward =
                map.getDist(p.x() + delta.x(), p.y() + delta.y());
            const double back =
                map.getDist(p.x() - delta.x(), p.y() - delta.y());
            const double diff = p[axis] == std::floor(p[axis])
                                    ? (forward - map.getDist(p.x(), p.y())) / H
                                    : (forward - back) / (2 * H);
            EXPECT_NEAR(gradient[axis], diff, 1e-7);
        }
    }
    const auto old = map.getDistAndGrad(5.3, 6.4);
    EXPECT_GT(
        (old.second - theta_model::DistanceGradient(map, 5.3, 6.4)).norm(),
        1e-3);
}

// 格点处两侧斜率不同。图外投影薄带和恢复场的交界保留原跳变。
TEST(ThetaIntegration, OneSidedDerivatives) {
    const ESDFMap map(GridMap(1, 11, 12, {0, 0}, {{4, 5}}));
    const double value = map.getDist(4, 5);
    const double h = 1e-6;
    const double right = (map.getDist(4 + h, 5) - value) / h;
    const double left = (value - map.getDist(4 - h, 5)) / h;
    ASSERT_GT(std::abs(right - left), 1.0);
    EXPECT_NEAR(theta_model::DistanceGradient(map, 4, 5).x(), right, 1e-8);
    EXPECT_NEAR(theta_model::DistanceGradient(map, 4 - h, 5).x(), left, 1e-8);
    EXPECT_NEAR(theta_model::DistanceGradient(map, -EPSILON, 4).x(), 0, 1e-14);
    EXPECT_NEAR(theta_model::DistanceGradient(map, -EPSILON - h, 4).x(), 1,
                1e-14);
    EXPECT_NEAR(map.getDist(-EPSILON, 4) - map.getDist(-EPSILON - h, 4),
                EPSILON + h, 1e-12);
}

// 在任意片内时刻注入线性观测，验证时间不在网格上时的转置。
TEST(ThetaIntegration, OffGridObservation) {
    MincoThetaSTrajectory curve;
    curve.setTrajectory({{}, {}}, {{1, 0, 0}, {3, 0, 0}}, {{0.5, 1}}, {1, 2});
    const Eigen::Vector2d start{1.5, -0.7};
    const theta_model::Grid grid(curve, start, 8);
    const std::vector<theta_model::Observation> observations{
        {0, 0.031, {1.1, -0.2}},
        {1, 0, {0.3, 0.7}},
        {1, 0.821, {-0.2, 1}},
        {1, 1.0, {-0.8, 0.1}}};
    const auto adjoint = grid.pullback(
        theta_model::Vectors(18, Eigen::Vector2d::Zero()), observations);
    double lhs = 0;
    double rhs = 0;
    for (const auto& query : observations) {
        lhs += query.force.dot(grid.position(query.piece, query.u) - start);
    }
    for (std::size_t i = 0; i < adjoint.size(); ++i) {
        rhs += adjoint[i].dot(grid.nodes()[i].velocity);
    }
    EXPECT_NEAR(lhs, rhs, 1e-13);
}
}
}
