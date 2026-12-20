#include "../src/core/NMPC/apa_esdf_map_adapter.h"

#include <costs/circle_footprint_esdf_penalty_cost.h>
#include <gtest/gtest.h>

#include <cmath>

#include "../src/core/NMPC/iterative_corridor_constraint.h"
#include "../src/spatial/grid_map.h"

namespace apa_post_processor {
namespace {
// 检查格内和图外切向导数，单元边界取右导数。
TEST(ApaEsdfMapAdapterTest, DifferentiatesReturnedScalar) {
    const GridMap grid(1.0, 8, 8, Position{},
                       {Position{3.0, 3.0}, Position{1.0, 4.0}});
    const ESDFMap map(grid);
    const ApaEsdfMapAdapter adapter(map);
    constexpr double STEP = 1e-6;
    for (const Eigen::Vector2d& point :
         {Eigen::Vector2d{2.35, 3.7}, {2, 3}, {-0.6, 3.4}, {9.5, 9.3}}) {
        const auto sample = adapter.queryDistance(point);
        EXPECT_NEAR(sample.distance, map.getDist(point.x(), point.y()), 1e-12);
        for (int j = 0; j < 2; ++j) {
            const Eigen::Vector2d step = STEP * Eigen::Vector2d::Unit(j);
            const double right = adapter.queryDistance(point + step).distance;
            const double left = adapter.queryDistance(point - step).distance;
            const double derivative = point.x() == 2
                                          ? (right - sample.distance) / STEP
                                          : (right - left) / (2 * STEP);
            EXPECT_NEAR(sample.gradient(j), derivative, 1e-7);
        }
    }
}

// 两排外圆共享标量，同一位姿的直接罚导数与迭代走廊一致。
TEST(ApaEsdfMapAdapterTest, TwoRowsAndTerminalPenetration) {
    const ESDFMap map(GridMap(1.0, 8, 8, Position{}, {Position{3, 3}}));
    const ApaEsdfMapAdapter adapter(map);
    const std::vector<Eigen::Vector2d> offsets{{0.7, 0.4}, {0.7, -0.4}};
    const IterativeCorridorConstraint row(map, offsets, 2, 0, 2, 0.1);
    const stc_SQP::CircleFootprintEsdfPenaltyCost cost(offsets, 2, 0.1, adapter,
                                                       1);
    stc_SQP::Vector x = stc_SQP::Vector::Zero(7), g, grad, r, u;
    const auto p = stc_SQP::Vector::Zero(1);
    x.head(3) << 2.12, 3.1, 0.23;
    stc_SQP::Matrix C, D;
    row.evaluateAndJacobian(x, u, p, g, C, D);
    EXPECT_EQ(D.cols(), 0);
    cost.gradient(x, u, grad, r);
    EXPECT_TRUE(grad.isApprox(C.transpose() * g.cwiseMax(0.0), 1e-10));
    for (int j = 0; j < 3; ++j) {
        const auto step = (1e-6 * stc_SQP::Vector::Unit(7, j)).eval();
        stc_SQP::Vector plus, minus;
        row.evaluate(x + step, u, p, plus);
        row.evaluate(x - step, u, p, minus);
        EXPECT_TRUE(C.col(j).isApprox((plus - minus) / 2e-6, 1e-7));
    }
    // 最后一个钳制单元内梯度为零，仍须如实报告侵入。
    x.head(3) << 7.1, 7.5, 0;
    row.evaluateAndJacobian(x, u, p, g, C, D);
    EXPECT_GT(g.minCoeff(), 2.0);
    EXPECT_TRUE(C.isZero());
    x(0) += 2;
    row.evaluateAndJacobian(x, u, p, g, C, D);
    EXPECT_GT(g.minCoeff(), 3.0);
    EXPECT_GT(C(0, 0), 0.9);
}
}  // namespace
}  // namespace apa_post_processor
