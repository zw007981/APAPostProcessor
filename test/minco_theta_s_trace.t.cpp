#include "../src/core/MINCO_THETA_S/minco_theta_s_trace.h"

#include <gtest/gtest.h>

namespace apa_post_processor {
namespace {
// 初值已满足梯度时库返回1，但没有任何线搜索步。
TEST(ThetaTrace, InitialOptimumAndScope) {
    EXPECT_FALSE(theta_trace::Active());
    {
        theta_trace::Capture capture;
        EXPECT_TRUE(theta_trace::Active());
        EXPECT_THROW({ theta_trace::Capture nested; }, std::logic_error);
        LBFGSpp::LBFGSParam<double> param;
        Eigen::VectorXd x = Eigen::VectorXd::Zero(1);
        auto quadratic = [](const Eigen::VectorXd& vars,
                            Eigen::VectorXd& grad) {
            grad = vars;
            return vars.squaredNorm() * 0.5;
        };
        double cost = 0.0;
        EXPECT_EQ(theta_trace::Minimize(param, quadratic, x, cost), 1);
        const auto& record = capture.rounds.at(0);
        EXPECT_EQ(record.reason, "gradient");
        EXPECT_EQ(record.steps, 0);
        EXPECT_EQ(record.trials, 0);
        EXPECT_DOUBLE_EQ(record.gradient, 0.0);
    }
    EXPECT_FALSE(theta_trace::Active());
}

// 一步预算与线搜索失败不能混为梯度终止，异常必须按原路径传播。
TEST(ThetaTrace, BudgetAndExceptions) {
    theta_trace::Capture capture;
    LBFGSpp::LBFGSParam<double> param;
    param.max_iterations = 1;
    param.max_linesearch = 1;
    Eigen::VectorXd x = Eigen::VectorXd::Constant(1, 3.0);
    double cost = 0.0;
    auto quadratic = [](const Eigen::VectorXd& vars, Eigen::VectorXd& grad) {
        grad = vars;
        return vars.squaredNorm() * 0.5;
    };
    EXPECT_EQ(theta_trace::Minimize(param, quadratic, x, cost), 1);
    EXPECT_EQ(capture.rounds.back().reason, "budget");
    EXPECT_EQ(capture.rounds.back().trials, 1);
    EXPECT_EQ(capture.rounds.back().steps, 1);
    auto uphill = [](const Eigen::VectorXd& vars, Eigen::VectorXd& grad) {
        grad = -vars;
        return vars.squaredNorm();
    };
    EXPECT_THROW(theta_trace::Minimize(param, uphill, x, cost),
                 std::runtime_error);
    EXPECT_EQ(capture.rounds.back().reason, "line_search");
    EXPECT_EQ(capture.rounds.back().trials, 1);
    EXPECT_EQ(capture.rounds.back().steps, 0);
    auto invalid = [](const Eigen::VectorXd&, Eigen::VectorXd&) -> double {
        throw std::domain_error("invalid");
    };
    EXPECT_THROW(theta_trace::Minimize(param, invalid, x, cost),
                 std::domain_error);
    EXPECT_EQ(capture.rounds.back().reason, "numerical");
}

// 单片零里程初值与小目标产生很陡的终点代价。
// 首次单位步长过大，只有一次试探时必然恢复初值。
TEST(ThetaTrace, FailedSearchRecordsRestoredTrajectory) {
    const VehicleParams car(4.3, 1.8, 2.7, 0.6, 0.8);
    const VehicleFootprintModel footprint(car, 233, 2, 2);
    const GridMap map(0.1, 200, 200, {-10.0, -10.0}, {});
    const ESDFMap field(map);
    MincoThetaSConfig config;
    config.solver_lbfgs_max_linesearch = 1;
    config.first_round_rho = 100.0;
    MincoThetaSManeuverEstimate estimate;
    estimate.direction = Direction::FORWARD;
    estimate.segments = {{{0.01, 0.0}, 0.0, 0.01, 1.0}};
    MincoThetaSPreprocessorResult initial;
    initial.durations = {1.0};
    initial.final_arc_length = 0.0;
    theta_trace::Capture capture;
    const auto result = MincoThetaSSolver(config).solve(
        {estimate}, initial, {0.0, 0.0}, field, footprint);
    ASSERT_EQ(result.status, MincoThetaSSolverStatus::INNER_LBFGS_FAILED);
    ASSERT_EQ(capture.rounds.size(), 1U);
    const auto& round = capture.rounds.front();
    EXPECT_TRUE(round.reused);
    EXPECT_EQ(round.reason, "line_search");
    ASSERT_TRUE(round.residual);
    EXPECT_NEAR(round.residual->at(0), -0.01, 1e-12);
    ASSERT_TRUE(round.multipliers);
    EXPECT_DOUBLE_EQ(round.multipliers->rho, config.first_round_rho);
    EXPECT_EQ(round.trials, 1);
    EXPECT_EQ(round.steps, 0);
    EXPECT_GT(round.cost, 1.0);
    EXPECT_LT(result.terminal_position_error, 0.02);
}

// 非有限目标即使遇到预算上限也不能登记为正常预算退出。
TEST(ThetaTrace, NonFiniteObjective) {
    theta_trace::Capture capture;
    LBFGSpp::LBFGSParam<double> param;
    Eigen::VectorXd x = Eigen::VectorXd::Zero(1);
    double cost = 0.0;
    auto invalid = [](const Eigen::VectorXd& vars, Eigen::VectorXd& grad) {
        grad = vars;
        return std::numeric_limits<double>::infinity();
    };
    EXPECT_EQ(theta_trace::Minimize(param, invalid, x, cost), 1);
    EXPECT_EQ(capture.rounds.back().reason, "numerical");
    EXPECT_FALSE(capture.rounds.back().error.empty());
}
}
}
