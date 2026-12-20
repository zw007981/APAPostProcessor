#include "../src/core/MINCO_THETA_S/theta_leg.h"

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>

namespace apa_post_processor::theta_motion {
namespace {
// 两段匀曲率二阶停车弧，内部航点刻意偏离可行解。
MincoThetaSSolverProblem Arc(int sign) {
    MincoThetaSSolverProblem p;
    p.start_position = {0.4, -0.6};
    const double angle = sign * 0.2;
    p.target_position =
        p.start_position +
        Eigen::Vector2d(10 * std::sin(angle), 10 * (1 - std::cos(angle)));
    p.end.theta.pos = p.target_theta = angle;
    p.initial_waypoints = {{0.07 + 0.5 * angle, sign * 1.03}};
    p.initial_durations = {2.0, 2.0};
    p.initial_final_arc_length = sign * 2.0;
    return p;
}

// 相同角速率下的旧罚在低速处衰减。归一化试探保留下降方向。
TEST(ThetaLeg, LowSpeedScaling) {
    MincoThetaSConfig c;
    c.wheelbase = 3;
    const BicycleKinematicsExtractor model(c);
    for (double v : {0.5, 0.05, 0.01, 0.001, -0.01}) {
        const ThetaSSample sample{0, 0, v, 0, v, 0};
        const auto old = Penalty(sample, model, v > 0 ? 1 : -1, false);
        const auto normalized = Penalty(sample, model, v > 0 ? 1 : -1, true);
        std::cout << "SCALE " << v << ' ' << old.cost << ' ' << old.gradient[1]
                  << ' ' << normalized.cost << ' ' << normalized.gradient[1]
                  << '\n';
        EXPECT_GT(normalized.cost, 1.0);
        EXPECT_GT(normalized.gradient[1] * v, 0);
        auto plus = sample;
        auto minus = sample;
        const double h = std::abs(v) * 1e-6;
        plus.theta_ddot += h;
        minus.theta_ddot -= h;
        const double diff = (Penalty(plus, model, v > 0 ? 1 : -1, true).cost -
                             Penalty(minus, model, v > 0 ? 1 : -1, true).cost) /
                            (2 * h);
        EXPECT_NEAR(normalized.gradient[1], diff, 1e-6 * std::abs(diff));
    }
}

// 同时扰动边界PVA、起止平移以及每个内部变量。
TEST(ThetaLeg, ReducedAndBoundaryGradient) {
    MincoThetaSConfig c;
    c.wheelbase = 3;
    auto p = Arc(1);
    p.start.theta.vel = 0.05;
    p.start.theta.acc = 0.04;
    p.start.s.vel = 0.12;
    p.start.s.acc = 0.02;
    p.end.theta.vel = 0.03;
    p.end.theta.acc = -0.06;
    p.end.s.vel = 0.18;
    p.end.s.acc = -0.05;
    const auto x = p.initialGuess();
    const MincoThetaSMultiplierState state{0.1, -0.3, 13};
    for (bool normalized : {false, true}) {
        const auto evaluate = [&](const auto& input,
                                  const Eigen::VectorXd& vars) {
            return EvaluateLeg(input, vars, 1, c, state, normalized);
        };
        const auto at = evaluate(p, x);
        constexpr double H = 1e-7;
        double worst = 0;
        const auto check = [&](double fd, double analytic) {
            const double scale =
                std::max({1.0, std::abs(fd), std::abs(analytic)});
            worst = std::max(worst, std::abs(fd - analytic) / scale);
            EXPECT_NEAR(fd, analytic, 1e-6 * scale);
        };
        for (int i = 0; i < x.size(); ++i) {
            auto plus = x;
            auto minus = x;
            plus[i] += H;
            minus[i] -= H;
            check((evaluate(p, plus).cost - evaluate(p, minus).cost) / (2 * H),
                  at.gradient[i]);
        }
        for (int dim = 0; dim < 2; ++dim) {
            for (int j = 0; j < 6; ++j) {
                if (dim == 1 && j == 3) {
                    EXPECT_DOUBLE_EQ(at.boundary(j, dim),
                                     at.gradient[x.size() - 1]);
                    continue;
                }
                auto plus = p;
                auto minus = p;
                const auto add = [&](auto& input, double step) {
                    auto& end = j < 3 ? input.start : input.end;
                    auto& condition = dim == 0 ? end.theta : end.s;
                    if (j % 3 == 0) {
                        condition.pos += step;
                    } else if (j % 3 == 1) {
                        condition.vel += step;
                    } else {
                        condition.acc += step;
                    }
                };
                add(plus, H);
                add(minus, -H);
                check((evaluate(plus, x).cost - evaluate(minus, x).cost) /
                          (2 * H),
                      at.boundary(j, dim));
            }
            for (bool start : {true, false}) {
                auto plus = p;
                auto minus = p;
                (start ? plus.start_position : plus.target_position)[dim] += H;
                (start ? minus.start_position : minus.target_position)[dim] -=
                    H;
                check((evaluate(plus, x).cost - evaluate(minus, x).cost) /
                          (2 * H),
                      (start ? at.start_gradient : at.target_gradient)[dim]);
            }
        }
        std::cout << "LEG_FD " << normalized << ' ' << worst << '\n';
    }
}

// 双向扰动原弧都须由实际搜索恢复。
TEST(ThetaLeg, RecoverPerturbedArc) {
    MincoThetaSConfig config;
    config.wheelbase = 3;
    for (int sign : {1, -1}) {
        const auto p = Arc(sign);
        const auto before = VerifyLeg(p, p.initialGuess(), sign, config);
        EXPECT_FALSE(before.accepted);
        for (bool normalized : {false, true}) {
            const auto result = SolveLeg(p, sign, config, normalized);
            std::cout << "RECOVER " << sign << ' ' << normalized << ' '
                      << result.accepted << ' ' << result.position_error << ' '
                      << result.rounds.size() << ' ' << result.message << '\n';
            if (normalized) {
                ASSERT_TRUE(result.accepted);
                ASSERT_EQ(result.pieces.size(), 2U);
                ASSERT_FALSE(result.rounds.empty());
                EXPECT_GT(result.rounds[0].steps, 0);
                EXPECT_LE(result.position_error,
                          config.terminal_position_tolerance);
                EXPECT_NEAR(result.pieces.front().end.delta,
                            result.pieces.back().start.delta, 1e-8);
            }
        }
    }
}

// 初始速度、转向或行驶符号违反固定条件不能交付。
TEST(ThetaLeg, RejectInvalidBoundaryAndDirection) {
    MincoThetaSConfig config;
    auto p = Arc(1);
    p.start.theta.vel = 0.01;
    EXPECT_FALSE(SolveLeg(p, 1, config, true).accepted);
    p.start.s.vel = 3.0;
    EXPECT_FALSE(SolveLeg(p, 1, config, true).accepted);
    p.start.s.vel = -0.5;
    EXPECT_FALSE(SolveLeg(p, 1, config, true).accepted);
    p.start.s.vel = 0.01;
    p.start.theta.vel = 0;
    p.start.theta.acc = 0.01;
    EXPECT_FALSE(SolveLeg(p, 1, config, true).accepted);
    EXPECT_THROW(SolveLeg(p, 0, config, true), std::invalid_argument);
}

// 三片匀曲率弧在首内点施加扰动，验证末端极限参与求解。
TEST(ThetaLeg, EndpointLimitAndGradient) {
    MincoThetaSConfig config;
    config.wheelbase = 3;
    config.max_steer_angle = 0.47728;
    for (int sign : {1, -1}) {
        auto p = Arc(sign);
        p.start_position.setZero();
        const double angle = sign * 0.2;
        p.target_position = {10 * std::sin(angle), 10 * (1 - std::cos(angle))};
        p.initial_durations.assign(3, 4.0 / 3.0);
        p.initial_waypoints.clear();
        p.initial_waypoints.reserve(2);
        for (double u : {1.0 / 3, 2.0 / 3}) {
            const double f = u * u * u * (10 + u * (-15 + 6 * u));
            p.initial_waypoints.emplace_back(angle * f, 2 * sign * f);
        }
        p.initial_waypoints[0].x() += 0.07;
        const auto x = p.initialGuess();
        const auto evaluate = [&](const auto& vars) {
            return EvaluateLeg(p, vars, sign, config, {0, 0, 100}, true);
        };
        const auto sample = evaluate(x);
        double worst = 0;
        for (int i = 0; i < x.size(); ++i) {
            auto xp = x, xm = x;
            xp[i] += 1e-6;
            xm[i] -= 1e-6;
            const double fd = (evaluate(xp).cost - evaluate(xm).cost) / 2e-6;
            const double scale =
                std::max({1.0, std::abs(fd), std::abs(sample.gradient[i])});
            worst = std::max(worst, std::abs(fd - sample.gradient[i]) / scale);
        }
        std::cout << "REST_FD " << sign << ' ' << worst << '\n';
        EXPECT_LT(worst, 1e-6);
        const auto leg = SolveLeg(p, sign, config, true);
        EXPECT_TRUE(leg.accepted);
        ASSERT_FALSE(leg.rounds.empty());
        EXPECT_GT(leg.rounds[0].steps, 0);
    }
}

// 具有简单零点的固定边界不能依赖消元后残差的偶然符号。
TEST(ThetaLeg, SimpleStartAndEnd) {
    MincoThetaSConfig c;
    c.wheelbase = 3;
    Problem p;
    p.start.s.acc = 0.6;
    p.start.theta.acc = 0.06;
    p.end.s.acc = -0.6;
    p.end.theta.acc = -0.06;
    p.end.theta.pos = p.target_theta = 0.04;
    p.target_position = {10 * std::sin(0.04), 10 * (1 - std::cos(0.04))};
    p.initial_final_arc_length = 0.4;
    p.initial_durations = {0.5, 1.5};
    p.initial_waypoints = {{0.00625, 0.0625}};
    const auto candidate = VerifyLeg(p, p.initialGuess(), 1, c);
    ASSERT_TRUE(candidate.accepted);
    ASSERT_EQ(candidate.pieces.front().zeros.size(), 1U);
    ASSERT_EQ(candidate.pieces.back().zeros.size(), 1U);
    EXPECT_EQ(candidate.pieces.back().zeros.front().order, 1);
    EXPECT_NEAR(candidate.pieces.front().start.delta, std::atan(0.3), 1e-10);
    EXPECT_NEAR(candidate.pieces.back().end.delta, std::atan(0.3), 1e-10);
}

// 固定片内时刻的补点只增加代价，不得增加决策变量。
TEST(ThetaLeg, WitnessGradient) {
    const auto problem = Arc(1);
    const auto x = problem.initialGuess();
    MincoThetaSConfig c;
    c.max_steer_angle = 0.28;
    const std::vector<Witness> points{{0, 0.13}, {1, 0.82}};
    const auto evaluate = [&](const auto& vars) {
        return EvaluateLeg(problem, vars, 1, c, {0.1, -0.2, 10}, true, points);
    };
    const auto at = evaluate(x);
    ASSERT_EQ(at.gradient.size(), x.size());
    ASSERT_GT(at.cost,
              EvaluateLeg(problem, x, 1, c, {0.1, -0.2, 10}, true).cost);
    for (int i = 0; i < x.size(); ++i) {
        auto plus = x, minus = x;
        plus[i] += 1e-6;
        minus[i] -= 1e-6;
        const double diff = (evaluate(plus).cost - evaluate(minus).cost) / 2e-6;
        EXPECT_NEAR(at.gradient[i], diff, 1e-6 * std::max(1.0, std::abs(diff)));
    }
}

// 在交付门内部留一个更紧的终点区域，投影乘子在内侧为零。
TEST(ThetaLeg, ProjectedTerminalMultiplier) {
    MincoThetaSConfig c;
    const auto p = Arc(1);
    const auto x = p.initialGuess();
    const State state{0.13, -0.04, 100};
    const auto reference = EvaluateLeg(p, x, 1, c, state, true);
    auto aligned = p;
    aligned.target_position +=
        reference.residual +
        Eigen::Vector2d(state.lambda_x, state.lambda_y) / state.rho;
    const auto zero = EvaluateLeg(aligned, x, 1, c, state, true, {}, 0.005);
    EXPECT_NEAR(zero.start_gradient.norm(), 0, 1e-12);
    aligned.target_position.x() += 0.015;
    const auto trial = EvaluateLeg(aligned, x, 1, c, state, true, {}, 0.005);
    EXPECT_NEAR(trial.start_gradient.x(), -1, 1e-12);
    auto plus = aligned, minus = aligned;
    plus.target_position.x() += 1e-6;
    minus.target_position.x() -= 1e-6;
    const double diff =
        (EvaluateLeg(plus, x, 1, c, state, true, {}, 0.005).cost -
         EvaluateLeg(minus, x, 1, c, state, true, {}, 0.005).cost) /
        2e-6;
    EXPECT_NEAR(trial.target_gradient.x(), diff, 1e-6);
    EXPECT_THROW(EvaluateLeg(p, x, 1, c, state, true, {}, 0.1),
                 std::invalid_argument);
}
}
}
