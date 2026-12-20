#include <gtest/gtest.h>

#include <Eigen/LU>
#include <cmath>
#include <iostream>

#include "../src/core/MINCO_THETA_S/theta_model.h"

namespace apa_post_processor {
namespace {
// 独立按幂次和阶乘构造基行，不调用待测基函数或块装配。
Eigen::RowVectorXd Basis(double u, int order, double t) {
    Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(6);
    for (int k = order; k < 6; ++k) {
        row[k] = std::pow(u, k - order) / std::pow(t, order);
        for (int j = 0; j < order; ++j) {
            row[k] *= k - j;
        }
    }
    return row;
}

// 只在小规模参考中显式拼接K，右端直接按物理边界与共享航点生成。
void VerifyDense(const std::vector<double>& times, bool extreme) {
    const int count = static_cast<int>(times.size());
    const int size = 6 * count;
    const MincoThetaSBoundaryCondition2d start{{0.1, 0.13, -0.15},
                                               {0.3, 0.2, 0.1}};
    const MincoThetaSBoundaryCondition2d end{{0.9, 0.06, -0.1},
                                             {2.1, -0.4, -0.05}};
    Eigen::MatrixXd system = Eigen::MatrixXd::Zero(size, size);
    Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(size, 2);
    theta_model::Vectors points;
    points.reserve(count - 1);
    for (int d = 0; d <= 2; ++d) {
        system.block(d, 0, 1, 6) = Basis(0, d, times.front());
        system.block(size - 3 + d, size - 6, 1, 6) = Basis(1, d, times.back());
    }
    rhs.topRows(3) << start.theta.pos, start.s.pos, start.theta.vel,
        start.s.vel, start.theta.acc, start.s.acc;
    rhs.bottomRows(3) << end.theta.pos, end.s.pos, end.theta.vel, end.s.vel,
        end.theta.acc, end.s.acc;
    for (int i = 1; i < count; ++i) {
        points.emplace_back(0.1 * i, std::sin(0.9 * i));
        const int row = 6 * i;
        system.block(row - 3, row - 6, 1, 6) = Basis(1, 0, times[i - 1]);
        system.block(row + 2, row, 1, 6) = Basis(0, 0, times[i]);
        rhs.row(row - 3) = points.back().transpose();
        rhs.row(row + 2) = points.back().transpose();
        for (int d = 1; d <= 4; ++d) {
            system.block(row - 3 + d, row - 6, 1, 6) =
                Basis(1, d, times[i - 1]);
            system.block(row - 3 + d, row, 1, 6) = -Basis(0, d, times[i]);
        }
    }
    MincoThetaSTrajectory curve;
    curve.setTrajectory(start, end, points, times);
    Eigen::MatrixXd coeffs(size, 2);
    coeffs.col(0) =
        Eigen::Map<const Eigen::VectorXd>(curve.coeffsTheta().data(), size);
    coeffs.col(1) =
        Eigen::Map<const Eigen::VectorXd>(curve.coeffsS().data(), size);
    const Eigen::MatrixXd reference = system.partialPivLu().solve(rhs);
    ASSERT_TRUE(coeffs.allFinite());
    MincoThetaSTrajectory::CoeffMatrix gradient(6, 2 * count);
    for (int k = 0; k < gradient.size(); ++k) {
        gradient(k) = std::sin(0.3 * k);
    }
    const auto dual = curve.solveAdjoint(gradient);
    const Eigen::Map<const Eigen::MatrixXd> force(gradient.data(), size, 2);
    const Eigen::Map<const Eigen::MatrixXd> adjoint(dual.data(), size, 2);
    const Eigen::MatrixXd expected =
        system.transpose().partialPivLu().solve(force);
    const double primal = (system * coeffs - rhs).cwiseAbs().maxCoeff();
    const double transpose =
        (system.transpose() * adjoint - force).cwiseAbs().maxCoeff();
    const double forward_diff = (coeffs - reference).norm() / reference.norm();
    const double dual_diff = (adjoint - expected).norm() / expected.norm();
    std::cout << "DENSE " << count << " " << extreme << " " << primal << " "
              << transpose << " " << forward_diff << " " << dual_diff << '\n';
    const double tolerance = extreme ? 1e-3 : 1e-9;
    EXPECT_LT(primal, tolerance);
    EXPECT_LT(transpose, tolerance);
    EXPECT_LT(forward_diff, tolerance);
    EXPECT_LT(dual_diff, tolerance);
    // 同时校验片间导数，五阶允许跳变。
    double jump = 0.0;
    for (int i = 1; i < count; ++i) {
        for (int d = 0; d <= 5; ++d) {
            const double gap = (curve.evaluateSegment(i - 1, times[i - 1], d) -
                                curve.evaluateSegment(i, 0, d))
                                   .norm();
            if (d < 5) {
                EXPECT_LT(gap, tolerance);
            } else {
                jump = std::max(jump, gap);
            }
        }
    }
    if (count > 1) {
        EXPECT_GT(jump, 1e-3);
    }
}

TEST(ThetaModel, IndependentDenseSystems) {
    VerifyDense({1.3}, false);
    VerifyDense({0.7, 1.3, 1.2}, false);
    VerifyDense({1.2, 1.3, 0.8, 1.2, 2.0, 1.9, 1.1}, false);
    VerifyDense({0.05, 30, 0.08}, true);
}

// 三点高斯对四次的跃度平方积分精确。固定系数时仅有T的负五次缩放。
TEST(ThetaModel, ExplicitAndImplicitDuration) {
    MincoThetaSSolverProblem problem;
    problem.initial_durations = {0.8, 1.6, 1.3};
    problem.initial_waypoints = {{0.4, 1.2}, {1.1, 0.5}};
    problem.initial_final_arc_length = 1.9;
    problem.end.theta.pos = 1.0;
    const auto x = problem.initialGuess();
    const auto curve = theta_model::Build(problem.start, problem.end, 3, x);
    MincoThetaSConfig config;
    config.discretization = ThetaDiscretization::EXACT;
    config.solver_epsilon_time = 0;
    config.solver_weight_velocity = config.solver_weight_acceleration = 0;
    config.solver_weight_steer_angle = config.solver_weight_steer_rate = 0;
    config.solver_weight_duration_balance = 0;
    config.weight_safe = config.weight_comf = 0;
    const ESDFMap map(GridMap(0.5, 60, 60, {-15, -15}, {}));
    const VehicleFootprintModel vehicle({4.3, 1.8, 2.7, 0.6, 0.8});
    const MincoThetaSEsdfPenalty field(map, vehicle, config);
    const BicycleKinematicsExtractor kinematics(config);
    const auto result =
        theta_model::Evaluate(problem, kinematics, x, field, {0, 0, 1});
    double jerk = 0;
    for (int i = 0; i < 3; ++i) {
        const double t = curve.duration(i);
        double integral = 0;
        for (int q : {-1, 0, 1}) {
            const double time = 0.5 * t * (1 + q * std::sqrt(0.6));
            const auto value = curve.evaluateSegment(i, time, 3);
            integral += (q == 0 ? 8 : 5) * t / 18 *
                        (config.weight_jerk_theta * value.x() * value.x() +
                         config.weight_jerk_s * value.y() * value.y());
        }
        jerk += integral;
        EXPECT_NEAR(result.explicit_time[i], -5 * integral / t,
                    1e-9 * integral);
        // 固定航点的全导数减去显式项，剩余量与转置装配的隐式项对拍。
        const double tau_prime =
            MincoThetaSTrajectory::TauToDurationDerivative(x[4 + i]);
        const double implicit =
            result.gradient[4 + i] / tau_prime - result.explicit_time[i];
        const auto cost = [&](double duration) {
            auto vars = x;
            vars[4 + i] = MincoThetaSTrajectory::DurationToTau(duration);
            return theta_model::Evaluate(problem, kinematics, vars, field,
                                         {0, 0, 1})
                .cost.total;
        };
        const double fd = (cost(t + 1e-5) - cost(t - 1e-5)) / 2e-5;
        EXPECT_NEAR(fd - result.explicit_time[i], implicit,
                    1e-6 * std::max(1.0, std::abs(implicit)));
    }
    EXPECT_NEAR(result.terms[0], jerk, 1e-10 * jerk);
    EXPECT_THROW(theta_model::Build(problem.start, problem.end, 3,
                                    Eigen::VectorXd::Zero(4)),
                 std::invalid_argument);
}
}
}
