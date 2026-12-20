#pragma once

#include <array>

#include "minco_theta_s_solver.h"
#include "theta_quadrature.h"

namespace apa_post_processor::theta_model {
// 单次求值输出。各分项顺序与离线记录器一致。
struct Evaluation {
    // 主求解保留原PHR分解，预处理只使用总值。
    MincoThetaSCostBreakdown cost;
    // 决策梯度顺序为内部航点、时间变量、终点里程。
    Eigen::VectorXd gradient;
    // 时长梯度按T分列，供分辨显式项和隐式项。
    Eigen::VectorXd explicit_time;
    // 终点跟踪与PHR项在不同阶段互斥。
    std::array<double, 8> terms{};
};
// 按内部航点、时长原像、末端里程的顺序生成约化向量。
Eigen::VectorXd Pack(const Vectors& points,
                     const std::vector<double>& durations, double final_arc);
// 两阶段共用的变量解包及双右端消元。
MincoThetaSTrajectory Build(const MincoThetaSBoundaryCondition2d& start,
                            MincoThetaSBoundaryCondition2d end, int count,
                            const Eigen::VectorXd& x);
// 双右端伴随投影，另返回起末PVA对两维边界的偏导。
using BoundaryGradient = Eigen::Matrix<double, 6, 2>;
Eigen::VectorXd ProjectWithBoundary(
    const MincoThetaSTrajectory& curve, const MincoThetaSTrajectory::CoeffMatrix& dc,
    const Eigen::VectorXd& dt, const Eigen::VectorXd& x, const Grid& grid,
    int intervals, BoundaryGradient& boundary);
// 预处理从同一网格读取各段末端跟踪位置。
Evaluation Evaluate(const MincoThetaSPreprocessorProblem& problem,
                    const BicycleKinematicsExtractor& kinematics,
                    const Eigen::VectorXd& x);
// 主求解保留逐节点避障、闭式跃度及末端增广项。
Evaluation Evaluate(const MincoThetaSSolverProblem& problem,
                    const BicycleKinematicsExtractor& kinematics,
                    const Eigen::VectorXd& x,
                    const MincoThetaSEsdfPenalty& field,
                    const MincoThetaSMultiplierState& state);
}
