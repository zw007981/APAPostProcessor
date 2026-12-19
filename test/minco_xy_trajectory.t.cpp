#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

#include "core/MINCO_XY/minco_xy_trajectory.h"

namespace apa_post_processor {
namespace {

// 测试用蠕行速度 (m/s)：与 MincoXyConfig 的默认值一致
constexpr double kCreepSpeed = 0.05;

// 一个完整的多 maneuver 轨迹问题实例（FD 对拍时按字段逐个扰动）
struct TestProblem {
    MincoXyBoundaryCondition start;
    MincoXyBoundaryCondition end;
    std::vector<MincoXyGearPoint> gear_points;
    std::vector<MincoXyManeuverInput> maneuvers;
};

// 单段 5 阶多项式 Hermite 插值的手推解析系数（归一化 tau=t/T 基）。
// 由端点位置/速度/加速度六个约束直接解出，供系数级精度对拍。
Eigen::Matrix<double, 6, 1> BuildAnalyticHermiteCoeffs(double start_pos,
                                                       double start_vel,
                                                       double start_acc,
                                                       double end_pos,
                                                       double end_vel,
                                                       double end_acc,
                                                       double duration) {
    const double c0 = start_pos;
    const double c1 = start_vel * duration;
    const double c2 = 0.5 * start_acc * duration * duration;
    const double d_pos = end_pos - (c0 + c1 + c2);
    const double d_vel = end_vel * duration - (c1 + 2.0 * c2);
    const double d_acc = end_acc * duration * duration - 2.0 * c2;
    Eigen::Matrix<double, 6, 1> coeffs;
    coeffs << c0, c1, c2,                          //
        10.0 * d_pos - 4.0 * d_vel + 0.5 * d_acc,  //
        -15.0 * d_pos + 7.0 * d_vel - d_acc,       //
        6.0 * d_pos - 3.0 * d_vel + 0.5 * d_acc;   //
    return coeffs;
}

// 构造 3 maneuver 的固定测试问题：前进→倒车→前进，片数 2/3/1。
// 方向签名必须相邻相反（换挡必然反向），首末边界与首末 maneuver 一致。
void BuildThreeManeuverProblem(TestProblem* problem) {
    problem->start.position = {0.0, 0.0};
    problem->start.heading = 0.1;
    problem->start.direction_sign = 1.0;
    problem->end.position = {3.2, 1.4};
    problem->end.heading = 1.2;
    problem->end.direction_sign = 1.0;
    problem->gear_points = {{{1.0, 0.2}, 0.3}, {{2.0, 0.9}, 0.6}};
    MincoXyManeuverInput first;
    first.num_pieces = 2;
    first.duration = 1.3;
    first.direction_sign = 1.0;
    first.waypoints = {{0.5, 0.1}};
    MincoXyManeuverInput second;
    second.num_pieces = 3;
    second.duration = 1.7;
    second.direction_sign = -1.0;
    second.waypoints = {{1.5, 0.5}, {1.8, 0.7}};
    MincoXyManeuverInput third;
    third.num_pieces = 1;
    third.duration = 0.9;
    third.direction_sign = 1.0;
    problem->maneuvers = {first, second, third};
}

// 按问题实例构建轨迹（每次重建，供 FD 对拍使用）
MincoXyTrajectory BuildTrajectory(const TestProblem& problem,
                                  double creep_speed = kCreepSpeed) {
    MincoXyTrajectory trajectory(creep_speed);
    trajectory.setTrajectory(problem.start, problem.end, problem.gear_points,
                             problem.maneuvers);
    return trajectory;
}

// 五点中心差分 [-f(x+2h)+8f(x+h)-8f(x-h)+f(x-2h)]/(12h)，截断误差
// O(h^4)。入参 func 以"相对当前取值的偏移量"为自变量（各用例统一按
// 偏移语义调用，避免绝对值与偏移量两种语义混用而静默放大差分步长）
double CentralDifference5(const std::function<double(double)>& func,
                          double step) {
    return (-func(2.0 * step) + 8.0 * func(step) - 8.0 * func(-step) +
            func(-2.0 * step)) /
           (12.0 * step);
}

// 相对误差（分母至少取 1，避免解析值接近零时伪报微小绝对误差）
double RelativeError(double analytic, double numeric) {
    return std::abs(analytic - numeric) / std::max(1.0, std::abs(analytic));
}

// 按边界类型与方向签名合成期望速度：σ̇=η·v̄·u(θ)
Eigen::Vector2d CreepVelocity(double creep_speed, double heading, double sign) {
    return sign * creep_speed *
           Eigen::Vector2d(std::cos(heading), std::sin(heading));
}

// 虚拟时间映射左侧分支（τ<0）T=2/(τ²-2τ+2) 的解析 0~3 阶导，与实现
// 分支公式独立推导，用于 C⁰~C³ 连续性的直接对拍
double LeftBranchDerivative(double tau, int order) {
    const double shifted = 1.0 - tau;
    const double denom = shifted * shifted + 1.0;
    if (order == 0) {
        return 2.0 / denom;
    }
    if (order == 1) {
        return 4.0 * shifted / (denom * denom);
    }
    if (order == 2) {
        return -4.0 / (denom * denom) +
               16.0 * shifted * shifted / (denom * denom * denom);
    }
    return -48.0 * shifted / (denom * denom * denom) +
           96.0 * shifted * shifted * shifted /
               (denom * denom * denom * denom);
}

// 测试单段轨迹的系数与手推 Hermite 解析解逐位一致。
// 因为 M=1 时块三对角系统退化为标准两点 Hermite 插值、存在闭式解，
// 所以装配与求解链路的最小正确性由该用例钉住。
TEST(MincoXyTrajectoryTest, SinglePieceMatchesAnalyticHermiteSolution) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    problem.maneuvers.resize(1);
    problem.gear_points.clear();
    problem.end.position = {1.9, 0.7};
    problem.end.heading = -0.4;
    problem.end.direction_sign = problem.start.direction_sign;
    problem.maneuvers.front().waypoints.clear();
    problem.maneuvers.front().num_pieces = 1;
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    const Eigen::Vector2d start_velocity =
        CreepVelocity(kCreepSpeed, problem.start.heading,
                      problem.start.direction_sign);
    const Eigen::Vector2d end_velocity =
        CreepVelocity(kCreepSpeed, problem.end.heading,
                      problem.end.direction_sign);
    ASSERT_EQ(trajectory.numManeuvers(), 1);
    ASSERT_EQ(trajectory.numPieces(0), 1);
    const double duration = trajectory.maneuverDuration(0);
    for (int dim = 0; dim < 2; ++dim) {
        const Eigen::Matrix<double, 6, 1> expected = BuildAnalyticHermiteCoeffs(
            problem.start.position(dim), start_velocity(dim), 0.0,
            problem.end.position(dim), end_velocity(dim), 0.0, duration);
        const MincoXyCoeffMatrix& actual =
            (dim == 0) ? trajectory.coeffsX(0) : trajectory.coeffsY(0);
        EXPECT_LT((actual.col(0) - expected).cwiseAbs().maxCoeff(), 1e-12);
    }
}

// 测试蠕行边界结构性质：换挡点与首末点的速度幅值恰为 v̄、方向按
// σ̇=±v̄·u(θ^g) 唯一确定、位置精确命中、二阶导恒为零。
// 因为蠕行机制的全部意义就在这组结构性质（奇异点被钉住且方向反转
// 由跳变条件吸收），所以必须逐点精确钉住。注意理想化 cusp 处速度不
// 连续，换挡点两侧速度必须按 piece 级接口分别求值。
TEST(MincoXyTrajectoryTest, CreepBoundaryStructureIsExact) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    // 换挡点：前侧末速度 = +v^g、后侧首速度 = -v^g（跳变量 2v̄）
    for (int gear = 0; gear < 2; ++gear) {
        const Eigen::Vector2d expected_velocity = CreepVelocity(
            kCreepSpeed, problem.gear_points[gear].heading, 1.0);
        const Eigen::Vector2d pre_shift = trajectory.evaluatePiece(
            gear, trajectory.numPieces(gear) - 1,
            trajectory.pieceDuration(gear), 1);
        const Eigen::Vector2d post_shift =
            trajectory.evaluatePiece(gear + 1, 0, 0.0, 1);
        EXPECT_LT((pre_shift - expected_velocity).cwiseAbs().maxCoeff(),
                  1e-12);
        EXPECT_LT((post_shift + expected_velocity).cwiseAbs().maxCoeff(),
                  1e-12);
        EXPECT_NEAR(pre_shift.norm(), kCreepSpeed, 1e-12);
        EXPECT_NEAR(post_shift.norm(), kCreepSpeed, 1e-12);
        EXPECT_NEAR((pre_shift - post_shift).norm(), 2.0 * kCreepSpeed,
                    1e-12);
        // 位置连续、二阶导为零（式 66c 在 s=3 时钉住二阶）
        const Eigen::Vector2d pre_position = trajectory.evaluatePiece(
            gear, trajectory.numPieces(gear) - 1,
            trajectory.pieceDuration(gear), 0);
        const Eigen::Vector2d post_position =
            trajectory.evaluatePiece(gear + 1, 0, 0.0, 0);
        EXPECT_LT((pre_position - problem.gear_points[gear].position)
                      .cwiseAbs()
                      .maxCoeff(),
                  1e-12);
        EXPECT_LT((pre_position - post_position).cwiseAbs().maxCoeff(),
                  1e-12);
        EXPECT_NEAR(trajectory
                        .evaluatePiece(gear, trajectory.numPieces(gear) - 1,
                                       trajectory.pieceDuration(gear), 2)
                        .norm(),
                    0.0, 1e-12);
        EXPECT_NEAR(trajectory.evaluatePiece(gear + 1, 0, 0.0, 2).norm(), 0.0,
                    1e-12);
    }
    EXPECT_NEAR(trajectory.evaluate(0.0, 2).norm(), 0.0, 1e-12);
    EXPECT_NEAR(trajectory.evaluate(trajectory.totalDuration(), 2).norm(), 0.0,
                1e-12);
    // 首末蠕行边界：位置与速度按 η·v̄·u(θ) 合成
    EXPECT_LT((trajectory.evaluate(0.0, 0) - problem.start.position)
                  .cwiseAbs()
                  .maxCoeff(),
              1e-12);
    EXPECT_LT((trajectory.evaluate(0.0, 1) -
               CreepVelocity(kCreepSpeed, problem.start.heading,
                             problem.start.direction_sign))
                  .cwiseAbs()
                  .maxCoeff(),
              1e-12);
    EXPECT_LT((trajectory.evaluate(trajectory.totalDuration(), 0) -
               problem.end.position)
                  .cwiseAbs()
                  .maxCoeff(),
              1e-12);
    EXPECT_LT((trajectory.evaluate(trajectory.totalDuration(), 1) -
               CreepVelocity(kCreepSpeed, problem.end.heading,
                             problem.end.direction_sign))
                  .cwiseAbs()
                  .maxCoeff(),
              1e-12);
}

// 测试首末航向由式 (1b) 自动成立：θ=atan2(η·σ̇_y, η·σ̇_x) 在首末点分别
// 等于输入航向。因为 2.4 节把"首末速度方向不是优化变量"写进了建模约定，
// 该等式是航向正确性的唯一校验点（本例整体翻转为倒车起步、倒车收尾，
// 覆盖 η=-1 的合成分支，并保持相邻方向签名交替）。
TEST(MincoXyTrajectoryTest, BoundaryHeadingsFollowFromVelocityAndSign) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    problem.start.direction_sign = -1.0;
    problem.end.direction_sign = -1.0;
    problem.maneuvers[0].direction_sign = -1.0;
    problem.maneuvers[1].direction_sign = 1.0;
    problem.maneuvers[2].direction_sign = -1.0;
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    const Eigen::Vector2d start_velocity = trajectory.evaluate(0.0, 1);
    const double start_heading =
        std::atan2(problem.start.direction_sign * start_velocity.y(),
                   problem.start.direction_sign * start_velocity.x());
    EXPECT_NEAR(std::remainder(start_heading - problem.start.heading, 2.0 * M_PI),
                0.0, 1e-12);
    const Eigen::Vector2d end_velocity =
        trajectory.evaluate(trajectory.totalDuration(), 1);
    const double end_heading =
        std::atan2(problem.end.direction_sign * end_velocity.y(),
                   problem.end.direction_sign * end_velocity.x());
    EXPECT_NEAR(std::remainder(end_heading - problem.end.heading, 2.0 * M_PI),
                0.0, 1e-12);
}

// 测试 maneuver 内的片间连续性（0~4 阶）与内部路径点精确命中。
// 因为块行布局的设计意图就是"C⁴ 连续 + 逐点过路径点"，布局写错时
// 求值仍可能有限值，只有逐结点对拍才能暴露。
TEST(MincoXyTrajectoryTest, InteriorKnotsAreC4AndHitWaypoints) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        const double piece_duration = trajectory.pieceDuration(maneuver);
        const auto& waypoints = problem.maneuvers[maneuver].waypoints;
        for (int piece = 0; piece + 1 < trajectory.numPieces(maneuver);
             ++piece) {
            const double knot_time = (piece + 1) * piece_duration;
            for (int order = 0; order <= 4; ++order) {
                const Eigen::Vector2d left =
                    trajectory.evaluatePiece(maneuver, piece, knot_time, order);
                const Eigen::Vector2d right = trajectory.evaluatePiece(
                    maneuver, piece + 1, 0.0, order);
                EXPECT_LT((left - right).cwiseAbs().maxCoeff(), 1e-10);
                if (order == 0) {
                    EXPECT_LT((left - waypoints[piece]).cwiseAbs().maxCoeff(),
                              1e-12);
                }
            }
        }
    }
}

// 测试求值时刻定位与段内局部时刻求值一致、轨迹中途不经折点跳变。
// 因为 evaluate 走累计时刻定位、evaluatePiece 走直接索引，两条路径
// 若下标约定不一致，段边界附近会静默取错片。
TEST(MincoXyTrajectoryTest, GlobalAndPiecewiseEvaluationAgree) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    double elapsed = 0.0;
    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        const double piece_duration = trajectory.pieceDuration(maneuver);
        for (int piece = 0; piece < trajectory.numPieces(maneuver); ++piece) {
            for (int order = 0; order <= 3; ++order) {
                const double local_time = 0.37 * piece_duration;
                const Eigen::Vector2d expected =
                    trajectory.evaluatePiece(maneuver, piece, local_time,
                                             order);
                const Eigen::Vector2d actual =
                    trajectory.evaluate(elapsed + local_time, order);
                EXPECT_LT((expected - actual).cwiseAbs().maxCoeff(), 1e-12);
            }
            elapsed += piece_duration;
        }
    }
    EXPECT_NEAR(elapsed, trajectory.totalDuration(), 1e-12);
}

// 测试时间累计：maneuverStartTime 与逐段时长自洽、总时长为各段之和。
TEST(MincoXyTrajectoryTest, DurationsAccumulateConsistently) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    double expected_start = 0.0;
    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        EXPECT_NEAR(trajectory.maneuverStartTime(maneuver), expected_start,
                    1e-12);
        EXPECT_NEAR(trajectory.pieceDuration(maneuver),
                    trajectory.maneuverDuration(maneuver) /
                        trajectory.numPieces(maneuver),
                    1e-12);
        expected_start += trajectory.maneuverDuration(maneuver);
    }
    EXPECT_NEAR(trajectory.totalDuration(), expected_start, 1e-12);
}

// 测试 jerk 闭式代价与数值积分一致。
// 因为闭式二次型 Q(c)/δT⁵ 是后续全部梯度链的基准量，其正确性必须先
// 独立于梯度被验证。
TEST(MincoXyTrajectoryTest, JerkCostMatchesNumericalQuadrature) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);

    double numeric_cost = 0.0;
    // 辛普森法则：被积函数为四次以下多项式，误差主导项 O(h⁴)，2000 段
    // 已把求积误差压到闭式代价的舍入量级以下
    constexpr int kSubintervals = 2000;
    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        const double piece_duration = trajectory.pieceDuration(maneuver);
        for (int piece = 0; piece < trajectory.numPieces(maneuver); ++piece) {
            const double step = piece_duration / kSubintervals;
            double weighted_sum = 0.0;
            for (int k = 0; k <= kSubintervals; ++k) {
                const double weight =
                    (k == 0 || k == kSubintervals)
                        ? 1.0
                        : ((k % 2 == 0) ? 2.0 : 4.0);
                weighted_sum +=
                    weight * trajectory.evaluatePiece(maneuver, piece, k * step,
                                                      3)
                                 .squaredNorm();
            }
            numeric_cost += step / 3.0 * weighted_sum;
        }
    }
    const MincoXyJerkTerms terms = trajectory.jerkTerms();
    EXPECT_LT(RelativeError(terms.cost, numeric_cost), 1e-9);
    EXPECT_GT(terms.cost, 0.0);
}

// 测试式 6/7 与式 70/71 的解析梯度经五点中心差分对拍（路径点与段时长）。
// 因为式 7 的显式项与伴随反传的隐式项只有相加后才等于总导数，两者
// 必须同时被验证，否则容易出现"各自自洽、相加错符号"的静默缺陷。
TEST(MincoXyTrajectoryTest, WaypointAndDurationGradientsMatchCentralDifference) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory base = BuildTrajectory(problem);
    const MincoXyJerkTerms terms = base.jerkTerms();
    const MincoXyAdjointGradients adjoint =
        base.propagateAdjoint(terms.gradients.x, terms.gradients.y);
    constexpr double kStep = 1e-5;

    // 内部路径点：∂J/∂q 全部来自伴随反传
    for (int maneuver = 0; maneuver < base.numManeuvers(); ++maneuver) {
        for (int index = 0;
             index < static_cast<int>(problem.maneuvers[maneuver].waypoints.size());
             ++index) {
            for (int dim = 0; dim < 2; ++dim) {
                auto cost_at = [&](double offset) {
                    TestProblem perturbed = problem;
                    perturbed.maneuvers[maneuver].waypoints[index](dim) +=
                        offset;
                    return BuildTrajectory(perturbed).jerkTerms().cost;
                };
                const double numeric = CentralDifference5(cost_at, kStep);
                const double analytic =
                    adjoint.waypoints[maneuver][index](dim);
                EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
            }
        }
    }
    // 段时长：显式项（式 7 的归一化基口径）+ 隐式项（伴随）之和
    for (int maneuver = 0; maneuver < base.numManeuvers(); ++maneuver) {
        auto cost_at = [&](double offset) {
            TestProblem perturbed = problem;
            perturbed.maneuvers[maneuver].duration += offset;
            return BuildTrajectory(perturbed).jerkTerms().cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const double analytic = terms.gradients.durations[maneuver] +
                                adjoint.durations[maneuver];
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
}

// cusp 目标曲率 κ* 的结构测试：换挡边界加速度精确取派生值
// a^g=κ*·v̄²·u⊥(θ^g)，且两侧 maneuver 边界实测 κ 都等于 κ*（κ 连续穿过
// 换挡点）；首末边界的二阶导仍钉零（停车态物理语义不变）；κ*=0 的默认
// 值即旧的钉零行为（全量既有用例逐位复现由其余测试覆盖）
TEST(MincoXyTrajectoryTest, CuspCurvatureLandsAsBoundaryCurvature) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const double kappa0 = 0.12;
    const double kappa1 = -0.15;
    problem.gear_points[0].cusp_curvature = kappa0;
    problem.gear_points[1].cusp_curvature = kappa1;
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);
    for (int gear = 0; gear < 2; ++gear) {
        const double kappa = (gear == 0) ? kappa0 : kappa1;
        const double heading = problem.gear_points[gear].heading;
        const Eigen::Vector2d expected_accel =
            kappa * kCreepSpeed * kCreepSpeed *
            Eigen::Vector2d(-std::sin(heading), std::cos(heading));
        const Eigen::Vector2d pre = trajectory.evaluatePiece(
            gear, trajectory.numPieces(gear) - 1,
            trajectory.pieceDuration(gear), 2);
        const Eigen::Vector2d post =
            trajectory.evaluatePiece(gear + 1, 0, 0.0, 2);
        EXPECT_LT((pre - expected_accel).cwiseAbs().maxCoeff(), 1e-12);
        EXPECT_LT((post - expected_accel).cwiseAbs().maxCoeff(), 1e-12);
        // 两侧实测 κ=η(v×a)/|v|³ 都等于 η_pre·κ*（η 与 σ̇ 同时反号使两侧
        // 同值；几何曲率 κ_geo=κ* 本身 η 无关，运动曲率才带 η——倒车通过
        // 同一左弯须向右打轮，符号随方向翻转是物理正确的）
        const double expected_kappa =
            trajectory.directionSign(gear) * kappa;
        for (const bool pre_side : {true, false}) {
            const int maneuver = pre_side ? gear : gear + 1;
            const int piece =
                pre_side ? trajectory.numPieces(maneuver) - 1 : 0;
            const double local = pre_side ? trajectory.pieceDuration(maneuver)
                                          : 0.0;
            const Eigen::Vector2d velocity =
                trajectory.evaluatePiece(maneuver, piece, local, 1);
            const Eigen::Vector2d acceleration =
                trajectory.evaluatePiece(maneuver, piece, local, 2);
            const double cross = velocity.x() * acceleration.y() -
                                 velocity.y() * acceleration.x();
            const double speed = velocity.norm();
            const double measured = trajectory.directionSign(maneuver) *
                                    cross / (speed * speed * speed);
            EXPECT_NEAR(measured, expected_kappa, 1e-12);
        }
    }
    // 首末边界二阶导仍钉零（停车态物理语义不变）
    EXPECT_NEAR(trajectory.evaluate(0.0, 2).norm(), 0.0, 1e-12);
    EXPECT_NEAR(trajectory.evaluate(trajectory.totalDuration(), 2).norm(), 0.0,
                1e-12);
}

// θ^g 组合梯度（式 72 极坐标速度项 + 派生边界加速度链式项）的中心差分
// 对拍：κ* 非零时 a^g 随 θ^g 旋转，链式项 −κ*·v̄²·u(θ^g)·∂J/∂a^g 缺一
// 即错
TEST(MincoXyTrajectoryTest, ComposedGearAngleGradientMatchesCentralDifference) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    problem.gear_points[0].cusp_curvature = 0.12;
    problem.gear_points[1].cusp_curvature = -0.15;
    const MincoXyTrajectory base = BuildTrajectory(problem);
    const MincoXyJerkTerms terms = base.jerkTerms();
    const MincoXyAdjointGradients adjoint =
        base.propagateAdjoint(terms.gradients.x, terms.gradients.y);
    constexpr double kStep = 1e-5;
    for (int gear = 0; gear < static_cast<int>(problem.gear_points.size());
         ++gear) {
        auto cost_at = [&](double offset) {
            TestProblem perturbed = problem;
            perturbed.gear_points[gear].heading += offset;
            return BuildTrajectory(perturbed).jerkTerms().cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const MincoXyGearPoint& gear_point = problem.gear_points[gear];
        const double analytic = MincoXyTrajectory::GearAngleGradientComposed(
            kCreepSpeed, gear_point.heading, gear_point.cusp_curvature,
            adjoint.gear_velocities[gear], adjoint.gear_accelerations[gear]);
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
}

// 测试换挡位置梯度（式 70）与换挡方向角梯度（式 72）的解析值经中心
// 差分对拍。因为换挡变量是跨 maneuver 共享的优化自由度，式 70 的
// 两项缺一即错，式 72 的极坐标链也必须在 μ=±1 两类方向下成立。
TEST(MincoXyTrajectoryTest, GearGradientsMatchCentralDifference) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    const MincoXyTrajectory base = BuildTrajectory(problem);
    const MincoXyJerkTerms terms = base.jerkTerms();
    const MincoXyAdjointGradients adjoint =
        base.propagateAdjoint(terms.gradients.x, terms.gradients.y);
    constexpr double kStep = 1e-5;

    for (int gear = 0; gear < static_cast<int>(problem.gear_points.size());
         ++gear) {
        for (int dim = 0; dim < 2; ++dim) {
            auto cost_at = [&](double offset) {
                TestProblem perturbed = problem;
                perturbed.gear_points[gear].position(dim) += offset;
                return BuildTrajectory(perturbed).jerkTerms().cost;
            };
            const double numeric = CentralDifference5(cost_at, kStep);
            const double analytic = adjoint.gear_positions[gear](dim);
            EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
        }
        auto cost_at = [&](double offset) {
            TestProblem perturbed = problem;
            perturbed.gear_points[gear].heading += offset;
            return BuildTrajectory(perturbed).jerkTerms().cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const double analytic = MincoXyTrajectory::GearAngleGradient(
            kCreepSpeed, problem.gear_points[gear].heading,
            adjoint.gear_velocities[gear]);
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
}

// 测试虚拟时间映射的双射性、单调性与解析导数（式 73/75）。
// 因为 T>0 的正性约束完全由该映射消去，映射若有非单调或非双射区段，
// 优化器会在对应区段失去对时长的控制。
TEST(MincoXyTrajectoryTest, VirtualTimeMappingIsBijectiveWithAnalyticDerivative) {
    constexpr double kStep = 1e-4;
    for (double tau = -6.0; tau <= 6.0; tau += 0.25) {
        const double duration = MincoXyTrajectory::TauToDuration(tau);
        EXPECT_GT(duration, 0.0);
        EXPECT_NEAR(MincoXyTrajectory::DurationToTau(duration), tau, 1e-9);
        auto duration_at = [tau](double offset) {
            return MincoXyTrajectory::TauToDuration(tau + offset);
        };
        const double numeric = CentralDifference5(duration_at, kStep);
        EXPECT_LT(
            RelativeError(MincoXyTrajectory::TauToDurationDerivative(tau),
                          numeric),
            1e-6);
        EXPECT_LT(RelativeError(
                      MincoXyTrajectory::DurationToTauDerivative(duration),
                      1.0 / numeric),
                  1e-6);
    }
    EXPECT_NEAR(MincoXyTrajectory::TauToDuration(-60.0), 0.0, 1e-2);
    EXPECT_GT(MincoXyTrajectory::TauToDuration(-60.0), 0.0);
    EXPECT_GT(MincoXyTrajectory::TauToDuration(60.0), 1800.0);
}

// 测试映射在 τ=0 衔接点的 C⁰~C³ 连续：左右分支的解析 0~3 阶导在衔接
// 点相等、且实现给出的一阶导与所在分支公式一致。因为 L-BFGS 的曲率
// 条件依赖目标函数的光滑性，衔接点若仅有 C¹/C²，割线曲率对 (s_k,y_k)
// 会被折点污染。
TEST(MincoXyTrajectoryTest, VirtualTimeMappingIsC3AtJunction) {
    EXPECT_NEAR(MincoXyTrajectory::TauToDuration(0.0), 1.0, 1e-12);
    EXPECT_NEAR(LeftBranchDerivative(0.0, 0), 1.0, 1e-12);
    for (int order = 1; order <= 3; ++order) {
        // 右侧分支 T=0.5τ²+τ+1：一阶 1、二阶 1、三阶 0
        const double right = (order == 3) ? 0.0 : 1.0;
        EXPECT_NEAR(LeftBranchDerivative(0.0, order), right, 1e-12);
    }
    // 实现给出的解析导数必须与所在分支公式一致
    for (const double tau : {-1.5, -0.25}) {
        EXPECT_NEAR(MincoXyTrajectory::TauToDurationDerivative(tau),
                    LeftBranchDerivative(tau, 1), 1e-12);
    }
    for (const double tau : {0.25, 1.5}) {
        EXPECT_NEAR(MincoXyTrajectory::TauToDurationDerivative(tau),
                    tau + 1.0, 1e-12);
    }
}

// 测试式 75：经虚拟时间的链式反传（∂W/∂τ = dT/dτ·∂K/∂T）与直接对 τ
// 差分一致。因为求解器只在 τ 空间迭代，该链若错符号则时长方向全反。
TEST(MincoXyTrajectoryTest, VirtualTimeChainMatchesCentralDifference) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    constexpr double kTau = 0.35;
    auto cost_at_tau = [&](double tau_offset) {
        TestProblem perturbed = problem;
        perturbed.maneuvers[1].duration =
            MincoXyTrajectory::TauToDuration(kTau + tau_offset);
        return BuildTrajectory(perturbed).jerkTerms().cost;
    };
    auto cost_at_duration = [&](double duration_offset) {
        TestProblem perturbed = problem;
        // 必须在与 τ 差分同一点展开：∂K/∂T 的评估点取 T(τ)
        perturbed.maneuvers[1].duration =
            MincoXyTrajectory::TauToDuration(kTau) + duration_offset;
        return BuildTrajectory(perturbed).jerkTerms().cost;
    };
    constexpr double kStep = 1e-5;
    const double numeric_tau = CentralDifference5(cost_at_tau, kStep);
    const double numeric_duration =
        CentralDifference5(cost_at_duration, kStep);
    const double analytic =
        MincoXyTrajectory::TauToDurationDerivative(kTau) * numeric_duration;
    EXPECT_LT(RelativeError(analytic, numeric_tau), 1e-5);
}

// 测试极端段时长比下的有限性：段时长相差数个数量级时，系数装配、jerk
// 项与其伴随梯度仍返回有限值，且端点位置与边界一致。因为融化会主动
// 压缩冗余段时长，K(T) 条件数恶化是已登记的边界。
TEST(MincoXyTrajectoryTest, ExtremeDurationsStayFinite) {
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    problem.maneuvers[0].duration = 1e-3;
    problem.maneuvers[1].duration = 1e2;
    problem.maneuvers[2].duration = 2e-2;
    const MincoXyTrajectory trajectory = BuildTrajectory(problem);
    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        EXPECT_TRUE(trajectory.coeffsX(maneuver).allFinite());
        EXPECT_TRUE(trajectory.coeffsY(maneuver).allFinite());
    }
    const Eigen::Vector2d at_start = trajectory.evaluate(0.0, 0);
    const Eigen::Vector2d at_end =
        trajectory.evaluate(trajectory.totalDuration(), 0);
    EXPECT_LT((at_start - problem.start.position).norm(), 1e-6);
    EXPECT_LT((at_end - problem.end.position).norm(), 1e-6);
    const MincoXyJerkTerms terms = trajectory.jerkTerms();
    EXPECT_TRUE(std::isfinite(terms.cost));
    for (const double gradient : terms.gradients.durations) {
        EXPECT_TRUE(std::isfinite(gradient));
    }
    const MincoXyAdjointGradients adjoint =
        trajectory.propagateAdjoint(terms.gradients.x, terms.gradients.y);
    for (const auto& waypoints : adjoint.waypoints) {
        for (const Eigen::Vector2d& gradient : waypoints) {
            EXPECT_TRUE(gradient.allFinite());
        }
    }
    for (const double gradient : adjoint.durations) {
        EXPECT_TRUE(std::isfinite(gradient));
    }
}

// 测试非法输入被显式拒绝：蠕行速度非正、段结构不一致、方向签名非法
// 或未交替、求值越界。因为静默接受非法结构会让上游错误以 NaN 形式
// 在若干层之后才暴露，边界必须在入口处收口。
TEST(MincoXyTrajectoryTest, InvalidInputsAreRejected) {
    EXPECT_THROW(MincoXyTrajectory(0.0), std::invalid_argument);
    EXPECT_THROW(MincoXyTrajectory(-0.1), std::invalid_argument);
    EXPECT_THROW(MincoXyTrajectory(std::nan("")), std::invalid_argument);
    TestProblem problem;
    BuildThreeManeuverProblem(&problem);
    MincoXyTrajectory trajectory(kCreepSpeed);
    // 未构建轨迹即求值
    EXPECT_THROW(trajectory.evaluate(0.0, 0), std::logic_error);
    EXPECT_THROW(trajectory.jerkTerms(), std::logic_error);
    // maneuver 为空
    EXPECT_THROW(trajectory.setTrajectory(problem.start, problem.end, {}, {}),
                 std::invalid_argument);
    // 换挡点数量与 maneuver 数不匹配
    EXPECT_THROW(trajectory.setTrajectory(problem.start, problem.end, {},
                                          problem.maneuvers),
                 std::invalid_argument);
    // 内部路径点数量与片数不匹配
    TestProblem bad_waypoints = problem;
    bad_waypoints.maneuvers[1].waypoints.resize(1);
    EXPECT_THROW(trajectory.setTrajectory(bad_waypoints.start, bad_waypoints.end,
                                          bad_waypoints.gear_points,
                                          bad_waypoints.maneuvers),
                 std::invalid_argument);
    // 段时长非正
    TestProblem bad_duration = problem;
    bad_duration.maneuvers[2].duration = 0.0;
    EXPECT_THROW(trajectory.setTrajectory(bad_duration.start, bad_duration.end,
                                          bad_duration.gear_points,
                                          bad_duration.maneuvers),
                 std::invalid_argument);
    // 方向签名非法
    TestProblem bad_sign = problem;
    bad_sign.maneuvers[0].direction_sign = 0.0;
    EXPECT_THROW(trajectory.setTrajectory(bad_sign.start, bad_sign.end,
                                          bad_sign.gear_points,
                                          bad_sign.maneuvers),
                 std::invalid_argument);
    // 相邻 maneuver 方向未交替（换挡必然反向）
    TestProblem bad_alternation = problem;
    bad_alternation.maneuvers[1].direction_sign = 1.0;
    EXPECT_THROW(trajectory.setTrajectory(bad_alternation.start,
                                          bad_alternation.end,
                                          bad_alternation.gear_points,
                                          bad_alternation.maneuvers),
                 std::invalid_argument);
    // 首末边界方向签名与首末 maneuver 不一致
    TestProblem bad_boundary = problem;
    bad_boundary.start.direction_sign = -1.0;
    EXPECT_THROW(trajectory.setTrajectory(bad_boundary.start, bad_boundary.end,
                                          bad_boundary.gear_points,
                                          bad_boundary.maneuvers),
                 std::invalid_argument);
    // 求值越界与阶数越界
    const MincoXyTrajectory built = BuildTrajectory(problem);
    EXPECT_THROW(built.evaluate(-1.0, 0), std::out_of_range);
    EXPECT_THROW(built.evaluate(built.totalDuration() + 1.0, 0),
                 std::out_of_range);
    EXPECT_THROW(built.evaluate(0.1, 6), std::invalid_argument);
    EXPECT_THROW(built.evaluate(0.1, -1), std::invalid_argument);
    EXPECT_THROW(built.evaluatePiece(0, 0, 0.1, 6), std::invalid_argument);
    EXPECT_THROW(built.evaluatePiece(3, 0, 0.1, 0), std::out_of_range);
    EXPECT_THROW(built.evaluatePiece(0, 2, 0.1, 0), std::out_of_range);
    EXPECT_THROW(built.numPieces(3), std::out_of_range);
    // 伴随反传尺寸不匹配
    std::vector<MincoXyCoeffMatrix> wrong_size;
    wrong_size.resize(2);
    EXPECT_THROW(built.propagateAdjoint(wrong_size, wrong_size),
                 std::invalid_argument);
    // 数量一致但逐 maneuver 形状不匹配：列数不等于片数（行数为编译期
    // 固定的 6，无法构造不匹配的行数），x/y 两侧各自单独越位一次，
    // 钉住形状校验的四个条件项
    std::vector<MincoXyCoeffMatrix> correct_shape;
    correct_shape.reserve(problem.maneuvers.size());
    for (const MincoXyManeuverInput& maneuver : problem.maneuvers) {
        correct_shape.push_back(MincoXyCoeffMatrix::Zero(
            MincoXyTrajectory::COEFFS_PER_PIECE, maneuver.num_pieces));
    }
    std::vector<MincoXyCoeffMatrix> wrong_columns = correct_shape;
    wrong_columns[1] = MincoXyCoeffMatrix::Zero(
        MincoXyTrajectory::COEFFS_PER_PIECE,
        problem.maneuvers[1].num_pieces + 1);
    EXPECT_THROW(built.propagateAdjoint(wrong_columns, correct_shape),
                 std::invalid_argument);
    EXPECT_THROW(built.propagateAdjoint(correct_shape, wrong_columns),
                 std::invalid_argument);
}
}  // namespace
}  // namespace apa_post_processor
