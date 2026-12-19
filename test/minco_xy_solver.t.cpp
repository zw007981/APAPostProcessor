#include <gtest/gtest.h>


#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_esdf_penalty.h"
#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
#include "core/MINCO_XY/minco_xy_maneuver_segmenter.h"
#include "core/MINCO_XY/minco_xy_solver.h"
#include "core/NMPC/vehicle_circle_geometry.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

// 栅格分辨率 (m)：128×128 栅格即 16m×16m 世界，直墙场与含障碍场共用尺度
constexpr double kResolution = 0.125;
constexpr int kMapCols = 128;
constexpr int kMapRows = 128;
// 标准车辆参数：与 ESDF 惩罚层测例同一碰撞模型（外圆 3 个、半径约 1.15m）
constexpr double kStandardLength = 4.3;
constexpr double kStandardWidth = 1.8;
constexpr double kStandardWheelbase = 2.7;
constexpr double kStandardMaxSteer = 0.6;
constexpr double kStandardMaxSteerRate = 0.8;
constexpr int kFootprintRows = 233;
constexpr int kOuterRowNum = 1;
// 紧凑车辆参数：含障碍场景使用（标准车外圆半径约 1.15m，贴路径障碍
// 要求的米级横移与 8m 量级合成路径的世界尺度不相称）
constexpr double kCompactLength = 2.6;
constexpr double kCompactWidth = 1.2;
constexpr double kCompactWheelbase = 1.6;
constexpr double kCompactMaxSteer = 0.6;
constexpr double kCompactMaxSteerRate = 0.8;
// 块条件数估计的不误报标定用片时长 (s)：健康片时长的估计在 1e2~1e4 量级
constexpr double kHealthyPieceDuration = 0.5;
// 直墙 ESDF 场解析区（D=x、∇D=(1,0) 逐位成立）的可用范围 (m)：
// x>=2*resolution 方能避开紧邻墙面的折点污染列，其余方向留 0.5m 余量
constexpr double kCleanMinX = 0.25;
constexpr double kCleanMaxX = 14.0;
constexpr double kCleanMinY = 0.5;
constexpr double kCleanMaxY = 15.5;
// 共享碰撞质量门 (m)：与生产交付门同口径
constexpr double kCollisionGate = 0.02;

// 构造第 0 列整列占据的直墙栅格（占据单元按栅格中心坐标给出）
std::vector<Position> BuildWallCells() {
    std::vector<Position> cells;
    cells.reserve(kMapRows);
    for (int row = 0; row < kMapRows; ++row) {
        cells.emplace_back(Position{0.0, row * kResolution});
    }
    return cells;
}

// 构造"直墙 + 矩形障碍块"栅格：块覆盖世界坐标 x∈[min_x,max_x]、
// y∈[min_y,max_y] 内的全部栅格中心，用于合成含障碍场景
std::vector<Position> BuildWallAndBlockCells(double min_x, double max_x,
                                             double min_y, double max_y) {
    std::vector<Position> cells = BuildWallCells();
    for (int row = 0; row < kMapRows; ++row) {
        for (int col = 0; col < kMapCols; ++col) {
            const double x = col * kResolution;
            const double y = row * kResolution;
            if (x >= min_x && x <= max_x && y >= min_y && y <= max_y) {
                cells.emplace_back(Position{x, y});
            }
        }
    }
    return cells;
}

// 按直线段生成等间距路径点（航向固定）；signed_length 为负时沿航向反方向
// 前进，Path 的方向推断据此切出 BACKWARD 段
std::vector<Pose> MakeStraightPoses(double start_x, double start_y,
                                    double heading, double signed_length,
                                    double step) {
    std::vector<Pose> poses;
    const double length = std::abs(signed_length);
    const double sign = (signed_length >= 0.0) ? 1.0 : -1.0;
    const int num_steps = static_cast<int>(std::ceil(length / step));
    poses.reserve(static_cast<std::size_t>(num_steps) + 1);
    for (int i = 0; i <= num_steps; ++i) {
        const double s = std::min(static_cast<double>(i) * step, length);
        poses.push_back(Pose{start_x + sign * s * std::cos(heading),
                             start_y + sign * s * std::sin(heading), heading});
    }
    return poses;
}

// 无障碍单段直行路径（单 maneuver）
Path MakeStraightPath(double start_x, double start_y, double heading,
                      double length) {
    Path path(MakeStraightPoses(start_x, start_y, heading, length, 0.05));
    path.finalize();
    return path;
}

// 把多段"从当前点沿航向的有符号位移"拼接成一条路径（相邻段共享换挡点，
// 航向全程不变），供前进/倒车混合场景复用
Path MakeMultiLegPath(double start_x, double start_y, double heading,
                      const std::vector<double>& signed_lengths) {
    std::vector<Pose> poses = MakeStraightPoses(
        start_x, start_y, heading, signed_lengths.front(), 0.05);
    for (std::size_t leg = 1; leg < signed_lengths.size(); ++leg) {
        const Pose cusp = poses.back();
        const double signed_length = signed_lengths[leg];
        const double sign = (signed_length >= 0.0) ? 1.0 : -1.0;
        const int num_steps =
            static_cast<int>(std::ceil(std::abs(signed_length) / 0.05));
        for (int i = 1; i <= num_steps; ++i) {
            const double s = std::min(0.05 * i, std::abs(signed_length));
            poses.push_back(Pose{cusp.x + sign * s * std::cos(heading),
                                 cusp.y + sign * s * std::sin(heading),
                                 heading});
        }
    }
    Path path(poses);
    path.finalize();
    return path;
}

// 多段错位换挡路径：每段给定航向（deg，车头朝向）与有符号位移，段间共享
// 换挡点。与"原路折返"不同，各段位移方向错开，使换挡场景不落入冗余段的
// 融化压力区（融化与拓扑修剪不在本层职责内）
Path MakeShuntPath(double start_x, double start_y,
                   const std::vector<std::pair<double, double>>& legs) {
    std::vector<Pose> poses;
    double x = start_x;
    double y = start_y;
    for (const auto& leg : legs) {
        const double heading = leg.first * M_PI / 180.0;
        const double signed_length = leg.second;
        const double sign = (signed_length >= 0.0) ? 1.0 : -1.0;
        const double length = std::abs(signed_length);
        const int num_steps =
            static_cast<int>(std::ceil(length / 0.05));
        for (int i = (poses.empty() ? 0 : 1); i <= num_steps; ++i) {
            const double s = std::min(0.05 * i, length);
            poses.push_back(Pose{x + sign * s * std::cos(heading),
                                 y + sign * s * std::sin(heading), heading});
        }
        x += sign * length * std::cos(heading);
        y += sign * length * std::sin(heading);
    }
    Path path(poses);
    path.finalize();
    return path;
}

// "前进-倒车-前进"三段往返路径：三段航向一致（车头不翻转，方向由位移
// 方向推断），是换挡点蠕行边界与方向反转跳变条件的验收场景
Path MakeForwardBackwardForwardPath(double start_x, double start_y,
                                    double heading, double forward_length,
                                    double backward_length,
                                    double final_length) {
    return MakeMultiLegPath(start_x, start_y, heading,
                            {forward_length, -backward_length, final_length});
}

// 五点中心差分 [-f(x+2h)+8f(x+h)-8f(x-h)+f(x-2h)]/(12h)，入参以"相对当前
// 取值的偏移量"为自变量
double CentralDifference5(const std::function<double(double)>& func,
                          double step) {
    return (-func(2.0 * step) + 8.0 * func(step) - 8.0 * func(-step) +
            func(-2.0 * step)) /
           (12.0 * step);
}

// 相对误差（分母至少取 1，避免解析值近零时伪报微小绝对误差）
double RelativeError(double analytic, double numeric) {
    return std::abs(analytic - numeric) / std::max(1.0, std::abs(analytic));
}

// 由最终轨迹稠密采样检查全部外圆的最大侵入不超过给定门限：时间步长与
// 空间步长同时不超过上限（取更密者），几何链直接复用罚层的双标准出口以
// 保持与优化同一口径
void ExpectDenseIntrusionBelow(const MincoXyTrajectory& trajectory,
                               const MincoXyEsdfPenalty& esdf_penalty,
                               double max_time_step, double max_space_step,
                               double limit) {
    double max_intrusion = 0.0;
    double time = 0.0;
    const double total_time = trajectory.totalDuration();
    while (time <= total_time) {
        const Eigen::Vector2d velocity = trajectory.evaluate(time, 1);
        const double speed = velocity.norm();
        ASSERT_GT(speed, 0.0);
        // 方向签名按所在 maneuver 取（换挡点之后段方向相反）
        double direction_sign = 1.0;
        double accumulated = 0.0;
        for (int i = 0; i < trajectory.numManeuvers(); ++i) {
            accumulated += trajectory.maneuverDuration(i);
            if (time <= accumulated + 1e-9) {
                direction_sign = trajectory.directionSign(i);
                break;
            }
        }
        const MincoXyEsdfMarginViolation margin =
            esdf_penalty.evaluateMarginViolation(
                trajectory.evaluate(time, 0), velocity, direction_sign);
        max_intrusion = std::max(max_intrusion, margin.safe);
        const double step =
            std::min(max_time_step, max_space_step / std::max(speed, 1e-3));
        time += std::max(step, 1e-6);
    }
    EXPECT_LE(max_intrusion, limit);
}

// 罚值参考尺度：全轨迹五类约束的 L1 罚值最大值，用作"节点贡献可忽略"
// 判定的基准
double ReferencePenaltyScale(const MincoXyTrajectory& trajectory,
                             const MincoXyFeasibilityPenalty& feasibility,
                             const MincoXyConfig& config) {
    const int lambda = config.feasibility_sample_intervals;
    double reference = 0.0;
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const double piece_duration = trajectory.pieceDuration(i);
        for (int piece = 0; piece < trajectory.numPieces(i); ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                MincoXyFeasibilitySample sample;
                const double local_time =
                    static_cast<double>(k) / lambda * piece_duration;
                sample.velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                sample.acceleration =
                    trajectory.evaluatePiece(i, piece, local_time, 2);
                sample.jerk = trajectory.evaluatePiece(i, piece, local_time, 3);
                sample.direction_sign = trajectory.directionSign(i);
                const MincoXyConstraintValues values =
                    feasibility.evaluateSample(sample);
                const double raw[] = {
                    values.velocity.value, values.tangential_accel.value,
                    values.normal_accel.value, values.curvature.value,
                    values.steer_rate.value};
                for (int c = 0; c < 5; ++c) {
                    reference = std::max(
                        reference,
                        MincoXyFeasibilityPenalty::L1Penalty(
                            raw[c], config.l1_boundary));
                }
            }
        }
    }
    return reference;
}

// 单个决策变量点上的折点校验：逐采样节点检查五类可行性约束是否落在
// "差分模板可用的光滑分支"——罚值恒为零的满足侧、远离 L1 分界点 a_0 的
// 大违反侧，或罚值相对参考尺度可忽略（≤1e-4）的过渡段节点。因为 L1 罚
// 的三阶导数在 0 与 a_0 处各有一个 6/a_0² 量级的跳变，模板一旦跨过
// 罚值可观的折点，五点差分的截断误差会被放大数个量级，梯度对拍结论随即
// 失效（实测：折点带内的节点把相对误差从 1e-9 抬到 1e-3 量级）
void ExpectPointAvoidsKink(const MincoXyTrajectory& trajectory,
                           const MincoXyFeasibilityPenalty& feasibility,
                           const MincoXyConfig& config,
                           double reference_scale) {
    const int lambda = config.feasibility_sample_intervals;
    // 大违反侧的判定阈值取分界点的 10 倍；可忽略阈值取参考尺度的 1e-4
    const double linear_branch = 10.0 * config.l1_boundary;
    const double negligible = 1e-4 * std::max(reference_scale, 1e-12);
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const double piece_duration = trajectory.pieceDuration(i);
        for (int piece = 0; piece < trajectory.numPieces(i); ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                MincoXyFeasibilitySample sample;
                sample.velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                sample.acceleration =
                    trajectory.evaluatePiece(i, piece, local_time, 2);
                sample.jerk = trajectory.evaluatePiece(i, piece, local_time, 3);
                sample.direction_sign = trajectory.directionSign(i);
                const MincoXyConstraintValues values =
                    feasibility.evaluateSample(sample);
                const double raw[] = {
                    values.velocity.value, values.tangential_accel.value,
                    values.normal_accel.value, values.curvature.value,
                    values.steer_rate.value};
                const char* names[] = {"G_v", "G_a_t", "G_a_n", "G_kappa",
                                       "G_ddelta"};
                for (int c = 0; c < 5; ++c) {
                    const double penalty = MincoXyFeasibilityPenalty::L1Penalty(
                        raw[c], config.l1_boundary);
                    const bool harmless = penalty == 0.0 ||
                                          raw[c] >= linear_branch ||
                                          penalty <= negligible;
                    EXPECT_TRUE(harmless)
                        << names[c] << " 命中折点带：G=" << raw[c]
                        << " 罚值=" << penalty << " 参考尺度=" << reference_scale;
                }
            }
        }
    }
}

// 求解器白盒派生：暴露 protected 的目标装配、轨迹重建与诊断入口，供
// 梯度对拍、组件一致性核对与守卫/时长守卫用例直接驱动（仓库既有约定：
// 以 protected + 派生类做白盒验证）
class TestableSolver : public MincoXySolver {
   public:
    using MincoXySolver::MincoXySolver;
    // 转发到 protected 目标装配入口
    double Evaluate(const MincoXySolverProblem& problem,
                    const MincoXyFeasibilityPenalty& feasibility,
                    const MincoXyEsdfPenalty& esdf_penalty,
                    const Eigen::VectorXd& x, Eigen::VectorXd* gradient,
                    MincoXyCostBreakdown* breakdown,
                    MincoXyRejectionLocation* rejection) const {
        return MincoXySolver::evaluateCostAndGradient(
            problem, feasibility, esdf_penalty, x, gradient, breakdown,
            rejection);
    }
    // 转发到 protected 轨迹重建入口
    MincoXyTrajectory BuildTrajectory(const MincoXySolverProblem& problem,
                                      const Eigen::VectorXd& x) const {
        return MincoXySolver::buildTrajectory(problem, x);
    }
    // 转发到 protected 问题装配入口
    MincoXySolverProblem Build(const MincoXySegmentResult& initial_guess) const {
        return MincoXySolver::buildProblem(initial_guess);
    }
    // 转发到 protected 时长诊断入口
    MincoXyDurationDiagnostics Durations(
        const MincoXyTrajectory& trajectory) const {
        return MincoXySolver::computeDurationDiagnostics(trajectory);
    }
};

// 求解器测试公共夹具：直墙 ESDF 地图 + 标准/紧凑两套车辆模型 + 与车辆
// 几何一致的求解配置
class MincoXySolverTest : public ::testing::Test {
   protected:
    MincoXySolverTest()
        : grid_map_(kResolution, kMapCols, kMapRows, Position{0.0, 0.0},
                    BuildWallCells()),
          esdf_map_(grid_map_),
          standard_params_(kStandardLength, kStandardWidth, kStandardWheelbase,
                           kStandardMaxSteer, kStandardMaxSteerRate),
          standard_footprint_(standard_params_, kFootprintRows, 2,
                              kOuterRowNum),
          compact_params_(kCompactLength, kCompactWidth, kCompactWheelbase,
                          kCompactMaxSteer, kCompactMaxSteerRate),
          compact_footprint_(compact_params_, kFootprintRows, 2,
                             kOuterRowNum) {}

    // 与标准车辆几何一致的求解配置
    MincoXyConfig MakeConfig() const {
        MincoXyConfig config;
        config.wheelbase = kStandardWheelbase;
        config.max_steer_angle = kStandardMaxSteer;
        config.max_steer_rate = kStandardMaxSteerRate;
        return config;
    }

    // 与紧凑车辆几何一致的求解配置（含障碍场景使用）
    MincoXyConfig MakeCompactConfig() const {
        MincoXyConfig config;
        config.wheelbase = kCompactWheelbase;
        config.max_steer_angle = kCompactMaxSteer;
        config.max_steer_rate = kCompactMaxSteerRate;
        return config;
    }

    // 按配置把 Path 解析成求解器输入（生产同源的初值来源）
    static MincoXySegmentResult Segment(const MincoXyConfig& config,
                                        const Path& path) {
        const MincoXyManeuverSegmenter segmenter(config);
        return segmenter.segment(path);
    }

    // 逐点检查全部外圆圆心都落在直墙场的解析区内：五点差分模板只有在
    // 该区域内才不受双线性插值梯度场折点污染
    void ExpectCirclesInsideCleanRegion(
        const MincoXyTrajectory& trajectory,
        const VehicleFootprintModel& footprint_model) {
        const auto local_centers =
            vehicle_circle_geometry::ExtractLocalCircleCenters(
                footprint_model, CircleType::OUTER);
        const double total_time = trajectory.totalDuration();
        constexpr int kSamples = 128;
        for (int sample = 0; sample <= kSamples; ++sample) {
            const double time = total_time * sample / kSamples;
            const Eigen::Vector2d position = trajectory.evaluate(time, 0);
            const Eigen::Vector2d velocity = trajectory.evaluate(time, 1);
            const double speed = velocity.norm();
            ASSERT_GT(speed, 1e-6);
            double direction_sign = 1.0;
            double accumulated = 0.0;
            for (int i = 0; i < trajectory.numManeuvers(); ++i) {
                accumulated += trajectory.maneuverDuration(i);
                if (time <= accumulated + 1e-9) {
                    direction_sign = trajectory.directionSign(i);
                    break;
                }
            }
            const Eigen::Vector2d heading = direction_sign * velocity / speed;
            const Eigen::Vector2d rotated(-heading.y(), heading.x());
            for (const Eigen::Vector2d& local_center : local_centers) {
                const Eigen::Vector2d center =
                    position + local_center.x() * heading +
                    local_center.y() * rotated;
                EXPECT_GE(center.x(), kCleanMinX);
                EXPECT_LE(center.x(), kCleanMaxX);
                EXPECT_GE(center.y(), kCleanMinY);
                EXPECT_LE(center.y(), kCleanMaxY);
            }
        }
    }

   protected:
    GridMap grid_map_;
    ESDFMap esdf_map_;
    VehicleParams standard_params_;
    VehicleFootprintModel standard_footprint_;
    VehicleParams compact_params_;
    VehicleFootprintModel compact_footprint_;
};

// 无障碍单段直行的端到端收敛：终点由消元硬边界精确满足（位置与航向误差
// 为消元精度而非优化精度），代价沿求解下降。因为本路径约束全为软惩罚，
// "终点精确"只能由消元硬边界提供，是装配正确性的第一判据。
TEST_F(MincoXySolverTest, SolvesSingleForwardStraightLine) {
    const MincoXyConfig config = MakeConfig();
    const MincoXySolver solver(config);
    const Path path = MakeStraightPath(4.0, 5.0, 0.0, 6.0);
    const MincoXySegmentResult estimate = Segment(config, path);
    ASSERT_EQ(estimate.maneuvers.size(), 1u);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    ASSERT_TRUE(result.success) << result.failure_detail;
    EXPECT_EQ(result.status, MincoXySolverStatus::CONVERGED);
    ASSERT_TRUE(result.trajectory.has_value());
    const MincoXyTrajectory& trajectory = result.trajectory.value();
    EXPECT_EQ(trajectory.numManeuvers(), 1);
    // 终点位置与航向为消元硬边界：误差在解算精度内
    EXPECT_LT(result.terminal_position_error, 1e-9);
    EXPECT_LT(result.terminal_heading_error_deg, 1e-9);
    const double total_time = trajectory.totalDuration();
    EXPECT_NEAR(trajectory.evaluate(total_time, 0).x(), path.back().x, 1e-9);
    EXPECT_NEAR(trajectory.evaluate(total_time, 0).y(), path.back().y, 1e-9);
    // 逐段时长表为正有限值，健康时长不触发守卫预警
    ASSERT_EQ(result.duration_diagnostics.maneuver_durations.size(), 1u);
    EXPECT_GT(result.duration_diagnostics.maneuver_durations[0], 0.0);
    for (const double duration : result.durations) {
        EXPECT_GT(duration, 0.0);
        EXPECT_TRUE(std::isfinite(duration));
    }
    EXPECT_TRUE(result.duration_diagnostics.short_duration_maneuvers.empty());
    EXPECT_TRUE(result.duration_diagnostics.ill_conditioned_maneuvers.empty());
    // 求值轨迹非空且代价沿求解下降（回溯线搜索的接受点严格递减）
    ASSERT_FALSE(result.evaluation_trace.empty());
    EXPECT_LT(result.final_cost,
              result.evaluation_trace.front().breakdown.total);
    EXPECT_NEAR(result.cost_breakdown.total, result.final_cost, 1e-9);
    EXPECT_GT(result.cost_breakdown.jerk_energy, 0.0);
    EXPECT_GT(result.cost_breakdown.time_regularization, 0.0);
}

// "前进-倒车-前进"三段往返（含两次换挡）的端到端收敛：换挡点两侧速率幅值
// 恒为蠕行速度 v̄、方向反转跳变条件成立、全部量有限。因为蠕行机制是微分
// 平坦在 σ̇=0 处奇异的唯一正则化手段，换挡点的速率与方向必须由装配层
// 结构性保证，而不是由代价函数"优化出来"。
TEST_F(MincoXySolverTest, SolvesForwardBackwardForwardWithCreepCusps) {
    const MincoXyConfig config = MakeConfig();
    const MincoXySolver solver(config);
    const Path path =
        MakeForwardBackwardForwardPath(3.0, 5.0, 0.0, 3.0, 1.5, 2.0);
    const MincoXySegmentResult estimate = Segment(config, path);
    ASSERT_EQ(estimate.maneuvers.size(), 3u);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    ASSERT_TRUE(result.success) << result.failure_detail;
    EXPECT_EQ(result.status, MincoXySolverStatus::CONVERGED);
    ASSERT_TRUE(result.trajectory.has_value());
    const MincoXyTrajectory& trajectory = result.trajectory.value();
    ASSERT_EQ(trajectory.numManeuvers(), 3);
    EXPECT_EQ(result.waypoints.size(), 3u);
    EXPECT_EQ(result.durations.size(), 3u);
    EXPECT_EQ(result.gear_points.size(), 2u);
    // 相邻段方向签名必然相反（换挡打断）
    EXPECT_DOUBLE_EQ(trajectory.directionSign(0), 1.0);
    EXPECT_DOUBLE_EQ(trajectory.directionSign(1), -1.0);
    EXPECT_DOUBLE_EQ(trajectory.directionSign(2), 1.0);
    const double creep_speed = config.creep_speed;
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const int last_piece = trajectory.numPieces(i) - 1;
        const Eigen::Vector2d start_velocity =
            trajectory.evaluatePiece(i, 0, 0.0, 1);
        const Eigen::Vector2d end_velocity = trajectory.evaluatePiece(
            i, last_piece, trajectory.pieceDuration(i), 1);
        EXPECT_NEAR(start_velocity.norm(), creep_speed, 1e-9);
        EXPECT_NEAR(end_velocity.norm(), creep_speed, 1e-9);
        for (int order = 0; order <= 3; ++order) {
            const double mid_time =
                trajectory.maneuverStartTime(i) +
                0.5 * trajectory.maneuverDuration(i);
            EXPECT_TRUE(trajectory.evaluate(mid_time, order).allFinite());
        }
    }
    // 方向反转跳变条件：σ̇_i(T_i)=-σ̇_{i+1}(0)
    for (int i = 0; i + 1 < trajectory.numManeuvers(); ++i) {
        const Eigen::Vector2d before = trajectory.evaluatePiece(
            i, trajectory.numPieces(i) - 1, trajectory.pieceDuration(i), 1);
        const Eigen::Vector2d after = trajectory.evaluatePiece(i + 1, 0, 0.0, 1);
        EXPECT_LT((before + after).norm(), 1e-9);
    }
}

// 倒车段起步的蠕行边界（换挡前侧为倒车）：蠕行边界速度合成对 η=±1 必须
// 都成立，倒车段漏检即视为实现缺陷。
TEST_F(MincoXySolverTest, BackwardFirstManeuverKeepsCreepBoundaries) {
    const MincoXyConfig config = MakeConfig();
    const MincoXySolver solver(config);
    // 首段倒车 2m、次段前进 4m：换挡前侧为倒车（θ^g 取换挡前速度方向），
    // 且两段长度不等以避免完全折返造成的冗余段融化压力占据主导
    const Path path = MakeMultiLegPath(4.0, 5.0, 0.0, {-2.0, 4.0});
    const MincoXySegmentResult estimate = Segment(config, path);
    ASSERT_EQ(estimate.maneuvers.size(), 2u);
    EXPECT_DOUBLE_EQ(estimate.maneuvers[0].direction_sign, -1.0);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    ASSERT_TRUE(result.success) << result.failure_detail;
    ASSERT_TRUE(result.trajectory.has_value());
    const MincoXyTrajectory& trajectory = result.trajectory.value();
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const Eigen::Vector2d start_velocity =
            trajectory.evaluatePiece(i, 0, 0.0, 1);
        const Eigen::Vector2d end_velocity = trajectory.evaluatePiece(
            i, trajectory.numPieces(i) - 1, trajectory.pieceDuration(i), 1);
        EXPECT_NEAR(start_velocity.norm(), config.creep_speed, 1e-9);
        EXPECT_NEAR(end_velocity.norm(), config.creep_speed, 1e-9);
    }
}

// 含障碍场景的端到端收敛与稠密无碰撞抽查：障碍块位于路径上方迫使轨迹
// 下压绕行，求解后按时间步长与空间步长上限（取更密者）稠密采样，最大
// 侵入必须不超过共享碰撞质量门。因为软惩罚只在采样点上评估，采样点之间
// 的安全必须由独立稠密网格抽查确认（正式交付门的冒烟版本）。
TEST_F(MincoXySolverTest, SolvesAroundObstacleStaysCollisionFree) {
    GridMap obstacle_grid(kResolution, kMapCols, kMapRows, Position{0.0, 0.0},
                          BuildWallAndBlockCells(5.5, 6.5, 5.6875, 7.5));
    ESDFMap obstacle_map(obstacle_grid);
    const MincoXyConfig config = MakeCompactConfig();
    const MincoXySolver solver(config);
    const Path path = MakeStraightPath(3.0, 5.0, 0.0, 6.0);
    const MincoXySegmentResult estimate = Segment(config, path);
    const MincoXySolverResult result =
        solver.solve(estimate, obstacle_map, compact_footprint_);
    ASSERT_TRUE(result.success) << result.failure_detail;
    EXPECT_EQ(result.status, MincoXySolverStatus::CONVERGED);
    ASSERT_TRUE(result.trajectory.has_value());
    EXPECT_LT(result.terminal_position_error, 1e-9);
    EXPECT_LE(result.violations.esdf_safe.max_violation, kCollisionGate);
    const MincoXyEsdfPenalty esdf_penalty(obstacle_map, compact_footprint_,
                                          config);
    ExpectDenseIntrusionBelow(result.trajectory.value(), esdf_penalty, 0.025,
                              0.025, kCollisionGate);
}

// 装配层与已冻结组件逐一对应：分解出的四个分项必须与直接调用既有组件
// （jerk 闭式代价、可行性罚、ESDF 罚、时间正则）的结果逐项一致。
// 因为求解器只做"求和 + 一次伴随反传"，组件级一致性是装配正确性的必要
// 证据，也是梯度对拍结论可迁移到组件级 FD 验证的前提。
TEST_F(MincoXySolverTest, AssemblyMatchesComponentwiseSums) {
    const MincoXyConfig config = MakeConfig();
    const TestableSolver solver(config);
    const Path path = MakeStraightPath(4.0, 5.0, 0.0, 6.0);
    const MincoXySolverProblem problem = solver.Build(Segment(config, path));
    const Eigen::VectorXd x = problem.initialGuess();
    const MincoXyTrajectory trajectory = solver.BuildTrajectory(problem, x);
    const MincoXyFeasibilityPenalty feasibility(config);
    const MincoXyEsdfPenalty esdf_penalty(esdf_map_, standard_footprint_,
                                          config);
    MincoXyCostBreakdown breakdown;
    MincoXyRejectionLocation rejection;
    Eigen::VectorXd gradient(x.size());
    const double total = solver.Evaluate(problem, feasibility, esdf_penalty, x,
                                         &gradient, &breakdown, &rejection);
    ASSERT_TRUE(rejection.reason.empty()) << rejection.reason;
    const MincoXyJerkTerms jerk = trajectory.jerkTerms();
    const MincoXyFeasibilityResult feasible = feasibility.accumulate(trajectory);
    const MincoXyEsdfResult esdf = esdf_penalty.accumulate(trajectory);
    const double time_term = config.weight_time * trajectory.totalDuration();
    EXPECT_NEAR(breakdown.jerk_energy, jerk.cost,
                1e-12 * std::max(1.0, std::abs(jerk.cost)));
    EXPECT_NEAR(breakdown.feasibility_penalty, feasible.cost,
                1e-12 * std::max(1.0, std::abs(feasible.cost)));
    EXPECT_NEAR(breakdown.esdf_penalty, esdf.cost,
                1e-12 * std::max(1.0, std::abs(esdf.cost)));
    EXPECT_NEAR(breakdown.time_regularization, time_term,
                1e-12 * std::max(1.0, std::abs(time_term)));
    EXPECT_NEAR(total, breakdown.total, 1e-12 * std::max(1.0, std::abs(total)));
    EXPECT_NEAR(breakdown.total,
                jerk.cost + feasible.cost + esdf.cost + time_term,
                1e-12 * std::max(1.0, std::abs(breakdown.total)));
}

// 装配层的全变量五点中心差分对拍：解析梯度必须与数值差分在 1e-6（相对）
// 内一致。工作点与极限取值依既有可行性罚层测例的同一约定——极限取小值，
// 使五类约束在全部采样节点上落入 L1 罚的线性大违反区；蠕行速度提高一个
// 量级以离开 1/‖σ̇‖⁵ 的刚性放大区。用例自校验"全部模板点不跨折点"与
// "全部外圆落在直墙解析区"，夹具漂移时会显式失败而非静默失效。
TEST_F(MincoXySolverTest, AssemblyGradientMatchesCentralDifference) {
    MincoXyConfig config = MakeConfig();
    config.creep_speed = 0.5;
    config.max_velocity = 0.01;
    config.max_acceleration = 0.001;
    config.max_lateral_acceleration = 0.001;
    config.max_steer_angle = 0.001;
    config.max_steer_rate = 0.0005;
    const TestableSolver solver(config);
    // 手装"沿 +y 前进 3m → 换挡 → 倒车 1.5m"的初值：横向扰动产生曲率与
    // 转向速率，同时全部外圆落在 x∈[0.6,1.2] 的直墙解析区内
    MincoXySegmentResult estimate;
    estimate.start.position = {0.9, 1.0};
    estimate.start.heading = 0.5 * M_PI;
    estimate.start.direction_sign = 1.0;
    estimate.end.position = {0.9, 2.5};
    estimate.end.heading = 0.5 * M_PI;
    estimate.end.direction_sign = -1.0;
    estimate.gear_points = {{Eigen::Vector2d(0.9, 4.0), 0.5 * M_PI}};
    MincoXyManeuverEstimate first;
    first.direction = Direction::FORWARD;
    first.direction_sign = 1.0;
    first.duration = 6.0;
    first.waypoints = {{0.95, 2.0}, {0.85, 3.0}};
    MincoXyManeuverEstimate second;
    second.direction = Direction::BACKWARD;
    second.direction_sign = -1.0;
    second.duration = 3.0;
    second.waypoints = {{0.94, 3.25}};
    estimate.maneuvers = {first, second};
    const MincoXySolverProblem problem = solver.Build(estimate);
    const MincoXyFeasibilityPenalty feasibility(config);
    const MincoXyEsdfPenalty esdf_penalty(esdf_map_, standard_footprint_,
                                          config);
    const Eigen::VectorXd x = problem.initialGuess();
    constexpr double kStep = 1e-5;
    // 折点前提校验：参考尺度取基准点的最大 L1 罚值，基准点与全部变量的
    // ±h、±2h 模板点都必须落在差分可用的光滑分支内
    const double reference_scale = ReferencePenaltyScale(
        solver.BuildTrajectory(problem, x), feasibility, config);
    for (int index = 0; index < x.size(); ++index) {
        for (const double offset :
             {0.0, kStep, -kStep, 2.0 * kStep, -2.0 * kStep}) {
            Eigen::VectorXd perturbed = x;
            perturbed[index] += offset;
            const MincoXyTrajectory template_trajectory =
                solver.BuildTrajectory(problem, perturbed);
            ExpectCirclesInsideCleanRegion(template_trajectory,
                                           standard_footprint_);
            ExpectPointAvoidsKink(template_trajectory, feasibility, config,
                                  reference_scale);
        }
    }
    Eigen::VectorXd gradient(x.size());
    MincoXyCostBreakdown breakdown;
    MincoXyRejectionLocation rejection;
    const double cost = solver.Evaluate(problem, feasibility, esdf_penalty, x,
                                        &gradient, &breakdown, &rejection);
    ASSERT_TRUE(rejection.reason.empty()) << rejection.reason;
    ASSERT_TRUE(std::isfinite(cost));
    for (int index = 0; index < x.size(); ++index) {
        const double numeric = CentralDifference5(
            [&](double offset) {
                Eigen::VectorXd perturbed = x;
                perturbed[index] += offset;
                Eigen::VectorXd scratch(perturbed.size());
                return solver.Evaluate(problem, feasibility, esdf_penalty,
                                       perturbed, &scratch, nullptr, nullptr);
            },
            kStep);
        EXPECT_LT(RelativeError(gradient[index], numeric), 1e-6)
            << "变量下标 " << index << " 解析 " << gradient[index] << " 数值 "
            << numeric;
    }
}

// 零位移段的对称性（两端速率同幅反向）使片内 τ=0.5 处速率严格为零：该点
// 微分平坦无定义（车头方向与全部负次幂分母退化），求解器必须按候选拒绝
// 处理而非让异常逃逸，且初值命中时显式失败并给出定位诊断。因为蠕行机制
// 只保护段边界，段内零速正是融化平衡态下的预期形态。
TEST_F(MincoXySolverTest, ZeroSpeedNodeOnStartPointFailsExplicitly) {
    const MincoXyConfig config = MakeConfig();
    const MincoXySolver solver(config);
    // 首末同位置、方向签名同号而航向相差 π：两端速度矢量严格反向，
    // 唯一最小 jerk 解满足 σ̇(τ=0.5)=0
    MincoXySegmentResult estimate;
    estimate.start.position = {0.9, 3.0};
    estimate.start.heading = 0.0;
    estimate.start.direction_sign = -1.0;
    estimate.end.position = {0.9, 3.0};
    estimate.end.heading = M_PI;
    estimate.end.direction_sign = -1.0;
    MincoXyManeuverEstimate maneuver;
    maneuver.direction = Direction::BACKWARD;
    maneuver.direction_sign = -1.0;
    maneuver.duration = 1.0;
    estimate.maneuvers = {maneuver};
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.status, MincoXySolverStatus::INVALID_START_POINT);
    EXPECT_FALSE(result.trajectory.has_value());
    EXPECT_TRUE(result.waypoints.empty());
    EXPECT_FALSE(result.rejection.reason.empty());
    EXPECT_EQ(result.rejection.maneuver_index, 0);
    EXPECT_EQ(result.rejection.piece_index, 0);
    EXPECT_NEAR(result.rejection.tau_norm, 0.5, 1e-9);
    EXPECT_LT(result.rejection.speed, 1e-9);
    EXPECT_EQ(result.rejected_evaluations, 1);
    EXPECT_FALSE(result.failure_detail.empty());
    // 初值被拒绝时不进入迭代循环
    EXPECT_EQ(result.lbfgs_iterations, 0);
}

// 迭代预算不足时的失败语义：显式失败状态 + 结构化诊断（迭代数、最终代价
// 分解、逐段时长表、各类罚违反定位），且不输出轨迹。因为这些诊断是后续
// 失败归因与调参的唯一输入，失败路径必须与成功路径同样可用。
TEST_F(MincoXySolverTest, UnconvergedSolveReportsDiagnosticsWithoutTrajectory) {
    MincoXyConfig config = MakeConfig();
    config.solver_lbfgs_max_iterations = 1;
    // 关闭重启以钉死"一次迭代即触预算"的确定性（重启机制单独测）
    config.solver_lbfgs_max_restarts = 0;
    const MincoXySolver solver(config);
    const Path path = MakeStraightPath(4.0, 5.0, 0.0, 6.0);
    const MincoXySegmentResult estimate = Segment(config, path);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.status, MincoXySolverStatus::MAX_ITERATIONS);
    EXPECT_FALSE(result.trajectory.has_value());
    EXPECT_TRUE(result.waypoints.empty());
    EXPECT_TRUE(result.durations.empty());
    EXPECT_EQ(result.lbfgs_iterations, 1);
    EXPECT_EQ(result.lbfgs_restarts, 0);
    EXPECT_TRUE(std::isfinite(result.final_cost));
    EXPECT_TRUE(std::isfinite(result.cost_breakdown.total));
    EXPECT_GT(result.cost_breakdown.time_regularization, 0.0);
    EXPECT_FALSE(result.failure_detail.empty());
    // 梯度范数是 best_x 处复算的真实值：有限、非负、不得停留在默认 0.0
    EXPECT_TRUE(std::isfinite(result.final_gradient_norm));
    EXPECT_GT(result.final_gradient_norm, 0.0);
    ASSERT_FALSE(result.evaluation_trace.empty());
    EXPECT_EQ(result.evaluation_trace.front().evaluation_index, 0);
    EXPECT_FALSE(result.evaluation_trace.front().rejected);
    // 失败诊断必须描述一个真正被接受过的迭代点：最终代价等于求值轨迹中
    // 被接受点的最小代价（线搜索异常时优化器交回的 x 可能是被拒试探点）
    double best_accepted = std::numeric_limits<double>::infinity();
    for (const MincoXyEvaluationRecord& record : result.evaluation_trace) {
        if (!record.rejected && std::isfinite(record.breakdown.total)) {
            best_accepted = std::min(best_accepted, record.breakdown.total);
        }
    }
    EXPECT_DOUBLE_EQ(result.cost_breakdown.total, best_accepted);
    // 违反定位：五类约束与 ESDF 双标准都必须给出可解释的报告
    EXPECT_EQ(result.violations.velocity.maneuver_index, 0);
    EXPECT_GE(result.violations.velocity.piece_index, 0);
    EXPECT_TRUE(std::isfinite(result.violations.tangential_accel.max_violation));
    EXPECT_TRUE(std::isfinite(result.violations.normal_accel.max_violation));
    EXPECT_TRUE(std::isfinite(result.violations.curvature.max_violation));
    EXPECT_TRUE(std::isfinite(result.violations.steer_rate.max_violation));
    EXPECT_TRUE(std::isfinite(result.violations.esdf_safe.max_violation));
    EXPECT_TRUE(std::isfinite(result.violations.esdf_comfort.max_violation));
    // 逐段时长表在失败路径同样可用
    EXPECT_EQ(result.duration_diagnostics.maneuver_durations.size(), 1u);
}

// 优化器失败（线搜索回退用尽）路径的失败语义：初值深度违约使 Armijo 在
// 回退上限内找不到可接受步长，求解器必须以 OPTIMIZER_FAILED 显式失败、
// 不输出轨迹，并把实测的失败原因写入诊断。同时钉住失败路径的梯度范数口
// 径：该字段必须是 best_x 处复算出的真实值（有限且非零），不得停留在默认
// 0.0（首轮即失败时曾因此读出"已收敛级"的假值）
TEST_F(MincoXySolverTest, OptimizerFailureReportsAcceptedPointGradient) {
    // 紧凑车与障碍块深度重叠：初值罚量级远超 jerk 项，线搜索必然回退用尽
    GridMap obstacle_grid(kResolution, kMapCols, kMapRows, Position{0.0, 0.0},
                          BuildWallAndBlockCells(5.5, 6.5, 5.55, 7.5));
    ESDFMap obstacle_map(obstacle_grid);
    MincoXyConfig config = MakeCompactConfig();
    // 关闭重启：本轮判定"单次线搜索失败的失败语义"，重启机制单独覆盖
    config.solver_lbfgs_max_restarts = 0;
    // 钉死停滞判据不触发（delta 收窄到不放手量级）：梯形初值（全域默认
    // 构造）下该场景会先停滞收敛而非线搜索打满，本用例的判定对象是后者
    config.solver_lbfgs_delta = 1e-9;
    // 回退上限收紧到 1 次：深度重叠场景的梯度足以让首个试探点越过 Armijo
    // 可接受域，单次回退即耗尽——确定性触发线搜索失败（该配置字段的存在
    // 意义就是给回退次数封顶；触发点从"耗尽 40 次"变为"耗尽 1 次"）
    config.solver_lbfgs_max_linesearch = 1;
    const MincoXySolver solver(config);
    const Path path = MakeStraightPath(3.0, 5.0, 0.0, 6.0);
    const MincoXySolverResult result =
        solver.solve(Segment(config, path), obstacle_map, compact_footprint_);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.status, MincoXySolverStatus::OPTIMIZER_FAILED);
    EXPECT_FALSE(result.trajectory.has_value());
    EXPECT_TRUE(result.waypoints.empty());
    EXPECT_TRUE(result.durations.empty());
    EXPECT_FALSE(result.failure_detail.empty());
    EXPECT_EQ(result.lbfgs_restarts, 0);
    // 失败诊断描述的仍是一个被接受过的迭代点
    EXPECT_TRUE(std::isfinite(result.final_cost));
    EXPECT_TRUE(std::isfinite(result.cost_breakdown.total));
    EXPECT_TRUE(std::isfinite(result.final_gradient_norm));
    EXPECT_GT(result.final_gradient_norm, 0.0);
    double best_accepted = std::numeric_limits<double>::infinity();
    for (const MincoXyEvaluationRecord& record : result.evaluation_trace) {
        if (!record.rejected && std::isfinite(record.breakdown.total)) {
            best_accepted = std::min(best_accepted, record.breakdown.total);
        }
    }
    EXPECT_DOUBLE_EQ(result.cost_breakdown.total, best_accepted);
    // 代价分解与违反定位在失败路径同样可用
    EXPECT_GT(result.cost_breakdown.esdf_penalty, 0.0);
    EXPECT_TRUE(std::isfinite(result.violations.esdf_safe.max_violation));
    EXPECT_GT(result.violations.esdf_safe.max_violation, 0.0);
}

// 迭代预算恰好落在库的收敛步上的边界判定：LBFGSpp 的三个收敛出口
// （梯度绝对/梯度相对/目标变化）与"打满上限"出口共用同一返回值，单凭
// 迭代数无法区分"打满未收敛"与"恰好在上限步收敛"。用例先用宽裕预算测出
// 收敛步数 N（自标定，避免把 N 写成常数而随数值/编译器漂移），再以
// max_iterations=N 复跑——必须判为收敛；N−1 则必须打满上限，反向确认
// 边界判据没有被过度放宽
TEST_F(MincoXySolverTest, ConvergesExactlyOnIterationBudgetBoundary) {
    const MincoXyConfig config = MakeConfig();
    const MincoXySolver solver(config);
    const Path path = MakeStraightPath(4.0, 5.0, 0.0, 6.0);
    const MincoXySegmentResult estimate = Segment(config, path);
    const MincoXySolverResult reference =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    ASSERT_TRUE(reference.success) << reference.failure_detail;
    ASSERT_GT(reference.lbfgs_iterations, 1);
    ASSERT_LT(reference.lbfgs_iterations, config.solver_lbfgs_max_iterations);
    MincoXyConfig boundary = config;
    boundary.solver_lbfgs_max_iterations = reference.lbfgs_iterations;
    boundary.solver_lbfgs_max_restarts = 0;
    const MincoXySolver boundary_solver(boundary);
    const MincoXySolverResult boundary_result =
        boundary_solver.solve(estimate, esdf_map_, standard_footprint_);
    EXPECT_TRUE(boundary_result.success) << boundary_result.failure_detail;
    EXPECT_EQ(boundary_result.status, MincoXySolverStatus::CONVERGED);
    EXPECT_EQ(boundary_result.lbfgs_iterations, reference.lbfgs_iterations);
    EXPECT_TRUE(boundary_result.trajectory.has_value());
    MincoXyConfig short_budget = config;
    short_budget.solver_lbfgs_max_iterations = reference.lbfgs_iterations - 1;
    short_budget.solver_lbfgs_max_restarts = 0;
    const MincoXySolver short_solver(short_budget);
    const MincoXySolverResult short_result =
        short_solver.solve(estimate, esdf_map_, standard_footprint_);
    EXPECT_FALSE(short_result.success);
    EXPECT_EQ(short_result.status, MincoXySolverStatus::MAX_ITERATIONS);
    EXPECT_FALSE(short_result.trajectory.has_value());
}

// 线搜索停滞重启的预算语义：重启次数用尽后仍按显式失败处理，且迭代次数
// 是各轮之和、重启次数如实计数。因为实测停滞来自记忆矩阵退化，重启是
// 让求解器继续下降的必要机制，其预算与计数必须可诊断
TEST_F(MincoXySolverTest, RestartBudgetIsHonoredAndCounted) {
    MincoXyConfig config = MakeConfig();
    config.solver_lbfgs_max_iterations = 1;
    config.solver_lbfgs_max_restarts = 2;
    const MincoXySolver solver(config);
    const Path path = MakeStraightPath(4.0, 5.0, 0.0, 6.0);
    const MincoXySegmentResult estimate = Segment(config, path);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map_, standard_footprint_);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.status, MincoXySolverStatus::MAX_ITERATIONS);
    // 每轮预算为 1，共执行 1+2 轮
    EXPECT_EQ(result.lbfgs_iterations, 3);
    EXPECT_EQ(result.lbfgs_restarts, 2);
    EXPECT_FALSE(result.trajectory.has_value());
    EXPECT_FALSE(result.failure_detail.empty());
    EXPECT_TRUE(std::isfinite(result.final_gradient_norm));
    EXPECT_GT(result.final_gradient_norm, 0.0);
    // 重启以"迄今最优迭代点"为初值：最终代价必须是求值轨迹中的最小值
    double best_accepted = std::numeric_limits<double>::infinity();
    for (const MincoXyEvaluationRecord& record : result.evaluation_trace) {
        if (!record.rejected && std::isfinite(record.breakdown.total)) {
            best_accepted = std::min(best_accepted, record.breakdown.total);
        }
    }
    EXPECT_DOUBLE_EQ(result.cost_breakdown.total, best_accepted);
}

// 时长守卫：段时长低于告警阈值的段与块条件数估计超阈的段都必须记入结构化
// 诊断（不静默），健康时长的同类轨迹不得误报。因为极短段是 M_i(T_i) 病态
// 与交付前硬修剪的唯一前置信号。
TEST_F(MincoXySolverTest, DurationDiagnosticsFlagShortAndIllConditioned) {
    const MincoXyConfig config = MakeConfig();
    const TestableSolver solver(config);
    // 手工构造一条含 0.02s 极短段的轨迹（远低于默认 0.05s 告警阈值）
    MincoXyBoundaryCondition start;
    start.position = {0.9, 3.0};
    start.heading = 0.5 * M_PI;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end = start;
    end.position = {0.9, 3.02};
    MincoXyManeuverInput short_maneuver;
    short_maneuver.num_pieces = 1;
    short_maneuver.duration = 0.02;
    short_maneuver.direction_sign = 1.0;
    MincoXyTrajectory short_trajectory(config.creep_speed);
    short_trajectory.setTrajectory(start, end, {}, {short_maneuver});
    const MincoXyDurationDiagnostics short_diagnostics =
        solver.Durations(short_trajectory);
    ASSERT_EQ(short_diagnostics.short_duration_maneuvers.size(), 1u);
    EXPECT_EQ(short_diagnostics.short_duration_maneuvers[0], 0);
    ASSERT_EQ(short_diagnostics.ill_conditioned_maneuvers.size(), 1u);
    EXPECT_EQ(short_diagnostics.ill_conditioned_maneuvers[0], 0);
    EXPECT_GT(short_diagnostics.block_condition_estimates[0],
              config.condition_warning_threshold);
    EXPECT_DOUBLE_EQ(short_diagnostics.maneuver_durations[0], 0.02);
    // 健康片时长的同类轨迹（δT=0.5s）不得误报
    MincoXyManeuverInput healthy_maneuver = short_maneuver;
    healthy_maneuver.duration = kHealthyPieceDuration;
    MincoXyTrajectory healthy_trajectory(config.creep_speed);
    healthy_trajectory.setTrajectory(start, end, {}, {healthy_maneuver});
    const MincoXyDurationDiagnostics healthy_diagnostics =
        solver.Durations(healthy_trajectory);
    EXPECT_TRUE(healthy_diagnostics.short_duration_maneuvers.empty());
    EXPECT_TRUE(healthy_diagnostics.ill_conditioned_maneuvers.empty());
    EXPECT_LT(healthy_diagnostics.block_condition_estimates[0],
              config.condition_warning_threshold);
    EXPECT_DOUBLE_EQ(healthy_diagnostics.maneuver_durations[0],
                     kHealthyPieceDuration);
}

// 配置校验：时间正则权重、L-BFGS 参数与两个告警阈值非法时构造期即拒绝
// （早失败优于求解中途出现无意义的数值行为）
TEST(MincoXySolverConfigTest, ConstructorRejectsInvalidConfig) {
    MincoXyConfig config;
    config.weight_time = -1.0;
    EXPECT_THROW(MincoXySolver{config}, std::invalid_argument);
    config = MincoXyConfig{};
    config.solver_lbfgs_max_iterations = 0;
    EXPECT_THROW(MincoXySolver{config}, std::invalid_argument);
    config = MincoXyConfig{};
    config.solver_lbfgs_wolfe = 1.5;
    EXPECT_THROW(MincoXySolver{config}, std::invalid_argument);
    config = MincoXyConfig{};
    config.condition_warning_threshold = 0.0;
    EXPECT_THROW(MincoXySolver{config}, std::invalid_argument);
    config = MincoXyConfig{};
    config.duration_warning_threshold = -1.0;
    EXPECT_THROW(MincoXySolver{config}, std::invalid_argument);
}
}  // namespace
}  // namespace apa_post_processor
