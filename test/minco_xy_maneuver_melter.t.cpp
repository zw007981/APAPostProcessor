#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_maneuver_melter.h"
#include "core/MINCO_XY/minco_xy_solver.h"

namespace apa_post_processor {
namespace {

// 合成场景：三段机动（前 / 倒 / 前），换挡点与换挡前速度方向按设计 2.3
// 节的换挡约定给出。中间段时长与两个换挡点位置是唯一变量，便于用同一
// 几何族分别构造"冗余折返"与"真实倒车"两类用例
struct SyntheticScene {
    // 待融化输入（仅需轨迹与换挡点）
    MincoXySolverResult solved;
    // 融化配置（蠕行速度按用例覆盖）
    MincoXyConfig config;
};

SyntheticScene MakeScene(double creep_speed, const Eigen::Vector2d& gear_one,
                         double heading_one, const Eigen::Vector2d& gear_two,
                         double heading_two, double end_x = 2.0) {
    SyntheticScene scene;
    scene.config.creep_speed = creep_speed;
    // 段时长由"距离/蠕行速度"派生：使段内速度保持在蠕行速度量级，
    // 否则多项式为凑位移会大幅抬速，窗口斜坡弧长失去可比性
    const auto duration_of = [creep_speed](double distance) {
        return std::max(0.2, distance / creep_speed);
    };
    const Eigen::Vector2d start_position(0.0, 0.0);
    const Eigen::Vector2d end_position(end_x, 0.0);
    MincoXyTrajectory trajectory(creep_speed);
    MincoXyBoundaryCondition start;
    start.position = start_position;
    start.heading = 0.0;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = end_position;
    end.heading = 0.0;
    end.direction_sign = 1.0;
    std::vector<MincoXyGearPoint> gears(2);
    gears[0].position = gear_one;
    gears[0].heading = heading_one;
    gears[1].position = gear_two;
    gears[1].heading = heading_two;
    std::vector<MincoXyManeuverInput> maneuvers(3);
    maneuvers[0].num_pieces = 1;
    maneuvers[0].duration = duration_of((gear_one - start_position).norm());
    maneuvers[0].direction_sign = 1.0;
    maneuvers[1].num_pieces = 1;
    maneuvers[1].duration = duration_of((gear_two - gear_one).norm());
    maneuvers[1].direction_sign = -1.0;
    maneuvers[2].num_pieces = 1;
    maneuvers[2].duration = duration_of((end_position - gear_two).norm());
    maneuvers[2].direction_sign = 1.0;
    trajectory.setTrajectory(start, end, gears, maneuvers);
    scene.solved.trajectory = trajectory;
    scene.solved.gear_points = gears;
    return scene;
}

// 输入轨迹的稠密 (弧长, 速率) 表：在测试侧独立构建（折线累弧 + 细网格），
// 不与融化器共享任何内部求值路径，用于交叉核验窗口边界的速度连续性
struct DenseSpeedTable {
    // 累计弧长 (m) 与对应速率 (m/s)
    std::vector<double> arcs;
    std::vector<double> speeds;
    // 总时长 (s)，用于按时刻定位表下标
    double total_duration{0.0};
};

DenseSpeedTable BuildDenseSpeedTable(const MincoXyTrajectory& trajectory) {
    DenseSpeedTable table;
    const double total = trajectory.totalDuration();
    table.total_duration = total;
    const int steps = std::max(2000, static_cast<int>(total / 1e-3));
    Eigen::Vector2d previous = trajectory.evaluate(0.0, 0);
    double arc = 0.0;
    table.arcs.push_back(0.0);
    table.speeds.push_back(trajectory.evaluate(0.0, 1).norm());
    for (int i = 1; i <= steps; ++i) {
        const double time = total * static_cast<double>(i) / steps;
        const Eigen::Vector2d position = trajectory.evaluate(time, 0);
        arc += (position - previous).norm();
        previous = position;
        table.arcs.push_back(arc);
        table.speeds.push_back(trajectory.evaluate(time, 1).norm());
    }
    return table;
}

// 按弧长在稠密表上线性插值取速率（步长约亚毫米，插值误差远小于 ε_v）
double SpeedAtArc(const DenseSpeedTable& table, double arc) {
    if (arc <= table.arcs.front()) {
        return table.speeds.front();
    }
    if (arc >= table.arcs.back()) {
        return table.speeds.back();
    }
    std::size_t index = 1;
    while (index < table.arcs.size() && table.arcs[index] < arc) {
        ++index;
    }
    const double span = table.arcs[index] - table.arcs[index - 1];
    const double ratio =
        (span > 0.0) ? (arc - table.arcs[index - 1]) / span : 0.0;
    return table.speeds[index - 1] +
           ratio * (table.speeds[index] - table.speeds[index - 1]);
}

// 交付轨迹的折线总长：斜坡若越过窗口边界深入后段（进程量超过本侧弧长），
// 折线长度会超出"修剪后路径长度 + 拼接修正"的上界而被捕获
double DeliveredPolylineLength(const Trajectory& trajectory) {
    double length = 0.0;
    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        const Eigen::Vector2d current(trajectory[i].x, trajectory[i].y);
        const Eigen::Vector2d previous(trajectory[i - 1].x,
                                       trajectory[i - 1].y);
        length += (current - previous).norm();
    }
    return length;
}
// 按时刻取稠密表中的累计弧长（均匀时间网格，下标直接换算）
double ArcAtTime(const DenseSpeedTable& table, double time) {
    if (table.arcs.size() < 2 || !(table.total_duration > 0.0)) {
        return 0.0;
    }
    const double ratio =
        std::max(0.0, std::min(1.0, time / table.total_duration));
    return table.arcs[static_cast<std::size_t>(
        ratio * static_cast<double>(table.arcs.size() - 1) + 0.5)];
}

// 冗余折返：中间倒车段仅 5 mm，且其换挡前速度方向与前一换挡点相差 π
// （θ^g_2 = θ^g_1 + π 的设计变体）。此时"通过方向"判据为 0，应判为冗余
// 段；朴素的 |Δθ| 判据在此处为 π，会被误判成"方向相反、不可合并"
TEST(MincoXyManeuverMelterTest,
     DetectsOutAndBackAsRedundantThroughThroughDirection) {
    SyntheticScene scene =
        MakeScene(0.4, Eigen::Vector2d(1.0, 0.0), 0.0,
                  Eigen::Vector2d(0.995, 0.0), M_PI);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_EQ(result.maneuver_infos.size(), static_cast<std::size_t>(3));
    EXPECT_TRUE(result.failure_detail.empty());
    EXPECT_EQ(result.maneuver_infos[1].classification,
              MincoXyMeltClass::REDUNDANT);
    EXPECT_LT(result.maneuver_infos[1].through_angle_error, 1e-6);
    EXPECT_LT(result.maneuver_infos[1].gear_distance,
              scene.config.melt_gear_distance_threshold);
    EXPECT_EQ(result.removed_count, 1);
    EXPECT_TRUE(result.pruned);
    // 剔除折返段后前后同向段合并，物理方向段数应降为 1
    EXPECT_EQ(result.trajectory.countDirectionRuns(), 1);
    // 同向合并缝不开窗：不得携带未填充的幻影窗口条目
    EXPECT_TRUE(result.dwell_windows.empty());
    EXPECT_DOUBLE_EQ(result.dwell_time_total, 0.0);
    // 拼接红线：闭合后交界不得出现零时长位置跳变（符号写反会把 5 mm
    // 间隙放大成 10 mm，在此直接捕获），且时间戳严格递增
    for (std::size_t i = 1; i < result.trajectory.size(); ++i) {
        const double delta_time =
            result.trajectory[i].getT() - result.trajectory[i - 1].getT();
        EXPECT_GT(delta_time, 0.0);
        const Eigen::Vector2d current(result.trajectory[i].x,
                                      result.trajectory[i].y);
        const Eigen::Vector2d previous(result.trajectory[i - 1].x,
                                       result.trajectory[i - 1].y);
        // 零时长却带位置增量 = 交界未闭合（拼接符号写反时为 10 mm）
        if (delta_time < 1e-9) {
            EXPECT_LE((current - previous).norm(), 1e-6);
        }
    }
    // 终点位姿不得被修剪与拼接扰动
    ASSERT_FALSE(result.trajectory.empty());
    EXPECT_NEAR(result.trajectory.back().x, 2.0, 1e-6);
    EXPECT_NEAR(result.trajectory.back().y, 0.0, 1e-6);
}

// 真实倒车段（0.6 m）虽通过方向一致，但换挡点间距远超距离阈值，必须保留
TEST(MincoXyManeuverMelterTest, KeepsLongReversalAsNormal) {
    SyntheticScene scene =
        MakeScene(0.4, Eigen::Vector2d(1.0, 0.0), 0.0,
                  Eigen::Vector2d(0.4, 0.0), M_PI);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_EQ(result.maneuver_infos.size(), static_cast<std::size_t>(3));
    EXPECT_EQ(result.maneuver_infos[1].classification, MincoXyMeltClass::NORMAL);
    EXPECT_EQ(result.removed_count, 0);
    EXPECT_FALSE(result.pruned);
    EXPECT_TRUE(result.failure_detail.empty());
    EXPECT_EQ(result.path.numManeuvers(), static_cast<std::size_t>(3));
}

// 换挡点间距极小但通过方向明显不吻合（θ^g_2 = π/2，后段首速度指向 -y）：
// 不得仅凭距离阈值剔除，判据必须包含方向项
TEST(MincoXyManeuverMelterTest, RejectsSmallGapWithMismatchedThroughDirection) {
    SyntheticScene scene =
        MakeScene(0.4, Eigen::Vector2d(1.0, 0.0), 0.0,
                  Eigen::Vector2d(0.995, 0.0), 0.5 * M_PI);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_EQ(result.maneuver_infos.size(), static_cast<std::size_t>(3));
    EXPECT_GT(result.maneuver_infos[1].through_angle_error,
              scene.config.melt_through_angle_threshold);
    EXPECT_EQ(result.maneuver_infos[1].classification, MincoXyMeltClass::NORMAL);
    EXPECT_EQ(result.removed_count, 0);
}

// 首末 maneuver 受保护：首段仅 1 mm 也不会被判冗余（端部一旦剔除会让
// 起点侧并入倒车段，破坏首末边界的运动学语义）
TEST(MincoXyManeuverMelterTest, ProtectsEndpointManeuversFromPruning) {
    SyntheticScene scene =
        MakeScene(0.4, Eigen::Vector2d(0.001, 0.0), 0.0,
                  Eigen::Vector2d(0.9, 0.0), M_PI);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_EQ(result.maneuver_infos.size(), static_cast<std::size_t>(3));
    EXPECT_TRUE(result.maneuver_infos.front().endpoint);
    EXPECT_TRUE(result.maneuver_infos.back().endpoint);
    EXPECT_FALSE(result.maneuver_infos[1].endpoint);
    EXPECT_EQ(result.maneuver_infos.front().classification,
              MincoXyMeltClass::NORMAL);
    EXPECT_EQ(result.maneuver_infos.back().classification,
              MincoXyMeltClass::NORMAL);
    EXPECT_EQ(result.removed_count, 0);
}

// 每个保留换挡点插入停驻窗口：cusp 处必须出现 v=0 采样点，停驻段
// θ 取自多项式（C¹ 连续）、δ≡0、δ̇≡0，斜坡时长与"v/a_ramp"自洽
TEST(MincoXyManeuverMelterTest, DwellWindowStopsAtEachRetainedCusp) {
    SyntheticScene scene =
        MakeScene(0.4, Eigen::Vector2d(1.0, 0.0), 0.0,
                  Eigen::Vector2d(0.4, 0.0), M_PI);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_TRUE(result.failure_detail.empty());
    ASSERT_FALSE(result.trajectory.empty());
    ASSERT_EQ(result.dwell_windows.size(), static_cast<std::size_t>(2));
    for (const MincoXyDwellWindow& window : result.dwell_windows) {
        EXPECT_NEAR(window.dwell_duration, scene.config.shift_dwell_duration,
                    1e-9);
        EXPECT_GT(window.decel_arc, 0.0);
        EXPECT_GT(window.accel_arc, 0.0);
        EXPECT_NEAR(window.decel_duration,
                    window.decel_entry_speed / window.decel_ramp_accel, 1e-9);
        EXPECT_NEAR(window.accel_duration,
                    window.accel_exit_speed / window.accel_ramp_accel, 1e-9);
        EXPECT_LE(window.decel_speed_residual,
                  scene.config.dwell_speed_tolerance);
        EXPECT_LE(window.accel_speed_residual,
                  scene.config.dwell_speed_tolerance);
        EXPECT_LE(window.decel_ramp_accel,
                  std::abs(scene.config.max_decel) + 1e-12);
        EXPECT_LE(window.accel_ramp_accel, scene.config.max_accel + 1e-12);
        EXPECT_FALSE(window.decel_retried_at_limit);
        EXPECT_FALSE(window.accel_retried_at_limit);
    }
    EXPECT_NEAR(result.dwell_time_total,
                2.0 * scene.config.shift_dwell_duration, 1e-9);
    EXPECT_GT(result.delta_time_total, 0.0);
    int zero_speed_points = 0;
    int dwell_points = 0;
    double max_accel_abs = 0.0;
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
        const TrajectoryPoint& point = result.trajectory[i];
        max_accel_abs = std::max(max_accel_abs, std::abs(point.getA()));
        EXPECT_TRUE(std::isfinite(point.getT()));
        EXPECT_TRUE(std::isfinite(point.getV()));
        EXPECT_TRUE(std::isfinite(point.getA()));
        EXPECT_TRUE(std::isfinite(point.getDelta()));
        EXPECT_TRUE(std::isfinite(point.getDeltaDot()));
        if (std::abs(point.getV()) < 1e-12) {
            ++zero_speed_points;
            if (std::abs(point.getDelta()) < 1e-12 &&
                std::abs(point.getDeltaDot()) < 1e-12) {
                ++dwell_points;
            }
        }
    }
    // 两个 cusp 各至少一个 v=0 点与一个 δ≡0/δ̇≡0 的停驻点
    EXPECT_GE(zero_speed_points, 2);
    EXPECT_GE(dwell_points, 2);
    // 全轨迹 |a| 不得超过方向分离上限
    EXPECT_LE(max_accel_abs,
              std::max(scene.config.max_accel,
                       std::abs(scene.config.max_decel)) +
                  1e-9);
    // 时间戳单调不减（停驻段时长 >0 使时间轴严格推进）
    for (std::size_t i = 1; i < result.trajectory.size(); ++i) {
        EXPECT_GE(result.trajectory[i].getT(),
                  result.trajectory[i - 1].getT() - 1e-12);
    }
    // 窗口边界速度连续性的独立交叉核验：在测试侧重建输入轨迹的稠密
    // (弧长, 速率) 表，与窗口记录的边界速率定量比对（不复用融化器求值）
    const MincoXyTrajectory& input = scene.solved.trajectory.value();
    const DenseSpeedTable table = BuildDenseSpeedTable(input);
    const double cusp_arc_first = ArcAtTime(table, input.maneuverStartTime(1));
    const double cusp_arc_second = ArcAtTime(table, input.maneuverStartTime(2));
    const MincoXyDwellWindow& first_window = result.dwell_windows.front();
    EXPECT_NEAR(first_window.decel_entry_speed,
                SpeedAtArc(table, cusp_arc_first - first_window.decel_arc),
                scene.config.dwell_speed_tolerance);
    EXPECT_NEAR(first_window.accel_exit_speed,
                SpeedAtArc(table, cusp_arc_first + first_window.accel_arc),
                scene.config.dwell_speed_tolerance);
    const MincoXyDwellWindow& last_window = result.dwell_windows.back();
    EXPECT_NEAR(last_window.decel_entry_speed,
                SpeedAtArc(table, cusp_arc_second - last_window.decel_arc),
                scene.config.dwell_speed_tolerance);
    EXPECT_NEAR(last_window.accel_exit_speed,
                SpeedAtArc(table, cusp_arc_second + last_window.accel_arc),
                scene.config.dwell_speed_tolerance);
    // 斜坡进程量不超过本侧弧长：折线总长应落在修剪路径长度的小容差内
    EXPECT_LE(DeliveredPolylineLength(result.trajectory),
              result.path.length() + 0.05);
}

// 重试成功路径（R1-01）：仅一侧首过失败、按该侧上限重试成功时，两侧必须
// 各自使用本侧加速度生成剖面，且交付点列不得因进程量超界而回退
TEST(MincoXyManeuverMelterTest, RetriesFailedSideOnlyAndKeepsProfilesPerSide) {
    SyntheticScene scene =
        MakeScene(0.7, Eigen::Vector2d(2.0, 0.0), 0.0,
                  Eigen::Vector2d(1.2, 0.0), M_PI, 2.2);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_TRUE(result.failure_detail.empty());
    ASSERT_EQ(result.dwell_windows.size(), static_cast<std::size_t>(2));
    // 首个 cusp：减速侧为 2 m 长段（首过可行），加速侧为 0.8 m 短段
    // （首过斜坡空间不足 → 仅该侧按 max_accel 重试成功）
    const MincoXyDwellWindow& window = result.dwell_windows.front();
    EXPECT_FALSE(window.decel_retried_at_limit);
    EXPECT_TRUE(window.accel_retried_at_limit);
    EXPECT_NEAR(window.decel_ramp_accel, scene.config.shift_ramp_accel, 1e-12);
    EXPECT_NEAR(window.accel_ramp_accel, scene.config.max_accel, 1e-12);
    EXPECT_NEAR(window.decel_duration,
                window.decel_entry_speed / window.decel_ramp_accel, 1e-9);
    EXPECT_NEAR(window.accel_duration,
                window.accel_exit_speed / window.accel_ramp_accel, 1e-9);
    // 两侧弧长各自与本侧加速度自洽（进程量与剖面同幅使用）
    EXPECT_NEAR(window.decel_arc, window.decel_entry_speed *
                                      window.decel_entry_speed /
                                      (2.0 * window.decel_ramp_accel), 1e-6);
    EXPECT_NEAR(window.accel_arc, window.accel_exit_speed *
                                      window.accel_exit_speed /
                                      (2.0 * window.accel_ramp_accel), 1e-6);
    EXPECT_LE(window.decel_speed_residual,
              scene.config.dwell_speed_tolerance);
    EXPECT_LE(window.accel_speed_residual,
              scene.config.dwell_speed_tolerance);
    // 交付点列不得因斜坡超界而出现弧长回退：折线总长不超修剪路径长度
    EXPECT_LE(DeliveredPolylineLength(result.trajectory),
              result.path.length() + 0.05);
    for (std::size_t i = 1; i < result.trajectory.size(); ++i) {
        EXPECT_GE(result.trajectory[i].getT(),
                  result.trajectory[i - 1].getT() - 1e-12);
    }
}

// 多片 maneuver 场景（生产输入常态）：验证片起点补采样不会产出零时长
// 重复点，交付点列时间戳严格递增、无零时长位置跳变
TEST(MincoXyManeuverMelterTest, MultiPieceManeuversEmitNoDuplicatePoints) {
    MincoXyConfig config;
    config.creep_speed = 0.4;
    MincoXyTrajectory trajectory(config.creep_speed);
    MincoXyBoundaryCondition start;
    start.position = Eigen::Vector2d(0.0, 0.0);
    start.heading = 0.0;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = Eigen::Vector2d(2.4, 0.0);
    end.heading = 0.0;
    end.direction_sign = 1.0;
    std::vector<MincoXyGearPoint> gears(2);
    gears[0].position = Eigen::Vector2d(1.2, 0.0);
    gears[0].heading = 0.0;
    gears[1].position = Eigen::Vector2d(0.8, 0.0);
    gears[1].heading = M_PI;
    std::vector<MincoXyManeuverInput> maneuvers(3);
    maneuvers[0].num_pieces = 2;
    maneuvers[0].duration = 3.0;
    maneuvers[0].waypoints = {Eigen::Vector2d(0.6, 0.0)};
    maneuvers[0].direction_sign = 1.0;
    maneuvers[1].num_pieces = 2;
    maneuvers[1].duration = 1.0;
    maneuvers[1].waypoints = {Eigen::Vector2d(1.0, 0.0)};
    maneuvers[1].direction_sign = -1.0;
    maneuvers[2].num_pieces = 2;
    maneuvers[2].duration = 4.0;
    maneuvers[2].waypoints = {Eigen::Vector2d(1.6, 0.0)};
    maneuvers[2].direction_sign = 1.0;
    trajectory.setTrajectory(start, end, gears, maneuvers);
    MincoXySolverResult solved;
    solved.trajectory = trajectory;
    solved.gear_points = gears;
    MincoXyManeuverMelter melter(config);
    const MincoXyMeltResult result = melter.melt(solved);
    ASSERT_TRUE(result.failure_detail.empty());
    ASSERT_GT(result.trajectory.size(), static_cast<std::size_t>(100));
    for (std::size_t i = 1; i < result.trajectory.size(); ++i) {
        const double delta_time =
            result.trajectory[i].getT() - result.trajectory[i - 1].getT();
        EXPECT_GT(delta_time, 0.0);
        const Eigen::Vector2d current(result.trajectory[i].x,
                                      result.trajectory[i].y);
        const Eigen::Vector2d previous(result.trajectory[i - 1].x,
                                       result.trajectory[i - 1].y);
        if (delta_time < 1e-9) {
            EXPECT_LE((current - previous).norm(), 1e-6);
        }
    }
}

// 斜坡空间不足且走上限重试仍不可行：显式失败 + 结构化诊断，绝不静默
// 输出未过门的轨迹（蠕行速度 2 m/s 时所需斜坡弧长远超单侧可行上界）
TEST(MincoXyManeuverMelterTest, FailsExplicitlyWhenRampInfeasible) {
    SyntheticScene scene =
        MakeScene(2.0, Eigen::Vector2d(1.0, 0.0), 0.0,
                  Eigen::Vector2d(0.4, 0.0), M_PI);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    EXPECT_FALSE(result.failure_detail.empty());
    EXPECT_TRUE(result.trajectory.empty());
    EXPECT_TRUE(result.path.empty());
}

// 输入契约：缺少轨迹或换挡点数量与 maneuver 数不匹配时抛参数异常
TEST(MincoXyManeuverMelterTest, RejectsInvalidSolverResult) {
    SyntheticScene scene =
        MakeScene(0.4, Eigen::Vector2d(1.0, 0.0), 0.0,
                  Eigen::Vector2d(0.4, 0.0), M_PI);
    MincoXyManeuverMelter melter(scene.config);
    MincoXySolverResult missing;
    EXPECT_THROW(melter.melt(missing), std::invalid_argument);
    MincoXySolverResult mismatched = scene.solved;
    mismatched.gear_points.pop_back();
    EXPECT_THROW(melter.melt(mismatched), std::invalid_argument);
}

// ============================================================
// 求根分支的边界场景覆盖（扫描网格对齐构造）
// ============================================================

// 边界场景专用三段共线场景：逐段显式给定长度与时长。各段沿 +x 共线
// （y≡0 精确直线，弦长和恒等于位移、弧长可解析复算），蠕行速度把首末
// 与换挡点的速率钉在 config.creep_speed，便于解析地构造求根边界条件
SyntheticScene MakeExplicitScene(double creep_speed, double leg0, double leg1,
                                 double leg2) {
    SyntheticScene scene;
    scene.config.creep_speed = creep_speed;
    const auto duration_of = [creep_speed](double distance) {
        return std::max(0.2, distance / creep_speed);
    };
    const Eigen::Vector2d gear_one(leg0, 0.0);
    const Eigen::Vector2d gear_two(leg0 - leg1, 0.0);
    const Eigen::Vector2d end_position(leg0 - leg1 + leg2, 0.0);
    MincoXyTrajectory trajectory(scene.config.creep_speed);
    MincoXyBoundaryCondition start;
    start.position = Eigen::Vector2d(0.0, 0.0);
    start.heading = 0.0;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = end_position;
    end.heading = 0.0;
    end.direction_sign = 1.0;
    std::vector<MincoXyGearPoint> gears(2);
    gears[0].position = gear_one;
    gears[0].heading = 0.0;
    gears[1].position = gear_two;
    gears[1].heading = M_PI;
    std::vector<MincoXyManeuverInput> maneuvers(3);
    maneuvers[0].num_pieces = 1;
    maneuvers[0].duration = duration_of(leg0);
    maneuvers[0].direction_sign = 1.0;
    maneuvers[1].num_pieces = 1;
    maneuvers[1].duration = duration_of(leg1);
    maneuvers[1].direction_sign = -1.0;
    maneuvers[2].num_pieces = 1;
    maneuvers[2].duration = duration_of(leg2);
    maneuvers[2].direction_sign = 1.0;
    trajectory.setTrajectory(start, end, gears, maneuvers);
    scene.solved.trajectory = trajectory;
    scene.solved.gear_points = gears;
    return scene;
}

// 复刻融化器扫描循环的浮点累加链：第 k 个扫描节点值等于从 step 起连续
// k 次 "rho += step" 的 IEEE 结果（与实现逐位一致才能做精确断言）
double ScanNode(int k, double step) {
    double rho = step;
    for (int i = 1; i < k; ++i) {
        rho += step;
    }
    return rho;
}

// 直线场景按 x 坐标反演速率：共线直段弧长=位移，对单调的 x(t) 二分求
// 时刻再取速率；比在稠密表上按弧长插值精确得多（供解析构造求根边界）
double StraightSpeedAtX(const MincoXyTrajectory& trajectory, double t_lo,
                        double t_hi, double target_x) {
    const bool increasing =
        trajectory.evaluate(t_hi, 0).x() > trajectory.evaluate(t_lo, 0).x();
    double lo = t_lo;
    double hi = t_hi;
    for (int i = 0; i < 100; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double x = trajectory.evaluate(mid, 0).x();
        if ((x < target_x) == increasing) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return trajectory.evaluate(0.5 * (lo + hi), 1).norm();
}

// 扫描节点恰好命中根（端点命中扩展区间分支）：把 shift_ramp_accel 解析
// 构造为 a=v(ρ_k)²/(2ρ_k)（ρ_k=第 100 个扫描节点），使原轨迹在该节点
// 上精确满足可括根条件；融化器必须以"以命中节点为中心扩展单步区间、
// 两端异号确认"的端点根通道接受。断言 decel_arc 与复刻的扫描节点值逐位
// 相等——普通括根分支的弧长是二分中点，不可能与之相等
TEST(MincoXyManeuverMelterTest, AcceptsScanNodeExactlyHittingRoot) {
    SyntheticScene scene = MakeExplicitScene(0.4, 1.0, 0.6, 1.6);
    const MincoXyTrajectory& trajectory = scene.solved.trajectory.value();
    const double leg0 = 1.0;
    const int target_node = 100;
    const double node = ScanNode(target_node, scene.config.dwell_scan_step);
    const double speed = StraightSpeedAtX(
        trajectory, 0.0, trajectory.maneuverDuration(0), leg0 - node);
    scene.config.shift_ramp_accel = speed * speed / (2.0 * node);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_TRUE(result.failure_detail.empty()) << result.failure_detail;
    ASSERT_EQ(result.dwell_windows.size(), static_cast<std::size_t>(2));
    const MincoXyDwellWindow& window = result.dwell_windows.front();
    EXPECT_FALSE(window.decel_saturated);
    EXPECT_DOUBLE_EQ(window.decel_arc, node);
    EXPECT_NEAR(window.decel_ramp_accel, scene.config.shift_ramp_accel, 1e-12);
    EXPECT_LE(window.decel_speed_residual,
              scene.config.dwell_speed_tolerance);
}

// 域边命中按饱和根接受（饱和根双门分支）：把首段长度取成 0.2305 m——
// ρ_max=0.11525 m 与 1 mm 扫描节点网格错开——再解析构造 a=v(ρ_max)²/
// (2·ρ_max)，使 |h(ρ_max)|≤ε_h 与速度连续性双门同时成立；融化器必须
// 以"斜坡用满可行域"的饱和根通道接受（decel_saturated=true 且
// decel_arc=ρ_max），而不是误报无可括根
TEST(MincoXyManeuverMelterTest, AcceptsSaturatedRootAtFeasibleBoundary) {
    constexpr double kLegZero = 0.2305;
    SyntheticScene scene = MakeExplicitScene(0.4, kLegZero, 0.6, 1.6);
    const MincoXyTrajectory& trajectory = scene.solved.trajectory.value();
    // 直线段弧长=位移：可行上界 = 该侧段长的一半
    const double rho_max = 0.5 * kLegZero;
    const double speed = StraightSpeedAtX(
        trajectory, 0.0, trajectory.maneuverDuration(0), kLegZero - rho_max);
    scene.config.shift_ramp_accel = speed * speed / (2.0 * rho_max);
    MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult result = melter.melt(scene.solved);
    ASSERT_TRUE(result.failure_detail.empty()) << result.failure_detail;
    ASSERT_EQ(result.dwell_windows.size(), static_cast<std::size_t>(2));
    const MincoXyDwellWindow& window = result.dwell_windows.front();
    EXPECT_TRUE(window.decel_saturated);
    EXPECT_NEAR(window.decel_arc, rho_max, 1e-6);
    EXPECT_NEAR(window.decel_ramp_accel, scene.config.shift_ramp_accel, 1e-12);
    EXPECT_LE(window.decel_speed_residual,
              scene.config.dwell_speed_tolerance);
    EXPECT_NEAR(window.decel_entry_speed,
                std::sqrt(2.0 * window.decel_ramp_accel * window.decel_arc),
                scene.config.dwell_speed_tolerance);
}

}  // namespace
}  // namespace apa_post_processor
