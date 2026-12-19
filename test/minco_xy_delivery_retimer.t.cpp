#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <vector>

#include "core/MINCO_XY/minco_xy_delivery_retimer.h"
#include "core/MINCO_XY/minco_xy_solver.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

// 标准车辆几何（与既有 MINCO_XY 测例同一碰撞模型与限值量级）
constexpr double kMaxSteerRate = 0.4;

// 构造单个交付轨迹点（全部运动学量齐备）
TrajectoryPoint MakePoint(double x, double y, double theta, double t, double v,
                          double a, double delta, double delta_dot) {
    TrajectoryPoint point(x, y, theta);
    point.setT(t);
    point.setV(v);
    point.setA(a);
    point.setDelta(delta);
    point.setDeltaDot(delta_dot);
    return point;
}

// 沿 +x 的直行轨迹（匀速 v0），中段埋入一个 δ̇ 尖峰（δ 在两个相邻点之间
// 跳变、δ̇ 场直接写大）——δ̇ 尖峰的最小合成代表
Trajectory MakeSpikeTrajectory(double spike_rate) {
    std::vector<TrajectoryPoint> points;
    const int count = 41;
    points.reserve(count);
    double time = 0.0;
    for (int i = 0; i < count; ++i) {
        const double x = 0.05 * i;
        double delta = 0.0;
        double delta_dot = 0.0;
        if (i == 20 || i == 21) {
            delta = (i == 20) ? 0.0 : 0.3;
            delta_dot = spike_rate;
        }
        points.push_back(MakePoint(x, 0.0, 0.0, time, 0.5, 0.0, delta,
                                   delta_dot));
        time += 0.1;
    }
    return Trajectory(std::move(points));
}

// 合成"前-倒-前"共线场景，经融化器产出带两个停驻窗口的交付轨迹
// （与交付门测例同一构造口径）
struct MeltedScene {
    MincoXyConfig config;
    MincoXyMeltResult melt;
};

MeltedScene MakeMeltedScene() {
    MeltedScene scene;
    scene.config.creep_speed = 0.4;
    scene.config.wheelbase = 2.7;
    const auto duration_of = [](double distance) {
        return std::max(0.2, distance / 0.4);
    };
    MincoXyTrajectory trajectory(scene.config.creep_speed);
    MincoXyBoundaryCondition start;
    start.position = Eigen::Vector2d(0.0, 0.0);
    start.heading = 0.0;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = Eigen::Vector2d(2.0, 0.0);
    end.heading = 0.0;
    end.direction_sign = 1.0;
    std::vector<MincoXyGearPoint> gears(2);
    gears[0].position = Eigen::Vector2d(1.0, 0.0);
    gears[0].heading = 0.0;
    gears[1].position = Eigen::Vector2d(0.4, 0.0);
    gears[1].heading = M_PI;
    std::vector<MincoXyManeuverInput> maneuvers(3);
    maneuvers[0].num_pieces = 1;
    maneuvers[0].duration = duration_of(1.0);
    maneuvers[0].direction_sign = 1.0;
    maneuvers[1].num_pieces = 1;
    maneuvers[1].duration = duration_of(0.6);
    maneuvers[1].direction_sign = -1.0;
    maneuvers[2].num_pieces = 1;
    maneuvers[2].duration = duration_of(1.6);
    maneuvers[2].direction_sign = 1.0;
    trajectory.setTrajectory(start, end, gears, maneuvers);
    MincoXySolverResult solved;
    solved.trajectory = trajectory;
    solved.gear_points = gears;
    const MincoXyManeuverMelter melter(scene.config);
    scene.melt = melter.melt(solved);
    return scene;
}

// δ̇ 尖峰区被按限值封顶且几何逐位不变：重定时只动时间律，交付轨迹的
// 位置序列与原轨迹必须逐位一致；时间戳严格递增、总时长变长
TEST(MincoXyDeliveryRetimerTest, CapsSteerRateSpikeWithoutTouchingGeometry) {
    const MincoXyConfig config;
    const MincoXyDeliveryRetimer retimer(config);
    const Trajectory trajectory = MakeSpikeTrajectory(2.0);
    const MincoXyRetimerResult result = retimer.retime(trajectory, {});
    ASSERT_TRUE(result.success) << result.failure_detail;
    ASSERT_EQ(result.trajectory.size(), trajectory.size());
    // 几何逐位不变
    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(result.trajectory[i].x, trajectory[i].x);
        EXPECT_DOUBLE_EQ(result.trajectory[i].y, trajectory[i].y);
        EXPECT_DOUBLE_EQ(result.trajectory[i].theta, trajectory[i].theta);
    }
    // 尖峰点的 δ̇ 被压到限内、速率等比压低；邻近点的减速逼近由后向扫描
    // 按 |max_decel| 摊开（不得比原速更快、隐含减速度有界）
    bool found_slowed = false;
    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        const double rate_before = std::abs(trajectory[i].getDeltaDot());
        const double rate_after = std::abs(result.trajectory[i].getDeltaDot());
        if (rate_before > kMaxSteerRate) {
            EXPECT_LE(rate_after, kMaxSteerRate * (1.0 + 1e-9));
            const double speed_ratio =
                std::abs(result.trajectory[i].getV()) /
                std::abs(trajectory[i].getV());
            EXPECT_NEAR(speed_ratio, kMaxSteerRate / rate_before, 1e-9);
            found_slowed = true;
        } else {
            // 逼近尖峰的邻点按减速上限提前放慢、远端不变
            EXPECT_LE(std::abs(result.trajectory[i].getV()),
                      std::abs(trajectory[i].getV()) * (1.0 + 1e-9));
        }
    }
    EXPECT_TRUE(found_slowed);
    EXPECT_GT(result.slowed_points, 0);
    // 时间戳严格递增且总时长变长
    for (std::size_t i = 1; i < result.trajectory.size(); ++i) {
        EXPECT_GT(result.trajectory[i].getT(), result.trajectory[i - 1].getT());
    }
    EXPECT_GT(result.added_time, 0.0);
}

// 速度幅值与纵向加速度的上限同样按构造封顶：中段超速点被压低到 v_max，
// 急减速段的隐含减速度不超 |max_decel|（端点锚定为蠕行边界速率，
// 与生产交付轨迹的首末蠕行边界一致）
TEST(MincoXyDeliveryRetimerTest, RespectsSpeedAndAccelCaps) {
    const MincoXyConfig config;
    const MincoXyDeliveryRetimer retimer(config);
    // 速率驼峰剖面：两端蠕行 v̄（生产端点语义）、中段冲到 2.5（超 v_max=2.0），
    // 后段急降——检验限速封顶与减速扫描的摊开效果
    const int count = 41;
    std::vector<TrajectoryPoint> points;
    points.reserve(count);
    double x = 0.0;
    for (int i = 0; i < count; ++i) {
        const double v =
            0.05 + 2.45 * std::sin(M_PI * i / (count - 1));
        x += (i == 0) ? 0.0 : 0.05 * v;
        points.push_back(MakePoint(x, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0));
    }
    // 时间戳按当前速率粗铺一遍（重定时器只依赖几何与场，时间轴会重算）
    double time = 0.0;
    for (int i = 0; i < count; ++i) {
        points[static_cast<std::size_t>(i)].setT(time);
        time += 0.05;
    }
    const MincoXyRetimerResult result =
        retimer.retime(Trajectory(std::move(points)), {});
    ASSERT_TRUE(result.success) << result.failure_detail;
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
        EXPECT_LE(std::abs(result.trajectory[i].getV()),
                  config.max_velocity * (1.0 + 1e-9));
        // 隐含加速度限界：相邻点的 Δv/Δt 不超方向分离上限（含减速侧）
        if (i > 0) {
            const double dt = result.trajectory[i].getT() -
                              result.trajectory[i - 1].getT();
            ASSERT_GT(dt, 0.0);
            const double implied =
                (result.trajectory[i].getV() - result.trajectory[i - 1].getV()) /
                dt;
            EXPECT_GE(implied, config.max_decel * (1.0 + 1e-6) - 1e-12);
            EXPECT_LE(implied, config.max_accel * (1.0 + 1e-6) + 1e-12);
        }
    }
    // 中段确有超速点被压低
    EXPECT_GT(result.slowed_points, 0);
}

// 停驻窗口区域（斜坡 + 停驻段）逐位冻结：重定时不得改动窗口的构造
// 速度律（其 v²=2a·d 剖面由交付门独立复验），窗口内相对节拍不变
TEST(MincoXyDeliveryRetimerTest, FreezesDwellWindowsBitwise) {
    const MeltedScene scene = MakeMeltedScene();
    ASSERT_TRUE(scene.melt.failure_detail.empty());
    const MincoXyDeliveryRetimer retimer(scene.config);
    const MincoXyRetimerResult result =
        retimer.retime(scene.melt.trajectory, scene.melt.dwell_windows);
    ASSERT_TRUE(result.success) << result.failure_detail;
    ASSERT_EQ(result.trajectory.size(), scene.melt.trajectory.size());
    // 窗口内点（|v|≤ε 的停驻点与其斜坡）：v/a/δ̇ 场逐位不变，时间戳随
    // 全局偏移但相对节拍不变
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
        if (std::abs(scene.melt.trajectory[i].getV()) <= 1e-9) {
            EXPECT_DOUBLE_EQ(result.trajectory[i].getV(),
                             scene.melt.trajectory[i].getV());
            EXPECT_DOUBLE_EQ(result.trajectory[i].getA(),
                             scene.melt.trajectory[i].getA());
            EXPECT_DOUBLE_EQ(result.trajectory[i].getDeltaDot(),
                             scene.melt.trajectory[i].getDeltaDot());
        }
    }
    // 斜坡点（加速度恰为构造斜坡幅值）同样逐位冻结
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
        const double accel_abs = std::abs(scene.melt.trajectory[i].getA());
        if (std::abs(accel_abs - scene.config.shift_ramp_accel) < 1e-9) {
            EXPECT_DOUBLE_EQ(result.trajectory[i].getV(),
                             scene.melt.trajectory[i].getV());
        }
    }
}

// 窗口斜坡内的 δ̇ 尖峰（斜坡继承多项式空间转向率的残留）触发整块等比
// 减速：v×s、a×s²、δ̇×s、块内时长 ÷s，块内 max|δ̇| 压到限内、几何逐位
// 不变；窗口元数据同步缩放后可括根条件 √(2·a·arc)=v_边界 保持自洽
TEST(MincoXyDeliveryRetimerTest, ScalesDwellWindowBlockWhenSteerRateExceeds) {
    const MeltedScene scene = MakeMeltedScene();
    ASSERT_TRUE(scene.melt.failure_detail.empty());
    ASSERT_FALSE(scene.melt.dwell_windows.empty());
    const MincoXyDwellWindow& window = scene.melt.dwell_windows.front();
    // 在该窗口的减速斜坡点（|a| 恰为本侧构造斜坡幅值）注入 δ̇ 尖峰
    Trajectory spiked = scene.melt.trajectory;
    std::size_t spike_index = spiked.size();
    for (std::size_t i = 0; i < spiked.size(); ++i) {
        if (std::abs(spiked[i].getV()) > 1e-9 &&
            std::abs(std::abs(spiked[i].getA()) - window.decel_ramp_accel) <
                1e-9) {
            spike_index = i;
            break;
        }
    }
    ASSERT_LT(spike_index, spiked.size());
    spiked[spike_index].setDeltaDot(2.0);
    const MincoXyDeliveryRetimer retimer(scene.config);
    const MincoXyRetimerResult result =
        retimer.retime(spiked, scene.melt.dwell_windows);
    ASSERT_TRUE(result.success) << result.failure_detail;
    ASSERT_EQ(result.trajectory.size(), spiked.size());
    const double scale = scene.config.max_steer_rate / 2.0;
    // 块内场按 s 等比缩放：δ̇ 压到限内、v/a 同步缩放、几何逐位不变
    EXPECT_DOUBLE_EQ(result.trajectory[spike_index].getDeltaDot(),
                     2.0 * scale);
    EXPECT_DOUBLE_EQ(result.trajectory[spike_index].getV(),
                     spiked[spike_index].getV() * scale);
    EXPECT_DOUBLE_EQ(result.trajectory[spike_index].getA(),
                     spiked[spike_index].getA() * scale * scale);
    EXPECT_DOUBLE_EQ(result.trajectory[spike_index].x, spiked[spike_index].x);
    EXPECT_DOUBLE_EQ(result.trajectory[spike_index].y, spiked[spike_index].y);
    // 停驻段内构造值不受缩放影响（v≡0、δ̇≡0 缩放后仍为零）
    bool found_dwell = false;
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
        if (std::abs(scene.melt.trajectory[i].getV()) <= 1e-9) {
            EXPECT_DOUBLE_EQ(result.trajectory[i].getV(), 0.0);
            EXPECT_DOUBLE_EQ(result.trajectory[i].getDeltaDot(), 0.0);
            found_dwell = true;
        }
        if (i > 0) {
            EXPECT_GT(result.trajectory[i].getT(),
                      result.trajectory[i - 1].getT());
        }
    }
    EXPECT_TRUE(found_dwell);
    EXPECT_GT(result.added_time, 0.0);
    // 元数据同步缩放：边界速率 ×s、斜坡幅值 ×s²、时长 ÷s
    ASSERT_EQ(result.dwell_windows.size(), scene.melt.dwell_windows.size());
    const MincoXyDwellWindow& scaled = result.dwell_windows.front();
    EXPECT_DOUBLE_EQ(scaled.decel_entry_speed,
                     window.decel_entry_speed * scale);
    EXPECT_DOUBLE_EQ(scaled.accel_exit_speed,
                     window.accel_exit_speed * scale);
    EXPECT_DOUBLE_EQ(scaled.decel_ramp_accel,
                     window.decel_ramp_accel * scale * scale);
    EXPECT_DOUBLE_EQ(scaled.accel_ramp_accel,
                     window.accel_ramp_accel * scale * scale);
    EXPECT_DOUBLE_EQ(scaled.decel_duration, window.decel_duration / scale);
    EXPECT_DOUBLE_EQ(scaled.dwell_duration, window.dwell_duration / scale);
    EXPECT_DOUBLE_EQ(scaled.decel_arc, window.decel_arc);
    // 可括根条件在缩放后保持自洽：√(2·a'·arc) ≈ v'_边界
    EXPECT_NEAR(std::sqrt(2.0 * scaled.decel_ramp_accel *
                          scaled.decel_arc) -
                    scaled.decel_entry_speed,
                0.0, scene.config.dwell_speed_tolerance);
}

// 轨迹首末锚点的 δ̇ 残留同样被封顶：锚点速率不豁免 δ̇ 上限——首末点的
// 速率与 δ̇ 按上限等比压低（允许低于蠕行边界 v̄），时间戳仍严格递增
TEST(MincoXyDeliveryRetimerTest, CapsSteerRateAtTrajectoryEndpoints) {
    const MincoXyConfig config;
    const MincoXyDeliveryRetimer retimer(config);
    std::vector<TrajectoryPoint> points;
    const int count = 41;
    points.reserve(count);
    double time = 0.0;
    for (int i = 0; i < count; ++i) {
        const double delta_dot = (i == 0 || i == count - 1) ? 2.0 : 0.0;
        points.push_back(MakePoint(0.05 * i, 0.0, 0.0, time, 0.5, 0.0, 0.0,
                                   delta_dot));
        time += 0.1;
    }
    const MincoXyRetimerResult result =
        retimer.retime(Trajectory(std::move(points)), {});
    ASSERT_TRUE(result.success) << result.failure_detail;
    // 首末点：δ̇ 压到限内、速率按 0.4/2.0 等比压低（低于原 0.5）
    const double ratio = kMaxSteerRate / 2.0;
    EXPECT_DOUBLE_EQ(result.trajectory.front().getDeltaDot(), 2.0 * ratio);
    EXPECT_DOUBLE_EQ(result.trajectory.front().getV(), 0.5 * ratio);
    EXPECT_DOUBLE_EQ(result.trajectory.back().getDeltaDot(), 2.0 * ratio);
    EXPECT_DOUBLE_EQ(result.trajectory.back().getV(), 0.5 * ratio);
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
        EXPECT_LE(std::abs(result.trajectory[i].getDeltaDot()),
                  kMaxSteerRate * (1.0 + 1e-9));
        if (i > 0) {
            EXPECT_GT(result.trajectory[i].getT(),
                      result.trajectory[i - 1].getT());
        }
    }
    EXPECT_GT(result.added_time, 0.0);
}

// 失败语义：空轨迹、停驻段与窗口元数据数量不符、非有限值输入一律
// 显式失败且不输出轨迹（不静默降级）
TEST(MincoXyDeliveryRetimerTest, RejectsInvalidInputExplicitly) {
    const MincoXyDeliveryRetimer retimer(MincoXyConfig{});
    MincoXyRetimerResult result = retimer.retime(Trajectory{}, {});
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.failure_detail.empty());
    EXPECT_TRUE(result.trajectory.empty());
    // 窗口元数据与停驻段数量不符
    const MeltedScene scene = MakeMeltedScene();
    ASSERT_TRUE(scene.melt.failure_detail.empty());
    std::vector<MincoXyDwellWindow> one_window = {
        scene.melt.dwell_windows.front()};
    result = retimer.retime(scene.melt.trajectory, one_window);
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.trajectory.empty());
}

// 全部在限内的轨迹只做时间轴核对：速率场逐位不变（未超限不压低）、
// 时间戳严格递增
TEST(MincoXyDeliveryRetimerTest, PassesThroughTrajectoryWithinLimits) {
    const MincoXyDeliveryRetimer retimer(MincoXyConfig{});
    const Trajectory trajectory = MakeSpikeTrajectory(0.1);
    const MincoXyRetimerResult result = retimer.retime(trajectory, {});
    ASSERT_TRUE(result.success) << result.failure_detail;
    EXPECT_EQ(result.slowed_points, 0);
    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(std::abs(result.trajectory[i].getV()),
                         std::abs(trajectory[i].getV()));
    }
}
}  // namespace
}  // namespace apa_post_processor
