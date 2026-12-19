#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_delivery_gate.h"
#include "core/MINCO_XY/minco_xy_maneuver_melter.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

// 栅格分辨率 (m) 与地图规模：40m×30m 空白场，合成场景的路点全部落于场内
constexpr double kResolution = 0.1;
constexpr int kMapCols = 400;
constexpr int kMapRows = 300;
// 地图原点 (m)
constexpr double kMapOriginX = -10.0;
constexpr double kMapOriginY = -10.0;
// 标准车辆几何（与既有 MINCO_XY 测例同一碰撞模型）
constexpr double kStandardLength = 4.3;
constexpr double kStandardWidth = 1.8;
constexpr double kStandardWheelbase = 2.7;
constexpr double kStandardMaxSteer = 0.6;
constexpr double kStandardMaxSteerRate = 0.8;
constexpr int kFootprintRows = 233;
constexpr int kOuterRowNum = 1;

// 构造单个轨迹点（全部运动学量齐备，供交付门逐项检查）
TrajectoryPoint MakeState(double x, double y, double theta, double t,
                          double v, double a, double delta, double delta_dot) {
    TrajectoryPoint point(x, y, theta);
    point.setT(t);
    point.setV(v);
    point.setA(a);
    point.setDelta(delta);
    point.setDeltaDot(delta_dot);
    return point;
}

// 普通交付轨迹：沿 +x 匀速直行、无停驻窗口、无碰撞，作为各失败注入
// 用例的基准（注入后只应触发目标检查项，其余门保持通过）
Trajectory MakePlainTrajectory() {
    std::vector<TrajectoryPoint> points;
    points.reserve(5);
    for (int i = 0; i <= 4; ++i) {
        points.push_back(MakeState(0.05 * i, 0.0, 0.0, 0.1 * i, 0.5, 0.0,
                                   0.0, 0.0));
    }
    return Trajectory(std::move(points));
}

// 合成"前-倒-前"共线场景（沿 +x 的换挡往返、y≡0）的求解输入与
// 配置：中间倒车段长度可调（默认 0.6m），供固定斜坡幅值与解析构造幅值
// 两类用例共用
struct CuspSceneInput {
    // 融化与交付门共用配置（阈值同源）
    MincoXyConfig config;
    // 求解输入（已构建轨迹与换挡点）
    MincoXySolverResult solved;
    // 停车目标位姿（前端路径末点）
    TrajectoryPoint goal;
};

CuspSceneInput MakeCuspSceneInput(double backward_length = 0.6) {
    CuspSceneInput scene;
    scene.config.creep_speed = 0.4;
    scene.config.wheelbase = kStandardWheelbase;
    const auto duration_of = [](double distance) {
        return std::max(0.2, distance / 0.4);
    };
    const double end_x = 1.0 - backward_length + 1.6;
    MincoXyTrajectory trajectory(scene.config.creep_speed);
    MincoXyBoundaryCondition start;
    start.position = Eigen::Vector2d(0.0, 0.0);
    start.heading = 0.0;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = Eigen::Vector2d(end_x, 0.0);
    end.heading = 0.0;
    end.direction_sign = 1.0;
    std::vector<MincoXyGearPoint> gears(2);
    gears[0].position = Eigen::Vector2d(1.0, 0.0);
    gears[0].heading = 0.0;
    gears[1].position = Eigen::Vector2d(1.0 - backward_length, 0.0);
    gears[1].heading = M_PI;
    std::vector<MincoXyManeuverInput> maneuvers(3);
    maneuvers[0].num_pieces = 1;
    maneuvers[0].duration = duration_of(1.0);
    maneuvers[0].direction_sign = 1.0;
    maneuvers[1].num_pieces = 1;
    maneuvers[1].duration = duration_of(backward_length);
    maneuvers[1].direction_sign = -1.0;
    maneuvers[2].num_pieces = 1;
    maneuvers[2].duration = duration_of(1.6);
    maneuvers[2].direction_sign = 1.0;
    trajectory.setTrajectory(start, end, gears, maneuvers);
    scene.solved.trajectory = trajectory;
    scene.solved.gear_points = gears;
    scene.goal = TrajectoryPoint(end_x, 0.0, 0.0);
    return scene;
}

// 合成场景的融化结果（默认中间段 0.6m、默认斜坡幅值）：交付门 Happy
// Path 与窗口契约用例的输入
struct MeltedCuspScene {
    // 融化配置（与融化器、交付门共用同一份，保证阈值同源）
    MincoXyConfig config;
    // 融化结果（交付轨迹 + 停驻窗口元数据）
    MincoXyMeltResult melt;
    // 停车目标位姿（前端路径末点）
    TrajectoryPoint goal;
};

MeltedCuspScene MakeMeltedCuspScene() {
    const CuspSceneInput input = MakeCuspSceneInput();
    MeltedCuspScene scene;
    scene.config = input.config;
    const MincoXyManeuverMelter melter(scene.config);
    scene.melt = melter.melt(input.solved);
    scene.goal = input.goal;
    return scene;
}

// 直线场景按 x 坐标反演速率：共线直段弧长=位移，对单调的 x(t) 二分求
// 时刻再取速率（供解析构造可括根边界的测试用例使用）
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

// 交付门测试夹具：空白 ESDF 地图 + 标准车辆模型
class MincoXyDeliveryGateTest : public ::testing::Test {
   protected:
    MincoXyDeliveryGateTest()
        : grid_map_(kResolution, kMapCols, kMapRows,
                    Position{kMapOriginX, kMapOriginY}, {}),
          esdf_map_(grid_map_),
          params_(kStandardLength, kStandardWidth, kStandardWheelbase,
                  kStandardMaxSteer, 0.0, 1.0, -1.5, kStandardMaxSteerRate),
          footprint_(params_, kFootprintRows, 2, kOuterRowNum) {}

    // 默认交付门配置（动力学阈值取 MincoXyConfig 默认值）
    MincoXyConfig MakeConfig() const {
        MincoXyConfig config;
        config.wheelbase = kStandardWheelbase;
        return config;
    }

    // 判定失败清单中是否存在包含指定片段的失败项
    static bool HasFailureContaining(
        const MincoXyDeliveryGateResult& result, const std::string& fragment) {
        for (const std::string& failure : result.failures) {
            if (failure.find(fragment) != std::string::npos) {
                return true;
            }
        }
        return false;
    }

    GridMap grid_map_;
    ESDFMap esdf_map_;
    VehicleParams params_;
    VehicleFootprintModel footprint_;
};

// ============================================================
// Happy Path：融化器产出（含两个停驻窗口）必须整体通过交付门
// ============================================================

// 场景：前 1.0m → 倒 0.6m → 前 1.6m 的共线往返，融化器在两次方向反转处
// 各插入一个停驻窗口；预期：交付门全部通过，窗口数识别正确，终点误差
// 在容差内
TEST_F(MincoXyDeliveryGateTest, AcceptsMeltedCuspScene) {
    const MeltedCuspScene scene = MakeMeltedCuspScene();
    ASSERT_TRUE(scene.melt.failure_detail.empty());
    ASSERT_EQ(scene.melt.dwell_windows.size(), static_cast<std::size_t>(2));
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        scene.melt.trajectory, scene.melt.dwell_windows, scene.goal, esdf_map_,
        footprint_);
    for (const std::string& failure : result.failures) {
        ADD_FAILURE() << failure;
    }
    EXPECT_TRUE(result.passed);
    EXPECT_EQ(result.dwell_run_count, 2);
    EXPECT_GT(result.grid_point_count, 0);
    EXPECT_LE(result.max_intrusion_depth, 0.02);
    EXPECT_LT(result.terminal_position_error, 0.05);
    EXPECT_LT(result.terminal_heading_error_deg, 1.5);
}

// 双窗口共中段双饱和的刀锋场景（斜坡走查跨接缝回归）：中间倒车段长度
// 取 0.6015m（ρ_max=0.30075 与 1mm 扫描网格错开），斜坡幅值解析构造为
// a=v(段中)²/L₁——两个窗口的相邻侧（前窗加速侧/后窗减速侧）的可括根
// 同时恰好落在段中点（各自可行上界 0.5·side_arc）：接缝处多项式侧
// 零采样、两侧斜坡幅值相等；交付门的斜坡走查必须以本窗记录弧长为界，
// 不得越过接缝把相邻窗口的斜坡点以本窗 cusp 为基准复算（误报剖面律）
TEST_F(MincoXyDeliveryGateTest, AcceptsDoubleSaturatedSharedSegmentWindows) {
    constexpr double kBackwardLength = 0.6015;
    CuspSceneInput scene = MakeCuspSceneInput(kBackwardLength);
    ASSERT_TRUE(scene.solved.trajectory.has_value());
    const MincoXyTrajectory& trajectory = scene.solved.trajectory.value();
    const double midpoint_x = 1.0 - 0.5 * kBackwardLength;
    const double t_begin = trajectory.maneuverDuration(0);
    const double t_end = t_begin + trajectory.maneuverDuration(1);
    const double midpoint_speed =
        StraightSpeedAtX(trajectory, t_begin, t_end, midpoint_x);
    scene.config.shift_ramp_accel =
        midpoint_speed * midpoint_speed / kBackwardLength;
    ASSERT_LE(scene.config.shift_ramp_accel,
              std::min(scene.config.max_accel,
                       std::abs(scene.config.max_decel)));
    const MincoXyManeuverMelter melter(scene.config);
    const MincoXyMeltResult melt = melter.melt(scene.solved);
    ASSERT_TRUE(melt.failure_detail.empty()) << melt.failure_detail;
    ASSERT_EQ(melt.dwell_windows.size(), static_cast<std::size_t>(2));
    // 前置条件钉住：两窗相邻侧确实走饱和根通道（否则本用例不构成
    // 刀锋场景）
    ASSERT_TRUE(melt.dwell_windows[0].accel_saturated);
    ASSERT_TRUE(melt.dwell_windows[1].decel_saturated);
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        melt.trajectory, melt.dwell_windows, scene.goal, esdf_map_,
        footprint_);
    for (const std::string& failure : result.failures) {
        ADD_FAILURE() << failure;
    }
    EXPECT_TRUE(result.passed);
}

// 无停驻窗口的普通轨迹（匀速直行）通过全部门：停驻段数量核对（0=0）
// 不得误报
TEST_F(MincoXyDeliveryGateTest, AcceptsPlainTrajectoryWithoutWindows) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyDeliveryGate gate(config);
    const Trajectory trajectory = MakePlainTrajectory();
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    for (const std::string& failure : result.failures) {
        ADD_FAILURE() << failure;
    }
    EXPECT_TRUE(result.passed);
    EXPECT_EQ(result.dwell_run_count, 0);
}

// ============================================================
// 基础失败路径：空轨迹 / 非有限值 / 时间戳破损
// ============================================================

// 空轨迹没有任何可验证内容，必须显式失败而不是真空通过
TEST_F(MincoXyDeliveryGateTest, RejectsEmptyTrajectory) {
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        Trajectory{}, {}, TrajectoryPoint(0.0, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "轨迹为空"));
}

// 位置字段出现 NaN：有限值检查必须捕获，绝不允许静默通过
// （注：v/θ 等字段以 NaN 作为"未设置"哨兵，注入 NaN 等价于字段缺失，
// 由字段齐备性检查拒绝；此处用纯量成员 x 验证有限值检查本身）
TEST_F(MincoXyDeliveryGateTest, RejectsNonFiniteState) {
    Trajectory trajectory = MakePlainTrajectory();
    trajectory[2].x = std::numeric_limits<double>::quiet_NaN();
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "非有限"));
}

// 运动学字段缺失（v 未设置）：字段齐备性检查必须拒绝，不得以默认值
// 静默通过
TEST_F(MincoXyDeliveryGateTest, RejectsMissingKinematicField) {
    Trajectory trajectory = MakePlainTrajectory();
    trajectory[2].setV(std::numeric_limits<double>::quiet_NaN());
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "缺少运动学字段"));
}

// ============================================================
// 动力学上限门：速度幅值（含倒车）与转向速率的绝对值对称门
// ============================================================

// 前进超速（v=3.0 > v_max=2.0）必须被速度幅值门拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsForwardOverspeed) {
    Trajectory trajectory = MakePlainTrajectory();
    trajectory[1].setV(3.0);
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "速率幅值"));
}

// 倒车超速（v=-3.0）：幅值门必须对负方向同样生效，单侧比较（v<=v_max）
// 会把超速倒车漏检
TEST_F(MincoXyDeliveryGateTest, RejectsBackwardOverspeed) {
    Trajectory trajectory = MakePlainTrajectory();
    trajectory[1].setV(-3.0);
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "速率幅值"));
}

// 转向速率绝对值对称门：正负两向超限（|δ̇|=0.9 > 0.4）都必须被拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsSteerRateBothSigns) {
    const MincoXyConfig config = MakeConfig();
    Trajectory positive = MakePlainTrajectory();
    positive[1].setDeltaDot(0.9);
    const MincoXyDeliveryGate gate(config);
    const MincoXyDeliveryGateResult positive_result = gate.validate(
        positive, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(positive_result.passed);
    EXPECT_TRUE(HasFailureContaining(positive_result, "转向速率"));
    Trajectory negative = MakePlainTrajectory();
    negative[3].setDeltaDot(-0.9);
    const MincoXyDeliveryGateResult negative_result = gate.validate(
        negative, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(negative_result.passed);
    EXPECT_TRUE(HasFailureContaining(negative_result, "转向速率"));
}

// 纵向加速度方向相对门：倒车以 a=-2.0 加速（η·a=+2.0 > max_accel=1.5）
// 必须被拒绝；同样数值的前进制动（η·a=-2.0 ≥ max_decel=-3.0）必须通过
TEST_F(MincoXyDeliveryGateTest, AppliesDirectionRelativeAccelLimit) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyDeliveryGate gate(config);
    Trajectory backward = MakePlainTrajectory();
    backward[2].setV(-0.5);
    backward[2].setA(-2.0);
    const MincoXyDeliveryGateResult backward_result = gate.validate(
        backward, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(backward_result.passed);
    EXPECT_TRUE(HasFailureContaining(backward_result, "纵向加速度"));
    Trajectory forward_braking = MakePlainTrajectory();
    forward_braking[2].setV(0.5);
    forward_braking[2].setA(-2.0);
    const MincoXyDeliveryGateResult forward_result = gate.validate(
        forward_braking, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_TRUE(forward_result.passed);
}

// 动力学上限的相对容差：软约束优化解在约束边界上必然留有残差（实测
// 1e-6~1e-5 相对量级），精确比较会把物理可行的交付轨迹误判为超限。
// 容差内的轻微超限必须放行（δ̇=0.8×1.0005，超出 5e-4 < 1e-3）
TEST_F(MincoXyDeliveryGateTest, AppliesRelativeToleranceToSteerRateCap) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyDeliveryGate gate(config);
    Trajectory within = MakePlainTrajectory();
    within[1].setDeltaDot(config.max_steer_rate * 1.0005);
    const MincoXyDeliveryGateResult within_result = gate.validate(
        within, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_, footprint_);
    EXPECT_TRUE(within_result.passed) << within_result.failures.front();
}

// 相对容差不得掩盖实质性超限：δ̇ 与 η·a 各超上限 5%（远超 1e-3 容差）
// 必须照旧被拒绝，且失败项信息保留
TEST_F(MincoXyDeliveryGateTest, RejectsMaterialCapOvershootBeyondTolerance) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyDeliveryGate gate(config);
    Trajectory steer_rate_overshoot = MakePlainTrajectory();
    steer_rate_overshoot[1].setDeltaDot(config.max_steer_rate * 1.05);
    const MincoXyDeliveryGateResult steer_result = gate.validate(
        steer_rate_overshoot, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(steer_result.passed);
    EXPECT_TRUE(HasFailureContaining(steer_result, "转向速率"));
    Trajectory accel_overshoot = MakePlainTrajectory();
    accel_overshoot[2].setA(config.max_accel * 1.05);
    const MincoXyDeliveryGateResult accel_result = gate.validate(
        accel_overshoot, {}, TrajectoryPoint(0.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(accel_result.passed);
    EXPECT_TRUE(HasFailureContaining(accel_result, "纵向加速度"));
}

// ============================================================
// 碰撞、终点与停驻窗口契约
// ============================================================
// 轨迹中段置于障碍块内部：碰撞侵入远大于 0.02m 质量门，必须被拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsCollisionIntrusion) {
    std::vector<Position> cells;
    for (double x = -0.2; x <= 0.4; x += kResolution) {
        for (double y = -0.4; y <= 0.4; y += kResolution) {
            cells.emplace_back(Position{x, y});
        }
    }
    const GridMap blocked_grid(kResolution, kMapCols, kMapRows,
                               Position{kMapOriginX, kMapOriginY}, cells);
    const ESDFMap blocked_esdf(blocked_grid);
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        MakePlainTrajectory(), {}, TrajectoryPoint(0.2, 0.0, 0.0),
        blocked_esdf, footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "碰撞"));
}

// 终点偏离目标位姿：位置（1.0m）与航向（10°）都超容差，必须分别被拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsTerminalErrors) {
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult position_result = gate.validate(
        MakePlainTrajectory(), {}, TrajectoryPoint(1.2, 0.0, 0.0), esdf_map_,
        footprint_);
    EXPECT_FALSE(position_result.passed);
    EXPECT_TRUE(HasFailureContaining(position_result, "终点位置"));
    const MincoXyDeliveryGateResult heading_result = gate.validate(
        MakePlainTrajectory(), {}, TrajectoryPoint(0.2, 0.0, 0.1745),
        esdf_map_, footprint_);
    EXPECT_FALSE(heading_result.passed);
    EXPECT_TRUE(HasFailureContaining(heading_result, "终点航向"));
}

// 停驻段与窗口元数据数量不符（轨迹无停驻段但元数据声明一个窗口）：
// 契约核对必须显式失败
TEST_F(MincoXyDeliveryGateTest, RejectsDwellCountMismatch) {
    MincoXyDwellWindow window;
    window.gear_index = 0;
    window.decel_arc = 0.1;
    window.accel_arc = 0.1;
    window.decel_entry_speed = 0.2;
    window.accel_exit_speed = 0.2;
    window.decel_ramp_accel = 0.3;
    window.accel_ramp_accel = 0.3;
    window.dwell_duration = 0.5;
    const MincoXyDeliveryGate gate(MakeConfig());
    const MincoXyDeliveryGateResult result = gate.validate(
        MakePlainTrajectory(), {window}, TrajectoryPoint(0.2, 0.0, 0.0),
        esdf_map_, footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "停驻段数量"));
}

// 停驻段 δ 构造值被破坏（δ=0.05 而非 0）：停驻段构造值判定必须拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsDwellSteerConstructionViolation) {
    const MeltedCuspScene scene = MakeMeltedCuspScene();
    Trajectory trajectory = scene.melt.trajectory;
    std::size_t dwell_index = 0;
    while (dwell_index < trajectory.size() &&
           std::abs(trajectory[dwell_index].getV()) > 1e-12) {
        ++dwell_index;
    }
    ASSERT_LT(dwell_index, trajectory.size());
    trajectory[dwell_index].setDelta(0.05);
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, scene.melt.dwell_windows, scene.goal, esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "停驻段"));
}

// 停驻段航向恒定被破坏（θ=0.2 而非 cusp 共享航向）：必须拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsDwellHeadingViolation) {
    const MeltedCuspScene scene = MakeMeltedCuspScene();
    Trajectory trajectory = scene.melt.trajectory;
    std::size_t dwell_index = 0;
    while (dwell_index < trajectory.size() &&
           std::abs(trajectory[dwell_index].getV()) > 1e-12) {
        ++dwell_index;
    }
    ASSERT_LT(dwell_index, trajectory.size());
    trajectory[dwell_index].theta = 0.2;
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, scene.melt.dwell_windows, scene.goal, esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "停驻段"));
}

// 停驻时长被截断（删除停驻段中部点，使时间跨度不足 T_shift）：时长下限
// 判定必须拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsDwellDurationTruncation) {
    const MeltedCuspScene scene = MakeMeltedCuspScene();
    const Trajectory& source = scene.melt.trajectory;
    Trajectory trajectory;
    trajectory.reserve(source.size());
    std::size_t run_start = 0;
    while (run_start < source.size() &&
           std::abs(source[run_start].getV()) > 1e-12) {
        ++run_start;
    }
    ASSERT_LT(run_start, source.size());
    std::size_t run_end = run_start;
    while (run_end < source.size() &&
           std::abs(source[run_end].getV()) <= 1e-9) {
        ++run_end;
    }
    ASSERT_GT(run_end - run_start, 5u);
    for (std::size_t i = 0; i < source.size(); ++i) {
        // 保留停驻段首点，丢弃其余停驻点，使跨度坍缩
        if (i > run_start && i < run_end) {
            continue;
        }
        trajectory.push_back(source[i]);
    }
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, scene.melt.dwell_windows, scene.goal, esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
}

// 斜坡剖面律被破坏（斜坡点速率被改写为 1.5 倍）：v²≈2·a·d 复算必须拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsRampProfileViolation) {
    const MeltedCuspScene scene = MakeMeltedCuspScene();
    Trajectory trajectory = scene.melt.trajectory;
    std::size_t ramp_index = trajectory.size();
    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        const double v = trajectory[i].getV();
        const double a = trajectory[i].getA();
        // 斜坡点特征：速率非零且加速度恰为构造的斜坡幅值（多项式侧
        // 加速度不会精确等于该值）
        if (std::abs(v) > 0.05 &&
            std::abs(std::abs(a) - scene.config.shift_ramp_accel) < 1e-9) {
            ramp_index = i;
            break;
        }
    }
    ASSERT_LT(ramp_index, trajectory.size());
    trajectory[ramp_index].setV(trajectory[ramp_index].getV() * 1.5);
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        trajectory, scene.melt.dwell_windows, scene.goal, esdf_map_,
        footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "斜坡"));
}

// 窗口元数据的边界速率与可括根条件不符（entry speed 被抬高 0.01m/s）：
// |√(2·a·arc) − 记录速率| 复算必须拒绝
TEST_F(MincoXyDeliveryGateTest, RejectsBoundarySpeedResidualViolation) {
    const MeltedCuspScene scene = MakeMeltedCuspScene();
    std::vector<MincoXyDwellWindow> windows = scene.melt.dwell_windows;
    ASSERT_FALSE(windows.empty());
    windows.front().decel_entry_speed += 0.01;
    const MincoXyDeliveryGate gate(scene.config);
    const MincoXyDeliveryGateResult result = gate.validate(
        scene.melt.trajectory, windows, scene.goal, esdf_map_, footprint_);
    EXPECT_FALSE(result.passed);
    EXPECT_TRUE(HasFailureContaining(result, "窗口边界"));
}

}  // namespace
}  // namespace apa_post_processor
