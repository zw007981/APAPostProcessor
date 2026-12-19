#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>

#include "../src/util/data_loader.hpp"
#include "core/collision_check.h"
#include "core/iLQR/ilqr_delivery.h"
#include "core/post_processor.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "util/constants.h"
#include "util/path.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

// 公共车辆参数（与 post_processor_minco_theta_s.t.cpp 的合成场景一致）
VehicleParams MakeVehicleParams() {
    return VehicleParams(/*length=*/4.3, /*width=*/1.8, /*wheelbase=*/2.7,
                         /*max_steer_angle=*/0.6, /*rear_overhang=*/0.8,
                         /*max_accel=*/1.0, /*max_decel=*/-1.5,
                         /*max_steer_rate=*/0.4);
}

// 无障碍大地图：确保车辆包络完整落在地图内
ESDFMap MakeLargeEmptyEsdfMap() {
    const GridMap grid_map(0.1, 400, 300, Position{-10.0, -10.0}, {});
    return ESDFMap(grid_map);
}

// Footprint 模型：single outer row 简化几何
VehicleFootprintModel MakeFootprintModel(const VehicleParams& params) {
    return VehicleFootprintModel(params,
                                 /*heading_sample_num=*/233,
                                 /*inner_row_num=*/2, /*outer_row_num=*/1);
}

// 合成小尺度场景的 iLQR 配置：mu_min 降到 1.0，防止小代价量级下 μ⁰ 自适应
// 标定被下限 clip 到过强罚权重（λ=100·c 比问题代价本身大 3 个数量级会把
// 内层首轮淹死）；真实数据集 J_s′/‖c‖² 量级在 1e2 以上、不触及下限，
// 生产默认配置不受影响
iLQRConfig MakeSyntheticiLQRConfig() {
    iLQRConfig config;
    config.outer_mu_min = 1.0;
    return config;
}

// 从当前路径末端沿 x 轴追加直线路径点（步长 0.05 m，与 A* 点距一致）
void AppendXLine(Path* path, double x_from, double x_to, double theta) {
    const int count =
        static_cast<int>(std::round(std::abs(x_to - x_from) / 0.05));
    for (int i = 1; i <= count; ++i) {
        const double x = x_from + (x_to - x_from) * i / count;
        path->addPoint({x, 0.0, theta});
    }
}

// 构造从原点出发沿 x 轴的直线前进路径
Path BuildStraightPath(double length) {
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&path, 0.0, length, 0.0);
    path.finalize();
    return path;
}

// 构造 前进1.0m → 倒退2.0m 的单次换挡路径（2 个机动段）
Path BuildGearShiftPath() {
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&path, 0.0, 1.0, 0.0);
    AppendXLine(&path, 1.0, -1.0, 0.0);
    path.finalize();
    return path;
}

// 构造 前进1.0m → 倒退0.5m 的短倒退换挡路径（倒退段仅 0.5 m，驻留窗占
// 比过半，阶段二门控重解在该形态下实测不收敛，用于钉住回退诊断语义）
Path BuildShortReversalPath() {
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&path, 0.0, 1.0, 0.0);
    AppendXLine(&path, 1.0, 0.5, 0.0);
    path.finalize();
    return path;
}

// 终点位置误差 (m)：优化路径末点与初始路径末点的欧氏距离
double TerminalPositionError(const Path& optimized, const Path& init) {
    return std::hypot(optimized.back().x - init.back().x,
                      optimized.back().y - init.back().y);
}

// 终点航向误差 (deg)：优化路径末点与初始路径末点的归一化角度差
double TerminalHeadingErrorDeg(const Path& optimized, const Path& init) {
    return std::abs(
               NormalizeAngle(optimized.back().theta - init.back().theta)) *
           180.0 / PI;
}

}  // namespace

// ============================================================
// 测试：失败语义（显式失败、不抛异常、不返回半成品）
// ============================================================

// 正式配置按真实数据回放，直接从交付样本独立复算控制。
TEST(PostProcessoriLQRTest, RealDeliveryRespectsActuatorLimits) {
    nlohmann::json details;
    ASSERT_EQ(DataLoader::LoadJsonFile("data/ilqr_config.json", details),
              LoadResult::SUCCESS);
    for (const auto* file : {"data/rub_park/data1.json", "data/mid_park/data3.json",
                             "data/long_park/data6.json", "data/rub_park/data7.json"}) {
        SCOPED_TRACE(file);
        ::apa::post_processor::OptimizeRequest request;
        ASSERT_EQ(DataLoader::LoadProtoFromJsonFile(file, request), LoadResult::SUCCESS);
        const auto vehicle = VehicleParams::FromProto(request.vehicle());
        const auto grid = GridMap::FromProto(request.environment());
        const ESDFMap map(grid);
        const VehicleFootprintModel footprint(vehicle, 233, 2, 2);
        const PostProcessor processor(vehicle, footprint, map);
        iLQRConfig config;
        LoadiLQRConfigOverrides(details, &config);
        const auto result = processor.optimizeiLQR(
            Path::FromProto(request.initial_path()), config);
        ASSERT_TRUE(result.success) << result.message;
        const auto& trajectory = result.optimized_trajectory;
        ASSERT_GE(trajectory.size(), 3U);
        for (std::size_t i = 0; i < trajectory.size(); ++i) {
            SCOPED_TRACE(i);
            const auto& pt = trajectory[i];
            EXPECT_LE(std::abs(pt.getV()), 1.5);
            EXPECT_LE(std::abs(pt.getA()), 1.0);
            EXPECT_LE(std::abs(pt.getDelta()), vehicle.max_steer_angle);
            EXPECT_LE(std::abs(pt.getDeltaDot()), vehicle.max_steer_rate);
            if (i == 0) {
                continue;
            }
            const auto& prev = trajectory[i - 1];
            const double dt = pt.getT() - prev.getT();
            ASSERT_GT(dt, 0.0);
            ASSERT_LE(dt, config.validation.max_kinematic_dt);
            EXPECT_LE(std::abs(pt.getV() - prev.getV()) / dt, 1.0);
            EXPECT_LE(std::abs(pt.getA() - prev.getA()) / dt, 1.5);
            EXPECT_LE(std::abs(pt.getDelta() - prev.getDelta()) / dt,
                      vehicle.max_steer_rate);
            EXPECT_LE(std::abs(pt.getDeltaDot() - prev.getDeltaDot()) / dt, 1.0);
        }
    }
}

// 独立检查外圆到障碍中心的最小带符号间隙，避免零侵入掩盖余量下降。
static double MinimumCircleGap(const Trajectory& trajectory, const ESDFMap& map,
                               const VehicleFootprintModel& footprint) {
    const auto offsets = vehicle_circle_geometry::ExtractLocalCircleCenters(
        footprint, CircleType::OUTER);
    double gap = std::numeric_limits<double>::infinity();
    for (const auto& point : trajectory.points()) {
        const double c = std::cos(point.theta);
        const double s = std::sin(point.theta);
        for (const auto& offset : offsets) {
            const double x = point.x + c * offset.x() - s * offset.y();
            const double y = point.y + s * offset.x() + c * offset.y();
            gap = std::min(gap, map.getDist(x, y) - footprint.getOuterRadius());
        }
    }
    return gap;
}

// 实际交付时钟上独立积分两类控制的平方，防止单靠贴限来换距离。
static std::array<double, 2> ControlEnergy(const Trajectory& trajectory) {
    std::array<double, 2> result{};
    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        const auto& previous = trajectory[i - 1];
        const auto& point = trajectory[i];
        const double dt = point.getT() - previous.getT();
        const double da = point.getA() - previous.getA();
        const double dw = point.getDeltaDot() - previous.getDeltaDot();
        result[0] += da * da / dt;
        result[1] += dw * dw / dt;
    }
    return result;
}

// 同一物理级别内精修，比较完整样本和对外公布的路径长度。
TEST(PostProcessoriLQRTest, RefinementReducesTravelWithoutDowngrade) {
    nlohmann::json details;
    ASSERT_EQ(DataLoader::LoadJsonFile("data/ilqr_config.json", details),
              LoadResult::SUCCESS);
    iLQRConfig config;
    LoadiLQRConfigOverrides(details, &config);
    ASSERT_FALSE(config.inner_use_virtual_control);
    ASSERT_FALSE(config.dual_candidate_select);
    for (const auto* file : {"data/rub_park/data1.json", "data/mid_park/data3.json",
                             "data/long_park/data6.json", "data/rub_park/data7.json"}) {
        SCOPED_TRACE(file);
        ::apa::post_processor::OptimizeRequest request;
        ASSERT_EQ(DataLoader::LoadProtoFromJsonFile(file, request), LoadResult::SUCCESS);
        const auto vehicle = VehicleParams::FromProto(request.vehicle());
        const ESDFMap map(GridMap::FromProto(request.environment()));
        const VehicleFootprintModel footprint(vehicle, 233, 2, 2);
        const PostProcessor processor(vehicle, footprint, map);
        const auto path = Path::FromProto(request.initial_path());
        const auto base = processor.optimizeiLQR(path, config);
        ASSERT_TRUE(base.success) << base.message;
        auto extra = config;
        extra.dual_candidate_select = true;
        const auto result = processor.optimizeiLQR(path, extra);
        ASSERT_TRUE(result.success) << result.message;
        const auto& refined = result.optimized_trajectory;
        const auto& first = base.optimized_trajectory;
        ASSERT_FALSE(refined.empty());
        const auto before = ControlEnergy(first);
        const auto after = ControlEnergy(refined);
        EXPECT_LT(after[0], before[0]);
        EXPECT_LT(after[1], before[1]);
        EXPECT_EQ(result.output_level, base.output_level);
        EXPECT_LE(result.final_maneuvers, base.final_maneuvers);
        EXPECT_LE(result.final_length + 0.01, base.final_length);
        EXPECT_LE(refined.length() + 0.01, first.length());
        EXPECT_LE(refined.back().getT(), first.back().getT());
        const double near = map.getResolution() / std::sqrt(2.0);
        EXPECT_GE(MinimumCircleGap(refined, map, footprint),
                  std::min(near, MinimumCircleGap(first, map, footprint)));
        EXPECT_LE(TerminalPositionError(result.optimized_path, path), 0.05);
        EXPECT_LE(TerminalHeadingErrorDeg(result.optimized_path, path), 1.5);
        EXPECT_LE(ComputeMaxCollisionDepth(result.optimized_path, map, footprint),
                  1e-9);
    }
}

// 输入、限值和时钟固定，拒绝精修后保留第一遍的所有交付样本。
static void CheckRefinementFallback(const char* file, const nlohmann::json& options) {
    nlohmann::json details;
    ASSERT_EQ(DataLoader::LoadJsonFile("data/ilqr_config.json", details),
              LoadResult::SUCCESS);
    ::apa::post_processor::OptimizeRequest request;
    ASSERT_EQ(DataLoader::LoadProtoFromJsonFile(file, request),
              LoadResult::SUCCESS);
    const auto vehicle = VehicleParams::FromProto(request.vehicle());
    const ESDFMap map(GridMap::FromProto(request.environment()));
    const VehicleFootprintModel footprint(vehicle, 233, 2, 2);
    const PostProcessor processor(vehicle, footprint, map);
    const auto path = Path::FromProto(request.initial_path());
    iLQRConfig config;
    LoadiLQRConfigOverrides(details, &config);
    const auto first = processor.optimizeiLQR(path, config);
    ASSERT_TRUE(first.success);
    details["dual_candidate_select"] = true;
    details["refinement"].update(options);
    LoadiLQRConfigOverrides(details, &config);
    const auto result = processor.optimizeiLQR(path, config);
    ASSERT_TRUE(result.success);
    EXPECT_EQ(result.output_level, first.output_level);
    EXPECT_DOUBLE_EQ(result.final_length, first.final_length);
    ASSERT_EQ(result.optimized_trajectory.size(), first.optimized_trajectory.size());
    for (std::size_t i = 0; i < first.optimized_trajectory.size(); ++i) {
        const auto& a = first.optimized_trajectory[i];
        const auto& b = result.optimized_trajectory[i];
        ASSERT_DOUBLE_EQ(a.x, b.x);
        ASSERT_DOUBLE_EQ(a.y, b.y);
        ASSERT_DOUBLE_EQ(a.theta, b.theta);
        ASSERT_DOUBLE_EQ(a.getT(), b.getT());
        ASSERT_DOUBLE_EQ(a.getV(), b.getV());
        ASSERT_DOUBLE_EQ(a.getA(), b.getA());
        ASSERT_DOUBLE_EQ(a.getDelta(), b.getDelta());
        ASSERT_DOUBLE_EQ(a.getDeltaDot(), b.getDeltaDot());
    }
}

// 零预算跳过额外求解。
TEST(PostProcessoriLQRTest, ZeroRefinementBudgetPreservesFirstPass) {
    CheckRefinementFallback("data/rub_park/data7.json", {{"max_inner_iterations", 0}});
}

// 这个短弦候选通过外圆侵入门，但车身矩形与完整占据格相交。
TEST(PostProcessoriLQRTest, RefinementCannotTradeClearanceForLength) {
    CheckRefinementFallback("data/long_park/data6.json",
                            {{"window_seconds", 2.4}, {"weight_position", 2.0},
                             {"weight_heading", 4.0}, {"margin_cells", 0.0},
                             {"terminal_mu", 1000.0}, {"jerk_scale", 2.0},
                             {"steer_accel_scale", 2.0},
                             {"safety_scale", 1.0}, {"comfort_scale", 1.0}});
}

// 这个候选在原有控制盒内且更短，但转向控制平方积分显著增加。
TEST(PostProcessoriLQRTest, RefinementRejectsExtraSteeringEnergy) {
    CheckRefinementFallback("data/rub_park/data1.json",
                            {{"window_seconds", 4.0}, {"weight_position", 1.0},
                             {"weight_heading", 4.0}, {"terminal_mu", 1000.0},
                             {"jerk_scale", 2.0}, {"steer_accel_scale", 2.0},
                             {"safety_scale", 10.0}, {"comfort_scale", 3.0}});
}

// 车身右上角距格心两轴各四厘米，虽外圆未侵入格心，仍与方格重叠。
TEST(PostProcessoriLQRTest, RefinementChecksWholeCellAtCorner) {
    const VehicleParams car(4.0, 2.0, 2.5, 0.5, 1.0);
    const VehicleFootprintModel footprint(car, 233, 2, 2);
    const GridMap grid(0.1, 101, 101, {-5.0, -5.0}, {{3.0, 1.0}});
    const ESDFMap map(grid);
    const Trajectory overlap({TrajectoryPoint(-0.04, -0.04, 0.0)});
    const Trajectory clear({TrajectoryPoint(-0.2, -0.2, 0.0)});
    ASSERT_GT(MinimumCircleGap(overlap, map, footprint), 0.0);
    EXPECT_FALSE(PreservesClearance(overlap, overlap, car, map, footprint));
    EXPECT_TRUE(PreservesClearance(overlap, clear, car, map, footprint));
}

// 空路径输入必须显式失败，不抛异常、不返回半成品，统计量取空路径口径
// （final_length/final_maneuvers 均为 0，钉住空路径显式守卫）。
TEST(PostProcessoriLQRTest, EmptyPathReturnsFailure) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const Path empty_path;
    const auto result = processor.optimizeiLQR(empty_path, iLQRConfig{});
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.optimized_path.empty());
    EXPECT_TRUE(result.optimized_trajectory.empty());
    EXPECT_FALSE(result.message.empty());
    EXPECT_DOUBLE_EQ(result.final_length, 0.0);
    EXPECT_EQ(result.final_maneuvers, 0);
}

// 退化路径（总长 0.02 m，不足一个重采样间距 0.05 m）无法构建参考——参考
// 构建器抛 std::invalid_argument，编排层必须捕获并转为显式失败，异常不得
// 逃逸到调用方；统计量同样取空路径口径。
TEST(PostProcessoriLQRTest, DegeneratePathReturnsFailure) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    path.addPoint({0.02, 0.0, 0.0});
    path.finalize();
    const auto result = processor.optimizeiLQR(path, iLQRConfig{});
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.optimized_path.empty());
    EXPECT_TRUE(result.optimized_trajectory.empty());
    EXPECT_FALSE(result.message.empty());
    EXPECT_DOUBLE_EQ(result.final_length, 0.0);
    EXPECT_EQ(result.final_maneuvers, 0);
}

// ============================================================
// 测试：iLQR 路径不污染配置、不与 MINCO_THETA_S 路径互相干扰
// ============================================================

// 调用方传入的 iLQRConfig 对象在 optimizeiLQR 后必须保持原值（幅值边界同步
// 只允许发生在编排层局部副本上）。
TEST(PostProcessoriLQRTest, DoesNotMutateiLQRConfig) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    iLQRConfig ilqr_config;
    ilqr_config.reference_v_max = 1.2;
    ilqr_config.cost_v_max = 9.9;  // 故意制造未同步状态
    ilqr_config.outer_mu_min = 1.0;
    ilqr_config.outer_max_outer_iterations = 3;
    ilqr_config.esdf_weight_safe = 250.0;
    ilqr_config.post_kappa_pad = 1.1;
    const auto path = BuildStraightPath(2.0);
    processor.optimizeiLQR(path, ilqr_config);
    EXPECT_DOUBLE_EQ(ilqr_config.reference_v_max, 1.2);
    EXPECT_DOUBLE_EQ(ilqr_config.cost_v_max, 9.9);
    EXPECT_DOUBLE_EQ(ilqr_config.outer_mu_min, 1.0);
    EXPECT_EQ(ilqr_config.outer_max_outer_iterations, 3);
    EXPECT_DOUBLE_EQ(ilqr_config.esdf_weight_safe, 250.0);
    EXPECT_DOUBLE_EQ(ilqr_config.post_kappa_pad, 1.1);
}

// 先跑一次 MINCO_THETA_S 路径，再跑 iLQR 路径，最后再跑一次
// MINCO_THETA_S 路径：两次 MINCO_THETA_S 结果必须完全一致，
// 且 MINCO_THETA_S 配置对象未被触碰。
TEST(PostProcessoriLQRTest, iLQRPathDoesNotInterfereWithMincoThetaSPath) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildStraightPath(2.0);
    const auto before = processor.optimizeMincoThetaS(path, MincoThetaSConfig{});
    ASSERT_TRUE(before.success) << before.message;
    const auto ilqr_result =
        processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
    ASSERT_TRUE(ilqr_result.success) << ilqr_result.message;
    const auto after = processor.optimizeMincoThetaS(path, MincoThetaSConfig{});
    ASSERT_TRUE(after.success) << after.message;
    EXPECT_EQ(before.message, after.message);
    EXPECT_EQ(before.final_maneuvers, after.final_maneuvers);
    EXPECT_DOUBLE_EQ(before.final_length, after.final_length);
}

// ============================================================
// 测试：ilqr_traj 结果轨迹填充
// ============================================================

// 成功路径必须同步填充 ilqr_traj（含驻留与时间戳，逐点携带状态/控制量）；
// 失败路径 ilqr_traj 必须为空。
TEST(PostProcessoriLQRTest, iLQRTrajFilledOnSuccessAndEmptyOnFailure) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildStraightPath(2.0);
    const auto result = processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_FALSE(result.optimized_trajectory.empty());
    for (const auto& pt : result.optimized_trajectory) {
        EXPECT_TRUE(std::isfinite(pt.x));
        EXPECT_TRUE(std::isfinite(pt.y));
        EXPECT_TRUE(std::isfinite(pt.theta));
        EXPECT_TRUE(pt.hasV());
        EXPECT_TRUE(pt.hasDelta());
        EXPECT_TRUE(pt.hasT());
    }
    // 时间戳严格单调（驻留插入只拉伸时间轴）
    for (std::size_t i = 1; i < result.optimized_trajectory.size(); ++i) {
        EXPECT_GT(result.optimized_trajectory[i].getT(),
                  result.optimized_trajectory[i - 1].getT());
    }
    const Path empty_path;
    const auto failed = processor.optimizeiLQR(empty_path, iLQRConfig{});
    EXPECT_FALSE(failed.success);
    EXPECT_TRUE(failed.optimized_trajectory.empty());
}

// ============================================================
// 测试：合成场景端到端
// ============================================================

// 空旷直线场景应收敛：终点双指标达标，轨迹无碰撞、无奇异，时间戳完备。
TEST(PostProcessoriLQRTest, EndToEndStraightLineConverges) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildStraightPath(2.0);
    const auto result = processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.final_maneuvers, 1);
    EXPECT_GT(result.final_length, 0.0);
    EXPECT_GT(result.total_time_ms, 0.0);
    EXPECT_TRUE(IsPathFinite(result.optimized_path));
    EXPECT_LE(TerminalPositionError(result.optimized_path, path), 0.05);
    EXPECT_LE(TerminalHeadingErrorDeg(result.optimized_path, path), 1.5);
    EXPECT_LE(
        ComputeMaxCollisionDepth(result.optimized_path, esdf_map, footprint),
        0.02);
}

// 单次真实换挡场景（前进 1.0 m → 倒退 2.0 m）：阶段二门控重解收敛，
// 接缝零速 + 驻留插入后输出合法轨迹；物理方向段数 1~2（空旷场景允许
// 合法融化冗余换挡，也允许保留换挡），终点双指标与碰撞门达标。
TEST(PostProcessoriLQRTest, EndToEndGearShiftCompletes) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildGearShiftPath();
    const auto result = processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_GE(result.final_maneuvers, 1);
    EXPECT_LE(result.final_maneuvers, 2);
    EXPECT_TRUE(IsPathFinite(result.optimized_path));
    EXPECT_LE(TerminalPositionError(result.optimized_path, path), 0.05);
    EXPECT_LE(TerminalHeadingErrorDeg(result.optimized_path, path), 1.5);
    EXPECT_LE(
        ComputeMaxCollisionDepth(result.optimized_path, esdf_map, footprint),
        0.02);
}

// 短倒退换挡场景（倒退段仅 0.5 m）的阶段二可用性依赖虚拟控制：
// 默认关闭时阶段二门控重解内层未收敛、输出阶段一降级候选；
// 显式开启虚拟控制后阶段二转为收敛、输出完全成功。
TEST(PostProcessoriLQRTest, ShortReversalStageTwoDependsOnVirtualControl) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildShortReversalPath();
    // 默认（虚拟控制关闭）：阶段一降级输出，但仍过碰撞/终点双指标门
    {
        const auto result =
            processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
        ASSERT_TRUE(result.success) << result.message;
        EXPECT_EQ(result.output_level, OutputLevel::kDegraded);
        EXPECT_FALSE(result.optimized_path.empty());
        EXPECT_FALSE(result.optimized_trajectory.empty());
        EXPECT_TRUE(IsPathFinite(result.optimized_path));
        EXPECT_LE(TerminalPositionError(result.optimized_path, path), 0.05);
        EXPECT_LE(TerminalHeadingErrorDeg(result.optimized_path, path), 1.5);
        EXPECT_LE(ComputeMaxCollisionDepth(result.optimized_path, esdf_map,
                                           footprint),
                  0.02);
        EXPECT_GE(result.final_maneuvers, 1);
        EXPECT_LE(result.final_maneuvers, 2);
    }
    // 显式开启虚拟控制：阶段二收敛、完全成功
    {
        auto config = MakeSyntheticiLQRConfig();
        config.inner_use_virtual_control = true;
        const auto result = processor.optimizeiLQR(path, config);
        ASSERT_TRUE(result.success) << result.message;
        EXPECT_EQ(result.message, "iLQR converged") << result.message;
        EXPECT_EQ(result.output_level, OutputLevel::kFullSuccess);
        EXPECT_FALSE(result.optimized_path.empty());
        EXPECT_FALSE(result.optimized_trajectory.empty());
        EXPECT_TRUE(IsPathFinite(result.optimized_path));
        EXPECT_LE(TerminalPositionError(result.optimized_path, path), 0.05);
        EXPECT_LE(TerminalHeadingErrorDeg(result.optimized_path, path), 1.5);
        EXPECT_LE(ComputeMaxCollisionDepth(result.optimized_path, esdf_map,
                                           footprint),
                  0.02);
        EXPECT_GE(result.final_maneuvers, 1);
        EXPECT_LE(result.final_maneuvers, 2);
    }
}

// 双候选择优规则真值表（L7.2）：成功优先 → maneuver 数少优先 → 长度短
// 优先；完全持平保持融化候选（现状语义）。规则必须对 data7 型对照
// （同 maneuver、对照更短）选出关融化候选、对 data3/data1 型对照
// （对照回退）保持融化候选
TEST(PostProcessoriLQRTest, PreferControlCandidateTruthTable) {
    PostProcessorResult melt;
    melt.success = true;
    melt.final_maneuvers = 4;
    melt.final_length = 16.74;
    PostProcessorResult control;
    control.success = true;
    control.final_maneuvers = 4;
    control.final_length = 15.54;
    // 同 maneuver、对照更短 → 选对照（data7 型）
    EXPECT_TRUE(PostProcessor::PreferControlCandidate(melt, control));
    // 对照失败 → 保持融化候选（data3/data1 型）
    control.success = false;
    EXPECT_FALSE(PostProcessor::PreferControlCandidate(melt, control));
    control.success = true;
    // 融化 maneuver 更少 → 保持融化候选（哪怕对照更短）
    melt.final_maneuvers = 3;
    EXPECT_FALSE(PostProcessor::PreferControlCandidate(melt, control));
    // 对照 maneuver 更少 → 选对照
    melt.final_maneuvers = 4;
    control.final_maneuvers = 3;
    control.final_length = 20.0;
    EXPECT_TRUE(PostProcessor::PreferControlCandidate(melt, control));
    control.final_maneuvers = 4;
    control.final_length = 15.54;
    // 融化失败 → 选对照（诊断不更差）
    melt.success = false;
    EXPECT_TRUE(PostProcessor::PreferControlCandidate(melt, control));
    // 完全持平 → 保持融化候选
    melt.success = true;
    control.final_length = melt.final_length;
    EXPECT_FALSE(PostProcessor::PreferControlCandidate(melt, control));
}

// ============================================================
// 测试：PostProcessorResult 重构新字段（Phase 1 双写验证）
// ============================================================

// 成功路径：optimized_trajectory 包含完整运动学量与时间戳
TEST(PostProcessoriLQRTest, OptimizedTrajectoryContainsFullKinematics) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildStraightPath(2.0);
    const auto result = processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_FALSE(result.optimized_trajectory.empty());
    for (const auto& pt : result.optimized_trajectory) {
        EXPECT_TRUE(std::isfinite(pt.x));
        EXPECT_TRUE(std::isfinite(pt.y));
        EXPECT_TRUE(std::isfinite(pt.theta));
        EXPECT_TRUE(pt.hasV());
        EXPECT_TRUE(pt.hasDelta());
        EXPECT_TRUE(pt.hasT());
    }
    // 时间戳严格单调（驻留插入只拉伸时间轴）
    for (std::size_t i = 1; i < result.optimized_trajectory.size(); ++i) {
        EXPECT_GT(result.optimized_trajectory[i].getT(),
                  result.optimized_trajectory[i - 1].getT());
    }
}

// algorithm 字段必须反映实际运行的求解器
TEST(PostProcessoriLQRTest, AlgorithmFieldIsiLQR) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    const auto path = BuildStraightPath(2.0);
    const auto result = processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
    ASSERT_TRUE(result.success);
    EXPECT_EQ(result.algorithm, "ilqr");
}

// output_level 分级语义：成功=2, 降级=1, 失败=0
TEST(PostProcessoriLQRTest, OutputLevelReflectsResultQuality) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel(vehicle_params);
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);
    // 直线场景：阶段二应收敛，输出级别为完全成功
    {
        const auto path = BuildStraightPath(2.0);
        const auto result =
            processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
        ASSERT_TRUE(result.success);
        EXPECT_EQ(result.output_level, OutputLevel::kFullSuccess);
    }
    // 短倒退场景：默认关闭虚拟控制时阶段二不可用、输出阶段一降级候选；
    // 显式开启虚拟控制后阶段二收敛、完全成功
    {
        const auto path = BuildShortReversalPath();
        const auto result =
            processor.optimizeiLQR(path, MakeSyntheticiLQRConfig());
        ASSERT_TRUE(result.success);
        EXPECT_EQ(result.output_level, OutputLevel::kDegraded);
        auto config = MakeSyntheticiLQRConfig();
        config.inner_use_virtual_control = true;
        const auto vc_result = processor.optimizeiLQR(path, config);
        ASSERT_TRUE(vc_result.success);
        EXPECT_EQ(vc_result.output_level, OutputLevel::kFullSuccess);
    }
    // 空路径：直接失败
    {
        const Path empty_path;
        const auto result = processor.optimizeiLQR(empty_path, iLQRConfig{});
        EXPECT_FALSE(result.success);
        EXPECT_EQ(result.output_level, OutputLevel::kFallback);
    }
}

}  // namespace apa_post_processor
