#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "core/NMPC/nmpc_solver.h"
#include "core/post_processor.h"
#include "preprocessing/preprocessing_pipeline.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "util/constants.h"
#include "util/maneuver.h"
#include "util/path.h"
#include "util/position.h"
#include "util/trajectory_point.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

// 公共车辆参数
VehicleParams MakeVehicleParams() {
    return VehicleParams(/*length=*/4.3, /*width=*/1.8, /*wheelbase=*/2.7,
                         /*max_steer_angle=*/0.6, /*rear_overhang=*/0.8,
                         /*max_accel=*/1.0, /*max_decel=*/-1.5,
                         /*max_steer_rate=*/0.4);
}

// 大地图：确保车辆不越界
ESDFMap MakeLargeEmptyEsdfMap() {
    const GridMap grid_map(0.1, 400, 300, Position{-10.0, -10.0}, {});
    return ESDFMap(grid_map);
}

// Footprint 模型：single outer row 简化几何
VehicleFootprintModel MakeFootprintModel() {
    return VehicleFootprintModel(MakeVehicleParams(),
                                 /*heading_sample_num=*/233,
                                 /*inner_row_num=*/2, /*outer_row_num=*/1);
}

// 构造一条长直前进机动段 (0,0,0)->(5,0,0)
Maneuver MakeLongStraightManeuver() {
    std::vector<TrajectoryPoint> points;
    for (double x = 0.0; x <= 5.0 + EPSILON; x += 0.1) {
        points.emplace_back(TrajectoryPoint{std::min(x, 5.0), 0.0, 0.0});
    }
    return Maneuver(std::move(points), Direction::FORWARD);
}

// 由单个 Maneuver 构造 Path
Path MakePathFromManeuver(const Maneuver& maneuver) {
    Path path;
    for (const auto& pp : maneuver.points) {
        path.addPoint(pp);
    }
    path.finalize();
    return path;
}

// 构造一条含真实换挡的往返路径：前进5m -> 后退3m，共2个机动段。
// 预处理管线会在换挡点注入零速转向补丁，用于验证 NMPC 失败回退到预处理轨迹时
// 拓扑清洗仍会正确合并这些补丁段，不让最终机动段数超过输入的2段。
Path MakeSwitchbackPath() {
    Path path;
    for (double x = 0.0; x <= 5.0 + EPSILON; x += 0.1) {
        path.addPoint(Pose(std::min(x, 5.0), 0.0, 0.0));
    }
    for (double x = 5.0; x >= 2.0 - EPSILON; x -= 0.1) {
        path.addPoint(Pose(std::max(x, 2.0), 0.0, 0.0));
    }
    return path;
}

// 派生测试夹具，暴露 protected 静态方法以做白盒测试。
class PostProcessorTestAccess : public PostProcessor {
   public:
    PostProcessorTestAccess(const VehicleParams& vehicle_params,
                            const VehicleFootprintModel& footprint_model,
                            const ESDFMap& esdf_map)
        : PostProcessor(vehicle_params, footprint_model, esdf_map) {}
    static NMPCConfig CallApplyRetryConfig(
        const NMPCConfig& base_config, const AdaptiveRetryConfig& retry_config,
        int retry_idx) {
        return applyRetryConfig(base_config, retry_config, retry_idx);
    }
};

}  // namespace

// ============================================================
// 测试：applyRetrySpacing 正确修改局部副本
// ============================================================

// 第 0 次重试应将 dense_step_dist 乘以第一个乘数，nominal_step_s
// 乘以第一个乘数，并保持静态走廊开关。
TEST(PostProcessorTest, ApplyRetryConfigScalesDenseAndNominal) {
    NMPCConfig base_config;
    base_config.bspline.dense_step_dist = 0.05;
    base_config.resampler.nominal_step_s = 0.15;
    base_config.use_static_corridor = true;
    AdaptiveRetryConfig retry_config;
    retry_config.dense_step_dist_multipliers = {1.0, 1.0};
    retry_config.nominal_step_s_multipliers = {2.0, 3.0};
    retry_config.use_static_corridor_flags = {true, false};

    const auto scaled = PostProcessorTestAccess::CallApplyRetryConfig(
        base_config, retry_config, 0);

    EXPECT_DOUBLE_EQ(scaled.bspline.dense_step_dist, 0.05);
    EXPECT_DOUBLE_EQ(scaled.resampler.nominal_step_s, 0.30);
    EXPECT_TRUE(scaled.use_static_corridor);
    // 原始配置未被修改
    EXPECT_DOUBLE_EQ(base_config.bspline.dense_step_dist, 0.05);
    EXPECT_DOUBLE_EQ(base_config.resampler.nominal_step_s, 0.15);
    EXPECT_TRUE(base_config.use_static_corridor);
}

// 第 1 次重试应使用第二个乘数，并按配置关闭静态走廊。
TEST(PostProcessorTest, ApplyRetryConfigDisablesCorridorOnSecondRetry) {
    NMPCConfig base_config;
    base_config.bspline.dense_step_dist = 0.05;
    base_config.resampler.nominal_step_s = 0.15;
    base_config.use_static_corridor = true;
    AdaptiveRetryConfig retry_config;
    retry_config.dense_step_dist_multipliers = {1.0, 1.0};
    retry_config.nominal_step_s_multipliers = {2.0, 3.0};
    retry_config.use_static_corridor_flags = {true, false};

    const auto scaled = PostProcessorTestAccess::CallApplyRetryConfig(
        base_config, retry_config, 1);

    EXPECT_DOUBLE_EQ(scaled.bspline.dense_step_dist, 0.05);
    EXPECT_DOUBLE_EQ(scaled.resampler.nominal_step_s, 0.45);
    EXPECT_FALSE(scaled.use_static_corridor);
}

// 乘数列表与走廊标志越界时应回退到最后一个值。
TEST(PostProcessorTest, ApplyRetryConfigFallsBackToLastValues) {
    NMPCConfig base_config;
    base_config.bspline.dense_step_dist = 0.05;
    base_config.resampler.nominal_step_s = 0.15;
    base_config.use_static_corridor = true;
    AdaptiveRetryConfig retry_config;
    retry_config.dense_step_dist_multipliers = {1.0};
    retry_config.nominal_step_s_multipliers = {2.0};
    retry_config.use_static_corridor_flags = {true};

    const auto scaled = PostProcessorTestAccess::CallApplyRetryConfig(
        base_config, retry_config, 2);

    EXPECT_DOUBLE_EQ(scaled.bspline.dense_step_dist, 0.05);
    EXPECT_DOUBLE_EQ(scaled.resampler.nominal_step_s, 0.30);
    EXPECT_TRUE(scaled.use_static_corridor);
}

// ============================================================
// 测试：optimize 不泄漏配置修改
// ============================================================

// 禁用求解器时，参考必须独立通过复演，且调用配置保持不变。
TEST(PostProcessorTest, DoesNotLeakConfigAfterRetry) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);

    NMPCConfig nmpc_config;
    nmpc_config.max_iter = 0;  // 强制 NMPC 在 validateProblem 阶段失败
    nmpc_config.use_static_corridor = false;
    const double original_dense = nmpc_config.bspline.dense_step_dist;
    const double original_nominal = nmpc_config.resampler.nominal_step_s;

    AdaptiveRetryConfig retry_config;
    retry_config.max_retries = 2;
    retry_config.dense_step_dist_multipliers = {2.0, 3.0};
    retry_config.nominal_step_s_multipliers = {1.0, 1.5};

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto result = processor.optimize(path, nmpc_config, retry_config);

    // 输入配置对象必须保持原值
    EXPECT_DOUBLE_EQ(nmpc_config.bspline.dense_step_dist, original_dense);
    EXPECT_DOUBLE_EQ(nmpc_config.resampler.nominal_step_s, original_nominal);
    EXPECT_FALSE(result.used_retry);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.output_level, OutputLevel::kFallback);
    EXPECT_TRUE(result.optimized_path.empty());
    EXPECT_TRUE(result.optimized_trajectory.empty());
    EXPECT_FALSE(result.nmpc_report.at("reference").at("passed"));
    const auto& report = result.nmpc_report.at("sqp");
    EXPECT_EQ(report.at("candidate"), "none");
    EXPECT_EQ(report.at("stop"), "invalid_input");
    EXPECT_TRUE(report.at("iterations").empty());
}

// 缺少有效控制复演的往返路径不能作为回退交付。
TEST(PostProcessorTest, RejectsUnverifiedSwitchbackFallback) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);

    NMPCConfig nmpc_config;
    nmpc_config.max_iter =
        0;  // 强制 NMPC 在 validateProblem 阶段失败，触发 fallback
    nmpc_config.use_static_corridor = false;

    const auto path = MakeSwitchbackPath();
    const auto result = processor.optimize(path, nmpc_config);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.output_level, OutputLevel::kFallback);
    EXPECT_TRUE(result.optimized_trajectory.empty());
    EXPECT_EQ(result.final_length, 0);
    EXPECT_EQ(result.final_maneuvers, 0);
    const auto& report = result.nmpc_report.at("sqp");
    EXPECT_EQ(report.at("candidate"), "none");
    EXPECT_EQ(report.at("stop"), "invalid_input");
    EXPECT_TRUE(report.at("iterations").empty());
}

// ============================================================
// 测试：正常路径下的端到端链路
// ============================================================

// 默认参数在长直空旷场景应成功产出非空路径。
TEST(PostProcessorTest, EndToEndSingleManeuverConverges) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(vehicle_params, footprint, esdf_map);

    NMPCConfig nmpc_config;
    nmpc_config.max_iter = 50;
    nmpc_config.use_static_corridor = false;  // 空地图无梯度，关闭走廊

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto result = processor.optimize(path, nmpc_config);

    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.optimized_path.empty());
    EXPECT_GT(result.final_length, 0.0);
    EXPECT_GT(result.total_time_ms, 0.0);
    const auto& report = result.nmpc_report.at("sqp");
    ASSERT_FALSE(report.at("iterations").empty());
    const auto& step = report.at("iterations").back();
    EXPECT_EQ(step.at("qp").at("raw"), 0);
    EXPECT_TRUE(step.at("after").contains("corridor_violation_m"));
    EXPECT_TRUE(result.nmpc_report.at("clearance").at("sampled"));
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 起点固定在占据格内，强制求解器无输出也不能发布失败的参考。
TEST(PostProcessorTest, CollisionCannotBePublishedAsGeometryFallback) {
    const auto vehicle = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const ESDFMap field(GridMap(0.1, 400, 200, Position{-10, -10}, {{0, 0}}));
    const PostProcessor processor(vehicle, footprint, field);
    NMPCConfig config;
    config.max_iter = 0;
    const auto result = processor.optimize(
        MakePathFromManeuver(MakeLongStraightManeuver()), config);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.output_level, OutputLevel::kFallback);
    EXPECT_TRUE(result.optimized_path.empty());
    EXPECT_TRUE(result.optimized_trajectory.empty());
    EXPECT_FALSE(result.nmpc_report.at("passed"));
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 两段往返不能仅因试算预算不足便丢弃后退段。
// 试算预算不足时必须恢复原始网格，发布真实复演通过的控制。
TEST(PostProcessorTest, PhaseBudgetRestoresOriginalGrid) {
    const auto car = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto map = MakeLargeEmptyEsdfMap();
    const PostProcessor processor(car, footprint, map);
    NMPCConfig config;
    config.max_iter = 12;
    config.phases.enabled = true;
    config.phases.iterations = 7;
    config.phases.rounds = 2;
    const auto input = MakeSwitchbackPath();
    auto result = processor.optimize(input, config);
    ASSERT_TRUE(result.nmpc_report.contains("phases"));
    const auto& trace = result.nmpc_report.at("phases");
    EXPECT_TRUE(trace.at("restored"));
    EXPECT_EQ(trace.at("reason"), "iteration budget");
    EXPECT_TRUE(trace.at("rounds").empty());
    config.phases.enabled = false;
    const auto original = processor.optimize(input, config);
    EXPECT_EQ(result.success, original.success);
    EXPECT_EQ(result.final_maneuvers, original.final_maneuvers);
    EXPECT_EQ(result.nmpc_report.at("sqp"), original.nmpc_report.at("sqp"));
}
}  // namespace apa_post_processor
