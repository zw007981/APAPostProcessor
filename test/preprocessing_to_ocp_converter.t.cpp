#include "core/NMPC/preprocessing_to_ocp_converter.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "../src/core/NMPC/bicycle_model_jerk.h"
#include "core/NMPC/nmpc_solver.h"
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

// 公共车辆参数：与预处理管线测试保持一致。
VehicleParams MakeVehicleParams() {
    return VehicleParams(/*length=*/4.3, /*width=*/1.8, /*wheelbase=*/2.7,
                         /*max_steer_angle=*/0.6, /*rear_overhang=*/0.8,
                         /*max_accel=*/1.0, /*max_decel=*/-1.5,
                         /*max_steer_rate=*/0.4);
}

// 大地图：范围足够大，确保车辆在任何位姿下都不会越界。
ESDFMap MakeLargeEmptyEsdfMap() {
    const GridMap grid_map(0.1, 400, 300, Position{-10.0, -10.0}, {});
    return ESDFMap(grid_map);
}

// 含障碍物的地图：在 (3.0, -2.0) 附近有一堵水平墙，与
// preprocessing_pipeline.t.cpp 中的 MakeObstacleEsdfMap 保持一致。
ESDFMap MakeObstacleEsdfMap() {
    std::vector<Position> cells;
    for (int i = -8; i <= 8; ++i) {
        cells.emplace_back(Position{static_cast<double>(i) * 0.3, -2.0});
    }
    const GridMap grid_map(0.1, 300, 250, Position{-5.0, -10.0}, cells);
    return ESDFMap(grid_map);
}

// Footprint 模型：single outer row 简化几何。
VehicleFootprintModel MakeFootprintModel() {
    return VehicleFootprintModel(MakeVehicleParams(),
                                 /*heading_sample_num=*/233,
                                 /*inner_row_num=*/2, /*outer_row_num=*/1);
}

// 默认管线配置（关闭静态走廊，避免空旷地图零梯度导致走廊构建失败）
PreprocessingPipelineConfig MakePipelineConfig() {
    PreprocessingPipelineConfig config;
    config.use_static_corridor = false;
    return config;
}

// 启用静态走廊的配置，需配合含障碍物地图使用
PreprocessingPipelineConfig MakePipelineConfigWithCorridor() {
    PreprocessingPipelineConfig config;
    config.use_static_corridor = true;
    return config;
}

// 构造一条长直前进机动段 (0,0,0)->(5,0,0)
Maneuver MakeLongStraightManeuver() {
    std::vector<TrajectoryPoint> points;
    for (double x = 0.0; x <= 5.0 + EPSILON; x += 0.1) {
        points.emplace_back(TrajectoryPoint{std::min(x, 5.0), 0.0, 0.0});
    }
    return Maneuver(std::move(points), Direction::FORWARD);
}

// 构造一条倒退机动段：从 (5,0,PI) 回到 (0,0,PI)
Maneuver MakeLongStraightBackwardManeuver() {
    std::vector<TrajectoryPoint> points;
    for (double x = 5.0; x >= -EPSILON; x -= 0.1) {
        points.emplace_back(TrajectoryPoint{std::max(x, 0.0), 0.0, PI});
    }
    return Maneuver(std::move(points), Direction::BACKWARD);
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

// 构造所有机动段均为 PIVOT/UNKNOWN 的 Path，用于测试 inferVSign 的 fallback。
Path MakePivotOnlyPath() {
    std::vector<TrajectoryPoint> points;
    for (int i = 0; i <= 10; ++i) {
        const double theta = static_cast<double>(i) * 0.1;
        TrajectoryPoint pt(0.0, 0.0, theta);
        pt.setV(0.0);
        pt.setA(0.0);
        pt.setDelta(0.0);
        pt.setDeltaDot(0.0);
        points.emplace_back(pt);
    }
    Maneuver maneuver(std::move(points), Direction::PIVOT);
    Path path;
    for (const auto& pt : maneuver.points) {
        path.addPoint(pt);
    }
    path.finalize();
    return path;
}

// 由两个 Maneuver 拼接成 Path（前进+倒退）
Path MakeTwoManeuverPath(const Maneuver& m1, const Maneuver& m2) {
    Path path;
    for (const auto& pp : m1.points) {
        path.addPoint(pp);
    }
    for (const auto& pp : m2.points) {
        path.addPoint(pp);
    }
    path.finalize();
    return path;
}

// 直接按 Maneuver 方向拼接成 Path，保留上游标注的 FORWARD/BACKWARD 方向，
// 避免 Path::addPoint 在 synthetic 路径上把倒退段误判为 FORWARD/PIVOT。
Path MakeSwitchbackPathFromManeuvers(const Maneuver& forward,
                                     const Maneuver& backward) {
    Path path;
    auto& maneuvers = path.getManeuvers();
    maneuvers.push_back(forward);
    maneuvers.push_back(backward);
    path.finalize();
    return path;
}

// 派生测试夹具，暴露 protected static 方法 inferVSign 以做白盒测试。
class PreprocessingToOcpConverterTestAccess
    : public PreprocessingToOcpConverter {
   public:
    PreprocessingToOcpConverterTestAccess(const VehicleParams& vehicle_params,
                                          const PathToOcpConfig& config)
        : PreprocessingToOcpConverter(vehicle_params, config) {}
    static double CallInferVSign(const Path& original_path,
                                 const std::vector<TrajectoryPoint>& z_ref) {
        return InferVSign(original_path, z_ref);
    }
};

}  // namespace

// ============================================================
// 测试：转换器基础行为
// ============================================================

// 构造器应拒绝非法车辆参数与非正配置项，避免后续 OCP 装配出现无意义边界。
TEST(PreprocessingToOcpConverterTest, ThrowsOnInvalidVehicleParams) {
    auto bad_vehicle_params = MakeVehicleParams();
    bad_vehicle_params.wheelbase = 0.0;
    EXPECT_THROW((PreprocessingToOcpConverter(bad_vehicle_params)),
                 std::invalid_argument);

    auto bad_steer_params = MakeVehicleParams();
    bad_steer_params.max_steer_angle = -0.1;
    EXPECT_THROW((PreprocessingToOcpConverter(bad_steer_params)),
                 std::invalid_argument);
}

TEST(PreprocessingToOcpConverterTest, ThrowsOnInvalidConfig) {
    const auto vehicle_params = MakeVehicleParams();
    PathToOcpConfig config;
    config.dt = 0.0;
    EXPECT_THROW((PreprocessingToOcpConverter(vehicle_params, config)),
                 std::invalid_argument);

    PathToOcpConfig config2;
    config2.max_speed = -1.0;
    EXPECT_THROW((PreprocessingToOcpConverter(vehicle_params, config2)),
                 std::invalid_argument);

    PathToOcpConfig config3;
    config3.boundary_velocity_slack = -0.01;
    EXPECT_THROW((PreprocessingToOcpConverter(vehicle_params, config3)),
                 std::invalid_argument);
}

// 转换失败预处理结果应抛异常，避免用无效数据构建 OCP。
TEST(PreprocessingToOcpConverterTest, ThrowsOnFailedPipeResult) {
    const auto vehicle_params = MakeVehicleParams();
    const PreprocessingToOcpConverter converter(vehicle_params);
    Path path;
    path.addPoint(Pose(0.0, 0.0, 0.0));
    path.addPoint(Pose(1.0, 0.0, 0.0));
    path.finalize();
    PreprocessingPipelineResult failed_result;
    failed_result.success = false;
    EXPECT_THROW(converter.convert(path, failed_result), std::invalid_argument);
}

// z_ref 点数不足时应抛异常。
TEST(PreprocessingToOcpConverterTest, ThrowsOnTooFewZRefPoints) {
    const auto vehicle_params = MakeVehicleParams();
    const PreprocessingToOcpConverter converter(vehicle_params);
    Path path;
    path.addPoint(Pose(0.0, 0.0, 0.0));
    path.addPoint(Pose(1.0, 0.0, 0.0));
    path.finalize();
    PreprocessingPipelineResult result;
    result.success = true;
    result.z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.0});
    result.z_ref.back().setV(0.0);
    result.z_ref.back().setA(0.0);
    result.z_ref.back().setDelta(0.0);
    result.z_ref.back().setDeltaDot(0.0);
    EXPECT_THROW(converter.convert(path, result), std::invalid_argument);
}

// delta_t 长度与 z_ref 不匹配时应抛异常。
TEST(PreprocessingToOcpConverterTest, ThrowsOnMismatchedDeltaT) {
    const auto vehicle_params = MakeVehicleParams();
    const PreprocessingToOcpConverter converter(vehicle_params);
    Path path;
    path.addPoint(Pose(0.0, 0.0, 0.0));
    path.addPoint(Pose(1.0, 0.0, 0.0));
    path.finalize();
    PreprocessingPipelineResult result;
    result.success = true;
    result.z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.0});
    result.z_ref.push_back(TrajectoryPoint{1.0, 0.0, 0.0});
    for (auto& pt : result.z_ref) {
        pt.setV(0.0);
        pt.setA(0.0);
        pt.setDelta(0.0);
        pt.setDeltaDot(0.0);
    }
    result.delta_t = {0.1, 0.1};  // 应为 1 个
    EXPECT_THROW(converter.convert(path, result), std::invalid_argument);
}

// z_ref 点缺少状态/控制量时应抛异常。
TEST(PreprocessingToOcpConverterTest, ThrowsOnMissingStateControl) {
    const auto vehicle_params = MakeVehicleParams();
    const PreprocessingToOcpConverter converter(vehicle_params);
    Path path;
    path.addPoint(Pose(0.0, 0.0, 0.0));
    path.addPoint(Pose(1.0, 0.0, 0.0));
    path.finalize();
    PreprocessingPipelineResult result;
    result.success = true;
    result.z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.0});
    result.z_ref.push_back(TrajectoryPoint{1.0, 0.0, 0.0});
    result.delta_t = {0.1};
    EXPECT_THROW(converter.convert(path, result), std::invalid_argument);
}

// ============================================================
// 测试：速度方向符号推断
// ============================================================

// z_ref 中存在非零速度时应优先以 z_ref 的符号为准，即使原始 Path 标注为前进。
// 这里不经过 pipeline，而是直接构造一个 FORWARD Path 与速度为负的人工 z_ref，
// 以排除 pipeline 自身速度规划对符号的干扰。
TEST(PreprocessingToOcpConverterTest, InfersVSignFromZRef) {
    const auto path =
        MakePathFromManeuver(MakeLongStraightManeuver());  // FORWARD
    std::vector<TrajectoryPoint> z_ref;
    z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.0});
    z_ref.back().setV(-0.5);  // 与 Path 方向相反
    z_ref.back().setA(0.0);
    z_ref.back().setDelta(0.0);
    z_ref.back().setDeltaDot(0.0);
    z_ref.push_back(TrajectoryPoint{1.0, 0.0, 0.0});
    z_ref.back().setV(-0.5);
    z_ref.back().setA(0.0);
    z_ref.back().setDelta(0.0);
    z_ref.back().setDeltaDot(0.0);

    const double v_sign =
        PreprocessingToOcpConverterTestAccess::CallInferVSign(path, z_ref);
    EXPECT_LT(v_sign, 0.0)
        << "z_ref backward speed should dominate over Path FORWARD label";
}

// 原始 Path 第一个非 PIVOT/UNKNOWN 机动段为 BACKWARD 时应返回 -1.0。
// 注意：Path::addPoint 根据位移在航向上的投影推断方向，因此真正的 BACKWARD 需要
// theta 与位移方向相反（theta=0 但 x 递减）。
TEST(PreprocessingToOcpConverterTest, InfersVSignFromPathBackward) {
    Path path;
    for (double x = 0.0; x >= -5.0 - EPSILON; x -= 0.1) {
        path.addPoint(Pose(x, 0.0, 0.0));
    }
    path.finalize();
    ASSERT_FALSE(path.getManeuvers().empty());
    ASSERT_EQ(path.getManeuvers().front().direction, Direction::BACKWARD);

    PreprocessingPipelineResult result;
    result.success = true;
    result.z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.0});
    result.z_ref.back().setV(0.0);
    result.z_ref.back().setA(0.0);
    result.z_ref.back().setDelta(0.0);
    result.z_ref.back().setDeltaDot(0.0);
    result.z_ref.push_back(TrajectoryPoint{-1.0, 0.0, 0.0});
    result.z_ref.back().setV(0.0);
    result.z_ref.back().setA(0.0);
    result.z_ref.back().setDelta(0.0);
    result.z_ref.back().setDeltaDot(0.0);
    result.delta_t = {0.1};

    const double v_sign = PreprocessingToOcpConverterTestAccess::CallInferVSign(
        path, result.z_ref);
    EXPECT_DOUBLE_EQ(v_sign, -1.0);
}

// z_ref 全零速度且 Path 全为 PIVOT/UNKNOWN 时应兜底为前进。
TEST(PreprocessingToOcpConverterTest, InfersVSignDefaultsToForward) {
    const auto path = MakePivotOnlyPath();
    PreprocessingPipelineResult result;
    result.success = true;
    result.z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.0});
    result.z_ref.back().setV(0.0);
    result.z_ref.back().setA(0.0);
    result.z_ref.back().setDelta(0.0);
    result.z_ref.back().setDeltaDot(0.0);
    result.z_ref.push_back(TrajectoryPoint{0.0, 0.0, 0.1});
    result.z_ref.back().setV(0.0);
    result.z_ref.back().setA(0.0);
    result.z_ref.back().setDelta(0.0);
    result.z_ref.back().setDeltaDot(0.0);
    result.delta_t = {0.1};

    const double v_sign = PreprocessingToOcpConverterTestAccess::CallInferVSign(
        path, result.z_ref);
    EXPECT_DOUBLE_EQ(v_sign, 1.0);
}

// ============================================================
// 测试：非均匀 delta_t 与初始猜测映射
// ============================================================

// 验证转换器正确把管线 delta_t 映射到 StageSegment::dt_array，
// 且初始猜测状态/控制量与 z_ref 一一对应。
TEST(PreprocessingToOcpConverterTest, MapsDtArrayAndInitialGuess) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfig(), vehicle_params,
                                         footprint, esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;
    ASSERT_GE(pipe_result.z_ref.size(), 2U);

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    ASSERT_EQ(conv.ocp.segments().size(), 1U);
    const auto& segment = conv.ocp.segments().front();
    EXPECT_FALSE(segment.dt_array.empty());
    EXPECT_EQ(segment.dt, 0.0);
    EXPECT_EQ(segment.dt_array.size(), pipe_result.delta_t.size());
    for (std::size_t i = 0; i < pipe_result.delta_t.size(); ++i) {
        EXPECT_DOUBLE_EQ(segment.dt_array[i], pipe_result.delta_t[i]);
    }
    EXPECT_EQ(segment.N, static_cast<int>(pipe_result.delta_t.size()));

    ASSERT_EQ(conv.init_guess.x.size(), pipe_result.z_ref.size());
    ASSERT_EQ(conv.init_guess.u.size(), pipe_result.delta_t.size());
    for (std::size_t i = 0; i < pipe_result.z_ref.size(); ++i) {
        const auto& pt = pipe_result.z_ref[i];
        const auto& x = conv.init_guess.x[i];
        EXPECT_DOUBLE_EQ(x(0), pt.x);
        EXPECT_DOUBLE_EQ(x(1), pt.y);
        EXPECT_DOUBLE_EQ(x(2), pt.theta);
        EXPECT_DOUBLE_EQ(x(3), pt.getV());
        EXPECT_DOUBLE_EQ(x(4), pt.getDelta());
        // 速度QP容差可能使参考稍越界，装配应严格裁到车辆能力。
        EXPECT_DOUBLE_EQ(x(5), std::clamp(pt.getA(), vehicle_params.max_decel,
                                          vehicle_params.max_accel));
        EXPECT_DOUBLE_EQ(x(6), pt.getDeltaDot());
    }
    for (std::size_t i = 0; i < pipe_result.delta_t.size(); ++i) {
        const auto& left = conv.init_guess.x[i];
        const auto& right = conv.init_guess.x[i + 1];
        const auto& u = conv.init_guess.u[i];
        const double h = pipe_result.delta_t[i];
        EXPECT_DOUBLE_EQ(u(0), (right(5) - left(5)) / h);
        EXPECT_DOUBLE_EQ(u(1), (right(6) - left(6)) / h);
    }
}

// 验证 stage_params 中参考航向与 z_ref 一致。
TEST(PreprocessingToOcpConverterTest, FillsStageParamsWithThetaRef) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfig(), vehicle_params,
                                         footprint, esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    const auto& segment = conv.ocp.segments().front();
    ASSERT_EQ(segment.stage_params.size(), pipe_result.delta_t.size());
    for (std::size_t i = 0; i < segment.stage_params.size(); ++i) {
        EXPECT_DOUBLE_EQ(segment.stage_params[i].p(0), static_cast<double>(i));
        EXPECT_DOUBLE_EQ(segment.stage_params[i].p(1),
                         pipe_result.z_ref[i].theta);
    }
}

// 构造一条速度符号为“前进-后退-前进”的人工 z_ref，验证转换器按 v 符号切分为多段
// OCP。
TEST(PreprocessingToOcpConverterTest, SplitsIntoMultipleSegmentsByVSign) {
    const auto vehicle_params = MakeVehicleParams();
    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());

    PreprocessingPipelineResult result;
    result.success = true;
    // 7 个点，速度符号：+ + - - + +，共 3 段。
    // 在符号翻转处插入 v=0 的换挡补丁点，使其成为相邻段共享的端点，
    // 避免共享状态的初始速度违反下一段的 box bound。
    const std::vector<double> velocities = {0.5, 0.0, -0.3, -0.3,
                                            0.0, 0.4, 0.4};
    for (std::size_t i = 0; i < velocities.size(); ++i) {
        TrajectoryPoint pt(static_cast<double>(i), 0.0, 0.0);
        pt.setV(velocities[i]);
        pt.setA(0.0);
        pt.setDelta(0.0);
        pt.setDeltaDot(0.0);
        result.z_ref.push_back(pt);
    }
    result.delta_t = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};

    const auto conv = converter.convert(path, result);
    const auto& segments = conv.ocp.segments();
    ASSERT_EQ(segments.size(), 3U);
    EXPECT_DOUBLE_EQ(segments[0].v_sign, 1.0);
    EXPECT_DOUBLE_EQ(segments[1].v_sign, -1.0);
    EXPECT_DOUBLE_EQ(segments[2].v_sign, 1.0);
    EXPECT_EQ(segments[0].N, 1);
    EXPECT_EQ(segments[1].N, 3);
    EXPECT_EQ(segments[2].N, 2);
    EXPECT_EQ(segments[0].dt_array.size(), 1U);
    EXPECT_EQ(segments[1].dt_array.size(), 3U);
    EXPECT_EQ(segments[2].dt_array.size(), 2U);
    EXPECT_EQ(conv.init_guess.x.size(), result.z_ref.size());
    EXPECT_EQ(conv.init_guess.u.size(), result.delta_t.size());
}

// ============================================================
// 测试：静态走廊系数截断
// ============================================================

// StaticCorridorBuilder 为每个 z_ref 点（含末端）生成约束，而 OCP 只需要前 N
// 步的约束，因此转换器应截断最后一个点对应的约束行。
TEST(PreprocessingToOcpConverterTest, TruncatesStaticCorridorToTotalSteps) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeObstacleEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfigWithCorridor(),
                                         vehicle_params, footprint, esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;
    ASSERT_GT(pipe_result.c_matrix.rows(), 0);

    const int n_points = static_cast<int>(pipe_result.z_ref.size());
    const int n_steps = n_points - 1;
    const int constraints_per_point = pipe_result.c_matrix.rows() / n_points;
    ASSERT_GT(constraints_per_point, 0);

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    EXPECT_EQ(conv.static_corridor_C.rows(), constraints_per_point * n_steps);
    EXPECT_EQ(conv.static_corridor_d.size(), constraints_per_point * n_steps);
    // 截断后的 C/d 应是原矩阵的前若干行；状态增广
    // 后 TruncateCorridor 会把列数从 5 补齐到 7（新增 a、
    // ddelta 两列全零系数，走廊约束与之无关，见 TruncateCorridor 实现注释），
    // 因此这里只比较原始 5 列，新增列已由 padding 语义保证为 0，无需重复验证。
    const int src_cols = static_cast<int>(pipe_result.c_matrix.cols());
    for (int i = 0; i < conv.static_corridor_C.rows(); ++i) {
        EXPECT_TRUE(conv.static_corridor_C.row(i).leftCols(src_cols).isApprox(
            pipe_result.c_matrix.row(i)));
        EXPECT_DOUBLE_EQ(conv.static_corridor_d(i), pipe_result.d_vector(i));
    }
}

// 关闭静态走廊时截断结果应为空。
TEST(PreprocessingToOcpConverterTest, EmptyCorridorWhenDisabled) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    auto config = MakePipelineConfig();
    config.use_static_corridor = false;
    const PreprocessingPipeline pipeline(config, vehicle_params, footprint,
                                         esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;
    EXPECT_EQ(pipe_result.c_matrix.rows(), 0);

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    EXPECT_EQ(conv.static_corridor_C.rows(), 0);
    EXPECT_EQ(conv.static_corridor_d.size(), 0);
}

// ============================================================
// 测试：端到端接入 NmpcSolver
// ============================================================

// 单机动段场景：pipeline -> converter -> NmpcSolver
// 完整链路不崩溃，产出非空轨迹。
TEST(PreprocessingToOcpConverterTest, EndToEndSingleManeuver) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfig(), vehicle_params,
                                         footprint, esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    NMPCConfig nmpc_config;
    nmpc_config.max_iter = 50;
    nmpc_config.static_corridor_C = conv.static_corridor_C;
    nmpc_config.static_corridor_d = conv.static_corridor_d;
    const NmpcSolver solver(vehicle_params, footprint, nmpc_config);
    const auto nmpc_result =
        solver.optimize(conv.ocp, conv.init_guess, esdf_map);

    EXPECT_FALSE(nmpc_result.trajectory.x.empty())
        << "NMPC should produce non-empty trajectory on valid warm start";
    EXPECT_GT(nmpc_result.solve_time_ms, 0.0);
}

// ============================================================
// 测试：预处理失败时整体判定失败（模拟 main.cpp 四态中的第一态）
// ============================================================

// 当 PreprocessingPipelineResult.success == false 时，业务层不应再调用
// converter 或 NmpcSolver，直接判定整体失败并携带状态消息。
TEST(PreprocessingToOcpConverterTest, MarksFailureOnPreprocessingFailure) {
    const auto vehicle_params = MakeVehicleParams();
    const PreprocessingToOcpConverter converter(vehicle_params);
    Path path;
    path.addPoint(Pose(0.0, 0.0, 0.0));
    path.addPoint(Pose(1.0, 0.0, 0.0));
    path.finalize();
    PreprocessingPipelineResult failed_result;
    failed_result.success = false;
    failed_result.status_msg = "deliberate failure";

    // 模拟 main.cpp 的前置判定：预处理失败直接抛异常/标记失败，不进入 NMPC。
    EXPECT_THROW(converter.convert(path, failed_result), std::invalid_argument);

    // 业务层状态机应落在"整体失败"分支。
    bool business_success = false;
    std::string message;
    if (!failed_result.success) {
        business_success = false;
        message = "Preprocessing pipeline failed: " + failed_result.status_msg;
    }
    EXPECT_FALSE(business_success);
    EXPECT_NE(message.find("Preprocessing pipeline failed"), std::string::npos);
}

// ============================================================
// 测试：NMPC 状态机（未收敛返回最新迭代 / 完全失败回退）
// ============================================================

// 通过设置 max_iter=1 让 NmpcSolver 只迭代一次即耗尽预算，验证业务层正确识别
// "reached max_iter without full convergence, returning last iterate"状态：
// 返回的 trajectory.x 非空，但 converged == false。
TEST(PreprocessingToOcpConverterTest, ReturnsLastIterateOnMaxIterExhaustion) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfig(), vehicle_params,
                                         footprint, esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    NMPCConfig nmpc_config;
    nmpc_config.max_iter = 1;  // 强制未收敛但返回最后一次迭代
    nmpc_config.static_corridor_C = conv.static_corridor_C;
    nmpc_config.static_corridor_d = conv.static_corridor_d;
    const NmpcSolver solver(vehicle_params, footprint, nmpc_config);
    const auto nmpc_result =
        solver.optimize(conv.ocp, conv.init_guess, esdf_map);

    EXPECT_FALSE(nmpc_result.trajectory.x.empty())
        << "NMPC should return last iterate even if max_iter exhausted";
    EXPECT_FALSE(nmpc_result.converged)
        << "Single iteration should not satisfy convergence criteria";
}

// 通过设置 max_iter=0 让 NmpcSolver 在 validateProblem 阶段即失败，
// 非空参考仍可供诊断，空求解输出不可伪装成时间轨迹。
TEST(PreprocessingToOcpConverterTest, KeepsReferenceSeparateFromEmptySolverOutput) {
    const auto vehicle_params = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto esdf_map = MakeLargeEmptyEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfig(), vehicle_params,
                                         footprint, esdf_map);

    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto pipe_result = pipeline.run(path);
    ASSERT_TRUE(pipe_result.success) << pipe_result.status_msg;

    const PreprocessingToOcpConverter converter(vehicle_params);
    const auto conv = converter.convert(path, pipe_result);

    NMPCConfig nmpc_config;
    nmpc_config.max_iter = 0;  // 强制 validateProblem 失败
    nmpc_config.static_corridor_C = conv.static_corridor_C;
    nmpc_config.static_corridor_d = conv.static_corridor_d;
    const NmpcSolver solver(vehicle_params, footprint, nmpc_config);
    const auto nmpc_result =
        solver.optimize(conv.ocp, conv.init_guess, esdf_map);

    ASSERT_TRUE(nmpc_result.trajectory.x.empty())
        << "max_iter=0 should produce empty trajectory";

    EXPECT_TRUE(nmpc_result.trajectory.u.empty());
    EXPECT_EQ(nmpc_result.report.accepted, 0);
    EXPECT_EQ(nmpc_result.report.reason, stc_SQP::StopReason::INVALID_INPUT);
    EXPECT_EQ(conv.init_guess.x.size(), pipe_result.z_ref.size());
}

// 相邻状态的加速度和转速被裁至同一限值。
// 触发原因：从裁剪前的状态差分会产生虚假控制。
// 预期行为：装配控制为零，非法步长或状态抛出异常。
TEST(PreprocessingToOcpConverterTest,
     DifferencesUseBoundedStatesAndFiniteGrid) {
    const PreprocessingToOcpConverter converter(MakeVehicleParams());
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    PreprocessingPipelineResult input;
    input.success = true;
    // 保留独立停车末点，差分测试取两个内部节点。
    input.z_ref.resize(4);
    input.delta_t = {0.1, 0.2, 0.3};
    for (int i = 0; i < 3; ++i) {
        auto& point = input.z_ref[i];
        point.x = i;
        point.setV(0.2);
        point.setDelta(0.0);
        point.setA(i == 0 ? 0.0 : i + 2.0);
        point.setDeltaDot(i == 0 ? 0.0 : i + 1.0);
    }
    input.z_ref.back() = input.z_ref.front();
    input.z_ref.back().x = 3.0;
    input.z_ref.back().setV(0.0);
    const auto assembled = converter.convert(path, input);
    ASSERT_EQ(assembled.init_guess.u.size(), 3U);
    EXPECT_DOUBLE_EQ(assembled.init_guess.u[1].norm(), 0.0);
    for (double dt : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                      std::numeric_limits<double>::quiet_NaN()}) {
        input.delta_t[1] = dt;
        EXPECT_THROW(converter.convert(path, input), std::invalid_argument);
    }
    input.delta_t[1] = 0.1;
    input.z_ref.back().theta = std::numeric_limits<double>::infinity();
    EXPECT_THROW(converter.convert(path, input), std::invalid_argument);
}

// 低于速度推断阈值的两段在停车后换向。
// 触发原因：仅依靠速度会合并方向相反的运动。
// 预期行为：按标签切段，停车归前段，拒绝缺失的标签。
TEST(PreprocessingToOcpConverterTest, MapsIntervalsAcrossStops) {
    PreprocessingPipelineResult input;
    input.success = true;
    input.z_ref.resize(6);
    input.delta_t = {0.12, 0.13, 0.5, 0.14, 0.15};
    input.interval_directions = {1, 1, 0, -1, -1};
    for (std::size_t i = 0; i < input.z_ref.size(); ++i) {
        auto& point = input.z_ref[i];
        point.x = std::min(i, 5 - i) * 1e-8;
        point.setV(i == 1 ? 1e-7 : i == 4 ? -1e-7 : 0.0);
        point.setA(0.0);
        point.setDelta(0.0);
        point.setDeltaDot(0.0);
    }
    const PreprocessingToOcpConverter converter(MakeVehicleParams());
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto result = converter.convert(path, input);
    EXPECT_EQ(result.interval_directions, input.interval_directions);
    ASSERT_EQ(result.ocp.segments().size(), 2U);
    EXPECT_EQ(result.ocp.segments()[0].N, 3);
    EXPECT_EQ(result.ocp.segments()[1].v_sign, -1.0);
    EXPECT_EQ(result.ocp.segments()[1].dt_array,
              (std::vector<double>{0.14, 0.15}));
    input.interval_directions.pop_back();
    EXPECT_THROW(converter.convert(path, input), std::invalid_argument);
}

// 固定历史长步区间的状态和控制。
// 触发原因：端点角度合规无法排除步内越界。
// 预期行为：重现内部转角峰值与细分积分的航向差。
TEST(PreprocessingToOcpConverterTest, ReplaysLongIntervalWithoutDataset) {
    const BicycleModelJerk model(3.0, 10.0);
    constexpr double DT = 32.966820481 - 30.273618384;
    stc_SQP::Vector state(7), control(2), single;
    state << -961.097852612, -43.580019193, -2.009441834, -0.069553524,
        -0.477267156, -0.498293412, -0.494534976;
    control << (-0.020993457 - state(5)) / DT, (0.494530799 - state(6)) / DT;
    model.discretize(state, control, DT, -1.0, single);
    EXPECT_LT(std::abs(state(4)), 0.47728);
    EXPECT_LT(std::abs(single(4)), 0.47728);
    EXPECT_NEAR(state(4) - state(6) * state(6) / (2.0 * control(1)), -0.810239,
                1e-6);
    EXPECT_NEAR(single(2), -1.393403572, 1e-7);
    stc_SQP::Vector subdivided;
    BicycleModelJerk(3.0).discretize(state, control, DT, -1.0, subdivided);
    for (int step = 0; step < 512; ++step) {
        stc_SQP::Vector next;
        model.discretize(state, control, DT / 512.0, -1.0, next);
        state = std::move(next);
    }
    EXPECT_NEAR(single(2) - state(2), 0.20529925, 1e-7);
    EXPECT_NEAR(subdivided(2), state(2), 1e-6);
}

// 前端给定非零初速和转角。
// 触发原因：在行驶前插入停车打轮会改变真实首态。
// 预期行为：装配保留首态，首个区间为行驶。
TEST(PreprocessingToOcpConverterTest, PreservesMovingInitialState) {
    const auto vehicle = MakeVehicleParams();
    const auto footprint = MakeFootprintModel();
    const auto map = MakeLargeEmptyEsdfMap();
    const PreprocessingPipeline pipeline(MakePipelineConfig(), vehicle,
                                         footprint, map);
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto grid = pipeline.run(path, 0.3, 0.16);
    ASSERT_TRUE(grid.success) << grid.status_msg;
    const auto result =
        PreprocessingToOcpConverter(vehicle).convert(path, grid);
    const auto& first = result.init_guess.x.front();
    EXPECT_DOUBLE_EQ(first[0], path.front().x);
    EXPECT_DOUBLE_EQ(first[1], path.front().y);
    EXPECT_DOUBLE_EQ(first[2], path.front().theta);
    EXPECT_DOUBLE_EQ(first[3], 0.3);
    EXPECT_DOUBLE_EQ(first[4], 0.16);
    EXPECT_EQ(result.interval_directions.front(), 1);
}

// 极小或极大的正步长加入已有时钟。
// 触发原因：浮点加法可能吞掉步长或溢出。
// 预期行为：拒绝时刻不增长或非有限的网格。
TEST(PreprocessingToOcpConverterTest, RejectsVanishingAndOverflowingTimes) {
    PreprocessingPipelineResult grid;
    grid.success = true;
    grid.z_ref.resize(3);
    for (auto& point : grid.z_ref) {
        point.setV(0.1);
        point.setA(0.0);
        point.setDelta(0.0);
        point.setDeltaDot(0.0);
    }
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const PreprocessingToOcpConverter converter(MakeVehicleParams());
    grid.delta_t = {1.0, 1e-18};
    EXPECT_THROW(converter.convert(path, grid), std::invalid_argument);
    grid.delta_t = {1e308, 1e308};
    EXPECT_THROW(converter.convert(path, grid), std::invalid_argument);
}

// 两挡的行驶加减速上界非对称，驻留两侧共享状态。
// 触发原因：只收紧控制初值会放宽求解器实际状态边界。
// 预期行为：全部节点使用严限，换向与终点停车，驻留无跃度。
TEST(PreprocessingToOcpConverterTest, UsesVehicleLimitsAndStationaryBoxes) {
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    PreprocessingPipelineResult input;
    input.success = true;
    input.interval_directions = {1, 1, 0, -1, -1};
    input.delta_t = {0.3, 0.2, 0.5, 0.2, 0.3};
    input.z_ref.resize(6);
    for (std::size_t k = 0; k < input.z_ref.size(); ++k) {
        auto& point = input.z_ref[k];
        point.x = std::min(k, 5 - k) * 0.1;
        point.setV(k == 1 ? 0.1 : k == 4 ? -0.1 : 0.0);
        point.setA(k == 1 ? 3.0 : k == 4 ? -3.0 : 0.0);
        point.setDelta(0.0);
        point.setDeltaDot(k == 1 ? 0.9 : 0.0);
    }
    for (double rate : {1.0, 0.23}) {
        PathToOcpConfig config;
        config.steer_rate_limit = rate;
        const PreprocessingToOcpConverter converter(MakeVehicleParams(),
                                                    config);
        const auto model = converter.convert(path, input);
        const auto boxes = model.ocp.bounds();
        ASSERT_EQ(boxes.size(), 6U);
        EXPECT_DOUBLE_EQ(boxes[1].x_min(5), -1.5);
        EXPECT_DOUBLE_EQ(boxes[1].x_max(5), 1.0);
        EXPECT_DOUBLE_EQ(boxes[4].x_min(5), -1.0);
        EXPECT_DOUBLE_EQ(boxes[4].x_max(5), 1.5);
        EXPECT_DOUBLE_EQ(boxes[1].x_max(6), std::min(rate, 0.4));
        EXPECT_DOUBLE_EQ(model.init_guess.x[1](6), std::min(rate, 0.4));
        EXPECT_DOUBLE_EQ(model.init_guess.x[4](5), -1.0);
        EXPECT_DOUBLE_EQ(boxes[2].u_min(0), 0.0);
        EXPECT_DOUBLE_EQ(boxes[2].u_max(0), 0.0);
        for (int k : {2, 3, 5}) {
            for (int index : {3, 5, 6}) {
                EXPECT_DOUBLE_EQ(boxes[k].x_min(index), 0.0);
                EXPECT_DOUBLE_EQ(boxes[k].x_max(index), 0.0);
            }
        }
        input.z_ref[0].setDeltaDot(0.41);
        EXPECT_THROW(converter.convert(path, input), std::invalid_argument);
        input.z_ref[0].setDeltaDot(0.0);
    }
}

// 旧网格data6的相邻两步跨越切口。
// 触发原因：预测航向和打靶航向直接相减时误差接近整圈。
// 预期行为：沿用原步长的局部缺陷为正，回缩后还原预测。
TEST(PreprocessingToOcpConverterTest, OldReverseSeamUsesLocalDifference) {
    const BicycleModelJerk model(3.0, 10.0);
    for (int i : {0, 1}) {
        stc_SQP::Vector x(7), u(2), next, restored;
        if (i == 0) {
            x << -5.979837209075113, 7.958975543283573, -3.13154637443815,
                -0.9999868262696522, -0.37302255287875163,
                -5.997875224022048e-05, 0.5336734173386158;
            u << 0.00017749420825596683, 0.13905571129682925;
        } else {
            x << -5.837320459087136, 7.958992818806833, 3.1308659617020766,
                -0.9999941199643024, -0.4523506953068389,
                -3.468226757612116e-05, 0.5534916452280738;
            u << 0.00012246307303814222, -0.8978748188382826;
        }
        model.discretize(
            x, u, i == 0 ? 0.1425200569227527 : 0.13399435659849207, -1, next);
        auto shooting = next;
        shooting(2) = i == 0 ? 3.1308659617020766 : 3.107238517060885;
        const auto error = model.difference(next, shooting);
        EXPECT_NEAR(error(2), i == 0 ? 0.037294709 : 0.043472768, 1e-9);
        model.retract(shooting, 1.0, error, restored);
        EXPECT_TRUE(next.isApprox(restored, 1e-12));
    }
}

// 输入提供时长超出七维模型的单步积分预算。
// 避免在并行线性化内才发现不可执行步长且丢失区间位置。
// 转换阶段必须报告首个超预算的全局区间。
TEST(PreprocessingToOcpConverterTest, DiagnosesExcessiveIntegrationBudget) {
    PreprocessingPipelineResult input;
    input.success = true;
    input.delta_t = {0.1, 300.0};
    input.z_ref.resize(3);
    for (auto& point : input.z_ref) {
        point.setV(0.0);
        point.setA(0.0);
        point.setDelta(0.0);
        point.setDeltaDot(0.0);
    }
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    try {
        PreprocessingToOcpConverter(MakeVehicleParams()).convert(path, input);
        FAIL() << "Expected integration budget rejection";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find("interval 1"),
                  std::string::npos);
    }
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 用常值控制把同一秒拆为三个非均匀步，核实积分与末点目标独立。
TEST(PreprocessingToOcpConverterTest, IntegratesRunningAndUsesParkingGoal) {
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const PathToOcpConfig config;
    const PreprocessingToOcpConverter converter(MakeVehicleParams(), config);
    PreprocessingPipelineResult input;
    input.success = true;
    input.delta_t = {0.1, 0.2, 0.7};
    input.z_ref.resize(4);
    for (auto& point : input.z_ref) {
        point.setDelta(0);
        point.setA(0);
        point.setV(0);
        point.setDeltaDot(0);
    }
    input.z_ref.back().theta = 0.2;
    const auto problem = converter.convert(path, input);
    ASSERT_TRUE(problem.ocp.terminal);
    const auto& end = *problem.ocp.terminal;
    ASSERT_TRUE(end.cost);
    stc_SQP::Vector x = stc_SQP::Vector::Zero(7), q, r;
    stc_SQP::Matrix Q, R, S;
    x(0) = path.back().x;
    double value = 0, sum = 0;
    end.cost->evaluateStage({0, end.p, true}, x, {}, value, q, r, Q, R, S);
    EXPECT_NEAR(value, 0, 1e-10);
    EXPECT_NEAR(Q(2, 2), config.terminal_heading_weight, 1e-10);
    const auto& stage = problem.ocp.segments().front();
    stc_SQP::Vector u = stc_SQP::Vector::Ones(2);
    double density = 0;
    stage.cost->evaluate(x, u, density);
    stage.cost->evaluateGradientAndHessian(x, u, value, q, r, Q, R, S);
    EXPECT_NEAR(value, density, 1e-12);
    for (int k = 0; k < stage.N; ++k) {
        const double dt = stage.stepSize(k);
        const stc_SQP::CostContext context{dt, stage.stage_params[k].p, false};
        stage.cost->evaluateStage(context, x, u, value, q, r, Q, R, S);
        sum += value;
        EXPECT_NEAR(R(0, 0), dt * config.smoothing_jerk_weight, 1e-12);
        EXPECT_NEAR(r(0), R(0, 0), 1e-12);
        EXPECT_NEAR(Q(0, 0), dt * config.global_target_position_weight, 1e-12);
        const double center = value, derivative = r(0);
        double plus = 0, minus = 0;
        const auto step = (1e-4 * stc_SQP::Vector::Unit(2, 0)).eval();
        stage.cost->evaluateStage(context, x, u + step, plus, q, r, Q, R, S);
        stage.cost->evaluateStage(context, x, u - step, minus, q, r, Q, R, S);
        EXPECT_NEAR((plus - minus) / 2e-4, derivative, 1e-9);
        EXPECT_NEAR((plus + minus - 2 * center) / 1e-8, R(0, 0), 1e-7);
    }
    EXPECT_NEAR(sum, 0.5 * (config.smoothing_jerk_weight +
                            config.smoothing_steer_accel_weight), 1e-12);
    // 匀速位移的一秒时间律，左端矩形求积逐步逼近二次误差积分。
    double previous = 1.0;
    u.setZero();
    for (int count : {1, 2, 4, 8, 16}) {
        const double dt = 1.0 / count;
        double integral = 0;
        for (int k = 0; k < count; ++k) {
            x(0) = path.back().x + k * dt;
            stage.cost->evaluateStage({dt, stage.stage_params.front().p, false},
                x, u, value, q, r, Q, R, S);
            integral += value;
        }
        const double normalized = 2 * integral / config.global_target_position_weight;
        const double error = 1.0 / 3.0 - normalized;
        EXPECT_NEAR(error, 0.5 * dt - dt * dt / 6.0, 1e-12);
        EXPECT_LT(error, previous);
        previous = error;
    }
}
}

namespace apa_post_processor {
// 仅末点压住障碍时，终端独立软行仍应产生违反量。
TEST(PreprocessingToOcpConverterTest, TerminalOnlyCollisionIsReported) {
    const auto vehicle = MakeVehicleParams();
    const auto model = MakeFootprintModel();
    const ESDFMap map(GridMap(0.2, 150, 100, Position{-10, -10},
                              {Position{5.0, 0.0}}));
    PreprocessingPipelineResult input;
    input.success = true;
    input.delta_t = {0.5};
    input.z_ref.resize(2);
    for (auto& point : input.z_ref) {
        point.setV(0);
        point.setA(0);
        point.setDelta(0);
        point.setDeltaDot(0);
    }
    input.z_ref.back().x = 5;
    const auto path = MakePathFromManeuver(MakeLongStraightManeuver());
    const auto problem = PreprocessingToOcpConverter(vehicle).convert(path, input);
    NMPCConfig config;
    config.max_iter = 1;
    const auto result = NmpcSolver(vehicle, model, config).optimize(
        problem.ocp, problem.init_guess, map);
    ASSERT_EQ(result.report.iterations.size(), 1u);
    const auto& initial = result.report.iterations.front().before;
    EXPECT_EQ(initial.node, 1);
    EXPECT_GT(initial.slack, 0.1);
    EXPECT_GT(initial.terminal, 0);
    EXPECT_DOUBLE_EQ(initial.monitored, initial.slack);
    EXPECT_EQ(initial.monitored_node, 1);
}
}
