#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "core/MINCO_XY/minco_xy_cusp_reshaper.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {
// 栅格分辨率 (m) 与地图规模：空白 40m×30m 场，合成路径全部落于场内
constexpr double kResolution = 0.05;
constexpr int kMapCols = 800;
constexpr int kMapRows = 600;
constexpr double kMapOriginX = -10.0;
constexpr double kMapOriginY = -10.0;
// 标准车辆几何（与既有 MINCO_XY 测例同一碰撞模型）
constexpr double kStandardLength = 4.3;
constexpr double kStandardWidth = 1.8;
constexpr double kStandardWheelbase = 3.0;
constexpr double kStandardMaxSteer = 0.4773;
constexpr double kStandardMaxSteerRate = 0.4;
constexpr int kFootprintRows = 233;
constexpr int kOuterRowNum = 2;
// 合成路径布点间距 (m)：比生产采样更细，使逐边差商能分辨窄曲率脉冲
constexpr double kSpacing = 0.01;
// 换挡邻域探针弧长 (m)：与实现默认值一致
constexpr double kProbeArc = 0.3;

// 车辆转向上限 κ_max = tan(δ_max)/L (1/m)
double KappaMax() {
    return std::tan(kStandardMaxSteer) / kStandardWheelbase;
}

// 航向归一化到 (-π, π]
double WrapToPi(double angle) {
    return std::remainder(angle, 2.0 * M_PI);
}

// 白盒测试夹具：暴露保护成员以复核窗口统计、构造搜索与候选可交付性判定
class TestableReshaper : public MincoXyCuspReshaper {
   public:
    using MincoXyCuspReshaper::CandidateAcceptable;
    using MincoXyCuspReshaper::KappaCap;
    using MincoXyCuspReshaper::MaxSafeIntrusion;
    using MincoXyCuspReshaper::MeasureSide;
    using MincoXyCuspReshaper::SearchBranchShape;
    // 保护型嵌套采样点类型在测试内的公开别名（白盒用例构造候选用）
    using BranchSample = MincoXyCuspReshaper::BranchSample;
    explicit TestableReshaper(const MincoXyConfig& config)
        : MincoXyCuspReshaper(config) {}
};

// 曲率剖面：基准曲率全程恒定，在 [center−width, center] 加 spike、
// [center, center+width] 减 spike（双极脉冲净转角为零）。脉冲使局部 |κ| 超
// 上限（触发重塑），而端点对的弧一致曲率仍约等于基准值（存在"近纯弧"的
// 可行构造）
struct CurvatureSpec {
    // 总弧长 (m)
    double total_arc{0.5};
    // 基准曲率与脉冲幅值 (1/m)
    double base_kappa{0.0};
    double spike_kappa{0.0};
    // 脉冲中心距起点弧长 (m) 与半宽 (m)
    double wiggle_center{0.4};
    double wiggle_width{0.04};
    // 起点位置与行驶切向角 (rad)
    Eigen::Vector2d start_position{0.0, 0.0};
    double start_heading{0.0};
};

// 曲率剖面在弧长 s 处的取值
double CurvatureAt(const CurvatureSpec& spec, double s) {
    const double lo = spec.wiggle_center - spec.wiggle_width;
    const double hi = spec.wiggle_center + spec.wiggle_width;
    if (s >= lo && s < spec.wiggle_center) {
        return spec.base_kappa + spec.spike_kappa;
    }
    if (s >= spec.wiggle_center && s < hi) {
        return spec.base_kappa - spec.spike_kappa;
    }
    return spec.base_kappa;
}

// 按曲率剖面等弧长积分生成（位置, 行驶切向角）序列
std::vector<std::pair<Eigen::Vector2d, double>> IntegrateCurvature(
    const CurvatureSpec& spec) {
    std::vector<std::pair<Eigen::Vector2d, double>> samples;
    Eigen::Vector2d position = spec.start_position;
    double heading = spec.start_heading;
    samples.emplace_back(position, heading);
    for (double s = kSpacing; s <= spec.total_arc + 1e-9; s += kSpacing) {
        const double kappa = CurvatureAt(spec, s);
        heading += kappa * kSpacing;
        position +=
            kSpacing * Eigen::Vector2d(std::cos(heading), std::sin(heading));
        samples.emplace_back(position, heading);
    }
    return samples;
}

// 前进段点列：pose 航向 = 行驶切向
std::vector<TrajectoryPoint> MakeForwardPoints(const CurvatureSpec& spec) {
    std::vector<TrajectoryPoint> points;
    for (const std::pair<Eigen::Vector2d, double>& sample :
         IntegrateCurvature(spec)) {
        points.emplace_back(sample.first.x(), sample.first.y(), sample.second);
    }
    return points;
}

// 倒车段点列：pose 航向 = 行驶切向 + π（倒车折算）
std::vector<TrajectoryPoint> MakeBackwardPoints(const CurvatureSpec& spec) {
    std::vector<TrajectoryPoint> points;
    for (const std::pair<Eigen::Vector2d, double>& sample :
         IntegrateCurvature(spec)) {
        points.emplace_back(sample.first.x(), sample.first.y(),
                            WrapToPi(sample.second + M_PI));
    }
    return points;
}

// 直行前进段点列（沿 +x，航向 0）
std::vector<TrajectoryPoint> MakeStraightPoints(double length) {
    CurvatureSpec spec;
    spec.total_arc = length;
    return MakeForwardPoints(spec);
}

// 直行曲率剖面（基准与脉冲均为零）
CurvatureSpec MakeStraightSpec(double length) {
    CurvatureSpec spec;
    spec.total_arc = length;
    return spec;
}

// 两段路径装配：后段首点复用前段末点（cusp 共享），方向标签显式指定
Path MakeTwoSegmentPath(const std::vector<TrajectoryPoint>& front,
                        const std::vector<TrajectoryPoint>& back,
                        Direction front_direction, Direction back_direction) {
    std::vector<TrajectoryPoint> back_points;
    back_points.push_back(front.back());
    back_points.insert(back_points.end(), std::next(back.begin()), back.end());
    Path path;
    std::vector<Maneuver>& maneuvers = path.getManeuvers();
    maneuvers.push_back(Maneuver(front, front_direction));
    maneuvers.push_back(Maneuver(back_points, back_direction));
    path.finalize();
    return path;
}

// 两段场景装配：后段起点铆接在前段末点（cusp）上，其起始行驶切向为
// 前段末航向 + π（换挡反向），后段内部按曲率剖面积分
Path MakeTwoSegmentScene(const CurvatureSpec& front_spec,
                         const CurvatureSpec& back_spec,
                         Direction front_direction = Direction::FORWARD,
                         Direction back_direction = Direction::BACKWARD) {
    const std::vector<TrajectoryPoint> front = MakeForwardPoints(front_spec);
    CurvatureSpec back = back_spec;
    back.start_position = Eigen::Vector2d(front.back().x, front.back().y);
    back.start_heading = front.back().theta + M_PI;
    return MakeTwoSegmentPath(front, MakeBackwardPoints(back),
                              front_direction, back_direction);
}

// 逐点逐字段比较两条路径是否逐位一致（位置与位姿航向精确相等）
bool PathsBitwiseEqual(const Path& lhs, const Path& rhs) {
    if (lhs.numManeuvers() != rhs.numManeuvers()) {
        return false;
    }
    for (std::size_t i = 0; i < lhs.numManeuvers(); ++i) {
        const Maneuver& a = lhs.getManeuvers()[i];
        const Maneuver& b = rhs.getManeuvers()[i];
        if (a.direction != b.direction || a.points.size() != b.points.size()) {
            return false;
        }
        for (std::size_t k = 0; k < a.points.size(); ++k) {
            if (a.points[k].x != b.points[k].x ||
                a.points[k].y != b.points[k].y ||
                a.points[k].theta != b.points[k].theta) {
                return false;
            }
        }
    }
    return true;
}

// 重塑器测试夹具：空白 ESDF + 标准车辆模型 + 车辆参数派生的默认重塑配置
class MincoXyCuspReshaperTest : public ::testing::Test {
   protected:
    MincoXyCuspReshaperTest()
        : grid_map_(kResolution, kMapCols, kMapRows,
                    Position{kMapOriginX, kMapOriginY}, {}),
          esdf_map_(grid_map_),
          params_(kStandardLength, kStandardWidth, kStandardWheelbase,
                  kStandardMaxSteer, 0.0, 1.0, -1.5, kStandardMaxSteerRate),
          footprint_(params_, kFootprintRows, 2, kOuterRowNum) {}

    // 默认重塑配置：车辆几何由 VehicleParams 派生覆盖（生产口径）
    MincoXyConfig MakeConfig() const {
        MincoXyConfig config;
        config.wheelbase = params_.wheelbase;
        config.max_steer_angle = params_.max_steer_angle;
        config.max_steer_rate = params_.max_steer_rate;
        return config;
    }

    // 白盒复核：指定侧在探针窗口内的差商峰值与 κ_max 之比
    double PeakRatio(const Path& path, int gear_index, bool front_side) const {
        const std::vector<TrajectoryPoint>& points =
            path.getManeuvers()[static_cast<std::size_t>(
                                    front_side ? gear_index - 1 : gear_index)]
                .points;
        const auto stats =
            TestableReshaper::MeasureSide(points, front_side, kProbeArc);
        return stats.peak / KappaMax();
    }

    // 合成"温和弯叠窄脉冲"的二段路径（前侧触发或后侧触发由入参决定）
    Path MakeWiggledPath(bool front_side_wiggle) {
        CurvatureSpec front_spec;
        CurvatureSpec back_spec;
        back_spec.start_heading = M_PI;
        if (front_side_wiggle) {
            front_spec.total_arc = 0.6;
            front_spec.base_kappa = 0.6 * KappaMax();
            front_spec.spike_kappa = 0.9 * KappaMax();
            front_spec.wiggle_center = 0.5;
            front_spec.wiggle_width = 0.04;
            back_spec.total_arc = 0.5;
        } else {
            front_spec.total_arc = 0.5;
            back_spec.total_arc = 0.6;
            back_spec.base_kappa = 0.6 * KappaMax();
            back_spec.spike_kappa = 0.9 * KappaMax();
            back_spec.wiggle_center = 0.1;
            back_spec.wiggle_width = 0.04;
        }
        return MakeTwoSegmentScene(front_spec, back_spec);
    }

    GridMap grid_map_;
    ESDFMap esdf_map_;
    VehicleParams params_;
    VehicleFootprintModel footprint_;
};

// 未触发：邻域差商峰值低于上限（温和弯 0.5κ_max）时路径逐位不变、无邻域
// 记录——"非超限邻域逐位保留"的最小修改红线
TEST_F(MincoXyCuspReshaperTest, UntriggeredPathPassesThroughBitwise) {
    CurvatureSpec front_spec;
    front_spec.total_arc = 0.6;
    front_spec.base_kappa = 0.5 * KappaMax();
    CurvatureSpec back_spec;
    back_spec.total_arc = 0.5;
    const Path path = MakeTwoSegmentScene(front_spec, back_spec);
    const TestableReshaper reshaper(MakeConfig());
    const MincoXyReshapeResult result =
        reshaper.reshape(path, esdf_map_, footprint_);
    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.applied);
    EXPECT_TRUE(result.failure_detail.empty());
    EXPECT_TRUE(result.windows.empty());
    EXPECT_TRUE(PathsBitwiseEqual(path, result.path));
}

// 触发并重塑成功：整体 0.6κ_max 温和弧叠一个窄双极曲率脉冲（净转角为零、
// 峰值 1.5κ_max）——初始窗口内即存在"近纯弧"可行构造
// 期望：重塑成功、重塑后邻域差商峰值不超上限、cusp 位姿与后侧段逐位保留、
// 方向标签/段数/点数不变、偏离在毫米量级
TEST_F(MincoXyCuspReshaperTest, ReshapesOverCurvedWindowAndMeetsCap) {
    const Path path = MakeWiggledPath(/*front_side_wiggle=*/true);
    const TestableReshaper reshaper(MakeConfig());
    const MincoXyReshapeResult result =
        reshaper.reshape(path, esdf_map_, footprint_);
    ASSERT_TRUE(result.success) << result.failure_detail;
    ASSERT_TRUE(result.applied);
    ASSERT_EQ(result.windows.size(), 1U);
    const MincoXyReshapeWindowInfo& info = result.windows.front();
    EXPECT_EQ(info.gear_index, 1);
    EXPECT_TRUE(info.front_side);
    EXPECT_GT(info.trigger_peak_ratio, 1.4);
    EXPECT_TRUE(info.reshaped);
    EXPECT_LE(info.window_kappa_ratio, 1.0);
    EXPECT_LE(info.achieved_peak_ratio, 1.0 + 1e-3);
    EXPECT_LT(info.max_deviation, 5e-3);
    ASSERT_EQ(result.path.numManeuvers(), path.numManeuvers());
    for (std::size_t i = 0; i < path.numManeuvers(); ++i) {
        EXPECT_EQ(result.path.getManeuvers()[i].direction,
                  path.getManeuvers()[i].direction);
        EXPECT_EQ(result.path.getManeuvers()[i].points.size(),
                  path.getManeuvers()[i].points.size());
    }
    const TrajectoryPoint& cusp_a = path.getManeuvers()[0].points.back();
    const TrajectoryPoint& cusp_b = result.path.getManeuvers()[0].points.back();
    EXPECT_EQ(cusp_a.x, cusp_b.x);
    EXPECT_EQ(cusp_a.y, cusp_b.y);
    EXPECT_EQ(cusp_a.theta, cusp_b.theta);
    for (std::size_t k = 0; k < path.getManeuvers()[1].points.size(); ++k) {
        EXPECT_EQ(path.getManeuvers()[1].points[k].x,
                  result.path.getManeuvers()[1].points[k].x);
        EXPECT_EQ(path.getManeuvers()[1].points[k].y,
                  result.path.getManeuvers()[1].points[k].y);
        EXPECT_EQ(path.getManeuvers()[1].points[k].theta,
                  result.path.getManeuvers()[1].points[k].theta);
    }
    EXPECT_LE(PeakRatio(result.path, 1, true), 1.0 + 1e-3);
}

// 不可行邻域显式失败：整段均匀 1.1κ_max（弦长下界已不满足必要条件，扩窗
// 也无法压到上限内）——期望 success=false、applied=false、输出退化为输入
// 副本（不做部分替换）、失败定位含换挡点序号、且确实尝试过扩窗
TEST_F(MincoXyCuspReshaperTest, InfeasibleNeighborhoodFailsExplicitly) {
    CurvatureSpec front_spec;
    front_spec.total_arc = 0.8;
    front_spec.base_kappa = 1.1 * KappaMax();
    CurvatureSpec back_spec;
    back_spec.total_arc = 0.5;
    const Path path = MakeTwoSegmentScene(front_spec, back_spec);
    const TestableReshaper reshaper(MakeConfig());
    const MincoXyReshapeResult result =
        reshaper.reshape(path, esdf_map_, footprint_);
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.applied);
    EXPECT_FALSE(result.failure_detail.empty());
    EXPECT_NE(result.failure_detail.find("换挡点 1"), std::string::npos);
    ASSERT_EQ(result.windows.size(), 1U);
    const MincoXyReshapeWindowInfo& info = result.windows.front();
    EXPECT_FALSE(info.reshaped);
    EXPECT_FALSE(info.failure_detail.empty());
    EXPECT_GT(info.window_kappa_ratio, 1.0);
    EXPECT_GE(info.expansion_steps, 1);
    EXPECT_GT(info.window_arc, kProbeArc);
    EXPECT_TRUE(PathsBitwiseEqual(path, result.path));
}

// 倒车侧（后侧分支）重塑：pose 航向 = 行驶切向 + π 的折算必须成立——
// 重塑后后侧段的位姿航向差商峰值不超上限，且前侧段逐位保留
TEST_F(MincoXyCuspReshaperTest, ReshapesBackwardSideWithPoseHeading) {
    const Path path = MakeWiggledPath(/*front_side_wiggle=*/false);
    const TestableReshaper reshaper(MakeConfig());
    const MincoXyReshapeResult result =
        reshaper.reshape(path, esdf_map_, footprint_);
    ASSERT_TRUE(result.success) << result.failure_detail;
    ASSERT_EQ(result.windows.size(), 1U);
    EXPECT_FALSE(result.windows.front().front_side);
    EXPECT_TRUE(result.windows.front().reshaped);
    EXPECT_LE(PeakRatio(result.path, 1, false), 1.0 + 1e-3);
    for (std::size_t k = 0; k < path.getManeuvers()[0].points.size(); ++k) {
        EXPECT_EQ(path.getManeuvers()[0].points[k].x,
                  result.path.getManeuvers()[0].points[k].x);
        EXPECT_EQ(path.getManeuvers()[0].points[k].theta,
                  result.path.getManeuvers()[0].points[k].theta);
    }
}

// ESDF"无新增侵入"规则：候选相对参考窗口的侵入增量超容差即拒绝；与参考
// 同深度（原路径本就侵入）时按"无新增"接受——规则是相对量
TEST_F(MincoXyCuspReshaperTest, CandidateAcceptsOnlyWithoutNewIntrusion) {
    const MincoXyConfig config = MakeConfig();
    const TestableReshaper reshaper(config);
    // 参考窗口与候选分支均为沿 +x 的直线段（后者可整体平移，用于构造
    // "候选比参考更贴障碍"的对照；本用例只检验可交付性判据，不要求两者
    // 真的首尾相连）
    std::vector<TrajectoryPoint> window;
    std::vector<TestableReshaper::BranchSample> branch;
    for (double s = 0.0; s <= 0.3 + 1e-9; s += kSpacing) {
        window.emplace_back(s, 0.0, 0.0);
        TestableReshaper::BranchSample sample;
        sample.position = Eigen::Vector2d(s, 0.0);
        sample.travel_heading = 0.0;
        branch.push_back(sample);
    }
    double intrusion = 0.0;
    // 空白场：接受且侵入非正
    EXPECT_TRUE(reshaper.CandidateAcceptable(branch, window, true, 1.0,
                                             esdf_map_, footprint_,
                                             &intrusion));
    EXPECT_LE(intrusion, 0.0);
    // 障碍块放在"仅候选侧可达"的横向位置：候选相对参考多出 r_e+margin 量级
    // 的侵入，必须被拒绝；把参考窗口与候选一起平移到同一位置后（同深度）
    // 按"无新增侵入"接受
    const double lateral = 2.0;
    const double near_edge_y =
        lateral + footprint_.getOuterRadius() + config.margin_safe + 0.05;
    std::vector<Position> cells;
    for (double x = 0.1; x <= 0.2; x += kResolution) {
        for (double y = near_edge_y; y <= near_edge_y + 0.5;
             y += kResolution) {
            cells.emplace_back(Position{x, y});
        }
    }
    const GridMap blocked_grid(kResolution, kMapCols, kMapRows,
                               Position{kMapOriginX, kMapOriginY}, cells);
    const ESDFMap blocked_esdf(blocked_grid);
    std::vector<TestableReshaper::BranchSample> shifted = branch;
    for (TestableReshaper::BranchSample& sample : shifted) {
        sample.position.y() += lateral;
    }
    EXPECT_FALSE(reshaper.CandidateAcceptable(shifted, window, true, 1.0,
                                              blocked_esdf, footprint_,
                                              &intrusion));
    EXPECT_GT(intrusion, 0.0);
    std::vector<TrajectoryPoint> shifted_window = window;
    for (TrajectoryPoint& point : shifted_window) {
        point.y += lateral;
    }
    EXPECT_TRUE(reshaper.CandidateAcceptable(shifted, shifted_window, true, 1.0,
                                             blocked_esdf, footprint_,
                                             &intrusion));
}

// 输入契约与配置校验：空路径、PIVOT 段与非法机制参数一律显式抛错
// （与分段器同一输入契约；"合法但必失败"的配置形态在校验层消除）
TEST_F(MincoXyCuspReshaperTest, RejectsInvalidInputAndConfig) {
    const TestableReshaper reshaper(MakeConfig());
    const Path empty;
    EXPECT_THROW(reshaper.reshape(empty, esdf_map_, footprint_),
                 std::invalid_argument);
    Path pivot_path =
        MakeTwoSegmentScene(MakeStraightSpec(0.5), MakeStraightSpec(0.5));
    pivot_path.getManeuvers()[1].direction = Direction::PIVOT;
    EXPECT_THROW(reshaper.reshape(pivot_path, esdf_map_, footprint_),
                 std::invalid_argument);
    MincoXyConfig bad_ratio = MakeConfig();
    bad_ratio.cusp_reshape_kappa_ratio = 1.5;
    EXPECT_THROW(TestableReshaper{bad_ratio}, std::invalid_argument);
    MincoXyConfig bad_arc = MakeConfig();
    bad_arc.cusp_reshape_probe_arc = 0.0;
    EXPECT_THROW(TestableReshaper{bad_arc}, std::invalid_argument);
    MincoXyConfig bad_window = MakeConfig();
    bad_window.cusp_reshape_max_window_arc = -0.1;
    EXPECT_THROW(TestableReshaper{bad_window}, std::invalid_argument);
    MincoXyConfig bad_deviation = MakeConfig();
    bad_deviation.cusp_reshape_max_deviation = 0.0;
    EXPECT_THROW(TestableReshaper{bad_deviation}, std::invalid_argument);
}
}  // namespace
}  // namespace apa_post_processor
