#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "core/MINCO_THETA_S/minco_theta_s_config.h"
#include "core/MINCO_XY/minco_xy_esdf_penalty.h"
#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
#include "core/MINCO_XY/minco_xy_maneuver_segmenter.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {
constexpr double kCreepSpeed = 0.05;

// 生成前进一步、倒车一步的合成路径，供"基类字段是否被读取"的行为对比使用
Path MakeProbePath() {
    std::vector<Pose> poses;
    poses.reserve(51);
    for (int i = 0; i <= 30; ++i) {
        const double s = 0.05 * i;
        poses.push_back(Pose{1.0 + s, 0.5 + 0.2 * s, 0.2});
    }
    const Pose cusp = poses.back();
    for (int i = 1; i <= 20; ++i) {
        const double s = 0.05 * i;
        poses.push_back(
            Pose{cusp.x - s * std::cos(0.2), cusp.y - s * std::sin(0.2), 0.2});
    }
    Path path(poses);
    path.finalize();
    return path;
}

// 按分段结果构建轨迹（供可行性罚的行为对比使用）
MincoXyTrajectory BuildProbeTrajectory(const MincoXySegmentResult& result) {
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(result.maneuvers.size());
    for (const auto& estimate : result.maneuvers) {
        MincoXyManeuverInput input;
        input.num_pieces = static_cast<int>(estimate.waypoints.size()) + 1;
        input.duration = estimate.duration;
        input.waypoints = estimate.waypoints;
        input.direction_sign = estimate.direction_sign;
        inputs.push_back(input);
    }
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(result.start, result.end, result.gear_points,
                             inputs);
    return trajectory;
}

// 直墙 ESDF 场景（第 0 列整列占据，8m×8m）：供 ESDF 罚的基类字段污染
// 对比使用，自持地图/车辆/外圆模型，生命周期覆盖罚对象与轨迹的求值
struct EsdfProbeScene {
    // 栅格分辨率 (m)
    static constexpr double kResolution = 0.125;
    // 栅格列数
    static constexpr int kCols = 64;
    // 栅格行数
    static constexpr int kRows = 64;
    // 第 0 列整列占据的栅格中心序列
    static std::vector<Position> MakeWallCells() {
        std::vector<Position> cells;
        cells.reserve(kRows);
        for (int row = 0; row < kRows; ++row) {
            cells.emplace_back(Position{0.0, row * kResolution});
        }
        return cells;
    }
    // 栅格地图
    GridMap grid_map;
    // ESDF 地图（喂给 ESDF 罚的只读引用）
    ESDFMap esdf_map;
    // 车辆物理参数（与既有各路径同一组）
    VehicleParams params;
    // 车辆外圆模型（外圆 3 个，与既有路径同一碰撞模型）
    VehicleFootprintModel footprint;
    EsdfProbeScene()
        : grid_map(kResolution, kCols, kRows, Position{0.0, 0.0},
                   MakeWallCells()),
          esdf_map(grid_map),
          params(4.3, 1.8, 2.7, 0.6, 0.8),
          footprint(params, 233, 2, 1) {}
};

// 把基类里 NMPC 专有的字段全部改成极端值（Cost 权重/跟踪/求解器迭代）
// 与调试开关；轨迹合法性门禁三字段属于 Config 的共享组，不在污染范围内
void PolluteNmpcSpecificFields(Config* config) {
    config->control_effort_accel_weight = 1e9;
    config->control_effort_steer_rate_weight = 1e9;
    config->smoothing_jerk_weight = 1e9;
    config->smoothing_steer_accel_weight = 1e9;
    config->interior_speed_weight = 1e9;
    config->interior_steer_weight = 1e9;
    config->global_target_position_weight = 1e9;
    config->global_target_heading_weight = 1e9;
    config->terminal_position_weight = 0.0;
    config->terminal_heading_weight = 0.0;
    config->terminal_speed_weight = 0.0;
    config->terminal_steer_weight = 0.0;
    config->position_tracking_weight = 1e9;
    config->max_position_deviation_from_ref = 1e3;
    config->theta_tracking_weight = 1e9;
    config->max_theta_deviation_from_ref = 1e3;
    config->esdf_safety_margin = -1.0;
    config->esdf_penalty_weight = -1.0;
    config->max_iter = 1;
    config->dt = 1e3;
    config->enable_debug_output = true;
}

// 测试默认值符合设计契约（蠕行速度 v̄=0.05、L1 分界点 a_0=1e-4 等
// bring-up 取值已登记在 docs/MINCO_XY.md 的参数谱系中）。
// 因为默认值是后续三档扫描与四数据集调参的基线，漂移必须被测试挡住。
TEST(MincoXyConfigTest, DefaultsMatchDesignContract) {
    const MincoXyConfig config;
    EXPECT_DOUBLE_EQ(config.creep_speed, 0.05);
    EXPECT_DOUBLE_EQ(config.l1_boundary, 1e-4);
    EXPECT_GT(config.feasibility_sample_intervals, 1);
    EXPECT_GT(config.wheelbase, 0.0);
    EXPECT_GT(config.max_velocity, 0.0);
    EXPECT_GT(config.max_acceleration, 0.0);
    EXPECT_GT(config.max_lateral_acceleration, 0.0);
    EXPECT_GT(config.max_steer_rate, 0.0);
    EXPECT_GE(config.epsilon_g, 0.0);
    // 继承 Config 基类仅为满足场景层 std::unique_ptr<Config> 的统一管理
    static_assert(std::is_base_of_v<Config, MincoXyConfig>,
                  "MincoXyConfig 必须继承通用 Config 基类");
    EXPECT_NO_THROW(config.validate());
}

// 测试 validate() 对每个字段的非法取值都抛 std::invalid_argument。
// 因为静默接受非法极限/权重会让约束语义失真，且错误会在若干层之后
// 以 NaN 形式才暴露。
TEST(MincoXyConfigTest, ValidateRejectsInvalidFields) {
    const auto rejects = [](MincoXyConfig config) {
        try {
            config.validate();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    MincoXyConfig config;
    config.creep_speed = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.creep_speed = std::nan("");
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.nominal_piece_duration = -1.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.nominal_piece_duration = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.min_piece_duration = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.wheelbase = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.max_velocity = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.max_acceleration = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.max_lateral_acceleration = -0.1;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.max_steer_angle = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.max_steer_angle = 1.6;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.max_steer_rate = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.epsilon_g = -1e-9;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.l1_boundary = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.feasibility_sample_intervals = 0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_velocity = -1.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_tangential_accel = std::nan("");
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_normal_accel = -1.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_curvature = -1.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_steer_rate = -1.0;
    EXPECT_TRUE(rejects(config));
    // 权重与正则化常数允许取零（关闭对应项是合法配置）
    config = MincoXyConfig();
    config.epsilon_g = 0.0;
    config.weight_velocity = 0.0;
    EXPECT_FALSE(rejects(config));
}

// 测试停驻时长必须严格为正：零时长的停驻点会被输出去重吸收（Δt=0 且
// Δp=0），停驻段识别计数与窗口元数据必然不等、交付门必失败——该配置
// 形态"合法但不可交付"，故在校验层直接拒绝，正的小值必须放行。
TEST(MincoXyConfigTest, RejectsZeroShiftDwellDuration) {
    const auto rejects = [](MincoXyConfig config) {
        try {
            config.validate();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    MincoXyConfig config;
    config.shift_dwell_duration = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.shift_dwell_duration = -0.1;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.shift_dwell_duration = 0.01;
    EXPECT_FALSE(rejects(config));
}

// 测试 ESDF 双重安全惩罚字段的默认值与既有路径同口径（语义一致）：
// 两个 margin 与两个权重必须与 `MincoThetaSConfig` 同名字段默认值相等。
// 因为两条路径共享同一碰撞质量门与安全语义，默认值漂移会让同一位姿下
// 两个模块的罚值不再可比。
TEST(MincoXyConfigTest, EsdfFieldsMatchMincoThetaSDefaults) {
    const MincoXyConfig config;
    const MincoThetaSConfig reference;
    EXPECT_DOUBLE_EQ(config.margin_safe, reference.margin_safe);
    EXPECT_DOUBLE_EQ(config.margin_comf, reference.margin_comf);
    EXPECT_DOUBLE_EQ(config.weight_safe, reference.weight_safe);
    EXPECT_DOUBLE_EQ(config.weight_comf, reference.weight_comf);
    EXPECT_DOUBLE_EQ(config.margin_safe, 0.02);
    EXPECT_DOUBLE_EQ(config.margin_comf, 0.2);
    EXPECT_DOUBLE_EQ(config.weight_safe, 2000.0);
    EXPECT_DOUBLE_EQ(config.weight_comf, 20.0);
}

// 测试 validate() 拒绝非法 ESDF 双标准字段：负 margin_safe、
// margin_comf 不大于 margin_safe、负或非有限权重。
// 因为非法安全边界会静默污染全部下游优化目标（与既有路径同一校验口径）。
TEST(MincoXyConfigTest, ValidateRejectsInvalidEsdfFields) {
    const auto rejects = [](MincoXyConfig config) {
        try {
            config.validate();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    MincoXyConfig config;
    config.margin_safe = -0.01;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.margin_safe = std::nan("");
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.margin_comf = config.margin_safe;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.margin_comf = 0.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_safe = -1.0;
    EXPECT_TRUE(rejects(config));
    config = MincoXyConfig();
    config.weight_comf = std::nan("");
    EXPECT_TRUE(rejects(config));
    // 权重允许零（关闭对应层是合法配置）与 margin_safe=0（硬边界贴外圆）
    config = MincoXyConfig();
    config.weight_safe = 0.0;
    config.weight_comf = 0.0;
    config.margin_safe = 0.0;
    EXPECT_FALSE(rejects(config));
}

// 测试基类的 NMPC 专有字段不被本路径读取：把它们污染成极端值后，
// 分段器与可行性罚的产出必须逐位不变。因为 base 配置是场景层统一管理
// 的载体，一旦某组件偷偷读取了无关字段，跨算法配置就会互相干扰。
TEST(MincoXyConfigTest, NmpcSpecificBaseFieldsAreNotConsumed) {
    const Path path = MakeProbePath();
    MincoXyConfig baseline;
    baseline.creep_speed = kCreepSpeed;
    const MincoXyManeuverSegmenter baseline_segmenter(baseline);
    const MincoXySegmentResult baseline_result =
        baseline_segmenter.segment(path);
    const MincoXyTrajectory probe_trajectory =
        BuildProbeTrajectory(baseline_result);
    const MincoXyFeasibilityPenalty baseline_penalty(baseline);
    const MincoXyFeasibilityResult baseline_cost =
        baseline_penalty.accumulate(probe_trajectory);
    // ESDF 罚同样是配置消费方，且基类存在语义相邻的 esdf_* 字段
    const EsdfProbeScene scene;
    const MincoXyEsdfPenalty baseline_esdf_penalty(scene.esdf_map,
                                                   scene.footprint, baseline);
    const MincoXyEsdfResult baseline_esdf_cost =
        baseline_esdf_penalty.accumulate(probe_trajectory);
    // 探针场景必须真的激活了双标准罚，否则逐位对比无判别力
    ASSERT_GT(baseline_esdf_cost.cost, 0.0);

    MincoXyConfig polluted = baseline;
    PolluteNmpcSpecificFields(&polluted);
    const MincoXyManeuverSegmenter polluted_segmenter(polluted);
    const MincoXySegmentResult polluted_result =
        polluted_segmenter.segment(path);
    const MincoXyFeasibilityPenalty polluted_penalty(polluted);
    const MincoXyFeasibilityResult polluted_cost =
        polluted_penalty.accumulate(probe_trajectory);
    const MincoXyEsdfPenalty polluted_esdf_penalty(scene.esdf_map,
                                                  scene.footprint, polluted);
    const MincoXyEsdfResult polluted_esdf_cost =
        polluted_esdf_penalty.accumulate(probe_trajectory);

    ASSERT_EQ(baseline_result.maneuvers.size(), polluted_result.maneuvers.size());
    EXPECT_EQ(baseline_result.gear_points.size(),
              polluted_result.gear_points.size());
    for (std::size_t i = 0; i < baseline_result.maneuvers.size(); ++i) {
        EXPECT_EQ(baseline_result.maneuvers[i].direction,
                  polluted_result.maneuvers[i].direction);
        EXPECT_DOUBLE_EQ(baseline_result.maneuvers[i].duration,
                         polluted_result.maneuvers[i].duration);
        EXPECT_DOUBLE_EQ(baseline_result.maneuvers[i].direction_sign,
                         polluted_result.maneuvers[i].direction_sign);
        ASSERT_EQ(baseline_result.maneuvers[i].waypoints.size(),
                  polluted_result.maneuvers[i].waypoints.size());
        for (std::size_t k = 0;
             k < baseline_result.maneuvers[i].waypoints.size(); ++k) {
            EXPECT_TRUE(baseline_result.maneuvers[i].waypoints[k] ==
                        polluted_result.maneuvers[i].waypoints[k]);
        }
    }
    EXPECT_TRUE(baseline_result.start.position == polluted_result.start.position);
    EXPECT_DOUBLE_EQ(baseline_result.start.heading,
                     polluted_result.start.heading);
    EXPECT_DOUBLE_EQ(baseline_result.end.heading, polluted_result.end.heading);
    for (std::size_t i = 0; i < baseline_result.gear_points.size(); ++i) {
        EXPECT_TRUE(baseline_result.gear_points[i].position ==
                    polluted_result.gear_points[i].position);
        EXPECT_DOUBLE_EQ(baseline_result.gear_points[i].heading,
                         polluted_result.gear_points[i].heading);
    }
    // 可行性罚的代价与全部梯度逐位一致（任何一处读取都会改变数值）
    EXPECT_DOUBLE_EQ(baseline_cost.cost, polluted_cost.cost);
    ASSERT_EQ(baseline_cost.gradients.x.size(), polluted_cost.gradients.x.size());
    for (std::size_t i = 0; i < baseline_cost.gradients.x.size(); ++i) {
        EXPECT_TRUE(baseline_cost.gradients.x[i] == polluted_cost.gradients.x[i]);
        EXPECT_TRUE(baseline_cost.gradients.y[i] == polluted_cost.gradients.y[i]);
    }
    ASSERT_EQ(baseline_cost.gradients.durations.size(),
              polluted_cost.gradients.durations.size());
    for (std::size_t i = 0; i < baseline_cost.gradients.durations.size(); ++i) {
        EXPECT_DOUBLE_EQ(baseline_cost.gradients.durations[i],
                         polluted_cost.gradients.durations[i]);
    }
    // ESDF 罚的代价与全部梯度逐位一致（任何一处读取基类字段都会改变数值；
    // 基类里恰好存在语义相邻的 esdf_safety_margin/esdf_penalty_weight）
    EXPECT_DOUBLE_EQ(baseline_esdf_cost.cost, polluted_esdf_cost.cost);
    ASSERT_EQ(baseline_esdf_cost.gradients.x.size(),
              polluted_esdf_cost.gradients.x.size());
    for (std::size_t i = 0; i < baseline_esdf_cost.gradients.x.size(); ++i) {
        EXPECT_TRUE(baseline_esdf_cost.gradients.x[i] ==
                    polluted_esdf_cost.gradients.x[i]);
        EXPECT_TRUE(baseline_esdf_cost.gradients.y[i] ==
                    polluted_esdf_cost.gradients.y[i]);
    }
    ASSERT_EQ(baseline_esdf_cost.gradients.durations.size(),
              polluted_esdf_cost.gradients.durations.size());
    for (std::size_t i = 0; i < baseline_esdf_cost.gradients.durations.size();
         ++i) {
        EXPECT_DOUBLE_EQ(baseline_esdf_cost.gradients.durations[i],
                         polluted_esdf_cost.gradients.durations[i]);
    }
}
}  // namespace
}  // namespace apa_post_processor
