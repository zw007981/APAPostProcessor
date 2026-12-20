#pragma once

#include <vector>

#include "../util/maneuver.h"
#include "../util/trajectory_point.h"
#include "../vehicle/vehicle_params.h"
#include "bspline_smoother.h"

namespace apa_post_processor {
// 自适应重采样器配置。
struct AdaptiveResamplerConfig {
    // 预分配内存池上限
    int n_max_pool = 444;
    // 仅兼容旧配置，不参与分配。实际下限见MIN_MOTION_POINTS
    int n_min_active_per_segment = 15;
    // 名义打靶空间步长 (m)
    double nominal_step_s = 0.15;
    // 密度函数基础刚度权重
    double density_w_base = 1.0;
    // 密度函数曲率敏感度权重
    double density_w_kappa = 3.0;
    // 密度函数障碍物敏感度权重
    double density_w_obs = 10.0;
    // 密集配点间距 (m)
    double dense_step_dist = 0.05;
    // 仅兼容旧配置，不参与打轮判断。舍入容差见HOLD_ANGLE_TOLERANCE
    double steer_padding_epsilon = 0.017;
    // 物理角速度极限利用比例
    double steer_safe_rate_ratio = 0.8;
    // 短机动段退化阈值 (m)
    double min_segment_arc_length_for_degradation = 0.1;
    // 保留旧配置兼容，时间恢复不使用分母下限
    double time_reintegration_epsilon = 1e-3;
    // 补丁点内存池 Margin
    int memory_pool_margin = 40;
    // 障碍物密度项警戒线 (m)
    double obstacle_density_margin = 0.05;
    // 是否允许停车时打轮
    bool allow_stationary_steering = true;
    // 换挡最短停留时间(s)
    double shift_duration = 0.5;
    // 换挡能否与停车转向同时开始
    bool parallel_shift = true;
    // 由七维控制盒提供角加速度上界(rad/s²)
    double max_steer_angular_accel = 5.0;
    // 与车辆转速上限取较小者(rad/s)
    double steer_rate_limit = 1.0;
    // 极短行驶段的跃度限制(m/s³)
    double max_jerk = 10.0;
    // 校验采样预算、密度和停车能力，非法值抛出invalid_argument
    void validate() const;
};

// 自适应重采样器单段输入。
struct AdaptiveResamplerSegmentInput {
    // 完整状态/控制序列
    std::vector<TrajectoryPoint> states;
    // 密集配点缓存
    std::vector<BSplineSmoother::DensePointData> dense_points;
    // 该段运动方向
    Direction direction{Direction::UNKNOWN};
    // 速度规划的段内时刻，手工输入可省略
    std::vector<double> times;
};

// 自适应重采样结果
struct AdaptiveResamplerResult {
    bool success = false;
    std::string status_msg;
    // 最终固定维数打靶点序列
    std::vector<TrajectoryPoint> points;
    // 时间步长数组
    std::vector<double> delta_t;
    // 最终固化维度
    int final_dimension = 0;
    // 与步长一一对应，行驶取±1，停车取0
    std::vector<int> interval_directions;
};

// 轨迹自适应重采样与维数固化器。
class AdaptiveResampler {
   public:
    explicit AdaptiveResampler(const AdaptiveResamplerConfig& config);
    // 对多段密集序列执行自适应重采样与维数固化。
    AdaptiveResamplerResult resample(
        const std::vector<AdaptiveResamplerSegmentInput>& segments,
        const VehicleParams& vehicle_params,
        double initial_steer_angle = 0.0) const;

   protected:
    // 验证输入合法性
    void validateInputs(
        const std::vector<AdaptiveResamplerSegmentInput>& segments,
        const VehicleParams& vehicle_params) const;
    // 按密度抽取行驶样本并恢复时间，保留起停边界
    AdaptiveResamplerResult sampleMotion(
        const AdaptiveResamplerSegmentInput& segment, int count,
        const VehicleParams& vehicle) const;
    // 生成包含两端的停车参考，换挡与打轮分别计时
    AdaptiveResamplerResult sampleStop(const TrajectoryPoint& start,
                                       double target, bool shift,
                                       double rate) const;
    // 构建段内信息密度函数
    std::vector<double> computeDensityFunction(
        const AdaptiveResamplerSegmentInput& segment,
        const VehicleParams& vehicle_params) const;
    // 梯形积分求 CDF
    std::vector<double> integrateCdf(const std::vector<double>& s,
                                     const std::vector<double>& rho) const;

   protected:
    // 网格预算与停车能力
    AdaptiveResamplerConfig config_;
};
}  // namespace apa_post_processor
