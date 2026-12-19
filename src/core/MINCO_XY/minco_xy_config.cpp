#include "minco_xy_config.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace apa_post_processor {
namespace {
// 校验字段为正有限值，非法抛 std::invalid_argument
void RequirePositive(double value, const char* name) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须为正有限值");
    }
}
// 校验字段为非负有限值（权重与正则化常数允许零）
void RequireNonNegative(double value, const char* name) {
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须为非负有限值");
    }
}
}  // namespace

void MincoXyConfig::validate() const {
    // 轨迹表示与前端解析
    RequirePositive(creep_speed, "蠕行速度");
    RequirePositive(nominal_piece_duration, "标称片时长");
    RequirePositive(min_piece_arc, "单片最小弧长");
    RequirePositive(min_piece_duration, "片时长下限");
    // 运动学几何与动力学极限（曲率上限由 tan(δ_max)/L 派生，故 δ_max
    // 必须严格小于 90° 以保证曲率上限有限）
    RequirePositive(wheelbase, "轴距");
    RequirePositive(max_velocity, "纵向速度上限");
    RequirePositive(max_acceleration, "纵向加速度上限");
    RequirePositive(max_lateral_acceleration, "侧向加速度上限");
    RequirePositive(max_steer_angle, "前轮最大转角");
    if (max_steer_angle >= 0.5 * M_PI) {
        throw std::invalid_argument("前轮最大转角必须小于 90°");
    }
    RequirePositive(max_steer_rate, "方向盘打角速度上限");
    // 可行性罚的数值与聚合参数
    RequireNonNegative(epsilon_g, "分母正则化常数");
    if (feasibility_penalty_form != 0 && feasibility_penalty_form != 1) {
        throw std::invalid_argument(
            "可行性判据形态必须为 0（比值）或 1（乘法）");
    }
    RequirePositive(l1_boundary, "L1 罚分界点");
    if (feasibility_sample_intervals < 1) {
        throw std::invalid_argument("每片梯形积分子区间数必须不小于 1");
    }
    RequireNonNegative(weight_velocity, "速度约束权重");
    RequireNonNegative(weight_tangential_accel, "纵向加速度约束权重");
    RequireNonNegative(weight_normal_accel, "侧向加速度约束权重");
    RequireNonNegative(weight_curvature, "曲率约束权重");
    RequireNonNegative(weight_steer_rate, "转向速率约束权重");
    RequireNonNegative(weight_steer_spatial_rate, "空间转向梯度约束权重");
    // ESDF 双重安全惩罚（双标准语义与既有路径同口径）
    RequireNonNegative(margin_safe, "硬安全边界");
    RequireNonNegative(margin_comf, "舒适缓冲边界");
    if (margin_comf <= margin_safe) {
        throw std::invalid_argument("舒适缓冲边界必须大于硬安全边界");
    }
    RequireNonNegative(weight_safe, "硬安全层罚权重");
    RequireNonNegative(weight_comf, "舒适层罚权重");
    // 主求解器：时间正则权重与两个告警阈值
    RequireNonNegative(weight_time, "时间正则权重");
    RequirePositive(duration_warning_threshold, "段时长健康告警阈值");
    RequirePositive(condition_warning_threshold, "块条件数告警阈值");
    // L-BFGS 参数（与既有路径同一套校验约定：阈值正、ftol∈(0,0.5)、
    // ftol<wolfe<1、线搜索编号 1~3；past/delta 为参考实现同款的目标变化
    // 判据参数，past=0 表示关闭该判据）
    if (solver_lbfgs_max_iterations <= 0 || solver_lbfgs_epsilon <= 0.0 ||
        solver_lbfgs_epsilon_rel < 0.0 || solver_lbfgs_past < 0 ||
        solver_lbfgs_delta < 0.0 ||
        !std::isfinite(solver_lbfgs_delta) ||
        !(solver_lbfgs_min_step > 0.0) ||
        !std::isfinite(solver_lbfgs_min_step) || solver_lbfgs_m <= 0 ||
        solver_lbfgs_max_linesearch <= 0 ||
        solver_lbfgs_max_restarts < 0 ||
        solver_lbfgs_linesearch_algo < 1 ||
        solver_lbfgs_linesearch_algo > 3 || solver_lbfgs_ftol <= 0.0 ||
        solver_lbfgs_ftol >= 0.5 ||
        solver_lbfgs_wolfe <= solver_lbfgs_ftol ||
        solver_lbfgs_wolfe >= 1.0) {
        throw std::invalid_argument("L-BFGS 参数非法");
    }
    // 机动融化与换挡停驻：两个修剪阈值正有限；停驻时长必须为正——零时长
    // 的停驻点会被输出去重吸收（Δt=0 且 Δp=0），与停驻段识别/窗口计数
    // 口径冲突，属"合法但必失败"的配置形态；斜坡加速度正且不超方向
    // 分离上限（加速侧 max_accel、减速侧 |max_decel|）、容差与步长正有限、
    // 输出采样步长与拼接窗口正
    RequirePositive(melt_gear_distance_threshold, "修剪距离阈值");
    RequirePositive(melt_through_angle_threshold, "修剪通过方向阈值");
    RequirePositive(shift_dwell_duration, "换挡停驻时长");
    RequirePositive(shift_ramp_accel, "换挡斜坡加速度");
    RequirePositive(max_accel, "纵向加速度上限（加速侧）");
    if (!(max_decel < 0.0) || !std::isfinite(max_decel)) {
        throw std::invalid_argument("纵向加速度下限（减速侧）必须为负有限值");
    }
    if (shift_ramp_accel > std::min(max_accel, std::abs(max_decel))) {
        throw std::invalid_argument(
            "换挡斜坡加速度不得超过方向分离的加速度上限");
    }
    RequirePositive(dwell_scan_step, "换挡斜坡扫描步长");
    RequirePositive(dwell_root_residual_tolerance, "换挡斜坡残差容差");
    RequirePositive(dwell_speed_tolerance, "换挡窗口速度连续容差");
    if (dwell_max_root_iterations <= 0) {
        throw std::invalid_argument("换挡斜坡求根迭代上限必须为正");
    }
    RequirePositive(output_spatial_step, "输出空间采样步长");
    RequirePositive(output_temporal_step, "输出时间采样步长");
    RequirePositive(splice_blend_arc, "拼接微调窗口弧长");
    // 换挡邻域几何前置重塑（机制先行参数）
    if (cusp_reshape_enabled != 0 && cusp_reshape_enabled != 1) {
        throw std::invalid_argument(
            "换挡邻域重塑开关必须为 0（关）或 1（开）");
    }
    if (!std::isfinite(cusp_reshape_kappa_ratio) ||
        cusp_reshape_kappa_ratio <= 0.0 || cusp_reshape_kappa_ratio > 1.0) {
        throw std::invalid_argument("换挡邻域重塑曲率上限比必须落在 (0, 1]");
    }
    RequirePositive(cusp_reshape_probe_arc, "换挡邻域探针窗口弧长");
    RequirePositive(cusp_reshape_max_window_arc, "换挡邻域扩窗上限弧长");
    if (cusp_reshape_max_window_arc < cusp_reshape_probe_arc) {
        throw std::invalid_argument(
            "换挡邻域扩窗上限不得小于探针窗口弧长");
    }
    RequirePositive(cusp_reshape_max_deviation, "换挡邻域重塑允许偏离");
}
}  // namespace apa_post_processor
