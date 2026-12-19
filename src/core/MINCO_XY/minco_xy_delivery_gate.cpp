#include "minco_xy_delivery_gate.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "../NMPC/vehicle_circle_geometry.h"

namespace apa_post_processor {
namespace {
// 角度归一化到 (-π, π]
double WrapAngle(double angle) {
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle <= -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}
// 校验字段为正有限值，非法抛 std::invalid_argument
void RequirePositive(double value, const char* name) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须为正有限值");
    }
}
// 校验字段为非负有限值，非法抛 std::invalid_argument
void RequireNonNegative(double value, const char* name) {
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须为非负有限值");
    }
}
// 斜坡点识别容差 (rad/s²)：斜坡点的加速度为构造值，多项式侧加速度
// 精确等于该值属测度零事件，按严格小容差匹配即可
constexpr double kRampAccelMatchTolerance = 1e-9;
// 斜坡走查弧长界限的数值宽容 (m)：斜坡点按构造落在
// [cusp−decel_arc, cusp] / [cusp, cusp+accel_arc] 内，界限只吸收
// 浮点装配误差
constexpr double kRampArcTolerance = 1e-6;
// 识别出的停驻段（交付轨迹上连续 |v|≤ε 的点列）
struct DwellRun {
    // 段起点下标（含）
    std::size_t begin{0};
    // 段终点下标（不含）
    std::size_t end{0};
    // 段时长 (s)：段内首末点时间戳差
    double duration{0.0};
};
// 识别停驻段：交付轨迹上连续满足 |v|≤ε 的点列；不足 T_shift 的段不
// 计入（换挡停驻窗口必须真实停稳，短毛刺不计为窗口）
std::vector<DwellRun> FindDwellRuns(const Trajectory& trajectory,
                                    double v_epsilon, double min_duration) {
    std::vector<DwellRun> runs;
    std::size_t index = 0;
    while (index < trajectory.size()) {
        if (std::abs(trajectory[index].getV()) > v_epsilon) {
            ++index;
            continue;
        }
        const std::size_t begin = index;
        while (index < trajectory.size() &&
               std::abs(trajectory[index].getV()) <= v_epsilon) {
            ++index;
        }
        DwellRun run;
        run.begin = begin;
        run.end = index;
        run.duration =
            trajectory[index - 1].getT() - trajectory[begin].getT();
        if (run.duration >= min_duration) {
            runs.push_back(run);
        }
    }
    return runs;
}
// 逐点累计折线弧长 (m)：验证网格与斜坡剖面律的距离基准
std::vector<double> AccumulateArc(const Trajectory& trajectory) {
    std::vector<double> arcs;
    arcs.reserve(trajectory.size());
    double arc = 0.0;
    arcs.push_back(arc);
    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        arc += std::hypot(trajectory[i].x - trajectory[i - 1].x,
                          trajectory[i].y - trajectory[i - 1].y);
        arcs.push_back(arc);
    }
    return arcs;
}
}  // namespace

void MincoXyDeliveryGateConfig::validate() const {
    RequirePositive(spatial_step, "验证网格空间步长");
    RequirePositive(temporal_step, "验证网格时间步长");
    RequirePositive(cusp_spatial_step, "换挡邻域加密空间步长");
    RequireNonNegative(cusp_neighborhood_arc, "换挡邻域弧长");
    RequireNonNegative(max_collision_depth, "碰撞侵入质量门");
    RequireNonNegative(terminal_position_tolerance, "终点位置容差");
    RequireNonNegative(terminal_heading_tolerance_deg, "终点航向容差");
    RequireNonNegative(dwell_speed_epsilon, "停驻判定速率阈值");
    RequireNonNegative(dwell_steer_tolerance, "停驻段转角容差");
    RequireNonNegative(dwell_steer_rate_tolerance, "停驻段转向速率容差");
    RequireNonNegative(dwell_position_tolerance, "停驻段位置容差");
    RequireNonNegative(dwell_heading_tolerance, "停驻段航向容差");
    RequireNonNegative(dwell_duration_tolerance, "停驻时长数值宽容");
    RequireNonNegative(ramp_profile_tolerance, "斜坡剖面律容差");
    RequireNonNegative(kinematic_cap_ratio_tolerance, "动力学上限相对容差");
}

MincoXyDeliveryGate::MincoXyDeliveryGate(
    const MincoXyConfig& config,
    const MincoXyDeliveryGateConfig& gate_config)
    : config_(config), gate_config_(gate_config) {
    config_.validate();
    gate_config_.validate();
}

const MincoXyConfig& MincoXyDeliveryGate::config() const { return config_; }

const MincoXyDeliveryGateConfig& MincoXyDeliveryGate::gateConfig() const {
    return gate_config_;
}

MincoXyDeliveryGateResult MincoXyDeliveryGate::validate(
    const Trajectory& delivered,
    const std::vector<MincoXyDwellWindow>& dwell_windows,
    const TrajectoryPoint& goal, const ESDFMap& esdf_map,
    const VehicleFootprintModel& footprint_model) const {
    MincoXyDeliveryGateResult result;
    if (delivered.empty()) {
        result.failures.push_back("轨迹为空，无可验证内容");
        return result;
    }
    // 有限值检查（先于一切数值判据）：任一状态量非有限即不可交付
    for (std::size_t i = 0; i < delivered.size(); ++i) {
        const TrajectoryPoint& point = delivered[i];
        if (!point.hasT() || !point.hasV() || !point.hasA() ||
            !point.hasDelta() || !point.hasDeltaDot()) {
            std::ostringstream oss;
            oss << "轨迹缺少运动学字段: 点 " << i;
            result.failures.push_back(oss.str());
            return result;
        }
        const bool finite = std::isfinite(point.x) && std::isfinite(point.y) &&
                            std::isfinite(point.theta) &&
                            std::isfinite(point.getT()) &&
                            std::isfinite(point.getV()) &&
                            std::isfinite(point.getA()) &&
                            std::isfinite(point.getDelta()) &&
                            std::isfinite(point.getDeltaDot());
        if (!finite) {
            std::ostringstream oss;
            oss << "轨迹含非有限状态量: 点 " << i;
            result.failures.push_back(oss.str());
            return result;
        }
    }
    // 时间戳严格递增（重定时映射与采样装配的共同前提）
    for (std::size_t i = 1; i < delivered.size(); ++i) {
        if (!(delivered[i].getT() > delivered[i - 1].getT())) {
            std::ostringstream oss;
            oss << "时间戳非严格递增: 点 " << i;
            result.failures.push_back(oss.str());
            return result;
        }
    }
    // 交付轨迹逐点弧长（验证网格与斜坡距离基准）
    const std::vector<double> arcs = AccumulateArc(delivered);
    // 停驻段识别与窗口数量核对：每个保留的换挡窗口对应一段真实停驻
    const double min_dwell_duration =
        config_.shift_dwell_duration - gate_config_.dwell_duration_tolerance;
    const std::vector<DwellRun> runs = FindDwellRuns(
        delivered, gate_config_.dwell_speed_epsilon, min_dwell_duration);
    result.dwell_run_count = static_cast<int>(runs.size());
    if (runs.size() != dwell_windows.size()) {
        std::ostringstream oss;
        oss << "停驻段数量与窗口元数据不符: 识别 " << runs.size()
            << " 段（不足 T_shift=" << config_.shift_dwell_duration
            << "s 的短停驻不计入），元数据 " << dwell_windows.size()
            << " 个窗口";
        result.failures.push_back(oss.str());
        return result;
    }
    // 逐窗口契约：停驻段构造值、窗口两端航向连续、可括根条件复算、
    // 斜坡剖面律复算（v²≈2·a_side·d_cusp）
    for (std::size_t w = 0; w < dwell_windows.size(); ++w) {
        const MincoXyDwellWindow& window = dwell_windows[w];
        const DwellRun& run = runs[w];
        const auto fail_window = [&result, w](const std::string& detail) {
            std::ostringstream oss;
            oss << "停驻窗口 " << w << " 契约违背: " << detail;
            result.failures.push_back(oss.str());
        };
        // 元数据合理性：斜坡弧长/幅值/边界速率必须为正（运行时不可能为
        // 负，属防御性核对）
        if (!(window.decel_arc > 0.0) || !(window.accel_arc > 0.0) ||
            !(window.decel_ramp_accel > 0.0) ||
            !(window.accel_ramp_accel > 0.0) ||
            !(window.decel_entry_speed >= 0.0) ||
            !(window.accel_exit_speed >= 0.0)) {
            fail_window("斜坡元数据非正");
            continue;
        }
        // 停驻段构造值判定：位置与航向恒定、δ≡δ_cusp（换挡边界加速度
        // 自由化后停驻保持转向角，元数据 dwell_delta 为独立复验基准）、
        // δ̇≡0（验证其被正确写入而非留空/NaN），时长下限由停驻段识别口径
        // 保证
        bool construction_ok = true;
        const double cusp_x = delivered[run.begin].x;
        const double cusp_y = delivered[run.begin].y;
        const double cusp_theta = delivered[run.begin].theta;
        for (std::size_t i = run.begin; i < run.end; ++i) {
            const TrajectoryPoint& point = delivered[i];
            const double position_offset =
                std::hypot(point.x - cusp_x, point.y - cusp_y);
            if (position_offset > gate_config_.dwell_position_tolerance ||
                std::abs(WrapAngle(point.theta - cusp_theta)) >
                    gate_config_.dwell_heading_tolerance ||
                std::abs(point.getDelta() - window.dwell_delta) >
                    gate_config_.dwell_steer_tolerance ||
                std::abs(point.getDeltaDot()) >
                    gate_config_.dwell_steer_rate_tolerance) {
                construction_ok = false;
                break;
            }
        }
        if (!construction_ok) {
            fail_window(
                "停驻段构造值不符（应 θ 恒定、δ≡δ_cusp、δ̇≡0、位置固定）");
        }
        // 窗口两端与停驻段的航向连续（θ 恒为 cusp 共享航向）。
        if (run.begin == 0 || run.end >= delivered.size()) {
            fail_window("停驻段位于轨迹端点，缺少相邻斜坡段");
            continue;
        }
        // 换挡边界加速度自由化后 κ(cusp) 不再为零：斜坡端点与停驻段首末
        // 点的航向差含"物理曲率 × 点距"的连续变化量——契约容差为
        // κ_max·(1+相对容差)·Δs + 构造误差容差：Δθ 超过物理可连续幅度
        // 才判不连续（构造错误），物理曲率引起的渐变不算
        const double kappa_max_gate =
            std::tan(config_.max_steer_angle) / config_.wheelbase;
        const double heading_cap_ratio =
            1.0 + gate_config_.kinematic_cap_ratio_tolerance;
        const double heading_before =
            std::abs(WrapAngle(delivered[run.begin - 1].theta - cusp_theta));
        const double heading_after =
            std::abs(WrapAngle(delivered[run.end].theta - cusp_theta));
        const double heading_tolerance_before =
            kappa_max_gate * heading_cap_ratio *
                (arcs[run.begin] - arcs[run.begin - 1]) +
            gate_config_.dwell_heading_tolerance;
        const double heading_tolerance_after =
            kappa_max_gate * heading_cap_ratio *
                (arcs[run.end] - arcs[run.end - 1]) +
            gate_config_.dwell_heading_tolerance;
        if (heading_before > heading_tolerance_before ||
            heading_after > heading_tolerance_after) {
            fail_window("窗口两端航向与停驻段不连续");
        }
        // 可括根条件复算：新剖面边界速率必须等于 √(2·a_side·arc_side)
        // （该式即斜坡边界速度连续条件，记录速率取自原多项式在同一弧长
        // 处的精确求值）
        const double expected_decel =
            std::sqrt(2.0 * window.decel_ramp_accel * window.decel_arc);
        const double expected_accel =
            std::sqrt(2.0 * window.accel_ramp_accel * window.accel_arc);
        if (std::abs(expected_decel - window.decel_entry_speed) >
                config_.dwell_speed_tolerance ||
            std::abs(expected_accel - window.accel_exit_speed) >
                config_.dwell_speed_tolerance) {
            std::ostringstream oss;
            oss << "窗口边界速率与可括根条件不符: 减速侧 |"
                << expected_decel << " − " << window.decel_entry_speed
                << "|、加速侧 |" << expected_accel << " − "
                << window.accel_exit_speed << "|";
            fail_window(oss.str());
        }
        // 斜坡剖面律复算：v² ≈ 2·a_side·d_cusp（d_cusp 为沿交付折线从
        // cusp 累计到该点的距离），验证交付轨迹的速率确实按重定时映射
        // 重算而非沿用原多项式时间导数
        const double cusp_arc = arcs[run.begin];
        const auto check_side = [&](std::size_t index,
                                    double ramp_accel) -> bool {
            const double distance = std::abs(arcs[index] - cusp_arc);
            const double speed = std::abs(delivered[index].getV());
            return std::abs(speed * speed - 2.0 * ramp_accel * distance) <=
                   gate_config_.ramp_profile_tolerance;
        };
        // 走查以本侧记录弧长为界（而非仅靠 |a| 匹配）：相邻窗口在共中段
        // 双饱和且斜坡幅值相等时，|a| 匹配会越过接缝走查相邻窗口的斜坡、
        // 以本窗 cusp 为基准复算必误报；弧长界限与本窗斜坡发射区间
        // [cusp−decel_arc, cusp] / [cusp, cusp+accel_arc] 严格对应
        const double decel_arc_limit =
            cusp_arc - window.decel_arc - kRampArcTolerance;
        const double accel_arc_limit =
            cusp_arc + window.accel_arc + kRampArcTolerance;
        bool ramp_ok = true;
        std::size_t decel_count = 0;
        for (std::size_t i = run.begin; i-- > 0;) {
            if (arcs[i] < decel_arc_limit) {
                break;
            }
            if (std::abs(std::abs(delivered[i].getA()) -
                         window.decel_ramp_accel) >
                kRampAccelMatchTolerance) {
                break;
            }
            ++decel_count;
            if (!check_side(i, window.decel_ramp_accel)) {
                ramp_ok = false;
                break;
            }
        }
        if (ramp_ok) {
            for (std::size_t i = run.end; i < delivered.size(); ++i) {
                if (arcs[i] > accel_arc_limit) {
                    break;
                }
                if (std::abs(std::abs(delivered[i].getA()) -
                             window.accel_ramp_accel) >
                    kRampAccelMatchTolerance) {
                    break;
                }
                if (!check_side(i, window.accel_ramp_accel)) {
                    ramp_ok = false;
                    break;
                }
            }
        }
        if (decel_count == 0) {
            fail_window("减速斜坡采样点缺失");
        } else if (!ramp_ok) {
            fail_window("斜坡剖面律 v²≈2·a·d 不成立");
        }
    }
    // 换挡邻域集合（沿弧长距任一停驻段不超过阈值的点对）：邻域内按
    // 加密空间步长细分，防止低速率窗口内的几何明细被粗网格跳过
    std::vector<double> cusp_arcs;
    cusp_arcs.reserve(runs.size());
    for (const DwellRun& run : runs) {
        cusp_arcs.push_back(arcs[run.begin]);
    }
    // 稠密独立验证网格：逐点对按"空间 ≤ spatial_step 与时间 ≤
    // temporal_step 取更密者"细分，换挡邻域再叠加 cusp_spatial_step
    const auto interpolate = [&delivered](std::size_t first, std::size_t second,
                                          double ratio) {
        const TrajectoryPoint& a = delivered[first];
        const TrajectoryPoint& b = delivered[second];
        TrajectoryPoint point(a.x + ratio * (b.x - a.x),
                              a.y + ratio * (b.y - a.y),
                              a.theta +
                                  ratio * WrapAngle(b.theta - a.theta));
        point.setT(a.getT() + ratio * (b.getT() - a.getT()));
        point.setV(a.getV() + ratio * (b.getV() - a.getV()));
        point.setA(a.getA() + ratio * (b.getA() - a.getA()));
        point.setDelta(a.getDelta() + ratio * (b.getDelta() - a.getDelta()));
        point.setDeltaDot(a.getDeltaDot() +
                          ratio * (b.getDeltaDot() - a.getDeltaDot()));
        return point;
    };
    const auto in_cusp_neighborhood = [&cusp_arcs, &arcs,
                                       this](std::size_t first,
                                             std::size_t second) {
        for (const double cusp_arc : cusp_arcs) {
            const double distance =
                std::min(std::abs(arcs[first] - cusp_arc),
                         std::abs(arcs[second] - cusp_arc));
            if (distance <= gate_config_.cusp_neighborhood_arc) {
                return true;
            }
        }
        return false;
    };
    const double wheelbase = config_.wheelbase;
    const auto outer_circles =
        vehicle_circle_geometry::ExtractLocalCircleCenters(
            footprint_model, CircleType::OUTER);
    const double outer_radius = footprint_model.getOuterRadius();
    bool speed_reported = false;
    bool accel_reported = false;
    bool steer_reported = false;
    bool steer_rate_reported = false;
    bool lateral_reported = false;
    bool collision_reported = false;
    int grid_points = 0;
    // 动力学上限的容差阈值：上限 × (1 + 相对容差)
    const double cap_ratio = 1.0 + gate_config_.kinematic_cap_ratio_tolerance;
    const double speed_limit = config_.max_velocity * cap_ratio;
    const double accel_limit = config_.max_accel * cap_ratio;
    const double decel_limit = config_.max_decel * cap_ratio;
    const double near_zero_accel_limit =
        std::max(std::abs(config_.max_decel), config_.max_accel) * cap_ratio;
    const double steer_limit = config_.max_steer_angle * cap_ratio;
    const double steer_rate_limit = config_.max_steer_rate * cap_ratio;
    const double lateral_limit =
        config_.max_lateral_acceleration * cap_ratio;
    const auto check_grid_point = [&](const TrajectoryPoint& point) {
        ++grid_points;
        const double speed = point.getV();
        result.max_speed = std::max(result.max_speed, std::abs(speed));
        result.max_steer =
            std::max(result.max_steer, std::abs(point.getDelta()));
        result.max_steer_rate =
            std::max(result.max_steer_rate, std::abs(point.getDeltaDot()));
        result.max_accel_abs =
            std::max(result.max_accel_abs, std::abs(point.getA()));
        if (std::abs(speed) > speed_limit && !speed_reported) {
            speed_reported = true;
            std::ostringstream oss;
            oss << "速率幅值 " << std::abs(speed) << " m/s 超过上限 "
                << config_.max_velocity << " m/s（幅值门，倒车同检）";
            result.failures.push_back(oss.str());
        }
        // 纵向加速度方向相对门：η·a ∈ [max_decel, max_accel]（η 为
        // 行驶方向签名 = sign(v)）；近零速点（停驻段邻域）按幅值上限核对
        if (std::abs(speed) > gate_config_.dwell_speed_epsilon) {
            const double signed_accel =
                (speed > 0.0) ? point.getA() : -point.getA();
            if ((signed_accel > accel_limit ||
                 signed_accel < decel_limit) &&
                !accel_reported) {
                accel_reported = true;
                std::ostringstream oss;
                oss << "纵向加速度 " << point.getA()
                    << " m/s² 超过方向分离上限 [max_decel="
                    << config_.max_decel << ", max_accel="
                    << config_.max_accel << "]（η·a=" << signed_accel << "）";
                result.failures.push_back(oss.str());
            }
        } else if (std::abs(point.getA()) > near_zero_accel_limit &&
                   !accel_reported) {
            accel_reported = true;
            result.failures.push_back("近零速点纵向加速度幅值超限");
        }
        if (std::abs(point.getDelta()) > steer_limit && !steer_reported) {
            steer_reported = true;
            std::ostringstream oss;
            oss << "前轮转角 " << point.getDelta() << " rad 超过上限 "
                << config_.max_steer_angle << " rad";
            result.failures.push_back(oss.str());
        }
        if (std::abs(point.getDeltaDot()) > steer_rate_limit &&
            !steer_rate_reported) {
            steer_rate_reported = true;
            std::ostringstream oss;
            oss << "转向速率 " << point.getDeltaDot() << " rad/s 超过对称门 "
                << config_.max_steer_rate << " rad/s";
            result.failures.push_back(oss.str());
        }
        const double lateral_accel =
            speed * speed * std::tan(point.getDelta()) / wheelbase;
        if (std::abs(lateral_accel) > lateral_limit && !lateral_reported) {
            lateral_reported = true;
            std::ostringstream oss;
            oss << "侧向加速度 " << lateral_accel << " m/s² 超过上限 "
                << config_.max_lateral_acceleration << " m/s²";
            result.failures.push_back(oss.str());
        }
        const double cos_theta = std::cos(point.theta);
        const double sin_theta = std::sin(point.theta);
        for (const Eigen::Vector2d& local : outer_circles) {
            const double wx =
                point.x + local.x() * cos_theta - local.y() * sin_theta;
            const double wy =
                point.y + local.x() * sin_theta + local.y() * cos_theta;
            const double intrusion = outer_radius - esdf_map.getDist(wx, wy);
            if (intrusion > result.max_intrusion_depth) {
                result.max_intrusion_depth = intrusion;
            }
            if (intrusion > gate_config_.max_collision_depth &&
                !collision_reported) {
                collision_reported = true;
                std::ostringstream oss;
                oss << "碰撞侵入 " << intrusion
                    << " m 超过质量门 " << gate_config_.max_collision_depth
                    << " m（圆心 " << wx << ", " << wy << "）";
                result.failures.push_back(oss.str());
            }
        }
    };
    check_grid_point(delivered.front());
    for (std::size_t i = 0; i + 1 < delivered.size(); ++i) {
        const double chord = std::hypot(delivered[i + 1].x - delivered[i].x,
                                        delivered[i + 1].y - delivered[i].y);
        const double delta_time =
            delivered[i + 1].getT() - delivered[i].getT();
        double count = std::max(
            {1.0, std::ceil(chord / gate_config_.spatial_step),
             std::ceil(delta_time / gate_config_.temporal_step)});
        if (in_cusp_neighborhood(i, i + 1)) {
            count = std::max(
                count, std::ceil(chord / gate_config_.cusp_spatial_step));
        }
        const int subdivisions = static_cast<int>(count);
        for (int k = 1; k <= subdivisions; ++k) {
            check_grid_point(interpolate(
                i, i + 1, static_cast<double>(k) / subdivisions));
        }
    }
    result.grid_point_count = grid_points;
    // 终点位置与航向：消元硬边界应精确，复验确认修剪/拼接未扰动
    const TrajectoryPoint& final_point = delivered.back();
    result.terminal_position_error =
        std::hypot(final_point.x - goal.x, final_point.y - goal.y);
    result.terminal_heading_error_deg =
        std::abs(std::remainder(final_point.theta - goal.theta, 2.0 * M_PI)) *
        180.0 / M_PI;
    if (result.terminal_position_error >
        gate_config_.terminal_position_tolerance) {
        std::ostringstream oss;
        oss << "终点位置误差 " << result.terminal_position_error
            << " m 超过容差 " << gate_config_.terminal_position_tolerance
            << " m";
        result.failures.push_back(oss.str());
    }
    if (result.terminal_heading_error_deg >
        gate_config_.terminal_heading_tolerance_deg) {
        std::ostringstream oss;
        oss << "终点航向误差 " << result.terminal_heading_error_deg
            << "° 超过容差 " << gate_config_.terminal_heading_tolerance_deg
            << "°";
        result.failures.push_back(oss.str());
    }
    result.passed = result.failures.empty();
    return result;
}
}  // namespace apa_post_processor
