#include "ilqr_delivery.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "../NMPC/vehicle_circle_geometry.h"

namespace apa_post_processor {
namespace {
// 一阶量除以倍率，二阶量除以倍率平方，几何与转角不变。
void Stretch(Trajectory& trajectory, double scale) {
    if (scale == 1.0) {
        return;
    }
    for (auto& point : trajectory) {
        point.setT(point.getT() * scale);
        point.setV(point.getV() / scale);
        point.setA(point.getA() / (scale * scale));
        point.setDeltaDot(point.getDeltaDot() / scale);
    }
}

// 将各窗口的时长要求扩展到相邻区间，重叠处取较大倍率。
// 过渡带采用端点斜率为零的三次插值，宽度以原时间计。
void BuildStretch(const std::vector<iLQRSeamPlan>& windows,
                  const std::vector<iLQRSeamReport>& reports, double dt,
                  double width, std::vector<double>& scales) {
    std::fill(scales.begin(), scales.end(), 1.0);
    for (std::size_t j = 0; j < windows.size(); ++j) {
        const auto left = windows[j].window_begin;
        const auto right = windows[j].window_end;
        const double duration = (right - left) * dt;
        // 时间戳累加后再相减会损失末位，向上预留一纳秒。
        const double required = reports[j].t_dwell + 1e-9;
        if (required <= duration || left == right) {
            continue;
        }
        const auto span = static_cast<std::size_t>(std::ceil(width / dt));
        const auto first = left > span ? left - span : 0;
        const auto last = std::min(right + span, scales.size() - 1);
        const double amplitude = required / duration - 1.0;
        for (std::size_t k = first; k <= last; ++k) {
            const auto steps = k < left ? left - k : (k > right ? k - right : 0);
            const double z = std::min(1.0, steps * dt / width);
            const double blend = (1.0 - z) * (1.0 - z) * (1.0 + 2.0 * z);
            scales[k] = std::max(scales[k], 1.0 + amplitude * blend);
        }
    }
}

// 在原节点上积分时钟，按链式法则同步速度、加速度和转角速率。
void ApplyClock(const iLQRAlignedVec<iLQRState>& states, double dt,
                const std::vector<double>& scales, Trajectory& output) {
    double time = 0.0;
    for (std::size_t i = 0; i < states.size(); ++i) {
        const auto& x = states[i];
        const double scale = scales[i];
        if (i > 0) {
            time += dt * 0.5 * (scales[i - 1] + scale);
        }
        const auto lo = i == 0 ? 0 : i - 1;
        const auto hi = std::min(i + 1, states.size() - 1);
        const double slope = (scales[hi] - scales[lo]) / ((hi - lo) * dt);
        auto& point = output[i];
        point.setT(time);
        point.setV(x(ILQR_IDX_V) / scale);
        point.setA((x(ILQR_IDX_A) - point.getV() * slope) / (scale * scale));
        point.setDeltaDot(x(ILQR_IDX_OMEGA) / scale);
    }
}

// 栅格半对角线补足障碍面积。双线性插值额外的距离平方误差至多为
// 两轴插值方差之和，即半对角线的平方。无法排除相交时四分车身区域。
bool ClearsCells(const ESDFMap& map, const Eigen::Vector2d& center,
                 const Eigen::Vector2d& along, const Eigen::Vector2d& side,
                 double radius, double half_diagonal, int depth) {
    const double distance = map.getDist(center.x(), center.y());
    if (distance > std::hypot(radius + half_diagonal, half_diagonal)) {
        return true;
    }
    if (depth == 0 || !(distance > 0.0)) {
        return false;
    }
    for (const double i : {-0.5, 0.5}) {
        for (const double j : {-0.5, 0.5}) {
            if (!ClearsCells(map, center + i * along + j * side, 0.5 * along,
                             0.5 * side, 0.5 * radius, half_diagonal,
                             depth - 1)) {
                return false;
            }
        }
    }
    return true;
}
}

// 首遍间隙在半格对角线内时不允许进一步压缩。更远处保留整格避障余量。
// 外圆无法直接判定时，细分它覆盖的车身矩形，深度用尽保留首遍。
bool PreservesClearance(const Trajectory& original, const Trajectory& candidate,
                        const VehicleParams& car, const ESDFMap& map,
                        const VehicleFootprintModel& footprint) {
    if (original.empty() || candidate.empty()) {
        return false;
    }
    const auto centers = vehicle_circle_geometry::ExtractLocalCircleCenters(
        footprint, CircleType::OUTER);
    const double radius = footprint.getOuterRadius();
    const double cell = map.getResolution() / std::sqrt(2.0);
    double required = radius + cell;
    for (const auto& point : original.points()) {
        const Eigen::Rotation2Dd turn(point.theta);
        for (const auto& offset : centers) {
            const Eigen::Vector2d center =
                Eigen::Vector2d(point.x, point.y) + turn * offset;
            required = std::min(required, map.getDist(center.x(), center.y()));
        }
    }
    const auto rows = footprint.getOuterRowNum();
    const auto columns = centers.size() / rows;
    const double limit = std::hypot(radius + cell, cell);
    for (const auto& point : candidate.points()) {
        const Eigen::Rotation2Dd turn(point.theta);
        for (const auto& offset : centers) {
            const Eigen::Vector2d center =
                Eigen::Vector2d(point.x, point.y) + turn * offset;
            const double distance = map.getDist(center.x(), center.y());
            if (!(distance >= required)) {
                return false;
            }
            if (distance <= limit &&
                !ClearsCells(
                    map, center,
                    turn * Eigen::Vector2d(car.length / (2 * columns), 0),
                    turn * Eigen::Vector2d(0, car.width / (2 * rows)), radius,
                    cell, 4)) {
                return false;
            }
        }
    }
    return true;
}

DeliveryPeaks MeasureDelivery(const Trajectory& trajectory) {
    DeliveryPeaks peaks;
    if (trajectory.size() < 2) {
        return peaks;
    }
    double previous_dt = 0.0;
    double previous_accel = 0.0;
    double previous_rate = 0.0;
    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        const auto& point = trajectory[i];
        if (!point.hasT() || !point.hasV() || !point.hasA() ||
            !point.hasDelta() || !point.hasDeltaDot() ||
            !std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.theta) || !std::isfinite(point.getT()) ||
            !std::isfinite(point.getV()) || !std::isfinite(point.getA()) ||
            !std::isfinite(point.getDelta()) || !std::isfinite(point.getDeltaDot())) {
            return peaks;
        }
        peaks.speed = std::max(peaks.speed, std::abs(point.getV()));
        peaks.acceleration = std::max(peaks.acceleration, std::abs(point.getA()));
        peaks.steer = std::max(peaks.steer, std::abs(point.getDelta()));
        peaks.rate = std::max(peaks.rate, std::abs(point.getDeltaDot()));
        if (i == 0) {
            continue;
        }
        const auto& prev = trajectory[i - 1];
        const double dt = point.getT() - prev.getT();
        if (!(dt > 0.0) || !std::isfinite(dt)) {
            return peaks;
        }
        peaks.max_dt = std::max(peaks.max_dt, dt);
        const double accel = (point.getV() - prev.getV()) / dt;
        const double rate = (point.getDelta() - prev.getDelta()) / dt;
        peaks.acceleration = std::max(peaks.acceleration, std::abs(accel));
        peaks.rate = std::max(peaks.rate, std::abs(rate));
        peaks.jerk = std::max(peaks.jerk, std::abs(point.getA() - prev.getA()) / dt);
        peaks.steer_acceleration = std::max(
            peaks.steer_acceleration,
            std::abs(point.getDeltaDot() - prev.getDeltaDot()) / dt);
        // 非均匀时间网格上，区间斜率定义在相邻区间的中点。
        if (i > 1) {
            const double midpoint_dt = 0.5 * (previous_dt + dt);
            peaks.jerk = std::max(peaks.jerk,
                                  std::abs(accel - previous_accel) / midpoint_dt);
            peaks.steer_acceleration = std::max(
                peaks.steer_acceleration, std::abs(rate - previous_rate) / midpoint_dt);
        }
        previous_dt = dt;
        previous_accel = accel;
        previous_rate = rate;
    }
    peaks.valid = true;
    return peaks;
}

double DeliveryPeaks::requiredScale(const iLQRConfig& limits) const {
    if (!valid || steer > limits.reference_delta_max) {
        return std::numeric_limits<double>::infinity();
    }
    const double first = std::max(speed / limits.reference_v_max,
                                  rate / limits.reference_omega_max);
    const double second = std::max(acceleration / limits.reference_a_max,
                                   steer_acceleration / limits.inner_steer_accel_max);
    const double third = jerk / limits.inner_jerk_max;
    // 预留时间戳相减的舍入误差，最终逐项检查不放宽阈值。
    constexpr double ROUNDING_MARGIN = 1.0 + 1e-9;
    if (std::max({first, second, third}) < 1.0 / ROUNDING_MARGIN) {
        return 1.0;
    }
    return std::max({1.0, first, std::sqrt(second), std::cbrt(third)}) *
           ROUNDING_MARGIN;
}

Trajectory FitDeliveryClock(Trajectory interpolated,
                            const iLQRAlignedVec<iLQRState>& states, double dt,
                            const std::vector<iLQRSeamPlan>& windows,
                            const iLQRConfig& limits,
                            std::vector<iLQRSeamReport>& reports) {
    if (states.size() < 2 || reports.size() != windows.size() ||
        !std::isfinite(dt) || !(dt > 0.0)) {
        throw std::invalid_argument("无效的交付网格或驻留报告");
    }
    for (const auto& window : windows) {
        if (window.window_begin > window.seam_index ||
            window.seam_index > window.window_end ||
            window.window_end >= states.size()) {
            throw std::invalid_argument("驻留窗口索引无效");
        }
    }
    const auto peaks = MeasureDelivery(interpolated);
    const double scale = peaks.requiredScale(limits);
    double best = std::numeric_limits<double>::infinity();
    if (std::isfinite(scale) && peaks.max_dt * scale <= limits.validation.max_kinematic_dt) {
        Stretch(interpolated, scale);
        best = interpolated.back().getT();
    }
    if (!limits.post_adaptive_clock || windows.empty()) {
        for (auto& report : reports) {
            if (std::isfinite(best)) {
                report.dwell_duration *= scale;
            }
        }
        return interpolated;
    }
    std::vector<TrajectoryPoint> points;
    points.reserve(states.size());
    for (const auto& x : states) {
        auto& point = points.emplace_back(x(ILQR_IDX_X), x(ILQR_IDX_Y),
                                          x(ILQR_IDX_THETA));
        point.setDelta(x(ILQR_IDX_DELTA));
    }
    Trajectory trial(std::move(points));
    std::vector<double> scales(states.size(), 1.0);
    bool local = false;
    for (const double width : {0.25, 0.5, 1.0, 2.0, 4.0}) {
        BuildStretch(windows, reports, dt, width, scales);
        ApplyClock(states, dt, scales, trial);
        const auto measured = MeasureDelivery(trial);
        const double factor = measured.requiredScale(limits);
        const double duration = trial.back().getT() * factor;
        if (!(duration < best) ||
            measured.max_dt * factor > limits.validation.max_kinematic_dt) {
            continue;
        }
        best = duration;
        local = true;
        interpolated = trial;
        Stretch(interpolated, factor);
    }
    for (std::size_t j = 0; j < windows.size(); ++j) {
        if (local) {
            reports[j].dwell_duration =
                interpolated[windows[j].window_end].getT() -
                interpolated[windows[j].window_begin].getT();
        } else if (std::isfinite(best)) {
            reports[j].dwell_duration *= scale;
        }
    }
    return interpolated;
}
}
