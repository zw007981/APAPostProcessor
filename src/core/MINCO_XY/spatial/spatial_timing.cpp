#include "spatial_timing.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "spatial_bounds.h"

namespace apa_post_processor {
namespace {
// 将整区间几何界转换成速率上限，恒曲率和直线无需除以零。
double SpeedCap(const SpeedKnot& knot, int gear, const TimingLimits& limits) {
    double speed = gear > 0 ? limits.forward_speed : limits.reverse_speed;
    if (knot.curvature > 0) {
        speed = std::min(speed, std::sqrt(limits.lateral / knot.curvature));
    }
    if (knot.gradient > 0) {
        speed = std::min(speed, limits.rate / knot.gradient);
    }
    if (!(speed > 0 && std::isfinite(knot.curvature) &&
          std::isfinite(knot.gradient))) {
        throw std::runtime_error("无有效速率上界 s=" +
                                 std::to_string(knot.distance));
    }
    return speed;
}

// 先把几何区间映射到弧长。每个节点同时受左右两侧上界约束。
std::vector<SpeedKnot> Grid(const SpatialSegment& leg) {
    std::vector<SpeedKnot> grid;
    grid.reserve(leg.polynomial ? 128 * leg.polynomial->pieces().size() + 1
                                : 2);
    if (!leg.polynomial) {
        grid.push_back({0, 0, 0, std::abs(leg.start.curvature), 0});
    } else {
        const auto& curve = *leg.polynomial;
        double u = 0;
        double distance = 0;
        for (size_t i = 0; i < curve.pieces().size(); ++i) {
            const auto& piece = curve.pieces()[i];
            const auto bounds =
                spatial_detail::TimingBounds(piece, leg.wheelbase);
            const double peak =
                i == leg.check.peak_piece
                    ? curve.evaluate(u + piece.width * leg.check.peak_z).length
                    : -1.;
            for (const auto& bound : bounds) {
                const double end =
                    curve.evaluate(u + piece.width * bound.end).length;
                if (!(end > distance)) {
                    throw std::runtime_error("弧长网格不可分辨 片 " +
                                             std::to_string(i));
                }
                grid.push_back(
                    {distance, 0, 0, bound.curvature, bound.gradient});
                // 同时保留几何检查给出的峰值见证时刻。
                if (peak > distance + 1e-9 && peak < end - 1e-9) {
                    grid.push_back(
                        {peak, 0, 0, bound.curvature, bound.gradient});
                }
                distance = end;
            }
            u += piece.width;
        }
        if (distance != leg.length) {
            throw std::invalid_argument("几何长度与曲线不一致");
        }
    }
    grid.push_back({leg.length, 0, 0, 0, 0});
    return grid;
}

// 前向可达、反向可停。相邻节点的差分约束直接作用于b。
void Propagate(std::vector<SpeedKnot>& grid, int gear,
               const TimingLimits& limits) {
    std::vector<double> squared(grid.size(), 0);
    for (size_t i = 1; i + 1 < grid.size(); ++i) {
        const double cap = std::min(SpeedCap(grid[i - 1], gear, limits),
                                    SpeedCap(grid[i], gear, limits));
        const double length = grid[i].distance - grid[i - 1].distance;
        squared[i] =
            std::min(cap * cap, squared[i - 1] + 2 * limits.accel * length);
    }
    for (size_t i = grid.size() - 1; i > 0; --i) {
        const double length = grid[i].distance - grid[i - 1].distance;
        squared[i - 1] =
            std::min(squared[i - 1], squared[i] - 2 * limits.decel * length);
        grid[i - 1].speed = std::sqrt(squared[i - 1]);
    }
}

// 每个区间加速线、制动线和限速线的下包络。即使首尾均停也有内点。
TimedMotion Plan(const SpatialSegment& leg, double begin,
                 const TimingLimits& limits) {
    auto grid = Grid(leg);
    Propagate(grid, leg.gear, limits);
    TimedMotion motion{begin, begin, leg, {}};
    auto& knots = motion.knots;
    knots.reserve(3 * grid.size());
    for (size_t i = 1; i < grid.size(); ++i) {
        const auto& a = grid[i - 1];
        const auto& b = grid[i];
        const double span = b.distance - a.distance;
        const double cap = SpeedCap(a, leg.gear, limits);
        const double rise = 2 * limits.accel;
        const double fall = -2 * limits.decel;
        const double from = a.speed * a.speed;
        const double to = b.speed * b.speed;
        const double meeting = (to - from + fall * span) / (rise + fall);
        const double peak = std::min(cap * cap, from + rise * meeting);
        knots.push_back(a);
        const auto insert = [&](double offset) {
            const double s = a.distance + offset;
            const double tolerance = 1e-10 * span;
            if (s > knots.back().distance + tolerance &&
                s < b.distance - tolerance) {
                knots.push_back(
                    {s, std::sqrt(peak), 0, a.curvature, a.gradient});
            }
        };
        insert((peak - from) / rise);
        insert(span - (peak - to) / fall);
    }
    knots.push_back(grid.back());
    knots.front().time = begin;
    for (size_t i = 1; i < knots.size(); ++i) {
        const auto& a = knots[i - 1];
        auto& b = knots[i];
        const double ds = b.distance - a.distance;
        const double sum = a.speed + b.speed;
        if (!(sum > 0 && ds > 0)) {
            throw std::runtime_error("正长度区间无法通行 s=" +
                                     std::to_string(a.distance));
        }
        b.time = a.time + 2 * ds / sum;
        const double acceleration = (b.speed - a.speed) * sum / (2 * ds);
        const double peak = std::max(a.speed, b.speed);
        if (!(std::isfinite(b.time) && b.time > a.time &&
              acceleration <= limits.accel + 1e-8 &&
              acceleration >= limits.decel - 1e-8 &&
              peak <= SpeedCap(a, leg.gear, limits) + 1e-12)) {
            throw std::runtime_error(
                "速度区间复核失败 s=" + std::to_string(a.distance) + ".." +
                std::to_string(b.distance) + " a=" +
                std::to_string(acceleration) + " q=" + std::to_string(peak) +
                " cap=" + std::to_string(SpeedCap(a, leg.gear, limits)));
        }
    }
    motion.end = knots.back().time;
    return motion;
}

// 从相邻段端点分别取转角，不跨换挡差分。
TimedStop Shift(const SpatialSegment& before, const SpatialSegment& after,
                double time, const TimingLimits& limits) {
    const auto a = before.atLength(before.length);
    const auto b = after.atLength(0);
    if (before.gear != -after.gear || (a.position - b.position).norm() > 1e-8 ||
        std::abs(std::remainder(a.heading - b.heading, 2 * M_PI)) > 1e-9) {
        throw std::invalid_argument("换挡位姿或方向不连续");
    }
    const double difference = std::abs(b.steer - a.steer);
    if (!limits.allow_resteer && difference > 1e-10) {
        throw std::invalid_argument("禁止停车打轮 角差=" +
                                    std::to_string(difference));
    }
    const double duration =
        difference > 1e-10 ? 2 * difference / limits.rate : 0;
    const double total = limits.parallel ? std::max(duration, limits.shift)
                                         : duration + limits.shift;
    if (!std::isfinite(time + total) || !(time + total > time)) {
        throw std::runtime_error("不可表示的停驻时长");
    }
    return {
        time,     time + total, limits.parallel ? time : time + limits.shift,
        duration, a.steer,      b.steer};
}

// 同一五次时间律同时求转角和角速率，保持区间导数恒零。
TimedSample Stationary(double time, const TimedStop& stop,
                       const SpatialSegment& leg) {
    const auto pose = leg.atLength(leg.length);
    double steer = stop.incoming;
    double rate = 0;
    if (stop.steer_duration > 0) {
        const double z =
            std::clamp((time - stop.steer_begin) / stop.steer_duration, 0., 1.);
        const double delta = stop.outgoing - stop.incoming;
        steer += delta * z * z * z * (10 + z * (-15 + 6 * z));
        rate = delta * 30 * z * z * (1 - z) * (1 - z) / stop.steer_duration;
    }
    return {
        time, pose.position.x(), pose.position.y(), pose.heading, 0, 0, steer,
        rate};
}

// 相邻速率线性于时间，解析积分得到本段弧长，再反演空间参数。
TimedSample Moving(double time, const TimedMotion& motion) {
    const auto& knots = motion.knots;
    const auto next = std::upper_bound(
        knots.begin() + 1, knots.end() - 1, time,
        [](double t, const SpeedKnot& knot) { return t < knot.time; });
    const auto& a = *(next - 1);
    const auto& b = *next;
    const double dt = b.time - a.time;
    const double elapsed = time - a.time;
    const double accel = (b.speed - a.speed) / dt;
    const double q = time == b.time ? b.speed : a.speed + accel * elapsed;
    const double distance =
        time == b.time ? b.distance
                       : std::clamp(a.distance + elapsed * (q + a.speed) / 2,
                                    a.distance, b.distance);
    const auto sample = motion.geometry.atLength(distance);
    const int gear = motion.geometry.gear;
    return {time,
            sample.position.x(),
            sample.position.y(),
            sample.heading,
            gear * q,
            gear * accel,
            sample.steer,
            q * sample.steer_gradient};
}
}

SpatialTimeline::SpatialTimeline(const SpatialResult& result,
                                 const TimingLimits& limits)
    : limits_(limits) {
    const auto& legs = result.selected.segments;
    if ((result.choice != SpatialChoice::ORIGINAL &&
         result.choice != SpatialChoice::OPTIMIZED) ||
        !result.selected.feasible || legs.empty()) {
        throw std::invalid_argument("无可行选中几何");
    }
    for (double value :
         {limits.forward_speed, limits.reverse_speed, limits.accel,
          -limits.decel, limits.lateral, limits.rate, limits.steer,
          limits.shift, limits.max_dt, limits.max_ds}) {
        if (!(value > 0 && std::isfinite(value)) || limits.steer >= M_PI_2) {
            throw std::invalid_argument("时序限值非法");
        }
    }
    motions_.reserve(legs.size());
    stops_.reserve(legs.size() - 1);
    for (size_t i = 0; i < legs.size(); ++i) {
        const auto& leg = legs[i];
        const auto where = "段 " + std::to_string(i) + " 挡位 " +
                           std::to_string(leg.gear) + " ";
        if (!(leg.length > 0 && std::isfinite(leg.length) &&
              leg.wheelbase > 0 && std::isfinite(leg.wheelbase) &&
              (leg.gear == 1 || leg.gear == -1) &&
              leg.check.status == SpatialStatus::FEASIBLE &&
              leg.check.peak_steer <= limits.steer)) {
            throw std::invalid_argument(where + "几何或转角不满足限值");
        }
        // 时序输入可使用更严格的转角限值，必须重新证明全段。
        if (leg.polynomial) {
            const auto check = spatial_detail::CheckGeometry(
                leg.polynomial->pieces(), leg.wheelbase, limits.steer, 40);
            if (check.status != SpatialStatus::FEASIBLE) {
                throw std::invalid_argument(
                    where + "无法证明转角上限 片 " +
                    std::to_string(check.piece) +
                    " z=" + std::to_string(check.begin) + ".." +
                    std::to_string(check.end) +
                    " 见证=" + std::to_string(check.peak_steer) +
                    " 限值=" + std::to_string(limits.steer));
            }
        } else if (!(std::abs(leg.start.curvature) <=
                     std::tan(limits.steer) / leg.wheelbase)) {
            throw std::invalid_argument(where + "解析曲率超限");
        }
        try {
            if (i > 0) {
                stops_.push_back(
                    Shift(legs[i - 1], leg, motions_.back().end, limits));
            }
            motions_.push_back(
                Plan(leg, i == 0 ? 0 : stops_.back().end, limits));
        } catch (const std::invalid_argument& error) {
            throw std::invalid_argument(where + error.what());
        } catch (const std::runtime_error& error) {
            throw std::runtime_error(where + error.what());
        }
    }
}

TimedSample SpatialTimeline::evaluate(double time) const {
    if (!(time >= 0 && time <= this->duration())) {
        throw std::out_of_range("时间越界");
    }
    const auto next = std::upper_bound(
        motions_.begin(), motions_.end(), time,
        [](double t, const TimedMotion& motion) { return t < motion.begin; });
    const size_t index = static_cast<size_t>(next - motions_.begin() - 1);
    const auto& motion = motions_[index];
    if (index < stops_.size() && time >= motion.end) {
        return Stationary(time, stops_[index], motion.geometry);
    }
    return Moving(time, motion);
}

std::vector<TimedSample> SpatialTimeline::samples() const {
    const double speed = std::max(limits_.forward_speed, limits_.reverse_speed);
    const double step =
        std::min({limits_.max_dt, limits_.max_ds / speed, 0.01});
    const double estimate = std::ceil(this->duration() / step);
    if (!(estimate <
          static_cast<double>(std::vector<TimedSample>().max_size()))) {
        throw std::length_error("采样数不可表示");
    }
    std::vector<TimedSample> output;
    size_t count = static_cast<size_t>(estimate) + 1 + 8 * stops_.size();
    for (const auto& motion : motions_) {
        count += 2 * motion.knots.size();
    }
    output.reserve(count);
    output.push_back(this->evaluate(0));
    // 保留每个切换点。在控制跳变前额外取左侧样本，减小梯形积分误差。
    const auto append = [&](double end, bool jump) {
        const double start = output.back()[0];
        if (end <= start) {
            return;
        }
        const size_t n = static_cast<size_t>(std::ceil((end - start) / step));
        for (size_t i = 1; i < n; ++i) {
            output.push_back(this->evaluate(
                start + (end - start) * (double(i) / double(n))));
        }
        const double prior = end - 0.0001;
        if (jump && prior > output.back()[0]) {
            output.push_back(this->evaluate(prior));
        }
        output.push_back(this->evaluate(end));
    };
    for (size_t i = 0; i < motions_.size(); ++i) {
        const auto& knots = motions_[i].knots;
        for (size_t j = 1; j < knots.size(); ++j) {
            append(knots[j].time, true);
        }
        if (i < stops_.size()) {
            const auto& stop = stops_[i];
            // 并行时两个动作的结束顺序取决于角差，分别保留切换时刻。
            const double shift_end = stop.begin + limits_.shift;
            const double steering_end =
                limits_.parallel && stop.steer_duration < limits_.shift
                    ? stop.steer_begin + stop.steer_duration
                    : stop.end;
            std::array<double, 4> events = {
                shift_end, stop.steer_begin,
                stop.steer_begin + stop.steer_duration / 2, steering_end};
            std::sort(events.begin(), events.end());
            for (double event : events) {
                if (event < stop.end) {
                    append(event, false);
                }
            }
            append(stop.end, true);
        }
    }
    return output;
}
}
