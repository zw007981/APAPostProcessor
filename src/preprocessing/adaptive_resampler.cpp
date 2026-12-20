#include "adaptive_resampler.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>

#include "../util/constants.h"
#include "rest_motion.h"
#include "speed_profile_planner.h"

namespace apa_post_processor {
namespace {
// 三个常跃度相位共享两处切换状态。
constexpr int MIN_MOTION_POINTS = 4;
// 只吸收停车接缝的转角舍入误差(rad)。
constexpr double HOLD_ANGLE_TOLERANCE = 1e-10;

// 停车接缝只容许计算舍入，不以零速跨越位置或航向差。
bool SamePose(const TrajectoryPoint& left, const TrajectoryPoint& right) {
    return std::hypot(left.x - right.x, left.y - right.y) <= 1e-8 &&
           std::abs(std::remainder(left.theta - right.theta, 2.0 * PI)) <= 1e-8;
}

// 任何失败均丢弃部分参考，以免调用方误用。
AdaptiveResamplerResult Failure(const std::string& reason) {
    AdaptiveResamplerResult result;
    result.status_msg = reason;
    return result;
}

// 按段内弧长插值，航向走最短角差，转角有机械限位。
TrajectoryPoint Interpolate(const TrajectoryPoint& left,
                            const TrajectoryPoint& right, double ratio) {
    if (ratio <= 0.0) {
        return left;
    }
    if (ratio >= 1.0) {
        return right;
    }
    const auto blend = [ratio](double a, double b) {
        return a + ratio * (b - a);
    };
    TrajectoryPoint point(
        blend(left.x, right.x), blend(left.y, right.y),
        left.theta +
            ratio * std::remainder(right.theta - left.theta, 2.0 * PI));
    point.setV(blend(left.getV(), right.getV()));
    point.setA(blend(left.getA(), right.getA()));
    point.setDelta(blend(left.getDelta(), right.getDelta()));
    point.setDeltaDot(blend(left.getDeltaDot(), right.getDeltaDot()));
    return point;
}

// 先保留每段三个运动区间，再按弧长分摊剩余额度。
std::vector<int> Allocate(const std::vector<double>& lengths, int budget,
                          const AdaptiveResamplerConfig& config) {
    const int minimum = MIN_MOTION_POINTS * static_cast<int>(lengths.size());
    const double total = std::accumulate(lengths.begin(), lengths.end(), 0.0);
    const int nominal = static_cast<int>(
        std::min<double>(std::round(total / config.nominal_step_s),
                         config.n_max_pool - config.memory_pool_margin));
    const int extra = std::clamp(nominal, minimum, budget) - minimum;
    std::vector<int> counts;
    counts.reserve(lengths.size());
    double cumulative = 0.0;
    int used = 0;
    for (double length : lengths) {
        cumulative += length;
        const int target =
            static_cast<int>(std::round(extra * (cumulative / total)));
        counts.push_back(MIN_MOTION_POINTS + target - used);
        used = target;
    }
    return counts;
}
}  // namespace

AdaptiveResampler::AdaptiveResampler(const AdaptiveResamplerConfig& config)
    : config_(config) {
    config_.validate();
}

void AdaptiveResamplerConfig::validate() const {
    for (double value : {nominal_step_s, dense_step_dist, steer_safe_rate_ratio,
                         steer_rate_limit, max_steer_angular_accel, max_jerk,
                         time_reintegration_epsilon}) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("Invalid resampling scale or limit");
        }
    }
    for (double value :
         {density_w_base, density_w_kappa, density_w_obs, steer_padding_epsilon,
          min_segment_arc_length_for_degradation, obstacle_density_margin,
          shift_duration}) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument("Invalid density or shift duration");
        }
    }
    if (n_max_pool <= 0 || n_min_active_per_segment < 1 ||
        steer_safe_rate_ratio > 1.0 || memory_pool_margin < 0) {
        throw std::invalid_argument("Invalid resampling budget or rate ratio");
    }
}

void AdaptiveResampler::validateInputs(
    const std::vector<AdaptiveResamplerSegmentInput>& segments,
    const VehicleParams& vehicle_params) const {
    if (segments.empty()) {
        throw std::invalid_argument("Missing motion segments");
    }
    for (double limit :
         {vehicle_params.wheelbase, vehicle_params.max_steer_angle,
          vehicle_params.max_steer_rate, vehicle_params.max_accel,
          -vehicle_params.max_decel}) {
        if (!std::isfinite(limit) || limit <= 0.0) {
            throw std::invalid_argument("Invalid vehicle limit");
        }
    }
    for (const auto& leg : segments) {
        const auto size = leg.states.size();
        if (size < 2 || leg.dense_points.size() != size ||
            (!leg.times.empty() && leg.times.size() != size) ||
            (leg.direction != Direction::FORWARD &&
             leg.direction != Direction::BACKWARD)) {
            throw std::invalid_argument(
                "Invalid segment dimensions or direction");
        }
        for (std::size_t i = 0; i < size; ++i) {
            const auto& point = leg.states[i];
            const auto& dense = leg.dense_points[i];
            if (!point.hasV() || !point.hasA() || !point.hasDelta() ||
                !point.hasDeltaDot() || !std::isfinite(point.x) ||
                !std::isfinite(point.y) || !std::isfinite(point.theta) ||
                !std::isfinite(point.getV()) || !std::isfinite(point.getA()) ||
                !std::isfinite(point.getDelta()) ||
                !std::isfinite(point.getDeltaDot()) ||
                (leg.direction == Direction::FORWARD ? point.getV() < 0.0
                                                     : point.getV() > 0.0)) {
                throw std::invalid_argument("Invalid resampling state");
            }
            if (!std::isfinite(dense.s) ||
                (i && dense.s <= leg.dense_points[i - 1].s) ||
                (!leg.times.empty() &&
                 (!std::isfinite(leg.times[i]) ||
                  (i && leg.times[i] <= leg.times[i - 1])))) {
                throw std::invalid_argument("Invalid motion grid");
            }
            for (const auto& circle : dense.circles) {
                if (!std::isfinite(circle.dist)) {
                    throw std::invalid_argument("Non-finite circle distance");
                }
            }
        }
    }
}

std::vector<double> AdaptiveResampler::computeDensityFunction(
    const AdaptiveResamplerSegmentInput& segment,
    const VehicleParams& vehicle_params) const {
    std::vector<double> rho;
    rho.reserve(segment.states.size());
    for (std::size_t i = 0; i < segment.states.size(); ++i) {
        const double kappa =
            std::tan(segment.states[i].getDelta()) / vehicle_params.wheelbase;
        double obstacle = 0.0;
        for (const auto& circle : segment.dense_points[i].circles) {
            const double gap =
                std::max(0.0, config_.obstacle_density_margin - circle.dist);
            obstacle += gap * gap;
        }
        rho.push_back(config_.density_w_base +
                      config_.density_w_kappa * std::abs(kappa) +
                      config_.density_w_obs * obstacle);
    }
    return rho;
}

std::vector<double> AdaptiveResampler::integrateCdf(
    const std::vector<double>& s, const std::vector<double>& rho) const {
    std::vector<double> cdf(s.size(), 0.0);
    for (std::size_t i = 1; i < s.size(); ++i) {
        cdf[i] = cdf[i - 1] + 0.5 * (rho[i] + rho[i - 1]) * (s[i] - s[i - 1]);
    }
    return cdf;
}

AdaptiveResamplerResult AdaptiveResampler::sampleMotion(
    const AdaptiveResamplerSegmentInput& segment, int count,
    const VehicleParams& vehicle) const {
    const auto& states = segment.states;
    const int sign = segment.direction == Direction::FORWARD ? 1 : -1;
    const std::size_t last = states.size() - 1;
    std::vector<double> s;
    s.reserve(states.size());
    for (const auto& dense : segment.dense_points) {
        s.push_back(dense.s);
    }
    const double length = s.back() - s.front();
    const bool at_rest =
        states.front().getV() == 0.0 && states.back().getV() == 0.0;
    const bool short_leg =
        at_rest &&
        (last < 3 || (segment.times.empty() &&
                      length < config_.min_segment_arc_length_for_degradation));
    // 极短段必须输出三个跃度相位，不能只保留两个静止端点。
    RestMotion motion{length, 0.0};
    if (short_leg) {
        count = MIN_MOTION_POINTS;
        if (segment.times.empty()) {
            // 手工输入缺少逐点限速，保守取两挡默认限速中的较小值。
            constexpr SpeedProfilePlannerConfig DEFAULT_SPEED{};
            constexpr double LIMIT = std::min(DEFAULT_SPEED.max_v_forward,
                                              DEFAULT_SPEED.max_v_reverse);
            motion =
                RestMotion::Build(length, LIMIT, vehicle, config_.max_jerk);
        } else {
            // 管线已按实际速度上限规划，三个相位的时长比为1:2:1。
            motion.h = (segment.times.back() - segment.times.front()) / 4.0;
        }
    }
    // 固定两端常跃度区间，内部再按等信息量采样。
    const bool timed = !segment.times.empty() && !short_leg;
    const std::size_t first_inner =
        timed && states.front().getV() == 0.0 ? 1 : 0;
    const std::size_t last_inner =
        timed && states.back().getV() == 0.0 ? last - 1 : last;
    if (first_inner >= last_inner) {
        return Failure("No interior motion interval");
    }
    if (timed) {
        for (std::size_t i = first_inner; i <= last_inner; ++i) {
            if (states[i].getV() == 0.0) {
                return Failure("Unexpected stop inside driving segment");
            }
        }
    }
    auto cdf =
        this->integrateCdf(s, this->computeDensityFunction(segment, vehicle));
    if (!std::isfinite(cdf.back())) {
        return Failure("Invalid cumulative density");
    }
    if (short_leg || cdf[last_inner] <= cdf[first_inner]) {
        cdf = s;
    }
    AdaptiveResamplerResult result;
    result.points.reserve(count);
    result.delta_t.reserve(count - 1);
    double previous_time = 0.0;
    double previous_s = s.front();
    const int begin = static_cast<int>(first_inner);
    const int end = count - 1 - static_cast<int>(last - last_inner);
    for (int k = 0; k < count; ++k) {
        // 首末和起停边界按原索引取值，避免平台和舍入吞掉端点。
        std::size_t right = k <= begin ? static_cast<std::size_t>(k) : last;
        if (k == end) {
            right = last_inner;
        }
        std::size_t left = right;
        double ratio = 0.0;
        if (begin < k && k < end) {
            const double fraction =
                short_leg ? (k == 1 ? 1.0 : 11.0) / 12.0
                          : static_cast<double>(k - begin) / (end - begin);
            const double target =
                cdf[first_inner] +
                fraction * (cdf[last_inner] - cdf[first_inner]);
            const auto it =
                std::lower_bound(cdf.begin() + first_inner + 1,
                                 cdf.begin() + last_inner + 1, target);
            right = std::min(last_inner,
                             static_cast<std::size_t>(it - cdf.begin()));
            left = right - 1;
            const double width = cdf[right] - cdf[left];
            if (!(width > 0.0)) {
                return Failure("Unresolved sampling density");
            }
            ratio = std::clamp((target - cdf[left]) / width, 0.0, 1.0);
        }
        auto point = Interpolate(states[left], states[right], ratio);
        const double position = s[left] + ratio * (s[right] - s[left]);
        double time = 0.0;
        if (short_leg) {
            double speed = 0.0;
            double acceleration = 0.0;
            motion.evaluate(position - s.front(), time, speed, acceleration);
            point.setV(sign * speed);
            point.setA(sign * acceleration);
        } else if (timed && left == right) {
            time = segment.times[left];
        } else if (timed) {
            // 在密集区间内线性插值速度平方，按平均速率恢复局部时刻。
            const double v0 = states[left].getV();
            const double v1 = states[right].getV();
            const double speed =
                std::sqrt((1.0 - ratio) * v0 * v0 + ratio * v1 * v1);
            point.setV(sign * speed);
            const double fraction =
                ratio * (std::abs(v0) + std::abs(v1)) / (std::abs(v0) + speed);
            time = segment.times[left] +
                   fraction * (segment.times[right] - segment.times[left]);
        } else if (k > 0) {
            // 手工输入只提供空间样本时按区间平均速率计时。
            const double sum =
                std::abs(point.getV()) + std::abs(result.points.back().getV());
            if (sum == 0.0) {
                return Failure("No motion over positive distance");
            }
            time = previous_time + 2.0 * (position - previous_s) / sum;
        }
        if (k > 0) {
            const double dt = time - previous_time;
            if (!(position > previous_s) || !(dt > 0.0) || !std::isfinite(dt)) {
                return Failure("Non-increasing motion grid");
            }
            result.delta_t.push_back(dt);
        }
        previous_time = time;
        previous_s = position;
        result.points.push_back(point);
    }
    result.success = true;
    return result;
}

// 相位边界全部保留，使每步常角加速度与状态差分完全一致。
AdaptiveResamplerResult AdaptiveResampler::sampleStop(
    const TrajectoryPoint& start, double target, bool shift,
    double rate) const {
    AdaptiveResamplerResult stop;
    stop.points.reserve(5);
    stop.delta_t.reserve(4);
    stop.points.push_back(start);
    const double turn = target - start.getDelta();
    const double wait = shift ? config_.shift_duration : 0.0;
    if (turn != 0.0 && !config_.allow_stationary_steering) {
        return Failure("Stationary steering disabled: unequal boundary angles");
    }
    // 每相位末状态由角速度梯形积分，不修改车身运动状态。
    auto append = [&stop](double duration, double omega) {
        if (duration <= 0.0) {
            return;
        }
        auto point = stop.points.back();
        point.setDelta(point.getDelta() +
                       0.5 * duration * (point.getDeltaDot() + omega));
        point.setDeltaDot(omega);
        stop.points.push_back(point);
        stop.delta_t.push_back(duration);
    };
    if (!config_.parallel_shift) {
        append(wait, 0.0);
    }
    double duration = 0.0;
    if (turn != 0.0) {
        const double limit = config_.max_steer_angular_accel;
        const double peak = std::min(rate, std::sqrt(std::abs(turn) * limit));
        const double ramp = peak / limit;
        // 先按角度判断能否达到限速，避免三角形相减产生伪匀速步。
        const double cruise =
            std::max(0.0, std::abs(turn) - rate * rate / limit) / rate;
        duration = 2.0 * ramp + cruise;
        if (!std::isfinite(duration) || ramp <= 0.0) {
            return Failure("Invalid steering duration");
        }
        const double omega = std::copysign(peak, turn);
        append(ramp, omega);
        append(cruise, omega);
        append(ramp, 0.0);
        stop.points.back().setDelta(target);
    }
    if (config_.parallel_shift && wait - duration > 1e-12) {
        append(wait - duration, 0.0);
    }
    stop.success = true;
    return stop;
}

AdaptiveResamplerResult AdaptiveResampler::resample(
    const std::vector<AdaptiveResamplerSegmentInput>& segments,
    const VehicleParams& vehicle_params, double initial_steer_angle) const {
    this->validateInputs(segments, vehicle_params);
    const double angle = vehicle_params.max_steer_angle;
    const double rate =
        std::min(config_.steer_rate_limit, vehicle_params.max_steer_rate);
    if (!std::isfinite(initial_steer_angle) ||
        std::abs(initial_steer_angle) > angle) {
        return Failure("Invalid initial steering angle");
    }
    // 几何反演可能超出执行器能力。保留原始诊断，参考独立投影到限位。
    const auto bounded = [angle, rate](TrajectoryPoint point) {
        const double delta = std::clamp(point.getDelta(), -angle, angle);
        const double omega = std::clamp(point.getDeltaDot(), -rate, rate);
        point.setDeltaDot(delta == point.getDelta() ? omega : 0.0);
        point.setDelta(delta);
        return point;
    };
    auto initial = bounded(segments.front().states.front());
    initial.setDelta(initial_steer_angle);
    std::vector<double> lengths;
    std::vector<AdaptiveResamplerResult> stops;
    lengths.reserve(segments.size());
    stops.reserve(segments.size());
    std::size_t required = 1;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& leg = segments[i];
        const auto left =
            i == 0 ? initial : bounded(segments[i - 1].states.back());
        const auto right = bounded(leg.states.front());
        const bool shift = i > 0 && segments[i - 1].direction != leg.direction;
        const std::string location = " at segment " + std::to_string(i);
        if (!SamePose(left, right)) {
            return Failure("Disconnected pose" + location);
        }
        // 行驶中不插入停车参考，初始转角保留量测值。
        const bool moving_start = i == 0 && left.getV() != 0.0;
        // 对数值舍入造成的残差直接沿用左端角，避免伪打轮。
        const bool hold = std::abs(right.getDelta() - left.getDelta()) <=
                          HOLD_ANGLE_TOLERANCE;
        const double target =
            moving_start || hold ? left.getDelta() : right.getDelta();
        if (left.getV() != right.getV() || left.getA() != right.getA() ||
            left.getDeltaDot() != right.getDeltaDot()) {
            return Failure("Disconnected state" + location);
        }
        if ((shift || target != left.getDelta()) &&
            (left.getV() != 0.0 || left.getA() != 0.0 ||
             left.getDeltaDot() != 0.0)) {
            return Failure("Stationary action requires rest" + location);
        }
        auto stop = this->sampleStop(left, target, shift,
                                     config_.steer_safe_rate_ratio * rate);
        if (!stop.success) {
            return Failure(stop.status_msg + location);
        }
        required += MIN_MOTION_POINTS - 1 + stop.delta_t.size();
        stops.push_back(std::move(stop));
        lengths.push_back(leg.dense_points.back().s -
                          leg.dense_points.front().s);
    }
    const auto budget = static_cast<std::size_t>(config_.n_max_pool);
    if (required > budget) {
        return Failure("n_max_pool insufficient: need " +
                       std::to_string(required));
    }
    if (!std::isfinite(std::accumulate(lengths.begin(), lengths.end(), 0.0))) {
        return Failure("Non-finite path length");
    }
    const int available = static_cast<int>(budget - required +
                                           MIN_MOTION_POINTS * segments.size());
    const auto counts = Allocate(lengths, available, config_);
    std::size_t extra =
        budget - required -
        (std::accumulate(counts.begin(), counts.end(), std::size_t{0}) -
         MIN_MOTION_POINTS * segments.size());
    AdaptiveResamplerResult result;
    // 按实际需求预留，配置的上限可能远大于本次网格。
    std::size_t capacity = budget - extra;
    constexpr double CRUISE_STEP = 0.5;
    for (const auto& stop : stops) {
        for (double dt : stop.delta_t) {
            capacity += static_cast<std::size_t>(std::min<double>(
                budget - capacity, std::ceil(dt / CRUISE_STEP) - 1));
        }
    }
    result.points.reserve(capacity);
    result.delta_t.reserve(capacity - 1);
    result.interval_directions.reserve(capacity - 1);
    result.points.push_back(initial);
    // 所有区间仅追加右端状态，首态与共用端点不会遗漏或重复。
    auto append = [&result](const TrajectoryPoint& point, double dt,
                            int direction) {
        result.points.push_back(point);
        result.delta_t.push_back(dt);
        result.interval_directions.push_back(direction);
    };
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& stop = stops[i];
        for (std::size_t k = 0; k < stop.delta_t.size(); ++k) {
            const auto& left = stop.points[k];
            const auto& right = stop.points[k + 1];
            const double dt = stop.delta_t[k];
            // 只在预算允许时细分匀速打轮相位，保留完整时长。
            std::size_t parts = 1;
            if (left.getDeltaDot() == right.getDeltaDot() &&
                left.getDeltaDot() != 0.0) {
                parts = static_cast<std::size_t>(
                    std::min<double>(1 + extra, std::ceil(dt / CRUISE_STEP)));
                extra -= parts - 1;
            }
            for (std::size_t j = 1; j <= parts; ++j) {
                append(Interpolate(left, right, static_cast<double>(j) / parts),
                       dt / parts, 0);
            }
        }
        const auto& leg = segments[i];
        auto motion = this->sampleMotion(leg, counts[i], vehicle_params);
        if (!motion.success) {
            return Failure(motion.status_msg + " at segment " +
                           std::to_string(i));
        }
        const int sign = leg.direction == Direction::FORWARD ? 1 : -1;
        for (std::size_t k = 0; k < motion.delta_t.size(); ++k) {
            append(bounded(motion.points[k + 1]), motion.delta_t[k], sign);
        }
    }
    // 单独为正的浮点时长也可能在累加时消失。
    double elapsed = 0.0;
    for (double dt : result.delta_t) {
        if (!(elapsed + dt > elapsed) || !std::isfinite(elapsed + dt)) {
            return Failure("Non-increasing cumulative time");
        }
        elapsed += dt;
    }
    result.success = true;
    result.final_dimension = static_cast<int>(result.points.size());
    result.status_msg = "OK";
    return result;
}
}  // namespace apa_post_processor
