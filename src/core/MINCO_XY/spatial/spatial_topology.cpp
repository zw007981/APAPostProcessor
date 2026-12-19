#include "spatial_topology.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <tuple>

namespace apa_post_processor {
namespace {
using Point = Eigen::Vector2d;

// 观测段用同侧弦长和航向变化估计，显式多项式按初始曲线积分。
double InputLength(const SpatialLeg& leg, double base, double limit) {
    if (leg.observations.size() >= 2) {
        double length = 0;
        for (size_t i = 1; i < leg.observations.size(); ++i) {
            const auto delta = leg.observations[i] - leg.observations[i - 1];
            const double half = std::remainder(delta.z(), 2 * M_PI) / 2;
            length += delta.head<2>().norm() *
                      (half == 0 ? 1 : half / std::sin(half));
        }
        if (!std::isfinite(length)) {
            throw std::invalid_argument("观测弧长非法");
        }
        return length;
    }
    const auto boundary = [&](const SpatialEnd& end) {
        return SpatialBoundary{end.position, end.heading,
                               std::tan(end.steer.value_or(0)) / base};
    };
    const SpatialCurve curve(leg.gear, base, limit, leg.widths, leg.points,
                             boundary(leg.start), boundary(leg.finish));
    return curve
        .evaluate(std::accumulate(leg.widths.begin(), leg.widths.end(), 0.))
        .length;
}

// 初始长度门和枚举都经过此处，分别累计两种输入的调用次数。
double MeasureLength(const SpatialLeg& leg, const SpatialProblem& problem,
                     size_t source, InputLengthStats& stats) {
    const auto start = std::chrono::steady_clock::now();
    double length;
    try {
        length = InputLength(leg, problem.wheelbase, problem.limit);
    } catch (const std::invalid_argument& error) {
        throw std::invalid_argument("段 " + std::to_string(source) +
                                    " 输入弧长异常 " + error.what());
    }
    stats.milliseconds += std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - start)
                              .count();
    if (leg.observations.size() >= 2) {
        ++stats.observations;
    } else {
        ++stats.polynomials;
    }
    return length;
}

// 在两侧各退去至少半个反向弦长，直到新接缝沿两个通过方向均向前。
std::optional<SpatialLeg> Join(const SpatialLeg& a, const SpatialLeg& b,
                               const SpatialLeg& c, double arc) {
    const Point gap = c.start.position - a.finish.position;
    if (a.gear != c.gear || a.gear == b.gear || arc > 1.6 || gap.norm() > 1.6 ||
        std::abs(std::remainder(a.finish.heading - c.start.heading, 2 * M_PI)) >
            0.35) {
        return std::nullopt;
    }
    const auto tangent = [&](double angle) -> Point {
        return a.gear * Point(std::cos(angle), std::sin(angle));
    };
    size_t left = a.points.size(), right = 0;
    const double trim = 0.5 * gap.norm() + 0.05;
    while (left > 0 && (a.points[left - 1] - a.finish.position).norm() < trim) {
        --left;
    }
    while (right < c.points.size() &&
           (c.points[right] - c.start.position).norm() < trim) {
        ++right;
    }
    for (;;) {
        const Point from = left == 0 ? a.start.position : a.points[left - 1];
        const Point to =
            right == c.points.size() ? c.finish.position : c.points[right];
        const Point bridge = to - from;
        if (bridge.dot(tangent(a.finish.heading)) > 1e-6 &&
            bridge.dot(tangent(c.start.heading)) > 1e-6) {
            break;
        }
        if (left == 0 && right == c.points.size()) {
            return std::nullopt;
        }
        if (left > 0) {
            --left;
        }
        if (right < c.points.size()) {
            ++right;
        }
    }
    // 重建整个合并段，所有导数从新的插值系统求解。
    SpatialLeg joined;
    joined.gear = a.gear;
    joined.start = a.start;
    joined.finish = c.finish;
    joined.resteer = c.resteer;
    joined.points.reserve(left + c.points.size() - right);
    joined.points.insert(joined.points.end(), a.points.begin(),
                         a.points.begin() + left);
    joined.points.insert(joined.points.end(), c.points.begin() + right,
                         c.points.end());
    joined.widths.reserve(joined.points.size() + 1);
    Point previous = joined.start.position;
    for (size_t j = 0; j <= joined.points.size(); ++j) {
        const auto& next = j < joined.points.size() ? joined.points[j]
                                                    : joined.finish.position;
        const double width = (next - previous).norm();
        if (width <= 1e-6) {
            return std::nullopt;
        }
        joined.widths.push_back(width);
        previous = next;
    }
    return joined;
}

// 对原始索引检查保护条件，不让连续重接绕开原始换挡。
bool Protected(const TopologyReport& report, size_t middle,
               const TopologyOptions& options) {
    const auto& groups = report.sources;
    for (size_t id : options.protected_shifts) {
        if (id == groups[middle - 1].back() || id == groups[middle].back()) {
            return true;
        }
    }
    if (!options.minimum_lengths.empty()) {
        for (size_t i = middle - 1; i <= middle + 1; ++i) {
            for (size_t id : groups[i]) {
                if (options.minimum_lengths[id] > 0) {
                    return true;
                }
            }
        }
    }
    return false;
}

// 广度优先，每次根据新序列重新计算相邻关系。相同映射只保留第一条。
std::vector<SpatialProblem> Enumerate(const SpatialProblem& input,
                                      const TopologyOptions& options,
                                      TopologyResult& result) {
    auto& reports = result.candidates;
    std::vector<SpatialProblem> problems;
    const auto capacity = options.prune ? options.budget : 1;
    problems.reserve(capacity);
    reports.reserve(capacity);
    problems.push_back(input);
    reports.emplace_back();
    reports.front().sources.reserve(input.legs.size());
    for (size_t i = 0; i < input.legs.size(); ++i) {
        reports.front().sources.push_back({i});
    }
    for (size_t parent = 0;
         parent < problems.size() && problems.size() < capacity; ++parent) {
        const auto& legs = problems[parent].legs;
        for (size_t m = 1; m + 1 < legs.size() && problems.size() < capacity;
             ++m) {
            if (Protected(reports[parent], m, options)) {
                continue;
            }
            const double arc = MeasureLength(legs[m], input,
                                             reports[parent].sources[m].front(),
                                             result.input_lengths);
            auto merged = Join(legs[m - 1], legs[m], legs[m + 1], arc);
            if (!merged) {
                continue;
            }
            TopologyReport report = reports[parent];
            auto& ids = report.sources;
            report.removed.reserve(input.legs.size());
            report.removed.insert(report.removed.end(), ids[m].begin(),
                                  ids[m].end());
            ids[m - 1].reserve(ids[m - 1].size() + ids[m + 1].size());
            ids[m - 1].insert(ids[m - 1].end(), ids[m + 1].begin(),
                              ids[m + 1].end());
            ids.erase(ids.begin() + m, ids.begin() + m + 2);
            if (std::any_of(reports.begin(), reports.end(),
                            [&](const auto& existing) {
                                return existing.sources == ids;
                            })) {
                continue;
            }
            auto next = problems[parent];
            next.legs[m - 1] = std::move(*merged);
            next.legs.erase(next.legs.begin() + m, next.legs.begin() + m + 2);
            problems.push_back(std::move(next));
            reports.push_back(std::move(report));
        }
    }
    return problems;
}

// 从交付列独立检查时间、角差、运动学残差和任意前缀的积分偏差。
std::string Verify(const std::vector<TimedSample>& samples,
                   const TimingLimits& limits, double base) {
    constexpr std::array<double, 5> LOCAL = {0.001, 0.001, 0.0005, 0.05, 0.005};
    constexpr std::array<double, 5> TOTAL = {0.02, 0.02, 0.01, 0.05, 0.02};
    constexpr std::array<int, 5> STATE = {1, 2, 3, 4, 6};
    std::array<double, 5> prefix{};
    const auto rhs = [&](const TimedSample& s) {
        return std::array<double, 5>{s[4] * std::cos(s[3]),
                                     s[4] * std::sin(s[3]),
                                     s[4] * std::tan(s[6]) / base, s[5], s[7]};
    };
    if (samples.empty() || samples.front()[4] != 0 || samples.back()[4] != 0) {
        return "sample stop";
    }
    for (size_t i = 0; i < samples.size(); ++i) {
        const auto& b = samples[i];
        const double along = b[4] < 0 ? -b[5] : b[5];
        if ((b[4] != 0 &&
             (along > limits.accel + 1e-6 || along < limits.decel - 1e-6)) ||
            std::abs(b[5]) > std::max(limits.accel, -limits.decel) + 1e-6) {
            return "sample acceleration " + std::to_string(i);
        }
        if (!std::all_of(b.begin(), b.end(),
                         [](double x) { return std::isfinite(x); }) ||
            std::abs(b[6]) > limits.steer + 1e-8 ||
            std::abs(b[7]) > limits.rate + 1e-6 ||
            b[4] > limits.forward_speed + 1e-8 ||
            b[4] < -limits.reverse_speed - 1e-8 ||
            b[4] * b[4] * std::abs(std::tan(b[6])) / base >
                limits.lateral + 1e-8) {
            return "sample limits " + std::to_string(i);
        }
        if (i == 0) {
            continue;
        }
        const auto& a = samples[i - 1];
        const double dt = b[0] - a[0];
        if (!(dt > 0)) {
            return "sample time " + std::to_string(i);
        }
        const double accel = (std::abs(b[4]) - std::abs(a[4])) / dt;
        if (!(dt > 0 && dt <= limits.max_dt + 1e-8 &&
              std::hypot(b[1] - a[1], b[2] - a[2]) <= limits.max_ds + 1e-8 &&
              std::abs(b[6] - a[6]) <= (limits.rate + 1e-6) * dt &&
              accel <= limits.accel + 1e-6 && accel >= limits.decel - 1e-6)) {
            return "sample interval " + std::to_string(i);
        }
        const auto first = rhs(a), last = rhs(b);
        for (size_t j = 0; j < STATE.size(); ++j) {
            double change = b[STATE[j]] - a[STATE[j]];
            if (j == 2) {
                change = std::remainder(change, 2 * M_PI);
            }
            const double residual = change - dt * (first[j] + last[j]) / 2;
            prefix[j] += residual;
            if (std::abs(residual) > LOCAL[j] ||
                std::abs(prefix[j]) > TOTAL[j]) {
                return "sample integral " + std::to_string(i);
            }
        }
    }
    return {};
}
}

SpatialPlanner::SpatialPlanner(const GridMap& grid, const VehicleParams& car)
    : obstacles_(std::make_shared<SpatialObstacles>(grid, car)) {}

SpatialPlanner::SpatialPlanner(const GridMap& grid, const VehicleParams& car,
                               const VehicleFootprintModel& model)
    : obstacles_(std::make_shared<SpatialObstacles>(grid, car, model)) {}

TopologyResult SpatialPlanner::plan(const SpatialProblem& input,
                                    const TopologyOptions& options) const {
    const size_t count = input.legs.size();
    if (!count || !options.budget ||
        (!options.minimum_lengths.empty() &&
         options.minimum_lengths.size() != count) ||
        std::any_of(options.protected_shifts.begin(),
                    options.protected_shifts.end(),
                    [&](size_t id) { return id >= count - 1; }) ||
        std::any_of(options.minimum_lengths.begin(),
                    options.minimum_lengths.end(),
                    [](double s) { return !(s >= 0 && std::isfinite(s)); })) {
        throw std::invalid_argument("非法拓扑约束");
    }
    // 先验证输入连续性，禁止通过删除非法段绕过硬要求。
    const auto& car = obstacles_->vehicle();
    if (input.wheelbase != car.wheelbase || input.limit > car.max_steer_angle) {
        throw std::invalid_argument("几何和车身模型不一致");
    }
    static_cast<void>(SpatialOptimizer(input));
    TopologyResult output;
    for (size_t i = 0; i < count; ++i) {
        output.initial_length +=
            MeasureLength(input.legs[i], input, i, output.input_lengths);
    }
    const auto problems = Enumerate(input, options, output);
    output.selected = problems.size();
    const auto key = [](const TopologyReport& report) {
        return std::make_tuple(report.sources.size(), report.length,
                               report.motion + report.dwell);
    };
    const auto& original = output.candidates.front();
    bool baseline = false;
    for (size_t i = 0; i < problems.size(); ++i) {
        auto& report = output.candidates[i];
        const auto& problem = problems[i];
        for (const auto& leg : problem.legs) {
            report.gears += leg.gear == 1 ? 'F' : 'R';
        }
        // 候选在全部硬门通过前不改动已选中结果。
        const auto evaluate = [&](const SpatialResult& result) -> std::string {
            report.stop = result.stop;
            report.choice = result.choice;
            report.accepted = result.accepted;
            report.stage = "geometry";
            report.length = report.motion = report.dwell = 0;
            const auto& candidate =
                result.choice != SpatialChoice::FAILED ? result.selected
                : result.last.segments.empty()         ? result.original
                                                       : result.last;
            report.cost = candidate.cost;
            for (const auto& leg : candidate.segments) {
                report.length += leg.length;
            }
            if (!candidate.feasible) {
                return candidate.failure.empty() ? "invalid geometry"
                                                 : candidate.failure;
            }
            report.stage = "collision";
            report.sweep = obstacles_->sweep(candidate);
            if (result.choice == SpatialChoice::FAILED ||
                report.sweep.status != SweepStatus::CLEAR) {
                return "sweep";
            }
            report.stage = "protection";
            if (!options.minimum_lengths.empty()) {
                for (size_t j = 0; j < candidate.segments.size(); ++j) {
                    if (candidate.segments[j].length <
                        options.minimum_lengths[report.sources[j].front()]) {
                        return "minimum length";
                    }
                }
            }
            report.stage = "timing";
            SpatialTimeline timeline(result, options.timing);
            for (const auto& motion : timeline.motions()) {
                report.motion += motion.end - motion.begin;
            }
            for (const auto& stop : timeline.stops()) {
                report.dwell += stop.end - stop.begin;
            }
            report.stage = "sampling";
            auto samples = timeline.samples();
            if (auto error = Verify(samples, options.timing, input.wheelbase);
                !error.empty()) {
                return error;
            }
            report.stage = "comparison";
            if (report.length > 1.2 * output.initial_length ||
                (baseline && (report.length > 1.1 * original.length ||
                              timeline.duration() >
                                  1.2 * (original.motion + original.dwell)))) {
                return "degradation";
            }
            report.stage = "verified";
            if (i == 0) {
                baseline = true;
            }
            if (output.timeline) {
                auto& best = output.candidates[output.selected];
                if (key(best) <= key(report)) {
                    report.loses_to = output.selected;
                    return "rank";
                }
                best.rejection = "rank";
                best.loses_to = i;
            }
            output.selected = i;
            output.timeline = std::move(timeline);
            output.samples = std::move(samples);
            return {};
        };
        const auto start = std::chrono::steady_clock::now();
        try {
            // 首末位姿固定，先定位端点相交。
            for (bool first : {true, false}) {
                const auto& end = first ? problem.legs.front().start
                                        : problem.legs.back().finish;
                SpatialSample sample{};
                sample.position = end.position;
                sample.heading = end.heading;
                const auto gap = obstacles_->clearance(sample);
                if (!(gap.margin > 1e-10)) {
                    report.sweep = {gap.outside ? SweepStatus::OUTSIDE
                                                : SweepStatus::CONTACT,
                                    gap.margin,
                                    first ? 0 : problem.legs.size() - 1, 0, 0};
                    report.stage = "collision";
                    report.rejection =
                        first ? "start collision" : "finish collision";
                    break;
                }
            }
            if (report.rejection.empty()) {
                report.stage = "input";
                auto result =
                    AvoidanceOptimizer(problem, obstacles_, {true, 40}).plan();
                const auto validate = [&]() -> std::string {
                    try {
                        return evaluate(result);
                    } catch (const std::exception& error) {
                        return error.what();
                    }
                };
                report.rejection = validate();
                if (!report.rejection.empty() && report.rejection != "rank" &&
                    result.choice == SpatialChoice::OPTIMIZED &&
                    result.original.feasible &&
                    obstacles_->sweep(result.original).status ==
                        SweepStatus::CLEAR) {
                    report.fallback = report.rejection;
                    result.choice = SpatialChoice::ORIGINAL;
                    result.selected = result.original;
                    report.rejection = validate();
                }
            }
        } catch (const std::exception& error) {
            report.rejection = error.what();
        }
        report.milliseconds = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - start)
                                  .count();
    }
    return output;
}
}
