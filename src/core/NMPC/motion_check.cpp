#include "motion_check.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "../../util/constants.h"

namespace apa_post_processor::nmpc_motion {
namespace {
using State = Eigen::Matrix<double, 7, 1>;
using PoseVector = Eigen::Vector3d;
using Json = nlohmann::json;

// 物理量比较只容许数值舍入。
constexpr double TOLERANCE = 1e-6;

// 在常控制区间内解析求值速度和转角。
double Value(double start, double rate, double control, double t) {
    return start + t * (rate + 0.5 * control * t);
}

// 在开区间内提取速度根，避免相消，重根只记一次。
void FindRoots(double v, double a, double j, double dt, Interval& result) {
    const auto record = [&](double t) {
        if (t > 0.0 && t < dt) {
            result.roots[result.root_count++] = t;
        }
    };
    if (j == 0.0) {
        if (a != 0.0) {
            record(-v / a);
        }
        return;
    }
    const double discriminant = a * a - 2.0 * j * v;
    if (discriminant <= 0.0) {
        if (discriminant == 0.0) {
            record(-a / j);
        }
        return;
    }
    const double q = -a - std::copysign(std::sqrt(discriminant), a);
    record(q / j);
    record(2.0 * v / q);
    if (result.root_count == 2 && result.roots[0] > result.roots[1]) {
        std::swap(result.roots[0], result.roots[1]);
    }
}

// 保存首次达到最大值的区间和区间内时间。
void Update(Peak& peak, double value, double time, double limit, int step = 0) {
    if (peak.step < 0 || value > peak.value) {
        peak = {value, time, limit, step};
    }
}

// 一并检查控制预测值和真实节点，避免打靶误差掩盖物理越界。
void MeasureState(Interval& result, const Limits& limits, int direction,
                  double t, double v, double delta, double a, double rate) {
    const double progress = direction ? direction * v : -std::abs(v);
    result.min_progress = std::min(result.min_progress, progress);
    Update(result.reversal, std::max(0.0, -progress), t, 0.0);
    Update(result.speed, std::abs(v), t, limits.speed);
    Update(result.angle, std::abs(delta), t, limits.angle);
    Update(result.rate, std::abs(rate), t, limits.rate);
    Update(result.acceleration,
           direction ? std::max(0.0, direction * a) : std::abs(a), t,
           direction ? limits.acceleration : 0.0);
    Update(result.braking, std::max(0.0, -direction * a), t, limits.braking);
}

// 独立参考只对位姿做RK4，其余四个分量在各试算时刻按解析式给出。
State Replay(const State& x, const stc_SQP::Vector& u, double dt,
             double wheelbase, int steps) {
    const auto derivative = [&](double t, double theta) -> PoseVector {
        const double v = Value(x(3), x(5), u(0), t);
        const double delta = Value(x(4), x(6), u(1), t);
        return {v * std::cos(theta), v * std::sin(theta),
                v * std::tan(delta) / wheelbase};
    };
    State next = x;
    const double h = dt / steps;
    for (int i = 0; i < steps; ++i) {
        const double t = i * h;
        const auto a = derivative(t, next(2));
        const auto b = derivative(t + h / 2.0, next(2) + h * a(2) / 2.0);
        const auto c = derivative(t + h / 2.0, next(2) + h * b(2) / 2.0);
        const auto d = derivative(t + h, next(2) + h * c(2));
        next.head<3>() += (h / 6.0) * (a + 2.0 * b + 2.0 * c + d);
        next(2) = std::remainder(next(2), 2.0 * PI);
    }
    next(3) = Value(x(3), x(5), u(0), dt);
    next(4) = Value(x(4), x(6), u(1), dt);
    next(5) = x(5) + u(0) * dt;
    next(6) = x(6) + u(1) * dt;
    return next;
}

// 位置取欧氏范数，航向取最短差，动态分量单独检查。
using Errors = std::array<Peak, 6>;
constexpr std::array<const char*, 6> FIELDS{"position", "heading",      "speed",
                                            "angle",    "acceleration", "rate"};

bool Measure(Errors& peaks, const State& a, const State& b, int step, double dt,
             double pose_limit, double state_limit) {
    const State diff = a - b;
    bool ok = diff.allFinite();
    for (int i = 0; i < 6; ++i) {
        const double value = i == 0 ? diff.head<2>().norm()
                             : i == 1
                                 ? std::abs(std::remainder(diff(2), 2.0 * PI))
                                 : std::abs(diff(i + 1));
        const double limit = i < 2 ? pose_limit : state_limit;
        Update(peaks[i], value, dt, limit, step);
        ok = ok && value <= limit;
    }
    return ok;
}

// 峰值序列不按量纲混排。
Json Witness(const Peak& peak) {
    return {{"value", peak.value},
            {"limit", peak.limit},
            {"step", peak.step},
            {"time", peak.time}};
}
}

Limits::Limits(const VehicleParams& vehicle, const PathToOcpConfig& config)
    : speed(config.max_speed),
      angle(vehicle.max_steer_angle),
      acceleration(std::min(vehicle.max_accel, config.accel_limit)),
      braking(std::min(-vehicle.max_decel, config.accel_limit)),
      rate(std::min(vehicle.max_steer_rate, config.steer_rate_limit)),
      jerk(config.max_jerk),
      angular_acceleration(config.max_steer_angular_accel) {
    for (double bound :
         {vehicle.wheelbase, vehicle.max_steer_rate, vehicle.max_accel,
          -vehicle.max_decel, config.accel_limit, config.steer_rate_limit,
          speed, angle, jerk, angular_acceleration}) {
        if (!std::isfinite(bound) || bound <= 0.0) {
            throw std::invalid_argument("Invalid motion limit");
        }
    }
    if (angle >= PI / 2.0) {
        throw std::invalid_argument("Singular steering limit");
    }
}

Interval Inspect(const stc_SQP::Vector& x, const stc_SQP::Vector& u, double dt,
                 int direction, const Limits& limits) {
    if (x.size() != 7 || u.size() != 2 || !x.allFinite() || !u.allFinite() ||
        direction < -1 || direction > 1 || !std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Invalid constant control interval");
    }
    Interval result;
    FindRoots(x(3), x(5), u(0), dt, result);
    // 驻点恰在端点时只需检查端点，线性退化时不做除法。
    const double speed_time = u(0) == 0.0 ? 0.0 : -x(5) / u(0);
    const double angle_time = u(1) == 0.0 ? 0.0 : -x(6) / u(1);
    result.min_progress = direction * x(3);
    for (double t : {0.0, dt, speed_time, angle_time}) {
        if (t < 0.0 || t > dt) {
            continue;
        }
        const double v = Value(x(3), x(5), u(0), t);
        const double delta = Value(x(4), x(6), u(1), t);
        const double a = x(5) + u(0) * t;
        MeasureState(result, limits, direction, t, v, delta, a,
                     x(6) + u(1) * t);
    }
    Update(result.jerk, std::abs(u(0)), 0.0, direction ? limits.jerk : 0.0);
    Update(result.angular_acceleration, std::abs(u(1)), 0.0,
           limits.angular_acceleration);
    result.valid = true;
    for (const auto& p : {result.reversal, result.speed, result.angle,
                          result.rate, result.acceleration, result.braking,
                          result.jerk, result.angular_acceleration}) {
        result.valid = result.valid && p.value <= p.limit + TOLERANCE;
    }
    return result;
}

Json Check(const stc_SQP::Trajectory& trajectory,
           const stc_SQP::Vector& initial, const std::vector<double>& durations,
           const std::vector<int>& directions, const VehicleParams& vehicle,
           const PathToOcpConfig& config, int budget) {
    const Limits limits(vehicle, config);
    const int count = static_cast<int>(durations.size());
    Json report = {{"passed", false}, {"steps", count}, {"failure_step", -1}};
    if (count <= 0 || directions.size() != durations.size() ||
        trajectory.x.size() != durations.size() + 1 ||
        trajectory.u.size() != durations.size() || initial.size() != 7 ||
        !initial.allFinite()) {
        report["reason"] =
            trajectory.x.empty() ? "no candidate" : "invalid grid";
        return report;
    }
    // 首个失败保留原因，其余区间仍继续收集峰值。
    const auto fail = [&](int k, const char* reason) {
        if (!report.contains("reason")) {
            report["reason"] = reason;
            report["failure_step"] = k;
        }
    };
    Errors local{}, cumulative{}, refinement{};
    std::array<Peak, 8> physical{};
    constexpr std::array<const char*, 8> METRICS{"speed",
                                                 "angle",
                                                 "rate",
                                                 "acceleration",
                                                 "braking",
                                                 "jerk",
                                                 "angular_acceleration",
                                                 "reversal"};
    State running = initial, fine = initial;
    int violations = 0, roots = 0, used = 0;
    for (int k = 0; k < count; ++k) {
        const double dt = durations[k];
        const auto& x = trajectory.x[k];
        const auto& u = trajectory.u[k];
        const auto& next = trajectory.x[k + 1];
        const int direction = directions[k];
        if (!std::isfinite(dt) || dt <= 0.0 || x.size() != 7 ||
            next.size() != 7 || u.size() != 2 || !x.allFinite() ||
            !next.allFinite() || !u.allFinite() || direction < -1 ||
            direction > 1) {
            fail(k, "invalid sample");
            return report;
        }
        const double required = std::ceil(dt / 0.005);
        if (required > budget - used || required > 1000000) {
            fail(k, "integration budget");
            report["budget_step"] = k;
            return report;
        }
        const int steps = static_cast<int>(required);
        used += steps;
        if (k == 0 && !Measure(cumulative, x, initial, k, 0.0, 1e-6, 1e-6)) {
            fail(k, "initial state");
        }
        // 独立检查每段实际控制与连续复演，节点不满足打靶等式也能定位。
        auto interval = Inspect(x, u, dt, direction, limits);
        MeasureState(interval, limits, direction, dt, next(3), next(4), next(5),
                     next(6));
        const auto continuous = Inspect(fine, u, dt, direction, limits);
        bool exceeded = false;
        const auto record = [&](const Interval& item) {
            const std::array<Peak, 8> values{item.speed,
                                             item.angle,
                                             item.rate,
                                             item.acceleration,
                                             item.braking,
                                             item.jerk,
                                             item.angular_acceleration,
                                             item.reversal};
            for (std::size_t i = 0; i < values.size(); ++i) {
                const auto& p = values[i];
                if (p.value > p.limit + TOLERANCE) {
                    exceeded = true;
                    fail(k, METRICS[i]);
                }
                Update(physical[i], p.value, p.time, p.limit, k);
            }
        };
        record(interval);
        record(continuous);
        roots += interval.root_count;
        if (exceeded) {
            ++violations;
        }
        // 末点和挡位交界应为静止边界。停车内部可以有非零转速。
        const bool boundary = k + 1 == count || directions[k + 1] != direction;
        if (boundary &&
            (std::abs(next(3)) > TOLERANCE || std::abs(next(5)) > TOLERANCE ||
             std::abs(next(6)) > TOLERANCE)) {
            fail(k, "stop boundary");
        }
        if (direction == 0 &&
            ((x.head<2>() - next.head<2>()).norm() > TOLERANCE ||
             std::abs(std::remainder(next(2) - x(2), 2.0 * PI)) > TOLERANCE)) {
            fail(k, "stationary pose");
        }
        const auto one = Replay(x, u, dt, vehicle.wheelbase, steps);
        const auto twice = Replay(x, u, dt, vehicle.wheelbase, 2 * steps);
        running = Replay(running, u, dt, vehicle.wheelbase, steps);
        fine = Replay(fine, u, dt, vehicle.wheelbase, 2 * steps);
        if (!running.allFinite() || !fine.allFinite()) {
            fail(k, "non-finite playback");
            return report;
        }
        // 不能依靠节点处的打靶修正掩盖控制复演后的非零停车速度。
        if (boundary && (std::abs(fine(3)) > TOLERANCE ||
                         std::abs(fine(5)) > TOLERANCE ||
                         std::abs(fine(6)) > TOLERANCE)) {
            fail(k, "replayed stop boundary");
        }
        const bool stable_step =
            Measure(refinement, one, twice, k, dt, 1e-7, 1e-7);
        const bool stable_run =
            Measure(refinement, running, fine, k, dt, 1e-7, 1e-7);
        if (!stable_step || !stable_run) {
            fail(k, "reference refinement");
        }
        if (!Measure(local, next, twice, k, dt, 1e-4, 1e-5)) {
            fail(k, "single step");
        }
        if (!Measure(cumulative, next, fine, k, dt, 1e-3, 1e-4)) {
            fail(k, "cumulative");
        }
    }
    for (std::size_t i = 0; i < physical.size(); ++i) {
        report["physical"][METRICS[i]] = Witness(physical[i]);
    }
    for (std::size_t i = 0; i < local.size(); ++i) {
        report["single"][FIELDS[i]] = Witness(local[i]);
        report["cumulative"][FIELDS[i]] = Witness(cumulative[i]);
        report["refinement"][FIELDS[i]] = Witness(refinement[i]);
    }
    report["replayed_terminal"] = fine;
    report["violating_intervals"] = violations;
    report["interior_speed_roots"] = roots;
    report["reference_steps"] = used;
    report["passed"] = !report.contains("reason");
    return report;
}

Json Clearance(const stc_SQP::Trajectory& trajectory,
               const std::vector<double>& durations,
               const VehicleParams& vehicle, const ESDFMap& map,
               const std::vector<Eigen::Vector2d>& centers, double radius) {
    Json report = {{"sampled", false}};
    if (durations.empty() || trajectory.x.size() != durations.size() + 1 ||
        trajectory.u.size() != durations.size() || centers.empty() ||
        !std::isfinite(radius) || radius <= 0 || !(vehicle.wheelbase > 0)) {
        return report;
    }
    for (const auto& x : trajectory.x) {
        if (x.size() != 7 || !x.allFinite()) {
            return report;
        }
    }
    // 全部查询使用车身坐标系的二维圆心，保留多排横向偏置。
    const auto clearance = [&](const State& x) {
        const double cosine = std::cos(x(2)), sine = std::sin(x(2));
        double minimum = std::numeric_limits<double>::infinity();
        for (const auto& local : centers) {
            const double px = x(0) + cosine * local.x() - sine * local.y();
            const double py = x(1) + sine * local.x() + cosine * local.y();
            minimum = std::min(minimum, map.getDist(px, py) - radius);
        }
        return minimum;
    };
    State state = trajectory.x.front();
    double minimum = clearance(state), node_minimum = minimum, time = 0;
    std::size_t interval = 0;
    constexpr double STEP = 0.0025;
    int count = 0;
    for (std::size_t k = 0; k < durations.size(); ++k) {
        const auto& u = trajectory.u[k];
        const double dt = durations[k];
        if (u.size() != 2 || !u.allFinite() || !(dt > 0) ||
            !(dt / STEP <= 2000000 - count)) {
            return report;
        }
        const int steps = static_cast<int>(std::ceil(dt / STEP));
        count += steps;
        node_minimum = std::min(node_minimum, clearance(trajectory.x[k + 1]));
        for (int i = 1; i <= steps; ++i) {
            state = Replay(state, u, dt / steps, vehicle.wheelbase, 1);
            if (!state.allFinite()) {
                return report;
            }
            const double value = clearance(state);
            if (value < minimum) {
                minimum = value;
                interval = k;
                time = dt * i / steps;
            }
        }
    }
    return {{"sampled", true}, {"node_minimum_m", node_minimum},
            {"minimum_m", minimum}, {"interval", interval},
            {"local_time_s", time}, {"samples", count + 1}, {"max_step_s", STEP}};
}
}
