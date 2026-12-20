#include "delivery.h"

#include <algorithm>
#include <cmath>

#include "../../util/topology_cleaner.h"
#include "bicycle_model_jerk.h"
#include "motion_check.h"
#include "sweep.h"
#include "vehicle_circle_geometry.h"

namespace apa_post_processor::nmpc_delivery {
namespace {
using Json = nlohmann::json;
using Curve = stc_SQP::Trajectory;
using Vector = stc_SQP::Vector;
constexpr double EPS = 1e-6;

// 输入缺省动态量与预处理的静止直轮首态一致。
Vector Initial(const TrajectoryPoint& p) {
    Vector x(7);
    x << p.x, p.y, p.theta, p.hasV() ? p.getV() : 0.0,
        p.hasDelta() ? p.getDelta() : 0.0, p.hasA() ? p.getA() : 0.0,
        p.hasDeltaDot() ? p.getDeltaDot() : 0.0;
    return x;
}

// 使用未投影的参考状态和原时长反推控制，随后须通过全程复演。
Curve Reference(const Trajectory& reference, const std::vector<double>& dt) {
    Curve curve;
    curve.x.reserve(reference.size());
    curve.u.reserve(dt.size());
    for (const auto& p : reference) {
        if (!p.hasV() || !p.hasDelta() || !p.hasA() || !p.hasDeltaDot()) {
            return {};
        }
        curve.x.emplace_back(Initial(p));
    }
    for (std::size_t i = 0; i < dt.size(); ++i) {
        curve.u.emplace_back((curve.x[i + 1].tail<2>() - curve.x[i].tail<2>()) /
                             dt[i]);
    }
    return curve;
}

// 按标签检查每次起停。首段前的转向对齐不计作换挡。
std::string CheckStops(const Context& ctx, const Curve& curve,
                       const std::vector<double>& dt,
                       const std::vector<int>& labels, Json& report) {
    const auto& options = ctx.config.resampler;
    int last = 0, shifts = 0, windows = 0;
    double waiting = 0, held = 0, dwell = 0, motion = 0;
    double jerk_energy = 0, steer_energy = 0;
    bool turning = false;
    std::size_t stop_start = 0;
    for (std::size_t k = 0; k < dt.size(); ++k) {
        const auto& x = curve.x[k];
        const auto& u = curve.u[k];
        const double h = dt[k];
        jerk_energy += h * u(0) * u(0);
        steer_energy += h * u(1) * u(1);
        if (labels[k] == 0) {
            if (!k || labels[k - 1] != 0) {
                ++windows;
                stop_start = k;
            }
            waiting += h;
            dwell += h;
            // 比较整个停车窗的锚点，防止微小步差累积成原地转头或偷转。
            const auto& anchor = curve.x[stop_start];
            const auto& next = curve.x[k + 1];
            if ((next.head<2>() - anchor.head<2>()).norm() > EPS ||
                std::abs(std::remainder(next(2) - anchor(2), 2 * PI)) > EPS) {
                return "moving during dwell";
            }
            turning |= std::abs(x(6)) > EPS || std::abs(next(6)) > EPS ||
                       std::abs(u(1)) > EPS || std::abs(next(4) - anchor(4)) > EPS;
            if (!turning) {
                held += h;
            }
            if (turning && !options.allow_stationary_steering) {
                return "stationary steering disabled";
            }
            continue;
        }
        // 首末近零速度仍可能有真实运动，以带符号位移核对方向。
        const double distance = h * (x(3) + h * (0.5 * x(5) + h * u(0) / 6));
        if (!(labels[k] * distance > 0)) {
            return "empty or reversed motion";
        }
        if (last && last != labels[k]) {
            // 换挡从停车窗起点计时。允许并行时，打轮可稍后开始。
            // 串行只计首次打轮前的连续持角，结束后的等待不补计。
            const double available = options.parallel_shift ? waiting : held;
            if (available + 1e-9 < options.shift_duration) {
                return "shift dwell too short";
            }
            ++shifts;
        }
        motion += h;
        last = labels[k];
        waiting = held = 0;
        turning = false;
    }
    report["shifts"] = shifts;
    report["runs"] = last ? shifts + 1 : 0;
    report["dwell_windows"] = windows;
    report["dwell_s"] = dwell;
    report["motion_s"] = motion;
    report["jerk_squared_integral"] = jerk_energy;
    report["steer_accel_squared_integral"] = steer_energy;
    return last ? "" : "no driving interval";
}

// 验收证据只由实际控制和本次原始输入生成，拒绝复用其它候选的报告。
Json Evaluate(detail::SweepWorkspace& workspace, const Curve& curve,
              const std::vector<double>& dt, const std::vector<int>& labels) {
    const auto& ctx = workspace.context;
    const auto initial = Initial(ctx.request.front());
    const auto& config = ctx.config;
    auto report = nmpc_motion::Check(curve, initial, dt, labels, ctx.vehicle,
                                     config.path_to_ocp_config);
    if (!report.at("passed").get<bool>()) {
        return report;
    }
    report["passed"] = false;
    const auto& end = curve.x.back();
    const auto& goal = ctx.request.back();
    const double position = std::hypot(end(0) - goal.x, end(1) - goal.y);
    const double heading =
        std::abs(std::remainder(end(2) - goal.theta, 2 * PI)) * RAD2DEG;
    report["terminal_position_m"] = position;
    report["terminal_heading_deg"] = heading;
    const auto& replay = report.at("replayed_terminal");
    const double replay_position =
        std::hypot(replay.at(0).get<double>() - goal.x,
                   replay.at(1).get<double>() - goal.y);
    const double replay_heading =
        std::abs(
            std::remainder(replay.at(2).get<double>() - goal.theta, 2 * PI)) *
        RAD2DEG;
    report["replayed_position_m"] = replay_position;
    report["replayed_heading_deg"] = replay_heading;
    const double max_position = config.terminal_position_error_threshold;
    const double max_heading = config.terminal_heading_error_threshold_deg;
    if (!(std::max(position, replay_position) <=
              (max_position > 0 ? std::min(0.05, max_position) : 0.05) &&
          std::max(heading, replay_heading) <=
              (max_heading > 0 ? std::min(1.5, max_heading) : 1.5))) {
        report["reason"] = "parking target";
        return report;
    }
    const auto failure = CheckStops(ctx, curve, dt, labels, report);
    if (!failure.empty()) {
        report["reason"] = failure;
        return report;
    }
    const auto centers = vehicle_circle_geometry::ExtractLocalCircleCenters(
        ctx.footprint, CircleType::OUTER);
    report["clearance"] =
        nmpc_motion::Clearance(curve, dt, ctx.vehicle, ctx.map, centers,
                               ctx.footprint.getOuterRadius());
    auto& sweep = report["sweep"];
    sweep = workspace.check(curve, initial, dt, centers);
    if (!report.at("clearance").at("sampled").get<bool>() ||
        !sweep.at("passed").get<bool>()) {
        report["reason"] = sweep.at("reason");
        return report;
    }
    report["passed"] = true;
    return report;
}

// 仅尝试消除两个同向段之间的一次极短往返。将短段改成停车窗，
// 保留时间和转向控制，纵向跃度归零。后缀全部重新积分并重新验收。
bool Reconnect(detail::SweepWorkspace& workspace, Curve& curve,
               const std::vector<double>& dt, std::vector<int>& labels,
               Json& report) {
    const auto& ctx = workspace.context;
    int last = 0;
    for (std::size_t i = 0; i < labels.size();) {
        if (!labels[i]) {
            ++i;
            continue;
        }
        const auto start = i;
        const int sign = labels[i];
        double length = 0;
        while (i < labels.size() && labels[i] == sign) {
            length += (curve.x[i + 1].head<2>() - curve.x[i].head<2>()).norm();
            ++i;
        }
        const int previous = last;
        last = sign;
        if (previous != -sign ||
            length >= TopologyCleanupConfig{}.min_arc_length) {
            continue;
        }
        auto next = i;
        while (next < labels.size() && !labels[next]) {
            ++next;
        }
        if (next == labels.size() || labels[next] != previous) {
            continue;
        }
        auto candidate = curve;
        auto tags = labels;
        const BicycleModelJerk model(ctx.vehicle.wheelbase);
        for (auto k = start; k < dt.size(); ++k) {
            if (k < i) {
                tags[k] = 0;
                candidate.u[k](0) = 0;
            }
            model.discretize(candidate.x[k], candidate.u[k], dt[k], tags[k],
                             candidate.x[k + 1]);
        }
        auto checked = Evaluate(workspace, candidate, dt, tags);
        if (!checked.at("passed").get<bool>()) {
            report["reconnection"] = std::move(checked);
            return false;
        }
        checked["reconnection"] = {
            {"passed", true}, {"begin", start}, {"end", i}};
        checked["original"] = std::move(report);
        report = std::move(checked);
        curve = std::move(candidate);
        labels = std::move(tags);
        return true;
    }
    return false;
}

// 按全局节点一次性生成轨迹。方向段共享同一时刻的端点，
// 停驻并入前一方向段，起始停驻归首段。Path::forEach只访问一次。
void Publish(const Context& ctx, const Curve& curve,
             const Trajectory& reference, const std::vector<int>& labels,
             Selection& selected) {
    auto& output = selected.trajectory;
    output.reserve(curve.x.size());
    for (std::size_t k = 0; k < curve.x.size(); ++k) {
        const auto& x = curve.x[k];
        TrajectoryPoint p(x(0), x(1), x(2));
        p.setV(x(3));
        p.setDelta(x(4));
        p.setA(x(5));
        p.setDeltaDot(x(6));
        p.setT(reference[k].getT());
        output.push_back(p);
    }
    output.finalizeKappa(ctx.vehicle.wheelbase);
    auto& legs = selected.path.getManeuvers();
    // 原始段数只用于预分配。实际方向段由选中的标签生成。
    legs.reserve(ctx.request.numManeuvers());
    const auto& points = output.points();
    std::size_t start = 0;
    int sign = 0;
    const auto append = [&](std::size_t end) {
        legs.emplace_back(std::vector<TrajectoryPoint>(
                              points.begin() + start, points.begin() + end + 1),
                          sign > 0 ? Direction::FORWARD : Direction::BACKWARD);
        start = end;
    };
    for (std::size_t k = 0; k < labels.size(); ++k) {
        if (labels[k]) {
            if (sign && sign != labels[k]) {
                append(k);
            }
            sign = labels[k];
        }
    }
    append(labels.size());
    auto& report = selected.report;
    report["runs"] = legs.size();
    report["directions"] = labels;
    report["controls"] = Json::array();
    auto& controls = report["controls"].get_ref<Json::array_t&>();
    controls.reserve(curve.u.size());
    for (const auto& u : curve.u) {
        controls.push_back({u(0), u(1)});
    }
    report["initial"] = Initial(ctx.request.front());
    const auto& goal = ctx.request.back();
    report["goal"] = {goal.x, goal.y, goal.theta};
}
}

Selection Select(const Context& ctx, const NmpcSolver::Result& solver,
                 const Trajectory& reference,
                 const std::vector<int>& directions) {
    Selection result;
    auto& report = result.report;
    report = {
        {"passed", false}, {"source", "none"}, {"reason", "invalid input"}};
    const auto& config = ctx.config;
    if (ctx.request.empty() || directions.empty() ||
        reference.size() != directions.size() + 1 ||
        !std::isfinite(config.max_collision_depth) ||
        config.max_collision_depth < 0 ||
        !std::isfinite(config.terminal_position_error_threshold) ||
        !std::isfinite(config.terminal_heading_error_threshold_deg)) {
        return result;
    }
    config.resampler.validate();
    std::vector<double> dt;
    dt.reserve(directions.size());
    for (std::size_t i = 0; i < reference.size(); ++i) {
        if (!reference[i].hasT() || !std::isfinite(reference[i].getT()) ||
            (i == 0 ? reference[i].getT() != 0
                    : reference[i].getT() <= reference[i - 1].getT())) {
            report["reason"] = "invalid time";
            return result;
        }
        if (i) {
            dt.push_back(reference[i].getT() - reference[i - 1].getT());
        }
    }
    using Stop = stc_SQP::StopReason;
    const auto stop = solver.report.reason;
    const bool full = solver.converged && stop == Stop::CONVERGED;
    detail::SweepWorkspace workspace(ctx);
    auto candidate = Evaluate(workspace, solver.trajectory, dt, directions);
    const bool eligible =
        solver.report.accepted > 0 && (full || stop == Stop::ITERATION_LIMIT);
    auto labels = directions;
    if (eligible && candidate.at("passed").get<bool>()) {
        auto curve = solver.trajectory;
        bool changed = false;
        try {
            // 行驶量优化模式仅交付SQP的真实控制，禁用事后短段改写。
            if (!config.phases.enabled) {
                changed = Reconnect(workspace, curve, dt, labels, candidate);
            }
        } catch (const std::exception& error) {
            // 可选拓扑重接失败时保留已通过验收的原控制及时间。
            candidate["reconnection"] = {{"passed", false},
                                         {"reason", error.what()}};
        }
        result.full = full && !changed;
        report = std::move(candidate);
        report["source"] = result.full ? "nmpc" : "degraded";
        Publish(ctx, curve, reference, labels, result);
    } else {
        auto curve = Reference(reference, dt);
        auto fallback = Evaluate(workspace, curve, dt, directions);
        if (fallback.at("passed").get<bool>()) {
            result.fallback = true;
            report = std::move(fallback);
            report["source"] = "preprocessing";
            Publish(ctx, curve, reference, labels, result);
        } else {
            report["reason"] = "no verified candidate";
            report["reference"] = std::move(fallback);
        }
        candidate["eligible"] = eligible;
        report["candidate"] = std::move(candidate);
    }
    report["sqp"] = solver.diagnostics();
    report["solver_ms"] = solver.solve_time_ms;
    report["solver_converged"] = solver.converged;
    report["converged"] = result.full;
    report["corridor_margin_m"] = config.corridor_hard_margin;
    report["delivery_depth_limit_m"] =
        std::min(0.02, config.max_collision_depth);
    return result;
}
}
