#include "spatial_route_config.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace apa_post_processor {
namespace {
using Json = nlohmann::json;

// 拒绝布尔值、隐式截断及未声明字段，防止拼写错误回退为默认值。
void Fields(const Json& object, const std::set<std::string>& allowed) {
    if (!object.is_object()) {
        throw std::invalid_argument("配置必须是对象");
    }
    for (const auto& item : object.items()) {
        if (!allowed.count(item.key())) {
            throw std::invalid_argument("未知或冲突配置 " + item.key());
        }
    }
}

double Number(const Json& value) {
    if (!value.is_number() || !std::isfinite(value.get<double>())) {
        throw std::invalid_argument("参数必须是有限数值");
    }
    return value.get<double>();
}

int Integer(const Json& value) {
    if (!value.is_number_integer() ||
        std::abs(Number(value)) > std::numeric_limits<int>::max()) {
        throw std::invalid_argument("需要有效整数");
    }
    return value.get<int>();
}

void Validate(const SpatialRouteConfig& config) {
    const auto& t = config.options.timing;
    if (config.outer_row_num != 2 || !config.options.budget ||
        config.options.budget > 12 || (t.parallel && !t.allow_resteer) ||
        !(t.forward_speed > 0 && t.forward_speed <= 2 &&
          t.reverse_speed == t.forward_speed && t.lateral > 0 &&
          t.lateral <= 1.086 && t.shift >= 0.5 && std::isfinite(t.shift) &&
          t.max_dt > 0 && t.max_dt <= 0.025 && t.max_ds > 0 &&
          t.max_ds <= 0.025)) {
        throw std::invalid_argument("空间路由能力、外圆、预算或时序限值冲突");
    }
}

// 显式段以有符号边数切分同一份请求，每条边须与挡位一致。
SpatialProblem Explicit(const Path& path, const Json& edges,
                        const VehicleParams& car) {
    std::vector<Eigen::Vector3d> points;
    points.reserve(path.size());
    path.forEach(
        [&](const auto& p) { points.emplace_back(p.x, p.y, p.theta); });
    std::vector<SpatialTrace> traces;
    traces.reserve(edges.size());
    size_t cursor = 0;
    for (const auto& entry : edges) {
        const int count = Integer(entry);
        const int gear = count > 0 ? 1 : -1;
        const size_t n = static_cast<size_t>(std::abs(count));
        if (!n || cursor + n >= points.size() ||
            (!traces.empty() && traces.back().gear == gear)) {
            throw std::invalid_argument("显式段长度或方向非法");
        }
        SpatialTrace trace{gear, {}};
        trace.samples.reserve(n + 1);
        trace.samples.push_back(points[cursor]);
        for (size_t i = 0; i < n; ++i) {
            const auto& p = points[cursor];
            const auto& q = points[cursor + 1];
            if (!(gear * ((q.x() - p.x()) * std::cos(p.z()) +
                          (q.y() - p.y()) * std::sin(p.z())) >
                  0)) {
                throw std::invalid_argument("显式挡位与观测冲突");
            }
            trace.samples.push_back(q);
            ++cursor;
        }
        traces.push_back(std::move(trace));
    }
    if (cursor + 1 != points.size()) {
        throw std::invalid_argument("显式段数与请求不一致");
    }
    return RecoverSpatial(traces, car.wheelbase, car.max_steer_angle);
}

// 对每个观测弦核验原弧，禁止以元数据掩盖不一致的输入。
void SetArc(SpatialLeg& leg, double k, const VehicleParams& car) {
    if (std::abs(k) > car.max_kappa) {
        throw std::invalid_argument("原弧曲率超限");
    }
    for (size_t i = 1; i < leg.observations.size(); ++i) {
        const auto& a = leg.observations[i - 1];
        const auto& b = leg.observations[i];
        const double half = (b.z() - a.z()) / 2;
        const Eigen::Vector2d difference = (b - a).head<2>();
        const double chord = leg.gear * difference.norm();
        const double psi = a.z() + half;
        if (std::abs(2 * std::sin(half) - chord * k) > 1e-9 ||
            (difference - chord * Eigen::Vector2d(std::cos(psi), std::sin(psi)))
                    .norm() > 1e-9) {
            throw std::invalid_argument("原弧与观测不符");
        }
    }
    leg.arc_curvature = k;
}
}

SpatialRouteConfig SpatialRouteConfig::Parse(const Json& details) {
    Fields(details, {"algorithm", "version", "outer_row_num", "allow_resteer",
                     "parallel", "prune", "budget", "speed", "lateral_accel",
                     "shift_seconds", "max_dt", "max_ds"});
    if (details.at("algorithm") != "minco_xy_spatial" ||
        Integer(details.at("version")) != 1) {
        throw std::invalid_argument("空间路由或版本不匹配");
    }
    SpatialRouteConfig config;
    config.outer_row_num = Integer(details.at("outer_row_num"));
    config.options.budget = static_cast<size_t>(Integer(details.at("budget")));
    config.options.prune = details.at("prune").get<bool>();
    auto& t = config.options.timing;
    t.allow_resteer = details.at("allow_resteer").get<bool>();
    t.parallel = details.at("parallel").get<bool>();
    t.forward_speed = t.reverse_speed = Number(details.at("speed"));
    t.lateral = Number(details.at("lateral_accel"));
    t.shift = Number(details.at("shift_seconds"));
    t.max_dt = Number(details.at("max_dt"));
    t.max_ds = Number(details.at("max_ds"));
    Validate(config);
    return config;
}

TopologyOptions SpatialRouteConfig::resolve(const VehicleParams& car) const {
    Validate(*this);
    Fields(constraints,
           {"start_steer", "finish_steer", "signed_edges", "arc_curvatures",
            "single_piece_span", "minimum_lengths", "protected_shifts"});
    for (const auto& key : {"signed_edges", "arc_curvatures", "minimum_lengths",
                            "protected_shifts"}) {
        if (constraints.contains(key) && !constraints.at(key).is_array()) {
            throw std::invalid_argument("场景约束必须为数组");
        }
    }
    auto result = options;
    auto& t = result.timing;
    t.steer = car.max_steer_angle;
    t.rate = car.max_steer_rate;
    t.accel = car.max_accel;
    t.decel = car.max_decel;
    for (double value : {t.steer, t.rate, t.accel, -t.decel, car.wheelbase}) {
        if (!(value > 0 && std::isfinite(value)) || t.steer >= M_PI_2) {
            throw std::invalid_argument("车辆硬限非法");
        }
    }
    if (constraints.contains("protected_shifts")) {
        const auto& shifts = constraints.at("protected_shifts");
        result.protected_shifts.reserve(shifts.size());
        for (const auto& id : shifts) {
            const int number = Integer(id);
            if (number < 0) {
                throw std::invalid_argument("换挡编号不能为负");
            }
            result.protected_shifts.push_back(static_cast<size_t>(number));
        }
    }
    if (constraints.contains("minimum_lengths")) {
        const auto& lengths = constraints.at("minimum_lengths");
        result.minimum_lengths.reserve(lengths.size());
        for (const auto& length : lengths) {
            result.minimum_lengths.push_back(Number(length));
        }
    }
    return result;
}

SpatialProblem SpatialRouteConfig::assemble(const Path& path,
                                            const VehicleParams& car) const {
    auto input = constraints.contains("signed_edges")
                     ? Explicit(path, constraints.at("signed_edges"), car)
                     : RecoverSpatial(path, car.wheelbase, car.max_steer_angle);
    for (auto& leg : input.legs) {
        leg.resteer = options.timing.allow_resteer;
    }
    if (constraints.contains("arc_curvatures")) {
        const auto& arcs = constraints.at("arc_curvatures");
        if (arcs.size() != input.legs.size()) {
            throw std::invalid_argument("原弧数量不匹配");
        }
        for (size_t i = 0; i < arcs.size(); ++i) {
            SetArc(input.legs[i], Number(arcs[i]), car);
        }
    }
    const auto fix = [&](SpatialLeg& leg, SpatialEnd& end,
                         const std::string& key) {
        if (constraints.contains(key)) {
            const double value = Number(constraints.at(key));
            if (std::abs(value) > car.max_steer_angle ||
                (leg.arc_curvature &&
                 std::abs(value - std::atan(car.wheelbase *
                                            leg.arc_curvature.value())) >
                     1e-10)) {
                throw std::invalid_argument("硬指定转角与车辆或几何冲突");
            }
            end.steer = value;
            end.fixed = true;
        }
    };
    auto& first = input.legs.front();
    auto& last = input.legs.back();
    fix(first, first.start, "start_steer");
    fix(last, last.finish, "finish_steer");
    if (constraints.contains("single_piece_span")) {
        const double width = Number(constraints.at("single_piece_span"));
        if (input.legs.size() != 1 || first.arc_curvature ||
            !first.start.fixed || !first.finish.fixed || width <= 0) {
            throw std::invalid_argument("单片参数需要独立单段和首末硬角");
        }
        first.points.clear();
        first.widths = {width};
    }
    return input;
}

Json SpatialRouteConfig::effective(const VehicleParams& car) const {
    const auto resolved = this->resolve(car);
    const auto& t = resolved.timing;
    return {{"algorithm", "minco_xy_spatial"},
            {"version", 1},
            {"outer_row_num", outer_row_num},
            {"allow_resteer", t.allow_resteer},
            {"parallel", t.parallel},
            {"prune", resolved.prune},
            {"budget", resolved.budget},
            {"speed", t.forward_speed},
            {"lateral_accel", t.lateral},
            {"shift_seconds", t.shift},
            {"max_dt", t.max_dt},
            {"max_ds", t.max_ds},
            {"vehicle",
             {{"wheelbase", car.wheelbase},
              {"length", car.length},
              {"width", car.width},
              {"rear_overhang", car.rear_overhang},
              {"max_steer_angle", t.steer},
              {"max_steer_rate", t.rate},
              {"max_accel", t.accel},
              {"max_decel", t.decel}}},
            {"collision", "rectangle_grid_sweep"},
            {"constraints", constraints}};
}
}
