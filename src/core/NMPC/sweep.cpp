#include "sweep.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "motion_check.h"

namespace apa_post_processor::nmpc_delivery {
namespace {
using Point = Eigen::Vector2d;
using State = Eigen::Matrix<double, 7, 1>;
using Json = nlohmann::json;

// 格心按行排序，查询时只需访问车身纵向包围带。
std::vector<Point> Occupied(const ESDFMap& field) {
    std::vector<Point> cells;
    cells.reserve(field.size());
    const auto origin = field.getOrigin();
    const double h = field.getResolution();
    for (int row = 0; row < field.getHeight(); ++row) {
        for (int col = 0; col < field.getWidth(); ++col) {
            if (field.rawOccupied(row, col)) {
                cells.emplace_back(origin.x + col * h, origin.y + row * h);
            }
        }
    }
    return cells;
}

// 对世界坐标轴与车体轴做四轴分离检测。每个正投影间隙都是
// 欧氏距离的下界，完整方格的支撑函数须包含半格宽。
double BodyGap(const Context& ctx, const std::vector<Point>& cells,
               const Point& rear, const Point& axis) {
    const double a = ctx.vehicle.length / 2, b = ctx.vehicle.width / 2;
    const double h = ctx.map.getResolution() / 2;
    const Point center = rear + (a - ctx.vehicle.rear_overhang) * axis;
    const Point side(-axis.y(), axis.x());
    const Point extent = a * axis.cwiseAbs() + b * side.cwiseAbs();
    const auto origin = ctx.map.getOrigin();
    const Point lower(origin.x - h, origin.y - h);
    const Point upper =
        lower + 2 * h * Point(ctx.map.getWidth(), ctx.map.getHeight());
    double gap =
        ((center - lower).cwiseMin(upper - center) - extent).minCoeff();
    // 截断远处下界可以限定扫描带宽，不改变碰撞判定。
    gap = std::min(gap, 0.5);
    const double band = extent.y() + h + 0.5;
    const double support = h * axis.cwiseAbs().sum();
    const auto first = std::lower_bound(
        cells.begin(), cells.end(), center.y() - band,
        [](const Point& cell, double y) { return cell.y() < y; });
    for (auto it = first; it != cells.end() && it->y() <= center.y() + band;
         ++it) {
        const Point delta = center - *it;
        const double world = (delta.cwiseAbs() - extent).maxCoeff() - h;
        if (world >= gap) {
            continue;
        }
        gap = std::min(gap,
                       std::max({world, std::abs(delta.dot(axis)) - a - support,
                                 std::abs(delta.dot(side)) - b - support}));
        if (gap <= 0) {
            break;
        }
    }
    return gap;
}

// 独立累计曲线和局部控制曲线共用复合中点积分。
// 速度、转角各为二次式。用航向和位置的三阶导数上界
// 累计求积误差，同时覆盖由航向误差引起的位置偏差。
void Advance(State& x, const stc_SQP::Vector& u, double h, double base,
             double speed, double accel, double angle, double rate,
             double& heading_error, double& position_error) {
    const double tangent = std::tan(angle);
    const double kappa = tangent / base;
    const double slope = (1.0 + tangent * tangent) / base;
    const double yaw = speed * kappa;
    const double yaw_rate = accel * kappa + speed * slope * rate;
    const double yaw_second =
        std::abs(u(0)) * kappa + 2 * accel * slope * rate +
        speed * slope * (std::abs(u(1)) + 2 * tangent * rate * rate);
    const double third =
        std::abs(u(0)) + 2 * accel * yaw + speed * (yaw_rate + yaw * yaw);
    const double half = h / 2;
    const double v = x(3) + half * (x(5) + half * u(0) / 2);
    const double steer = x(4) + half * (x(6) + half * u(1) / 2);
    const double change = h * v * std::tan(steer) / base;
    const double mid = x(2) + change / 2;
    x(0) += h * v * std::cos(mid);
    x(1) += h * v * std::sin(mid);
    x(2) += change;
    x(3) += h * (x(5) + half * u(0));
    x(4) += h * (x(6) + half * u(1));
    x.tail<2>() += h * u;
    // 中点位置求积使用首末航向均值，另计线性插值误差。
    heading_error += yaw_second * h * h * h / 24;
    position_error += third * h * h * h / 24 +
                      h * speed * (heading_error + yaw_rate * h * h / 8);
}
}

Json Sweep(const Context& ctx, const stc_SQP::Trajectory& curve,
           const stc_SQP::Vector& initial, const std::vector<double>& dt,
           const std::vector<Point>& centers) {
    return detail::SweepWorkspace(ctx).check(curve, initial, dt, centers);
}

Json detail::SweepWorkspace::check(const stc_SQP::Trajectory& curve,
                                   const stc_SQP::Vector& initial,
                                   const std::vector<double>& dt,
                                   const std::vector<Point>& centers) {
    const auto& ctx = context;
    const auto& car = ctx.vehicle;
    const auto& map = ctx.map;
    Json report = {{"passed", false}, {"reason", "invalid geometry"}};
    if (centers.empty() ||
        !(car.length > 0 && car.width > 0 && car.rear_overhang >= 0 &&
          car.rear_overhang < car.length) ||
        !std::isfinite(car.length + car.width) || dt.empty() ||
        curve.x.size() != dt.size() + 1 || curve.u.size() != dt.size() ||
        initial.size() != 7 || !initial.allFinite()) {
        return report;
    }
    if (!cells_) {
        cells_ = Occupied(map);
    }
    const double radius = ctx.footprint.getOuterRadius();
    const double arm =
        std::hypot(std::max(car.rear_overhang, car.length - car.rear_overhang),
                   car.width / 2);
    const double tolerance = std::min(0.02, ctx.config.max_collision_depth);
    const nmpc_motion::Limits limits(car, ctx.config.path_to_ocp_config);
    double body = std::numeric_limits<double>::infinity(), circle = body;
    double heading_error = 0, position_error = 0;
    constexpr double STEP = 0.0025;
    constexpr int BUDGET = 2000000;
    int count = 0;
    State continuous = initial;
    report = {{"passed", false},
              {"outer_tolerance_m", tolerance},
              {"max_step_s", STEP},
              {"reason", "unresolved"}};
    // 记录最小下界和失败位置。相邻格的有符号距离最多相差两格，
    // 双线性场在图内的梯度模长不超过2√2。
    const auto check = [&](const State& x, double travel, std::size_t k,
                           double time, const char* mode) {
        if (!x.allFinite() || !std::isfinite(travel)) {
            return false;
        }
        const Point axis(std::cos(x(2)), std::sin(x(2)));
        const Point rear = x.head<2>();
        const double gap = BodyGap(ctx, *cells_, rear, axis);
        const double bound = gap - travel;
        if (bound < body) {
            body = bound;
            report["body_lower_m"] = body;
            report["body_at"] = {k, time, mode};
        }
        double outer = std::numeric_limits<double>::infinity();
        const Point side(-axis.y(), axis.x());
        const auto origin = map.getOrigin();
        for (const auto& center : centers) {
            const Point p = rear + axis * center.x() + side * center.y();
            if (!map.inMap(p.x(), p.y()) || p.x() - travel < origin.x ||
                p.y() - travel < origin.y ||
                p.x() + travel >=
                    origin.x + map.getWidth() * map.getResolution() ||
                p.y() + travel >=
                    origin.y + map.getHeight() * map.getResolution()) {
                report["reason"] = "outside or unresolved boundary";
                report["failure_at"] = {k, time, mode};
                return false;
            }
            outer = std::min(outer, map.getDist(p.x(), p.y()) - radius);
        }
        const double lower = outer - 2 * std::sqrt(2.0) * travel;
        if (lower < circle) {
            circle = lower;
            report["outer_lower_m"] = circle;
            report["outer_at"] = {k, time, mode};
        }
        if (bound <= 0 || lower < -tolerance) {
            report["reason"] = gap <= 0             ? "body contact or outside"
                               : outer < -tolerance ? "outer intrusion"
                                                    : "unresolved";
            report["failure_at"] = {k, time, mode};
            return false;
        }
        return true;
    };
    for (std::size_t k = 0; k < dt.size(); ++k) {
        const double required = std::ceil(dt[k] / STEP);
        if (!(dt[k] > 0 && required <= BUDGET - count) ||
            curve.x[k].size() != 7 || curve.x[k + 1].size() != 7 ||
            curve.u[k].size() != 2) {
            report["reason"] = "invalid interval or sweep budget";
            return report;
        }
        const int steps = static_cast<int>(required);
        count += steps;
        const double h = dt[k] / steps;
        const auto& u = curve.u[k];
        // 每个子区间由距左端不超过一步的车身运动上界覆盖。
        for (bool global : {false, true}) {
            State state = global ? continuous : State(curve.x[k]);
            const auto motion =
                nmpc_motion::Inspect(state, u, dt[k], 1, limits);
            const double speed = motion.speed.value + 1e-9;
            const double angle = motion.angle.value + 1e-9;
            const double accel =
                std::max(motion.acceleration.value, motion.braking.value) +
                1e-9;
            const double rate = motion.rate.value + 1e-9;
            if (!(angle < PI / 2)) {
                return report;
            }
            const double travel =
                h * speed * (1 + arm * std::tan(angle) / car.wheelbase);
            double yaw_error = global ? heading_error : 0;
            double xy_error = global ? position_error : 0;
            for (int i = 0; i < steps; ++i) {
                const double bound = travel + xy_error + arm * yaw_error + 1e-7;
                if (!check(state, bound, k, h * i,
                           global ? "continuous" : "local")) {
                    return report;
                }
                Advance(state, u, h, car.wheelbase, speed, accel, angle, rate,
                        yaw_error, xy_error);
            }
            if (global) {
                continuous = state;
                heading_error = yaw_error;
                position_error = xy_error;
            }
        }
    }
    if (!check(curve.x.back(), 0, dt.size() - 1, dt.back(), "terminal")) {
        return report;
    }
    report["substeps"] = count;
    report["position_error_m"] = position_error;
    report["heading_error_rad"] = heading_error;
    report["passed"] = true;
    report["reason"] = "clear";
    return report;
}
}
