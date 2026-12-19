#include "spatial_obstacles.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "../../NMPC/vehicle_circle_geometry.h"
#include "spatial_bounds.h"

namespace apa_post_processor {
namespace {
using Point = Eigen::Vector2d;
// 直接对双线性距离插值求导，不能用另行差分的梯度场。
PoseMeasure Distance(const ESDFMap& field, const Point& p) {
    const auto origin = field.getOrigin();
    const Point lower(origin.x, origin.y);
    const double step = field.getResolution();
    const Point last(field.getWidth() - 1, field.getHeight() - 1);
    const Point grid = ((p - lower) / step).cwiseMax(0.).cwiseMin(last);
    const Point index = grid.array().floor();
    const Point ratio = grid - index;
    const auto value = [&](double dx, double dy) {
        const Point q = lower + step * (index + Point(dx, dy)).cwiseMin(last);
        return field.getDist(q.x(), q.y());
    };
    const double a = value(0, 0), b = value(1, 0), c = value(0, 1),
                 d = value(1, 1);
    PoseMeasure result;
    result.margin = field.getDist(p.x(), p.y());
    result.gradient.x() =
        ((b - a) * (1 - ratio.y()) + (d - c) * ratio.y()) / step;
    result.gradient.y() =
        ((c - a) * (1 - ratio.x()) + (d - b) * ratio.x()) / step;
    if (!field.inMap(p.x(), p.y())) {
        result.outside = true;
        // 图外恢复场保留沿边界的切向导数。
        const Point upper = lower + step * (last + Point::Ones());
        const Point delta = p - p.cwiseMax(lower).cwiseMin(upper);
        if (delta.norm() > EPSILON) {
            for (int axis = 0; axis < 2; ++axis) {
                if (delta[axis] != 0) {
                    result.gradient[axis] = -delta[axis] / delta.norm();
                }
            }
        }
    }
    return result;
}

// 单轴投影间隙；转动轴与固定轴均对车头航向求导。
double Sign(double value) { return (value > 0) - (value < 0); }
}

SpatialObstacles::SpatialObstacles(const GridMap& grid,
                                   const VehicleParams& car)
    : SpatialObstacles(grid, car, VehicleFootprintModel(car, 233, 2, 4)) {}

SpatialObstacles::SpatialObstacles(const GridMap& grid,
                                   const VehicleParams& car,
                                   const VehicleFootprintModel& model)
    : field_(grid), car_(car) {
    if (!(std::isfinite(car.length) && std::isfinite(car.width) &&
          car.rear_overhang >= 0 && car.rear_overhang < car.length &&
          car.wheelbase > 0 && std::isfinite(car.wheelbase) &&
          car.max_steer_angle > 0 && car.max_steer_angle < M_PI_2)) {
        throw std::invalid_argument("车身或转向几何非法");
    }
    car_.max_kappa = std::tan(car.max_steer_angle) / car.wheelbase;

    offsets_ = vehicle_circle_geometry::ExtractLocalCircleCenters(
        model, CircleType::OUTER);
    radius_ = model.getOuterRadius();
    const auto& data = grid.getOccupancyData();
    cells_.reserve(std::count(data.begin(), data.end(), 1));
    for (int r = 0; r < grid.getHeight(); ++r) {
        for (int c = 0; c < grid.getWidth(); ++c) {
            if (grid.isOccupied(r, c)) {
                const auto p = grid.getPosition(r, c);
                cells_.emplace_back(p.x, p.y);
            }
        }
    }
}

PoseMeasure SpatialObstacles::penalty(const SpatialSample& pose) const {
    PoseMeasure result;
    const Eigen::Rotation2Dd rotation(pose.heading);
    for (const auto& offset : offsets_) {
        const Point arm = rotation * offset;
        const Point center = pose.position + arm;
        const double gap = field_.getDist(center.x(), center.y()) - radius_;
        result.margin = std::min(result.margin, gap);
        if (gap >= 0.2) {
            continue;
        }
        auto distance = Distance(field_, center);
        result.outside |= distance.outside;
        distance.gradient.z() =
            arm.x() * distance.gradient.y() - arm.y() * distance.gradient.x();
        const auto layer = [&](double margin, double weight) {
            const double violation = std::max(0., margin - gap);
            result.cost += weight * violation * violation * violation;
            result.gradient -=
                3 * weight * violation * violation * distance.gradient;
        };
        layer(0.02, 1200);
        layer(0.2, 12);
    }
    return result;
}

PoseMeasure SpatialObstacles::clearance(const SpatialSample& pose) const {
    const Point e(std::cos(pose.heading), std::sin(pose.heading));
    const Point n(-e.y(), e.x());
    const double a = car_.length / 2, b = car_.width / 2,
                 h = field_.getResolution() / 2;
    const double offset = a - car_.rear_overhang;
    const Point center = pose.position + offset * e;
    const Point extent = a * e.cwiseAbs() + b * n.cwiseAbs();
    const auto origin = field_.getOrigin();
    const Point lower(origin.x - h, origin.y - h);
    const Point upper =
        lower + 2 * h * Point(field_.getWidth(), field_.getHeight());
    PoseMeasure result;
    // 地图边界与车体的最小净距。
    for (int j = 0; j < 2; ++j) {
        const double derivative = a * Sign(e[j]) * n[j] - b * Sign(n[j]) * e[j];
        for (double sign : {1., -1.}) {
            const double gap =
                (sign > 0 ? center[j] - lower[j] : upper[j] - center[j]) -
                extent[j];
            if (gap < result.margin) {
                result.margin = gap;
                result.gradient.setZero();
                result.gradient[j] = sign;
                result.gradient.z() = sign * offset * n[j] - derivative;
            }
        }
    }
    result.outside = result.margin <= 1e-10;
    if (result.outside) {
        return result;
    }
    // 世界坐标轴和车身轴共四条。任一正间隙都是距离的下界。
    for (const auto& cell : cells_) {
        const Point delta = center - cell;
        const Point world = delta.cwiseAbs() - extent - Point(h, h);
        if (world.maxCoeff() >= result.margin) {
            continue;
        }
        const double support = h * (std::abs(e.x()) + std::abs(e.y()));
        const double ds = h * (Sign(e.x()) * n.x() + Sign(e.y()) * n.y());
        const double along = delta.dot(e), side = delta.dot(n);
        const std::array<double, 4> gaps = {world.x(), world.y(),
                                            std::abs(along) - a - support,
                                            std::abs(side) - b - support};
        const auto axis = std::max_element(gaps.begin(), gaps.end());
        if (*axis >= result.margin) {
            continue;
        }
        result.margin = *axis;
        const int j = static_cast<int>(axis - gaps.begin());
        if (j < 2) {
            result.gradient.setZero();
            result.gradient[j] = Sign(delta[j]);
            result.gradient.z() = Sign(delta[j]) * offset * n[j] -
                                  a * Sign(e[j]) * n[j] + b * Sign(n[j]) * e[j];
        } else if (j == 2) {
            result.gradient.head<2>() = Sign(along) * e;
            result.gradient.z() = Sign(along) * side - ds;
        } else {
            result.gradient.head<2>() = Sign(side) * n;
            result.gradient.z() = Sign(side) * (offset - along) - ds;
        }
    }
    return result;
}

SweepReport SpatialObstacles::sweep(const SpatialCandidate& candidate,
                                    int depth) const {
    SweepReport report;
    if (!candidate.feasible || candidate.segments.empty() || depth < 0 ||
        depth > 30) {
        return report;
    }
    const double arm = std::hypot(
        std::max(car_.rear_overhang, car_.length - car_.rear_overhang),
        car_.width / 2);
    const double bound = 1 + arm * car_.max_kappa;
    for (size_t i = 0; i < candidate.segments.size(); ++i) {
        const auto& leg = candidate.segments[i];
        if (!(leg.length > 0 && std::isfinite(leg.length)) ||
            leg.wheelbase != car_.wheelbase ||
            leg.check.status != SpatialStatus::FEASIBLE ||
            (leg.polynomial ? spatial_detail::CheckGeometry(
                                  leg.polynomial->pieces(), car_.wheelbase,
                                  car_.max_steer_angle, 40)
                                      .status != SpatialStatus::FEASIBLE
                            : std::abs(leg.start.curvature) > car_.max_kappa)) {
            return {SweepStatus::UNRESOLVED, 0, i, 0, leg.length};
        }
        // 中点到两端用统一位移界，停驻由端点覆盖。
        const auto visit = [&](auto&& self, double left, double right,
                               int remaining) -> bool {
            const double mid = (left + right) / 2;
            const auto gap = this->clearance(leg.atLength(mid));
            if (!(gap.margin > 1e-10)) {
                report = {
                    gap.outside ? SweepStatus::OUTSIDE : SweepStatus::CONTACT,
                    gap.margin, i, left, right};
                return false;
            }
            const double lower = gap.margin - bound * (right - left) / 2 - 1e-9;
            if (lower > 0) {
                if (lower < report.margin) {
                    report = {SweepStatus::CLEAR, lower, i, left, right};
                }
                return true;
            }
            if (remaining == 0) {
                report = {SweepStatus::UNRESOLVED, lower, i, left, right};
                return false;
            }
            return self(self, left, mid, remaining - 1) &&
                   self(self, mid, right, remaining - 1);
        };
        if (!visit(visit, 0, 0, 0) ||
            !visit(visit, leg.length, leg.length, 0) ||
            !visit(visit, 0, leg.length, depth)) {
            return report;
        }
    }
    return report;
}

AvoidanceOptimizer::AvoidanceOptimizer(
    SpatialProblem problem, std::shared_ptr<const SpatialObstacles> obstacles,
    SpatialOptions options)
    : SpatialOptimizer(std::move(problem), options) {
    if (!obstacles) {
        throw std::invalid_argument("缺少静态地图");
    }
    obstacles_ = std::move(obstacles);
}
}
