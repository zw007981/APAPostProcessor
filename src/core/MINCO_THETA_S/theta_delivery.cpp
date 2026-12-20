#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "../collision_check.h"
#include "theta_route.h"

namespace apa_post_processor::theta_route {
namespace {
using Point = Eigen::Vector2d;
using Curve = MincoThetaSTrajectory;
constexpr double EPS = 1e-8;

// 对速度基积分生成内部航点。实际输出仍通过两列共用的块消元重建。
// 局部原点为零，避免停车端高阶导数被大世界坐标污染。
Curve Rebuild(const Block& block, const Vector& x, double curvature) {
    const int count = block.pieces;
    const double length = x[block.length] * block.sign;
    std::vector<Point> points;
    points.reserve(count - 1);
    MincoThetaSBoundaryCondition2d end;
    for (int i = 1; i <= count; ++i) {
        const int j = i * (block.progress.size() - 1) / count;
        end.theta.pos = curvature * length *
                        block.basis.row(j).dot(x.segment(block.first, count));
        end.s.pos = length * block.progress[j];
        if (i < count) {
            points.emplace_back(end.theta.pos, end.s.pos);
        }
    }
    Curve curve;
    curve.setTrajectory({}, end, points, std::vector<double>(count, 1));
    return curve;
}

// 等时缩放不改变θ和s的归一化系数。试探取样仅估计下界，
// 放行必须由缩放后实际导数的区间检查决定。
double Duration(const Curve& curve, const MincoThetaSConfig& config) {
    double h = 0.01;
    for (int i = 0; i < curve.numSegments(); ++i) {
        for (int j = 0; j <= 16; ++j) {
            const auto sample = curve.evaluateSegmentOrders02(i, j / 16.);
            const double v = sample.d1.y(), a = sample.d2.y();
            h = std::max({h, std::abs(v) / config.max_velocity,
                          std::sqrt(std::abs(a) / config.max_acceleration)});
            Point first = sample.d1, second = sample.d2;
            if ((i == 0 && j == 0) ||
                (i + 1 == curve.numSegments() && j == 16)) {
                first = curve.evaluateSegment(i, j / 16., 3);
                second = curve.evaluateSegment(i, j / 16., 4) / 3;
            }
            first.x() *= config.wheelbase;
            second.x() *= config.wheelbase;
            const double rate =
                (first.y() * second.x() - first.x() * second.y()) /
                first.squaredNorm();
            h = std::max(h, std::abs(rate) / config.max_steer_rate);
        }
    }
    return 1.006 * h;
}

// 从交付时刻所在的单片积分，十点Gauss精确到十九次。
// 在片内把航向指数展开至三阶后乘四次速度，最高十九次。
Point Displacement(const Curve& curve, int piece, double heading, double left,
                   double right) {
    constexpr std::array<double, 5> ROOT{0.1488743389816312, 0.4333953941292472,
                                         0.6794095682990244, 0.8650633666889845,
                                         0.9739065285171717};
    constexpr std::array<double, 5> WEIGHT{
        0.2955242247147529, 0.2692667193099964, 0.2190863625159820,
        0.1494513491505806, 0.0666713443086881};
    const double mid = 0.5 * (right + left), half = 0.5 * (right - left);
    Point sum = Point::Zero();
    for (int j = 0; j < 5; ++j) {
        for (int sign : {-1, 1}) {
            const auto p = curve.evaluateSegmentOrders02(
                piece, mid + sign * ROOT[j] * half);
            const double theta = heading + p.d0.x();
            sum +=
                WEIGHT[j] * p.d1.y() * Point(std::cos(theta), std::sin(theta));
        }
    }
    return half * sum;
}

// 四轴分离下界。保守计入ESDF外圈，完整格的投影必须包含半格宽。
double Gap(const Context& ctx, const Point& position, double angle) {
    const double a = 0.5 * ctx.car.length, b = 0.5 * ctx.car.width;
    const Point u(std::cos(angle), std::sin(angle)), n(-u.y(), u.x());
    const Point center = position + (a - ctx.car.rear_overhang) * u;
    const double half = ctx.field.getResolution() / 2;
    const auto origin = ctx.field.getOrigin();
    const Point extent = a * u.cwiseAbs() + b * n.cwiseAbs();
    const Point relative = center - Point(origin.x, origin.y);
    const Point top =
        2 * half * Point(ctx.field.getWidth() - 1, ctx.field.getHeight() - 1);
    double gap = (relative.cwiseMin(top - relative) - extent).minCoeff() - half;
    const double support = half * (std::abs(u.x()) + std::abs(u.y()));
    // 格心已按行排列，纵向投影超出搜索带时已有足够的分离下界。
    gap = std::min(gap, 0.25);
    const double band = extent.y() + half + 0.251;
    const auto begin = std::lower_bound(
        ctx.cells.begin(), ctx.cells.end(), center.y() - band,
        [](const Point& point, double value) { return point.y() < value; });
    for (auto it = begin; it != ctx.cells.end() && it->y() <= center.y() + band;
         ++it) {
        const auto& cell = *it;
        const Point d = cell - center;
        const double world = (d.cwiseAbs() - extent).maxCoeff() - half;
        if (world < gap) {
            gap =
                std::min(gap, std::max({world, std::abs(d.dot(u)) - a - support,
                                        std::abs(d.dot(n)) - b - support}));
        }
    }
    return gap;
}

// 以左右端的分离轴证书覆盖两个半弧，覆盖不足时在实际曲线上二分。
double Sweep(const Context& ctx, const Curve& curve, int piece, double heading,
             double factor, double error, double left, double right,
             const Point& position, double first, double last, int depth) {
    const double ds = std::abs(curve.evaluateSegment(piece, right, 0).y() -
                               curve.evaluateSegment(piece, left, 0).y());
    const double lower = std::min(first, last) - 0.5 * factor * ds - error;
    if (lower > 1e-9) {
        return lower;
    }
    if (depth == 0 || std::min(first, last) <= error + 1e-9) {
        throw std::domain_error(depth == 0 ? "sweep_unresolved" : "contact");
    }
    const double mid = 0.5 * (left + right);
    const Point center =
        position + Displacement(curve, piece, heading, left, mid);
    const double gap =
        Gap(ctx, center, heading + curve.evaluateSegment(piece, mid, 0).x());
    return std::min(Sweep(ctx, curve, piece, heading, factor, error, left, mid,
                          position, first, gap, depth - 1),
                    Sweep(ctx, curve, piece, heading, factor, error, mid, right,
                          center, gap, last, depth - 1));
}

// 线性打轮与保持段。段端归运动侧，靠近速率跳变处补短时间步，
// 防止梯形配点把不同单侧导数误认为持续整步。
void AppendStop(Trajectory& output, const theta_motion::Steering& next,
                const MincoThetaSConfig& config) {
    const auto& options = config.delivery;
    const auto previous = output.back();
    const double delta = next.delta - previous.getDelta();
    const double duration = DwellTime(previous.getDelta(), next.delta,
                                      config.max_steer_rate, options);
    const double rest = options.parallel ? 0 : options.shift;
    const double turn = duration - rest;
    const auto add = [&](double t, double angle, double rate) {
        auto p = previous;
        p.setT(previous.getT() + t);
        p.setDelta(angle);
        p.setDeltaDot(rate);
        output.push_back(std::move(p));
    };
    const auto interval = [&](double start, double span, double rate) {
        if (span <= 0) {
            return;
        }
        const double edge = std::min(span / 3, std::min(0.0015, options.step));
        const int count = std::max(
            1, static_cast<int>(std::ceil((span - 2 * edge) / options.step)));
        for (int j = 0; j <= count; ++j) {
            const double t = edge + j * ((span - 2 * edge) / count);
            add(start + t, previous.getDelta() + rate * t, rate);
        }
    };
    interval(0, rest, 0);
    if (turn > 1e-10) {
        if (rest > 0) {
            add(rest, previous.getDelta(), 0);
        }
        interval(rest, turn, delta / turn);
    }
    add(duration, next.delta, next.omega);
}

// 逐点核验时钟及离散自行车配点，含零速、跨段与末点。
void Pair(const TrajectoryPoint& p, const TrajectoryPoint& q, double wheelbase,
          const MincoThetaSConfig& c) {
    const double dt = q.getT() - p.getT();
    if (!(dt > 0 && dt <= c.delivery.step + EPS)) {
        throw std::domain_error("clock");
    }
    const Point a = p.getV() * Point(std::cos(p.theta), std::sin(p.theta));
    const Point b = q.getV() * Point(std::cos(q.theta), std::sin(q.theta));
    const Point d(q.x - p.x, q.y - p.y);
    const double turn = (p.getV() * std::tan(p.getDelta()) +
                         q.getV() * std::tan(q.getDelta())) /
                        wheelbase;
    const double dv = q.getV() - p.getV(), dd = q.getDelta() - p.getDelta();
    if (!(d.norm() <= c.delivery.spacing + EPS && p.getV() * q.getV() >= 0 &&
          std::abs(dv) <= (c.max_acceleration + EPS) * dt &&
          std::abs(dd) <= (c.max_steer_rate + EPS) * dt &&
          (d - 0.5 * dt * (a + b)).norm() <= 0.001 &&
          std::abs(std::remainder(q.theta - p.theta, 2 * PI) -
                   0.5 * dt * turn) <= 0.001 &&
          std::abs(dv - 0.5 * dt * (p.getA() + q.getA())) <= 0.01 &&
          std::abs(dd - 0.5 * dt * (p.getDeltaDot() + q.getDeltaDot())) <=
              0.002)) {
        throw std::domain_error("dynamics");
    }
}
}

double DwellTime(double before, double after, double rate,
                 const DeliveryOptions& options) {
    const double difference = std::abs(after - before);
    if (!(rate > 0 && std::isfinite(rate) && std::isfinite(difference) &&
          options.shift > 0) ||
        (!options.resteer && difference > EPS)) {
        throw std::domain_error("shift_capability");
    }
    const double transfer = options.resteer ? difference / rate : 0;
    if (!(transfer <= 120)) {
        throw std::domain_error("shift_horizon");
    }
    return options.parallel ? std::max(options.shift, transfer)
                            : options.shift + transfer;
}

void CheckSamples(const Context& ctx, const Output& output) {
    const auto& trajectory = output.trajectory;
    const auto& path = output.path;
    const auto& c = ctx.config;
    if (trajectory.size() < 2 || path.size() != trajectory.size() ||
        trajectory.front().getT() != 0 || trajectory.front().getV() != 0 ||
        trajectory.back().getV() != 0) {
        throw std::domain_error("missing_boundary");
    }
    size_t index = 0;
    const auto same = [](const auto& p, const auto& q) {
        return p.x == q.x && p.y == q.y && p.theta == q.theta &&
               p.getT() == q.getT() && p.getV() == q.getV() &&
               p.getA() == q.getA() && p.getDelta() == q.getDelta() &&
               p.getDeltaDot() == q.getDeltaDot();
    };
    const auto& runs = path.getManeuvers();
    for (size_t i = 0; i < runs.size(); ++i) {
        const auto& points = runs[i].points;
        const int sign = runs[i].direction == Direction::FORWARD ? 1 : -1;
        if (points.size() < 3 || points.front().getV() != 0 ||
            points.back().getV() != 0 || points.front().getA() != 0 ||
            points.back().getA() != 0 ||
            (i && (!same(runs[i - 1].points.back(), points.front()) ||
                   runs[i - 1].direction == runs[i].direction))) {
            throw std::domain_error("path_seam");
        }
        // 用最终样本反查停车窗。静止时禁止用梯形残差容差掩盖漂移。
        size_t departure = 0;
        while (departure + 1 < points.size() &&
               points[departure + 1].getV() == 0) {
            ++departure;
        }
        if ((departure > 0) != (i > 0) || departure + 2 > points.size()) {
            throw std::domain_error("missing_shift");
        }
        for (size_t j = departure + 1; j + 1 < points.size(); ++j) {
            if (!(sign * points[j].getV() > 0)) {
                throw std::domain_error("direction");
            }
        }
        if (!i) {
            continue;
        }
        const auto& start = points.front();
        const double change = points[departure].getDelta() - start.getDelta();
        const double required =
            DwellTime(start.getDelta(), points[departure].getDelta(),
                      c.max_steer_rate, c.delivery);
        const double delay = c.delivery.parallel ? 0 : c.delivery.shift;
        const double slope =
            required - delay > 1e-10 ? change / (required - delay) : 0;
        if (std::abs(points[departure].getT() - start.getT() - required) >
            EPS) {
            throw std::domain_error("shift_time");
        }
        for (size_t j = 1; j <= departure; ++j) {
            const auto& p = points[j];
            const double t = p.getT() - start.getT() - delay;
            if (p.x != start.x || p.y != start.y || p.theta != start.theta ||
                p.getA() != 0 ||
                std::abs(p.getDelta() - start.getDelta() -
                         std::max(0., t) * slope) > EPS ||
                (j < departure &&
                 std::abs(p.getDeltaDot() - (t > 1e-11 ? slope : 0)) > EPS)) {
                throw std::domain_error("shift_state_" + std::to_string(i));
            }
        }
    }
    path.forEach([&](const auto& p) {
        if (!same(p, trajectory[index])) {
            throw std::domain_error("path_sample_" + std::to_string(index));
        }
        ++index;
    });
    for (size_t i = 0; i < trajectory.size(); ++i) {
        const auto& p = trajectory[i];
        if (!(std::isfinite(p.x) && std::isfinite(p.y) &&
              std::isfinite(p.theta) && std::isfinite(p.getT()) &&
              std::abs(p.getV()) <= c.max_velocity + EPS &&
              std::abs(p.getA()) <= c.max_acceleration + EPS &&
              std::abs(p.getDelta()) <= c.max_steer_angle + EPS &&
              std::abs(p.getDeltaDot()) <= c.max_steer_rate + EPS)) {
            throw std::domain_error("physical_" + std::to_string(i));
        }
        if (i > 0) {
            try {
                Pair(trajectory[i - 1], p, c.wheelbase, c);
            } catch (const std::domain_error& error) {
                throw std::domain_error(std::string(error.what()) + "_" +
                                        std::to_string(i));
            }
        }
    }
    const auto match = [](const auto& p, const auto& q, double distance,
                          double angle) {
        return std::hypot(p.x - q.x, p.y - q.y) <= distance &&
               std::abs(std::remainder(p.theta - q.theta, 2 * PI)) <= angle;
    };
    if (!match(trajectory.front(), ctx.input.front(), EPS, EPS) ||
        !match(trajectory.back(), ctx.input.back(),
               std::min(0.05, c.terminal_position_tolerance),
               std::min(1.5, c.terminal_heading_tolerance_deg) * DEG2RAD)) {
        throw std::domain_error("terminal");
    }
    // 与原外圆门同一局部圆心和半径，保留最深处的展平下标。
    double worst = 0;
    size_t sample = 0;
    for (size_t i = 0; i < trajectory.size(); ++i) {
        const auto& p = trajectory[i];
        const double cosine = std::cos(p.theta), sine = std::sin(p.theta);
        for (const auto& offset : ctx.offsets) {
            const double x = p.x + offset.x() * cosine - offset.y() * sine;
            const double y = p.y + offset.x() * sine + offset.y() * cosine;
            const double depth =
                ctx.model.getOuterRadius() - ctx.field.getDist(x, y);
            if (!std::isfinite(depth)) {
                throw std::domain_error("outer_nonfinite_" + std::to_string(i));
            }
            if (depth > worst) {
                worst = depth;
                sample = i;
            }
        }
    }
    if (worst > 0.02) {
        throw std::domain_error("outer_circle_" + std::to_string(sample));
    }
}

Output Deliver(const Context& ctx, const Solution& solution, Json& diagnostic) {
    const auto& c = ctx.config;
    const auto& options = c.delivery;
    Output result;
    auto& trajectory = result.trajectory;
    trajectory.reserve(256 * solution.blocks.size());
    auto& runs = result.path.getManeuvers();
    runs.reserve(solution.blocks.size());
    const auto& initial = ctx.input.front();
    double angle = initial.theta;
    Point position(initial.x, initial.y);
    const double curvature = std::tan(c.max_steer_angle) / c.wheelbase;
    const double bound = std::tan(c.max_steer_angle + EPS) / c.wheelbase;
    const double factor =
        1 + bound * std::hypot(std::max(ctx.car.rear_overhang,
                                        ctx.car.length - ctx.car.rear_overhang),
                               0.5 * ctx.car.width);
    double gap = Gap(ctx, position, angle);
    double lower = gap, error = 0;
    int direction = 0;
    double arc = 0;
    Json legs = Json::array();
    for (const auto& block : solution.blocks) {
        const auto curve = Rebuild(block, solution.x, curvature);
        const double h = Duration(curve, c);
        if (!(h > 0 && h < 100 && direction != block.sign)) {
            throw std::domain_error("duration_or_direction");
        }
        Json pieces = Json::array();
        const size_t start = trajectory.empty() ? 0 : trajectory.size() - 1;
        Json leg = {{"sign", block.sign}, {"arrival", start}, {"s_start", arc}};
        direction = block.sign;
        // 不允许从旧方向标签推断可消性。两端必须有真实的可消双根，
        // 片内即使只有相切也拒绝，避免给停车点分配第二种语义。
        for (int i = 0; i < block.pieces; ++i) {
            const bool first = i == 0, last = i + 1 == block.pieces;
            auto rates =
                theta_motion::PieceRates(curve, i, first ? 2 : 0, last ? 2 : 0);
            rates.duration = h;
            for (int j = 0; j < 5; ++j) {
                rates.v[j] /= h;
                rates.yaw[j] /= h;
            }
            const auto check = theta_motion::Certify(rates, direction, c);
            if (check.status != theta_motion::Status::PASS ||
                check.zeros.size() != size_t(first) + size_t(last) ||
                (first && (check.zeros.front().u != 0 ||
                           check.zeros.front().after != direction)) ||
                (last && (check.zeros.back().u != 1 ||
                          check.zeros.back().before != direction))) {
                diagnostic["leg"] = legs.size();
                diagnostic["piece"] = i;
                diagnostic["event"] = check.first.value_or(0);
                throw std::domain_error(
                    "motion_" + std::to_string(static_cast<int>(check.status)) +
                    "_leg_" + std::to_string(legs.size()) + "_piece_" +
                    std::to_string(i));
            }
            if (first) {
                if (trajectory.empty()) {
                    TrajectoryPoint p(initial);
                    p.setT(0);
                    p.setV(0);
                    p.setA(0);
                    p.setDelta(check.start.delta);
                    p.setDeltaDot(check.start.omega);
                    trajectory.push_back(p);
                } else {
                    AppendStop(trajectory, check.start, c);
                }
                leg["departure"] = trajectory.size() - 1;
                leg["begin"] = trajectory.back().getT();
            }
            const double start_time = trajectory.back().getT();
            const int steps =
                std::max({4, static_cast<int>(std::ceil(h / options.step)),
                          static_cast<int>(std::ceil(h * check.peaks[0].upper /
                                                     options.spacing))});
            const auto coefficients = [&](const Curve::CoeffMatrix& values,
                                          double base) {
                std::array<double, 6> column{};
                std::copy_n(values.col(i).data(), 6, column.data());
                column[0] += base;
                return column;
            };
            pieces.push_back(
                {{"duration", h},
                 {"begin", start_time},
                 {"steps", steps},
                 {"theta", coefficients(curve.coeffsTheta(), angle)},
                 {"s", coefficients(curve.coeffsS(), arc)}});
            for (int j = 1; j <= steps; ++j) {
                const double left = (j - 1.) / steps, right = double(j) / steps;
                const auto state = curve.evaluateSegmentOrders02(i, right);
                const double theta = angle + state.d0.x();
                const Point next =
                    position + Displacement(curve, i, angle, left, right);
                const double after = Gap(ctx, next, theta);
                const double ds = std::abs(
                    state.d0.y() - curve.evaluateSegment(i, left, 0).y());
                // 精确积分与正权求积的Taylor余项各一份。
                // 航向展开中心取角度范围中点，最坏偏差不超过κΔs/2。
                const double radius = bound * ds / 2;
                error += ds * std::pow(radius, 4) / 12 + 1e-11;
                try {
                    lower = std::min(
                        lower, Sweep(ctx, curve, i, angle, factor, error + 1e-9,
                                     left, right, position, gap, after, 16));
                } catch (const std::domain_error& e) {
                    diagnostic["index"] = trajectory.size();
                    diagnostic["gap"] = after;
                    throw std::domain_error(std::string(e.what()) + "_" +
                                            std::to_string(trajectory.size()));
                }
                gap = after;
                position = next;
                TrajectoryPoint p(position.x(), position.y(), theta);
                p.setT(start_time + h * right);
                if (j == steps && last) {
                    p.setV(0);
                    p.setA(0);
                    p.setDelta(check.end.delta);
                    p.setDeltaDot(check.end.omega);
                } else {
                    const double v = state.d1.y(),
                                 y = c.wheelbase * state.d1.x();
                    p.setV(v / h);
                    p.setA(state.d2.y() / (h * h));
                    p.setDelta(std::atan(y / v));
                    p.setDeltaDot(
                        (v * c.wheelbase * state.d2.x() - y * state.d2.y()) /
                        ((v * v + y * y) * h));
                }
                trajectory.push_back(p);
            }
        }
        const auto end = curve.evaluateSegment(block.pieces - 1, 1, 0);
        angle += end.x();
        arc += end.y();
        leg["pieces"] = std::move(pieces);
        leg["finish"] = trajectory.size() - 1;
        legs.push_back(std::move(leg));
        runs.emplace_back(
            std::vector<TrajectoryPoint>(trajectory.begin() + start,
                                         trajectory.end()),
            direction > 0 ? Direction::FORWARD : Direction::BACKWARD);
    }
    result.path.finalize();
    trajectory.finalizeKappa(c.wheelbase);
    const auto& end = trajectory.back();
    const auto& goal = ctx.input.back();
    const double distance = std::hypot(end.x - goal.x, end.y - goal.y);
    const double heading =
        std::abs(std::remainder(end.theta - goal.theta, 2 * PI));
    diagnostic["terminal_m"] = distance;
    diagnostic["terminal_rad"] = heading;
    diagnostic["terminal_ok"] =
        distance <= std::min(0.05, c.terminal_position_tolerance) &&
        heading <= std::min(1.5, c.terminal_heading_tolerance_deg) * DEG2RAD;
    diagnostic["samples"] = trajectory.size();
    CheckSamples(ctx, result);
    result.evidence = {{"legs", std::move(legs)},
                       {"sweep_lower", lower},
                       {"integration_error", error}};
    return result;
}
}
