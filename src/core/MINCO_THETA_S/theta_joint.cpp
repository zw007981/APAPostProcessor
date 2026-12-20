#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>

#include "theta_map.h"
#include "theta_route.h"

namespace apa_post_processor::theta_route {
namespace {
// 四次速度基的原函数是五次基的后缀和。重端节点处舍去
// 首尾各两个速度基，即可同时满足v=r=a=α=0且内部严格同向。
Matrix IntegralBasis(int count, int intervals, double taper) {
    const int rows = count * intervals;
    Matrix table(rows + 1, count);
    Vector basis(count + 5);
    const auto knot = [count](int i) { return std::clamp(i - 5, 0, count); };
    for (int j = 0; j <= rows; ++j) {
        const double u = static_cast<double>(j) / intervals;
        const int span = std::min(count - 1, j / intervals) + 5;
        basis.setZero();
        basis[span] = 1;
        for (int degree = 1; degree <= 5; ++degree) {
            double carry = 0;
            for (int i = span - degree + 1; i <= span; ++i) {
                const double value = basis[i] / (knot(i + degree) - knot(i));
                basis[i - 1] = carry + (knot(i + degree) - u) * value;
                carry = (u - knot(i)) * value;
            }
            basis[span] = carry;
        }
        double sum = basis[count + 4] + basis[count + 3];
        for (int i = count - 1; i >= 0; --i) {
            sum += basis[i + 3];
            const double weight =
                std::min(1.0, (std::min(i, count - 1 - i) + 0.65) /
                                  (1 + taper * (count - 2)));
            table(j, i) = sum * (knot(i + 8) - knot(i + 3)) * weight;
        }
    }
    table /= table.row(rows).sum();
    return table;
}

// 从前端按实际弧长、展开角建立各块初值，跨换向时共享指定的单侧角。
Solution Prepare(const Topology& source, const MincoThetaSConfig& config) {
    const auto& options = config.delivery;
    const double kappa = std::tan(config.max_steer_angle) / config.wheelbase;
    Solution solution;
    solution.blocks.reserve(source.size());
    std::vector<double> variables;
    variables.reserve(source.size() * 33);
    variables.resize(source.size());
    for (const auto& seed : source) {
        const auto& points = seed.points;
        std::vector<double> distance(points.size(), 0);
        std::vector<double> angle(points.size(), 0);
        for (size_t j = 1; j < points.size(); ++j) {
            distance[j] =
                distance[j - 1] + std::hypot(points[j].x - points[j - 1].x,
                                             points[j].y - points[j - 1].y);
            angle[j] =
                angle[j - 1] +
                std::remainder(points[j].theta - points[j - 1].theta, 2 * PI);
        }
        const double length = distance.back();
        if (!(length > 0 && length <= 500)) {
            throw std::domain_error("invalid_length");
        }
        Block block;
        block.sign = seed.sign;
        block.pieces =
            std::clamp(static_cast<int>(std::ceil(length / options.piece)),
                       options.minimum, 32);
        block.basis =
            IntegralBasis(block.pieces, 2 * options.intervals, options.taper);
        block.progress = block.basis.rowwise().sum();
        const bool share = !options.resteer && !solution.blocks.empty();
        block.first = static_cast<int>(variables.size()) - (share ? 1 : 0);
        for (int i = 0; i < block.pieces; ++i) {
            const double center = (i + 0.5) * length / block.pieces;
            const auto at = [&](double s) {
                return std::min(
                    points.size() - 1,
                    static_cast<size_t>(
                        std::lower_bound(distance.begin(), distance.end(), s) -
                        distance.begin()));
            };
            const auto left = at(center - length * 0.6 / block.pieces);
            const auto right = at(center + length * 0.6 / block.pieces);
            const double slope = right > left
                                     ? (angle[right] - angle[left]) /
                                           (distance[right] - distance[left])
                                     : angle.back() / length;
            const double value =
                std::clamp(seed.sign * slope / kappa, -1.0, 1.0);
            if (i == 0 && share) {
                variables.back() = 0.5 * (variables.back() + value);
            } else {
                variables.push_back(value);
            }
        }
        block.length = static_cast<int>(solution.blocks.size());
        variables[block.length] = length;
        solution.blocks.emplace_back(std::move(block));
    }
    solution.x = Eigen::Map<const Vector>(variables.data(), variables.size());
    return solution;
}

// 物理门独立于试探。代价只对激活外圆求梯度，未激活时仅查距离。
// 空梯度表示仅算代价，用于步长回溯。
double Evaluate(const Context& ctx, const std::vector<Block>& blocks,
                const Vector& x, double penalty, Vector& gradient,
                Matrix& normal) {
    const auto& options = ctx.config.delivery;
    const auto& start = ctx.input.front();
    const auto& goal = ctx.input.back();
    const double kappa =
        std::tan(ctx.config.max_steer_angle) / ctx.config.wheelbase;
    const bool derive = gradient.size() != 0;
    const int n = derive ? x.size() : 0;
    Vector dx = Vector::Zero(n), dy = dx, heading = dx, previous = dx, jac = dx;
    gradient.setZero();
    normal.setZero();
    double cost = 0;
    const auto add = [&](double residual, const Vector& row, double weight) {
        cost += weight * residual * residual;
        if (derive) {
            gradient.noalias() += (weight * residual) * row;
            normal.selfadjointView<Eigen::Lower>().rankUpdate(row, weight);
        }
    };
    double px = start.x, py = start.y, theta = start.theta;
    int last = -1;
    for (const auto& block : blocks) {
        const int offset = block.first, count = block.pieces;
        const auto values = x.segment(offset, count);
        const double length = x[block.length];
        cost += length;
        if (derive) {
            gradient[block.length] += 0.5;
        }
        for (int i = offset; i < offset + count; ++i) {
            if (last >= 0 && i != last) {
                if (derive) {
                    jac.setZero();
                    jac[i] = 1;
                    jac[last] = -1;
                }
                add(x[i] - x[last], jac,
                    i == offset ? options.seam : options.smooth);
            }
            last = i;
        }
        // 前缀位姿及其雅可比贯穿全部换向点。子区间用弧中航向；
        // 一次配点包含两个子区间，最终验证使用独立高阶积分。
        const double base = theta;
        const Vector prefix = heading;
        for (int j = 1; j < block.progress.size(); ++j) {
            const auto row = block.basis.row(j);
            const double turn = block.sign * kappa * row.dot(values);
            const double next = base + length * turn;
            const double mid = 0.5 * (theta + next);
            const double ds =
                block.sign * (block.progress[j] - block.progress[j - 1]);
            const double ux = ds * std::cos(mid), uy = ds * std::sin(mid);
            px += length * ux;
            py += length * uy;
            theta = next;
            if (derive) {
                previous = heading;
                heading = prefix;
                heading[block.length] += turn;
                heading.segment(offset, count) +=
                    (length * block.sign * kappa) * row.transpose();
                previous += heading;
                dx.noalias() -= (0.5 * length * uy) * previous;
                dy.noalias() += (0.5 * length * ux) * previous;
                dx[block.length] += ux;
                dy[block.length] += uy;
            }
            if (j % 2) {
                continue;
            }
            const double cosine = std::cos(theta), sine = std::sin(theta);
            for (const auto& local : ctx.offsets) {
                const double ax = cosine * local.x() - sine * local.y();
                const double ay = sine * local.x() + cosine * local.y();
                const double gap = ctx.field.getDist(px + ax, py + ay) -
                                   ctx.model.getOuterRadius() - options.margin;
                if (gap >= 0) {
                    continue;
                }
                if (derive) {
                    const auto g = theta_model::DistanceGradient(
                        ctx.field, px + ax, py + ay);
                    jac = g.x() * dx + g.y() * dy +
                          (ax * g.y() - ay * g.x()) * heading;
                }
                add(gap, jac, penalty / options.intervals);
            }
        }
    }
    add(px - goal.x, dx, penalty);
    add(py - goal.y, dy, penalty);
    add(std::remainder(theta - goal.theta, 2 * PI), heading, penalty * 25);
    return cost;
}

// 在增量盒内解阻尼正规方程。固定触界列后重新解自由变量，
// 不能把无约束步逐项裁切，否则接缝处的终端误差会被放大。
Vector Step(Matrix normal, Vector rhs, const Vector& lower,
            const Vector& upper) {
    const int count = rhs.size();
    for (int pass = 0; pass <= count; ++pass) {
        const Vector step = normal.ldlt().solve(rhs);
        if (!step.allFinite()) {
            throw std::domain_error("nonfinite_step");
        }
        bool free = true;
        for (int i = 0; i < count; ++i) {
            const double bound = std::clamp(step[i], lower[i], upper[i]);
            if (step[i] == bound) {
                continue;
            }
            free = false;
            for (int j = 0; j < count; ++j) {
                double& value = normal(std::max(i, j), std::min(i, j));
                rhs[j] -= value * bound;
                value = 0;
            }
            normal(i, i) = 1;
            rhs[i] = bound;
        }
        if (free) {
            return step;
        }
    }
    throw std::domain_error("active_set");
}
}

double Objective(const Context& ctx, const Solution& solution,
                 Vector& gradient) {
    const int n = solution.x.size();
    gradient.resize(n);
    Matrix normal(n, n);
    const double value =
        Evaluate(ctx, solution.blocks, solution.x, ctx.config.delivery.penalty,
                 gradient, normal);
    // 正规方程内部使用半梯度，接口返回真实目标的导数。
    gradient *= 2;
    return value;
}

Solution Optimize(const Context& ctx, const Topology& topology) {
    const auto& options = ctx.config.delivery;
    Solution solution = Prepare(topology, ctx.config);
    auto& x = solution.x;
    const int n = x.size();
    Vector low = Vector::Constant(n, -1), high = Vector::Ones(n);
    low.head(topology.size()) = x.head(topology.size()).cwiseMin(0.08);
    high.head(topology.size()).setConstant(500);
    x = x.cwiseMax(low);
    Matrix normal(n, n), unused;
    Vector gradient(n), empty;
    int trials = 0, accepted = 0;
    double damping = 1.0, cost = 0;
    std::string stop = "budget";
    using Clock = std::chrono::steady_clock;
    double linear_ms = 0, trial_ms = 0;
    for (int iteration = 0; iteration < options.iterations; ++iteration) {
        const bool early =
            options.continuation && iteration < options.iterations / 3;
        const double penalty = options.penalty * (early ? 0.015 : 1);
        const auto begin = Clock::now();
        cost = Evaluate(ctx, solution.blocks, x, penalty, gradient, normal);
        linear_ms +=
            std::chrono::duration<double, std::milli>(Clock::now() - begin)
                .count();
        normal.diagonal().array() += damping;
        const Vector step = Step(normal, -gradient, low - x, high - x);
        if (step.lpNorm<Eigen::Infinity>() < 1e-6 && !early) {
            stop = "small_step";
            break;
        }
        bool improved = false;
        for (double scale = 1; scale >= 1.0 / 32; scale *= 0.5) {
            const Vector point = x + scale * step;
            ++trials;
            const auto start = Clock::now();
            const double value =
                Evaluate(ctx, solution.blocks, point, penalty, empty, unused);
            trial_ms +=
                std::chrono::duration<double, std::milli>(Clock::now() - start)
                    .count();
            if (value < cost) {
                x = point;
                damping = std::max(0.01, damping * (scale == 1 ? 0.45 : 1.4));
                ++accepted;
                improved = true;
                cost = value;
                break;
            }
        }
        if (!improved) {
            damping *= 10;
            if (damping > 1e6 && !early) {
                stop = "line_search";
                break;
            }
        }
    }
    solution.log = {
        {"inner", stop},
        {"accepted", accepted},
        {"trials", trials},
        {"variables", n},
        {"pieces",
         n - static_cast<int>(topology.size()) +
             (options.resteer ? 0 : static_cast<int>(topology.size()) - 1)},
        {"linear_ms", linear_ms},
        {"trial_ms", trial_ms},
        {"cost", cost},
        {"lengths", std::vector<double>(x.data(), x.data() + topology.size())}};
    return solution;
}
}
