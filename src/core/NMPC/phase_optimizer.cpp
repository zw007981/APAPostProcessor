#include "phase_optimizer.h"

#include <costs/composite_cost.h>

#include <algorithm>
#include <cmath>

#include "preprocessing_to_ocp_converter.h"

namespace apa_post_processor::nmpc_phase {
using stc_SQP::CompositeCost;
using stc_SQP::CostContext;
using stc_SQP::CostTerm;
using stc_SQP::Matrix;
using stc_SQP::Vector;
using Json = nlohmann::json;

double Distance(const Vector& x, const Vector& u, double dt) {
    return dt * (x(3) + dt * (0.5 * x(5) + dt * u(0) / 6.0));
}

PhaseCost::PhaseCost(double price, double tracking)
    : price_(price), tracking_(tracking) {
    if (!std::isfinite(price) || !std::isfinite(tracking) || price < 0 ||
        tracking < 0) {
        throw std::invalid_argument("Invalid phase cost");
    }
}

void PhaseCost::evaluateStage(const CostContext& context, const Vector& x,
                              const Vector& u, double& cost, Vector& q,
                              Vector& r, Matrix& Q, Matrix& R,
                              Matrix& S) const {
    if (context.terminal || context.p.size() < 6 || x.size() != 7 ||
        u.size() != 2 || !(context.dt > 0)) {
        throw std::invalid_argument("Missing phase information");
    }
    const double h = context.dt, weight = h * tracking_;
    const double price = price_ * context.p(5);
    const Eigen::Vector2d error = x.head<2>() - context.p.segment<2>(3);
    cost = price * Distance(x, u, h) + 0.5 * weight * error.squaredNorm();
    q.setZero(7);
    r.setZero(2);
    Q.setZero(7, 7);
    R.setZero(2, 2);
    S.setZero(2, 7);
    q.head<2>() = weight * error;
    Q(0, 0) = Q(1, 1) = weight;
    q(3) = price * h;
    q(5) = price * h * h / 2;
    r(0) = price * h * h * h / 6;
}

std::shared_ptr<CostTerm> PhaseCost::clone() const {
    return std::make_shared<PhaseCost>(*this);
}

namespace {
using Knot = Eigen::Vector4d;
using Phases = std::vector<Phase>;

// 收集所有连续行驶区间，不按输入段长筛选。
Phases Collect(const stc_SQP::Trajectory& curve,
               const PreprocessingPipelineResult& grid) {
    Phases phases;
    const auto& labels = grid.interval_directions;
    phases.reserve(labels.size());
    // 除逐打靶状态外，从原始速度与加速度累计复演纵向控制。
    double speed = curve.x.front()(3), acceleration = curve.x.front()(5);
    const auto advance = [&](std::size_t k) {
        const double h = grid.delta_t[k], jerk = curve.u[k](0);
        speed += h * (acceleration + 0.5 * h * jerk);
        acceleration += h * jerk;
    };
    for (std::size_t i = 0; i < labels.size();) {
        if (!labels[i]) {
            advance(i);
            ++i;
            continue;
        }
        const auto first = i;
        Phase phase;
        phase.sign = labels[i];
        while (i < labels.size() && labels[i] == phase.sign) {
            const auto& x = curve.x[i];
            const auto& u = curve.u[i];
            const double dt = grid.delta_t[i];
            phase.distance += phase.sign * Distance(x, u, dt);
            // 三个基函数的积分均为步长的三分之一，避免正负抵消。
            const auto bound = [&](double v, double a) {
                const double mid = v + 0.5 * dt * a;
                const double end = v + dt * (a + 0.5 * dt * u(0));
                return dt * (std::abs(v) + std::abs(mid) + std::abs(end)) / 3;
            };
            phase.travel_bound +=
                std::max(bound(x(3), x(5)), bound(speed, acceleration));
            advance(i);
            ++i;
        }
        phase.knots.reserve(i - first + 1);
        phase.arc.reserve(i - first + 1);
        for (auto j = first; j <= i; ++j) {
            const auto& x = curve.x[j];
            phase.knots.emplace_back(x(0), x(1), x(2), x(4));
            phase.arc.push_back(
                j == first
                    ? 0
                    : phase.arc.back() +
                          (x.head<2>() - curve.x[j - 1].head<2>()).norm());
        }
        phases.push_back(std::move(phase));
    }
    return phases;
}

// 活跃集更新仅针对全时域SQP已推至零附近的纵向行驶量。
// 合并后的初值允许存在打靶缺陷，最终状态由下一次NMPC重新计算。
Phases Active(Phases phases, double threshold) {
    Phases active;
    active.reserve(phases.size());
    for (auto& phase : phases) {
        if (phase.travel_bound <= threshold) {
            continue;
        }
        if (active.empty() || phase.sign != active.back().sign) {
            active.push_back(std::move(phase));
            continue;
        }
        auto& last = active.back();
        last.distance += phase.distance;
        last.travel_bound += phase.travel_bound;
        last.knots.reserve(last.knots.size() + phase.knots.size());
        last.arc.reserve(last.arc.size() + phase.arc.size());
        for (const auto& knot : phase.knots) {
            const double gap =
                (last.knots.back().head<2>() - knot.head<2>()).norm();
            if (gap > 1e-8) {
                last.arc.push_back(last.arc.back() + gap);
                last.knots.push_back(knot);
            }
        }
    }
    return active;
}

// 若原始航向累计走了额外整圈，用最短角差初始化打靶变量。
// 仅作为允许存在缺陷的数值初值，全部方向段、停车边界和目标仍保留。
bool Initialize(Phases& phases, const Path& request, bool use_short_angle) {
    double length = 0, yaw = 0;
    for (auto& phase : phases) {
        for (std::size_t i = 1; i < phase.knots.size(); ++i) {
            yaw += std::remainder(phase.knots[i](2) - phase.knots[i - 1](2),
                                  2 * PI);
        }
        phase.distance = phase.arc.back();
        length += phase.distance;
    }
    if (!use_short_angle || !(length > 0) || std::abs(yaw) <= PI) {
        return false;
    }
    const auto& start = request.front();
    const auto& goal = request.back();
    const double change = std::remainder(goal.theta - start.theta, 2 * PI);
    double arc = 0;
    for (auto& phase : phases) {
        for (std::size_t i = 0; i < phase.knots.size(); ++i) {
            auto& knot = phase.knots[i];
            const double progress = (arc + phase.arc[i]) / length;
            knot(2) = start.theta + change * progress;
            knot(0) = start.x + (goal.x - start.x) * progress;
            knot(1) = start.y + (goal.y - start.y) * progress;
        }
        arc += phase.distance;
        // 减小首轮里程估计和时域，全部速度与控制仍由SQP优化。
        phase.distance *= 0.5;
    }
    return true;
}

// 姿态插值只用于打靶初值，跨航向切口取短差。
Knot Sample(const Phase& phase, double ratio) {
    const auto& arc = phase.arc;
    const double s = ratio * arc.back();
    const auto it = std::upper_bound(arc.begin(), arc.end(), s);
    if (it == arc.end()) {
        return phase.knots.back();
    }
    const std::size_t k = it - arc.begin();
    const auto& left = phase.knots[k - 1];
    Knot diff = phase.knots[k] - left;
    diff(2) = std::remainder(diff(2), 2 * PI);
    return left + diff * ((s - arc[k - 1]) / (arc[k] - arc[k - 1]));
}

// 在每轮求解前分配正时长。方向和起停边界均由转换器写入硬约束。
PreprocessingPipelineResult Grid(const Phases& phases,
                                 const nmpc_delivery::Context& ctx,
                                 const TrajectoryPoint& start, bool search) {
    const auto& cfg = ctx.config;
    const auto& options = cfg.phases;
    const int capacity = cfg.resampler.n_max_pool;
    PreprocessingPipelineResult grid;
    grid.z_ref.reserve(capacity);
    grid.delta_t.reserve(capacity);
    grid.interval_directions.reserve(capacity);
    grid.z_ref.push_back(start);
    const auto append = [&](const TrajectoryPoint& p, int sign, double h) {
        grid.z_ref.push_back(p);
        grid.interval_directions.push_back(sign);
        grid.delta_t.push_back(h);
    };
    for (const auto& phase : phases) {
        const double length = phase.distance;
        const double spacing = options.spacing * (search ? 1.5 : 1);
        if (!(length > 0 && length / spacing < capacity)) {
            return {};
        }
        const int steps = std::max(
            search ? 5 : 8, static_cast<int>(std::ceil(length / spacing)));
        if (grid.z_ref.size() + steps + 4 >
            static_cast<std::size_t>(capacity)) {
            return {};
        }
        const auto left = grid.z_ref.back();
        const double change = phase.knots.front()(3) - left.getDelta();
        const double dwell = std::max(
            cfg.resampler.shift_duration,
            search ? 3.3
                   : std::clamp(std::abs(change) / 0.29 + 0.35, 0.7, 3.4));
        // 四个等长控制区间，首末转速为零。停车角只是初始猜测。
        for (int i = 1; i <= 4; ++i) {
            auto p = left;
            const double t = 0.25 * i;
            p.setDelta(left.getDelta() + change * t * t * (3 - 2 * t));
            p.setDeltaDot(6 * t * (1 - t) * change / dwell);
            append(p, 0, dwell / 4);
        }
        // 五次进度仅初始化各节点位置与纵向状态。两个控制均由SQP自由调整。
        const double time = options.time_scale *
                            std::max({search ? 4.5 : 2.0,
                                      std::sqrt(5.77 * length), length * 1.15});
        for (int i = 1; i <= steps; ++i) {
            const double t = static_cast<double>(i) / steps;
            const auto knot =
                Sample(phase, t * t * t * (10 + t * (-15 + 6 * t)));
            TrajectoryPoint p(knot(0), knot(1), knot(2));
            p.setV(phase.sign * 30 * length / time * t * t * (1 - t) * (1 - t));
            p.setA(phase.sign * 60 * length / (time * time) * t * (1 - t) *
                   (1 - 2 * t));
            p.setDelta(knot(3));
            p.setDeltaDot(0);
            append(p, phase.sign, time / steps);
        }
    }
    grid.success = true;
    return grid;
}

// 每轮的打靶、稀疏罚、控制约束和外圆行在同一个OCP内求解。
NmpcSolver::Result Solve(const nmpc_delivery::Context& ctx,
                         const Phases& phases,
                         const PreprocessingPipelineResult& grid, bool search,
                         int remaining) {
    NMPCConfig cfg = ctx.config;
    cfg.max_iter = remaining;
    const auto& opt = cfg.phases;
    if (search) {
        cfg.max_iter = std::min(opt.iterations, cfg.max_iter);
        cfg.position_tracking_weight = 0;
        cfg.theta_tracking_weight = 0;
        cfg.sqp_hessian_regularization = opt.regularization;
        cfg.use_line_search = false;
    }
    const PreprocessingToOcpConverter converter(ctx.vehicle,
                                                cfg.path_to_ocp_config);
    auto problem = converter.convert(ctx.request, grid);
    if (problem.ocp.segments().size() != phases.size()) {
        throw std::logic_error("Unexpected phase layout");
    }
    // log(1+L/scale)在上一轮行驶量处的切线斜率为1/(scale+L)。
    // 最后一轮移除稀疏项，按原有位置死区约束精修剩余方向段。
    for (std::size_t i = 0; i < phases.size(); ++i) {
        auto& stage = problem.ocp.segments()[i];
        const double price =
            opt.length_weight +
            (search ? opt.sparsity_weight / (opt.scale + phases[i].distance)
                    : 0.0);
        stage.cost = std::make_shared<CompositeCost>(
            std::vector<std::shared_ptr<CostTerm>>{
                stage.cost, std::make_shared<PhaseCost>(
                                price, search ? opt.tracking : 0.0)});
    }
    const NmpcSolver solver(ctx.vehicle, ctx.footprint, cfg);
    return solver.optimize(problem.ocp, problem.init_guess, ctx.map);
}

// 一次完整的活跃集迭代与终轮精修，所有预算只在此副本中扣减。
nmpc_delivery::Selection Attempt(const nmpc_delivery::Context& request,
                                 const PreprocessingPipelineResult& input) {
    nmpc_delivery::Selection empty;
    // 新网格的参数独立于原始网格，试算失败时直接丢弃本地副本。
    auto cfg = request.config;
    const auto& options = cfg.phases;
    options.validate();
    cfg.corridor_hard_margin =
        std::max(cfg.corridor_hard_margin, options.margin_floor);
    cfg.path_to_ocp_config.smoothing_jerk_weight =
        std::max(cfg.path_to_ocp_config.smoothing_jerk_weight,
                 options.jerk_weight_floor);
    cfg.max_position_deviation_from_ref =
        std::min(cfg.max_position_deviation_from_ref, options.deadband_cap);
    const nmpc_delivery::Context ctx{request.request, request.vehicle,
                                     request.footprint, request.map, cfg};
    auto& trace = empty.report;
    trace["sparsity_weight"] = options.sparsity_weight;
    trace["corridor_margin_m"] = cfg.corridor_hard_margin;
    trace["jerk_weight"] = cfg.path_to_ocp_config.smoothing_jerk_weight;
    trace["position_deadband_m"] = cfg.max_position_deviation_from_ref;
    auto& rounds = trace["rounds"] = Json::array();
    rounds.get_ref<Json::array_t&>().reserve(options.rounds + 1);
    const auto reject = [&](const std::string& reason) {
        trace["reason"] = reason;
        return empty;
    };
    if (!options.enabled || input.z_ref.empty() ||
        input.interval_directions.empty() ||
        !cfg.resampler.allow_stationary_steering ||
        !cfg.resampler.parallel_shift || cfg.use_static_corridor ||
        cfg.use_static_corridor_soft_constraint) {
        return reject("unsupported phase request");
    }
    int remaining = cfg.max_iter;
    if (remaining <= options.rounds * options.iterations) {
        return reject("iteration budget");
    }
    const auto& start = input.z_ref.front();
    if (start.getV() != 0 || start.getA() != 0 || start.getDeltaDot() != 0) {
        return reject("moving start");
    }
    const auto original =
        PreprocessingToOcpConverter(ctx.vehicle, cfg.path_to_ocp_config)
            .convert(ctx.request, input);
    auto phases = Collect(original.init_guess, input);
    const auto count = ctx.request.numManeuvers();
    if (phases.size() < 2 || phases.size() != count) {
        return reject("no alternating phases");
    }
    trace["short_angle_seed"] =
        Initialize(phases, ctx.request, options.short_angle_seed);
    double total_ms = 0;
    for (int iteration = 0; iteration <= options.rounds; ++iteration) {
        const bool search = iteration < options.rounds;
        if (!search && phases.size() >= count) {
            return reject("no inactive phase");
        }
        const auto grid = Grid(phases, ctx, start, search);
        if (!grid.success) {
            return reject("grid budget");
        }
        const auto raw = Solve(ctx, phases, grid, search, remaining);
        total_ms += raw.solve_time_ms;
        trace["solver_ms"] = total_ms;
        const auto& report = raw.report;
        remaining -= static_cast<int>(report.iterations.size());
        Json row = {{"search", search},
                    {"signs", raw.segment_v_signs},
                    {"steps", grid.delta_t.size()},
                    {"iterations", report.iterations.size()},
                    {"stop", raw.diagnostics().at("solver_stop")}};
        if (!report.iterations.empty()) {
            const auto& step = report.iterations.back();
            row["defect"] = step.after.dynamics;
            row["direction"] = step.direction;
            row["qp_status"] = step.backend.raw_status;
        }
        // 预算内的搜索轮只更新活跃集，后端异常和拒步不参与更新。
        if (raw.trajectory.x.empty() ||
            (report.reason != stc_SQP::StopReason::CONVERGED &&
             report.reason != stc_SQP::StopReason::ITERATION_LIMIT)) {
            rounds.push_back(std::move(row));
            return reject("solver failure");
        }
        if (search) {
            // 原始纵向量可独立复算每段的行驶量上界和活跃集变化。
            auto& witness = row["longitudinal"] = Json::array();
            witness.get_ref<Json::array_t&>().reserve(grid.delta_t.size());
            for (std::size_t k = 0; k < grid.delta_t.size(); ++k) {
                const auto& x = raw.trajectory.x[k];
                witness.push_back({grid.delta_t[k], grid.interval_directions[k],
                                   x(3), x(5), raw.trajectory.u[k](0)});
            }
        }
        auto solved = Collect(raw.trajectory, grid);
        for (const auto& phase : solved) {
            row["distance"].push_back(phase.distance);
            row["travel_bound"].push_back(phase.travel_bound);
        }
        rounds.push_back(std::move(row));
        if (search) {
            phases = Active(std::move(solved), options.activation);
            if (phases.empty()) {
                return reject("no motion");
            }
            continue;
        }
        if (!raw.converged) {
            return reject("final solve not converged");
        }
        // 新网格只提供时钟。新路线必须由最后一次收敛的真实控制交付。
        Trajectory reference;
        reference.reserve(grid.z_ref.size());
        double time = 0;
        for (std::size_t i = 0; i < grid.z_ref.size(); ++i) {
            auto point = grid.z_ref[i];
            point.setT(time);
            reference.push_back(point);
            if (i < grid.delta_t.size()) {
                time += grid.delta_t[i];
            }
        }
        auto result = nmpc_delivery::Select(ctx, raw, reference,
                                            grid.interval_directions);
        if (!result.full) {
            if (result.report.contains("candidate")) {
                trace["candidate"] = result.report.at("candidate");
            }
            return reject("delivery failed");
        }
        if (result.path.numManeuvers() >= count ||
            result.trajectory.length() > ctx.request.length()) {
            return reject("no length and shift improvement");
        }
        trace.erase("solver_ms");
        trace["restored"] = false;
        result.report["solver_ms"] = total_ms;
        result.report["phases"] = std::move(trace);
        return result;
    }
    return reject("missing final solve");
}

}

nmpc_delivery::Selection Optimize(const nmpc_delivery::Context& ctx,
                                  const PreprocessingPipelineResult& input) {
    auto result = Attempt(ctx, input);
    if (result.full || ctx.config.phases.recovery_weight <= 0) {
        return result;
    }
    const auto& rounds = result.report.at("rounds");
    // 只处理终轮回溯拒步。QP失败方向或搜索轮状态均不会传入重启。
    if (rounds.empty() || rounds.back().at("search").get<bool>() ||
        rounds.back().at("stop") != "no_acceptable_step") {
        return result;
    }
    auto retry = ctx.config;
    for (const auto& row : rounds) {
        retry.max_iter -= row.at("iterations").get<int>();
    }
    if (retry.max_iter <= retry.phases.iterations) {
        return result;
    }
    // 恢复全部原方向段和原航向初值，减少一次重加权而不改变车辆限制。
    retry.phases.rounds = 1;
    retry.phases.short_angle_seed = false;
    retry.phases.sparsity_weight =
        std::min(retry.phases.sparsity_weight, retry.phases.recovery_weight);
    auto next = Attempt(
        {ctx.request, ctx.vehicle, ctx.footprint, ctx.map, retry}, input);
    next.report["solver_ms"] = next.report.value("solver_ms", 0.0) +
                               result.report.value("solver_ms", 0.0);
    result.report.erase("solver_ms");
    auto& proof = next.full ? next.report.at("phases") : next.report;
    proof["previous"] = std::move(result.report);
    return next;
}
}
