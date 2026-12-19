#include "minco_xy_solver.h"

#include <Eigen/LU>
#include <LBFGS.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace apa_post_processor {
namespace {
// 求值记录表的预留容量：L-BFGS 每次迭代至少一次求值，线搜索回退再多若干次
constexpr int kTraceReserve = 256;
// 候选拒绝代价：非有限值。LBFGSpp 的回溯线搜索含显式的 fx!=fx 分支，NaN
// 会把该试探点判为不可用（同时不满足 Armijo 条件）并按 0.5 收缩步长，
// 这正是"候选拒绝"所需的通道，无需引入任何新的罚机制
constexpr double kRejectedCost = std::numeric_limits<double>::quiet_NaN();
// 可求值代价上界：近零速节点的 ‖σ̇‖⁻⁶ 放大（曲率/转向速率罚）会给出
// 量级远超可行区间的代价与梯度，此时该候选点的数值信息已不可用，按
// 候选拒绝处理；上界取 1e20——远高于任何实际罚值（实测 1e3~1e8），
// 又远低于双精度溢出区间
constexpr double kCostCeiling = 1e20;
// 数值零速率阈值 (m/s)：仅用于拒绝定位——低于该值的节点视为微分平坦
// 奇异点（车头方向与全部负次幂分母在此处退化），定位诊断据此报出命中
// 节点；该阈值不参与目标函数本身，代价上界才是拒绝的判据
constexpr double kSingularSpeedFloor = 1e-6;
// 用单个采样节点的约束值更新违反定位记录（更大则整体替换；未初始化时
// maneuver_index 为 -1，必然被首次更新）
void UpdateViolationLocation(MincoXyViolationLocation* location, double value,
                             int maneuver_index, int piece_index,
                             double tau_norm) {
    if (location->maneuver_index >= 0 && value <= location->max_violation) {
        return;
    }
    location->max_violation = value;
    location->maneuver_index = maneuver_index;
    location->piece_index = piece_index;
    location->tau_norm = tau_norm;
}
}  // namespace

int MincoXySolverProblem::numManeuvers() const {
    return static_cast<int>(maneuvers.size());
}

int MincoXySolverProblem::variableCount() const {
    return MincoXySolver::VariableLayout(*this).total_size;
}

Eigen::VectorXd MincoXySolverProblem::initialGuess() const {
    const MincoXySolver::VariableBlock layout =
        MincoXySolver::VariableLayout(*this);
    Eigen::VectorXd guess(layout.total_size);
    int offset = 0;
    for (const MincoXyManeuverInput& maneuver : maneuvers) {
        for (const Eigen::Vector2d& waypoint : maneuver.waypoints) {
            guess[offset] = waypoint.x();
            guess[offset + 1] = waypoint.y();
            offset += 2;
        }
    }
    for (const MincoXyManeuverInput& maneuver : maneuvers) {
        guess[offset] = MincoXyTrajectory::DurationToTau(maneuver.duration);
        ++offset;
    }
    for (const MincoXyGearPoint& gear : gear_points) {
        guess[offset] = gear.position.x();
        guess[offset + 1] = gear.position.y();
        offset += 2;
    }
    for (const MincoXyGearPoint& gear : gear_points) {
        guess[offset] = gear.heading;
        ++offset;
    }
    return guess;
}

MincoXySolver::VariableBlock MincoXySolver::VariableLayout(
    const MincoXySolverProblem& problem) {
    VariableBlock block;
    int waypoint_size = 0;
    for (const MincoXyManeuverInput& maneuver : problem.maneuvers) {
        if (maneuver.num_pieces < 1) {
            throw std::invalid_argument("片数必须不小于 1");
        }
        waypoint_size += 2 * (maneuver.num_pieces - 1);
    }
    const int num_maneuvers = problem.numManeuvers();
    if (static_cast<int>(problem.gear_points.size()) != num_maneuvers - 1) {
        throw std::invalid_argument("换挡点数量必须为 maneuver 数减一");
    }
    block.waypoint_size = waypoint_size;
    block.time_offset = waypoint_size;
    block.gear_position_offset = waypoint_size + num_maneuvers;
    block.gear_angle_offset =
        block.gear_position_offset + 2 * (num_maneuvers - 1);
    block.total_size = block.gear_angle_offset + (num_maneuvers - 1);
    return block;
}

MincoXySolver::MincoXySolver(const MincoXyConfig& config) : config_(config) {
    // 配置校验的单一入口（含 L-BFGS 参数与两个告警阈值的合法性）
    config_.validate();
}

const MincoXyConfig& MincoXySolver::config() const {
    return config_;
}

MincoXySolverResult MincoXySolver::solve(
    const MincoXySegmentResult& initial_guess, const ESDFMap& esdf_map,
    const VehicleFootprintModel& footprint_model) const {
    const MincoXySolverProblem problem = this->buildProblem(initial_guess);
    const MincoXyFeasibilityPenalty feasibility_penalty(config_);
    const MincoXyEsdfPenalty esdf_penalty(esdf_map, footprint_model, config_);
    MincoXySolverResult result;
    result.evaluation_trace.reserve(kTraceReserve);
    Eigen::VectorXd x = problem.initialGuess();
    // 迄今最优可行点（初值先占位）：重启与该点的跟踪保证失败诊断描述的
    // 始终是一个真正被目标函数接受过的迭代点
    Eigen::VectorXd best_x = x;
    double best_cost = 0.0;
    // 本轮"破纪录代价序列"（首项为本轮初值）：只记录比本轮已见最小代价更
    // 低的求值点，供目标变化判据（past-delta）做近似重演。它**不是**库内部
    // 接受序列的等价物：回溯线搜索的拒绝条件是"下降不足"（Armijo 薄带
    // (f0-step·ftol·|dg|, f0) 内的试探点有下降但被拒），故本序列可能
    // （a）含被拒的插入项，并因插入项刷新了最小代价而（b）缺失个别真被接受
    // 的点；两类偏差方向相反（插入偏向假收敛、缺失偏向假失败），触发需
    // 恰好打满预算 + 薄带事件 + 步差跨越 delta·scale 三个条件同时成立
    std::vector<double> round_costs;
    round_costs.reserve(
        static_cast<std::size_t>(config_.solver_lbfgs_max_iterations) + 1);
    // 初值校验：被拒绝的初值没有任何有效梯度，会让 L-BFGS 的收敛判据失去
    // 意义，故显式失败并给出定位诊断，不进入迭代循环
    {
        MincoXyCostBreakdown breakdown;
        Eigen::VectorXd gradient(x.size());
        MincoXyRejectionLocation rejection;
        const double cost = this->evaluateCostAndGradient(
            problem, feasibility_penalty, esdf_penalty, x, &gradient,
            &breakdown, &rejection);
        MincoXySolver::AppendEvaluationRecord(&result, breakdown, cost,
                                              rejection);
        if (!rejection.reason.empty()) {
            result.status = MincoXySolverStatus::INVALID_START_POINT;
            result.failure_detail = "初值被求值守卫拒绝：" + rejection.reason;
            return result;
        }
        best_cost = cost;
    }
    LBFGSpp::LBFGSParam<double> param;
    param.epsilon = config_.solver_lbfgs_epsilon;
    param.epsilon_rel = config_.solver_lbfgs_epsilon_rel;
    param.past = config_.solver_lbfgs_past;
    param.delta = config_.solver_lbfgs_delta;
    param.min_step = config_.solver_lbfgs_min_step;
    param.max_iterations = config_.solver_lbfgs_max_iterations;
    param.m = config_.solver_lbfgs_m;
    param.max_linesearch = config_.solver_lbfgs_max_linesearch;
    param.linesearch = config_.solver_lbfgs_linesearch_algo;
    param.ftol = config_.solver_lbfgs_ftol;
    param.wolfe = config_.solver_lbfgs_wolfe;
    auto objective = [&](const Eigen::VectorXd& vars,
                         Eigen::VectorXd& gradient) -> double {
        MincoXyCostBreakdown breakdown;
        MincoXyRejectionLocation rejection;
        const double cost = this->evaluateCostAndGradient(
            problem, feasibility_penalty, esdf_penalty, vars, &gradient,
            &breakdown, &rejection);
        MincoXySolver::AppendEvaluationRecord(&result, breakdown, cost,
                                              rejection);
        // 迄今最优可行点的跟踪：线搜索抛异常时 LBFGSpp 交给调用方的 x 是
        // 被拒绝的试探点，需要回退到真正接受过的迭代点才能给出可信诊断
        if (rejection.reason.empty() && std::isfinite(cost) &&
            cost < best_cost) {
            best_cost = cost;
            best_x = vars;
            round_costs.push_back(cost);
        }
        return cost;
    };
    int iterations = 0;
    int restarts = 0;
    std::string failure_detail;
    for (;;) {
        Eigen::VectorXd current = best_x;
        // 每轮的目标变化判据以本轮初值为序列起点：LBFGSpp 的 past-delta
        // 判据在重启后从头计数，重建序列必须同步清空
        round_costs.clear();
        round_costs.push_back(best_cost);
        double round_cost = 0.0;
        int round_iterations = 0;
        // 本轮末态梯度范数（库的 final_grad_norm 即最后接受点的梯度）：
        // 只用于本轮收敛判定；结果结构体上的权威值由 fillFinalDiagnostics
        // 对 best_x 复算写入（成功与失败路径统一口径）
        double round_gradient_norm = 0.0;
        try {
            LBFGSpp::LBFGSSolver<double, LBFGSpp::LineSearchBacktracking>
                optimizer(param);
            round_iterations =
                optimizer.minimize(objective, current, round_cost);
            round_gradient_norm = optimizer.final_grad_norm();
        } catch (const std::exception& error) {
            // 线搜索停滞（步长退化/回退用尽）等：先尝试重启，重启预算用尽
            // 才判定优化器失败，保证任何失败都带结构化诊断
            failure_detail = std::string("优化器失败：") + error.what();
            if (restarts < config_.solver_lbfgs_max_restarts) {
                ++restarts;
                continue;
            }
            iterations += round_iterations;
            result.status = MincoXySolverStatus::OPTIMIZER_FAILED;
            result.failure_detail = failure_detail;
            result.lbfgs_iterations = iterations;
            result.lbfgs_restarts = restarts;
            this->fillFinalDiagnostics(problem, feasibility_penalty,
                                       esdf_penalty, best_x,
                                       MincoXySolverStatus::OPTIMIZER_FAILED,
                                       &result);
            return result;
        }
        iterations += round_iterations;
        // 收敛判定必须在"打满迭代上限"这一步补齐三个出口：LBFGSpp 的三个
        // 收敛出口与上限出口共用同一返回值，仅凭 round_iterations 无法区分
        // "打满未收敛"与"恰好在上限步收敛"。梯度双阈值是对库新鲜值的精确
        // 重查（同一迭代内先算 m_gnorm 再查判据）；目标变化判据（本配置的
        // 主判据）只能用重建序列**近似**重演，其偏差见 round_costs 声明处
        const bool round_converged =
            round_iterations < config_.solver_lbfgs_max_iterations ||
            round_gradient_norm <= config_.solver_lbfgs_epsilon ||
            round_gradient_norm <=
                config_.solver_lbfgs_epsilon_rel * best_x.norm() ||
            MincoXySolver::ObjectiveStagnated(
                round_costs, config_.solver_lbfgs_past,
                config_.solver_lbfgs_delta, round_cost);
        if (round_converged) {
            break;
        }
        failure_detail = "达到 L-BFGS 迭代上限仍未收敛";
        if (restarts < config_.solver_lbfgs_max_restarts) {
            ++restarts;
            continue;
        }
        result.status = MincoXySolverStatus::MAX_ITERATIONS;
        result.failure_detail = failure_detail;
        result.lbfgs_iterations = iterations;
        result.lbfgs_restarts = restarts;
        this->fillFinalDiagnostics(problem, feasibility_penalty, esdf_penalty,
                                   best_x, MincoXySolverStatus::MAX_ITERATIONS,
                                   &result);
        return result;
    }
    result.lbfgs_iterations = iterations;
    result.lbfgs_restarts = restarts;
    this->fillFinalDiagnostics(problem, feasibility_penalty, esdf_penalty,
                               best_x, MincoXySolverStatus::CONVERGED, &result);
    return result;
}

MincoXySolverProblem MincoXySolver::buildProblem(
    const MincoXySegmentResult& initial_guess) const {
    if (initial_guess.maneuvers.empty()) {
        throw std::invalid_argument("初值估计不能为空");
    }
    const int num_maneuvers = static_cast<int>(initial_guess.maneuvers.size());
    if (static_cast<int>(initial_guess.gear_points.size()) !=
        num_maneuvers - 1) {
        throw std::invalid_argument("换挡点数量必须为 maneuver 数减一");
    }
    if (initial_guess.start.direction_sign !=
        initial_guess.maneuvers.front().direction_sign) {
        throw std::invalid_argument("首端边界方向签名必须与首 maneuver 一致");
    }
    if (initial_guess.end.direction_sign !=
        initial_guess.maneuvers.back().direction_sign) {
        throw std::invalid_argument("末端边界方向签名必须与末 maneuver 一致");
    }
    if (!initial_guess.start.position.allFinite() ||
        !initial_guess.end.position.allFinite() ||
        !std::isfinite(initial_guess.start.heading) ||
        !std::isfinite(initial_guess.end.heading)) {
        throw std::invalid_argument("首末边界的位置与航向必须为有限值");
    }
    MincoXySolverProblem problem;
    problem.start = initial_guess.start;
    problem.end = initial_guess.end;
    problem.gear_points = initial_guess.gear_points;
    problem.maneuvers.reserve(initial_guess.maneuvers.size());
    for (const MincoXyManeuverEstimate& estimate : initial_guess.maneuvers) {
        if (estimate.direction_sign != 1.0 && estimate.direction_sign != -1.0) {
            throw std::invalid_argument("maneuver 方向签名必须是 ±1");
        }
        if (!(estimate.duration > 0.0) || !std::isfinite(estimate.duration)) {
            throw std::invalid_argument("段时长初值必须为正有限值");
        }
        MincoXyManeuverInput maneuver;
        maneuver.num_pieces = static_cast<int>(estimate.waypoints.size()) + 1;
        maneuver.duration = estimate.duration;
        maneuver.direction_sign = estimate.direction_sign;
        maneuver.waypoints = estimate.waypoints;
        for (const Eigen::Vector2d& waypoint : maneuver.waypoints) {
            if (!waypoint.allFinite()) {
                throw std::invalid_argument("内部路径点初值必须为有限值");
            }
        }
        problem.maneuvers.push_back(std::move(maneuver));
    }
    for (const MincoXyGearPoint& gear : problem.gear_points) {
        if (!gear.position.allFinite() || !std::isfinite(gear.heading)) {
            throw std::invalid_argument("换挡点位置与方向角必须为有限值");
        }
    }
    return problem;
}

MincoXySolver::UnpackedVariables MincoXySolver::unpackVariables(
    const MincoXySolverProblem& problem, const Eigen::VectorXd& x) const {
    const VariableBlock layout = MincoXySolver::VariableLayout(problem);
    if (x.size() != layout.total_size) {
        throw std::invalid_argument("决策变量维数与问题结构不一致");
    }
    UnpackedVariables unpacked;
    unpacked.maneuvers = problem.maneuvers;
    unpacked.gear_points = problem.gear_points;
    int offset = 0;
    for (MincoXyManeuverInput& maneuver : unpacked.maneuvers) {
        for (Eigen::Vector2d& waypoint : maneuver.waypoints) {
            waypoint = Eigen::Vector2d(x[offset], x[offset + 1]);
            offset += 2;
        }
    }
    for (int i = 0; i < problem.numManeuvers(); ++i) {
        unpacked.maneuvers[static_cast<std::size_t>(i)].duration =
            MincoXyTrajectory::TauToDuration(x[layout.time_offset + i]);
    }
    const int num_gears = static_cast<int>(unpacked.gear_points.size());
    for (int i = 0; i < num_gears; ++i) {
        unpacked.gear_points[static_cast<std::size_t>(i)].position =
            Eigen::Vector2d(x[layout.gear_position_offset + 2 * i],
                            x[layout.gear_position_offset + 2 * i + 1]);
    }
    for (int i = 0; i < num_gears; ++i) {
        unpacked.gear_points[static_cast<std::size_t>(i)].heading =
            x[layout.gear_angle_offset + i];
    }
    return unpacked;
}

MincoXyTrajectory MincoXySolver::buildTrajectory(
    const MincoXySolverProblem& problem, const Eigen::VectorXd& x) const {
    const UnpackedVariables unpacked = this->unpackVariables(problem, x);
    MincoXyTrajectory trajectory(config_.creep_speed);
    trajectory.setTrajectory(problem.start, problem.end,
                             unpacked.gear_points, unpacked.maneuvers);
    return trajectory;
}

double MincoXySolver::evaluateCostAndGradient(
    const MincoXySolverProblem& problem,
    const MincoXyFeasibilityPenalty& feasibility_penalty,
    const MincoXyEsdfPenalty& esdf_penalty, const Eigen::VectorXd& x,
    Eigen::VectorXd* gradient, MincoXyCostBreakdown* breakdown,
    MincoXyRejectionLocation* rejection) const {
    bool trajectory_built = false;
    MincoXyTrajectory trajectory(config_.creep_speed);
    // 拒绝路径：梯度必须置零（NaN 梯度会污染 L-BFGS 的记忆对），代价返回
    // NaN 由线搜索识别为不可用试探点；定位信息按需补上首个命中节点
    const auto reject = [&](const std::string& reason) {
        if (gradient != nullptr) {
            gradient->setZero();
        }
        if (rejection != nullptr) {
            rejection->reason = reason;
            if (trajectory_built) {
                const MincoXyRejectionLocation located =
                    this->locateRejectedNode(trajectory);
                if (!located.reason.empty()) {
                    rejection->maneuver_index = located.maneuver_index;
                    rejection->piece_index = located.piece_index;
                    rejection->tau_norm = located.tau_norm;
                    rejection->speed = located.speed;
                    rejection->reason += "；" + located.reason;
                }
            }
        }
        return kRejectedCost;
    };
    try {
        trajectory = this->buildTrajectory(problem, x);
        trajectory_built = true;
        // 组件装配：jerk 闭式项、五类可行性罚、ESDF 双标准罚各自给出
        // 系数梯度与显式时长梯度，本层只做逐项求和 + 一次伴随反传
        const MincoXyJerkTerms jerk = trajectory.jerkTerms();
        const MincoXyFeasibilityResult feasible =
            feasibility_penalty.accumulate(trajectory);
        const MincoXyEsdfResult esdf = esdf_penalty.accumulate(trajectory);
        const int num_maneuvers = problem.numManeuvers();
        std::vector<MincoXyCoeffMatrix> coefficient_gradient_x(
            static_cast<std::size_t>(num_maneuvers));
        std::vector<MincoXyCoeffMatrix> coefficient_gradient_y(
            static_cast<std::size_t>(num_maneuvers));
        std::vector<double> explicit_durations(
            static_cast<std::size_t>(num_maneuvers), 0.0);
        for (int i = 0; i < num_maneuvers; ++i) {
            const std::size_t index = static_cast<std::size_t>(i);
            coefficient_gradient_x[index] = jerk.gradients.x[index] +
                                            feasible.gradients.x[index] +
                                            esdf.gradients.x[index];
            coefficient_gradient_y[index] = jerk.gradients.y[index] +
                                            feasible.gradients.y[index] +
                                            esdf.gradients.y[index];
            // 显式时长梯度：各罚项自身的 ∂/∂T 项 + 时间正则 w_T
            explicit_durations[index] =
                jerk.gradients.durations[index] +
                feasible.gradients.durations[index] +
                esdf.gradients.durations[index] + config_.weight_time;
        }
        const MincoXyAdjointGradients adjoint =
            trajectory.propagateAdjoint(coefficient_gradient_x,
                                        coefficient_gradient_y);
        const VariableBlock layout = MincoXySolver::VariableLayout(problem);
        if (gradient == nullptr || gradient->size() != layout.total_size) {
            throw std::invalid_argument("梯度缓冲维数与问题结构不一致");
        }
        int offset = 0;
        for (int i = 0; i < num_maneuvers; ++i) {
            const std::vector<Eigen::Vector2d>& waypoint_gradients =
                adjoint.waypoints[static_cast<std::size_t>(i)];
            for (const Eigen::Vector2d& waypoint_gradient : waypoint_gradients) {
                (*gradient)[offset] = waypoint_gradient.x();
                (*gradient)[offset + 1] = waypoint_gradient.y();
                offset += 2;
            }
        }
        for (int i = 0; i < num_maneuvers; ++i) {
            // 虚拟时间链式：∂W/∂τ_i=∂W/∂T_i·dT/dτ（显式与隐式分量先合并）
            const double duration_gradient = explicit_durations[
                                                 static_cast<std::size_t>(i)] +
                                             adjoint.durations[
                                                 static_cast<std::size_t>(i)];
            (*gradient)[layout.time_offset + i] =
                duration_gradient * MincoXyTrajectory::TauToDurationDerivative(
                                        x[layout.time_offset + i]);
        }
        for (int i = 0; i + 1 < num_maneuvers; ++i) {
            const Eigen::Vector2d& gear_gradient =
                adjoint.gear_positions[static_cast<std::size_t>(i)];
            (*gradient)[layout.gear_position_offset + 2 * i] = gear_gradient.x();
            (*gradient)[layout.gear_position_offset + 2 * i + 1] =
                gear_gradient.y();
            // 换挡方向角链式：极坐标参数化（式 72）+ 派生边界加速度项
            // （a^g=κ*·v̄²·u⊥(θ^g) 随 θ^g 旋转）
            const MincoXyGearPoint& gear_point =
                problem.gear_points[static_cast<std::size_t>(i)];
            (*gradient)[layout.gear_angle_offset + i] =
                MincoXyTrajectory::GearAngleGradientComposed(
                    config_.creep_speed, x[layout.gear_angle_offset + i],
                    gear_point.cusp_curvature,
                    adjoint.gear_velocities[static_cast<std::size_t>(i)],
                    adjoint.gear_accelerations[static_cast<std::size_t>(i)]);
        }
        const double time_term =
            config_.weight_time * trajectory.totalDuration();
        const double total =
            jerk.cost + time_term + feasible.cost + esdf.cost;
        // 有限性与量级校验：近零速区的巨大有限值/溢出同样按拒绝处理，
        // 避免把不可用的数值信息交给线搜索的代价比较与 L-BFGS 的记忆对
        if (!std::isfinite(total) || !gradient->allFinite() ||
            std::abs(total) > kCostCeiling) {
            return reject(
                "目标或梯度不可用（非有限值或超出可求值量级）");
        }
        if (breakdown != nullptr) {
            breakdown->total = total;
            breakdown->jerk_energy = jerk.cost;
            breakdown->time_regularization = time_term;
            breakdown->feasibility_penalty = feasible.cost;
            breakdown->esdf_penalty = esdf.cost;
        }
        return total;
    } catch (const std::exception& error) {
        // 上游罚层对零速/非有限约束点抛出的异常在此收敛为"候选拒绝"，
        // 不允许逃逸终止整个求解
        return reject(std::string("求值异常：") + error.what());
    }
}

MincoXyRejectionLocation MincoXySolver::locateRejectedNode(
    const MincoXyTrajectory& trajectory) const {
    const int lambda = config_.feasibility_sample_intervals;
    MincoXyRejectionLocation location;
    double minimum_speed = std::numeric_limits<double>::infinity();
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const double piece_duration = trajectory.pieceDuration(i);
        for (int piece = 0; piece < trajectory.numPieces(i); ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                const Eigen::Vector2d position =
                    trajectory.evaluatePiece(i, piece, local_time, 0);
                const Eigen::Vector2d velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                const double speed = velocity.norm();
                if (!position.allFinite() || !velocity.allFinite()) {
                    location.maneuver_index = i;
                    location.piece_index = piece;
                    location.tau_norm = tau;
                    location.speed = speed;
                    location.reason = "命中节点位置/速度非有限值";
                    return location;
                }
                if (speed < minimum_speed) {
                    minimum_speed = speed;
                    location.maneuver_index = i;
                    location.piece_index = piece;
                    location.tau_norm = tau;
                    location.speed = speed;
                }
            }
        }
    }
    if (location.maneuver_index >= 0 && minimum_speed < kSingularSpeedFloor) {
        location.reason = "命中节点速率低于数值零阈值（平坦输出奇异点）";
    } else {
        location.reason = "未检出零速节点，代价超限源于负次幂放大";
    }
    return location;
}

MincoXyViolationReport MincoXySolver::computeViolationReport(
    const MincoXyTrajectory& trajectory,
    const MincoXyFeasibilityPenalty& feasibility_penalty,
    const MincoXyEsdfPenalty& esdf_penalty) const {
    const int lambda = config_.feasibility_sample_intervals;
    MincoXyViolationReport report;
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const double piece_duration = trajectory.pieceDuration(i);
        const double direction_sign = trajectory.directionSign(i);
        for (int piece = 0; piece < trajectory.numPieces(i); ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                MincoXyFeasibilitySample sample;
                sample.velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                sample.acceleration =
                    trajectory.evaluatePiece(i, piece, local_time, 2);
                sample.jerk = trajectory.evaluatePiece(i, piece, local_time, 3);
                sample.direction_sign = direction_sign;
                const MincoXyConstraintValues values =
                    feasibility_penalty.evaluateSample(sample);
                UpdateViolationLocation(&report.velocity, values.velocity.value,
                                        i, piece, tau);
                UpdateViolationLocation(&report.tangential_accel,
                                        values.tangential_accel.value, i,
                                        piece, tau);
                UpdateViolationLocation(&report.normal_accel,
                                        values.normal_accel.value, i, piece,
                                        tau);
                UpdateViolationLocation(&report.curvature,
                                        values.curvature.value, i, piece, tau);
                UpdateViolationLocation(&report.steer_rate,
                                        values.steer_rate.value, i, piece, tau);
                const Eigen::Vector2d position =
                    trajectory.evaluatePiece(i, piece, local_time, 0);
                const MincoXyEsdfMarginViolation margin =
                    esdf_penalty.evaluateMarginViolation(
                        position, sample.velocity, direction_sign);
                UpdateViolationLocation(&report.esdf_safe, margin.safe, i,
                                        piece, tau);
                UpdateViolationLocation(&report.esdf_comfort, margin.comfort, i,
                                        piece, tau);
            }
        }
    }
    return report;
}

MincoXyDurationDiagnostics MincoXySolver::computeDurationDiagnostics(
    const MincoXyTrajectory& trajectory) const {
    if (trajectory.numManeuvers() == 0) {
        throw std::logic_error("MincoXyTrajectory 尚未构建轨迹");
    }
    MincoXyDurationDiagnostics diagnostics;
    const int num_maneuvers = trajectory.numManeuvers();
    diagnostics.maneuver_durations.reserve(
        static_cast<std::size_t>(num_maneuvers));
    diagnostics.piece_durations.reserve(
        static_cast<std::size_t>(num_maneuvers));
    diagnostics.block_condition_estimates.reserve(
        static_cast<std::size_t>(num_maneuvers));
    // 两个告警列表的上界同为 maneuver 数（逐段至多各命中一次）
    diagnostics.short_duration_maneuvers.reserve(
        static_cast<std::size_t>(num_maneuvers));
    diagnostics.ill_conditioned_maneuvers.reserve(
        static_cast<std::size_t>(num_maneuvers));
    for (int i = 0; i < num_maneuvers; ++i) {
        const double duration = trajectory.maneuverDuration(i);
        const double piece_duration = trajectory.pieceDuration(i);
        diagnostics.maneuver_durations.push_back(duration);
        diagnostics.piece_durations.push_back(piece_duration);
        diagnostics.block_condition_estimates.push_back(
            MincoXySolver::BlockConditionEstimate(piece_duration));
        if (duration < config_.duration_warning_threshold) {
            diagnostics.short_duration_maneuvers.push_back(i);
        }
        if (diagnostics.block_condition_estimates.back() >
            config_.condition_warning_threshold) {
            diagnostics.ill_conditioned_maneuvers.push_back(i);
        }
    }
    return diagnostics;
}

void MincoXySolver::computeTerminalErrors(
    const MincoXySolverProblem& problem, const MincoXyTrajectory& trajectory,
    double* position_error, double* heading_error_deg) const {
    const double total_time = trajectory.totalDuration();
    const Eigen::Vector2d end_position = trajectory.evaluate(total_time, 0);
    *position_error = (end_position - problem.end.position).norm();
    const Eigen::Vector2d end_velocity = trajectory.evaluate(total_time, 1);
    const double speed = end_velocity.norm();
    if (!(speed > 0.0)) {
        *heading_error_deg = std::numeric_limits<double>::quiet_NaN();
        return;
    }
    // 航向由末端速度方向复算：σ̇(T_s)=η_n·v̄·u(θ_target)，故航向误差即
    // 速度方向与目标航向的夹角（消元硬边界下应为解算精度量级）
    const double heading =
        std::atan2(problem.end.direction_sign * end_velocity.y(),
                   problem.end.direction_sign * end_velocity.x());
    *heading_error_deg = std::abs(MincoXySolver::NormalizeAngle(
                                     heading - problem.end.heading)) *
                         180.0 / M_PI;
}

bool MincoXySolver::ObjectiveStagnated(
    const std::vector<double>& round_costs, int past, double delta,
    double current_cost) {
    if (past <= 0 || delta <= 0.0) {
        return false;
    }
    // 序列为近似接受序列（见 round_costs 声明处的说明）：首项是本轮初值，
    // 参照项取序列中 past 步之前的记录，末项由调用方传入库返回的本轮末态
    // 代价；索引口径与库的环形缓冲窗口对齐
    const std::size_t needed = static_cast<std::size_t>(past) + 1;
    if (round_costs.size() < needed) {
        return false;
    }
    const double reference = round_costs[round_costs.size() - needed];
    if (!std::isfinite(reference) || !std::isfinite(current_cost)) {
        return false;
    }
    const double scale =
        std::max(std::max(std::abs(current_cost), std::abs(reference)), 1.0);
    return std::abs(reference - current_cost) <= delta * scale;
}

void MincoXySolver::fillFinalDiagnostics(
    const MincoXySolverProblem& problem,
    const MincoXyFeasibilityPenalty& feasibility_penalty,
    const MincoXyEsdfPenalty& esdf_penalty, const Eigen::VectorXd& x,
    MincoXySolverStatus failure_status, MincoXySolverResult* result) const {
    MincoXyTrajectory trajectory(config_.creep_speed);
    try {
        trajectory = this->buildTrajectory(problem, x);
    } catch (const std::exception& error) {
        // K(T) 奇异等极端数值情况：显式失败，不返回半成品轨迹。该分支在
        // 当前调用约定下不可达：传入的 x 必经一次完整的 evaluateCostAndGradient
        // （初值校验或破纪录求值），其中的 buildTrajectory 异常已被目标层
        // 转成候选拒绝，不可能进入 best_x；确定性重建不会二次失败。故这里
        // 保持防御性早退而不补写终态代价/梯度范数（读方不应依赖该分支的字段）
        result->status = MincoXySolverStatus::TRAJECTORY_BUILD_FAILED;
        result->failure_detail = std::string("重建轨迹失败：") + error.what();
        result->success = false;
        result->trajectory.reset();
        return;
    }
    result->duration_diagnostics = this->computeDurationDiagnostics(trajectory);
    result->violations =
        this->computeViolationReport(trajectory, feasibility_penalty,
                                     esdf_penalty);
    this->computeTerminalErrors(problem, trajectory,
                               &result->terminal_position_error,
                               &result->terminal_heading_error_deg);
    {
        // 终态代价分解（与迭代中使用同一套装配，故可直接对照）。梯度范数
        // 必须在此就位写入：线搜索异常时优化器交回的是被拒试探点，成功
        // 路径与全部失败路径统一的权威口径只能是对 best_x 的复算梯度
        MincoXyCostBreakdown breakdown;
        Eigen::VectorXd gradient(x.size());
        const double cost = this->evaluateCostAndGradient(
            problem, feasibility_penalty, esdf_penalty, x, &gradient,
            &breakdown, nullptr);
        result->cost_breakdown = breakdown;
        result->final_cost = cost;
        result->final_gradient_norm = gradient.norm();
    }
    if (failure_status != MincoXySolverStatus::CONVERGED) {
        result->status = failure_status;
        if (result->failure_detail.empty()) {
            result->failure_detail = "达到 L-BFGS 迭代上限仍未收敛";
        }
        result->success = false;
        result->trajectory.reset();
        return;
    }
    const UnpackedVariables unpacked = this->unpackVariables(problem, x);
    const int num_maneuvers = problem.numManeuvers();
    result->waypoints.clear();
    result->waypoints.resize(static_cast<std::size_t>(num_maneuvers));
    result->durations.clear();
    result->durations.reserve(static_cast<std::size_t>(num_maneuvers));
    for (int i = 0; i < num_maneuvers; ++i) {
        const MincoXyManeuverInput& maneuver =
            unpacked.maneuvers[static_cast<std::size_t>(i)];
        result->waypoints[static_cast<std::size_t>(i)] = maneuver.waypoints;
        result->durations.push_back(maneuver.duration);
    }
    result->gear_points = unpacked.gear_points;
    result->trajectory = std::move(trajectory);
    result->status = MincoXySolverStatus::CONVERGED;
    result->success = true;
}

double MincoXySolver::BlockConditionEstimate(double piece_duration) {
    if (!(piece_duration > 0.0) || !std::isfinite(piece_duration)) {
        return std::numeric_limits<double>::infinity();
    }
    // 片端点 PVA 基函数行构成的 6×6 代表块（与单片 maneuver 的对角块
    // 同构）：实时间基行的幅值跨度随 δT 增大而恶化，其倒数条件数即
    // M_i(T_i) 病态的可观测代理量
    Eigen::Matrix<double, 6, 6> block;
    block.row(0) =
        MincoXyTrajectory::DerivativeBasisRow(0.0, 0, piece_duration);
    block.row(1) =
        MincoXyTrajectory::DerivativeBasisRow(0.0, 1, piece_duration);
    block.row(2) =
        MincoXyTrajectory::DerivativeBasisRow(0.0, 2, piece_duration);
    block.row(3) =
        MincoXyTrajectory::DerivativeBasisRow(1.0, 0, piece_duration);
    block.row(4) =
        MincoXyTrajectory::DerivativeBasisRow(1.0, 1, piece_duration);
    block.row(5) =
        MincoXyTrajectory::DerivativeBasisRow(1.0, 2, piece_duration);
    const Eigen::FullPivLU<Eigen::Matrix<double, 6, 6>> decomposition(block);
    if (!decomposition.isInvertible()) {
        return std::numeric_limits<double>::infinity();
    }
    const double reciprocal_condition = decomposition.rcond();
    if (!(reciprocal_condition > 0.0) ||
        !std::isfinite(reciprocal_condition)) {
        return std::numeric_limits<double>::infinity();
    }
    return 1.0 / reciprocal_condition;
}

double MincoXySolver::NormalizeAngle(double angle) {
    return std::remainder(angle, 2.0 * M_PI);
}

void MincoXySolver::AppendEvaluationRecord(
    MincoXySolverResult* result, const MincoXyCostBreakdown& breakdown,
    double cost, const MincoXyRejectionLocation& rejection) {
    MincoXyEvaluationRecord record;
    record.evaluation_index = static_cast<int>(result->evaluation_trace.size());
    record.breakdown = breakdown;
    record.rejected = !rejection.reason.empty();
    if (record.rejected) {
        record.rejection = rejection;
        ++result->rejected_evaluations;
        if (result->rejection.reason.empty()) {
            result->rejection = rejection;
        }
    } else {
        record.breakdown.total = cost;
    }
    result->evaluation_trace.push_back(std::move(record));
}
}  // namespace apa_post_processor
