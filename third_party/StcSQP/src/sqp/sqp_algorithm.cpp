#include "sqp_algorithm.h"

#include <algorithm>
#include <cassert>
#include <limits>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "../util/constants.h"
#include "../strategies/strategy_common.hpp"

namespace {
// 获取第 segment 第 step_in_segment 步的显式参数 p；若 stage_params 为空则返回空向量。
const stc_SQP::Vector& getStageParameter(const stc_SQP::StageSegment& segment,
    int step_in_segment)
{
    if (!segment.stage_params.empty()) {
        assert(step_in_segment >= 0
            && step_in_segment < static_cast<int>(segment.stage_params.size()));
        return segment.stage_params[step_in_segment].p;
    }
    static const stc_SQP::Vector kEmptyParameter;
    return kEmptyParameter;
}
} // namespace

namespace stc_SQP {
SQPSolver::SQPSolver(std::unique_ptr<QPSolver> qp_solver)
    : qp_solver_(std::move(qp_solver))
{
}

void SQPSolver::setExternalQPData(std::unique_ptr<QPData> qp_data) {
    external_qp_data_ = std::move(qp_data);
}

std::unique_ptr<QPData> SQPSolver::takeQPData() {
    // 输入校验阶段即退出时，借来的池尚未转交给装配器。
    if (external_qp_data_) {
        return std::move(external_qp_data_);
    }
    return std::move(qp_data_);
}

bool SQPSolver::solve(const MultiStageOCP& ocp,
    const Trajectory& initial_guess, Trajectory& solution)
{
    // 支持初值和输出引用同一轨迹。先保存输入再清除旧结果。
    current_traj_ = initial_guess;
    solution = {};
    report_ = {};
    ocp_ = &ocp;
    iter_count_ = 0;
    rti_downgraded_ = false;
    converged_ = false;

    // 清理 OMP 约束克隆池：每次 solve() 重新克隆，避免前一次求解遗留的
    // 约束状态（如迭代走廊的内部迭代器）在第二次 solve 中产生不一致行为。
    thread_constraint_clones_.clear();

    std::string reason;
    if (!this->validateProblem(ocp, current_traj_, &reason)) {
        LOG_ERROR("Problem validation failed: ", reason);
        return false;
    }

    // RTI 降级逻辑：泊车含换挡点时必须使用 Full SQP
    // 使用局部变量，避免永久改写用户传入的 options_.use_rti
    bool use_rti_this_solve = options_.use_rti;
    if (ocp.hasGearShift()) {
        if (use_rti_this_solve) {
            use_rti_this_solve = false;
            rti_downgraded_ = true;
            LOG_WARN("Gear shift detected in OCP, forcing use_rti to false and switching to Full SQP");
        }
    }

    const int N = ocp.totalSteps();
    const int nx = ocp.nx();
    const int nu = ocp.nu();
    rti_mode_active_ = use_rti_this_solve;
    trial_.resize(N, nx, nu);
    delta_traj_.resize(N, nx, nu);
    cost_q_.resize(nx);
    cost_r_.resize(nu);
    cost_Q_.resize(nx, nx);
    cost_R_.resize(nu, nu);
    cost_S_.resize(nu, nx);
    lin_x_next_.resize(nx);
    lin_A_.resize(nx, nx);
    lin_B_.resize(nx, nu);

    const int ng_max = strategy_internal::computeOcpNgMax(ocp);
    bounds_ = ocp.bounds();
    const auto& fixed = current_traj_.x.front();
    if ((fixed.array() < bounds_[0].x_min.array()).any() ||
        (fixed.array() > bounds_[0].x_max.array()).any()) {
        LOG_ERROR("Fixed initial state violates node bounds");
        return false;
    }

    // 若外部已注入 QPData 且维度匹配，则复用；否则内部新建。
    if (external_qp_data_) {
        if (external_qp_data_->N == N && external_qp_data_->nx == nx &&
            external_qp_data_->nu == nu &&
            external_qp_data_->ng_max == ng_max) {
            qp_data_ = std::move(external_qp_data_);
            qp_data_->reset();
        } else {
            LOG_WARN("External QPData dimension mismatch, falling back to new allocation");
            external_qp_data_.reset();
            qp_data_ = std::make_unique<QPData>(N, nx, nu, ng_max);
        }
    } else {
        qp_data_ = std::make_unique<QPData>(N, nx, nu, ng_max);
    }
    const int qp_slack_dim = qp_solver_ ? qp_solver_->slackDim() : 0;
    qp_solution_.resize(N, nx, nu, qp_slack_dim);
    mutable_g_.resize(ng_max);
    zero_u_.resize(nu);
    zero_u_.setZero();

    // 复用数值池时始终重新绑定节点布局，不能继承前次软行。
    qp_data_->soft_config.reset();
    qp_data_->node_soft.clear();
    qp_data_->node_soft.resize(N + 1);
    const auto& legacy = options_.soft_constraint_config;
    if (const auto error = soft_constraint_validation::validationError(legacy, ng_max);
        !error.empty()) {
        LOG_ERROR("Invalid legacy slack configuration: ", error,
            ", ns=", legacy.ns, ", ng_max=", ng_max);
        return false;
    }
    auto bind = [&](int k, const auto& constraints, const auto& soft) {
        int rows = 0;
        for (const auto& item : constraints) {
            rows += item->ng();
        }
        qp_data_->active_rows[k] = rows;
        auto& cfg = qp_data_->node_soft[k];
        if (legacy.ns > 0) {
            if (!soft.empty()) {
                LOG_ERROR("Slack binding failed at ", k == N ? "terminal" : "running",
                    " node=", k, ": cannot mix legacy and node slack declarations",
                    ", legacy_ns=", legacy.ns, ", node_ns=", soft.size());
                return false;
            }
            if (k < N) {
                // 全局合法的行号仍可能落在短段的填充区。
                for (int row : legacy.idxs) {
                    if (row >= rows) {
                        LOG_ERROR("Slack binding failed at running node=", k,
                            ": inactive legacy row=", row, ", active_rows=", rows);
                        return false;
                    }
                }
                cfg = legacy;
            }
            return true;
        }
        cfg.ns = static_cast<int>(soft.size());
        cfg.Zl.setZero(cfg.ns);
        cfg.zl.setZero(cfg.ns);
        cfg.Zu.resize(cfg.ns);
        cfg.zu.resize(cfg.ns);
        cfg.idxs.reserve(cfg.ns);
        for (int i = 0; i < cfg.ns; ++i) {
            cfg.idxs.push_back(soft[i].row);
            const double scale = k < N && soft[i].integrate ? steps_[k].dt : 1.0;
            cfg.Zu(i) = scale * soft[i].quadratic;
            cfg.zu(i) = scale * soft[i].linear;
        }
        return true;
    };
    steps_.clear();
    steps_.reserve(N);
    int node = 0, segment_index = 0;
    for (const auto& segment : ocp.segments()) {
        for (int i = 0; i < segment.N; ++i) {
            steps_.push_back({segment_index, i, node, segment.stepSize(i)});
            if (!bind(node++, segment.constraints, segment.soft_rows)) {
                return false;
            }
        }
        ++segment_index;
    }
    qp_data_->active_rows[N] = 0;
    if (ocp.terminal && !bind(N, ocp.terminal->constraints, ocp.terminal->soft_rows)) {
        return false;
    }
    if (!soft_constraint_validation::validate(*qp_data_)) {
        LOG_ERROR("Invalid node slack configuration");
        return false;
    }

    // 注意：每线程 clone 副本在 solve 入口基于当前约束/代价生成；若上层在两次 solve 之间
    //      更新了约束参数，下一次 solve 会重新 clone，保证参数不陈旧。
    soft_index_.resize(N + 1);
    for (int k = 0; k <= N; ++k) {
        const auto& config = qp_data_->softAt(k);
        soft_index_[k].assign(qp_data_->active_rows[k], -1);
        for (int j = 0; j < config.ns; ++j) {
            soft_index_[k][config.idxs[j]] = j;
        }
    }
    const bool use_omp_this_solve = [this, N]() {
#ifdef _OPENMP
        return options_.use_omp && N >= options_.omp_parallel_threshold;
#else
        (void)N;
        return false;
#endif
    }();
    if (use_omp_this_solve) {
        int max_threads = 1;
#ifdef _OPENMP
        max_threads = omp_get_max_threads();
#endif
        thread_constraint_clones_.resize(max_threads);
        thread_cost_clones_.resize(max_threads);
        const int num_segments = static_cast<int>(ocp.segments().size());
        for (int t = 0; t < max_threads; ++t) {
            thread_constraint_clones_[t].resize(num_segments);
            thread_cost_clones_[t].resize(num_segments);
            for (int seg_idx = 0; seg_idx < num_segments; ++seg_idx) {
                const auto& segment = ocp.segments()[seg_idx];
                thread_constraint_clones_[t][seg_idx].reserve(segment.constraints.size());
                thread_cost_clones_[t][seg_idx].reset();
                for (const auto& constraint : segment.constraints) {
                    if (constraint) {
                        thread_constraint_clones_[t][seg_idx].push_back(constraint->clone());
                    }
                }
                if (segment.cost) {
                    thread_cost_clones_[t][seg_idx] = segment.cost->clone();
                }
            }
        }
    } else {
        thread_constraint_clones_.clear();
        thread_cost_clones_.clear();
    }

    const int limit = rti_mode_active_ ? 1 : options_.max_iter;
    report_.iterations.reserve(limit);
    for (iter_count_ = 0; iter_count_ < limit; ++iter_count_) {
        report_.iterations.emplace_back();
        report_.reason = StopReason::NUMERICAL_ERROR;
        if (!this->iterate()) {
            break;
        }
        report_.accepted = iter_count_ + 1;
        if (rti_mode_active_) {
            report_.reason = StopReason::RTI_COMPLETED;
            break;
        }
        if (this->checkConvergence(report_.iterations.back())) {
            converged_ = true;
            report_.reason = StopReason::CONVERGED;
            break;
        }
        report_.reason = StopReason::ITERATION_LIMIT;
    }
    if (report_.accepted > 0) {
        solution = current_traj_;
    }
    return converged_ || report_.reason == StopReason::RTI_COMPLETED;
}

bool SQPSolver::validateProblem(const MultiStageOCP& ocp,
    const Trajectory& initial_guess, std::string* reason) const
{
    auto set_reason = [reason](const char* msg) {
        if (reason != nullptr) {
            *reason = msg;
        }
    };
    std::string ocp_reason;
    if (!ocp.validate(&ocp_reason)) {
        set_reason(ocp_reason.c_str());
        return false;
    }
    if (options_.max_iter <= 0) {
        set_reason("max_iter must be greater than 0");
        return false;
    }
    if (!std::isfinite(options_.line_search_rho) || options_.line_search_rho <= 0.0
        || options_.line_search_rho >= 1.0) {
        set_reason("line_search_rho must be in (0, 1)");
        return false;
    }
    if (!std::isfinite(options_.line_search_c) || options_.line_search_c <= 0.0
        || options_.line_search_c >= 1.0) {
        set_reason("line_search_c must be in (0, 1)");
        return false;
    }
    if (!std::isfinite(options_.line_search_alpha_min)
        || options_.line_search_alpha_min <= 0.0
        || options_.line_search_alpha_min > 1.0) {
        set_reason("line_search_alpha_min must be in (0, 1]");
        return false;
    }
    if (!std::isfinite(options_.merit_penalty) || options_.merit_penalty < 0.0) {
        set_reason("merit_penalty must be a non-negative finite number");
        return false;
    }
    if (!std::isfinite(options_.kkt_tol) || options_.kkt_tol <= 0.0) {
        set_reason("kkt_tol must be a finite positive number");
        return false;
    }
    if (!std::isfinite(options_.constr_viol_tol) || options_.constr_viol_tol <= 0.0) {
        set_reason("constr_viol_tol must be a finite positive number");
        return false;
    }
    if (!std::isfinite(options_.stationarity_tol) || options_.stationarity_tol <= 0.0) {
        set_reason("stationarity_tol must be a finite positive number");
        return false;
    }
    if (!std::isfinite(options_.reg_min) || options_.reg_min <= 0.0) {
        set_reason("reg_min must be a finite positive number");
        return false;
    }
    const int N = ocp.totalSteps();
    const int nx = ocp.nx();
    const int nu = ocp.nu();
    if (static_cast<int>(initial_guess.x.size()) != N + 1) {
        set_reason("initial guess state sequence length must be N+1");
        return false;
    }
    if (static_cast<int>(initial_guess.u.size()) != N) {
        set_reason("initial guess control sequence length must be N");
        return false;
    }
    for (int k = 0; k <= N; ++k) {
        if (initial_guess.x[k].size() != nx) {
            set_reason("initial guess state vector dimension mismatch with nx");
            return false;
        }
        if (!initial_guess.x[k].allFinite()) {
            set_reason("initial guess state contains non-finite values (NaN/Inf)");
            return false;
        }
    }
    for (int k = 0; k < N; ++k) {
        if (initial_guess.u[k].size() != nu) {
            set_reason("initial guess control vector dimension mismatch with nu");
            return false;
        }
        if (!initial_guess.u[k].allFinite()) {
            set_reason("initial guess control contains non-finite values (NaN/Inf)");
            return false;
        }
    }
    if (qp_solver_ == nullptr) {
        set_reason("QP solver not initialized");
        return false;
    }
    set_reason("");
    return true;
}

bool SQPSolver::iterate()
{
    if (qp_data_ == nullptr) {
        return false;
    }
    qp_data_->reset();
    auto& record = report_.iterations.back();
    if (iter_count_ > 0) {
        record.before = report_.iterations[iter_count_ - 1].after;
    } else if (!this->evaluateResiduals(current_traj_, false, record.before)) {
        return false;
    }
    record.after = record.before;
    if (!this->linearize() || !this->assembleQP() || !this->solveQP()) {
        return false;
    }
    return this->acceptStep(record);
}

bool SQPSolver::linearize()
{
    if (ocp_ == nullptr || qp_data_ == nullptr) {
        return false;
    }
    const int N = qp_data_->N;
    const int nx = qp_data_->nx;
    const int nu = qp_data_->nu;

    const auto& steps = steps_;
    const bool use_omp = [this, N]() {
#ifdef _OPENMP
        return options_.use_omp && N >= options_.omp_parallel_threshold;
#else
        (void)N;
        return false;
#endif
    }();

    if (!use_omp) {
        // 串行路径：使用成员 scratch buffer 与原始 Constraint 指针
        for (const auto& step : steps) {
            const auto& constraints = ocp_->segments()[step.segment_idx].constraints;
            if (!linearizeStep(step.segment_idx, step.step_in_segment, step.global_k, step.dt,
                    constraints, lin_x_next_, lin_A_, lin_B_)) {
                return false;
            }
        }
        return true;
    }

    // 并行路径：每个线程持有独立的 Constraint clone 副本，避免 CasADiFunction 工作区竞争。
    // 约束克隆池已在 solve() 入口预分配，本处直接按线程索引取用。
    bool has_error = false;
    int fail_global_k = std::numeric_limits<int>::max();
#pragma omp parallel reduction(|| : has_error) reduction(min : fail_global_k)
    {
        const int thread_id = [this]() {
#ifdef _OPENMP
            return omp_get_thread_num();
#else
            return 0;
#endif
        }();
        // 防御性检查：若线程 ID 超出预分配池（理论上不应发生），回退到空指针序列
        const bool pool_ok = (thread_id < static_cast<int>(thread_constraint_clones_.size()));
        std::vector<std::vector<std::shared_ptr<Constraint>>> fallback_constraints;
        std::vector<std::vector<std::shared_ptr<Constraint>>>& local_constraints =
            pool_ok ? thread_constraint_clones_[thread_id] : fallback_constraints;

        Vector local_x_next(nx);
        Matrix local_A(nx, nx);
        Matrix local_B(nx, nu);

#pragma omp for schedule(static)
        for (int i = 0; i < static_cast<int>(steps.size()); ++i) {
            const auto& step = steps[i];
            if (!pool_ok) {
                has_error = true;
                fail_global_k = std::min(fail_global_k, step.global_k);
                continue;
            }
            try {
                if (!linearizeStep(step.segment_idx, step.step_in_segment, step.global_k, step.dt,
                        local_constraints[step.segment_idx], local_x_next, local_A, local_B)) {
                    has_error = true;
                    fail_global_k = std::min(fail_global_k, step.global_k);
                }
            } catch (const std::exception& e) {
                // 并行区内避免调用线程不安全的 logger；记录失败状态由外层统一处理
                (void)e;
                has_error = true;
                fail_global_k = std::min(fail_global_k, step.global_k);
            }
        }
    }

    if (has_error) {
        if (fail_global_k != std::numeric_limits<int>::max()) {
            LOG_ERROR("linearize failed in OpenMP parallel path at global_k=", fail_global_k, ", rerunning serially for detailed diagnostics");
            const auto [seg_idx, step_in_segment] = ocp_->globalStepToSegment(fail_global_k);
            const auto& segment = ocp_->segments()[seg_idx];
            linearizeStep(seg_idx, step_in_segment, fail_global_k,
                segment.stepSize(step_in_segment), segment.constraints,
                lin_x_next_, lin_A_, lin_B_);
        }
        return false;
    }
    return true;
}

bool SQPSolver::linearizeStep(int segment_idx, int step_in_segment, int global_k, double dt,
    const std::vector<std::shared_ptr<Constraint>>& constraints, Vector& local_x_next,
    Matrix& local_A, Matrix& local_B)
{
    // 并行区内禁止调用线程不安全的 logger；串行路径可正常记录。
    bool in_parallel = false;
#ifdef _OPENMP
    in_parallel = (omp_in_parallel() != 0);
#endif

    try {
        const int nx = qp_data_->nx;
        const int nu = qp_data_->nu;
        const int ng_max = qp_data_->ng_max;
        const auto& segment = ocp_->segments()[segment_idx];
        const Vector& x = current_traj_.x[global_k];
        const Vector& u = current_traj_.u[global_k];

        // 1) 动力学线性化
        segment.dynamics->discretizeAndLinearize(
            x, u, dt, segment.v_sign, local_x_next, local_A, local_B);
        if (local_x_next.size() != nx || local_A.rows() != nx || local_A.cols() != nx ||
            local_B.rows() != nx || local_B.cols() != nu) {
            if (!in_parallel) {
                LOG_ERROR("linearizeStep received invalid dimension dynamics output at global_k=", global_k);
            }
            return false;
        }
        if (!local_x_next.allFinite() || !local_A.allFinite() || !local_B.allFinite()) {
            if (!in_parallel) {
                LOG_ERROR("linearizeStep received non-finite dynamics values at global_k=", global_k);
            }
            return false;
        }
        qp_data_->A[global_k] = local_A;
        qp_data_->B[global_k] = local_B;
        const auto defect = segment.dynamics->difference(local_x_next, current_traj_.x[global_k + 1]);
        if (defect.size() != nx || !defect.allFinite()) {
            return false;
        }
        qp_data_->b[global_k] = defect;

        // 2) 一般约束线性化（delta 语义：g + Cx*dx + Cu*du <= 0，即 Cx*dx + Cu*du <= -g）
        const Vector& p = getStageParameter(segment, step_in_segment);
        int row = 0;
        for (const auto& constraint : constraints) {
            if (!constraint) {
                continue;
            }
            const int ng = constraint->ng();
            if (row + ng > ng_max) {
                if (!in_parallel) {
                    LOG_ERROR("linearizeStep at global_k=", global_k,
                        " total constraint dimension exceeds ng_max: row=", row, " ng=", ng, " ng_max=", ng_max);
                }
                return false;
            }
            Vector g;
            Matrix Cx, Cu;
            if (!evaluateConstraintLinearization(*constraint, x, u, p, global_k, in_parallel, g,
                    Cx, Cu)) {
                return false;
            }
            qp_data_->C[global_k].middleRows(row, ng) = Cx;
            qp_data_->D[global_k].middleRows(row, ng) = Cu;
            qp_data_->d[global_k].segment(row, ng) = -g;
            row += ng;
        }
        // 未使用的行填充为无意义约束 C=0, D=0, d=+inf；Dense 求解器通过 isfinite 跳过
        if (row < ng_max) {
            qp_data_->C[global_k].bottomRows(ng_max - row).setZero();
            qp_data_->D[global_k].bottomRows(ng_max - row).setZero();
            qp_data_->d[global_k].tail(ng_max - row).setConstant(
                std::numeric_limits<double>::infinity());
        }
        return true;
    } catch (const std::exception& e) {
        if (!in_parallel) {
            LOG_ERROR("linearizeStep threw exception at global_k=", global_k, ": ", e.what());
        }
        return false;
    }
}

bool SQPSolver::assembleQP()
{
    if (qp_data_ == nullptr || !qp_data_->hasValidContainerSizes()) {
        return false;
    }
    const int N = qp_data_->N;

    const auto& steps = steps_;
    const bool use_omp = [this, N]() {
#ifdef _OPENMP
        return options_.use_omp && N >= options_.omp_parallel_threshold;
#else
        (void)N;
        return false;
#endif
    }();

    if (!use_omp) {
        // 串行路径：使用成员 scratch buffer 与原始 CostTerm 指针
        for (const auto& step : steps) {
            const auto& segment = ocp_->segments()[step.segment_idx];
            const Vector& x = current_traj_.x[step.global_k];
            const Vector& u = current_traj_.u[step.global_k];
            if (!assembleCost(step.global_k, segment.cost, x, u)) {
                return false;
            }
            assembleBounds(step.global_k, segment, x, u);
        }
    } else {
        // 并行路径：每个线程持有独立的 CostTerm clone 副本。
        // cost 克隆池已在 solve() 入口预分配，本处直接按线程索引取用。
        // assembleBounds 只做简单 box bound 计算，不在本次并行化范围内，仍串行处理。
        bool has_error = false;
        int fail_global_k = std::numeric_limits<int>::max();
#pragma omp parallel reduction(|| : has_error) reduction(min : fail_global_k)
        {
            const int thread_id = [this]() {
#ifdef _OPENMP
                return omp_get_thread_num();
#else
                return 0;
#endif
            }();
            const bool pool_ok = (thread_id < static_cast<int>(thread_cost_clones_.size()));
            Vector local_q(qp_data_->nx);
            Vector local_r(qp_data_->nu);
            Matrix local_Q(qp_data_->nx, qp_data_->nx);
            Matrix local_R(qp_data_->nu, qp_data_->nu);
            Matrix local_S(qp_data_->nu, qp_data_->nx);

#pragma omp for schedule(static)
            for (int i = 0; i < static_cast<int>(steps.size()); ++i) {
                const auto& step = steps[i];
                if (!pool_ok) {
                    has_error = true;
                    fail_global_k = std::min(fail_global_k, step.global_k);
                    continue;
                }
                const CostTerm* local_cost = nullptr;
                if (step.segment_idx < static_cast<int>(thread_cost_clones_[thread_id].size())) {
                    local_cost = thread_cost_clones_[thread_id][step.segment_idx].get();
                }
                const Vector& x = current_traj_.x[step.global_k];
                const Vector& u = current_traj_.u[step.global_k];
                try {
                    const auto& declared = ocp_->segments()[step.segment_idx].cost;
                    const bool ok = declared ?
                        local_cost && assembleCostImpl(step.global_k, *local_cost, x, u, local_q,
                            local_r, local_Q, local_R, local_S) :
                        assembleCost(step.global_k, declared, x, u);
                    if (!ok) {
                        has_error = true;
                        fail_global_k = std::min(fail_global_k, step.global_k);
                    }
                } catch (const std::exception& e) {
                    (void)e;
                    has_error = true;
                    fail_global_k = std::min(fail_global_k, step.global_k);
                }
            }
        }
        if (has_error) {
            if (fail_global_k != std::numeric_limits<int>::max()) {
                LOG_ERROR("assembleQP failed in OpenMP parallel path at global_k=", fail_global_k);
            }
            return false;
        }
        for (const auto& step : steps) {
            const auto& segment = ocp_->segments()[step.segment_idx];
            assembleBounds(step.global_k, segment, current_traj_.x[step.global_k],
                current_traj_.u[step.global_k]);
        }
    }

    // 末点独立装配一次。显式末点不提供虚拟控制。
    const auto& terminal = ocp_->terminal;
    const auto& last = ocp_->segments().back();
    const Vector& xN = current_traj_.x[N];
    if (!assembleCost(N, terminal ? terminal->cost : last.cost, xN,
                      terminal ? empty_u_ : zero_u_)) {
        return false;
    }
    assembleBounds(N, last, xN, empty_u_);
    if (terminal) {
        int offset = 0;
        for (const auto& item : terminal->constraints) {
            Vector g;
            Matrix C, D;
            if (!evaluateConstraintLinearization(*item, xN, empty_u_, terminal->p, N,
                                                 false, g, C, D)) {
                return false;
            }
            qp_data_->C[N].middleRows(offset, item->ng()) = C;
            qp_data_->d[N].segment(offset, item->ng()) = -g;
            offset += item->ng();
        }
    }

    // 初始 delta_x0 必须为零
    qp_data_->lbx[0].setZero();
    qp_data_->ubx[0].setZero();

    return true;
}

CostContext SQPSolver::costContext(int k) const
{
    if (k == qp_data_->N) {
        return {0.0, ocp_->terminal ? ocp_->terminal->p : empty_u_, true};
    }
    const auto& step = steps_[k];
    const auto& segment = ocp_->segments()[step.segment_idx];
    return {step.dt, getStageParameter(segment, step.step_in_segment), false};
}

bool SQPSolver::assembleCost(int global_k, const std::shared_ptr<CostTerm>& cost,
    const Vector& x, const Vector& u)
{
    if (cost) {
        return assembleCostImpl(global_k, *cost, x, u, cost_q_, cost_r_,
            cost_Q_, cost_R_, cost_S_);
    }
    // 无代价时施加小正则化，保持 QP 良态；与 segment.cost == nullptr 语义一致。
    const bool is_terminal = (global_k == qp_data_->N);
    qp_data_->q[global_k].setZero();
    qp_data_->Q[global_k].setIdentity();
    qp_data_->Q[global_k] *= options_.reg_min;
    if (!is_terminal) {
        qp_data_->r[global_k].setZero();
        qp_data_->R[global_k].setIdentity();
        qp_data_->R[global_k] *= options_.reg_min;
        qp_data_->S[global_k].setZero();
    }
    return true;
}

bool SQPSolver::assembleCostImpl(int global_k, const CostTerm& cost_term,
    const Vector& x, const Vector& u, Vector& cost_q, Vector& cost_r, Matrix& cost_Q,
    Matrix& cost_R, Matrix& cost_S)
{
    const int nx = qp_data_->nx;
    const int nu = static_cast<int>(u.size());
    const bool is_terminal = (global_k == qp_data_->N);

    // 对根代价项调用组合求值接口，消除分别调用 gradient/hessian 造成的重复 ESDF 查询。
    cost_q.setZero(nx);
    cost_Q.setZero(nx, nx);
    if (!is_terminal) {
        cost_r.setZero(nu);
        cost_R.setZero(nu, nu);
        cost_S.setZero(nu, nx);
    }

    double term_cost = 0.0;
    Vector term_q(nx);
    Vector term_r(nu);
    Matrix term_Q(nx, nx);
    Matrix term_R(nu, nu);
    Matrix term_S(nu, nx);
    try {
        cost_term.evaluateStage(costContext(global_k), x, u, term_cost, term_q, term_r,
            term_Q, term_R, term_S);
    } catch (const std::exception& e) {
        LOG_ERROR("assembleCost cost callback threw exception at step ", global_k, ": ", e.what());
        return false;
    }
    // 防御性校验：维度与有限性
    if (term_q.size() != nx || term_Q.rows() != nx || term_Q.cols() != nx ||
        (!is_terminal && (term_r.size() != nu || term_R.rows() != nu ||
                             term_R.cols() != nu || term_S.rows() != nu ||
                             term_S.cols() != nx))) {
        LOG_ERROR("assembleCost received invalid dimension output at step ", global_k);
        return false;
    }
    if (!std::isfinite(term_cost) || !term_q.allFinite() || !term_Q.allFinite() ||
        (!is_terminal &&
            (!term_r.allFinite() || !term_R.allFinite() ||
                !term_S.allFinite()))) {
        LOG_ERROR("assembleCost received non-finite values at step ", global_k);
        return false;
    }
    cost_q = term_q;
    cost_Q = term_Q;
    if (!is_terminal) {
        cost_r = term_r;
        cost_R = term_R;
        cost_S = term_S;
    }

    // 全局 Hessian 正则化（默认 0.0，不改变既有行为）：无条件叠加到本 stage 的
    // Q/R 对角上，抑制早期迭代因线性化误差导致的过大步长，详见头文件字段注释。
    if (options_.hessian_regularization > 0.0) {
        cost_Q.diagonal().array() += options_.hessian_regularization;
        if (!is_terminal) {
            cost_R.diagonal().array() += options_.hessian_regularization;
        }
    }

    qp_data_->q[global_k] = cost_q;
    qp_data_->Q[global_k] = cost_Q;
    if (!is_terminal) {
        qp_data_->r[global_k] = cost_r;
        qp_data_->R[global_k] = cost_R;
        qp_data_->S[global_k] = cost_S;
    }
    return true;
}

void SQPSolver::assembleBounds(int global_k, const StageSegment&,
    const Vector& x, const Vector& u)
{
    const auto& box = bounds_[global_k];
    qp_data_->lbx[global_k] = box.x_min - x;
    qp_data_->ubx[global_k] = box.x_max - x;
    if (global_k < qp_data_->N) {
        qp_data_->lbu[global_k] = box.u_min - u;
        qp_data_->ubu[global_k] = box.u_max - u;
    }
}

bool SQPSolver::evaluateConstraintValue(const Constraint& constraint, const Vector& x,
    const Vector& u, const Vector& p, int global_k, bool in_parallel, Vector& g) const
{
    const int ng = constraint.ng();
    g.resize(ng);
    try {
        constraint.evaluate(x, u, p, g);
    } catch (const std::exception& e) {
        if (!in_parallel) {
            LOG_ERROR("constraint evaluation threw exception at step ", global_k, ": ", e.what());
        }
        return false;
    }
    if (g.size() != ng || !g.allFinite()) {
        if (!in_parallel) {
            LOG_ERROR("constraint evaluation received invalid output at step ", global_k);
        }
        return false;
    }
    return true;
}

bool SQPSolver::evaluateConstraintLinearization(const Constraint& constraint, const Vector& x,
    const Vector& u, const Vector& p, int global_k, bool in_parallel, Vector& g, Matrix& Cx,
    Matrix& Cu) const
{
    try {
        constraint.evaluateAndJacobian(x, u, p, g, Cx, Cu);
    } catch (const std::exception& e) {
        if (!in_parallel) {
            LOG_ERROR("constraint linearization threw exception at step ", global_k, ": ", e.what());
        }
        return false;
    }
    const int nx = qp_data_->nx;
    const int nu = u.size();
    const int ng = constraint.ng();
    if (g.size() != ng || Cx.rows() != ng || Cx.cols() != nx || Cu.rows() != ng
        || Cu.cols() != nu) {
        if (!in_parallel) {
            LOG_ERROR("constraint linearization received invalid dimension output at step ", global_k);
        }
        return false;
    }
    if (!g.allFinite() || !Cx.allFinite() || !Cu.allFinite()) {
        if (!in_parallel) {
            LOG_ERROR("constraint linearization received non-finite values at step ", global_k);
        }
        return false;
    }
    return true;
}

bool SQPSolver::solveQP()
{
    if (qp_solver_ == nullptr || qp_data_ == nullptr) {
        return false;
    }
    // Full SQP 从第二次迭代开始，使用上一次成功 QP 解作为 HPIPM IPM 热启动；
    // RTI 模式或首次迭代不设置，避免无意义初值或单步模式被污染。
    if (!rti_mode_active_ && options_.use_qp_warm_start && iter_count_ > 0) {
        qp_solver_->setWarmStart(qp_solution_);
    }
    auto& record = report_.iterations.back();
    record.attempted = true;
    const auto status = qp_solver_->solve(*qp_data_, qp_solution_);
    record.status = status;
    record.backend = qp_solver_->diagnostics();
    if (status != QPSolverStatus::SUCCESS) {
        report_.reason = StopReason::QP_FAILURE;
        LOG_WARN("QP solve failed with status code:", static_cast<int>(status),
            "; delta_traj_ is not available, do not apply");
        return false;
    }

    // 防御性校验：QP 解的容器长度、维度与有限性
    const int N = qp_data_->N;
    const int nx = qp_data_->nx;
    const int nu = qp_data_->nu;
    if (static_cast<int>(qp_solution_.x.size()) != N + 1 ||
        static_cast<int>(qp_solution_.u.size()) != N) {
        LOG_ERROR("QP solution container length invalid");
        return false;
    }
    for (int k = 0; k <= N; ++k) {
        if (qp_solution_.x[k].size() != nx || !qp_solution_.x[k].allFinite()) {
            LOG_ERROR("QP solution state at step ", k, " has invalid dimension or value");
            return false;
        }
    }
    for (int k = 0; k < N; ++k) {
        if (qp_solution_.u[k].size() != nu || !qp_solution_.u[k].allFinite()) {
            LOG_ERROR("QP solution control at step ", k, " has invalid dimension or value");
            return false;
        }
    }

    // 仅当求解成功且解合法时才将方向复制到 delta_traj_
    for (int k = 0; k <= N; ++k) {
        delta_traj_.x[k] = qp_solution_.x[k];
        record.direction = std::max(record.direction, delta_traj_.x[k].lpNorm<Eigen::Infinity>());
    }
    for (int k = 0; k < N; ++k) {
        delta_traj_.u[k] = qp_solution_.u[k];
        record.direction = std::max(record.direction, delta_traj_.u[k].lpNorm<Eigen::Infinity>());
    }
    for (const auto& slack : qp_solution_.s) {
        if (!slack.allFinite()) {
            return false;
        }
        if (slack.size() > 0) {
            record.qp_slack = std::max(record.qp_slack, slack.maxCoeff());
        }
    }
    return true;
}

bool SQPSolver::applyRetraction(const MultiStageOCP& ocp,
    const Trajectory& current, double alpha, const Trajectory& delta,
    Trajectory& result)
{
    int global_k = 0;
    for (const auto& segment : ocp.segments()) {
        const auto& dynamics = *segment.dynamics;
        for (int i = 0; i < segment.N; ++i) {
            // 关键：状态更新必须走动力学模型的 retract，确保 theta 在 SO2 上流形更新
            try {
                dynamics.retract(current.x[global_k], alpha, delta.x[global_k],
                    result.x[global_k]);
            } catch (const std::exception& e) {
                LOG_ERROR("applyRetraction at step ", global_k, " model retract threw exception: ", e.what());
                return false;
            }
            result.u[global_k] = current.u[global_k] + alpha * delta.u[global_k];
            if (result.x[global_k].size() != current.x[global_k].size() || !result.x[global_k].allFinite() || !result.u[global_k].allFinite()) {
                LOG_ERROR("applyRetraction at step", global_k, " got non-finite result");
                return false;
            }
            ++global_k;
        }
    }
    // 末端状态同样走 retract（避免 N=0 等边界情况）
    if (!ocp.segments().empty()) {
        const auto& last_segment = ocp.segments().back();
        try {
            last_segment.dynamics->retract(current.x[global_k], alpha, delta.x[global_k],
                result.x[global_k]);
        } catch (const std::exception& e) {
            LOG_ERROR("applyRetraction terminal state model retract threw exception:", e.what());
            return false;
        }
        if (result.x[global_k].size() != current.x[global_k].size() || !result.x[global_k].allFinite()) {
            LOG_ERROR("applyRetraction got non-finite result at terminal state");
            return false;
        }
    }
    return true;
}
} // namespace stc_SQP
