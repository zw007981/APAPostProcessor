#include "ms_ilqr.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace apa_post_processor {
namespace {
// 取物理控制的绝对上限，回推、前推和初值检查共用。
iLQRControl ControlLimits(const iLQRConfig& config) {
    return {config.inner_jerk_max, config.inner_steer_accel_max};
}

// 紧凑求解器只在写回时散布，输入必须先按自由索引抽行。
template <int Dim>
Eigen::Matrix<double, Dim, ILQR_STATE_DIM> FeedbackGain(
    const typename BoxQpSolver<Dim>::Result& result,
    const Eigen::Matrix<double, Dim, ILQR_STATE_DIM>& mixed) {
    if (result.free_dim == Dim) {
        return -BoxQpSolver<Dim>::SolveFreeExpanded(result, mixed);
    }
    Eigen::Matrix<double, Dim, ILQR_STATE_DIM> compact;
    compact.setZero();
    for (int row = 0; row < result.free_dim; ++row) {
        compact.row(row) = mixed.row(result.free_indices[row]);
    }
    return -BoxQpSolver<Dim>::SolveFreeExpanded(result, compact);
}
}

template <bool UseVirtualControl>
MsIlqrSolverT<UseVirtualControl>::MsIlqrSolverT(
    const iLQRConfig& config, const BicycleDynamics* dynamics,
    const iLQRCostEvaluator* cost_evaluator)
    : config_(config), dynamics_(dynamics), cost_evaluator_(cost_evaluator) {
    if (dynamics_ == nullptr || cost_evaluator_ == nullptr) {
        throw std::invalid_argument("MsIlqrSolver: 动力学与代价求值层必须非空");
    }
    if (!(config_.inner_jerk_max > 0.0) || !(config_.inner_steer_accel_max > 0.0) ||
        !std::isfinite(config_.inner_jerk_max) ||
        !std::isfinite(config_.inner_steer_accel_max)) {
        throw std::invalid_argument("MsIlqrSolver: 控制盒幅值必须为正有限");
    }
    if (config_.inner_max_iterations <= 0 || !(config_.inner_cost_change_tol > 0.0) ||
        !(config_.inner_gradient_tol > 0.0)) {
        throw std::invalid_argument("MsIlqrSolver: 迭代上限与收敛容差必须为正");
    }
    if (!(config_.inner_reg_min > 0.0) || !(config_.inner_reg_max >= config_.inner_reg_min) ||
        !(config_.inner_reg_initial >= config_.inner_reg_min &&
          config_.inner_reg_initial <= config_.inner_reg_max) ||
        !(config_.inner_reg_increase > 1.0) ||
        !(config_.inner_reg_decrease > 0.0 && config_.inner_reg_decrease < 1.0)) {
        throw std::invalid_argument(
            "MsIlqrSolver: 正则化参数必须满足 0<min<=initial<=max、inc>1、"
            "0<dec<1");
    }
    if (!(config_.inner_armijo_gamma > 0.0 && config_.inner_armijo_gamma < 1.0) ||
        !(config_.inner_backtrack_beta > 0.0 && config_.inner_backtrack_beta < 1.0) ||
        config_.inner_max_backtracks <= 0) {
        throw std::invalid_argument(
            "MsIlqrSolver: 线搜索参数必须满足 0<γ<1、0<β<1、回溯上限为正");
    }
    if (!(config_.inner_convergence_defect_tol > 0.0)) {
        throw std::invalid_argument("MsIlqrSolver: 收敛可行性容差必须为正");
    }
    if (!(config_.inner_merit_mu0 > 0.0) || !(config_.inner_merit_mu_al_ratio >= 0.0) ||
        !std::isfinite(config_.inner_merit_mu_al_ratio)) {
        throw std::invalid_argument("MsIlqrSolver: merit 参数非法");
    }
    // µ_m 上限必须不小于 µ₀（否则地板与上限冲突、语义不自洽）
    if (!(config_.inner_merit_mu_max >= config_.inner_merit_mu0) ||
        !std::isfinite(config_.inner_merit_mu_max)) {
        throw std::invalid_argument(
            "MsIlqrSolver: merit_mu_max 必须为有限值且不小于 merit_mu0");
    }
    // 定义域守卫 margin：0 = 关闭；启用时必须为非负有限值
    if (!(config_.inner_domain_guard_margin >= 0.0) ||
        !std::isfinite(config_.inner_domain_guard_margin)) {
        throw std::invalid_argument(
            "MsIlqrSolver: domain_guard_margin 必须为非负有限值");
    }
    if constexpr (UseVirtualControl) {
        const auto weight = config_.inner_virtual_control_weight;
        const auto retention = config_.inner_virtual_control_retention;
        if (!std::isfinite(config_.inner_defect_damping_scale) ||
            config_.inner_defect_damping_scale < 0.0 ||
            !std::isfinite(weight) || weight <= 0.0 ||
            !(retention >= 0.0 && retention < 1.0)) {
            throw std::invalid_argument("联合求解的阻尼系数、缺陷罚权或保留比例无效");
        }
    }
    rho_reg_ = config_.inner_reg_initial;
    merit_mu_ = config_.inner_merit_mu0;
}

template <bool UseVirtualControl>
MsIlqrResult MsIlqrSolverT<UseVirtualControl>::solve(
    const iLQRReference& reference, const iLQRCostMultiplierState& multipliers,
    const iLQRCostInput& cost_input,
    const iLQRAlignedVec<iLQRState>& initial_states,
    const iLQRAlignedVec<iLQRControl>& initial_controls,
    const iLQRAlignedVec<iLQRState>* initial_virtual_controls) {
    const std::size_t num_poses = reference.poses.size();
    if (num_poses < 2) {
        throw std::invalid_argument("MsIlqrSolver: 参考位姿数量必须 >= 2");
    }
    const std::size_t num_steps = num_poses - 1;
    if (initial_states.size() != num_poses) {
        throw std::invalid_argument("MsIlqrSolver: 状态初值数量必须为 N+1");
    }
    if (initial_controls.size() != num_steps) {
        throw std::invalid_argument("MsIlqrSolver: 控制初值数量必须为 N");
    }
    // 只有可行热启动才能保证投影前推在零步长复现名义轨迹。
    const auto limits = ControlLimits(config_);
    for (const auto& control : initial_controls) {
        if (!(control.cwiseAbs().array() <= limits.array()).all()) {
            throw std::invalid_argument("MsIlqrSolver: 控制初值超限或非有限");
        }
    }
    if (!std::isfinite(reference.dt) || reference.dt <= 0.0) {
        throw std::invalid_argument("MsIlqrSolver: 参考轨迹 dt 必须为正有限值");
    }
    const bool cold = num_steps_ == 0;
    this->prepareWorkspace(num_steps);
    this->setShootingLookup(reference.shooting_nodes);
    if (UseVirtualControl && initial_virtual_controls != nullptr) {
        if (initial_virtual_controls->size() != num_steps) {
            throw std::invalid_argument("初始虚拟控制数量必须等于区间数");
        }
        // 显式输入按动力学重建状态，后续与普通状态注入完全共用。
        auto injected = initial_states;
        for (std::size_t k = 0; k < num_steps; ++k) {
            injected[k + 1] = dynamics_->step(injected[k], initial_controls[k],
                                               reference.stepDt(k)) +
                              (*initial_virtual_controls)[k];
        }
        this->setNominalTrajectory(reference, injected, initial_controls);
    } else {
        this->setNominalTrajectory(reference, initial_states, initial_controls);
    }
    this->evaluateNominal(reference, multipliers, cost_input);
    if constexpr (UseVirtualControl) {
        // 仅当状态曲率超过同一步的缺陷罚曲率时提高初始阻尼。
        if (cold && defect_norm_ > 0.0) {
            double curvature = 0.0;
            for (std::size_t k = 0; k < num_steps_; ++k) {
                const auto& stage = cost_eval_.stages[k];
                const double diagonal = stage.lxx.diagonal().maxCoeff();
                if (diagonal > config_.inner_virtual_control_weight * step_dt_[k]) {
                    curvature = std::max(curvature, diagonal);
                }
            }
            rho_reg_ = std::clamp(config_.inner_defect_damping_scale * curvature,
                                  config_.inner_reg_initial, config_.inner_reg_max);
        }
    }
    this->computeJacobians(reference);
    backward_pass_count_ = 0;
    linear_rollout_count_ = 0;
    nonlinear_rollout_count_ = 0;
    qp_factorization_count_ = 0;
    joint_qps_ = 0;
    retained_qps_ = 0;
    domain_guard_rejections_ = 0;
    history_.clear();
    MsIlqrResult result;
    result.initial_damping = rho_reg_;
    result.initial_cost = total_cost_;
    result.initial_defect_norm = defect_norm_;
    for (int iter = 1; iter <= config_.inner_max_iterations; ++iter) {
        const double cost_prev = total_cost_;
        double accepted_alpha = 0.0;
        double accepted_cost = 0.0;
        int passes_this_iter = 0;
        int trials_this_iter = 0;
        // 尝试复用仍然有效的闭环策略，拒绝后重新回推。
        bool reused_gains = false;
        if (config_.inner_gain_reuse_consecutive_limit > 0 && gains_valid_ &&
            gain_reuse_count_ < config_.inner_gain_reuse_consecutive_limit &&
            tryReuseGains(reference, multipliers, cost_input)) {
            reused_gains = true;
            accepted_alpha = 1.0;
            accepted_cost = cand_cost_;
            ++gain_reuse_count_;
        } else {
            gain_reuse_count_ = 0;
        }
        if (!reused_gains) {
            // 正则化重试循环：QP 未收敛或线搜索耗尽都不能简单放弃本轮，必须
            while (true) {
                ++passes_this_iter;
                if (!backwardPass()) {
                    if (!increaseReg()) {
                        result.status = MsIlqrStatus::REGULARIZATION_OVERFLOW;
                        result.iterations = iter - 1;
                        result.joint_qps = joint_qps_;
                        result.retained_qps = retained_qps_;
                        result.final_cost = total_cost_;
                        result.final_defect_norm = defect_norm_;
                        result.domain_guard_rejections = domain_guard_rejections_;
                        return result;
                    }
                    continue;
                }
                linearRollout();
                const double merit_prev = total_cost_ + merit_mu_ * defect_norm_;
                const std::int64_t trials_before = nonlinear_rollout_count_;
                if (lineSearch(reference, multipliers, cost_input, merit_prev,
                               &accepted_alpha, &accepted_cost)) {
                    trials_this_iter =
                        static_cast<int>(nonlinear_rollout_count_ - trials_before);
                    break;
                }
                // 线搜索被拒：升 ρ_reg 后重跑整个回推（QP 随 Hessian 变化
                // 必须重做分解——与 QP 失败路径同一约定）
                if (!increaseReg()) {
                    result.status = MsIlqrStatus::REGULARIZATION_OVERFLOW;
                    result.iterations = iter - 1;
                    result.final_cost = total_cost_;
                    result.final_defect_norm = defect_norm_;
                    result.domain_guard_rejections = domain_guard_rejections_;
                    return result;
                }
            }
            // 缺陷变化会使第三维的基向量失效，闭合后才可复用。
            gains_valid_ = !UseVirtualControl || defect_norm_ == 0.0;
        }
        // 接受：ρ_reg 按既有 LM 调度收缩
        decreaseReg();
        acceptCandidate(accepted_alpha);
        computeJacobians(reference);
        MsIlqrIterationRecord record;
        record.iteration = iter;
        record.cost = total_cost_;
        record.defect_norm = defect_norm_;
        record.merit = total_cost_ + merit_mu_ * defect_norm_;
        record.merit_mu = merit_mu_;
        record.alpha = accepted_alpha;
        record.ec1 = ec1_;
        record.ec2 = ec2_;
        record.backward_passes = passes_this_iter;
        record.line_search_trials = trials_this_iter;
        history_.push_back(record);
        result.iterations = iter;
        // 收敛出口的可行性守卫：两个尺度盲判据达标时，打靶缺陷还必须
        const double rel_change = std::abs(cost_prev - total_cost_) /
                                  std::max(std::abs(cost_prev), 1e-12);
        if (rel_change < config_.inner_cost_change_tol && convergenceAllowed()) {
            result.status = MsIlqrStatus::CONVERGED_COST;
            break;
        }
        // 梯度判据只在当前迭代做过 backward pass 时才有效：复用迭代跳过
        // 了 BP，max_qu_norm_ 是上一个名义点的陈旧值（可能已 < tol 但当前
        // 点并非梯度驻点，见 §4.11.2 问题 2）
        if (record.backward_passes > 0 &&
            max_qu_norm_ < config_.inner_gradient_tol &&
            convergenceAllowed()) {
            result.status = MsIlqrStatus::CONVERGED_GRADIENT;
            break;
        }
    }
    result.joint_qps = joint_qps_;
    result.retained_qps = retained_qps_;
    result.final_cost = total_cost_;
    result.final_defect_norm = defect_norm_;
    result.domain_guard_rejections = domain_guard_rejections_;
    return result;
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::prepareWorkspace(std::size_t num_steps) {
    // B1 增益复用状态：每次 solve 重新初始化
    gains_valid_ = false;
    gain_reuse_count_ = 0;
    gain_reuse_attempts_ = 0;
    gain_reuse_accepted_ = 0;
    gain_reuse_rejected_ = 0;
    gain_reuse_consecutive_rejections_ = 0;
    // 步数不变时跳过全部 resize/assign，仅清空历史（热启动主路径）
    if (num_steps_ == num_steps) {
        is_shooting_.assign(is_shooting_.size(), false);
        history_.clear();
        return;
    }
    num_steps_ = num_steps;
    const std::size_t nodes = num_steps + 1;
    is_shooting_.assign(nodes, false);
    states_.resize(nodes);
    cand_states_.resize(nodes);
    defects_.resize(nodes);
    controls_.resize(num_steps);
    cand_controls_.resize(num_steps);
    if constexpr (UseVirtualControl) {
        virtual_controls_.resize(num_steps);
        cand_virtual_controls_.resize(num_steps);
        defect_policy_.resize(num_steps);
    }
    jac_A_.resize(num_steps);
    jac_B_.resize(num_steps);
    q_x_.resize(num_steps);
    q_u_.resize(num_steps);
    q_uu_.resize(num_steps);
    value_S_.resize(nodes);
    value_s_.resize(nodes);
    dx_lin_.resize(nodes);
    du_lin_.resize(num_steps);
    // 首轮 QP 初始点/钳制集只在（重）分配时清零；N 不变时保留跨 solve
    if (feedforward_.size() != num_steps) {
        feedforward_.assign(num_steps, iLQRControl::Zero());
        clamped_.assign(num_steps,
                        std::array<bool, ILQR_CONTROL_DIM>{false, false});
        has_clamped_history_ = false;
    }
    gain_K_.resize(num_steps);
    history_.reserve(static_cast<std::size_t>(config_.inner_max_iterations));
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::setShootingLookup(
    const std::vector<std::size_t>& shooting_nodes) {
    is_shooting_.assign(num_steps_ + 1, false);
    for (const std::size_t node : shooting_nodes) {
        if (node > num_steps_) {
            throw std::invalid_argument("MsIlqrSolver: 打靶节点索引越界");
        }
        is_shooting_[node] = true;
    }
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::syncStepDt(const iLQRReference& reference) {
    step_dt_.resize(num_steps_);
    for (std::size_t k = 0; k < num_steps_; ++k) {
        step_dt_[k] = reference.stepDt(k);
    }
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::setNominalTrajectory(
    const iLQRReference& reference,
    const iLQRAlignedVec<iLQRState>& initial_states,
    const iLQRAlignedVec<iLQRControl>& initial_controls) {
    syncStepDt(reference);
    states_[0] = initial_states[0];
    defects_[0].setZero();
    // 稀疏模式只注入打靶点，联合模式注入全部状态。
    for (std::size_t k = 0; k < num_steps_; ++k) {
        controls_[k] = initial_controls[k];
        iLQRState integral =
            dynamics_->step(states_[k], controls_[k], step_dt_[k]);
        // 联合模式等价于逐点打靶，完整保留当前状态猜测。
        if (UseVirtualControl || is_shooting_[k + 1]) {
            defects_[k + 1] = integral - initial_states[k + 1];
            states_[k + 1] = initial_states[k + 1];
            // 状态与缺陷须处于相同的航向分支，避免零步跳变整圈。
            double& error = defects_[k + 1](ILQR_IDX_THETA);
            if (std::abs(error) > PI) {
                error = WrapAngle(error);
                states_[k + 1](ILQR_IDX_THETA) = integral(ILQR_IDX_THETA) - error;
            }
            if constexpr (UseVirtualControl) {
                if (!defects_[k + 1].allFinite()) {
                    throw std::invalid_argument("动力学缺陷必须为有限值");
                }
                is_shooting_[k + 1] = !defects_[k + 1].isZero(0.0);
            }
        } else {
            states_[k + 1] = integral;
            defects_[k + 1].setZero();
        }
    }
    defect_norm_ = MsIlqrSolverT::DefectNorm(defects_);
    if constexpr (UseVirtualControl) {
        virtual_controls_.resize(defect_norm_ == 0.0 ? 0 : num_steps_);
        for (std::size_t k = 0; k < virtual_controls_.size(); ++k) {
            virtual_controls_[k] = -defects_[k + 1];
        }
    }
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::evaluateNominal(const iLQRReference& reference,
                                   const iLQRCostMultiplierState& multipliers,
                                   const iLQRCostInput& cost_input) {
    cost_eval_ = cost_evaluator_->evaluate(reference, states_, controls_,
                                           multipliers, cost_input);
    total_cost_ = cost_eval_.total_cost;
    if constexpr (UseVirtualControl) {
        // 增广代价并入 w 软代价 ½·R_inf·‖w‖²·dt：与 merit 链
        // （q_w 梯度 / EC 一、二阶项）同源，保证线搜索自洽
        double w_cost = 0.0;
        for (std::size_t k = 0; k < num_steps_; ++k) {
            w_cost += 0.5 * config_.inner_virtual_control_weight * step_dt_[k] *
                      defects_[k + 1].squaredNorm();
        }
        total_cost_ += w_cost;
    }
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::computeJacobians(const iLQRReference& reference) {
    syncStepDt(reference);
    for (std::size_t k = 0; k < num_steps_; ++k) {
        dynamics_->jacobians(states_[k], controls_[k], step_dt_[k], &jac_A_[k],
                             &jac_B_[k]);
    }
}

template <bool UseVirtualControl>
iLQRStateHessian MsIlqrSolverT<UseVirtualControl>::UpdateValueHessian(
    const iLQRStateHessian& s, const iLQRStateJacobian& a) {
    // 阶段一：t = S·A——按 A 各列的非零元组合 S 的列。列 0/1 为纯单位列；
    // 列 2~6 各含 3~5 个非零元（几何/积分项，非零集合与 jacobians() 一致）；
    // 列组合是连续内存的标量乘加，编译器可展开为 FMA 链并向量化。
    iLQRStateHessian t;
    t.col(ILQR_IDX_X) = s.col(ILQR_IDX_X);
    t.col(ILQR_IDX_Y) = s.col(ILQR_IDX_Y);
    t.col(ILQR_IDX_THETA) = a(ILQR_IDX_X, ILQR_IDX_THETA) * s.col(ILQR_IDX_X) +
                           a(ILQR_IDX_Y, ILQR_IDX_THETA) * s.col(ILQR_IDX_Y) +
                           s.col(ILQR_IDX_THETA);
    t.col(ILQR_IDX_V) = a(ILQR_IDX_X, ILQR_IDX_V) * s.col(ILQR_IDX_X) +
                       a(ILQR_IDX_Y, ILQR_IDX_V) * s.col(ILQR_IDX_Y) +
                       a(ILQR_IDX_THETA, ILQR_IDX_V) * s.col(ILQR_IDX_THETA) +
                       s.col(ILQR_IDX_V);
    t.col(ILQR_IDX_A) = a(ILQR_IDX_X, ILQR_IDX_A) * s.col(ILQR_IDX_X) +
                       a(ILQR_IDX_Y, ILQR_IDX_A) * s.col(ILQR_IDX_Y) +
                       a(ILQR_IDX_THETA, ILQR_IDX_A) * s.col(ILQR_IDX_THETA) +
                       a(ILQR_IDX_V, ILQR_IDX_A) * s.col(ILQR_IDX_V) +
                       s.col(ILQR_IDX_A);
    t.col(ILQR_IDX_DELTA) = a(ILQR_IDX_X, ILQR_IDX_DELTA) * s.col(ILQR_IDX_X) +
                           a(ILQR_IDX_Y, ILQR_IDX_DELTA) * s.col(ILQR_IDX_Y) +
                           a(ILQR_IDX_THETA, ILQR_IDX_DELTA) *
                               s.col(ILQR_IDX_THETA) +
                           s.col(ILQR_IDX_DELTA);
    t.col(ILQR_IDX_OMEGA) = a(ILQR_IDX_X, ILQR_IDX_OMEGA) * s.col(ILQR_IDX_X) +
                           a(ILQR_IDX_Y, ILQR_IDX_OMEGA) * s.col(ILQR_IDX_Y) +
                           a(ILQR_IDX_THETA, ILQR_IDX_OMEGA) *
                               s.col(ILQR_IDX_THETA) +
                           a(ILQR_IDX_DELTA, ILQR_IDX_OMEGA) *
                               s.col(ILQR_IDX_DELTA) +
                           s.col(ILQR_IDX_OMEGA);
    // 阶段二：out = Aᵀ·t——按 A 各行的非零元组合 t 的行（与列组合同形，
    // 求值顺序与阶段一对偶）。下游 next_hessian 恒做对称化，本内核
    // 无需保证输出逐位对称。
    iLQRStateHessian out;
    out.row(ILQR_IDX_X) = t.row(ILQR_IDX_X);
    out.row(ILQR_IDX_Y) = t.row(ILQR_IDX_Y);
    out.row(ILQR_IDX_THETA) = a(ILQR_IDX_X, ILQR_IDX_THETA) * t.row(ILQR_IDX_X) +
                             a(ILQR_IDX_Y, ILQR_IDX_THETA) * t.row(ILQR_IDX_Y) +
                             t.row(ILQR_IDX_THETA);
    out.row(ILQR_IDX_V) = a(ILQR_IDX_X, ILQR_IDX_V) * t.row(ILQR_IDX_X) +
                         a(ILQR_IDX_Y, ILQR_IDX_V) * t.row(ILQR_IDX_Y) +
                         a(ILQR_IDX_THETA, ILQR_IDX_V) * t.row(ILQR_IDX_THETA) +
                         t.row(ILQR_IDX_V);
    out.row(ILQR_IDX_A) = a(ILQR_IDX_X, ILQR_IDX_A) * t.row(ILQR_IDX_X) +
                         a(ILQR_IDX_Y, ILQR_IDX_A) * t.row(ILQR_IDX_Y) +
                         a(ILQR_IDX_THETA, ILQR_IDX_A) * t.row(ILQR_IDX_THETA) +
                         a(ILQR_IDX_V, ILQR_IDX_A) * t.row(ILQR_IDX_V) +
                         t.row(ILQR_IDX_A);
    out.row(ILQR_IDX_DELTA) = a(ILQR_IDX_X, ILQR_IDX_DELTA) * t.row(ILQR_IDX_X) +
                             a(ILQR_IDX_Y, ILQR_IDX_DELTA) * t.row(ILQR_IDX_Y) +
                             a(ILQR_IDX_THETA, ILQR_IDX_DELTA) *
                                 t.row(ILQR_IDX_THETA) +
                             t.row(ILQR_IDX_DELTA);
    out.row(ILQR_IDX_OMEGA) = a(ILQR_IDX_X, ILQR_IDX_OMEGA) * t.row(ILQR_IDX_X) +
                             a(ILQR_IDX_Y, ILQR_IDX_OMEGA) * t.row(ILQR_IDX_Y) +
                             a(ILQR_IDX_THETA, ILQR_IDX_OMEGA) *
                                 t.row(ILQR_IDX_THETA) +
                             a(ILQR_IDX_DELTA, ILQR_IDX_OMEGA) *
                                 t.row(ILQR_IDX_DELTA) +
                             t.row(ILQR_IDX_OMEGA);
    return out;
}

template <bool UseVirtualControl>
bool MsIlqrSolverT<UseVirtualControl>::solveJointStep(
    std::size_t k, const iLQRState& z, const iLQRStateHessian& q_xx,
    const iLQRControlStateHessian& q_ux, const BoxQpSolver<>::Problem& problem,
    iLQRStateHessian& value_hessian, iLQRState& value_gradient) {
    auto& policy = defect_policy_[k];
    // 联合变量为两维真实控制增量和一维全步剩余缺陷长度。
    constexpr int DIM = ILQR_CONTROL_DIM + 1;
    constexpr int LAST = DIM - 1;
    policy.axis = -defects_[k + 1] / policy.length;
    const iLQRState cross = value_hessian * policy.axis;
    BoxQpSolver<DIM>::Problem joint;
    joint.hessian.topLeftCorner<LAST, LAST>() = problem.hessian;
    joint.hessian.topRightCorner<LAST, 1>() = jac_B_[k].transpose() * cross;
    joint.hessian.bottomLeftCorner<1, LAST>() =
        joint.hessian.topRightCorner<LAST, 1>().transpose();
    joint.hessian(LAST, LAST) = policy.axis.dot(cross) +
        config_.inner_virtual_control_weight * step_dt_[k];
    joint.gradient << problem.gradient, policy.axis.dot(z);
    joint.lower << problem.lower, 0.0;
    joint.upper << problem.upper, policy.cap;
    joint.initial.setZero();
    const auto solved = BoxQpSolver<DIM>{}.solve(joint);
    if (solved.status != BoxQpSolver<DIM>::Status::CONVERGED) {
        return false;
    }
    qp_factorization_count_ += solved.factorizations;
    Eigen::Matrix<double, DIM, ILQR_STATE_DIM> mixed;
    mixed.topRows<LAST>() = q_ux;
    mixed.row(LAST) = cross.transpose() * jac_A_[k];
    const auto gain = FeedbackGain(solved, mixed);
    const auto& step = solved.x;
    feedforward_[k] = step.head<LAST>();
    gain_K_[k] = gain.topRows<LAST>();
    ++joint_qps_;
    retained_qps_ += step(LAST) > 0.0;
    policy.feedforward = step(LAST);
    policy.feedback = gain.row(LAST).transpose();
    std::copy_n(solved.clamped.begin(), ILQR_CONTROL_DIM,
                clamped_[k].begin());
    // 对包括剩余缺陷在内的完整仿射律回代。
    const iLQRStateHessian next =
        q_xx + gain.transpose() * joint.hessian * gain +
        gain.transpose() * mixed + mixed.transpose() * gain;
    value_hessian = 0.5 * (next + next.transpose());
    value_gradient = q_x_[k] + gain.transpose() *
        (joint.hessian * step + joint.gradient) + mixed.transpose() * step;
    value_S_[k] = value_hessian;
    value_s_[k] = value_gradient;
    dv1_ += step.dot(joint.gradient);
    dv2_ += step.dot(joint.hessian * step);
    return true;
}

template <bool UseVirtualControl>
bool MsIlqrSolverT<UseVirtualControl>::backwardPass() {
    ++backward_pass_count_;
    const auto& stages = cost_eval_.stages;
    iLQRStateHessian value_hessian = stages[num_steps_].lxx;
    iLQRState value_gradient = stages[num_steps_].lx;
    value_S_[num_steps_] = value_hessian;
    value_s_[num_steps_] = value_gradient;
    dv1_ = 0.0;
    dv2_ = 0.0;
    max_qu_norm_ = 0.0;
    for (std::size_t k = num_steps_; k-- > 0;) {
        const auto& stage = stages[k];
        const iLQRStateJacobian& jac_a = jac_A_[k];
        const iLQRControlJacobian& jac_b = jac_B_[k];
        // 缺陷按右端索引存储。已闭合节点直接复用价值梯度。
        const iLQRState z =
            is_shooting_[k + 1]
                ? value_gradient + value_hessian * defects_[k + 1]
                : value_gradient;
        const iLQRState q_x = stage.lx + jac_a.transpose() * z;
        const iLQRControl q_u = stage.lu + jac_b.transpose() * z;
        iLQRStateHessian q_xx = stage.lxx + UpdateValueHessian(value_hessian,
                                                               jac_a);
        iLQRControlHessian q_uu =
            stage.luu + jac_b.transpose() * value_hessian * jac_b;
        iLQRControlStateHessian q_ux =
            stage.lux + jac_b.transpose() * value_hessian * jac_a;
        q_uu += rho_reg_ * iLQRControlHessian::Identity();
        const auto limits = ControlLimits(config_);
        BoxQpSolver<>::Problem problem;
        problem.hessian = q_uu;
        problem.gradient = q_u;
        problem.lower = -limits - controls_[k];
        problem.upper = limits - controls_[k];
        q_x_[k] = q_x;
        q_u_[k] = q_u;
        q_uu_[k] = q_uu;
        const iLQRControl projected =
            (-q_u).cwiseMax(problem.lower).cwiseMin(problem.upper);
        max_qu_norm_ = std::max(max_qu_norm_, projected.cwiseAbs().maxCoeff());
        if constexpr (UseVirtualControl) {
            auto& policy = defect_policy_[k];
            policy.length = defects_[k + 1].norm();
            policy.cap = policy.length > config_.inner_convergence_defect_tol
                             ? config_.inner_virtual_control_retention * policy.length
                             : 0.0;
            if (policy.cap > 0.0) {
                if (!this->solveJointStep(k, z, q_xx, q_ux, problem,
                                          value_hessian, value_gradient)) {
                    return false;
                }
                continue;
            }
        }
        problem.initial = feedforward_[k];
        if (k + 1 < num_steps_) {
            problem.warm_start = true;
            problem.initial_clamped = clamped_[k + 1];
        } else if (has_clamped_history_) {
            problem.warm_start = true;
            problem.initial_clamped = clamped_[k];
        }
        const BoxQpSolver<>::Result qp_result = qp_.solve(problem);
        if (qp_result.status != BoxQpSolver<>::Status::CONVERGED) {
            return false;
        }
        qp_factorization_count_ += qp_result.factorizations;
        feedforward_[k] = qp_result.x;
        gain_K_[k] = FeedbackGain(qp_result, q_ux);
        clamped_[k] = qp_result.clamped;
        // 无剩余缺陷自由度时按原二维策略回代。
        const auto& gain = gain_K_[k];
        const auto& step = feedforward_[k];
        const iLQRStateHessian next_hessian =
            q_xx + gain.transpose() * q_uu * gain +
            gain.transpose() * q_ux + q_ux.transpose() * gain;
        value_hessian = 0.5 * (next_hessian + next_hessian.transpose());
        value_gradient = q_x + gain.transpose() * q_uu * step +
                         gain.transpose() * q_u + q_ux.transpose() * step;
        value_S_[k] = value_hessian;
        value_s_[k] = value_gradient;
        dv1_ += step.dot(q_u);
        dv2_ += step.dot(q_uu * step);
    }
    has_clamped_history_ = true;
    return true;
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::linearRollout() {
    ++linear_rollout_count_;
    const auto& stages = cost_eval_.stages;
    dx_lin_[0].setZero();
    ec1_ = 0.0;
    ec2_ = 0.0;
    gap_linear_ = 0.0;
    gap_quadratic_ = 0.0;
    const auto limits = ControlLimits(config_);
    // 打靶修正和剩余虚拟控制同时进入全步线性方向。
    for (std::size_t k = 0; k < num_steps_; ++k) {
        du_lin_[k] = feedforward_[k] + gain_K_[k] * dx_lin_[k];
        // 取投影在步长零处的右导数，仅屏蔽边界上的外向分量。
        for (int j = 0; j < ILQR_CONTROL_DIM; ++j) {
            if ((controls_[k](j) >= limits(j) && du_lin_[k](j) > 0.0) ||
                (controls_[k](j) <= -limits(j) && du_lin_[k](j) < 0.0)) {
                du_lin_[k](j) = 0.0;
            }
        }
        dx_lin_[k + 1] =
            jac_A_[k] * dx_lin_[k] + jac_B_[k] * du_lin_[k] + defects_[k + 1];
        if constexpr (UseVirtualControl) {
            const auto& policy = defect_policy_[k];
            const double retained = policy.cap > 0.0
                                        ? policy.retained(1.0, dx_lin_[k])
                                        : 0.0;
            if (policy.cap > 0.0) {
                dx_lin_[k + 1] += policy.axis * retained;
            }
            const double change = retained - policy.length;
            const double weight = config_.inner_virtual_control_weight * step_dt_[k];
            ec1_ += weight * policy.length * change;
            ec2_ += weight * change * change;
            gap_linear_ += 2.0 * policy.length * change;
            gap_quadratic_ += change * change;
        }
        const auto& stage = stages[k];
        ec1_ += stage.lx.dot(dx_lin_[k]) + stage.lu.dot(du_lin_[k]);
        ec2_ +=
            (dx_lin_[k].transpose() * stage.lxx * dx_lin_[k]).value() +
            (2.0 * du_lin_[k].transpose() * stage.lux * dx_lin_[k]).value() +
            (du_lin_[k].transpose() * stage.luu * du_lin_[k]).value();
    }
    const auto& terminal = stages[num_steps_];
    ec1_ += terminal.lx.dot(dx_lin_[num_steps_]);
    ec2_ +=
        (dx_lin_[num_steps_].transpose() * terminal.lxx * dx_lin_[num_steps_])
            .value();
}

template <bool UseVirtualControl>
bool MsIlqrSolverT<UseVirtualControl>::convergenceAllowed() const {
    if constexpr (UseVirtualControl) {
        return defect_norm_ == 0.0;
    }
    double defect_inf = 0.0;
    for (const auto& defect : defects_) {
        defect_inf = std::max(defect_inf, defect.cwiseAbs().maxCoeff());
    }
    return defect_inf <= config_.inner_convergence_defect_tol;
}

template <bool UseVirtualControl>
double MsIlqrSolverT<UseVirtualControl>::nonlinearRollout(double alpha,
                                      const iLQRReference& reference,
                                      const iLQRCostMultiplierState& multipliers,
                                      const iLQRCostInput& cost_input,
                                      double merit_reject_threshold) {
    ++nonlinear_rollout_count_;
    cand_states_[0] = states_[0];
    const auto limits = ControlLimits(config_);
    // 投影物理控制后积分，再加入有界的剩余缺陷。
    for (std::size_t k = 0; k < num_steps_; ++k) {
        // 反馈可能跨出局部活动集，先投影实际控制再积分和评价。
        const iLQRControl trial = controls_[k] + alpha * feedforward_[k] +
                                  gain_K_[k] * (cand_states_[k] - states_[k]);
        if (!trial.allFinite()) {
            return std::numeric_limits<double>::infinity();
        }
        cand_controls_[k] = trial.cwiseMax(-limits).cwiseMin(limits);
        cand_states_[k + 1] =
            dynamics_->step(cand_states_[k], cand_controls_[k], step_dt_[k]) +
            (alpha - 1.0) * defects_[k + 1];
        if constexpr (UseVirtualControl) {
            const auto& policy = defect_policy_[k];
            auto& slack = cand_virtual_controls_[k];
            slack = (alpha - 1.0) * defects_[k + 1];
            if (policy.cap > 0.0) {
                const double retained =
                    policy.retained(alpha, cand_states_[k] - states_[k]);
                const iLQRState extra = policy.axis * retained;
                slack += extra;
                cand_states_[k + 1] += extra;
            }
        }
    }
    if constexpr (UseVirtualControl) {
        cand_defect_norm_ = MsIlqrSolverT::DefectNorm(cand_virtual_controls_);
    } else {
        cand_defect_norm_ = (1.0 - alpha) * defect_norm_;
    }
    // 地图定义域守卫始终生效。
    if (config_.inner_domain_guard_margin > 0.0 &&
        cost_evaluator_->esdfConstraint() != nullptr) {
        const ESDFMap& map = cost_evaluator_->esdfConstraint()->esdfMap();
        const double margin = config_.inner_domain_guard_margin;
        const double min_x = map.getOrigin().x - margin;
        const double min_y = map.getOrigin().y - margin;
        const double max_x =
            map.getOrigin().x +
            static_cast<double>(map.getWidth()) * map.getResolution() + margin;
        const double max_y =
            map.getOrigin().y +
            static_cast<double>(map.getHeight()) * map.getResolution() + margin;
        for (const auto& state : cand_states_) {
            const double x = state(ILQR_IDX_X);
            const double y = state(ILQR_IDX_Y);
            if (!(x >= min_x && x <= max_x && y >= min_y && y <= max_y)) {
                ++domain_guard_rejections_;
                return std::numeric_limits<double>::infinity();
            }
        }
    }
    // 线搜索早停：merit = cost + µ_m·‖d‖，把 merit 接受阈值折算为
    // 代价阈值交给求值层——ESDF 代价恒非负 ⟹ 廉价小计是完整代价的
    // 下界，小计超阈即整段跳过 ESDF（拒绝决策与全量求值逐位一致）
    iLQRCostInput screened_input = cost_input;
    screened_input.screen_cost_threshold =
        merit_reject_threshold - merit_mu_ * cand_defect_norm_;
    cand_eval_ = cost_evaluator_->evaluate(
        reference, cand_states_, cand_controls_, multipliers, screened_input);
    double virtual_cost = 0.0;
    if constexpr (UseVirtualControl) {
        for (std::size_t k = 0; k < num_steps_; ++k) {
            virtual_cost += 0.5 * config_.inner_virtual_control_weight *
                            step_dt_[k] * cand_virtual_controls_[k].squaredNorm();
        }
    }
    cand_cost_ = cand_eval_.total_cost + virtual_cost;
    // 阈值折算可能有舍入差。若下界疑似可接受，补齐避障后重判。
    if (cand_eval_.esdf_screened_out &&
        cand_cost_ + merit_mu_ * cand_defect_norm_ <= merit_reject_threshold) {
        screened_input.screen_cost_threshold =
            std::numeric_limits<double>::infinity();
        cand_eval_ = cost_evaluator_->evaluate(
            reference, cand_states_, cand_controls_, multipliers, screened_input);
        cand_cost_ = cand_eval_.total_cost + virtual_cost;
    }
    return cand_cost_;
}

template <bool UseVirtualControl>
bool MsIlqrSolverT<UseVirtualControl>::lineSearch(
    const iLQRReference& reference, const iLQRCostMultiplierState& multipliers,
    const iLQRCostInput& cost_input, double merit_prev, double* accepted_alpha,
    double* accepted_cost) {
    double alpha = 1.0;
    for (int trial = 0; trial < config_.inner_max_backtracks; ++trial) {
        double expected = this->expectedChange(alpha) -
                          alpha * merit_mu_ * defect_norm_;
        if constexpr (UseVirtualControl) {
            // 方向固定时缺陷范数平方对步长为二次式。
            const double norm_sq = defect_norm_ * defect_norm_ +
                alpha * (gap_linear_ + alpha * gap_quadratic_);
            expected = this->expectedChange(alpha) +
                       merit_mu_ * (std::sqrt(std::max(0.0, norm_sq)) - defect_norm_);
        }
        // 活动集切换后预测可能为正，不能据此放行实际变差的步长。
        const double threshold = merit_prev +
            config_.inner_armijo_gamma * std::min(expected, 0.0);
        const double cost = this->nonlinearRollout(
            alpha, reference, multipliers, cost_input, threshold);
        const double merit = cost + merit_mu_ * cand_defect_norm_;
        if (std::isfinite(merit) && merit <= threshold &&
            (expected <= 0.0 || merit < merit_prev)) {
            *accepted_alpha = alpha;
            *accepted_cost = cost;
            return true;
        }
        alpha *= config_.inner_backtrack_beta;
    }
    return false;
}

template <bool UseVirtualControl>
bool MsIlqrSolverT<UseVirtualControl>::tryReuseGains(
    const iLQRReference& reference, const iLQRCostMultiplierState& multipliers,
    const iLQRCostInput& cost_input) {
    if (config_.inner_gain_reuse_reject_limit > 0 &&
        gain_reuse_consecutive_rejections_ >=
            config_.inner_gain_reuse_reject_limit) {
        return false;
    }
    if (UseVirtualControl && defect_norm_ != 0.0) {
        return false;
    }
    ++gain_reuse_attempts_;
    // 复用旧预测只试全步，失败后恢复常规回推。
    const double expected = this->expectedChange(1.0) - merit_mu_ * defect_norm_;
    if (expected < 0.0) {
        const double threshold = total_cost_ + merit_mu_ * defect_norm_ +
                                 config_.inner_armijo_gamma * expected;
        const double cost = this->nonlinearRollout(
            1.0, reference, multipliers, cost_input, threshold);
        // 联合分支只复用已闭合轨迹上的策略。
        if (std::isfinite(cost) && cost <= threshold) {
            ++gain_reuse_accepted_;
            gain_reuse_consecutive_rejections_ = 0;
            return true;
        }
    }
    ++gain_reuse_rejected_;
    ++gain_reuse_consecutive_rejections_;
    return false;
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::acceptCandidate(double alpha) {
    for (std::size_t i = 0; i <= num_steps_; ++i) {
        states_[i] = cand_states_[i];
        if constexpr (UseVirtualControl) {
            if (i != 0) {
                defects_[i] = -cand_virtual_controls_[i - 1];
                is_shooting_[i] = !defects_[i].isZero(0.0);
            }
        } else {
            defects_[i] *= (1.0 - alpha);
        }
    }
    for (std::size_t k = 0; k < num_steps_; ++k) {
        controls_[k] = cand_controls_[k];
    }
    if constexpr (UseVirtualControl) {
        if (cand_defect_norm_ == 0.0) {
            virtual_controls_.clear();
        } else {
            virtual_controls_ = cand_virtual_controls_;
        }
    }
    defect_norm_ = MsIlqrSolverT::DefectNorm(defects_);
    // 候选代价求值结果直接移入名义缓存，本轮无需重复全轨迹求值
    cost_eval_ = std::move(cand_eval_);
    total_cost_ = cand_cost_;
}

template <bool UseVirtualControl>
bool MsIlqrSolverT<UseVirtualControl>::increaseReg() {
    if (rho_reg_ >= config_.inner_reg_max) {
        return false;
    }
    rho_reg_ = std::min(rho_reg_ * config_.inner_reg_increase, config_.inner_reg_max);
    return true;
}

template <bool UseVirtualControl>
void MsIlqrSolverT<UseVirtualControl>::decreaseReg() {
    rho_reg_ = std::max(rho_reg_ * config_.inner_reg_decrease, config_.inner_reg_min);
}

template <bool UseVirtualControl>
double MsIlqrSolverT<UseVirtualControl>::DefectNorm(const iLQRAlignedVec<iLQRState>& defects) {
    double squared = 0.0;
    for (const auto& defect : defects) {
        squared += defect.squaredNorm();
    }
    return std::sqrt(squared);
}

template <bool UseVirtualControl>
iLQRAlignedVec<iLQRState> MsIlqrSolverT<UseVirtualControl>::computeVirtualControls(
    const iLQRReference& reference,
    const iLQRAlignedVec<iLQRState>& initial_states,
    const iLQRAlignedVec<iLQRControl>& initial_controls) const {
    const std::size_t num_steps = initial_controls.size();
    iLQRAlignedVec<iLQRState> w;
    w.reserve(num_steps);
    for (std::size_t k = 0; k < num_steps; ++k) {
        const iLQRState integral =
            dynamics_->step(initial_states[k], initial_controls[k],
                            reference.stepDt(k));
        w.push_back(initial_states[k + 1] - integral);
        double& heading = w.back()(ILQR_IDX_THETA);
        heading = WrapAngle(heading);
    }
    return w;
}

template class MsIlqrSolverT<false>;
template class MsIlqrSolverT<true>;
}  // namespace apa_post_processor
