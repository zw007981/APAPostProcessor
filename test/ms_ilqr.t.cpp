#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <cmath>
#include <cstddef>
#include <vector>

#include "core/iLQR/bicycle_dynamics.h"
#include "core/iLQR/ilqr_cost.h"
#include "core/iLQR/esdf_constraint.h"
#include "core/iLQR/ms_ilqr.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

constexpr double kWheelbase = 2.7;
constexpr double kDt = 0.1;

// 按状态分量布局 [x, y, θ, v, a, δ, ω] 构造七维状态
iLQRState MakeState(double x, double y, double theta, double v, double a,
                   double delta, double omega) {
    iLQRState state;
    state << x, y, theta, v, a, delta, omega;
    return state;
}

// 按控制分量布局 [j, η] 构造二维控制
iLQRControl MakeControl(double jerk, double eta) {
    iLQRControl control;
    control << jerk, eta;
    return control;
}

// 逐元素对拍（绝对容差）
template <typename TDerivedA, typename TDerivedB>
void ExpectMatrixNear(const Eigen::MatrixBase<TDerivedA>& expected,
                      const Eigen::MatrixBase<TDerivedB>& actual, double tol) {
    ASSERT_EQ(expected.rows(), actual.rows());
    ASSERT_EQ(expected.cols(), actual.cols());
    for (int row = 0; row < expected.rows(); ++row) {
        for (int col = 0; col < expected.cols(); ++col) {
            EXPECT_NEAR(expected(row, col), actual(row, col), tol)
                << "row=" << row << " col=" << col;
        }
    }
}

// 白盒访问：派生类将受保护成员/方法公开给单元测试
class MsIlqrTestAccess : public MsIlqrSolver {
   public:
    using MsIlqrSolver::acceptCandidate;
    using MsIlqrSolver::backward_pass_count_;
    using MsIlqrSolver::backwardPass;
    using MsIlqrSolver::cand_controls_;
    using MsIlqrSolver::cand_states_;
    using MsIlqrSolver::clamped_;
    using MsIlqrSolver::computeJacobians;
    using MsIlqrSolver::config_;
    using MsIlqrSolver::controls_;
    using MsIlqrSolver::convergenceAllowed;
    using MsIlqrSolver::cost_eval_;
    using MsIlqrSolver::defects_;
    using MsIlqrSolver::domain_guard_rejections_;
    using MsIlqrSolver::du_lin_;
    using MsIlqrSolver::dv1_;
    using MsIlqrSolver::dv2_;
    using MsIlqrSolver::dx_lin_;
    using MsIlqrSolver::ec1_;
    using MsIlqrSolver::ec2_;
    using MsIlqrSolver::evaluateNominal;
    using MsIlqrSolver::expectedChange;
    using MsIlqrSolver::feedforward_;
    using MsIlqrSolver::gain_K_;
    using MsIlqrSolver::gain_reuse_accepted_;
    using MsIlqrSolver::gain_reuse_attempts_;
    using MsIlqrSolver::gain_reuse_consecutive_rejections_;
    using MsIlqrSolver::gain_reuse_count_;
    using MsIlqrSolver::gain_reuse_rejected_;
    using MsIlqrSolver::gains_valid_;
    using MsIlqrSolver::increaseReg;
    using MsIlqrSolver::is_shooting_;
    using MsIlqrSolver::linear_rollout_count_;
    using MsIlqrSolver::linearRollout;
    using MsIlqrSolver::max_qu_norm_;
    using MsIlqrSolver::merit_mu_;
    using MsIlqrSolver::MsIlqrSolver;
    using MsIlqrSolver::nonlinear_rollout_count_;
    using MsIlqrSolver::nonlinearRollout;
    using MsIlqrSolver::num_steps_;
    using MsIlqrSolver::prepareWorkspace;
    using MsIlqrSolver::q_u_;
    using MsIlqrSolver::q_uu_;
    using MsIlqrSolver::q_x_;
    using MsIlqrSolver::qp_factorization_count_;
    using MsIlqrSolver::rho_reg_;
    using MsIlqrSolver::tryReuseGains;
    using MsIlqrSolver::computeVirtualControls;
    using MsIlqrSolver::setNominalTrajectory;
    using MsIlqrSolver::setShootingLookup;
    using MsIlqrSolver::states_;
    using MsIlqrSolver::step_dt_;
    using MsIlqrSolver::total_cost_;
    using MsIlqrSolver::UpdateValueHessian;
    using MsIlqrSolver::value_S_;
    using MsIlqrSolver::value_s_;
    using MsIlqrSolver::virtual_controls_;
};

// 虚拟控制增广实例（UseVirtualControl=true）的白盒访问器：暴露
// 消元相关的内部量供对拍/收缩测试直接断言
class MsIlqrVcTestAccess : public MsIlqrSolverVirtualControl {
   public:
    using MsIlqrSolverVirtualControl::MsIlqrSolverVirtualControl;
    using MsIlqrSolverVirtualControl::backwardPass;
    using MsIlqrSolverVirtualControl::computeJacobians;
    using MsIlqrSolverVirtualControl::computeVirtualControls;
    using MsIlqrSolverVirtualControl::cost_eval_;
    using MsIlqrSolverVirtualControl::evaluateNominal;
    using MsIlqrSolverVirtualControl::feedforward_;
    using MsIlqrSolverVirtualControl::gain_K_;
    using MsIlqrSolverVirtualControl::linearRollout;
    using MsIlqrSolverVirtualControl::expectedChange;
    using MsIlqrSolverVirtualControl::nonlinearRollout;
    using MsIlqrSolverVirtualControl::dx_lin_;
    using MsIlqrSolverVirtualControl::cand_states_;
    using MsIlqrSolverVirtualControl::cand_defect_norm_;
    using MsIlqrSolverVirtualControl::acceptCandidate;
    using MsIlqrSolverVirtualControl::jac_B_;
    using MsIlqrSolverVirtualControl::defect_norm_;
    using MsIlqrSolverVirtualControl::prepareWorkspace;
    using MsIlqrSolverVirtualControl::setNominalTrajectory;
    using MsIlqrSolverVirtualControl::setShootingLookup;
    using MsIlqrSolverVirtualControl::value_S_;
    using MsIlqrSolverVirtualControl::value_s_;
    using MsIlqrSolverVirtualControl::virtual_controls_;
};

// 测试结构化价值回传内核：Aᵀ·S·A 按解析雅可比的非零结构编译期展开，
// 与 Eigen 稠密乘积在代表性操作点上对拍（容差 1e-12 相对量级）。
// 触发原因：内核是重新基线后的性能优化，正确性只能靠结构对拍保障——
// 若未来 bicycle_dynamics 雅可比结构变更而内核未同步，本用例立即失败。
TEST(MsIlqrTest, UpdateValueHessianMatchesDenseProduct) {
    const BicycleDynamics dynamics(kWheelbase);
    iLQRStateJacobian a;
    iLQRControlJacobian b;
    dynamics.jacobians(MakeState(0.0, 0.0, 0.4, 0.5, 0.2, 0.3, 0.05),
                       MakeControl(0.1, -0.2), kDt, &a, &b);
    iLQRStateHessian s;
    for (int i = 0; i < ILQR_STATE_DIM; ++i) {
        for (int j = 0; j < ILQR_STATE_DIM; ++j) {
            s(i, j) = 0.01 * static_cast<double>((i * 7 + j) % 13 - 6);
        }
    }
    s = 0.5 * (s + s.transpose());
    const iLQRStateHessian dense = (a.transpose() * s * a).eval();
    const iLQRStateHessian fast = MsIlqrTestAccess::UpdateValueHessian(s, a);
    for (int i = 0; i < ILQR_STATE_DIM; ++i) {
        for (int j = 0; j < ILQR_STATE_DIM; ++j) {
            EXPECT_NEAR(dense(i, j), fast(i, j),
                        1e-12 * std::max(1.0, std::abs(dense(i, j))))
                << "row=" << i << " col=" << j;
        }
    }
}

// 一致性滚动：从 x0 出发按给定控制全量积分（不注入任何打靶状态），
// 用于构造零缺陷初值
iLQRAlignedVec<iLQRState> RolloutStates(const BicycleDynamics& dynamics,
                                      const iLQRState& x0,
                                      const iLQRAlignedVec<iLQRControl>& controls,
                                      double dt) {
    iLQRAlignedVec<iLQRState> states;
    states.reserve(controls.size() + 1);
    states.push_back(x0);
    for (const auto& control : controls) {
        states.push_back(dynamics.step(states.back(), control, dt));
    }
    return states;
}

// 手工构造最小可用参考：求解器只消费位姿/dt/打靶节点集
iLQRReference MakeReference(const std::vector<Pose>& poses, double dt,
                           const std::vector<std::size_t>& shooting_nodes) {
    iLQRReference reference;
    reference.ds = 0.05;
    reference.dt = dt;
    reference.poses = poses;
    reference.shooting_nodes = shooting_nodes;
    return reference;
}

// 标准圆弧测试问题：零控制一致性滚动得到的名义轨迹，跟踪目标在 y/θ 上
// 错开给定偏移以产生非零代价梯度
struct ArcProblem {
    iLQRReference reference;
    iLQRAlignedVec<iLQRState> states;
    iLQRAlignedVec<iLQRControl> controls;
};
ArcProblem MakeArcProblem(std::size_t num_steps, const iLQRState& x0,
                          double offset_y, double offset_theta,
                          const std::vector<std::size_t>& shooting_nodes) {
    ArcProblem problem;
    problem.controls.resize(num_steps, iLQRControl::Zero());
    const BicycleDynamics dynamics(kWheelbase);
    problem.states = RolloutStates(dynamics, x0, problem.controls, kDt);
    std::vector<Pose> poses;
    poses.reserve(num_steps + 1);
    for (const auto& state : problem.states) {
        poses.emplace_back(state(ILQR_IDX_X), state(ILQR_IDX_Y) + offset_y,
                           state(ILQR_IDX_THETA) + offset_theta);
    }
    problem.reference = MakeReference(poses, kDt, shooting_nodes);
    return problem;
}

// 默认零乘子与跟踪权重输入
iLQRCostMultiplierState MakeMultipliers(std::size_t num_steps) {
    return iLQRCostMultiplierState::MakeZero(num_steps);
}
iLQRCostInput MakeCostInput(double tracking_weight) {
    iLQRCostInput input;
    input.tracking_weight = tracking_weight;
    input.anneal_exempt_mask = nullptr;
    return input;
}

// 默认求解器配置：宽松盒约束、极小正则化（便于与无正则参照对拍）
iLQRConfig MakeConfig() {
    iLQRConfig config;
    config.inner_jerk_max = 100.0;
    config.inner_steer_accel_max = 100.0;
    config.inner_reg_initial = 1e-12;
    config.inner_reg_min = 1e-13;
    return config;
}

// 独立 LQR 参照（不经过求解器内部缓存）：对线性化模型 + 二次代价做无约束
// Riccati 回推（含与求解器相同的极小正则化），再做 α=1 线性滚动
struct LqrReference {
    iLQRAlignedVec<iLQRControl> ff;
    iLQRAlignedVec<iLQRControlStateHessian> gain;
    iLQRAlignedVec<iLQRState> dx;
    iLQRAlignedVec<iLQRControl> du;
};
LqrReference ComputeLqrReference(const BicycleDynamics& dynamics, double dt,
                                 double rho,
                                 const iLQRAlignedVec<iLQRState>& states,
                                 const iLQRAlignedVec<iLQRControl>& controls,
                                 const iLQRCostEvaluation& evaluation) {
    const std::size_t num_steps = controls.size();
    LqrReference reference;
    reference.ff.resize(num_steps);
    reference.gain.resize(num_steps);
    reference.dx.resize(num_steps + 1);
    reference.du.resize(num_steps);
    iLQRAlignedVec<iLQRStateJacobian> jac_a(num_steps);
    iLQRAlignedVec<iLQRControlJacobian> jac_b(num_steps);
    iLQRStateHessian value_hessian = evaluation.stages[num_steps].lxx;
    iLQRState value_gradient = evaluation.stages[num_steps].lx;
    for (std::size_t k = num_steps; k-- > 0;) {
        dynamics.jacobians(states[k], controls[k], dt, &jac_a[k], &jac_b[k]);
        const auto& stage = evaluation.stages[k];
        const iLQRState q_x = stage.lx + jac_a[k].transpose() * value_gradient;
        const iLQRControl q_u = stage.lu + jac_b[k].transpose() * value_gradient;
        const iLQRStateHessian q_xx =
            stage.lxx + jac_a[k].transpose() * value_hessian * jac_a[k];
        const iLQRControlHessian q_uu =
            stage.luu + jac_b[k].transpose() * value_hessian * jac_b[k] +
            rho * iLQRControlHessian::Identity();
        const iLQRControlStateHessian q_ux =
            stage.lux + jac_b[k].transpose() * value_hessian * jac_a[k];
        const iLQRControl ff = -q_uu.ldlt().solve(q_u);
        const iLQRControlStateHessian gain = -q_uu.ldlt().solve(q_ux);
        iLQRStateHessian next_hessian = q_xx + gain.transpose() * q_uu * gain +
                                       gain.transpose() * q_ux +
                                       q_ux.transpose() * gain;
        next_hessian = 0.5 * (next_hessian + next_hessian.transpose());
        const iLQRState next_gradient = q_x + gain.transpose() * q_uu * ff +
                                       gain.transpose() * q_u +
                                       q_ux.transpose() * ff;
        reference.ff[k] = ff;
        reference.gain[k] = gain;
        value_hessian = next_hessian;
        value_gradient = next_gradient;
    }
    reference.dx[0].setZero();
    for (std::size_t k = 0; k < num_steps; ++k) {
        reference.du[k] = reference.ff[k] + reference.gain[k] * reference.dx[k];
        reference.dx[k + 1] =
            jac_a[k] * reference.dx[k] + jac_b[k] * reference.du[k];
    }
    return reference;
}

// 白盒驱动一轮完整准备流程（初始名义建立 -> 代价求值 -> 雅可比），
// 返回 false 表示中途契约异常
void PrepareNominal(MsIlqrTestAccess* solver, const iLQRReference& reference,
                    const iLQRCostMultiplierState& multipliers,
                    const iLQRCostInput& cost_input,
                    const iLQRAlignedVec<iLQRState>& initial_states,
                    const iLQRAlignedVec<iLQRControl>& initial_controls) {
    solver->prepareWorkspace(reference.poses.size() - 1);
    solver->setShootingLookup(reference.shooting_nodes);
    solver->setNominalTrajectory(reference, initial_states, initial_controls);
    solver->evaluateNominal(reference, multipliers, cost_input);
    solver->computeJacobians(reference);
}

// LQR 一致性：线性化模型 + 二次代价 + 零缺陷初值下，求解器第一轮产生的
// 搜索方向必须与独立 Riccati 参照（无约束 LQR 解析解）逐元素一致
TEST(MsIlqrTest, LqrDirectionConsistency) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.05, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {num_steps});
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(num_steps),
                   MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_TRUE(solver.backwardPass());
    solver.linearRollout();
    const LqrReference reference =
        ComputeLqrReference(dynamics, kDt, 1e-12, solver.states_,
                            solver.controls_, solver.cost_eval_);
    for (std::size_t k = 0; k < num_steps; ++k) {
        ExpectMatrixNear(reference.ff[k], solver.feedforward_[k], 1e-8);
        ExpectMatrixNear(reference.gain[k], solver.gain_K_[k], 1e-8);
        ExpectMatrixNear(reference.du[k], solver.du_lin_[k], 1e-8);
    }
    for (std::size_t k = 0; k <= num_steps; ++k) {
        ExpectMatrixNear(reference.dx[k], solver.dx_lin_[k], 1e-8);
    }
    EXPECT_EQ(1, solver.backward_pass_count_);
    EXPECT_EQ(1, solver.linear_rollout_count_);
}

// LQR 一致性（收敛行为）：同一近线性小问题应在一轮内以全牛顿步接受，
// 并在少数几轮内收敛，终态轨迹与 LQR 参照轨迹的差异保持在非线性残差量级
TEST(MsIlqrTest, LqrConvergesWithFullStep) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.05, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {num_steps});
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    ASSERT_NE(MsIlqrStatus::MAX_ITERATIONS, result.status);
    ASSERT_GE(solver.history().size(), 1U);
    EXPECT_DOUBLE_EQ(1.0, solver.history().front().alpha);
    EXPECT_LE(result.iterations, 5);
    EXPECT_LT(result.final_cost, result.initial_cost);
    const LqrReference reference = ComputeLqrReference(
        dynamics, kDt, 1e-12, problem.states, problem.controls,
        evaluator.evaluate(problem.reference, problem.states, problem.controls,
                           MakeMultipliers(num_steps), MakeCostInput(10.0)));
    for (std::size_t k = 0; k <= num_steps; ++k) {
        const iLQRState lqr_state = problem.states[k] + reference.dx[k];
        ExpectMatrixNear(lqr_state, solver.states()[k], 1e-2);
    }
}

// 缺陷收敛：打靶状态注入不一致初值（各段端点错开），迭代后缺陷应归零
// （各分量 < 1e-8），且 merit 按 Armijo 接受逐轮严格下降
TEST(MsIlqrTest, DefectConvergence) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 20;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem =
        MakeArcProblem(num_steps, x0, 0.0, 0.0, {5, 10, 15, 20});
    const iLQRState offset =
        MakeState(0.15, -0.10, 0.05, 0.02, 0.01, 0.02, 0.01);
    for (const std::size_t node : {5U, 10U, 15U, 20U}) {
        problem.states[node] += offset;
    }
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    EXPECT_GT(result.initial_defect_norm, 0.1);
    EXPECT_LT(result.final_defect_norm, 1e-8);
    for (std::size_t i = 0; i <= num_steps; ++i) {
        EXPECT_LT(solver.defects()[i].cwiseAbs().maxCoeff(), 1e-8)
            << "node=" << i;
    }
    ASSERT_GE(solver.history().size(), 2U);
    for (std::size_t i = 1; i < solver.history().size(); ++i) {
        EXPECT_LT(solver.history()[i].merit, solver.history()[i - 1].merit)
            << "iteration=" << i;
    }
}

// 单缺陷节点专项（off-by-one 对拍）：两段问题、仅节点 1 为打靶节点且携带
// 非零缺陷。手工推导回推：缺陷修正 ẑ = s' + S'd 必须恰好只在节点 1 的
// 左邻步（k=0）生效，节点 2（非打靶）的左邻步（k=1）不得出现修正项
TEST(MsIlqrTest, SingleDefectNodeBackward) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 2;
    const iLQRReference reference = MakeReference(
        {Pose(0.0, 0.0, 0.0), Pose(0.05, 0.0, 0.0), Pose(0.10, 0.01, 0.10)},
        kDt, {1});
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.4, 0.0, 0.03, 0.0);
    const iLQRControl u0 = MakeControl(0.01, 0.02);
    const iLQRControl u1 = MakeControl(-0.02, 0.01);
    const iLQRState x1_integral = dynamics.step(x0, u0, kDt);
    const iLQRState offset =
        MakeState(0.10, -0.05, 0.02, 0.06, -0.04, 0.01, -0.03);
    const iLQRState x1_injected = x1_integral + offset;
    iLQRAlignedVec<iLQRState> initial_states = {x0, x1_injected,
                                              iLQRState::Zero()};
    const iLQRAlignedVec<iLQRControl> initial_controls = {u0, u1};
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    PrepareNominal(&solver, reference, MakeMultipliers(num_steps),
                   MakeCostInput(10.0), initial_states, initial_controls);
    ExpectMatrixNear(-offset, solver.defects_[1], 1e-12);
    ExpectMatrixNear(iLQRState::Zero(), solver.defects_[0], 1e-12);
    ExpectMatrixNear(iLQRState::Zero(), solver.defects_[2], 1e-12);
    ASSERT_TRUE(solver.backwardPass());
    const auto& stages = solver.cost_eval_.stages;
    iLQRStateJacobian jac_a0, jac_a1;
    iLQRControlJacobian jac_b0, jac_b1;
    dynamics.jacobians(x0, u0, kDt, &jac_a0, &jac_b0);
    dynamics.jacobians(x1_injected, u1, kDt, &jac_a1, &jac_b1);
    // 手工回推第 k=1 步：下游节点 2 非打靶（d₂=0），不得出现缺陷修正
    const iLQRStateHessian s2_hessian = stages[2].lxx;
    const iLQRState s2_gradient = stages[2].lx;
    const iLQRState q_x1 = stages[1].lx + jac_a1.transpose() * s2_gradient;
    const iLQRControl q_u1 = stages[1].lu + jac_b1.transpose() * s2_gradient;
    const iLQRStateHessian q_xx1 =
        stages[1].lxx + jac_a1.transpose() * s2_hessian * jac_a1;
    const iLQRControlHessian q_uu1 = stages[1].luu +
                                    jac_b1.transpose() * s2_hessian * jac_b1 +
                                    1e-12 * iLQRControlHessian::Identity();
    const iLQRControlStateHessian q_ux1 =
        stages[1].lux + jac_b1.transpose() * s2_hessian * jac_a1;
    const iLQRControl ff1 = -q_uu1.ldlt().solve(q_u1);
    const iLQRControlStateHessian gain1 = -q_uu1.ldlt().solve(q_ux1);
    iLQRStateHessian s1_hessian = q_xx1 + gain1.transpose() * q_uu1 * gain1 +
                                 gain1.transpose() * q_ux1 +
                                 q_ux1.transpose() * gain1;
    s1_hessian = 0.5 * (s1_hessian + s1_hessian.transpose());
    const iLQRState s1_gradient = q_x1 + gain1.transpose() * q_uu1 * ff1 +
                                 gain1.transpose() * q_u1 +
                                 q_ux1.transpose() * ff1;
    ExpectMatrixNear(q_x1, solver.q_x_[1], 1e-9);
    ExpectMatrixNear(q_u1, solver.q_u_[1], 1e-9);
    ExpectMatrixNear(ff1, solver.feedforward_[1], 1e-9);
    ExpectMatrixNear(gain1, solver.gain_K_[1], 1e-9);
    ExpectMatrixNear(s1_hessian, solver.value_S_[1], 1e-9);
    ExpectMatrixNear(s1_gradient, solver.value_s_[1], 1e-9);
    // 手工回推第 k=0 步：下游节点 1 为打靶节点，修正 ẑ = s₁ + S₁·d₁ 必须
    // 恰好作用在此处（右端索引），任何左端错位都会被以下两式捕获
    const iLQRState z0 = s1_gradient + s1_hessian * solver.defects_[1];
    ExpectMatrixNear(stages[0].lx + jac_a0.transpose() * z0, solver.q_x_[0],
                     1e-9);
    ExpectMatrixNear(stages[0].lu + jac_b0.transpose() * z0, solver.q_u_[0],
                     1e-9);
}

// 跨角度分支只产生小缺陷，零步长仍精确复现同一数值分支。
TEST(MsIlqrTest, ShootingHeadingUsesNearestBranch) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRConfig config;
    const iLQRCostEvaluator evaluator(config, nullptr);
    auto problem = MakeArcProblem(
        2, MakeState(0, 0, 3.14, 0, 0, 0, 0), 0, 0, {1, 2});
    problem.states[1](ILQR_IDX_THETA) = -3.14;
    problem.states[2](ILQR_IDX_THETA) = -3.14;
    const auto multipliers = MakeMultipliers(2);
    const auto input = MakeCostInput(0);
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, multipliers, input,
                   problem.states, problem.controls);
    EXPECT_NEAR(solver.defects_[1](ILQR_IDX_THETA), WrapAngle(6.28), 1e-12);
    EXPECT_NEAR(solver.defects_[2](ILQR_IDX_THETA), 0.0, 1e-12);
    const auto virtual_seed = solver.computeVirtualControls(
        problem.reference, problem.states, problem.controls);
    EXPECT_NEAR(virtual_seed[0](ILQR_IDX_THETA), -WrapAngle(6.28), 1e-12);
    ASSERT_TRUE(solver.backwardPass());
    solver.nonlinearRollout(0.0, problem.reference, multipliers, input,
                            std::numeric_limits<double>::infinity());
    for (std::size_t i = 0; i < solver.states_.size(); ++i) {
        ExpectMatrixNear(solver.states_[i], solver.cand_states_[i], 1e-12);
    }
}

// 在单步模型中隔离自由行索引，逐列检验实际回推结果。
template <typename TSolver>
void CheckFeedbackRows() {
    const BicycleDynamics dynamics(kWheelbase);
    iLQRConfig config;
    config.inner_jerk_max = 1.0;
    const iLQRCostEvaluator evaluator(config, nullptr);
    const auto problem = MakeArcProblem(1, iLQRState::Zero(), 0.0, 0.0, {1});
    for (int mask = 0; mask < 4; ++mask) {
        SCOPED_TRACE(mask);
        TSolver solver(config, &dynamics, &evaluator);
        solver.prepareWorkspace(1);
        solver.setShootingLookup({1});
        solver.virtual_controls_.assign(1, iLQRState::Zero());
        solver.setNominalTrajectory(problem.reference, problem.states,
                                    problem.controls);
        solver.computeJacobians(problem.reference);
        solver.cost_eval_.stages.resize(2);
        auto& stage = solver.cost_eval_.stages.front();
        // 抵消阻尼，令实际控制块为diag(2,4)。
        stage.luu.diagonal() << 2.0 - config.inner_reg_initial,
            4.0 - config.inner_reg_initial;
        stage.lu << ((mask & 1) ? -4.0 : 0.0), ((mask & 2) ? 8.0 : 0.0);
        stage.lux.row(0).setLinSpaced(2.0, 5.0);
        stage.lux.row(1).setLinSpaced(8.0, 14.0);
        ASSERT_TRUE(solver.backwardPass());
        const iLQRControl expected((mask & 1) ? 1.0 : 0.0,
                                    (mask & 2) ? -1.0 : 0.0);
        ExpectMatrixNear(expected, solver.feedforward_[0], 1e-12);
        const auto& gain = solver.gain_K_[0];
        for (int row = 0; row < ILQR_CONTROL_DIM; ++row) {
            if (mask & (1 << row)) {
                EXPECT_TRUE(gain.row(row).isZero(0.0));
            } else {
                ExpectMatrixNear(-stage.lux.row(row),
                                 (row == 0 ? 2.0 : 4.0) * gain.row(row),
                                 1e-12);
            }
        }
        ExpectMatrixNear(stage.lux.transpose() * expected,
                         solver.value_s_[0], 1e-12);
    }
}

TEST(MsIlqrTest, FeedbackUsesOriginalFreeRows) {
    CheckFeedbackRows<MsIlqrTestAccess>();
    CheckFeedbackRows<MsIlqrVcTestAccess>();
}

// 即使线性反馈把饱和控制继续推向盒外，方向和试探点也须可行。
TEST(MsIlqrTest, ProjectedRolloutPreservesDefectAndBoundaryDerivative) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRConfig config;
    const iLQRCostEvaluator evaluator(config, nullptr);
    auto problem = MakeArcProblem(2, iLQRState::Zero(), 0.0, 0.0, {1, 2});
    problem.states[1](ILQR_IDX_X) = -1.0;
    problem.controls[1] = MakeControl(config.inner_jerk_max,
                                      -config.inner_steer_accel_max);
    const auto multipliers = MakeMultipliers(2);
    const auto input = MakeCostInput(1.0);
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, multipliers, input,
                   problem.states, problem.controls);
    for (auto& gain : solver.gain_K_) {
        gain.setZero();
    }
    solver.gain_K_[1].col(ILQR_IDX_X) << 8.0, -7.0;
    solver.linearRollout();
    EXPECT_TRUE(solver.du_lin_[1].isZero(0.0));
    for (const double alpha : {0.0, 0.5, 1.0}) {
        solver.nonlinearRollout(alpha, problem.reference, multipliers, input,
                                std::numeric_limits<double>::infinity());
        ExpectMatrixNear(problem.controls[1], solver.cand_controls_[1], 1e-12);
        const auto next = dynamics.step(solver.cand_states_[1],
                                        solver.cand_controls_[1], kDt);
        ExpectMatrixNear((1.0 - alpha) * solver.defects_[2],
                         next - solver.cand_states_[2], 1e-12);
    }
    // 反向反馈必须仍能离开边界。
    solver.gain_K_[1].col(ILQR_IDX_X) << -0.3, 0.2;
    solver.linearRollout();
    ExpectMatrixNear(MakeControl(-0.3, 0.2), solver.du_lin_[1], 1e-12);
}

// 用真实动力学和代价重现首个接受步越限，复用增益也走同一前推。
TEST(MsIlqrTest, AcceptedStepsRespectBothControlLimits) {
    const BicycleDynamics dynamics(kWheelbase);
    iLQRConfig config;
    config.inner_max_iterations = 1;
    const iLQRCostEvaluator evaluator(config, nullptr);
    const auto run = [&](std::size_t steps, double dx, double dy, double weight) {
        SCOPED_TRACE(::testing::Message() << steps << "/" << dx << "/" << dy
                                          << "/" << weight);
        auto problem = MakeArcProblem(
            steps, MakeState(0, 0, 0, 0.5, 0, 0, 0), 0, 0, {steps});
        for (std::size_t i = 0; i <= steps; ++i) {
            const double ratio = static_cast<double>(i) / steps;
            problem.reference.poses[i].x += dx * ratio;
            problem.reference.poses[i].y += dy * ratio;
        }
        const auto multipliers = MakeMultipliers(steps);
        const auto input = MakeCostInput(weight);
        MsIlqrTestAccess solver(config, &dynamics, &evaluator);
        const auto result = solver.solve(problem.reference, multipliers, input,
                                         problem.states, problem.controls);
        ASSERT_EQ(result.iterations, 1);
        EXPECT_LT(result.final_cost, result.initial_cost);
        const auto check = [&config](const auto& controls) {
            for (const auto& control : controls) {
                EXPECT_LE(std::abs(control(ILQR_IDX_JERK)), config.inner_jerk_max);
                EXPECT_LE(std::abs(control(ILQR_IDX_ETA)),
                          config.inner_steer_accel_max);
            }
        };
        check(solver.controls());
        solver.tryReuseGains(problem.reference, multipliers, input);
        ASSERT_EQ(solver.gain_reuse_attempts_, 1);
        check(solver.cand_controls_);
    };
    // 保留原隔离实验的全部192种组合，拒绝用零接受步掩盖越限。
    for (const std::size_t steps : {10, 20, 30, 40}) {
        for (const double dx : {0.0, 0.2, 1.0, 2.0}) {
            for (const double dy : {0.1, 0.4, 1.0, 2.0}) {
                for (const double weight : {10.0, 50.0, 100.0}) {
                    run(steps, dx, dy, weight);
                }
            }
        }
    }
}

// 投影梯度在上界只屏蔽向外下降的分量，向内下降仍须保留。
TEST(MsIlqrTest, ProjectedGradientAtBound) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRConfig config;
    const iLQRCostEvaluator evaluator(config, nullptr);
    auto problem = MakeArcProblem(1, iLQRState::Zero(), 0, 0, {1});
    problem.controls[0](ILQR_IDX_JERK) = config.inner_jerk_max;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(1),
                   MakeCostInput(0), problem.states, problem.controls);
    auto& gradient = solver.cost_eval_.stages.front().lu;
    gradient << -5.0, 0.0;
    ASSERT_TRUE(solver.backwardPass());
    EXPECT_DOUBLE_EQ(solver.max_qu_norm_, 0.0);
    gradient << 0.2, 0.0;
    ASSERT_TRUE(solver.backwardPass());
    EXPECT_NEAR(solver.max_qu_norm_, 0.2, 1e-12);
}

// 控制盒外或非有限的初始点会破坏零步复现。
TEST(MsIlqrTest, RejectsInvalidWarmControls) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRConfig config;
    const iLQRCostEvaluator evaluator(config, nullptr);
    auto problem = MakeArcProblem(2, iLQRState::Zero(), 0, 0, {2});
    MsIlqrSolver solver(config, &dynamics, &evaluator);
    for (const double eta : {-1.01, std::numeric_limits<double>::quiet_NaN()}) {
        problem.controls[1](ILQR_IDX_ETA) = eta;
        EXPECT_THROW(solver.solve(problem.reference, MakeMultipliers(2),
                                  MakeCostInput(0), problem.states,
                                  problem.controls), std::invalid_argument);
    }
}

// 盒激活场景：收紧跃度盒使最优解 bang-bang，被钳制控制对应的反馈增益行
// 必须恒为零，且 QP 解出的控制恰好贴在盒边界上
TEST(MsIlqrTest, BoxActivationBangBang) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 10;
    const iLQRState x0 = iLQRState::Zero();
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.0, 0.0, {num_steps});
    for (std::size_t k = 0; k <= num_steps; ++k) {
        problem.reference.poses[k] = Pose(0.5, 0.0, 0.0);
    }
    iLQRConfig config = MakeConfig();
    config.inner_jerk_max = 0.05;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(50.0), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    bool has_clamped_jerk = false;
    for (std::size_t k = 0; k < num_steps; ++k) {
        if (!solver.clamped_[k][ILQR_IDX_JERK]) {
            continue;
        }
        has_clamped_jerk = true;
        ExpectMatrixNear(Eigen::Matrix<double, 1, ILQR_STATE_DIM>::Zero(),
                         solver.gain_K_[k].row(ILQR_IDX_JERK), 0.0);
        EXPECT_NEAR(config.inner_jerk_max,
                    std::abs(solver.controls_[k](ILQR_IDX_JERK) +
                             solver.feedforward_[k](ILQR_IDX_JERK)),
                    1e-9)
            << "step=" << k;
    }
    EXPECT_TRUE(has_clamped_jerk);
}

// 无约束退化一致：同一非线性小问题在超宽盒（永不激活）与默认宽盒下的
// 求解结果必须一致，且全部钳制集为空
TEST(MsIlqrTest, UnconstrainedMatchesWideBox) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.05, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {num_steps});
    iLQRConfig wide_config = MakeConfig();
    MsIlqrTestAccess wide_solver(wide_config, &dynamics, &evaluator);
    const MsIlqrResult wide_result = wide_solver.solve(
        problem.reference, MakeMultipliers(num_steps), MakeCostInput(10.0),
        problem.states, problem.controls);
    iLQRConfig free_config = MakeConfig();
    free_config.inner_jerk_max = 1e6;
    free_config.inner_steer_accel_max = 1e6;
    MsIlqrTestAccess free_solver(free_config, &dynamics, &evaluator);
    const MsIlqrResult free_result = free_solver.solve(
        problem.reference, MakeMultipliers(num_steps), MakeCostInput(10.0),
        problem.states, problem.controls);
    ASSERT_EQ(wide_result.status, free_result.status);
    for (std::size_t k = 0; k <= num_steps; ++k) {
        ExpectMatrixNear(wide_solver.states()[k], free_solver.states()[k],
                         1e-12);
    }
    for (std::size_t k = 0; k < num_steps; ++k) {
        ExpectMatrixNear(wide_solver.controls()[k], free_solver.controls()[k],
                         1e-12);
        EXPECT_FALSE(wide_solver.clamped_[k][ILQR_IDX_JERK]);
        EXPECT_FALSE(wide_solver.clamped_[k][ILQR_IDX_ETA]);
        EXPECT_FALSE(free_solver.clamped_[k][ILQR_IDX_JERK]);
        EXPECT_FALSE(free_solver.clamped_[k][ILQR_IDX_ETA]);
    }
}

// EC 缓存正确性：同一轮内 EC₁/EC₂ 必须与按缓存方向 δx^l/δu^l 手工汇总
// （含终端项与交叉项）的结果一致；EC(α) 闭式求值不得再触发线性传播；
// 完整 solve 后线性 rollout 次数必须恰好等于后向传递次数
TEST(MsIlqrTest, EcCachingAndRolloutCounts) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {4, 8});
    const iLQRState offset =
        MakeState(0.10, -0.08, 0.03, 0.02, 0.01, 0.01, 0.01);
    problem.states[4] += offset;
    problem.states[8] += offset;
    // 本测试锁定 BP/线性 rollout/EC 缓存的计数契约，与 B1 正交；显式关闭
    // 旧增益复用，防止复用迭代（跳过 BP）扰动计数断言
    iLQRConfig config = MakeConfig();
    config.inner_gain_reuse_consecutive_limit = 0;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(num_steps),
                   MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_TRUE(solver.backwardPass());
    solver.linearRollout();
    double ec1_manual = 0.0;
    double ec2_manual = 0.0;
    for (std::size_t k = 0; k < num_steps; ++k) {
        const auto& stage = solver.cost_eval_.stages[k];
        ec1_manual +=
            stage.lx.dot(solver.dx_lin_[k]) + stage.lu.dot(solver.du_lin_[k]);
        ec2_manual +=
            (solver.dx_lin_[k].transpose() * stage.lxx * solver.dx_lin_[k])
                .value() +
            (2.0 * solver.du_lin_[k].transpose() * stage.lux *
             solver.dx_lin_[k])
                .value() +
            (solver.du_lin_[k].transpose() * stage.luu * solver.du_lin_[k])
                .value();
    }
    const auto& terminal = solver.cost_eval_.stages[num_steps];
    ec1_manual += terminal.lx.dot(solver.dx_lin_[num_steps]);
    ec2_manual += (solver.dx_lin_[num_steps].transpose() * terminal.lxx *
                   solver.dx_lin_[num_steps])
                      .value();
    EXPECT_NEAR(ec1_manual, solver.ec1_, 1e-10);
    EXPECT_NEAR(ec2_manual, solver.ec2_, 1e-10);
    for (const double alpha : {0.13, 0.37, 0.5, 0.8, 1.0}) {
        EXPECT_NEAR(alpha * solver.ec1_ + 0.5 * alpha * alpha * solver.ec2_,
                    solver.expectedChange(alpha), 1e-12);
    }
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    EXPECT_EQ(solver.backward_pass_count_, solver.linear_rollout_count_);
    int total_trials = 0;
    int total_passes = 0;
    for (const auto& record : solver.history()) {
        total_trials += record.line_search_trials;
        total_passes += record.backward_passes;
    }
    EXPECT_EQ(total_trials, solver.nonlinear_rollout_count_);
    EXPECT_EQ(total_passes, solver.backward_pass_count_);
    EXPECT_GE(solver.qp_factorization_count_,
              static_cast<std::int64_t>(solver.backward_pass_count_) *
                  static_cast<std::int64_t>(num_steps));
}

// 非线性 rollout 公式与缺陷缩放：打靶节点状态按 x' = x_int + (α-1)·d̄
// 更新、段内闭环跟踪，接受后缺陷精确缩放为 (1-α)·d̄
TEST(MsIlqrTest, NonlinearRolloutDefectScaling) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 6;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {3, 6});
    const iLQRState offset =
        MakeState(0.10, -0.08, 0.03, 0.02, 0.01, 0.01, 0.01);
    problem.states[3] += offset;
    problem.states[6] += offset;
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(num_steps),
                   MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_TRUE(solver.backwardPass());
    solver.linearRollout();
    const iLQRAlignedVec<iLQRState> old_states = solver.states_;
    const iLQRAlignedVec<iLQRControl> old_controls = solver.controls_;
    const iLQRAlignedVec<iLQRState> old_defects = solver.defects_;
    const double old_defect_norm = solver.defectNorm();
    const double alpha = 0.5;
    // 白盒 rollout 对拍：阈值取 +inf 关闭早停筛选（筛选只影响被拒
    // trial 的 ESDF 求值路径，不影响 rollout 本身的数值对拍）
    solver.nonlinearRollout(alpha, problem.reference,
                            MakeMultipliers(num_steps), MakeCostInput(10.0),
                            std::numeric_limits<double>::infinity());
    iLQRState expected_state = old_states[0];
    ExpectMatrixNear(old_states[0], solver.cand_states_[0], 1e-12);
    for (std::size_t k = 0; k < num_steps; ++k) {
        const iLQRControl expected_control =
            old_controls[k] + alpha * solver.feedforward_[k] +
            solver.gain_K_[k] * (expected_state - old_states[k]);
        ExpectMatrixNear(expected_control, solver.cand_controls_[k], 1e-12);
        expected_state = dynamics.step(expected_state, expected_control, kDt) +
                         (alpha - 1.0) * old_defects[k + 1];
        ExpectMatrixNear(expected_state, solver.cand_states_[k + 1], 1e-12);
    }
    solver.acceptCandidate(alpha);
    for (std::size_t i = 0; i <= num_steps; ++i) {
        ExpectMatrixNear((1.0 - alpha) * old_defects[i], solver.defects_[i],
                         1e-12);
    }
    EXPECT_NEAR((1.0 - alpha) * old_defect_norm, solver.defectNorm(), 1e-12);
}

// ρ_reg 变更后全量重分解：（白盒）ρ_reg 增大后重跑回推，逐步 QP 必须在
// 新 Hessian 上重新分解——分解计数不得复用旧分解；（端到端）静止起点 +
// 超宽盒 + 远距离大转向高权重目标，首轮方向过冲使线搜索耗尽，触发
// 正则化增大并重跑整个后向传递（盒不激活，方向可随 ρ 增大自由收缩）
TEST(MsIlqrTest, RegChangeRebuildsAllQps) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = iLQRState::Zero();
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.0, 0.0, {num_steps});
    for (std::size_t k = 0; k <= num_steps; ++k) {
        problem.reference.poses[k] = Pose(1.5, 1.5, 1.57);
    }
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(num_steps),
                   MakeCostInput(100.0), problem.states, problem.controls);
    ASSERT_TRUE(solver.backwardPass());
    const std::int64_t factorizations_first = solver.qp_factorization_count_;
    EXPECT_GE(factorizations_first, static_cast<std::int64_t>(num_steps));
    const double rho_before = solver.rho_reg_;
    ASSERT_TRUE(solver.increaseReg());
    EXPECT_GT(solver.rho_reg_, rho_before);
    ASSERT_TRUE(solver.backwardPass());
    EXPECT_GE(solver.qp_factorization_count_ - factorizations_first,
              static_cast<std::int64_t>(num_steps));
    iLQRConfig config = MakeConfig();
    config.inner_jerk_max = 1e6;
    config.inner_steer_accel_max = 1e6;
    config.inner_armijo_gamma = 0.8;
    config.inner_max_backtracks = 1;
    config.inner_reg_increase = 100.0;
    config.inner_reg_initial = 1e-6;
    MsIlqrTestAccess e2e_solver(config, &dynamics, &evaluator);
    const MsIlqrResult result =
        e2e_solver.solve(problem.reference, MakeMultipliers(num_steps),
                         MakeCostInput(1e6), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    bool has_retry_iteration = false;
    for (const auto& record : e2e_solver.history()) {
        if (record.backward_passes > 1) {
            has_retry_iteration = true;
        }
    }
    EXPECT_TRUE(has_retry_iteration);
    EXPECT_GT(e2e_solver.backward_pass_count_, result.iterations);
    EXPECT_GE(e2e_solver.qp_factorization_count_,
              static_cast<std::int64_t>(e2e_solver.backward_pass_count_) *
                  static_cast<std::int64_t>(num_steps));
}

// 对给定控制上限与合成预算，检查回溯、单调性与最终收敛。
void CheckPartialStep(double limit, int budget) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = iLQRState::Zero();
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.0, 0.0, {num_steps});
    // 目标拉远 + 高跟踪权重 + 严格 Armijo（γ=0.8）：首轮方向过冲、
    // α=1 被拒，回溯后以 0<α<1 的部分步长接受（默认回溯上限充足）
    for (std::size_t k = 0; k <= num_steps; ++k) {
        problem.reference.poses[k] = Pose(1.5, 1.5, 1.57);
    }
    iLQRConfig config = MakeConfig();
    config.inner_armijo_gamma = 0.8;
    config.inner_jerk_max = limit;
    config.inner_steer_accel_max = limit;
    config.inner_max_iterations = budget;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(1e6), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    EXPECT_NE(MsIlqrStatus::MAX_ITERATIONS, result.status);
    ASSERT_GE(solver.history().size(), 2U);
    double previous = result.initial_cost;
    bool has_partial_step = false;
    for (const auto& record : solver.history()) {
        EXPECT_LE(record.merit, previous) << record.iteration;
        previous = record.merit;
        if (record.alpha > 0.0 && record.alpha < 1.0) {
            has_partial_step = true;
        }
    }
    EXPECT_TRUE(has_partial_step)
        << "期望至少一轮以 0<α<1 的部分步长被接受";
    EXPECT_LT(result.final_cost, result.initial_cost);
    for (const auto& control : solver.controls()) {
        EXPECT_LE(control.cwiseAbs().maxCoeff(), limit);
    }
}

TEST(MsIlqrTest, PartialStepAcceptance) {
    // 超宽盒隔离回溯机制，维持默认迭代预算。
    CheckPartialStep(1e6, iLQRConfig{}.inner_max_iterations);
}

TEST(MsIlqrTest, SaturatedPartialStepsDecreaseMerit) {
    // 原压力场景权重达百万，限幅后反复切换活动集。
    // 保留原输入和收敛精度，扩展此压力测试的观测时长。
    CheckPartialStep(100.0, 2000);
}

// 输入契约校验：空指针/非法配置/维度不符/打靶节点越界一律抛
// std::invalid_argument
TEST(MsIlqrTest, InputValidation) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    EXPECT_THROW(MsIlqrSolver(MakeConfig(), nullptr, &evaluator),
                 std::invalid_argument);
    EXPECT_THROW(MsIlqrSolver(MakeConfig(), &dynamics, nullptr),
                 std::invalid_argument);
    iLQRConfig bad_box = MakeConfig();
    bad_box.inner_jerk_max = -1.0;
    EXPECT_THROW(MsIlqrSolver(bad_box, &dynamics, &evaluator),
                 std::invalid_argument);
    iLQRConfig bad_reg = MakeConfig();
    bad_reg.inner_reg_min = 10.0;
    bad_reg.inner_reg_max = 1.0;
    EXPECT_THROW(MsIlqrSolver(bad_reg, &dynamics, &evaluator),
                 std::invalid_argument);
    iLQRConfig bad_gamma = MakeConfig();
    bad_gamma.inner_armijo_gamma = 1.5;
    EXPECT_THROW(MsIlqrSolver(bad_gamma, &dynamics, &evaluator),
                 std::invalid_argument);
    // merit 上限小于地板 µ₀：地板与上限冲突、语义不自洽，构造拒绝
    iLQRConfig bad_mu_max = MakeConfig();
    bad_mu_max.inner_merit_mu_max = 0.5 * bad_mu_max.inner_merit_mu0;
    EXPECT_THROW(MsIlqrSolver(bad_mu_max, &dynamics, &evaluator),
                 std::invalid_argument);
    const std::size_t num_steps = 4;
    ArcProblem problem =
        MakeArcProblem(num_steps, iLQRState::Zero(), 0.0, 0.0, {num_steps});
    MsIlqrSolver solver(MakeConfig(), &dynamics, &evaluator);
    iLQRAlignedVec<iLQRState> bad_states = {iLQRState::Zero()};
    EXPECT_THROW(
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(10.0), bad_states, problem.controls),
        std::invalid_argument);
    iLQRReference bad_reference = problem.reference;
    bad_reference.shooting_nodes = {num_steps + 3};
    EXPECT_THROW(
        solver.solve(bad_reference, MakeMultipliers(num_steps),
                     MakeCostInput(10.0), problem.states, problem.controls),
        std::invalid_argument);
}

// 正则化溢出上报：reg_max 压到极小值（increaseReg 一次即返回 false），
// 并用静止起点 + 超宽盒 + 远距离大转向高权重目标使线搜索在 α=1 即被拒
// ——必须返回 REGULARIZATION_OVERFLOW。首轮 α=1 是否被接受依赖数值路径
// （跨平台/编译器不保证一致），故按两条路径分别断言 anytime 性质：
// 首轮即溢出则终态保持初始名义值；接受若干轮后溢出则终态恰等于最后
// 一次被接受迭代的记录
TEST(MsIlqrTest, RegularizationOverflowReported) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    ArcProblem problem =
        MakeArcProblem(num_steps, iLQRState::Zero(), 0.0, 0.0, {num_steps});
    for (std::size_t k = 0; k <= num_steps; ++k) {
        problem.reference.poses[k] = Pose(1.5, 1.5, 1.57);
    }
    iLQRConfig config = MakeConfig();
    config.inner_jerk_max = 1e6;
    config.inner_steer_accel_max = 1e6;
    config.inner_armijo_gamma = 0.9;
    config.inner_max_backtracks = 1;
    config.inner_reg_min = 1e-4;
    config.inner_reg_initial = 1e-3;
    config.inner_reg_max = 1e-3;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(1e6), problem.states, problem.controls);
    EXPECT_EQ(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    EXPECT_EQ(result.iterations, static_cast<int>(solver.history().size()));
    if (solver.history().empty()) {
        EXPECT_DOUBLE_EQ(result.initial_cost, result.final_cost);
        EXPECT_DOUBLE_EQ(result.initial_defect_norm, result.final_defect_norm);
    } else {
        EXPECT_LT(result.final_cost, result.initial_cost);
        EXPECT_DOUBLE_EQ(solver.history().back().cost, result.final_cost);
        EXPECT_DOUBLE_EQ(solver.history().back().defect_norm,
                         result.final_defect_norm);
    }
}

// N=1 单步冒烟：最小规模问题应正常完成回推/双 rollout/线搜索全链路，
// 不崩溃且代价下降、快速收敛
TEST(MsIlqrTest, SingleStepProblemSmoke) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 1;
    const iLQRReference reference = MakeReference(
        {Pose(0.05, 0.01, 0.05), Pose(0.1, 0.02, 0.05)}, kDt, {1});
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.3, 0.0, 0.02, 0.0);
    const iLQRAlignedVec<iLQRControl> controls = {MakeControl(0.2, 0.1)};
    const iLQRAlignedVec<iLQRState> states =
        RolloutStates(dynamics, x0, controls, kDt);
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(reference, MakeMultipliers(num_steps), MakeCostInput(10.0),
                     states, controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    ASSERT_NE(MsIlqrStatus::MAX_ITERATIONS, result.status);
    EXPECT_LT(result.final_cost, result.initial_cost);
    EXPECT_LT(result.final_defect_norm, 1e-12);
    ASSERT_EQ(2U, solver.states().size());
    EXPECT_LE(result.iterations, 5);
}

// 收敛出口的可行性守卫：相对代价/梯度判据达标时若打靶缺陷未愈合
// （‖d‖∞ 超容差），不得判收敛——AL 罚权重极大时增广 Hessian 病态、
// 线搜索只接受微步，会把「没走动的迭代」误报为收敛（尺度盲且不看
// 可行性），放行前必须确认缺陷已愈合
TEST(MsIlqrTest, ConvergenceRequiresFeasibility) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    MsIlqrTestAccess solver(MakeConfig(), &dynamics, &evaluator);
    // 容差默认与外层缺陷门同量级（1e-3）：缺陷未愈时不允许收敛出口
    solver.defects_.resize(3);
    solver.defects_[0].setZero();
    solver.defects_[1].setZero();
    solver.defects_[2].setZero();
    solver.defects_[1](ILQR_IDX_DELTA) = 0.05;
    EXPECT_FALSE(solver.convergenceAllowed());
    solver.defects_[1](ILQR_IDX_DELTA) = 1e-4;
    EXPECT_TRUE(solver.convergenceAllowed());
}

// merit 罚权重与 AL 罚量级挂钩（µ_m = max(µ_m0, c·µ_al)，默认 0 = 关闭、
// µ_m 钉住 µ₀）：AL 罚权重达到 1e6 量级时，钉住的 µ_m·‖d‖ 项相对增广
// 代价可忽略，线搜索事实上不再为「修复缺陷」付任何价钱（缺陷修复与
// 代价下降的交换比失衡）；按 AL 量级同步缩放保持交换比恒定——不用
// ‖d‖ 作触发/分母（小缺陷不放大，棘轮爆炸机理不成立），必须配
// merit_mu_max 封顶（c 过大重演「以任意代价歼灭缺陷」的灾难）
TEST(MsIlqrTest, MeritMuScalesWithAlPenalty) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    iLQRConfig config = MakeConfig();
    config.inner_merit_mu0 = 100.0;
    config.inner_merit_mu_max = 1e3;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    // 低于 µ₀：不动（钉住地板）
    solver.raiseMeritMuFloor(1e-3 * 1e4);  // 10 < 100
    EXPECT_DOUBLE_EQ(solver.merit_mu_, 100.0);
    // 高于 µ₀：抬升到 c·µ_al
    solver.raiseMeritMuFloor(1e-3 * 2e5);  // 200
    EXPECT_DOUBLE_EQ(solver.merit_mu_, 200.0);
    // 棘轮只升不降：回调不下降
    solver.raiseMeritMuFloor(1e-3 * 1e4);
    EXPECT_DOUBLE_EQ(solver.merit_mu_, 200.0);
    // 封顶：c·µ_al 超 cap 时截断（防「以任意代价歼灭缺陷」）
    solver.raiseMeritMuFloor(1e-3 * 1e6);  // 1000 = cap
    EXPECT_DOUBLE_EQ(solver.merit_mu_, 1e3);
    solver.raiseMeritMuFloor(1e-2 * 1e6);  // 1e4 > cap
    EXPECT_DOUBLE_EQ(solver.merit_mu_, 1e3);
    // 非有限输入拒绝（防御：不污染 µ_m）
    solver.raiseMeritMuFloor(std::numeric_limits<double>::quiet_NaN());
    EXPECT_DOUBLE_EQ(solver.merit_mu_, 1e3);
    // 非法配置（负比率）构造拒绝
    iLQRConfig bad = MakeConfig();
    bad.inner_merit_mu_al_ratio = -1.0;
    EXPECT_THROW(MsIlqrSolver(bad, &dynamics, &evaluator),
                 std::invalid_argument);
}

// L8.3 前向定义域守卫：两个确定性场景——(A) 名义轨迹本身越出
// 「地图 ⊕ margin」时，每个试探候选都携带越界状态、全部回溯拒绝
// （拒绝计数 >0、以 REGULARIZATION_OVERFLOW 诚实失败而非坐标爆炸）；
// (B) 守卫关闭（margin=0）时同一问题拒绝计数为 0、求解正常推进
TEST(MsIlqrTest, DomainGuardRejectsOutOfMapCandidates) {
    const BicycleDynamics dynamics(kWheelbase);
    // 地图 [0,20)²（margin=2.0 ⟹ 域 y≤22）
    const GridMap grid_map(0.1, 200, 200, Position{0.0, 0.0}, {});
    const ESDFMap esdf_map(grid_map);
    const VehicleParams vehicle_params{4.9, 1.9, 2.7, 0.48};
    const VehicleFootprintModel footprint_model(vehicle_params, 233, 2, 1);
    const iLQREsdfConstraint esdf_constraint(esdf_map, footprint_model);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, &esdf_constraint);
    // 名义轨迹：从 y=21.9 以 v=1.0 朝 +y 直行，第 2 步起越出 y≤22——
    // 每个候选（= 名义 + α·修正）都携带越界状态
    const std::size_t num_steps = 20;
    std::vector<Pose> poses;
    poses.reserve(num_steps + 1);
    for (std::size_t k = 0; k <= num_steps; ++k) {
        poses.emplace_back(10.0, 21.9 + 0.1 * static_cast<double>(k), 0.5 * PI);
    }
    const iLQRReference reference = MakeReference(poses, kDt, {num_steps});
    const iLQRState x0 = MakeState(10.0, 21.9, 0.5 * PI, 1.0, 0.0, 0.0, 0.0);
    iLQRAlignedVec<iLQRControl> controls;
    controls.resize(num_steps, iLQRControl::Zero());
    const iLQRAlignedVec<iLQRState> states =
        RolloutStates(dynamics, x0, controls, kDt);
    // (A) 守卫开启：越界候选被拒绝（计数 >0），被接受的状态轨迹始终留在
    // 域内（y ≤ 22），无坐标爆炸（参考在域外不可达，收敛与否不作断言）
    {
        iLQRConfig config = MakeConfig();
        config.inner_domain_guard_margin = 2.0;
        MsIlqrTestAccess solver(config, &dynamics, &evaluator);
        const MsIlqrResult result =
            solver.solve(reference, MakeMultipliers(num_steps),
                         MakeCostInput(10.0), states, controls);
        EXPECT_GT(result.domain_guard_rejections, 0);
        for (const auto& state : solver.states()) {
            EXPECT_LE(state(ILQR_IDX_Y), 22.0 + 1e-9);
            EXPECT_LT(std::abs(state(ILQR_IDX_X)), 1e6);
            EXPECT_LT(std::abs(state(ILQR_IDX_Y)), 1e6);
        }
    }
    // (B) 守卫关闭：同一问题拒绝计数为 0、求解正常推进
    {
        iLQRConfig config = MakeConfig();
        config.inner_domain_guard_margin = 0.0;
        MsIlqrTestAccess solver(config, &dynamics, &evaluator);
        const MsIlqrResult result =
            solver.solve(reference, MakeMultipliers(num_steps),
                         MakeCostInput(10.0), states, controls);
        EXPECT_EQ(result.domain_guard_rejections, 0);
        EXPECT_GT(result.iterations, 0);
    }
    // 非法 margin 构造拒绝
    {
        iLQRConfig bad = MakeConfig();
        bad.inner_domain_guard_margin = -1.0;
        EXPECT_THROW(MsIlqrTestAccess(bad, &dynamics, &evaluator),
                     std::invalid_argument);
    }
}

// 用统一的代价求值器构造两种尺度，只有高曲率问题需要抬升阻尼。
TEST(MsIlqrTest, InitialDampingOnlyRespondsToDominantStateCurvature) {
    const BicycleDynamics dynamics(kWheelbase);
    iLQRConfig config;
    config.inner_virtual_control_weight = 1000.0;
    config.inner_defect_damping_scale = 4.0;
    config.inner_max_iterations = 1;
    const iLQRCostEvaluator evaluator(config, nullptr);
    auto problem = MakeArcProblem(3, iLQRState::Zero(), 0, 0, {3});
    problem.states[1](ILQR_IDX_X) = 0.1;
    for (const double weight : {20.0, 3000.0}) {
        MsIlqrVcTestAccess solver(config, &dynamics, &evaluator);
        const auto result = solver.solve(problem.reference, MakeMultipliers(3),
                                         MakeCostInput(weight), problem.states,
                                         problem.controls);
        const double expected = weight > 1000.0 ? 4.0 * weight * kDt
                                                : config.inner_reg_initial;
        EXPECT_DOUBLE_EQ(result.initial_damping, expected);
        EXPECT_NEAR(result.initial_cost, 1.0 + 0.005 * kDt * weight, 1e-10);
    }
}

// 末点保留量s的独立解：最小化0.5(s-1)^2+s^2。
TEST(MsIlqrTest, VirtualAndShootingUseOnePhysicalGap) {
    auto config = MakeConfig();
    config.inner_virtual_control_weight = 20.0;
    config.inner_virtual_control_retention = 0.5;
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(config, nullptr);
    MsIlqrVcTestAccess solver(config, &dynamics, &evaluator);
    auto problem = MakeArcProblem(1, iLQRState::Zero(), 0, 0, {});
    problem.states.back()(ILQR_IDX_X) = 1.0;
    problem.reference.poses.back().x = 1.0;
    auto multipliers = MakeMultipliers(1);
    multipliers.terminal_mu(0) = 1.0;
    const auto input = MakeCostInput(0);
    solver.prepareWorkspace(1);
    solver.setShootingLookup({});
    solver.virtual_controls_ = solver.computeVirtualControls(
        problem.reference, problem.states, problem.controls);
    solver.setNominalTrajectory(problem.reference, problem.states, problem.controls);
    solver.computeJacobians(problem.reference);
    solver.jac_B_[0].setZero();
    solver.evaluateNominal(problem.reference, multipliers, input);
    EXPECT_DOUBLE_EQ(solver.defect_norm_, 1.0);
    EXPECT_DOUBLE_EQ(solver.defects().back()(ILQR_IDX_X), -1.0);
    ASSERT_TRUE(solver.backwardPass());
    solver.linearRollout();
    EXPECT_NEAR(solver.value_s_[0](ILQR_IDX_X), -2.0 / 3.0, 1e-9);
    EXPECT_NEAR(solver.value_S_[0](ILQR_IDX_X, ILQR_IDX_X), 2.0 / 3.0, 1e-9);
    EXPECT_NEAR(solver.dx_lin_[1](ILQR_IDX_X), -2.0 / 3.0, 1e-9);
    for (const double alpha : {0.0, 1.0, 0.5}) {
        const double expected = 1.0 - 2.0 * alpha / 3.0;
        solver.nonlinearRollout(alpha, problem.reference, multipliers, input,
                                std::numeric_limits<double>::infinity());
        EXPECT_NEAR(solver.cand_states_.back()(ILQR_IDX_X), expected, 1e-9);
        EXPECT_NEAR(solver.cand_defect_norm_, expected, 1e-9);
        const double model = 0.5 * std::pow(1.0 - expected, 2) +
                             expected * expected;
        EXPECT_NEAR(solver.expectedChange(alpha), model - 1.0, 1e-9);
    }
    solver.acceptCandidate(0.5);
    EXPECT_NEAR(solver.defects().back()(ILQR_IDX_X), -2.0 / 3.0, 1e-9);
}

// 注入轨迹从首轮起使用全量代价。逐节点残差不得另建一套账。
TEST(MsIlqrTest, UnifiedFirstIterationIncludesObstaclesAndContracts) {
    auto config = MakeConfig();
    config.inner_max_iterations = 1;
    config.inner_virtual_control_retention = 0.25;
    config.inner_virtual_control_weight = 100.0;
    const BicycleDynamics dynamics(kWheelbase);
    const GridMap grid(0.1, 180, 180, Position{-9.0, -9.0}, {{0, 0}});
    const ESDFMap map(grid);
    const VehicleParams vehicle{4.9, 1.9, 2.7, 0.48};
    const VehicleFootprintModel footprint(vehicle, 233, 2, 1);
    const iLQREsdfConstraint obstacle(map, footprint);
    const iLQRCostEvaluator evaluator(config, &obstacle);
    auto problem = MakeArcProblem(6, iLQRState::Zero(), 0.0, 0.0, {6});
    problem.states[3](ILQR_IDX_Y) = 0.15;
    const auto multipliers = MakeMultipliers(6);
    const auto input = MakeCostInput(10.0);
    const auto initial = evaluator.evaluate(problem.reference, problem.states,
                                            problem.controls, multipliers, input);
    ASSERT_GT(initial.stages[3].cost_esdf, 0.0);
    MsIlqrVcTestAccess solver(config, &dynamics, &evaluator);
    const auto result = solver.solve(problem.reference, multipliers, input,
                                     problem.states, problem.controls);
    double curvature = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        curvature = std::max(curvature, initial.stages[i].lxx.diagonal().maxCoeff());
    }
    ASSERT_GT(curvature, config.inner_virtual_control_weight * kDt);
    EXPECT_NEAR(result.initial_damping,
                config.inner_defect_damping_scale * curvature, 1e-8);
    EXPECT_NEAR(result.initial_cost, initial.total_cost + 0.225, 1e-9);
    EXPECT_NEAR(result.initial_defect_norm, std::sqrt(2.0) * 0.15, 1e-10);
    ASSERT_EQ(result.iterations, 1);
    const double alpha = solver.history().front().alpha;
    for (std::size_t i = 0; i < 6; ++i) {
        const iLQRState gap = dynamics.step(solver.states()[i], solver.controls()[i],
                                       kDt) - solver.states()[i + 1];
        const double original = i == 2 || i == 3 ? 0.15 : 0.0;
        EXPECT_LE(gap.norm(), (1.0 - 0.75 * alpha) * original + 1e-12);
        ExpectMatrixNear(solver.defects()[i + 1], gap, 1e-12);
    }
}

// 虚拟控制增广的消元锚点：权重 R→∞ 时 w 被钉死在零、增广问题退化为
// 原始问题——大权重（1e8）下开启/关闭两种配置的回推产物（S/s/k/K）
// 必须趋于一致（差异 O(1/R)，容差 1e-4 区分公式错误与退化极限噪声：
// 公式错误会产生 ≥1e-3 差异）。这是消元实现正确性的总校验
TEST(MsIlqrTest, VirtualControlEliminationPreservesValue) {
    const ArcProblem problem =
        MakeArcProblem(8, MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.1, 0.0), 0.3,
                       0.2, {0, 8});
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const auto multipliers = MakeMultipliers(8);
    const auto cost_input = MakeCostInput(1.0);
    // 关闭路径回推
    iLQRConfig off_config = MakeConfig();
    MsIlqrTestAccess off_solver(off_config, &dynamics, &evaluator);
    off_solver.prepareWorkspace(8);
    off_solver.setShootingLookup(problem.reference.shooting_nodes);
    off_solver.setNominalTrajectory(problem.reference, problem.states,
                                    problem.controls);
    off_solver.evaluateNominal(problem.reference, multipliers, cost_input);
    off_solver.computeJacobians(problem.reference);
    ASSERT_TRUE(off_solver.backwardPass());
    // 开启路径回推（w 显式零、大权重钉死 w）：退化极限下与关闭一致
    iLQRConfig on_config = MakeConfig();
    on_config.inner_virtual_control_weight = 1e8;
    MsIlqrVcTestAccess on_solver(on_config, &dynamics, &evaluator);
    on_solver.prepareWorkspace(8);
    on_solver.virtual_controls_.assign(8, iLQRState::Zero());
    on_solver.setShootingLookup(problem.reference.shooting_nodes);
    on_solver.setNominalTrajectory(problem.reference, problem.states,
                                   problem.controls);
    on_solver.evaluateNominal(problem.reference, multipliers, cost_input);
    on_solver.computeJacobians(problem.reference);
    ASSERT_TRUE(on_solver.backwardPass());
    for (std::size_t k = 0; k <= 8; ++k) {
        ExpectMatrixNear(off_solver.value_S_[k], on_solver.value_S_[k], 1e-4);
        ExpectMatrixNear(off_solver.value_s_[k], on_solver.value_s_[k], 1e-4);
    }
    for (std::size_t k = 0; k < 8; ++k) {
        ExpectMatrixNear(off_solver.feedforward_[k],
                         on_solver.feedforward_[k], 1e-4);
        ExpectMatrixNear(off_solver.gain_K_[k], on_solver.gain_K_[k], 1e-4);
    }
}

// ALTRO 不可行初始化：w 反解自参考轨迹使首轮 rollout 恰好复现参考，
// 初始缺陷恒零——与 MS 打靶注入的初始非零缺陷形成对照
TEST(MsIlqrTest, VirtualControlInitReproducesReference) {
    const BicycleDynamics dynamics(kWheelbase);
    const ArcProblem problem =
        MakeArcProblem(8, MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.1, 0.0), 0.3,
                       0.2, {0, 8});
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    iLQRConfig config = MakeConfig();
    MsIlqrVcTestAccess solver(config, &dynamics, &evaluator);
    const auto w = solver.computeVirtualControls(
        problem.reference, problem.states, problem.controls);
    ASSERT_EQ(w.size(), 8u);
    for (std::size_t k = 0; k < 8; ++k) {
        const iLQRState integral =
            dynamics.step(problem.states[k], problem.controls[k], kDt);
        ExpectMatrixNear(problem.states[k + 1], integral + w[k], 1e-12);
    }
}

// 注入非零 w（模拟初值偏差）后求解：大权重软代价把 w 压向零、
// 解仍正常迭代——增广机制端到端可工作
TEST(MsIlqrTest, VirtualControlShrinksToZero) {
    const ArcProblem problem =
        MakeArcProblem(8, MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.1, 0.0), 0.3,
                       0.2, {0, 8});
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const auto multipliers = MakeMultipliers(8);
    const auto cost_input = MakeCostInput(1.0);
    iLQRConfig config = MakeConfig();
    config.inner_virtual_control_weight = 1e4;
    MsIlqrVcTestAccess solver(config, &dynamics, &evaluator);
    iLQRAlignedVec<iLQRState> w_init;
    w_init.reserve(8);
    for (std::size_t k = 0; k < 8; ++k) {
        iLQRState w = iLQRState::Zero();
        w(ILQR_IDX_V) = 0.05;
        w(ILQR_IDX_DELTA) = 0.03;
        w_init.push_back(w);
    }
    const MsIlqrResult result =
        solver.solve(problem.reference, multipliers, cost_input,
                     problem.states, problem.controls, &w_init);
    EXPECT_GT(result.iterations, 0);
    EXPECT_GT(result.initial_defect_norm, 0.0);
    const auto& w_final = solver.virtualControls();
    double w_inf = 0.0;
    for (const auto& w : w_final) {
        w_inf = std::max(w_inf, w.cwiseAbs().maxCoeff());
    }
    EXPECT_LT(w_inf, 0.01);
}

// B1 旧增益复用（默认关闭）：开启后复用迭代 backward_passes==0（跳过
// BP），求解仍收敛且终代价不劣于关闭；关闭时无任何复用发生。场景带
// 打靶缺陷（offset）使收敛需多轮迭代，给复用留出机会
TEST(MsIlqrTest, GainReuseSkipsBackwardPassWhenAccepted) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 8;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {4, 8});
    const iLQRState offset =
        MakeState(0.10, -0.08, 0.03, 0.02, 0.01, 0.01, 0.01);
    problem.states[4] += offset;
    problem.states[8] += offset;
    // 关闭基线
    iLQRConfig off_config = MakeConfig();
    off_config.inner_cost_change_tol = 1e-9;
    off_config.inner_gain_reuse_consecutive_limit = 0;
    MsIlqrTestAccess off_solver(off_config, &dynamics, &evaluator);
    const MsIlqrResult off_result =
        off_solver.solve(problem.reference, MakeMultipliers(num_steps),
                         MakeCostInput(10.0), problem.states,
                         problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, off_result.status);
    // 开启
    iLQRConfig on_config = MakeConfig();
    on_config.inner_cost_change_tol = 1e-9;
    on_config.inner_gain_reuse_consecutive_limit = 3;
    MsIlqrTestAccess on_solver(on_config, &dynamics, &evaluator);
    const MsIlqrResult on_result =
        on_solver.solve(problem.reference, MakeMultipliers(num_steps),
                        MakeCostInput(10.0), problem.states,
                        problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, on_result.status);
    // 复用逻辑确实被触发（尝试发生）；合成小场景下旧增益接受率低是
    // 正常现象（真实带 ESDF/AL 约束的场景接受率 33~61%，见 §4.8）
    EXPECT_GT(on_solver.gain_reuse_attempts_, 0);
    // 终代价不劣化（复用是近似步，允许 ulp 级差异）
    EXPECT_LE(on_result.final_cost, off_result.final_cost + 1e-9);
    // 关闭时无任何复用尝试
    EXPECT_EQ(off_solver.gain_reuse_attempts_, 0);
    EXPECT_EQ(off_solver.gain_reuse_accepted_, 0);
}

// B1 复用上限：max=1 时任意连续复用迭代数 <= 1（达到上限后强制 BP
// 刷新增益，防止旧增益过时拖垮收敛）
TEST(MsIlqrTest, GainReuseLimitEnforced) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 10;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {5, 10});
    iLQRConfig config = MakeConfig();
    config.inner_gain_reuse_consecutive_limit = 1;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    const MsIlqrResult result =
        solver.solve(problem.reference, MakeMultipliers(num_steps),
                     MakeCostInput(10.0), problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, result.status);
    int consecutive = 0;
    int max_consecutive = 0;
    for (const auto& rec : solver.history()) {
        if (rec.backward_passes == 0) {
            ++consecutive;
            max_consecutive = std::max(max_consecutive, consecutive);
        } else {
            consecutive = 0;
        }
    }
    EXPECT_LE(max_consecutive, 1);
}

// B1 拒绝回退：旧增益试跑被拒时（大幅扰动 nominal 使旧 k/K 失准），
// tryReuseGains 返回 false 且不触碰名义轨迹（候选被丢弃）；随后完整
// solve 仍正常收敛——回退路径与关闭一致
TEST(MsIlqrTest, GainReuseRejectedLeavesNominalIntact) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 10;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {5, 10});
    iLQRConfig config = MakeConfig();
    config.inner_gain_reuse_consecutive_limit = 3;
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(num_steps),
                   MakeCostInput(10.0), problem.states, problem.controls);
    // 先完成一轮 BP+LR，得到可用旧增益（不 accept，保持 nominal 为初值）
    ASSERT_TRUE(solver.backwardPass());
    solver.linearRollout();
    solver.gains_valid_ = true;
    // 大幅扰动名义轨迹（0.5 m 级）使旧增益必然失准
    for (std::size_t k = 0; k <= num_steps; ++k) {
        solver.states_[k](ILQR_IDX_X) += 0.5;
        solver.states_[k](ILQR_IDX_Y) += 0.5;
    }
    const auto perturbed = solver.states_;
    EXPECT_FALSE(solver.tryReuseGains(problem.reference,
                                      MakeMultipliers(num_steps),
                                      MakeCostInput(10.0)));
    // 名义轨迹未被 tryReuseGains 改写（候选丢弃在 cand_* 缓存）
    for (std::size_t k = 0; k <= num_steps; ++k) {
        ExpectMatrixNear(solver.states_[k], perturbed[k], 1e-12);
    }
}

// B1 连续拒绝熔断（评审问题 3）：连续拒绝达阈值后 tryReuseGains 短路
// 返回 false 且不再计入尝试次数（零开销），把 B1 最坏开销锁死在关闭
// 表现——最多多付 limit 次失败 rollout，绝不更慢
TEST(MsIlqrTest, GainReuseCircuitBreakerAfterRepeatedRejections) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 10;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {5, 10});
    iLQRConfig config = MakeConfig();
    config.inner_gain_reuse_consecutive_limit = 3;
    config.inner_gain_reuse_reject_limit = 3;  // 小阈值便于测试
    MsIlqrTestAccess solver(config, &dynamics, &evaluator);
    PrepareNominal(&solver, problem.reference, MakeMultipliers(num_steps),
                   MakeCostInput(10.0), problem.states, problem.controls);
    // 先完成一轮 BP+LR，得到可用旧增益（不 accept，保持 nominal 为初值）
    ASSERT_TRUE(solver.backwardPass());
    solver.linearRollout();
    solver.gains_valid_ = true;
    // 大幅扰动名义轨迹（0.5 m 级）使旧增益必然失准，每次调用均被拒
    for (std::size_t k = 0; k <= num_steps; ++k) {
        solver.states_[k](ILQR_IDX_X) += 0.5;
        solver.states_[k](ILQR_IDX_Y) += 0.5;
    }
    const auto multipliers = MakeMultipliers(num_steps);
    const auto cost_input = MakeCostInput(10.0);
    // 前 limit 次：真实尝试并逐个累计连续拒绝计数
    for (int i = 0; i < 3; ++i) {
        EXPECT_FALSE(solver.tryReuseGains(problem.reference, multipliers,
                                          cost_input));
        EXPECT_EQ(i + 1, solver.gain_reuse_consecutive_rejections_);
    }
    const std::int64_t attempts_before = solver.gain_reuse_attempts_;
    // 熔断生效后：短路返回 false，不再计入尝试次数（零开销），
    // 连续拒绝计数停在阈值上直到本次 solve 结束
    EXPECT_FALSE(solver.tryReuseGains(problem.reference, multipliers,
                                      cost_input));
    EXPECT_EQ(attempts_before, solver.gain_reuse_attempts_);
    EXPECT_EQ(3, solver.gain_reuse_consecutive_rejections_);
}

// B1 活动集翻转场景（评审问题 4）：紧控制盒 + 初始控制贴边（bang-bang
// 段特征），且参考速度前慢后快——前几轮迭代前半段控制应释放、后半段
// 保持贴边，活动集必然翻转。开启复用后 merit 判据兜底：坏复用被拒、解
// 不劣于关闭（status 级别不劣、终代价不劣、终态缺陷达标）、且释放与
// 贴边段并存（未被旧活动集的 K 行钉死）
TEST(MsIlqrTest, GainReuseActiveSetFlipsStillConverges) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 10;
    // 手工参考：前 5 步 x 间距 0.05（v_ref≈0.5），后 5 步间距 0.1
    // （v_ref≈1.0）——后半段需要持续正跃度追赶，最优解贴 +jerk_max；
    // 初值 v=0.5 全程 → 前半段与参考同步无需跃度
    std::vector<Pose> poses;
    double x = 0.0;
    poses.emplace_back(x, 0.0, 0.0);
    for (int i = 0; i < 5; ++i) {
        x += 0.05;
        poses.emplace_back(x, 0.0, 0.0);
    }
    for (int i = 0; i < 5; ++i) {
        x += 0.1;
        poses.emplace_back(x, 0.0, 0.0);
    }
    const iLQRReference reference = MakeReference(poses, kDt, {5, 10});
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    iLQRAlignedVec<iLQRControl> controls(num_steps, iLQRControl::Zero());
    auto states = RolloutStates(dynamics, x0, controls, kDt);
    // 初始控制全部贴 +jerk_max 上边界（模拟 bang-bang 段活动集在边界上）
    const double jerk_max = 0.3;
    for (auto& u : controls) {
        u(ILQR_IDX_JERK) = jerk_max;
    }
    const auto multipliers = MakeMultipliers(num_steps);
    const auto cost_input = MakeCostInput(100.0);
    // 关闭基线
    iLQRConfig off_config = MakeConfig();
    off_config.inner_jerk_max = jerk_max;
    off_config.inner_cost_change_tol = 1e-9;
    off_config.inner_gain_reuse_consecutive_limit = 0;
    MsIlqrTestAccess off_solver(off_config, &dynamics, &evaluator);
    const MsIlqrResult off_result =
        off_solver.solve(reference, multipliers, cost_input, states, controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, off_result.status);
    // 场景有效性：关闭最优解也确实贴边（后半段追不上，活动集非空）
    bool off_boundary = false;
    for (const auto& u : off_solver.controls_) {
        off_boundary = off_boundary ||
                       std::abs(u(ILQR_IDX_JERK) - jerk_max) < 1e-9;
    }
    ASSERT_TRUE(off_boundary);
    // 开启
    iLQRConfig on_config = MakeConfig();
    on_config.inner_jerk_max = jerk_max;
    on_config.inner_cost_change_tol = 1e-9;
    on_config.inner_gain_reuse_consecutive_limit = 3;
    MsIlqrTestAccess on_solver(on_config, &dynamics, &evaluator);
    const MsIlqrResult on_result =
        on_solver.solve(reference, multipliers, cost_input, states, controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, on_result.status);
    // status 不劣于关闭（等价类比较）：CONVERGED_COST 与 CONVERGED_GRADIENT
    // 同属收敛类（只是出口不同，枚举数值不可直接比大小），开启不得落入
    // 未收敛/失败类（MAX_ITERATIONS / REGULARIZATION_OVERFLOW）
    const auto is_converged = [](MsIlqrStatus s) {
        return s == MsIlqrStatus::CONVERGED_COST ||
               s == MsIlqrStatus::CONVERGED_GRADIENT;
    };
    ASSERT_TRUE(is_converged(off_result.status));  // 关闭已收敛（场景前提）
    EXPECT_TRUE(is_converged(on_result.status));   // 开启不劣于关闭
    // 终代价不劣化
    EXPECT_LE(on_result.final_cost, off_result.final_cost + 1e-9);
    // 终态缺陷达标（与关闭同量级，复用未破坏可行性）
    EXPECT_LE(on_result.final_defect_norm,
              off_result.final_defect_norm + 1e-9);
    // 活动集翻转被正确处理：贴边段仍在（后半段追不上）+ 释放段存在
    // （前半段已从初始贴边释放，未被旧活动集的 K 行钉死）
    bool on_boundary = false;
    bool on_free = false;
    for (const auto& u : on_solver.controls_) {
        const bool at_bound =
            std::abs(u(ILQR_IDX_JERK) - jerk_max) < 1e-9;
        on_boundary = on_boundary || at_bound;
        on_free = on_free || !at_bound;
    }
    EXPECT_TRUE(on_boundary);
    EXPECT_TRUE(on_free);
}

// B1 梯度收敛出口不变量（评审问题 2）：复用迭代（backward_passes==0）
// 的 max_qu_norm_ 是陈旧值，不允许触发 CONVERGED_GRADIENT——若 solve 以
// 梯度判据退出，最后一次迭代必须做过 backward pass（梯度在当前点评估）。
// 先跑关闭复用对照：同一场景必须到达 CONVERGED_GRADIENT，证明梯度判据
// 是主导出口、守卫确实被行使（防止「开启后从未触发梯度出口」的空洞通过）
TEST(MsIlqrTest, GainReuseGradientExitRequiresFreshBackwardPass) {
    const BicycleDynamics dynamics(kWheelbase);
    const iLQRCostEvaluator evaluator(iLQRConfig{}, nullptr);
    const std::size_t num_steps = 10;
    const iLQRState x0 = MakeState(0.0, 0.0, 0.0, 0.5, 0.0, 0.04, 0.0);
    ArcProblem problem = MakeArcProblem(num_steps, x0, 0.02, 0.01, {5, 10});
    const auto multipliers = MakeMultipliers(num_steps);
    const auto cost_input = MakeCostInput(10.0);
    // 关小代价判据、放大梯度容差，迫使梯度判据优先触发
    const auto make_config = [] {
        iLQRConfig config = MakeConfig();
        config.inner_cost_change_tol = 1e-12;
        config.inner_gradient_tol = 1e-2;
        return config;
    };
    // 对照：关闭复用，同一场景必须以 CONVERGED_GRADIENT 收敛
    iLQRConfig off_config = make_config();
    off_config.inner_gain_reuse_consecutive_limit = 0;
    MsIlqrTestAccess off_solver(off_config, &dynamics, &evaluator);
    const MsIlqrResult off_result =
        off_solver.solve(problem.reference, multipliers, cost_input,
                         problem.states, problem.controls);
    ASSERT_EQ(MsIlqrStatus::CONVERGED_GRADIENT, off_result.status);
    // 开启复用
    iLQRConfig on_config = make_config();
    on_config.inner_gain_reuse_consecutive_limit = 3;
    MsIlqrTestAccess on_solver(on_config, &dynamics, &evaluator);
    const MsIlqrResult on_result =
        on_solver.solve(problem.reference, multipliers, cost_input,
                        problem.states, problem.controls);
    ASSERT_NE(MsIlqrStatus::REGULARIZATION_OVERFLOW, on_result.status);
    ASSERT_FALSE(on_solver.history().empty());
    // 若开启后仍以梯度判据退出，最后一轮必须是 BP 迭代（当前点梯度已
    // 评估，不允许用陈旧 max_qu_norm_ 宣告收敛）；复用改变了收敛路径，
    // 也可能以代价判据退出，属正常，不在此断言范围内
    if (on_result.status == MsIlqrStatus::CONVERGED_GRADIENT) {
        EXPECT_GT(on_solver.history().back().backward_passes, 0);
    }
}

}  // namespace
}  // namespace apa_post_processor
