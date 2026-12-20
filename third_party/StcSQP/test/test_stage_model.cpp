#include <gtest/gtest.h>
#include <cmath>
#include <memory>

#include "../src/costs/composite_cost.h"
#include "../src/costs/quadratic_tracking.h"
#include "../src/models/bicycle_model_delta.h"
#include "../src/models/bicycle_model_kappa.h"
#include "../src/qp/dense_qp_solver.h"
#include "../src/qp/hpipm_solver.h"
#include "../src/sqp/sqp_algorithm.h"
#include "../src/strategies/manual_hierarchical_strategy.h"

namespace stc_SQP {
namespace {
// 单位控制的积分器，所有分量均在欧氏空间。
class Integrator : public DynamicalSystem {
public:
    // 可变状态维度用于检查第三分量不会被框架环绕。
    explicit Integrator(int size = 1) : size_(size) {}
    // 每个状态配一个控制。
    int nx() const override { return size_; }
    // 控制维度与状态相同。
    int nu() const override { return size_; }
    // 导数为控制本身。
    void evaluate(const Vector&, const Vector& u, Vector& velocity) const override { velocity = u; }
    // 按给定步长精确传播。
    void discretizeAndLinearize(const Vector& x, const Vector& u, double dt,
        double, Vector& next, Matrix& A, Matrix& B) const override
    {
        next = x + dt * u;
        A.setIdentity(size_, size_);
        B = dt * A;
    }
protected:
    // 状态个数。
    int size_;
};

// 保留原轨迹，使判停直接读入已知缺陷。
class ZeroStep : public QPSolver {
public:
    // 只提供零增量，保留装配结果供验证。
    QPSolverStatus solve(const QPData& data, QPSolution& result) override
    {
        result.resize(data.N, data.nx, data.nu);
        return QPSolverStatus::SUCCESS;
    }
    // 无迭代。
    void setTolerance(double) override {}
    // 无缓存。
    void setWarmStart(const QPSolution&) override {}
};

// 给定动力学构造宽盒单步。
StageSegment Segment(std::shared_ptr<DynamicalSystem> dynamics)
{
    StageSegment segment;
    segment.dynamics = dynamics;
    segment.N = 1;
    segment.dt = 1.0;
    segment.x_min = Vector::Constant(dynamics->nx(), -10.0);
    segment.x_max = -segment.x_min;
    segment.u_min = Vector::Constant(dynamics->nu(), -10.0);
    segment.u_max = -segment.u_min;
    return segment;
}

TEST(StageModel, WrappedDefectMatchesConvergence)
{
    // 测试目的：装配与判停应对同一航向采用相同局部差。
    // 流程：固定零增量，令预测与打靶角位于切口两侧。
    // 预期效果：等式右端为正0.02，阈值0.021通过，0.019拒绝。
    MultiStageOCP ocp;
    ocp.addSegment(Segment(std::make_shared<BicycleModelDelta>()));
    Trajectory guess, output;
    guess.resize(1, 5, 2);
    guess.x[0](2) = -M_PI + 0.01;
    guess.x[1](2) = M_PI - 0.01;
    SQPSolver solver(std::make_unique<ZeroStep>());
    solver.options().use_line_search = false;
    solver.options().max_iter = 1;
    solver.options().kkt_tol = 0.021;
    EXPECT_TRUE(solver.solve(ocp, guess, output));
    const auto data = solver.takeQPData();
    ASSERT_TRUE(data);
    EXPECT_NEAR(data->b[0](2), 0.02, 1e-12);
    solver.options().kkt_tol = 0.019;
    EXPECT_FALSE(solver.solve(ocp, guess, output));
}

// 暴露粗细网格间的映射。
class GridAccess : public ManualHierarchicalStrategy {
public:
    using ManualHierarchicalStrategy::ManualHierarchicalStrategy;
    using ManualHierarchicalStrategy::interpolateDynamicsConsistent;
    using ManualHierarchicalStrategy::downsampleTrajectory;
};

TEST(StageModel, UsesPhysicalTimeOnBothGrids)
{
    // 测试目的：分层传播与采样不依赖无效的标量步长。
    // 流程：以单位控制从一段粗网格插到三个非均匀区间。
    // 预期效果：终点为0.6，回采时保持原始终点和控制。
    auto segment = Segment(std::make_shared<Integrator>());
    segment.N = 3;
    segment.dt = 0.0;
    segment.dt_array = {0.1, 0.2, 0.3};
    MultiStageOCP fine;
    fine.addSegment(segment);
    const auto coarse = fine.coarsen(1, 0.0);
    Trajectory input;
    input.resize(1, 1, 1);
    input.u[0](0) = 1.0;
    GridAccess strategy(1, 1, 0, 0);
    auto dense = strategy.interpolateDynamicsConsistent(input, coarse, fine);
    ASSERT_NEAR(dense.x[3](0), 0.6, 1e-12);
    EXPECT_NEAR(dense.x[2](0), 0.3, 1e-12);
    auto reduced = strategy.downsampleTrajectory(dense, fine, coarse);
    EXPECT_NEAR(reduced.x[1](0), 0.6, 1e-12);
    EXPECT_DOUBLE_EQ(reduced.u[0](0), 1.0);
}

TEST(StageModel, LocalCoordinatesRoundTrip)
{
    // 测试目的：模型各自选择流形坐标。
    // 流程：三个系统的第三个分量相差6.2，求差后回缩。
    // 预期效果：仅角度模型取短差，均还原目标状态。
    const std::vector<std::shared_ptr<DynamicalSystem>> systems{
        std::make_shared<Integrator>(3), std::make_shared<BicycleModelKappa>(),
        std::make_shared<BicycleModelDelta>()};
    for (const auto& model : systems) {
        Vector a = Vector::Zero(model->nx()), b = a, result;
        a(2) = 3.1;
        b(2) = -3.1;
        const auto difference = model->difference(a, b);
        EXPECT_NEAR(difference(2), model->nx() == 3 ? 6.2 : 6.2 - 2 * M_PI, 1e-12);
        model->retract(b, 1.0, difference, result);
        EXPECT_TRUE(result.isApprox(a, 1e-12));
    }
}

// 按实际步长和阶段系数加权，末点独立使用一次权重。
class TimedCost : public QuadraticTrackingCost {
public:
    // 运行步使用一个控制，末点控制为空。
    explicit TimedCost(bool terminal = false)
        : QuadraticTrackingCost(Vector::Zero(1), Matrix::Identity(1, 1),
            Matrix::Identity(terminal ? 0 : 1, terminal ? 0 : 1)) {}
    // 值与导数按相同权重缩放。
    void evaluateStage(const CostContext& context, const Vector& x,
        const Vector& u, double& cost, Vector& q, Vector& r, Matrix& Q,
        Matrix& R, Matrix& S) const override
    {
        evaluateGradientAndHessian(x, u, cost, q, r, Q, R, S);
        const double weight = context.terminal ? context.p(0) : context.dt * context.p(0);
        cost *= weight;
        q *= weight;
        r *= weight;
        Q *= weight;
        R *= weight;
        S *= weight;
    }
    // 保留并行副本的逐步行为。
    std::shared_ptr<CostTerm> clone() const override { return std::make_shared<TimedCost>(*this); }
};

// 读取当前轨迹的试步目标。
class MeritAccess : public SQPSolver {
public:
    using SQPSolver::SQPSolver;
    using SQPSolver::computeMerit;
};

TEST(StageModel, RunningContextAndPureTerminal)
{
    // 测试目的：检查非均匀运行步、空代价段和独立末点。
    // 流程：串并行各装配一次并对照试步目标。
    // 预期效果：运行步权重为0.2与0.6，末点权重5只计算一次。
    MultiStageOCP ocp;
    auto segment = Segment(std::make_shared<Integrator>());
    ocp.addSegment(segment);
    segment.N = 2;
    segment.dt_array = {0.1, 0.2};
    segment.stage_params.resize(2);
    segment.stage_params[0].p = Vector::Constant(STAGE_PARAM_DIM, 2.0);
    segment.stage_params[1].p = Vector::Constant(STAGE_PARAM_DIM, 3.0);
    segment.cost = std::make_shared<CompositeCost>(
        std::vector<std::shared_ptr<CostTerm>>{std::make_shared<TimedCost>()});
    ocp.addSegment(segment);
    auto& terminal = ocp.terminal.emplace();
    terminal.cost = std::make_shared<TimedCost>(true);
    terminal.p = Vector::Constant(STAGE_PARAM_DIM, 5.0);
    terminal.x_min = Vector::Constant(1, -1.0);
    terminal.x_max = Vector::Constant(1, 0.75);
    Trajectory input, output;
    input.resize(3, 1, 1);
    input.x[1](0) = 1.0;
    input.x[2](0) = 2.0;
    input.x[3](0) = 0.5;
    for (bool parallel : {false, true}) {
        MeritAccess solver(std::make_unique<ZeroStep>());
        solver.options().use_rti = true;
        solver.options().use_line_search = false;
        solver.options().use_omp = parallel;
        solver.options().omp_parallel_threshold = 1;
        solver.options().merit_penalty = 0.0;
        ASSERT_TRUE(solver.solve(ocp, input, output));
        EXPECT_NEAR(solver.computeMerit(output), 1.925, 1e-12);
        // 零方向保留过程和末点目标，漏掉任一基值都会产生虚假下降。
        ASSERT_EQ(solver.report().iterations.size(), 1u);
        const auto& record = solver.report().iterations.front();
        EXPECT_NEAR(record.before.running, 1.3, 1e-12);
        EXPECT_NEAR(record.before.terminal, 0.625, 1e-12);
        EXPECT_NEAR(record.predicted, 0.0, 1e-12);
        auto qp = solver.takeQPData();
        EXPECT_NEAR(qp->Q[1](0,0), 0.2, 1e-12);
        EXPECT_NEAR(qp->R[2](0,0), 0.6, 1e-12);
        EXPECT_NEAR(qp->q[2](0), 1.2, 1e-12);
        EXPECT_NEAR(qp->Q[3](0,0), 5.0, 1e-12);
        EXPECT_NEAR(qp->q[3](0), 2.5, 1e-12);
        EXPECT_DOUBLE_EQ(qp->ubx[3](0), 0.25);
    }
}

// 根据是否有控制选择运行或末点标量行。
class Upper : public Constraint {
public:
    // 上界适用于本节点的控制或末状态。
    explicit Upper(double limit) : limit_(limit) {}
    // 一条标量不等式。
    int ng() const override { return 1; }
    // 计算越界量。
    void evaluate(const Vector& x, const Vector& u, const Vector&, Vector& g) const override
    {
        g = Vector::Constant(1, (u.size() ? u(0) : x(0)) - limit_);
    }
    // 末点雅可比不含控制列。
    void jacobian(const Vector& x, const Vector& u, const Vector&, Matrix& C, Matrix& D) const override
    {
        C = Matrix::Constant(1, x.size(), u.size() ? 0.0 : 1.0);
        D = Matrix::Ones(1, u.size());
    }
    // 逐线程独立副本。
    std::shared_ptr<Constraint> clone() const override { return std::make_shared<Upper>(*this); }
protected:
    // 标量限值。
    double limit_;
};

// 构造针对第一条一般行的旧式逐步配置。
SoftConstraintConfig LegacySlack()
{
    SoftConstraintConfig cfg;
    cfg.ns = 1;
    cfg.idxs = {0};
    cfg.Zl = cfg.zl = cfg.zu = Vector::Zero(1);
    cfg.Zu = Vector::Ones(1);
    return cfg;
}

// 框架测试入口把日志写到标准输出，捕获后再断言，避免改变全局日志回调。
std::string RejectedBinding(const MultiStageOCP& ocp, const SoftConstraintConfig& legacy)
{
    SQPSolver solver(std::make_unique<ZeroStep>());
    solver.options().soft_constraint_config = legacy;
    Trajectory guess, output;
    guess.resize(ocp.totalSteps(), ocp.nx(), ocp.nu());
    testing::internal::CaptureStdout();
    const bool solved = solver.solve(ocp, guess, output);
    const auto log = testing::internal::GetCapturedStdout();
    EXPECT_FALSE(solved);
    EXPECT_TRUE(output.x.empty());
    EXPECT_NE(log.find("[ERROR]"), std::string::npos) << log;
    return log;
}

TEST(StageRows, ReportsMixedSlackAtRunningAndTerminalNodes)
{
    // 测试目的：混用旧配置与节点配置时能定位实际冲突。
    // 流程：先在第二段首步声明软行，再将该行移到末点。
    // 预期效果：两次均拒绝，日志区分运行步2和末点3。
    MultiStageOCP ocp;
    auto segment = Segment(std::make_shared<Integrator>());
    segment.N = 2;
    segment.constraints.push_back(std::make_shared<Upper>(1.0));
    ocp.addSegment(segment);
    segment.N = 1;
    segment.soft_rows.push_back({0, 1.0, 0.0});
    ocp.addSegment(segment);
    const auto running = RejectedBinding(ocp, LegacySlack());
    EXPECT_NE(running.find("running node=2"), std::string::npos) << running;
    EXPECT_NE(running.find("cannot mix"), std::string::npos) << running;
    ocp.segments().back().soft_rows.clear();
    auto& terminal = ocp.terminal.emplace();
    terminal.constraints = segment.constraints;
    terminal.soft_rows = segment.soft_rows;
    const auto end = RejectedBinding(ocp, LegacySlack());
    EXPECT_NE(end.find("terminal node=3"), std::string::npos) << end;
    EXPECT_NE(end.find("cannot mix"), std::string::npos) << end;
}

TEST(StageRows, ReportsLegacyLayoutAndInactiveRow)
{
    // 测试目的：区分全局配置错误与节点行号越界。
    // 流程：第二段没有一般行，分别传入缺失权重和格式正确的旧配置。
    // 预期效果：前者报告配置错误，后者指出节点、行号和有效行数。
    MultiStageOCP ocp;
    auto segment = Segment(std::make_shared<Integrator>());
    segment.constraints.push_back(std::make_shared<Upper>(1.0));
    ocp.addSegment(segment);
    segment.constraints.clear();
    ocp.addSegment(segment);
    auto malformed = LegacySlack();
    malformed.Zu.resize(0);
    const auto global = RejectedBinding(ocp, malformed);
    EXPECT_NE(global.find("Invalid legacy slack"), std::string::npos) << global;
    EXPECT_NE(global.find("dimension mismatch"), std::string::npos) << global;
    EXPECT_NE(global.find("ns=1"), std::string::npos) << global;
    EXPECT_NE(global.find("ng_max=1"), std::string::npos) << global;
    const auto local = RejectedBinding(ocp, LegacySlack());
    EXPECT_NE(local.find("running node=1"), std::string::npos) << local;
    EXPECT_NE(local.find("row=0"), std::string::npos) << local;
    EXPECT_NE(local.find("active_rows=0"), std::string::npos) << local;
}

TEST(StageRows, RebindsValidLegacyRowsAfterRejection)
{
    // 测试目的：配置错误不能污染下一次合法求解。
    // 流程：先传重复行，再复用求解器和数值池传入合法配置。
    // 预期效果：拒绝原因明确，重绑后仅运行步的第一行被软化。
    MultiStageOCP ocp;
    auto segment = Segment(std::make_shared<Integrator>());
    segment.constraints = {std::make_shared<Upper>(1.0), std::make_shared<Upper>(2.0)};
    ocp.addSegment(segment);
    SQPSolver solver(std::make_unique<ZeroStep>());
    solver.options().use_rti = true;
    solver.options().use_line_search = false;
    auto& legacy = solver.options().soft_constraint_config;
    legacy.ns = 2;
    legacy.idxs = {0, 0};
    legacy.Zl = legacy.zu = legacy.zl = Vector::Zero(2);
    legacy.Zu = Vector::Ones(2);
    Trajectory guess, output;
    guess.resize(1, 1, 1);
    testing::internal::CaptureStdout();
    const bool solved = solver.solve(ocp, guess, output);
    const auto log = testing::internal::GetCapturedStdout();
    EXPECT_FALSE(solved);
    EXPECT_NE(log.find("duplicate row=0"), std::string::npos) << log;
    solver.setExternalQPData(solver.takeQPData());
    legacy = LegacySlack();
    ASSERT_TRUE(solver.solve(ocp, guess, output));
    const auto data = solver.takeQPData();
    ASSERT_TRUE(data);
    EXPECT_EQ(data->softAt(0).idxs, std::vector<int>{0});
    EXPECT_EQ(data->softAt(1).ns, 0);
}

TEST(StageModel, MixedRowsReachBothBackends)
{
    // 测试目的：硬行后追加软行，段间行数不同，末点有独立硬行。
    // 流程：装配后分别求解稠密和结构化QP，检查布局和解。
    // 预期效果：首个控制受硬行限制，末点受硬行限制，软行允许违反。
    MultiStageOCP ocp;
    auto segment = Segment(std::make_shared<Integrator>());
    segment.cost = std::make_shared<QuadraticTrackingCost>(
        Vector::Zero(1), Matrix::Zero(1,1), Matrix::Identity(1,1));
    segment.constraints.push_back(std::make_shared<Upper>(0.1));
    segment.addSoftConstraint(std::make_shared<Upper>(-0.2), 1.0, 0.1);
    ocp.addSegment(segment);
    segment.constraints.clear();
    segment.soft_rows.clear();
    ocp.addSegment(segment);
    auto& terminal = ocp.terminal.emplace();
    terminal.cost = std::make_shared<QuadraticTrackingCost>(
        Vector::Constant(1, 3.0), 10.0 * Matrix::Identity(1,1), Matrix(0,0));
    terminal.constraints.push_back(std::make_shared<Upper>(1.0));
    terminal.soft_rows.push_back({1, 2.0, 0.1});
    terminal.constraints.push_back(std::make_shared<Upper>(0.9));
    Trajectory guess, output;
    guess.resize(2,1,1);
    SQPSolver solver(std::make_unique<ZeroStep>());
    solver.options().use_line_search = false;
    solver.options().use_rti = true;
    ASSERT_TRUE(solver.solve(ocp, guess, output));
    auto data = solver.takeQPData();
    ASSERT_EQ(data->active_rows, (std::vector<int>{2,0,2}));
    EXPECT_EQ(data->softAt(0).idxs, std::vector<int>{1});
    EXPECT_EQ(data->softAt(1).ns, 0);
    EXPECT_DOUBLE_EQ(data->softAt(2).Zu(0), 2.0);
    // 非活动区间的填充值不能改变解。
    data->d[1].setConstant(-100.0);
    DenseQPSolver dense;
    HPIPMQPSolver hpipm(2,1,1,1,1,2,1);
    for (QPSolver& backend : std::vector<std::reference_wrapper<QPSolver>>{dense, hpipm}) {
        SCOPED_TRACE(backend.slackDim() == 0 ? "Dense" : "HPIPM");
        QPSolution solution;
        backend.setTolerance(1e-9);
        ASSERT_EQ(backend.solve(*data, solution), QPSolverStatus::SUCCESS);
        EXPECT_NEAR(solution.u[0](0), 0.1, 1e-6);
        EXPECT_NEAR(solution.x[2](0), 1.0, 1e-6);
        ASSERT_EQ(solution.s.size(), 3u);
        EXPECT_NEAR(solution.s[0](0), 0.3, 1e-6);
        EXPECT_EQ(solution.s[1].size(), 0);
        EXPECT_NEAR(solution.s[2](0), 0.1, 1e-6);
    }
}

TEST(StageModel, NodeIntersectionFixedStartAndTerminalRow)
{
    // 测试目的：自定义节点盒不能被初态固定或相邻段覆盖。
    // 流程：构造两段交集、末点独有不等式，再改变初态及交集。
    // 预期效果：共享盒取交，末点违反阻止判停，非法初态被拒绝。
    auto segment = Segment(std::make_shared<Integrator>());
    segment.node_bounds.resize(2);
    segment.node_bounds[1].x_min = Vector::Constant(1,-0.5);
    segment.node_bounds[1].x_max = Vector::Constant(1,0.8);
    MultiStageOCP ocp;
    ocp.addSegment(segment);
    segment.node_bounds.clear();
    segment.x_max(0) = 0.4;
    ocp.addSegment(segment);
    auto& terminal = ocp.terminal.emplace();
    terminal.constraints.emplace_back(std::make_shared<Upper>(-0.1));
    Trajectory guess, output;
    guess.resize(2,1,1);
    MeritAccess solver(std::make_unique<ZeroStep>());
    solver.options().use_line_search = false;
    solver.options().max_iter = 1;
    EXPECT_FALSE(solver.solve(ocp,guess,output));
    ASSERT_EQ(output.x.size(), 3u);
    EXPECT_NEAR(solver.computeMerit(output), 0.1 * solver.options().merit_penalty, 1e-9);
    const auto data = solver.takeQPData();
    EXPECT_EQ(data->active_rows, (std::vector<int>{0,0,1}));
    EXPECT_DOUBLE_EQ(data->lbx[1](0), -0.5);
    EXPECT_DOUBLE_EQ(data->ubx[1](0), 0.4);
    EXPECT_DOUBLE_EQ(data->lbx[0](0), 0.0);
    EXPECT_DOUBLE_EQ(data->ubx[0](0), 0.0);
    terminal.constraints.clear();
    EXPECT_TRUE(solver.solve(ocp,guess,output));
    guess.x[0](0) = 11.0;
    solver.options().use_rti = true;
    EXPECT_FALSE(solver.solve(ocp,guess,output));
    ocp.segments()[1].x_max(0) = -1.0;
    EXPECT_FALSE(ocp.validate());
    EXPECT_THROW(ocp.coarsen(1,0.0), std::invalid_argument);
}

TEST(StageModel, TerminalOnlyHardRowAndPackedColumns)
{
    // 测试目的：末点约束用紧凑列距，未激活填充不得参与求解。
    // 流程：一般行容量为三，终端只限定第二个状态，切换后端布局。
    // 预期效果：两个后端都准确遵守末点上界，改变行数后恢复自由解。
    QPData data(1,2,2,3);
    data.active_rows = {0,1};
    data.A[0].setIdentity();
    data.B[0].setIdentity();
    data.Q[1].setIdentity();
    data.q[1] << -2.0, -4.0;
    data.R[0].setIdentity();
    data.lbx[1].setConstant(-10.0);
    data.ubx[1].setConstant(10.0);
    data.lbu[0].setConstant(-10.0);
    data.ubu[0].setConstant(10.0);
    data.C[1](0,1) = 1.0;
    data.d[1] << 0.4,-1.0,-1.0;
    DenseQPSolver dense;
    HPIPMQPSolver structured(1,2,2,2,2,3,0);
    for (int rows : {1,0,1}) {
        data.active_rows[1] = rows;
        for (QPSolver& solver : std::vector<std::reference_wrapper<QPSolver>>{dense,structured}) {
            QPSolution solution;
            solver.setTolerance(1e-9);
            ASSERT_EQ(solver.solve(data,solution),QPSolverStatus::SUCCESS);
            EXPECT_NEAR(solution.x[1](0), 1.0, 1e-6);
            EXPECT_NEAR(solution.x[1](1), rows ? 0.4 : 2.0, 1e-6);
        }
    }
}

TEST(StageModel, NonuniformTransferDoesNotResetSharedState)
{
    // 测试目的：分段细化时保留上一段实际传播的共享状态。
    // 流程：粗网格中间节点故意带有缺陷，两段控制均为一。
    // 预期效果：首段末状态为0.6，第二段从该状态继续积分至1.2。
    auto segment = Segment(std::make_shared<Integrator>());
    segment.N = 3;
    segment.dt_array = {0.1, 0.2, 0.3};
    MultiStageOCP fine;
    fine.addSegment(segment);
    fine.addSegment(segment);
    const auto coarse = fine.coarsen(2, 0.0);
    Trajectory input;
    input.resize(2,1,1);
    input.u[0](0) = input.u[1](0) = 1.0;
    input.x[1](0) = 2.0;
    GridAccess strategy(1,1,0,0);
    const auto result = strategy.interpolateDynamicsConsistent(input, coarse, fine);
    EXPECT_NEAR(result.x[3](0), 0.6, 1e-12);
    EXPECT_NEAR(result.x[6](0), 1.2, 1e-12);
}
}
}

namespace stc_SQP {
TEST(StageRows, InvalidSlackAndUnsupportedHierarchy)
{
    // 测试目的：错误软行和无法映射的节点边界不能被悄悄忽略。
    // 流程：对空约束声明软行，再给分层策略传入固定节点盒。
    // 预期效果：非法声明不通过校验，分层求解在粗化前拒绝。
    MultiStageOCP ocp;
    auto segment = Segment(std::make_shared<Integrator>());
    segment.soft_rows.push_back({0,1.0,1.0});
    ocp.addSegment(segment);
    EXPECT_FALSE(ocp.validate());
    ocp.segments().front().soft_rows.clear();
    ocp.segments().front().node_bounds.resize(2);
    Trajectory guess, result;
    guess.resize(1,1,1);
    EXPECT_FALSE(ManualHierarchicalStrategy(1,1,0,0).solve(ocp,guess,result));
}
}

namespace stc_SQP {
TEST(Iteration, PositiveSlackAndShooting)
{
    // 测试目的：正确区分硬等式、原始超限和松弛后的可行性。
    // 流程：先求解单步积分器，再固定控制，迫使软行使用单位松弛。
    // 预期效果：前者到达解析解，后者收敛且松弛代价为2。
    auto segment = Segment(std::make_shared<Integrator>());
    segment.cost = std::make_shared<QuadraticTrackingCost>(
        Vector::Zero(1), Matrix::Identity(1,1), Matrix::Identity(1,1));
    MultiStageOCP ocp;
    ocp.addSegment(segment);
    Trajectory input, result;
    input.resize(1,1,1);
    input.x[0](0) = 1;
    MeritAccess dense(std::make_unique<DenseQPSolver>());
    ASSERT_TRUE(dense.solve(ocp, input, result));
    EXPECT_NEAR(result.x[1](0), 0.5, 1e-7);
    EXPECT_NEAR(result.u[0](0), -0.5, 1e-7);
    auto& stage = ocp.segments().front();
    stage.u_min(0) = stage.u_max(0) = 0;
    stage.addSoftConstraint(std::make_shared<Upper>(-1), 2, 1);
    input.x[0](0) = 0;
    MeritAccess soft(std::make_unique<HPIPMQPSolver>(1,1,1,1,1,1,1));
    const bool solved = soft.solve(ocp, input, result);
    ASSERT_FALSE(soft.report().iterations.empty());
    const auto& record = soft.report().iterations.back();
    EXPECT_TRUE(solved) << static_cast<int>(soft.report().reason) << " prediction="
        << record.predicted << " violation=" << record.full.infeasibility
        << " direction=" << record.direction << " slack=" << record.qp_slack;
    EXPECT_NEAR(record.after.slack, 1, 1e-9);
    EXPECT_NEAR(record.after.raw, 1, 1e-9);
    EXPECT_DOUBLE_EQ(record.after.hard, 0);
    ASSERT_EQ(result.x.size(), 2u);
    EXPECT_NEAR(soft.computeMerit(result), 2, 1e-7);
}

TEST(Iteration, RtiAndInvalidReuse)
{
    // 测试目的：区分单步完成与收敛，复用输出不泄漏旧解。
    // 流程：零步RTI后复用同一个容器并传入非法初值。
    // 预期效果：第一次完成但未判停，第二次清空输出。
    MultiStageOCP ocp;
    ocp.addSegment(Segment(std::make_shared<Integrator>()));
    SQPSolver solver(std::make_unique<ZeroStep>());
    solver.options().use_rti = true;
    Trajectory input, result;
    input.resize(1,1,1);
    ASSERT_TRUE(solver.solve(ocp, input, result));
    EXPECT_FALSE(solver.converged());
    input.x.clear();
    EXPECT_FALSE(solver.solve(ocp, input, result));
    EXPECT_TRUE(result.x.empty());
    EXPECT_TRUE(result.u.empty());
}
}

namespace stc_SQP {
// 首轮修正标量打靶，第二轮返回带脏增量的失败码。
class FailingRetry : public ZeroStep {
public:
    // 模拟两轮不同退出，便于验证候选来源。
    QPSolverStatus solve(const QPData& data, QPSolution& result) override
    {
        result.resize(data.N, data.nx, data.nu);
        ++calls_;
        result.x[1](0) = calls_ == 1 ? 1 : 99;
        return calls_ == 1 ? QPSolverStatus::SUCCESS : QPSolverStatus::MAX_ITER_REACHED;
    }
protected:
    // 本次后端调用序号。
    int calls_ = 0;
};

TEST(Iteration, RetainsOnlyAcceptedPointOnBackendLimit)
{
    // 测试目的：后端到限与外层预算耗尽有不同证据。
    // 流程：先注入一次成功和一次失败，再用零方向保留原始缺陷。
    // 预期效果：失败点不覆盖首步，零方向不掩盖打靶缺陷。
    MultiStageOCP ocp;
    ocp.addSegment(Segment(std::make_shared<Integrator>()));
    Trajectory input, output;
    input.resize(1,1,1);
    input.x[0](0) = 1;
    SQPSolver solver(std::make_unique<FailingRetry>());
    EXPECT_FALSE(solver.solve(ocp, input, output));
    ASSERT_EQ(solver.report().iterations.size(), 2u);
    EXPECT_EQ(solver.report().accepted, 1);
    EXPECT_EQ(solver.report().reason, StopReason::QP_FAILURE);
    EXPECT_EQ(solver.report().iterations.back().status, QPSolverStatus::MAX_ITER_REACHED);
    ASSERT_EQ(output.x.size(), 2u);
    EXPECT_DOUBLE_EQ(output.x[1](0), 1);
    SQPSolver stalled(std::make_unique<ZeroStep>());
    stalled.options().max_iter = 1;
    EXPECT_FALSE(stalled.solve(ocp, input, output));
    EXPECT_EQ(stalled.report().reason, StopReason::ITERATION_LIMIT);
    EXPECT_DOUBLE_EQ(stalled.report().iterations.back().after.dynamics, 1);
}
}

namespace stc_SQP {
TEST(Iteration, IntegratesOnlySelectedSoftRows)
{
    // 测试目的：逐行区分时间密度和一次性罚项。
    // 流程：非均匀两步各有单位松弛，只有首行按秒计费。
    // 预期效果：运行步分别计0.1和0.9秒，另一行仍按节点计费。
    auto segment = Segment(std::make_shared<Integrator>());
    segment.N = 2;
    segment.dt_array = {0.1,0.9};
    segment.addSoftConstraint(std::make_shared<Upper>(-1), 2, 1);
    segment.addSoftConstraint(std::make_shared<Upper>(-1), 2, 1);
    segment.soft_rows[0].integrate = true;
    MultiStageOCP ocp;
    ocp.addSegment(segment);
    Trajectory input, result;
    input.resize(2,1,1);
    MeritAccess solver(std::make_unique<ZeroStep>());
    ASSERT_TRUE(solver.solve(ocp, input, result));
    EXPECT_NEAR(solver.computeMerit(result), 6, 1e-12);
    // 直接检查后端读取的逐行罚权，防止总和正确却绑错步长。
    const auto qp = solver.takeQPData();
    ASSERT_TRUE(qp);
    for (int k = 0; k < segment.N; ++k) {
        const auto& soft = qp->softAt(k);
        ASSERT_EQ(soft.ns, 2);
        EXPECT_DOUBLE_EQ(soft.zu(0), segment.dt_array[k]);
        EXPECT_DOUBLE_EQ(soft.Zu(0), 2.0 * segment.dt_array[k]);
        EXPECT_DOUBLE_EQ(soft.zu(1), 1.0);
        EXPECT_DOUBLE_EQ(soft.Zu(1), 2.0);
    }
}
}

namespace stc_SQP {
TEST(Iteration, InvalidQpDropsOldPrimalAndDiagnostics)
{
    // 测试目的：上一次成功的增量和统计不泄漏到失败调用。
    // 流程：两种凝聚设置下先显式热启动，再提交异维问题并重试。
    // 预期效果：实际模式1、无IPM、0，失败时解为空。
    for (int cond : {-1, 2}) {
        HPIPMQPSolver solver(4,1,1,1,1,0,0,cond);
        QPData qp(4,1,1,0), wrong(1,1,1,0);
        qp.reset();
        for (auto& Q : qp.Q) {
            Q.setIdentity();
        }
        for (auto& R : qp.R) {
            R.setIdentity();
        }
        QPSolution sol;
        sol.resize(4,1,1);
        solver.setWarmStart(sol);
        ASSERT_EQ(solver.solve(qp,sol), QPSolverStatus::SUCCESS);
        EXPECT_EQ(solver.diagnostics().warm_start, 1);
        EXPECT_EQ(solver.diagnostics().raw_status, 0);
        solver.setWarmStart(sol);
        EXPECT_EQ(solver.solve(wrong,sol), QPSolverStatus::INVALID_ARGUMENT);
        EXPECT_TRUE(sol.x.empty());
        EXPECT_TRUE(sol.u.empty());
        EXPECT_EQ(solver.diagnostics().raw_status, -1);
        EXPECT_EQ(solver.lastIterations(), 0);
        ASSERT_EQ(solver.solve(qp,sol), QPSolverStatus::SUCCESS);
        EXPECT_EQ(solver.diagnostics().warm_start, 0);
    }
}
}
