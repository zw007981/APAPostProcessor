#include <gtest/gtest.h>

#include "../src/core/MINCO_XY/spatial/spatial_optimizer.h"

namespace apa_post_processor {
namespace {
using Point = Eigen::Vector2d;

// 两片直线只扰动内点，固定两端位姿和零转角。
SpatialProblem Perturbed(double offset) {
    SpatialLeg leg;
    leg.start = {{0, 0}, 0, 0., true};
    leg.finish = {{4, 0}, 0, 0., true};
    leg.widths = {2, 2};
    leg.points = {{2, offset}};
    return {3, 0.47728, {leg}};
}

// 可行与超限的横移初值均须真实改善，直线是独立下界。
TEST(SpatialOptimizer, SingleLegRecovery) {
    for (double offset : {0.3, 0.04}) {
        const SpatialOptimizer solver(Perturbed(offset));
        const auto result = solver.solve();
        EXPECT_EQ(result.original.feasible, offset < 0.1);
        ASSERT_EQ(result.choice, SpatialChoice::OPTIMIZED);
        ASSERT_TRUE(result.selected.feasible);
        EXPECT_LT(result.selected.cost, result.original.cost);
        EXPECT_NEAR(result.selected.cost, 4, 1e-8);
        const auto& curve = result.selected.segments.at(0);
        EXPECT_EQ(curve.gear, 1);
        EXPECT_LT(curve.atLength(0).position.norm(), 1e-10);
        EXPECT_LT((curve.atLength(curve.length).position - Point(4, 0)).norm(),
                  1e-10);
    }
}
// 明确方向时保留毫米级反向段，同向重复点只保留一次。
TEST(SpatialOptimizer, RecoverObservations) {
    const SpatialTrace a{1, {{0, 0, 3.13}, {-1, 0, -3.13}, {-1, 0, -3.13}}};
    const SpatialTrace b{1, {{-1, 0, -3.13}, {-2, 0, -3.12}}};
    const SpatialTrace c{-1, {{-2, 0, -3.12}, {-1.992, 0, -3.12}}};
    const auto input = RecoverSpatial({a, b, c}, 3, 0.47728);
    ASSERT_EQ(input.legs.size(), 2u);
    EXPECT_EQ(input.legs.front().observations.size(), 3u);
    EXPECT_LT(std::abs(*input.legs.front().start.steer), 0.1);
    EXPECT_FALSE(input.legs.back().finish.steer);
    EXPECT_NEAR(input.legs.back().widths.front(), 0.008, 1e-10);
    EXPECT_THROW(RecoverSpatial({{0, a.samples}}, 3, 0.47728),
                 std::invalid_argument);
    EXPECT_THROW(RecoverSpatial({{3, a.samples}}, 3, 0.47728),
                 std::invalid_argument);
    EXPECT_THROW(RecoverSpatial({{1, {{0, 0, 0}, {0, 0, 1}}}}, 3, 0.47728),
                 std::invalid_argument);
    EXPECT_THROW(RecoverSpatial({a, c}, 3, 0.47728), std::invalid_argument);
}

// FR给出可行往返直线，扰动共享方向后比较冻结和开放两种装配。
SpatialProblem Junction(double angle) {
    SpatialLeg a, b;
    a.start = {{0, 0}, 0, 0., true};
    a.finish = {{2, 0}, angle, 0., true};
    a.widths = {2};
    a.max_length = 2.2;
    b.start = a.finish;
    b.gear = -1;
    b.finish = {{1, 0}, 0, 0., true};
    b.widths = {1};
    return {3, 0.47728, {a, b}};
}

// 指定直线的物理长度小于参数跨度，解析求积检查软罚在阈值连续。
TEST(SpatialOptimizer, StretchPenaltyValue) {
    auto input = Junction(0);
    input.legs.front().widths = {2.9};
    const SpatialOptimizer solver(input);
    Eigen::VectorXd gradient;
    double expected = 1;
    for (int j = 0; j <= 16; ++j) {
        const double z = j / 16.;
        const double h = 1 + (2 / 2.9 - 1) * 30 * z * z * (1 - z) * (1 - z);
        const double deficit = std::max(0., 0.5 - h);
        const double weight = (j == 0 || j == 16) ? 0.5 : 1.;
        expected += 2.9 / 16 * weight * h * (1 + 1000 * deficit * deficit);
    }
    EXPECT_NEAR(solver.objective(solver.initial(), gradient), expected, 1e-10);
}

// 同一长度预算下，固定角度超过转向能力，开放后须恢复。
TEST(SpatialOptimizer, OpenJunction) {
    const auto input = Junction(0.5);
    EXPECT_GT(0.5, 2.2 * std::tan(input.limit) / 3);
    EXPECT_EQ(SpatialOptimizer(input, {false}).solve().choice,
              SpatialChoice::FAILED);
    const auto result = SpatialOptimizer(input).solve();
    ASSERT_EQ(result.choice, SpatialChoice::OPTIMIZED);
    const auto& a = result.selected.segments[0];
    const auto& b = result.selected.segments[1];
    EXPECT_LE(a.length, 2.2);
    EXPECT_LT(std::abs(a.finish.heading), 0.38);
    EXPECT_EQ(a.finish.heading, b.start.heading);
    EXPECT_EQ(a.finish.position, b.start.position);
}

// 非对称多段、异号转角和刚体变换下逐列检查伴随。
void CheckGradient(const SpatialProblem& problem) {
    SpatialOptimizer solver(problem);
    const auto x = solver.initial();
    Eigen::VectorXd gradient;
    solver.objective(x, gradient);
    double worst = 0;
    double near_zero = 0;
    for (int i = 0; i < x.size(); ++i) {
        SCOPED_TRACE(i);
        const auto difference = [&](double step) {
            const auto value = [&](int offset) {
                Eigen::VectorXd trial = x, unused;
                trial[i] += offset * step;
                return solver.objective(trial, unused);
            };
            return (value(-2) - 8 * value(-1) + 8 * value(1) - value(2)) /
                   (12 * step);
        };
        // 大梯度列的截断误差可能主导对拍，仅允许折半一次。
        constexpr double STEP = 2e-5;
        const auto relative = [&](double estimate) {
            return std::abs(estimate - gradient[i]) /
                   std::max({1., std::abs(estimate), std::abs(gradient[i])});
        };
        double estimate = difference(STEP);
        if (relative(estimate) > 1e-6) {
            estimate = difference(STEP / 2);
        }
        ASSERT_TRUE(std::isfinite(estimate));
        const double error = std::abs(estimate - gradient[i]);
        worst = std::max(worst, relative(estimate));
        if (std::abs(gradient[i]) < 1e-7) {
            near_zero = std::max(near_zero, error);
        }
    }
    std::cout << "spatial gradient n=" << x.size() << " relative=" << worst
              << " near_zero=" << near_zero << '\n';
    EXPECT_LE(worst, 1e-6);
}

// 分别覆盖零梯度、曲率超限、伸缩率和长度软罚活跃区。
TEST(SpatialOptimizer, PenaltyAdjoint) {
    CheckGradient(Perturbed(0));
    CheckGradient(Perturbed(0.3));
    auto scaled = Junction(0);
    scaled.legs.front().widths = {2.9};
    scaled.legs.front().max_length = 1.95;
    CheckGradient(scaled);
}

// 非对称两段分别使用保持和独立转角参数化。
SpatialProblem AsymmetricPair(bool resteer) {
    auto problem = Junction(0.035);
    auto& legs = problem.legs;
    legs[0].points = {{0.9, 0.017}};
    legs[0].widths = {0.9, 1.1};
    legs[0].finish.fixed = false;
    legs[0].finish.steer = 0.13;
    legs[1].start = legs[0].finish;
    if (resteer) {
        legs[0].resteer = true;
        legs[1].start.steer = -0.08;
    }
    return problem;
}

// 同一列应叠加交界两侧的转角梯度。
TEST(SpatialOptimizer, HeldSteeringAdjoint) {
    CheckGradient(AsymmetricPair(false));
}

// 停车打轮允许异号转角，两列应分别反传。
TEST(SpatialOptimizer, IndependentSteeringAdjoint) {
    CheckGradient(AsymmetricPair(true));
}

// 追加前进段，第二个交界使用共享转角。
SpatialProblem ThreeLegs() {
    auto problem = AsymmetricPair(true);
    auto& legs = problem.legs;
    SpatialLeg last;
    last.start = legs.back().finish;
    last.start.fixed = false;
    last.start.steer = 0.1;
    legs.back().finish = last.start;
    last.finish = {{2.4, 0.02}, 0.01, 0.09, false};
    last.widths = {1.4};
    legs.push_back(last);
    return problem;
}

// 三段联合反传和求解应共用换挡边界。
TEST(SpatialOptimizer, ThreeLegAdjoint) {
    const auto problem = ThreeLegs();
    CheckGradient(problem);
    // 开放两处共享位姿及非零转角，验证三段一起更新仍保持边界一致。
    const auto joint = SpatialOptimizer(problem, {true, 20}).solve();
    ASSERT_GT(joint.accepted, 0);
    ASSERT_TRUE(joint.selected.feasible);
    ASSERT_EQ(joint.selected.segments.size(), 3u);
    const auto& selected = joint.selected.segments;
    EXPECT_EQ(selected[1].finish.position, selected[2].start.position);
    EXPECT_EQ(selected[1].finish.curvature, selected[2].start.curvature);
    EXPECT_EQ(selected[0].finish.heading, selected[1].start.heading);
}

// 对所有边界和内点一起施加刚体变换。
SpatialProblem TransformedLegs() {
    auto problem = ThreeLegs();
    for (auto& leg : problem.legs) {
        for (auto& point : leg.points) {
            point = Eigen::Rotation2Dd(1.2) * point + Point(2, -1);
        }
        const auto transform = [](SpatialEnd& end) {
            end.position =
                Eigen::Rotation2Dd(1.2) * end.position + Point(2, -1);
            end.heading += 1.2;
        };
        transform(leg.start);
        transform(leg.finish);
    }
    return problem;
}

// 旋转平移后的全局变量仍应与差分一致。
TEST(SpatialOptimizer, RigidTransformAdjoint) {
    CheckGradient(TransformedLegs());
}

// 逆向遍历时必须同时翻转挡位和参数分片。
TEST(SpatialOptimizer, ReverseTraversalAdjoint) {
    auto problem = TransformedLegs();
    auto& legs = problem.legs;
    legs.pop_back();
    std::reverse(legs.begin(), legs.end());
    for (auto& leg : legs) {
        std::swap(leg.start, leg.finish);
        std::reverse(leg.points.begin(), leg.points.end());
        std::reverse(leg.widths.begin(), leg.widths.end());
        leg.gear = -leg.gear;
        leg.resteer = true;
    }
    CheckGradient(problem);
    // 换用反向车身坐标系，几何不变，挡位和运动学曲率一起翻转。
    const auto before = SpatialOptimizer(problem);
    Eigen::VectorXd unused;
    const double old_cost = before.objective(before.initial(), unused);
    for (auto& leg : legs) {
        leg.gear = -leg.gear;
        leg.start.heading += M_PI;
        leg.finish.heading += M_PI;
        leg.start.steer = -*leg.start.steer;
        leg.finish.steer = -*leg.finish.steer;
    }
    const auto after = SpatialOptimizer(problem);
    EXPECT_NEAR(old_cost, after.objective(after.initial(), unused), 1e-9);
    CheckGradient(problem);
}

// 保持模式硬角冲突必须拒绝，停车打轮能力需显式开启。
TEST(SpatialOptimizer, HardAngles) {
    auto input = Junction(0);
    input.legs[1].start.steer = -0.1;
    EXPECT_THROW((void)SpatialOptimizer(input), std::invalid_argument);
    input.legs[0].resteer = true;
    const auto result = SpatialOptimizer(input, {false}).solve();
    ASSERT_TRUE(result.original.feasible);
    EXPECT_NEAR(result.original.segments.back().atLength(0).steer, -0.1, 1e-10);
}

// 非正则初值无论是否命中求积点，都必须在固定判定或迭代前退出。
TEST(SpatialOptimizer, InvalidInitialGeometry) {
    auto fold = Junction(0);
    fold.legs.resize(1);
    auto& leg = fold.legs.front();
    leg.finish.position.setZero();
    const auto check = [&](bool finite_cost) {
        const auto result = SpatialOptimizer(fold).solve();
        EXPECT_EQ(result.choice, SpatialChoice::FAILED);
        EXPECT_EQ(result.stop, SpatialStop::INVALID);
        EXPECT_EQ(result.accepted, 0);
        EXPECT_TRUE(result.selected.segments.empty());
        EXPECT_EQ(std::isfinite(result.original.cost), finite_cost);
        ASSERT_EQ(result.original.segments.size(), 1u);
        EXPECT_EQ(result.original.segments.front().check.status,
                  SpatialStatus::SINGULAR);
        EXPECT_EQ(result.original.failure, "geometry 0 SINGULAR");
    };
    // 两个零点都在网格之间，求积目标仍可计算。
    check(true);
    // 单片中点导数为1+15/8×(位移/片宽−1)，此处恰为零。
    leg.finish.position.x() = 14.0 / 15;
    check(false);
    // 开放内点后仍有内部折返，不能带病进入迭代。
    leg.finish.position.setZero();
    leg.widths = {1, 1};
    leg.points = {{0.25, 0}};
    check(true);
}

// 前段超限可修复，但不能掩盖后段的非正则初值。
TEST(SpatialOptimizer, LaterSingularity) {
    auto problem = Junction(0.5);
    problem.legs.back().finish = problem.legs.back().start;
    const auto result = SpatialOptimizer(problem).solve();
    ASSERT_EQ(result.original.segments.size(), 2u);
    EXPECT_EQ(result.original.failure, "geometry 0 EXCESS");
    EXPECT_EQ(result.original.segments[1].check.status, SpatialStatus::SINGULAR);
    EXPECT_EQ(result.stop, SpatialStop::INVALID);
    EXPECT_EQ(result.accepted, 0);
}

// 初始峰值位于舍入带，避免把无法证明的状态归为预算耗尽。
TEST(SpatialOptimizer, UnresolvedBeforeBudget) {
    auto input = Perturbed(0.04);
    input.limit = std::atan(0.2);
    const auto result = SpatialOptimizer(input, {true, 0}).solve();
    ASSERT_EQ(result.original.segments.front().check.status,
              SpatialStatus::UNRESOLVED);
    EXPECT_EQ(result.original.failure, "geometry 0 UNRESOLVED");
    EXPECT_EQ(result.stop, SpatialStop::INVALID);
    EXPECT_EQ(result.choice, SpatialChoice::FAILED);
}

// 两片直线首步使第二片中点非正则，回溯半步后方可接受。
TEST(SpatialOptimizer, RejectSingularTrial) {
    auto input = Perturbed(0);
    auto& leg = input.legs.front();
    leg.widths = {1, 1};
    leg.finish.position.x() = 2;
    leg.points.front().x() = 0.6;
    const SpatialOptimizer solver(input, {true, 1, 2});
    Eigen::VectorXd gradient;
    solver.objective(solver.initial(), gradient);
    ASSERT_LT(gradient.x(), -1);
    const Eigen::VectorXd first = solver.initial() - gradient.normalized();
    Eigen::VectorXd unused;
    EXPECT_THROW(solver.objective(first, unused), std::domain_error);
    const auto blocked = SpatialOptimizer(input, {true, 1, 1}).solve();
    EXPECT_EQ(blocked.stop, SpatialStop::LINE_SEARCH);
    EXPECT_EQ(blocked.accepted, 0);
    const auto result = solver.solve();
    ASSERT_EQ(result.accepted, 1);
    EXPECT_EQ(result.choice, SpatialChoice::OPTIMIZED);
    EXPECT_NEAR(result.last.variables.x(), 1.1, 1e-12);
}

// 原弧只覆盖首段时回退到全路径多项式，仍须检验两侧接缝。
TEST(SpatialOptimizer, PartialArcMetadata) {
    auto input = Junction(0);
    auto& leg = input.legs.front();
    leg.arc_curvature = 0;
    leg.observations = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}};
    const auto result = SpatialOptimizer(input, {false}).solve();
    ASSERT_EQ(result.choice, SpatialChoice::ORIGINAL);
    ASSERT_EQ(result.selected.segments.size(), 2u);
    const auto& a = result.selected.segments[0];
    const auto& b = result.selected.segments[1];
    ASSERT_TRUE(a.polynomial && b.polynomial);
    const auto left = a.atLength(a.length);
    const auto right = b.atLength(0);
    EXPECT_LT((left.position - right.position).norm(), 1e-10);
    EXPECT_NEAR(left.heading, right.heading, 1e-10);
    EXPECT_NEAR(left.steer, right.steer, 1e-10);
}

// 区分耗尽、退化和回溯失败，代价下降本身不构成接受。
TEST(SpatialOptimizer, AcceptedOnly) {
    const auto exhausted = SpatialOptimizer(Perturbed(0.3), {true, 0}).solve();
    EXPECT_EQ(exhausted.choice, SpatialChoice::FAILED);
    EXPECT_EQ(exhausted.stop, SpatialStop::BUDGET);
    EXPECT_EQ(exhausted.original.failure, "geometry 0 EXCESS");
    EXPECT_TRUE(exhausted.selected.segments.empty());
    EXPECT_EQ(SpatialOptimizer(Perturbed(0)).solve().choice,
              SpatialChoice::ORIGINAL);
    // 首段的尺度软罚驱动共享点右移，接受点越过长度预算。
    auto capped = Junction(0);
    capped.legs.front().widths = {2.9};
    capped.legs.front().max_length = 2.000001;
    const auto retained = SpatialOptimizer(capped, {true, 1}).solve();
    EXPECT_EQ(retained.accepted, 1);
    EXPECT_TRUE(retained.original.feasible);
    EXPECT_LT(retained.last.cost, retained.original.cost);
    EXPECT_FALSE(retained.last.feasible);
    EXPECT_EQ(retained.choice, SpatialChoice::ORIGINAL);
    const auto rejected =
        SpatialOptimizer(Perturbed(0.04), {true, 1, 6, 0.999999}).solve();
    EXPECT_EQ(rejected.stop, SpatialStop::LINE_SEARCH);
    EXPECT_LT(rejected.rejected_cost, rejected.original.cost);
    EXPECT_EQ(rejected.accepted, 0);
    EXPECT_EQ(rejected.choice, SpatialChoice::ORIGINAL);
    EXPECT_EQ(rejected.selected.variables, rejected.original.variables);
}
// 由精确弧输入保留满舵；篡改任一内部观测后禁止走解析分支。
TEST(SpatialOptimizer, VerifiedArc) {
    const double k = std::tan(0.47728) / 3;
    SpatialTrace trace{1, {}};
    trace.samples.reserve(41);
    for (int i = 0; i <= 40; ++i) {
        const double psi = k * 0.1 * i;
        trace.samples.emplace_back(std::sin(psi) / k, (1 - std::cos(psi)) / k,
                                   psi);
    }
    auto problem = RecoverSpatial({trace}, 3, 0.47728);
    problem.legs[0].arc_curvature = k;
    const auto result = SpatialOptimizer(problem).solve();
    ASSERT_EQ(result.stop, SpatialStop::PRESERVED);
    ASSERT_EQ(result.choice, SpatialChoice::ORIGINAL);
    const auto& arc = result.selected.segments.front();
    EXPECT_FALSE(arc.polynomial);
    EXPECT_NEAR(arc.length, 4, 1e-12);
    EXPECT_EQ(arc.atLength(1).curvature, k);
    EXPECT_THROW(arc.atLength(5), std::out_of_range);
    problem.legs[0].observations[5].y() += 0.001;
    EXPECT_NE(SpatialOptimizer(problem, {false, 0}).solve().stop,
              SpatialStop::PRESERVED);
}
}
}
