#include "../src/spatial/esdf_map.h"
#include "../src/core/NMPC/motion_check.h"

#include <gtest/gtest.h>

#include <cmath>

#include "../src/core/NMPC/bicycle_model_jerk.h"

namespace apa_post_processor {
namespace {
using namespace nmpc_motion;

// 统一四个回放场景的车身和转向限值。
VehicleParams Vehicle() { return VehicleParams(5.0, 1.9, 3.0, 0.47728); }

// 同号端点之间先倒退再前进。
// 仅检查端点会漏掉两次速度过零。
// 应识别两个根及负速极值，方向相反时也能识别。
TEST(MotionCheck, DetectsDoubleReversalAndEndpointStationarity) {
    const Limits limits(Vehicle(), {});
    for (int sign : {1, -1}) {
        auto x = stc_SQP::Vector::Zero(7).eval();
        stc_SQP::Vector u(2);
        x(3) = sign * 0.1875;
        x(5) = -sign;
        u << 2.0 * sign, 0.0;
        const auto report = Inspect(x, u, 1.0, sign, limits);
        EXPECT_FALSE(report.valid);
        ASSERT_EQ(report.root_count, 2);
        EXPECT_DOUBLE_EQ(report.roots[0], 0.25);
        EXPECT_DOUBLE_EQ(report.roots[1], 0.75);
        EXPECT_DOUBLE_EQ(report.min_progress, -0.0625);
        u(0) = 0.0;
        x(5) = 0.0;
        x(6) = -0.2;
        u(1) = 0.2;
        const auto endpoint = Inspect(x, u, 1.0, sign, limits);
        EXPECT_TRUE(endpoint.valid);
        EXPECT_EQ(endpoint.root_count, 0);
        EXPECT_NEAR(endpoint.angle.value, 0.1, 1e-12);
        EXPECT_DOUBLE_EQ(endpoint.angle.time, 1.0);
    }
}

// 历史三个区间的端点转角均合格。
// 角速度过零使内部转角比两个端点大。
// 按原控制定位峰值，细分只改变积分误差。
TEST(MotionCheck, ReproducesHistoricalPeaks) {
    const Limits limits(Vehicle(), {});
    const auto check = [&](double dt, double angle, double start, double end,
                           double peak) {
        auto x = stc_SQP::Vector::Zero(7).eval();
        x(3) = 0.1;
        x(4) = angle;
        x(6) = start;
        stc_SQP::Vector u(2);
        u << 0.0, (end - start) / dt;
        const auto report = Inspect(x, u, dt, 1, limits);
        EXPECT_FALSE(report.valid);
        EXPECT_GT(report.angle.time, 0.0);
        EXPECT_LT(report.angle.time, dt);
        EXPECT_NEAR(report.angle.value, peak, 1e-6);
    };
    check(2.693202097, -0.477267156, -0.494534976, 0.494530799, 0.810239);
    check(0.514567471311391, 0.47727362689040415, 0.01040635007664945,
          -0.011040716231790947, 0.478573);
    check(2.090883139003874, 0.4772642424685484, 0.21381372336885954,
          -0.21381582480854974, 0.589029);
}

// 倒车加速度方向与车身坐标相反。
// 非对称加减速限值和控制盒不能靠检查速度幅值替代。
// 倒车制动可达2，反向加速、过快打轮和超限控制应失败。
TEST(MotionCheck, UsesDirectionalAndTighterLimits) {
    PathToOcpConfig config;
    config.steer_rate_limit = 0.25;
    const Limits limits(Vehicle(), config);
    auto x = stc_SQP::Vector::Zero(7).eval();
    auto u = stc_SQP::Vector::Zero(2).eval();
    x(3) = -1.0;
    x(5) = 2.0;
    EXPECT_TRUE(Inspect(x, u, 0.1, -1, limits).valid);
    x(5) = -2.0;
    EXPECT_FALSE(Inspect(x, u, 0.1, -1, limits).valid);
    x(5) = 0.0;
    x(6) = 0.3;
    EXPECT_FALSE(Inspect(x, u, 0.1, -1, limits).valid);
    x(6) = 0.0;
    u(1) = 5.1;
    EXPECT_FALSE(Inspect(x, u, 0.01, -1, limits).valid);
    u << 10.1, 0.0;
    EXPECT_FALSE(Inspect(x, u, 0.01, -1, limits).valid);
}

// 非均匀长步、低速和跨切口。
// 子步控制相同，B需累积所有子步对同一控制的依赖。
// 全部九列灵敏度与局部中心差分一致。
TEST(MotionCheck, SubstepChainRule) {
    const BicycleModelJerk model(3.0);
    for (double speed : {-0.8, 0.0, 0.8}) {
        stc_SQP::Vector x(7), u(2), next;
        x << 0.2, -0.1, PI - 0.01, speed, 0.31, -0.08, 0.1;
        u << 0.1, -0.12;
        stc_SQP::Matrix A, B;
        model.discretizeAndLinearize(x, u, 1.73, 1.0, next, A, B);
        stc_SQP::Matrix jacobian(7, 9);
        jacobian << A, B;
        for (int i = 0; i < 9; ++i) {
            constexpr double EPS = 1e-6;
            stc_SQP::Vector z(9), plus, minus;
            z << x, u;
            z(i) += EPS;
            model.discretize(z.head(7), z.tail(2), 1.73, 1.0, plus);
            z(i) -= 2.0 * EPS;
            model.discretize(z.head(7), z.tail(2), 1.73, 1.0, minus);
            const auto difference = model.difference(plus, minus);
            EXPECT_LT((difference / (2 * EPS) - jacobian.col(i)).norm(), 1e-6);
        }
    }
}

// 直线前进、停车打轮、恒角沿圆弧倒车，再停车。
// 累计复演从给定首态出发，不能在停车节点重置。
// 合法轨迹通过，预算不足和修改中间节点均应定位失败。
TEST(MotionCheck, IndependentPlaybackAndBudget) {
    const auto car = Vehicle();
    const BicycleModelJerk model(car.wheelbase);
    const std::vector<double> dt{0.25, 0.5, 0.25, 0.5, 0.5, 0.25, 0.5, 0.25};
    const std::vector<int> labels{1, 1, 1, 0, 0, -1, -1, -1};
    const std::vector<double> jerk{2, -2, 2, 0, 0, -2, 2, -2};
    stc_SQP::Trajectory trajectory;
    trajectory.resize(8, 7, 2);
    for (int k = 0; k < 8; ++k) {
        trajectory.u[k] << jerk[k], k == 3 ? 0.6 : k == 4 ? -0.6 : 0.0;
        model.discretize(trajectory.x[k], trajectory.u[k], dt[k], labels[k],
                         trajectory.x[k + 1]);
    }
    const auto check = [&](int budget) {
        return Check(trajectory, trajectory.x.front(), dt, labels, car, {},
                     budget);
    };
    const auto good = check(10000);
    EXPECT_TRUE(good.at("passed").get<bool>()) << good.dump();
    const auto limited = check(1);
    EXPECT_FALSE(limited.at("passed").get<bool>());
    EXPECT_EQ(limited.at("failure_step"), 0);
    trajectory.x[4](0) += 0.01;
    EXPECT_FALSE(check(10000).at("passed").get<bool>());
}

// 末点与实际控制复演之间的差可落在积分容差内。
// 物理上限的比较容差更小，不能仅检查预测末点。
// 末状态多出2微弧度也要按真实转角拒绝。
TEST(MotionCheck, ValidatesActualTerminalBeforeAcceptingPlayback) {
    const auto car = Vehicle();
    stc_SQP::Trajectory trajectory;
    trajectory.resize(1, 7, 2);
    trajectory.x[0](4) = car.max_steer_angle;
    trajectory.x[1](4) = car.max_steer_angle + 2e-6;
    const auto result =
        Check(trajectory, trajectory.x.front(), {0.2}, {0}, car, {});
    EXPECT_FALSE(result.at("passed").get<bool>());
    EXPECT_EQ(result.at("violating_intervals"), 1);
}

// 速度二次式在中点与零相切，线性退化时也可能在内部过零。
// 判别式为零的根只能记一次，触零与反向的物理意义不同。
// 前者保持方向，后者必须报反向。
TEST(MotionCheck, DistinguishesTangencyFromLinearCrossing) {
    const Limits limits(Vehicle(), {});
    stc_SQP::Vector x = stc_SQP::Vector::Zero(7);
    stc_SQP::Vector u = stc_SQP::Vector::Zero(2);
    x(3) = 0.25;
    x(5) = -1.0;
    u(0) = 2.0;
    const auto touch = Inspect(x, u, 1.0, 1, limits);
    EXPECT_TRUE(touch.valid);
    EXPECT_EQ(touch.root_count, 1);
    EXPECT_DOUBLE_EQ(touch.roots[0], 0.5);
    u(0) = 0.0;
    const auto crossing = Inspect(x, u, 1.0, 1, limits);
    EXPECT_FALSE(crossing.valid);
    EXPECT_EQ(crossing.root_count, 1);
    EXPECT_DOUBLE_EQ(crossing.roots[0], 0.25);
}
}
}

namespace apa_post_processor {
// 单个大步两端净空为正，正中穿越障碍应被独立复演记录。
TEST(MotionCheck, FindsInteriorCollisionBetweenClearNodes) {
    const ESDFMap map(GridMap(0.1, 100, 80, Position{-4, -4}, {Position{1, 0}}));
    stc_SQP::Trajectory trajectory;
    trajectory.resize(1, 7, 2);
    trajectory.x[0](3) = trajectory.x[1](3) = 2;
    trajectory.x[1](0) = 2;
    const auto report = nmpc_motion::Clearance(
        trajectory, {1.0}, Vehicle(), map, {{0, 0}}, 0.3);
    ASSERT_TRUE(report.at("sampled"));
    EXPECT_EQ(report.at("interval"), 0);
    EXPECT_NEAR(report.at("local_time_s").get<double>(), 0.5, 0.003);
    EXPECT_LT(report.at("minimum_m").get<double>(), -0.29);
    EXPECT_GT(report.at("node_minimum_m").get<double>(), 0.5);
}
}
