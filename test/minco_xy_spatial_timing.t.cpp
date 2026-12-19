#include <gtest/gtest.h>

#include "../src/core/MINCO_XY/spatial/spatial_timing.h"

namespace apa_post_processor {
namespace {
// 从带方向的常曲率原弧构造真实选中候选。
SpatialResult TimedArcs(const std::vector<std::pair<double, double>>& arcs) {
    std::vector<SpatialTrace> traces;
    traces.reserve(arcs.size());
    Eigen::Vector3d pose = Eigen::Vector3d::Zero();
    for (const auto& [distance, k] : arcs) {
        SpatialTrace trace{distance > 0 ? 1 : -1, {}};
        trace.samples.reserve(3);
        trace.samples.push_back(pose);
        for (int i = 0; i < 2; ++i) {
            const double half = distance * k / 4;
            const double chord =
                distance / 2 * (half == 0 ? 1 : std::sin(half) / half);
            pose +=
                Eigen::Vector3d(chord * std::cos(pose.z() + half),
                                chord * std::sin(pose.z() + half), 2 * half);
            trace.samples.push_back(pose);
        }
        traces.push_back(std::move(trace));
    }
    auto problem = RecoverSpatial(traces, 3, 0.47728);
    for (size_t i = 0; i < arcs.size(); ++i) {
        problem.legs[i].arc_curvature = arcs[i].second;
        problem.legs[i].resteer = true;
    }
    return SpatialOptimizer(problem).solve();
}

// 非对称加减速直线按解析速度包络切换，倒车车身加速度反号。
TEST(SpatialTiming, TrapezoidAndTriangle) {
    for (int gear : {1, -1}) {
        TimingLimits limits;
        limits.reverse_speed = 1;
        const double cap = gear > 0 ? 2 : 1;
        const SpatialTimeline plan(TimedArcs({{gear * 6., 0}}), limits);
        const double expected = 6 / cap + cap / 2;
        EXPECT_NEAR(plan.duration(), expected, 1e-9);
        EXPECT_TRUE(plan.stops().empty());
        EXPECT_EQ(plan.evaluate(0)[4], 0);
        EXPECT_NEAR(plan.evaluate(0)[5], gear * 1.5, 1e-10);
        EXPECT_NEAR(plan.evaluate(expected / 2)[4], gear * cap, 1e-10);
        EXPECT_EQ(plan.evaluate(plan.duration())[4], 0);
        EXPECT_NEAR(plan.evaluate(plan.duration())[5], -gear * 3, 1e-10);
    }
    const SpatialTimeline triangle(TimedArcs({{0.5, 0}}), {});
    EXPECT_NEAR(triangle.duration(), 1, 1e-10);
    EXPECT_NEAR(triangle.evaluate(2. / 3)[4], 1, 1e-10);
}

// 显式相邻毫米短段必须各自具有内部速度峰值。
TEST(SpatialTiming, MillimetreLegs) {
    TimingLimits limits;
    limits.accel = 0.2;
    limits.decel = -0.2;
    const SpatialTimeline plan(TimedArcs({{0.008, 0}, {-0.008, 0}, {0.008, 0}}),
                               limits);
    EXPECT_NEAR(plan.duration(), 2.2, 1e-6);
    ASSERT_EQ(plan.stops().size(), 2u);
    for (size_t i = 0; i < 3; ++i) {
        const auto& motion = plan.motions()[i];
        EXPECT_NEAR(motion.end - motion.begin, 0.4, 1e-6);
        EXPECT_NEAR(std::abs(plan.evaluate(motion.begin + 0.2)[4]), 0.04, 1e-6);
        EXPECT_NEAR(std::abs(plan.evaluate(motion.begin)[1] -
                             plan.evaluate(motion.end)[1]),
                    0.008, 1e-6);
    }
}

// 同一短腿输入对照固定和开放换挡位姿，分离几何与时间律的影响。
TEST(SpatialTiming, PolynomialMillimetreLegs) {
    const SpatialTrace forward{1, {{0, 0, 0}, {0.004, 0, 0}, {0.008, 0, 0}}};
    const SpatialTrace reverse{-1, {{0.008, 0, 0}, {0.004, 0, 0}, {0, 0, 0}}};
    const auto problem = RecoverSpatial({forward, reverse}, 3, 0.47728);
    TimingLimits limits;
    limits.accel = 0.2;
    limits.decel = -0.2;
    for (bool move : {false, true}) {
        const auto result = SpatialOptimizer(problem, {move}).solve();
        ASSERT_TRUE(result.selected.feasible);
        const SpatialTimeline plan(result, limits);
        ASSERT_EQ(plan.motions().size(), 2u);
        for (const auto& motion : plan.motions()) {
            ASSERT_TRUE(motion.geometry.polynomial.has_value());
            const double length = motion.geometry.length;
            const double duration = motion.end - motion.begin;
            const int gear = motion.geometry.gear;
            const auto start = plan.evaluate(motion.begin);
            const auto middle = plan.evaluate(motion.begin + duration / 2);
            const auto finish = plan.evaluate(motion.end);
            // 峰值按选中弧长计算。对称三角剖面前半程位移为at²/2。
            const double peak = std::sqrt(limits.accel * length);
            EXPECT_NEAR(duration, 2 * peak / limits.accel, 1e-6);
            EXPECT_NEAR(middle[4], gear * peak, 1e-6);
            EXPECT_NEAR(middle[1] - start[1], gear * length / 2, 1e-6);
            EXPECT_NEAR(finish[1] - start[1], gear * length, 1e-6);
            EXPECT_DOUBLE_EQ(start[4], 0);
            EXPECT_DOUBLE_EQ(finish[4], 0);
            if (move) {
                // 共享点开放时几何优化缩短两段，时序仍匹配新的解析峰值。
                EXPECT_LT(length, 0.008);
                EXPECT_LT(std::abs(middle[4]), 0.04);
            } else {
                EXPECT_NEAR(length, 0.008, 1e-6);
                EXPECT_NEAR(duration, 0.4, 1e-6);
                EXPECT_NEAR(middle[4], gear * 0.04, 1e-6);
            }
        }
    }
}

// 控制切换点取右极限，末点保留最后运动区间的左极限。
TEST(SpatialTiming, AccelerationAtSwitches) {
    const SpatialTimeline plan(TimedArcs({{6, 0}, {-6, 0}}), {});
    const auto& stop = plan.stops().front();
    EXPECT_NEAR(plan.evaluate(std::nextafter(stop.begin, 0.))[5], -3., 1e-10);
    EXPECT_DOUBLE_EQ(plan.evaluate(stop.begin)[5], 0.);
    EXPECT_DOUBLE_EQ(plan.evaluate(std::nextafter(stop.end, 0.))[5], 0.);
    EXPECT_NEAR(plan.evaluate(stop.end)[5], -1.5, 1e-10);
    EXPECT_NEAR(plan.evaluate(plan.duration())[5], 3., 1e-10);
}

// 横向上限和转向速率上限分别成为主导，密采反查实际字段。
TEST(SpatialTiming, LateralAndSteeringCaps) {
    TimingLimits limits;
    limits.lateral = 0.4;
    const SpatialTimeline arc(TimedArcs({{6, 0.16}}), limits);
    EXPECT_NEAR(arc.evaluate(arc.duration() / 2)[4], std::sqrt(0.4 / 0.16),
                1e-9);
    SpatialLeg leg;
    leg.widths = {5};
    leg.start = {{0, 0}, 0, 0., true};
    leg.finish = {{5, 0.5}, 0, 0., true};
    const auto geometry = SpatialOptimizer({3, 0.47728, {leg}}).solve();
    // 用极值见证收紧硬限，不能凭见证点本身证明整个区间可行。
    TimingLimits stricter;
    stricter.steer = geometry.selected.segments.front().check.peak_steer;
    EXPECT_THROW((void)SpatialTimeline(geometry, stricter),
                 std::invalid_argument);
    limits.rate = 0.15;
    const SpatialTimeline plan(geometry, limits);
    double peak = 0;
    for (const auto& state : plan.samples()) {
        peak = std::max(peak, std::abs(state[7]));
        EXPECT_LE(std::abs(state[7]), limits.rate + 1e-10);
        EXPECT_LE(state[4] * state[4] * std::abs(std::tan(state[6])) / 3,
                  limits.lateral + 1e-10);
    }
    EXPECT_GT(peak, 0.95 * limits.rate);
}

// 能力未声明时拒绝异号转角，并行和串行采用各自的精确停驻时长。
TEST(SpatialTiming, ShiftSchedule) {
    const auto geometry = TimedArcs({{3, 0.1}, {-2, -0.1}});
    TimingLimits limits;
    EXPECT_THROW((void)SpatialTimeline(geometry, limits),
                 std::invalid_argument);
    const double steering = 4 * std::atan(0.3) / limits.rate;
    limits.allow_resteer = true;
    for (bool parallel : {false, true}) {
        limits.parallel = parallel;
        const SpatialTimeline plan(geometry, limits);
        const auto& stop = plan.stops().front();
        EXPECT_NEAR(stop.end - stop.begin, steering + (parallel ? 0 : 0.5),
                    1e-10);
        const auto mid = plan.evaluate(stop.steer_begin + steering / 2);
        EXPECT_NEAR(mid[6], 0, 1e-12);
        EXPECT_NEAR(mid[7], -0.9375 * limits.rate, 1e-10);
        const auto samples = plan.samples();
        const double shift_end = stop.begin + limits.shift;
        EXPECT_TRUE(std::any_of(
            samples.begin(), samples.end(),
            [&](const auto& state) { return state[0] == shift_end; }));
        EXPECT_EQ(mid[4], 0);
        EXPECT_EQ(mid[5], 0);
        EXPECT_NEAR(mid[1], plan.evaluate(stop.end)[1], 1e-10);
    }
    limits.forward_speed = 0.25;
    const SpatialTimeline held(TimedArcs({{3, 0.1}, {-2, 0.1}}), limits);
    EXPECT_NEAR(held.stops().front().end - held.stops().front().begin, 0.5,
                1e-10);
}

// 打轮短于换挡时，两动作分别结束，剩余静止段保持出角。
TEST(SpatialTiming, ShortParallelSteer) {
    TimingLimits limits;
    limits.allow_resteer = true;
    limits.parallel = true;
    const SpatialTimeline plan(TimedArcs({{1, 0.01}, {-1, 0}}), limits);
    const auto& stop = plan.stops().front();
    EXPECT_LT(stop.steer_duration, limits.shift);
    EXPECT_NEAR(stop.end - stop.begin, limits.shift, 1e-12);
    const auto hold = plan.evaluate(stop.end - 0.01);
    EXPECT_NEAR(hold[6], 0, 1e-12);
    EXPECT_EQ(hold[7], 0);
}

// 多片的内部曲率峰值必须在节点上，密采检查正倒车时间律。
TEST(SpatialTiming, PieceBoundary) {
    SpatialLeg leg;
    leg.widths = {2, 2};
    leg.points = {{2, 0.04}};
    leg.start = {{0, 0}, 0, 0., true};
    leg.finish = {{4, 0}, 0, 0., true};
    TimingLimits limits;
    limits.rate = 0.08;
    for (int gear : {1, -1}) {
        leg.gear = gear;
        if (gear < 0) {
            std::swap(leg.start, leg.finish);
        }
        const auto geometry =
            SpatialOptimizer({3, 0.47728, {leg}}, {false, 0}).solve();
        const SpatialTimeline plan(geometry, limits);
        const auto& motion = plan.motions().front();
        const double boundary = motion.geometry.polynomial->evaluate(2).length;
        EXPECT_TRUE(std::any_of(
            motion.knots.begin(), motion.knots.end(),
            [&](const auto& knot) { return knot.distance == boundary; }));
        for (int i = 1; i < 500; ++i) {
            const auto state = plan.evaluate(plan.duration() * (i / 500.));
            EXPECT_GT(gear * state[4], 0);
            EXPECT_LE(std::abs(state[7]), limits.rate + 1e-10);
        }
    }
}

// 拒绝未选中或不可行几何、无效时间参数与越界查询。
TEST(SpatialTiming, RejectInvalidInputs) {
    auto input = TimedArcs({{4, 0}});
    TimingLimits limits;
    const SpatialTimeline plan(input, limits);
    EXPECT_THROW(plan.evaluate(-1), std::out_of_range);
    EXPECT_THROW(plan.evaluate(NAN), std::out_of_range);
    EXPECT_THROW(plan.evaluate(plan.duration() + 1), std::out_of_range);
    limits.decel = 0;
    EXPECT_THROW((void)SpatialTimeline(input, limits), std::invalid_argument);
    input.selected.feasible = false;
    EXPECT_THROW((void)SpatialTimeline(input, {}), std::invalid_argument);
    input.selected.feasible = true;
    input.choice = SpatialChoice::FAILED;
    EXPECT_THROW((void)SpatialTimeline(input, {}), std::invalid_argument);
}
}
}
