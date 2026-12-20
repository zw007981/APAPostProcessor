#include "../src/core/MINCO_THETA_S/theta_motion.h"

#include <gtest/gtest.h>

#include "../src/core/MINCO_THETA_S/bicycle_kinematics_extractor.h"

namespace apa_post_processor {
namespace {
// 真实低速角速率为3，旧正则化压低了该值。
TEST(ThetaMotion, SlowRate) {
    MincoThetaSConfig config;
    config.wheelbase = 3;
    const BicycleKinematicsExtractor old(config);
    const ThetaSSample slow{0, 0, 0.01, 0, 0.01, 0};
    const auto penalty = old.evaluatePenalties(slow);
    EXPECT_NEAR(config.solver_weight_steer_rate * penalty.steer_rate.penalty,
                6.91e-19, 1e-21);
    EXPECT_LT(old.extract(slow).delta_dot, 3.0);
    const auto report =
        theta_motion::Inspect({{0.01}, {0, 0.01}, 1}, 1, config);
    EXPECT_EQ(report.status, theta_motion::Status::EXCESS);
    EXPECT_NEAR(report.start.omega, 3.0, 1e-12);
    EXPECT_NEAR(report.peaks[3].value, 3.0, 1e-12);
    EXPECT_EQ(report.first, 0.0);
}

// 近满舵正倒弧的二阶停车零点都应延拓到非零转角。
TEST(ThetaMotion, StopLimits) {
    using namespace theta_motion;
    MincoThetaSConfig config;
    config.wheelbase = 3;
    config.max_steer_angle = std::atan(0.375);
    for (int direction : {1, -1}) {
        const long double sign = direction;
        for (long double offset : {-1e-6L, 0.0L, 1e-6L}) {
            const long double k = 0.125L + offset;
            const Rates piece{{0, 0, sign, -2 * sign, sign},
                              {0, 0, sign * k, -2 * sign * k, sign * k},
                              2};
            const auto verdict = Inspect(piece, direction, config);
            EXPECT_EQ(verdict.status,
                      offset > 0 ? Status::EXCESS : Status::PASS);
            ASSERT_EQ(verdict.zeros.size(), 2U);
            for (const auto& event : verdict.zeros) {
                EXPECT_EQ(event.order, 2);
                EXPECT_EQ(event.kind, EventKind::ENDPOINT);
                EXPECT_NEAR(event.limit.delta, std::atan(3 * k), 1e-12);
                EXPECT_NEAR(event.limit.omega, 0, 1e-12);
            }
            EXPECT_NEAR(verdict.end.delta, verdict.start.delta, 1e-12);
        }
    }
    const auto high =
        Inspect({{0, 0, 0, 0, 0.125}, {0, 0, 0, 0, -0.01}, 1}, 1, config);
    ASSERT_EQ(high.status, Status::PASS);
    EXPECT_EQ(high.zeros.front().order, 4);
    EXPECT_NEAR(high.start.delta, std::atan(-0.24), 1e-12);
}

// 共同简单根约去后，转角导数仍可非零。
TEST(ThetaMotion, IsolatedRoots) {
    using namespace theta_motion;
    MincoThetaSConfig config;
    config.wheelbase = 3;
    const auto reverse =
        Inspect({{-0.5, 1}, {-0.05, 0.05, 0.1}, 2}, -1, config);
    ASSERT_EQ(reverse.status, Status::REVERSAL);
    ASSERT_EQ(reverse.zeros.size(), 1U);
    const auto& event = reverse.zeros.front();
    EXPECT_EQ(event.kind, EventKind::REVERSAL);
    EXPECT_EQ(event.before, -1);
    EXPECT_EQ(event.after, 1);
    EXPECT_NEAR(event.u, 0.5, 1e-12);
    EXPECT_NEAR(event.limit.delta, std::atan(0.45), 1e-12);
    EXPECT_NEAR(event.limit.omega, 0.15 / (1 + 0.45 * 0.45), 1e-12);
    const auto touch =
        Inspect({{0.25, -1, 1}, {0.03125, -0.125, 0.125}, 1}, 1, config);
    ASSERT_EQ(touch.status, Status::PASS);
    ASSERT_EQ(touch.zeros.size(), 1U);
    EXPECT_EQ(touch.zeros[0].kind, EventKind::TOUCH);
    EXPECT_EQ(touch.zeros[0].order, 2);
    EXPECT_NEAR(touch.zeros[0].limit.delta, std::atan(0.375), 1e-12);
    // 两根都藏在首个四分之一区间中。
    const auto hidden = Inspect({{0.02, -0.3, 1}, {}, 2}, 1, config);
    ASSERT_EQ(hidden.zeros.size(), 2U);
    EXPECT_EQ(hidden.status, Status::REVERSAL);
    EXPECT_NEAR(hidden.zeros[0].u, 0.1, 1e-12);
    EXPECT_NEAR(hidden.zeros[1].u, 0.2, 1e-12);
    EXPECT_NEAR(hidden.first.value(), 0.1, 1e-12);
}

// 持续零速、非消奇异、极低非零速和预算耗尽必须可区分。
TEST(ThetaMotion, UnresolvedAndSingular) {
    using namespace theta_motion;
    const MincoThetaSConfig c;
    EXPECT_EQ(Inspect({{}, {}, 1}, 1, c).status, Status::STATIONARY);
    EXPECT_EQ(Inspect({{}, {0.01}, 1}, 1, c).status, Status::SINGULAR);
    EXPECT_EQ(Inspect({{0, 1}, {0.001}, 1}, 1, c).status, Status::SINGULAR);
    EXPECT_EQ(Inspect({{0, 0, 1}, {0, 0.1}, 2}, 1, c).status, Status::SINGULAR);
    EXPECT_EQ(Inspect({{1e-13}, {}, 1}, 1, c).status, Status::PASS);
    EXPECT_EQ(Inspect({{-1e-13}, {}, 1}, 1, c).status, Status::DIRECTION);
    EXPECT_EQ(Inspect({{1}, {}, 1}, 1, c, 0).status, Status::UNRESOLVED);
    EXPECT_THROW(Inspect({{1}, {}, 0}, 1, c), std::invalid_argument);
    EXPECT_THROW(Inspect({{1}, {}, 1}, 0, c), std::invalid_argument);
}

// 在五个等距节点间构造速度峰值。节点通过不足以接受整片。
TEST(ThetaMotion, InteriorPeak) {
    using namespace theta_motion;
    MincoThetaSConfig c;
    c.max_velocity = 1.0;
    const auto result = Inspect({{0.994375, 0.25, -1}, {}, 2}, 1, c);
    EXPECT_EQ(result.status, Status::EXCESS);
    EXPECT_NEAR(result.peaks[0].value, 1.01, 1e-9);
    EXPECT_NEAR(result.peaks[0].u, 0.125, 1e-8);
    EXPECT_NEAR(result.first.value(), 0.025, 2e-6);
    EXPECT_GE(result.peaks[0].upper, result.peaks[0].value);
    const double crossing = 0.125 - std::sqrt(0.01 - 1e-8);
    ASSERT_TRUE(result.crossings[0]);
    EXPECT_LE(result.crossings[0]->at(0), crossing);
    EXPECT_GE(result.crossings[0]->at(1), crossing);
    EXPECT_LE(result.crossings[0]->at(1) - result.crossings[0]->at(0), 1e-7);
    EXPECT_EQ(Inspect({{0.994375, 0.25, -1}, {}, 2}, 1, c, 1).status,
              Status::UNRESOLVED);
}
}
}

namespace apa_post_processor::theta_motion {
namespace {
// 五个等距节点上的转角均合法，u=0.125附近存在窄峰。
TEST(ThetaMotion, HiddenSteeringAndRate) {
    MincoThetaSConfig c;
    c.wheelbase = 3;
    c.max_steer_angle = 0.47728;
    const Rates p{{0.016625, -0.25, 1}, {0.001}, 2};
    for (int j = 0; j <= 4; ++j) {
        const double u = j / 4.0;
        EXPECT_LT(std::atan(0.003 / (0.001 + (u - 0.125) * (u - 0.125))),
                  c.max_steer_angle);
    }
    const auto report = Inspect(p, 1, c);
    EXPECT_EQ(report.status, Status::EXCESS);
    EXPECT_NEAR(report.peaks[2].value, std::atan(3.0), 1e-8);
    EXPECT_TRUE(report.crossings[2]);
    EXPECT_TRUE(report.crossings[3]);
    EXPECT_GT(report.peaks[3].value, c.max_steer_rate);
}

// 边界相等时不得依靠人为缩小角度或速率判断。
TEST(ThetaMotion, InclusiveCaps) {
    MincoThetaSConfig c;
    c.wheelbase = 3;
    for (const double offset : {-1e-5, 0.0, 1e-5}) {
        const Status expected = offset > 0 ? Status::EXCESS : Status::PASS;
        EXPECT_EQ(Inspect({{c.max_velocity + offset}, {}, 1}, 1, c).status,
                  expected);
        EXPECT_EQ(
            Inspect({{0.01, c.max_acceleration + offset}, {}, 1}, 1, c).status,
            expected);
        EXPECT_EQ(Inspect({{1}, {0, (c.max_steer_rate + offset) / 3}, 1}, 1, c)
                      .status,
                  expected);
    }
    // 未声明的极近重根不能冒充精确相切。
    const auto ambiguous = Inspect({{0.25L + 1e-18L, -1, 1}, {}, 1}, 1, c);
    EXPECT_EQ(ambiguous.status, Status::UNRESOLVED);
    EXPECT_EQ(Inspect({{0.1}, {0}, 1, true, false}, 1, c).status,
              Status::UNRESOLVED);
}
}
}

namespace apa_post_processor::theta_motion {
// 快速验收与完整极值检查共享相同的保守界与歧义拒绝。
TEST(ThetaMotion, CertificateMatchesPeakSearch) {
    const MincoThetaSConfig c;
    for (const auto& rates : std::array<Rates, 5>{
             Rates{{0.016625, -0.25, 1}, {0.001}, 2},
             Rates{{0, 0, 1, -2, 1}, {0, 0, 0.12, -0.24, 0.12}, 2, 2, 2},
             Rates{{0.25, -1, 1}, {0.001}, 1}, Rates{{0.01}, {0, 0.01}, 1},
             Rates{{1, -1, 1}, {0.05}, 2}}) {
        const auto exact = Inspect(rates, 1, c);
        const auto bounded = Certify(rates, 1, c);
        EXPECT_EQ(exact.status, bounded.status);
        if (bounded.status == Status::PASS) {
            EXPECT_GE(bounded.peaks[0].upper, exact.peaks[0].value);
            EXPECT_EQ(bounded.start.delta, exact.start.delta);
        }
    }
}
}
