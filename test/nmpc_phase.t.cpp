#include <gtest/gtest.h>

#include "../src/core/NMPC/phase_optimizer.h"

namespace apa_post_processor {
namespace {
// 解析位移含加速度和跃度，常控制区间拆分后必须守恒。
TEST(NmpcPhase, DistanceAndGradient) {
    stc_SQP::Vector x(7), u(2);
    x << 1, 2, 0.2, -1.0, 0.1, 0.4, 0.3;
    u << 0.25, 1;
    const double h = 0.7;
    auto mid = x;
    mid(3) += h * x(5) / 2 + h * h * u(0) / 8;
    mid(5) += h * u(0) / 2;
    const double integral = nmpc_phase::Distance(x, u, h);
    EXPECT_NEAR(
        integral,
        nmpc_phase::Distance(x, u, h / 2) + nmpc_phase::Distance(mid, u, h / 2),
        1e-12);
    const nmpc_phase::PhaseCost cost(3, 0.15);
    stc_SQP::Vector p = stc_SQP::Vector::Zero(stc_SQP::STAGE_PARAM_DIM);
    p(3) = 3;
    p(4) = 1;
    for (int sign : {-1, 0, 1}) {
        p(5) = sign;
        stc_SQP::Vector q, r;
        stc_SQP::Matrix Q, R, S;
        const auto evaluate = [&] {
            double value = 0;
            cost.evaluateStage({h, p, false}, x, u, value, q, r, Q, R, S);
            return value;
        };
        const double expected = 3 * sign * integral + 0.5 * 0.15 * h * 5;
        EXPECT_NEAR(evaluate(), expected, 1e-12);
        const auto dx = q, du = r;
        for (int j = 0; j < 9; ++j) {
            auto& component = j < 7 ? x(j) : u(j - 7);
            const double original = component;
            component = original + 1e-6;
            const double high = evaluate();
            component = original - 1e-6;
            const double low = evaluate();
            component = original;
            EXPECT_NEAR((high - low) / 2e-6, j < 7 ? dx(j) : du(j - 7), 1e-8);
        }
    }
}

// 极小上界仍是数值零检测，不能配置成任意短段裁剪阈值。
TEST(NmpcPhase, RejectsInvalidSettings) {
    PhaseConfig opt;
    opt.activation = 0.05;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.activation = 0.001;
    opt.scale = 0;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.scale = 0.2;
    opt.iterations = 0;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
}
}
}

namespace apa_post_processor {
// 严格校验配置，避免非法时间或无界罚权静默进入QP。
TEST(NmpcPhase, ConfigurationRoundTrip) {
    ::apa::post_processor::NMPCConfigProto input;
    input.mutable_phases()->set_enabled(true);
    input.mutable_phases()->set_short_angle_seed(false);
    input.mutable_phases()->set_spacing(0.45);
    NMPCConfig config;
    config.loadFromProto(input);
    EXPECT_TRUE(config.phases.enabled);
    EXPECT_FALSE(config.phases.short_angle_seed);
    EXPECT_DOUBLE_EQ(config.phases.spacing, 0.45);
    input.mutable_phases()->set_tracking(-0.01);
    EXPECT_THROW(config.loadFromProto(input), std::invalid_argument);
}

// 没有阶段上下文时不能把距离罚错误求值为零。
TEST(NmpcPhase, NeedsStageParameters) {
    nmpc_phase::PhaseCost cost(0.5, 0.2);
    double value = 1;
    const auto x = stc_SQP::Vector::Zero(7), u = stc_SQP::Vector::Zero(2);
    EXPECT_THROW(cost.evaluate(x, u, value), std::logic_error);
}
}
