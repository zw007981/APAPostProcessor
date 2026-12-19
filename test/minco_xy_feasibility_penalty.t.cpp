#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"

namespace apa_post_processor {
namespace {

// 测试用蠕行速度 (m/s)：与 MincoXyConfig 的默认值一致
constexpr double kCreepSpeed = 0.05;

// 90° 反对称阵 B=[[0,-1],[1,0]]
Eigen::Matrix2d Rotation90() {
    Eigen::Matrix2d matrix;
    matrix << 0.0, -1.0, 1.0, 0.0;
    return matrix;
}

// 五点中心差分 [-f(x+2h)+8f(x+h)-8f(x-h)+f(x-2h)]/(12h)，入参以"相对当前
// 取值的偏移量"为自变量；相对误差按 max(1, |解析值|) 归一
double CentralDifference5(const std::function<double(double)>& func,
                          double step) {
    return (-func(2.0 * step) + 8.0 * func(step) - 8.0 * func(-step) +
            func(-2.0 * step)) /
           (12.0 * step);
}

// 相对误差（分母至少取 1，避免解析值近零时伪报微小绝对误差）
double RelativeError(double analytic, double numeric) {
    return std::abs(analytic - numeric) / std::max(1.0, std::abs(analytic));
}

// 按分量索引扰动样本：0/1 为 σ̇ 的 x/y，2/3 为 σ̈，4/5 为 σ⁽³⁾
MincoXyFeasibilitySample Perturb(const MincoXyFeasibilitySample& sample,
                                 int component, double offset) {
    MincoXyFeasibilitySample perturbed = sample;
    if (component < 2) {
        perturbed.velocity(component) += offset;
    } else if (component < 4) {
        perturbed.acceleration(component - 2) += offset;
    } else {
        perturbed.jerk(component - 4) += offset;
    }
    return perturbed;
}

// 取约束梯度在指定分量上的分量
double GradientComponent(const MincoXyConstraintValue& value, int component) {
    if (component < 2) {
        return value.d_velocity(component);
    }
    if (component < 4) {
        return value.d_acceleration(component - 2);
    }
    return value.d_jerk(component - 4);
}

// 取中间量梯度的指定分量：quantity 0 为 κ、1 为 κ̇
// （δ̇ 的复合链由 G_δ̇ 的梯度对拍覆盖：∂G/∂x=2δ̇·∂δ̇/∂x）
double SteerGradientComponent(const MincoXySteerRateTerms& terms,
                              int quantity, int component) {
    if (quantity == 0) {
        return (component < 2)
                   ? terms.curvature_d_velocity(component)
                   : terms.curvature_d_acceleration(component - 2);
    }
    if (component < 2) {
        return terms.curvature_rate_d_velocity(component);
    }
    if (component < 4) {
        return terms.curvature_rate_d_acceleration(component - 2);
    }
    return terms.curvature_rate_d_jerk(component - 4);
}

// 尝试按配置构造可行性罚，返回是否抛 std::invalid_argument
// （不把构造写成 EXPECT_THROW 的语句，避开最烦人的解析歧义）
bool RejectedByConstruction(const MincoXyConfig& config) {
    try {
        const MincoXyFeasibilityPenalty penalty(config);
        static_cast<void>(penalty);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

// 测试配置：正则化关闭（ε_g=0）以便与论文原式逐位对拍；极限值取得较小，
// 使五类约束在测试样本上都处于"大违反区"（罚为线性、梯度恒为 1）
MincoXyConfig MakeTestConfig() {
    MincoXyConfig config;
    config.wheelbase = 2.5;
    config.max_velocity = 0.01;
    config.max_acceleration = 0.001;
    config.max_lateral_acceleration = 0.001;
    config.max_steer_angle = 0.001;
    config.max_steer_rate = 0.0005;
    config.epsilon_g = 0.0;
    config.l1_boundary = 1e-4;
    config.feasibility_sample_intervals = 4;
    return config;
}

// 构造一个五类约束都处于大违反区的样本
MincoXyFeasibilitySample MakeViolatingSample(double direction_sign) {
    MincoXyFeasibilitySample sample;
    sample.velocity = {0.4, -0.25};
    sample.acceleration = {0.3, 0.45};
    sample.jerk = {0.2, -0.35};
    sample.direction_sign = direction_sign;
    return sample;
}

// 蠕行工况样本：速率在 bring-up 蠕行速度量级（0.05 m/s），用于覆盖
// 近零速处的形态对比与梯度对拍
MincoXyFeasibilitySample MakeCreepSample(double direction_sign) {
    MincoXyFeasibilitySample sample;
    sample.velocity = {0.05, -0.004};
    sample.acceleration = {0.02, 0.035};
    sample.jerk = {0.01, -0.02};
    sample.direction_sign = direction_sign;
    return sample;
}
// 构造 2 maneuver（前进→倒车）的轨迹实例，供聚合与链式反传对拍使用。
// 时长与路径点取值使各节点远离 L1 的两个折点（0 与 a0）；两端时长可
// 单独指定，供极端时长比用例复用
MincoXyTrajectory BuildPenaltyTrajectory(MincoXyConfig* config,
                                         double first_duration = 1.1,
                                         double second_duration = 0.8) {
    config->creep_speed = kCreepSpeed;
    MincoXyBoundaryCondition start;
    start.position = {0.0, 0.0};
    start.heading = 0.15;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = {1.6, 0.9};
    end.heading = 1.1;
    end.direction_sign = -1.0;
    MincoXyGearPoint gear;
    gear.position = {0.9, 0.35};
    gear.heading = 0.4;
    MincoXyManeuverInput first;
    first.num_pieces = 2;
    first.duration = 1.1;
    first.direction_sign = 1.0;
    first.waypoints = {{0.5, 0.1}};
    MincoXyManeuverInput second;
    second.num_pieces = 1;
    second.duration = 0.8;
    second.direction_sign = -1.0;
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(start, end, {gear}, {first, second});
    return trajectory;
}

// 测试五类约束值与论文原式（ε_g=0）的手算结果一致。
// 因为式 15–24 与转向速率补充式是本层唯一的物理语义来源，数值层面的
// 逐项对拍是后续梯度与聚合正确性的前提。
TEST(MincoXyFeasibilityPenaltyTest, ConstraintValuesMatchClosedForm) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXyFeasibilitySample sample = MakeViolatingSample(1.0);
    const MincoXyConstraintValues values = penalty.evaluateSample(sample);
    const Eigen::Vector2d& u = sample.velocity;
    const Eigen::Vector2d& a = sample.acceleration;
    const Eigen::Vector2d& j = sample.jerk;
    const double speed_sq = u.squaredNorm();
    const double speed = std::sqrt(speed_sq);
    const double rho = a.dot(Rotation90() * u);
    const double nu = a.dot(u);
    EXPECT_NEAR(values.velocity.value, speed_sq - 0.01 * 0.01, 1e-15);
    EXPECT_NEAR(values.tangential_accel.value,
                nu * nu / speed_sq - 0.001 * 0.001, 1e-15);
    EXPECT_NEAR(values.normal_accel.value,
                rho * rho / speed_sq - 0.001 * 0.001, 1e-15);
    const double kappa_max = std::tan(0.001) / 2.5;
    EXPECT_NEAR(values.curvature.value,
                rho * rho / (speed_sq * speed_sq * speed_sq) -
                    kappa_max * kappa_max,
                1e-15);
    // 转向速率：κ̇ 与 δ̇ 按 ε_g=0 的原式手算
    const double mu = j.dot(Rotation90() * u);
    const double kappa = rho / (speed_sq * speed);
    const double curvature_rate =
        mu / (speed_sq * speed) - 3.0 * rho * nu / (speed_sq * speed_sq * speed);
    const double steer_rate =
        2.5 * curvature_rate / (1.0 + 2.5 * 2.5 * kappa * kappa);
    EXPECT_NEAR(values.steer_rate.value,
                steer_rate * steer_rate - 0.0005 * 0.0005, 1e-15);
    // 五类约束在本样本上都应处于违反侧（G_d>0，供后续对拍使用）
    EXPECT_GT(values.velocity.value, 0.0);
    EXPECT_GT(values.tangential_accel.value, 0.0);
    EXPECT_GT(values.normal_accel.value, 0.0);
    EXPECT_GT(values.curvature.value, 0.0);
    EXPECT_GT(values.steer_rate.value, 0.0);
}

// 测试乘法形态与比值形态的可行集等价：两形态对同一采样点的判据值同号
// （G≤0 的集合逐点一致），既覆盖违反侧也覆盖满足侧。因为乘法形态是
// "良态等价重构"的机制候选，等价性是其可交付的前提（若可行集漂移，
// 形态切换就不再是同一约束的代数改写）
TEST(MincoXyFeasibilityPenaltyTest, MultiplicativeFormPreservesFeasibleSet) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    const std::vector<MincoXyFeasibilitySample> samples = {
        MakeViolatingSample(1.0), MakeViolatingSample(-1.0),
        MakeCreepSample(1.0), MakeCreepSample(-1.0)};
    for (const MincoXyFeasibilitySample& sample : samples) {
        const MincoXyConstraintValues ratio = penalty.evaluateSample(sample);
        const MincoXyConstraintValues multiplicative =
            penalty.evaluateSampleMultiplicative(sample);
        const auto same_sign = [](double lhs, double rhs) {
            if (std::abs(lhs) < 1e-14 || std::abs(rhs) < 1e-14) {
                return std::abs(lhs) < 1e-9 && std::abs(rhs) < 1e-9;
            }
            return (lhs > 0.0) == (rhs > 0.0);
        };
        EXPECT_TRUE(same_sign(ratio.velocity.value,
                              multiplicative.velocity.value));
        EXPECT_TRUE(same_sign(ratio.tangential_accel.value,
                              multiplicative.tangential_accel.value));
        EXPECT_TRUE(same_sign(ratio.normal_accel.value,
                              multiplicative.normal_accel.value));
        EXPECT_TRUE(same_sign(ratio.curvature.value,
                              multiplicative.curvature.value));
        EXPECT_TRUE(same_sign(ratio.steer_rate.value,
                              multiplicative.steer_rate.value));
    }
}

// 测试乘法形态的解析梯度：对速度/加速度/抖动三路分别做中心差分对拍，
// 覆盖常规工况与蠕行工况（后者正是形态切换要解决近零速系数放大的工况，
// 比值形态在该处的梯度量级会放大数个数量级）。因为该形态的梯度是手推导
// 解析式，FD 对拍是它唯一可交付的证据链
TEST(MincoXyFeasibilityPenaltyTest,
     MultiplicativeFormGradientsMatchCentralDifference) {
    MincoXyConfig config = MakeTestConfig();
    config.feasibility_penalty_form = 1;
    const MincoXyFeasibilityPenalty penalty(config);
    const std::vector<MincoXyFeasibilitySample> samples = {
        MakeViolatingSample(1.0), MakeCreepSample(1.0)};
    constexpr double kStep = 1e-6;
    for (const MincoXyFeasibilitySample& sample : samples) {
        const MincoXyConstraintValues values =
            penalty.evaluateSampleMultiplicative(sample);
        const auto check = [&](const std::string& name,
                               const std::function<double(
                                   const MincoXyFeasibilitySample&)>& value,
                               const Eigen::Vector2d& analytic, int field) {
            for (int axis = 0; axis < 2; ++axis) {
                MincoXyFeasibilitySample plus = sample;
                MincoXyFeasibilitySample minus = sample;
                Eigen::Vector2d* plus_field =
                    (field == 0) ? &plus.velocity
                                 : ((field == 1) ? &plus.acceleration
                                                 : &plus.jerk);
                Eigen::Vector2d* minus_field =
                    (field == 0) ? &minus.velocity
                                 : ((field == 1) ? &minus.acceleration
                                                 : &minus.jerk);
                (*plus_field)[axis] += kStep;
                (*minus_field)[axis] -= kStep;
                const double difference =
                    (value(plus) - value(minus)) / (2.0 * kStep);
                EXPECT_NEAR(difference, analytic[axis],
                            1e-6 * std::max(1.0, std::abs(analytic[axis])))
                    << name << " field=" << field << " axis=" << axis;
            }
        };
        check("velocity", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).velocity.value;
        }, values.velocity.d_velocity, 0);
        check("tangential", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s)
                .tangential_accel.value;
        }, values.tangential_accel.d_velocity, 0);
        check("tangential_a", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s)
                .tangential_accel.value;
        }, values.tangential_accel.d_acceleration, 1);
        check("normal", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).normal_accel.value;
        }, values.normal_accel.d_velocity, 0);
        check("normal_a", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).normal_accel.value;
        }, values.normal_accel.d_acceleration, 1);
        check("curvature", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).curvature.value;
        }, values.curvature.d_velocity, 0);
        check("curvature_a", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).curvature.value;
        }, values.curvature.d_acceleration, 1);
        check("steer_rate", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).steer_rate.value;
        }, values.steer_rate.d_velocity, 0);
        check("steer_rate_a", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).steer_rate.value;
        }, values.steer_rate.d_acceleration, 1);
        check("steer_rate_j", [&](const MincoXyFeasibilitySample& s) {
            return penalty.evaluateSampleMultiplicative(s).steer_rate.value;
        }, values.steer_rate.d_jerk, 2);
    }
}

// 测试形态开关的配置校验：非 0/1 的取值必须被拒绝（形态是机制先行参数，
// 非法值不得静默退回默认形态）
TEST(MincoXyFeasibilityPenaltyTest, RejectsInvalidPenaltyForm) {
    MincoXyConfig config = MakeTestConfig();
    // 以 lambda 承载构造表达式：括号直接内联进 EXPECT_THROW 会被解析成
    // 声明式（most vexing parse），与「构造即抛」的意图不一致
    const auto construct = [&config]() {
        return MincoXyFeasibilityPenalty(config);
    };
    config.feasibility_penalty_form = 2;
    EXPECT_THROW(construct(), std::invalid_argument);
    config.feasibility_penalty_form = -1;
    EXPECT_THROW(construct(), std::invalid_argument);
}

// 测试有向运动曲率的符号语义：κ=ηρ/‖σ̇‖³ 在前进（η=+1）与倒车（η=-1）
// 下严格反号，而 κ̇ 含同一方向因子。因为倒车段漏掉方向签名是设计评审
// 点名的实现缺陷，必须用测试钉住两档符号。
TEST(MincoXyFeasibilityPenaltyTest, CurvatureCarriesDirectionSignature) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXySteerRateTerms forward =
        penalty.evaluateSteerRateTerms(MakeViolatingSample(1.0));
    const MincoXySteerRateTerms backward =
        penalty.evaluateSteerRateTerms(MakeViolatingSample(-1.0));
    EXPECT_NEAR(forward.curvature, -backward.curvature, 1e-15);
    EXPECT_NEAR(forward.curvature_rate, -backward.curvature_rate, 1e-15);
    EXPECT_NEAR(forward.steer_rate, -backward.steer_rate, 1e-15);
    EXPECT_GT(std::abs(forward.curvature), 0.0);
}

// 测试五类约束的解析梯度经五点中心差分对拍，前进/倒车两档方向签名、
// 全部六个输入分量均覆盖。因为约束梯度是式 (10)–(14) 梯度链的前端，
// 前端错一个分量都会在整条链上静默放大。
TEST(MincoXyFeasibilityPenaltyTest,
     ConstraintGradientsMatchCentralDifference) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    constexpr double kStep = 1e-6;
    // 约束按类别索引取出：0 速度、1 纵向加速度、2 侧向加速度、3 曲率、
    // 4 转向速率
    const auto constraint_at = [](const MincoXyConstraintValues& values,
                                  int kind) {
        switch (kind) {
            case 0:
                return values.velocity;
            case 1:
                return values.tangential_accel;
            case 2:
                return values.normal_accel;
            case 3:
                return values.curvature;
            default:
                return values.steer_rate;
        }
    };
    for (const double direction_sign : {1.0, -1.0}) {
        const MincoXyFeasibilitySample sample =
            MakeViolatingSample(direction_sign);
        const MincoXyConstraintValues values = penalty.evaluateSample(sample);
        for (int kind = 0; kind < 5; ++kind) {
            for (int component = 0; component < 6; ++component) {
                auto value_at = [&](double offset) {
                    return constraint_at(
                               penalty.evaluateSample(
                                   Perturb(sample, component, offset)),
                               kind)
                        .value;
                };
                const double numeric = CentralDifference5(value_at, kStep);
                const double analytic =
                    GradientComponent(constraint_at(values, kind), component);
                EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
            }
        }
    }
}

// 测试曲率/转向速率中间量（κ、κ̇）的解析梯度经五点中心差分对拍。
// 因为转向速率约束由这两个量复合而成，中间量梯度必须先独立正确，
// 否则复合链的错误会被权重掩盖。
TEST(MincoXyFeasibilityPenaltyTest, SteerRateTermsMatchCentralDifference) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    constexpr double kStep = 1e-6;
    for (const double direction_sign : {1.0, -1.0}) {
        const MincoXyFeasibilitySample sample =
            MakeViolatingSample(direction_sign);
        const MincoXySteerRateTerms terms =
            penalty.evaluateSteerRateTerms(sample);
        for (int quantity = 0; quantity < 2; ++quantity) {
            for (int component = 0; component < 6; ++component) {
                // κ 不依赖 σ⁽³⁾
                if (quantity == 0 && component >= 4) {
                    continue;
                }
                auto value_at = [&](double offset) {
                    const MincoXySteerRateTerms local =
                        penalty.evaluateSteerRateTerms(
                            Perturb(sample, component, offset));
                    return (quantity == 0) ? local.curvature
                                           : local.curvature_rate;
                };
                const double numeric = CentralDifference5(value_at, kStep);
                const double analytic =
                    SteerGradientComponent(terms, quantity, component);
                EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
            }
        }
    }
}

// 测试 δ̇ 与 κ̇ 口径不混用：约束阈值取 δ̇_max（由 VehicleParams 的
// max_steer_rate 派生）而非 κ̇ 上限，且判定为绝对值对称门
// （前进/倒车两档同值）。因为两者相差因子 L/(1+(Lκ)²)，混用会让判定在
// 弯中系统性偏差。
TEST(MincoXyFeasibilityPenaltyTest,
     SteerRateThresholdUsesSteerRateNotCurvatureRate) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXyFeasibilitySample forward = MakeViolatingSample(1.0);
    const MincoXyFeasibilitySample backward = MakeViolatingSample(-1.0);
    const MincoXySteerRateTerms terms = penalty.evaluateSteerRateTerms(forward);
    // 前进/倒车两档：δ̇ 反号而平方形态约束值一致（绝对值对称门）
    EXPECT_NEAR(penalty.evaluateSteerRateTerms(backward).steer_rate,
                -terms.steer_rate, 1e-15);
    EXPECT_NEAR(penalty.evaluateSample(forward).steer_rate.value,
                penalty.evaluateSample(backward).steer_rate.value, 1e-15);
    // 约束值 = δ̇²-δ̇_max²，阈值确实来自 max_steer_rate
    EXPECT_NEAR(penalty.evaluateSample(forward).steer_rate.value,
                terms.steer_rate * terms.steer_rate -
                    config.max_steer_rate * config.max_steer_rate,
                1e-15);
    // 与"误把上限当作 κ̇_max"的结果不同（相差 L/(1+(Lκ)²) 因子）
    EXPECT_GT(std::abs(terms.steer_rate - terms.curvature_rate), 1e-3);
    // 阈值减半后约束值按阈值平方差平移，进一步钉住上限来源
    MincoXyConfig halved = config;
    halved.max_steer_rate = 0.5 * config.max_steer_rate;
    const MincoXyFeasibilityPenalty scaled(halved);
    const double threshold_delta =
        config.max_steer_rate * config.max_steer_rate -
        halved.max_steer_rate * halved.max_steer_rate;
    EXPECT_NEAR(scaled.evaluateSample(forward).steer_rate.value,
                penalty.evaluateSample(forward).steer_rate.value +
                    threshold_delta,
                1e-15);
}

// 测试 L1 罚（式 63）的非负性、C² 连续与"大违反区梯度趋常数"。
// 因为 L1 的分段衔接点若不可微，L-BFGS 的割线曲率条件会被折点污染，
// 而这三个性质正是该罚形态存在的全部理由。
TEST(MincoXyFeasibilityPenaltyTest, L1PenaltyIsSmoothAndGrowsLinearly) {
    const double boundary = 1e-4;
    EXPECT_DOUBLE_EQ(MincoXyFeasibilityPenalty::L1Penalty(-1.0, boundary), 0.0);
    EXPECT_DOUBLE_EQ(MincoXyFeasibilityPenalty::L1Penalty(0.0, boundary), 0.0);
    EXPECT_DOUBLE_EQ(
        MincoXyFeasibilityPenalty::L1PenaltyDerivative(0.0, boundary), 0.0);
    // 衔接点 x=0 与 x=a_0 处值与一阶导两侧一致
    EXPECT_NEAR(MincoXyFeasibilityPenalty::L1Penalty(boundary, boundary),
                boundary - 0.5 * boundary, 1e-18);
    EXPECT_NEAR(MincoXyFeasibilityPenalty::L1PenaltyDerivative(boundary,
                                                              boundary),
                1.0, 1e-15);
    EXPECT_NEAR(MincoXyFeasibilityPenalty::L1PenaltyDerivative(0.5 * boundary,
                                                               boundary),
                0.5, 1e-15);
    // 松弛段与式 63 的闭式多项式一致：值 = -x⁴/(2a_0³)+x³/a_0²、
    // 一阶导 = -2x³/a_0³+3x²/a_0²
    for (const double ratio : {0.25, 0.5, 0.75}) {
        const double x = ratio * boundary;
        const double expected_value =
            -0.5 * x * x * x * x / (boundary * boundary * boundary) +
            x * x * x / (boundary * boundary);
        const double expected_derivative =
            -2.0 * x * x * x / (boundary * boundary * boundary) +
            3.0 * x * x / (boundary * boundary);
        EXPECT_NEAR(MincoXyFeasibilityPenalty::L1Penalty(x, boundary),
                    expected_value, 1e-18);
        EXPECT_NEAR(
            MincoXyFeasibilityPenalty::L1PenaltyDerivative(x, boundary),
            expected_derivative, 1e-15);
        // 一阶导与值自身的中心差分一致（同一实现内部自洽）
        const double step = 1e-3 * boundary;
        const double numeric = (MincoXyFeasibilityPenalty::L1Penalty(x + step,
                                                                    boundary) -
                                MincoXyFeasibilityPenalty::L1Penalty(x - step,
                                                                    boundary)) /
                               (2.0 * step);
        EXPECT_LT(RelativeError(expected_derivative, numeric), 1e-3);
    }
    // C² 连续的判据：二阶导为 6x(a_0-x)/a_0³，在两个衔接点取零，而与
    // 两侧分支的常值二阶导 0 相接。用一阶导的中心差分在靠近两端处取样，
    // 二阶导必须随 x→0 与 x→a_0 单调趋零
    const double sample_step = 1e-3 * boundary;
    const auto second_derivative_at = [&](double x) {
        return (MincoXyFeasibilityPenalty::L1PenaltyDerivative(
                    x + 0.5 * sample_step, boundary) -
                MincoXyFeasibilityPenalty::L1PenaltyDerivative(
                    x - 0.5 * sample_step, boundary)) /
               sample_step;
    };
    const double near_zero = second_derivative_at(0.01 * boundary);
    const double near_boundary = second_derivative_at(0.99 * boundary);
    const double interior = second_derivative_at(0.5 * boundary);
    EXPECT_LT(near_zero, interior);
    EXPECT_LT(near_boundary, interior);
    EXPECT_GT(interior, 0.0);
    EXPECT_NEAR(near_zero, 6.0 * 0.01 * boundary * 0.99 * boundary /
                              (boundary * boundary * boundary),
                0.05 * std::abs(near_zero));
    EXPECT_NEAR(near_boundary, 6.0 * 0.99 * boundary * 0.01 * boundary /
                                   (boundary * boundary * boundary),
                0.05 * std::abs(near_boundary));
    // 大违反区：函数线性、梯度恒为 1
    const double large = 10.0;
    EXPECT_NEAR(MincoXyFeasibilityPenalty::L1Penalty(large, boundary),
                large - 0.5 * boundary, 1e-12);
    EXPECT_DOUBLE_EQ(
        MincoXyFeasibilityPenalty::L1PenaltyDerivative(large, boundary), 1.0);
    EXPECT_DOUBLE_EQ(
        MincoXyFeasibilityPenalty::L1PenaltyDerivative(1e6, boundary), 1.0);
    // 分界点非法时显式抛异常
    EXPECT_THROW(MincoXyFeasibilityPenalty::L1Penalty(1.0, 0.0),
                 std::invalid_argument);
}

// 测试聚合代价与"手工按式 (62) 在同样的节点上求和"一致：代价与梯度的
// 采样点集合严格同一（discretize-then-differentiate 红线）。
// 因为任何"代价按一套节点、梯度按另一套节点"的实现都会让优化器在
// 收敛点附近看到互相矛盾的方向。
TEST(MincoXyFeasibilityPenaltyTest, AggregateCostMatchesNodeSummation) {
    MincoXyConfig config = MakeTestConfig();
    config.creep_speed = kCreepSpeed;
    const MincoXyTrajectory trajectory = BuildPenaltyTrajectory(&config);
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXyFeasibilityResult result = penalty.accumulate(trajectory);

    const int lambda = config.feasibility_sample_intervals;
    double expected_cost = 0.0;
    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        const double piece_duration = trajectory.pieceDuration(maneuver);
        for (int piece = 0; piece < trajectory.numPieces(maneuver); ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                const MincoXyFeasibilitySample sample{
                    trajectory.evaluatePiece(maneuver, piece, local_time, 1),
                    trajectory.evaluatePiece(maneuver, piece, local_time, 2),
                    trajectory.evaluatePiece(maneuver, piece, local_time, 3),
                    trajectory.directionSign(maneuver)};
                const MincoXyConstraintValues values =
                    penalty.evaluateSample(sample);
                const double trapezoid =
                    (k == 0 || k == lambda) ? 0.5 : 1.0;
                const double penalty_sum =
                    config.weight_velocity *
                        MincoXyFeasibilityPenalty::L1Penalty(
                            values.velocity.value, config.l1_boundary) +
                    config.weight_tangential_accel *
                        MincoXyFeasibilityPenalty::L1Penalty(
                            values.tangential_accel.value, config.l1_boundary) +
                    config.weight_normal_accel *
                        MincoXyFeasibilityPenalty::L1Penalty(
                            values.normal_accel.value, config.l1_boundary) +
                    config.weight_curvature *
                        MincoXyFeasibilityPenalty::L1Penalty(
                            values.curvature.value, config.l1_boundary) +
                    config.weight_steer_rate *
                        MincoXyFeasibilityPenalty::L1Penalty(
                            values.steer_rate.value, config.l1_boundary);
                expected_cost += piece_duration / lambda * trapezoid *
                                 penalty_sum;
            }
        }
    }
    EXPECT_LT(RelativeError(result.cost, expected_cost), 1e-12);
    EXPECT_GT(result.cost, 0.0);
}

// 测试式 (10)–(14) 梯度链：聚合罚对路径点/段时长/换挡位置/换挡方向角的
// 解析梯度经五点中心差分对拍，阈值按验收口径取相对误差 ≤1e-6（实测余量
// 约两个数量级）。式 11/12 的 ∂G/∂t̄ 项与式 13/14 的时刻偏导是本层独有的
// 链条，缺项或错符号不会改变代价本身，只能靠差分对拍检出。
TEST(MincoXyFeasibilityPenaltyTest, GradientChainMatchesCentralDifference) {
    MincoXyConfig config = MakeTestConfig();
    config.creep_speed = kCreepSpeed;
    const MincoXyFeasibilityPenalty penalty(config);
    constexpr double kStep = 1e-5;

    // 可复现的问题实例（与 BuildPenaltyTrajectory 同参数，另存以便扰动）
    MincoXyBoundaryCondition start;
    start.position = {0.0, 0.0};
    start.heading = 0.15;
    start.direction_sign = 1.0;
    MincoXyBoundaryCondition end;
    end.position = {1.6, 0.9};
    end.heading = 1.1;
    end.direction_sign = -1.0;
    MincoXyGearPoint gear;
    gear.position = {0.9, 0.35};
    gear.heading = 0.4;
    MincoXyManeuverInput first;
    first.num_pieces = 2;
    first.duration = 1.1;
    first.direction_sign = 1.0;
    first.waypoints = {{0.5, 0.1}};
    MincoXyManeuverInput second;
    second.num_pieces = 1;
    second.duration = 0.8;
    second.direction_sign = -1.0;
    const std::vector<MincoXyGearPoint> gears{gear};
    const std::vector<MincoXyManeuverInput> maneuvers{first, second};
    const auto build = [&](const std::vector<MincoXyGearPoint>& gear_points,
                           const std::vector<MincoXyManeuverInput>& inputs) {
        MincoXyTrajectory trajectory(kCreepSpeed);
        trajectory.setTrajectory(start, end, gear_points, inputs);
        return trajectory;
    };
    const MincoXyTrajectory base = build(gears, maneuvers);
    const MincoXyFeasibilityResult result = penalty.accumulate(base);
    std::vector<MincoXyCoeffMatrix> gradient_x(result.gradients.x.size());
    std::vector<MincoXyCoeffMatrix> gradient_y(result.gradients.y.size());
    for (std::size_t maneuver = 0; maneuver < gradient_x.size(); ++maneuver) {
        gradient_x[maneuver] = result.gradients.x[maneuver];
        gradient_y[maneuver] = result.gradients.y[maneuver];
    }
    const MincoXyAdjointGradients adjoint =
        base.propagateAdjoint(gradient_x, gradient_y);

    for (int maneuver = 0; maneuver < 2; ++maneuver) {
        for (int index = 0;
             index < static_cast<int>(maneuvers[maneuver].waypoints.size());
             ++index) {
            for (int dim = 0; dim < 2; ++dim) {
                auto cost_at = [&](double offset) {
                    std::vector<MincoXyManeuverInput> perturbed = maneuvers;
                    perturbed[maneuver].waypoints[index](dim) += offset;
                    return penalty.accumulate(build(gears, perturbed)).cost;
                };
                const double numeric = CentralDifference5(cost_at, kStep);
                const double analytic =
                    adjoint.waypoints[maneuver][index](dim);
                EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
            }
        }
        auto cost_at = [&](double offset) {
            std::vector<MincoXyManeuverInput> perturbed = maneuvers;
            perturbed[maneuver].duration += offset;
            return penalty.accumulate(build(gears, perturbed)).cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const double analytic =
            result.gradients.durations[maneuver] + adjoint.durations[maneuver];
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
    for (int dim = 0; dim < 2; ++dim) {
        auto cost_at = [&](double offset) {
            std::vector<MincoXyGearPoint> perturbed = gears;
            perturbed[0].position(dim) += offset;
            return penalty.accumulate(build(perturbed, maneuvers)).cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const double analytic = adjoint.gear_positions[0](dim);
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
    auto cost_at_angle = [&](double offset) {
        std::vector<MincoXyGearPoint> perturbed = gears;
        perturbed[0].heading += offset;
        return penalty.accumulate(build(perturbed, maneuvers)).cost;
    };
    const double numeric_angle = CentralDifference5(cost_at_angle, kStep);
    const double analytic_angle = MincoXyTrajectory::GearAngleGradient(
        kCreepSpeed, gears[0].heading, adjoint.gear_velocities[0]);
    EXPECT_LT(RelativeError(analytic_angle, numeric_angle), 1e-6);
}

// 测试极端段时长比下可行性罚的有限性（与轨迹层同名用例配对）：融化会
// 主动压缩冗余段时长，此时 κ/κ̇ 的负次幂项最易溢出，代价与全部梯度必须
// 仍为有限值。
TEST(MincoXyFeasibilityPenaltyTest, ExtremeDurationsStayFinite) {
    MincoXyConfig config = MakeTestConfig();
    config.creep_speed = kCreepSpeed;
    const MincoXyTrajectory trajectory =
        BuildPenaltyTrajectory(&config, 1e-3, 1e2);
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXyFeasibilityResult result = penalty.accumulate(trajectory);
    EXPECT_TRUE(std::isfinite(result.cost));
    ASSERT_EQ(result.gradients.x.size(), result.gradients.y.size());
    for (std::size_t i = 0; i < result.gradients.x.size(); ++i) {
        EXPECT_TRUE(result.gradients.x[i].allFinite());
        EXPECT_TRUE(result.gradients.y[i].allFinite());
    }
    for (const double gradient : result.gradients.durations) {
        EXPECT_TRUE(std::isfinite(gradient));
    }
}

// 测试未构建轨迹的错误语义在两层之间统一：可行性罚聚合与轨迹层的
// jerk 项、伴随反传一律抛 std::logic_error（调用方状态机错误），
// 而不是 std::invalid_argument（入参非法）。因为 std::invalid_argument
// 是 std::logic_error 的派生类，必须先用派生类拦截才能区分两者。
TEST(MincoXyFeasibilityPenaltyTest, UnbuiltTrajectoryThrowsLogicError) {
    const MincoXyConfig config = MakeTestConfig();
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXyTrajectory empty(kCreepSpeed);
    ASSERT_EQ(empty.numManeuvers(), 0);
    const auto throws_bare_logic_error = [](const std::function<void()>& call) {
        try {
            call();
        } catch (const std::invalid_argument&) {
            return false;
        } catch (const std::logic_error&) {
            return true;
        }
        return false;
    };
    EXPECT_TRUE(throws_bare_logic_error([&] { penalty.accumulate(empty); }));
    EXPECT_TRUE(throws_bare_logic_error([&] { empty.jerkTerms(); }));
    EXPECT_TRUE(throws_bare_logic_error(
        [&] { empty.propagateAdjoint({}, {}); }));
}

// 测试非法配置在构造期被拒绝：几何/极限参数非正、权重为负、采样区间数
// 非法、分界点非正。因为静默接受非法极限会让约束语义失真而不报错。
TEST(MincoXyFeasibilityPenaltyTest, InvalidConfigsAreRejected) {
    MincoXyConfig config = MakeTestConfig();
    config.wheelbase = 0.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.max_velocity = -1.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.max_acceleration = 0.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.max_lateral_acceleration = -0.5;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.max_steer_angle = 0.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.max_steer_angle = 2.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.max_steer_rate = 0.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.epsilon_g = -1e-9;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.l1_boundary = 0.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.feasibility_sample_intervals = 0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.weight_velocity = -1.0;
    EXPECT_TRUE(RejectedByConstruction(config));
    config = MakeTestConfig();
    config.weight_steer_rate = std::nan("");
    EXPECT_TRUE(RejectedByConstruction(config));
    // 默认配置（ε_g>0）必须可构造，派生曲率上限与 VehicleParams 同口径
    EXPECT_FALSE(RejectedByConstruction(MincoXyConfig()));
    const MincoXyFeasibilityPenalty penalty(MakeTestConfig());
    EXPECT_NEAR(penalty.maxCurvature(), std::tan(0.001) / 2.5, 1e-18);
    EXPECT_NEAR(penalty.config().max_velocity, 0.01, 1e-18);
}

// 测试正则化在近零速区的保护作用：ε_g>0 时 κ/κ̇/约束值均有限，且在
// 速率远大于 ε_g 的常规区段与 ε_g=0 的结果一致到 ε_g 引入的量级以下。
// 因为融化平衡态下段内近零速是预期行为，分母奇异会让求解器直接崩掉。
TEST(MincoXyFeasibilityPenaltyTest, RegularizationKeepsNearZeroSpeedFinite) {
    MincoXyConfig regularized = MakeTestConfig();
    regularized.epsilon_g = 1e-8;
    const MincoXyFeasibilityPenalty guarded(regularized);
    const MincoXyFeasibilityPenalty exact(MakeTestConfig());
    MincoXyFeasibilitySample stopped = MakeViolatingSample(1.0);
    stopped.velocity = {0.0, 0.0};
    const MincoXySteerRateTerms terms = guarded.evaluateSteerRateTerms(stopped);
    EXPECT_TRUE(std::isfinite(terms.curvature));
    EXPECT_TRUE(std::isfinite(terms.curvature_rate));
    EXPECT_TRUE(std::isfinite(terms.steer_rate));
    const MincoXyConstraintValues values = guarded.evaluateSample(stopped);
    EXPECT_TRUE(std::isfinite(values.curvature.value));
    EXPECT_TRUE(std::isfinite(values.steer_rate.value));
    // 常规速度下两档结果差异量级受 (ε_g/‖σ̇‖²) 控制
    const MincoXyFeasibilitySample moving = MakeViolatingSample(1.0);
    const double guarded_kappa = guarded.evaluateSteerRateTerms(moving).curvature;
    const double exact_kappa = exact.evaluateSteerRateTerms(moving).curvature;
    EXPECT_LT(std::abs(guarded_kappa - exact_kappa),
              std::abs(exact_kappa) * 1e-4);
}
}  // namespace
}  // namespace apa_post_processor
