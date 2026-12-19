#include "minco_xy_maneuver_melter.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "../../util/topology_cleaner.h"

namespace apa_post_processor {
namespace {
// 角度归一化到 (-π, π]
double WrapAngle(double angle) {
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle <= -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}

// 两向量夹角 (rad，[0, π])
double AngleBetween(const Eigen::Vector2d& first,
                    const Eigen::Vector2d& second) {
    const double norms = first.norm() * second.norm();
    if (!(norms > 0.0)) {
        return 0.0;
    }
    const double cosine =
        std::max(-1.0, std::min(1.0, first.dot(second) / norms));
    return std::acos(cosine);
}

// 重定时采样点：几何量（空间轨迹不变）与时间量（由重定时映射给出）分离，
// 使"只重定时、不改空间轨迹"在数据结构层面即可核对
struct MeltSample {
    // 沿行驶方向的累计弧长 (m)
    double arc{0.0};
    // 原始时间戳 (s)（保留段沿用）
    double time{0.0};
    // 世界系位置
    Eigen::Vector2d position{0.0, 0.0};
    // 航向 (rad)
    double heading{0.0};
    // 沿行驶方向的非负速率 v_ℓ (m/s)
    double speed{0.0};
    // 沿行驶方向的纵向加速度 dv_ℓ/dt (m/s²)
    double accel{0.0};
    // 运动方向签名 η
    double direction_sign{1.0};
    // 有向运动曲率 κ = η·(σ̇×σ̈)/‖σ̇‖³ (1/m)
    double kappa{0.0};
    // 前轮转角 δ = atan(L·κ) (rad)
    double steer{0.0};
    // dδ/dℓ (rad/m)：δ̇ 重算的链式因子（与重定时无关的空间导数）
    double steer_per_ell{0.0};
    // 所属 maneuver / 片索引与片内局部时刻（供按弧长精确反演原多项式）
    int maneuver{0};
    int piece{0};
    double piece_time{0.0};
};

// 逐 maneuver 采样结果
struct ManeuverSamples {
    // 等空间步长的采样点
    std::vector<MeltSample> samples;
    // 该 maneuver 在原轨迹中的起始时间 (s)
    double start_time{0.0};
    // 原始段时长 (s)
    double duration{0.0};
};

// 由多项式各阶导填充单点：位置/航向/速率来自原多项式，曲率按论文式 (1f)
// 的有向形式、δ 按 atan(L·κ)、dδ/dℓ 按 (dδ/dt)/‖σ̇‖ 链式计算（与优化罚
// 同一套公式，一致性由单测对拍钉住）
MeltSample MakeSample(const MincoXyTrajectory& trajectory, int maneuver,
                      int piece, double local_time, double arc,
                      double direction_sign, double wheelbase) {
    MeltSample sample;
    sample.arc = arc;
    sample.direction_sign = direction_sign;
    sample.maneuver = maneuver;
    sample.piece = piece;
    sample.piece_time = local_time;
    sample.position = trajectory.evaluatePiece(maneuver, piece, local_time, 0);
    const Eigen::Vector2d velocity =
        trajectory.evaluatePiece(maneuver, piece, local_time, 1);
    const Eigen::Vector2d acceleration =
        trajectory.evaluatePiece(maneuver, piece, local_time, 2);
    const Eigen::Vector2d jerk =
        trajectory.evaluatePiece(maneuver, piece, local_time, 3);
    const double speed = velocity.norm();
    sample.speed = speed;
    sample.heading = std::atan2(direction_sign * velocity.y(),
                                direction_sign * velocity.x());
    if (!(speed > 0.0)) {
        return sample;
    }
    sample.accel = velocity.dot(acceleration) / speed;
    const double cross = velocity.x() * acceleration.y() -
                         velocity.y() * acceleration.x();
    const double speed_squared = speed * speed;
    sample.kappa = direction_sign * cross / (speed_squared * speed);
    sample.steer = std::atan(wheelbase * sample.kappa);
    const double jerk_cross =
        velocity.x() * jerk.y() - velocity.y() * jerk.x();
    // κ̇ = η[μ/‖σ̇‖³ − 3ρν/‖σ̇‖⁵]，μ=v×j、ρ=v×a、ν=v·a（与可行性罚
    // 项同一解析式）；第二项化简后分母为 ‖σ̇‖ 一次幂而非二次幂：把 ρ 用
    // κ 表达（ρ=κ‖σ̇‖³/η）、ν 用沿程加速度表达（ν=a_ℓ‖σ̇‖）后
    // 3ρν/‖σ̇‖⁵ = 3κa_ℓ/‖σ̇‖。写成 ‖σ̇‖² 会在蠕行速度下把该项放大 1/‖σ̇‖
    // 倍（实测 v≈0.06 m/s 时 δ̇ 被放大 10 倍以上、交付门误判）
    const double kappa_rate =
        direction_sign * jerk_cross / (speed_squared * speed) -
        3.0 * sample.kappa * sample.accel / speed;
    const double steer_squared = wheelbase * sample.kappa;
    const double denominator = 1.0 + steer_squared * steer_squared;
    sample.steer_per_ell = wheelbase * kappa_rate / (denominator * speed);
    return sample;
}

// 逐 maneuver 等空间步长采样：片内按时间步进并累计弧长，同时记录原始
// 时间戳（重定时区间外沿用）
void SampleManeuver(const MincoXyTrajectory& trajectory, int maneuver,
                    double spatial_step, double wheelbase,
                    ManeuverSamples* result) {
    const double direction_sign = trajectory.directionSign(maneuver);
    const double start_time = trajectory.maneuverStartTime(maneuver);
    const double duration = trajectory.maneuverDuration(maneuver);
    result->start_time = start_time;
    result->duration = duration;
    double arc = 0.0;
    Eigen::Vector2d previous = trajectory.evaluatePiece(maneuver, 0, 0.0, 0);
    MeltSample first = MakeSample(trajectory, maneuver, 0, 0.0, 0.0,
                                  direction_sign, wheelbase);
    first.time = start_time;
    result->samples.push_back(first);
    for (int piece = 0; piece < trajectory.numPieces(maneuver); ++piece) {
        const double piece_duration = trajectory.pieceDuration(maneuver);
        if (piece > 0) {
            // 显式补齐片起点采样：使按弧长定位时的括区间永不跨片，
            // 牛顿反演可在单一多项式片内完成
            MeltSample start_sample = MakeSample(trajectory, maneuver, piece,
                                                 0.0, arc, direction_sign,
                                                 wheelbase);
            start_sample.time = start_time + piece * piece_duration;
            result->samples.push_back(start_sample);
        }
        // 两遍估计：先用粗采样测该片弧长，再按空间步长定步数，使采样点
        // 密度与弧长而非时间挂钩（重定时后仍能保证窗口边界的插值精度）
        Eigen::Vector2d probe_previous =
            trajectory.evaluatePiece(maneuver, piece, 0.0, 0);
        double probe_length = 0.0;
        constexpr int kProbeSteps = 8;
        for (int k = 1; k <= kProbeSteps; ++k) {
            const double probe_time =
                piece_duration * static_cast<double>(k) / kProbeSteps;
            const Eigen::Vector2d probe_position = trajectory.evaluatePiece(
                maneuver, piece, probe_time, 0);
            probe_length += (probe_position - probe_previous).norm();
            probe_previous = probe_position;
        }
        const int steps =
            std::max(1, static_cast<int>(std::ceil(probe_length /
                                                   spatial_step)));
        for (int k = 1; k <= steps; ++k) {
            const double local_time =
                piece_duration * static_cast<double>(k) / steps;
            const Eigen::Vector2d position =
                trajectory.evaluatePiece(maneuver, piece, local_time, 0);
            arc += (position - previous).norm();
            previous = position;
            MeltSample sample =
                MakeSample(trajectory, maneuver, piece, local_time, arc,
                           direction_sign, wheelbase);
            sample.time = start_time + piece * piece_duration + local_time;
            result->samples.push_back(sample);
        }
    }
}

// 8 点 Gauss-Legendre 求积计算片内弧长 ∫‖σ̇‖dt。‖σ̇‖ 为多项式速率的模，
// 在单片内光滑，单区间即达机器精度量级，无需自适应细分
constexpr double kGaussNodes[8] = {-0.9602898564975363, -0.7966664774136267,
                                   -0.5255324099163290, -0.1834346424956498,
                                   0.1834346424956498, 0.5255324099163290,
                                   0.7966664774136267, 0.9602898564975363};
constexpr double kGaussWeights[8] = {0.1012285362903763, 0.2223810344533745,
                                     0.3137066458778873, 0.3626837833783620,
                                     0.3626837833783620, 0.3137066458778873,
                                     0.2223810344533745, 0.1012285362903763};
double ArcLengthInPiece(const MincoXyTrajectory& trajectory, int maneuver,
                        int piece, double t_begin, double t_end) {
    const double half = 0.5 * (t_end - t_begin);
    const double center = 0.5 * (t_end + t_begin);
    double sum = 0.0;
    for (int i = 0; i < 8; ++i) {
        const double time = center + half * kGaussNodes[i];
        sum += kGaussWeights[i] *
               trajectory.evaluatePiece(maneuver, piece, time, 1).norm();
    }
    return half * sum;
}

// 按弧长精确求值的弧长残差容差 (m)：单片内 s(t) 单调光滑，牛顿反演实际
// 收敛到 1e-12 量级；此容差仅用于后置校验的防御纵深
constexpr double kExactArcTolerance = 1e-9;

// 按弧长精确求值：先由采样表定位所在片与片内时刻初值，再以牛顿迭代反演
// t(s)（弧长用 Gauss 求积积分、导数即 ‖σ̇‖），最后在原多项式上精确求值。
// 不对位置/速度做线性插值：使求根残差满足 ε_h、窗口边界速度对真实多项式
// 满足 ε_v（第 4 项裁决的最终口径）
bool EvaluateAtArcExact(const MincoXyTrajectory& trajectory,
                        const std::vector<MeltSample>& samples,
                        double wheelbase, double target_arc, MeltSample* out) {
    if (samples.size() < 2 || !std::isfinite(target_arc)) {
        return false;
    }
    if (target_arc <= samples.front().arc) {
        *out = samples.front();
        return true;
    }
    if (target_arc >= samples.back().arc) {
        *out = samples.back();
        return true;
    }
    std::size_t upper = 1;
    while (upper < samples.size() && samples[upper].arc < target_arc) {
        ++upper;
    }
    // 片起点已显式采样，故括区间落在同一片内
    const MeltSample& lower = samples[upper - 1];
    const MeltSample& next = samples[upper];
    const double piece_duration = trajectory.pieceDuration(lower.maneuver);
    const double span = next.arc - lower.arc;
    const double ratio = (span > 0.0) ? (target_arc - lower.arc) / span : 0.0;
    const double limit = piece_duration - lower.piece_time;
    double delta = std::max(0.0, std::min(limit,
                                          ratio * (next.piece_time -
                                                   lower.piece_time)));
    const double target_delta = target_arc - lower.arc;
    for (int i = 0; i < 24; ++i) {
        const double value =
            ArcLengthInPiece(trajectory, lower.maneuver, lower.piece,
                             lower.piece_time, lower.piece_time + delta) -
            target_delta;
        if (std::abs(value) <= 1e-12) {
            break;
        }
        const double derivative = trajectory
                                      .evaluatePiece(lower.maneuver,
                                                     lower.piece,
                                                     lower.piece_time + delta,
                                                     1)
                                      .norm();
        if (!(derivative > 1e-9)) {
            break;
        }
        delta = std::max(
            0.0, std::min(limit, delta - value / derivative));
    }
    // 后置校验：迭代退出（上限或导数守卫）不等于收敛，此处复核最终残差，
    // 不达标按失败处理（不返回来路不明的近似几何）
    const double final_residual =
        ArcLengthInPiece(trajectory, lower.maneuver, lower.piece,
                         lower.piece_time, lower.piece_time + delta) -
        target_delta;
    if (std::abs(final_residual) > kExactArcTolerance) {
        return false;
    }
    *out = MakeSample(trajectory, lower.maneuver, lower.piece,
                      lower.piece_time + delta, target_arc,
                      lower.direction_sign, wheelbase);
    out->time = lower.time + delta;
    return std::isfinite(out->speed);
}

// 单侧斜坡求根：h(ρ)=2·a_ramp·ρ − v_orig(cusp+side·ρ)²。side=−1 为减速侧、
// +1 为加速侧。自 ρ=0 以不超过扫描步长的间隔向上寻找首个可括变号点，
// 区间内二分求根并取最小可括根；域边命中须同时满足函数残差与速度连续
// 残差才按饱和根接受（ε_h 不自动蕴涵 ε_v）。返回 false 表示可行区间内
// 未找到可括根（相切/窄峰根按设计刻意排除，不得表述为数学上无根）
bool SolveRampArc(const MincoXyTrajectory& trajectory,
                  const std::vector<MeltSample>& samples, double cusp_arc,
                  int side, double rho_max, double ramp_accel,
                  const MincoXyConfig& config, double* arc, bool* saturated) {
    if (!(rho_max > 0.0) || !(ramp_accel > 0.0)) {
        return false;
    }
    // 速度平方量纲的残差函数：以按弧长精确求值的原多项式速率代入，
    // 使 ε_h 残差与 ε_v 连续性都是对真实轨迹而非阶样剖面的口径
    const auto height = [&](double rho, double* speed) {
        MeltSample probe;
        const bool ok = EvaluateAtArcExact(trajectory, samples,
                                           config.wheelbase,
                                           cusp_arc + side * rho, &probe);
        if (!ok || !std::isfinite(probe.speed)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        if (speed != nullptr) {
            *speed = probe.speed;
        }
        return 2.0 * ramp_accel * rho - probe.speed * probe.speed;
    };
    const double step =
        std::min(config.dwell_scan_step, std::max(rho_max, 1e-9));
    double previous_rho = 0.0;
    double previous_height = height(0.0, nullptr);
    if (!std::isfinite(previous_height)) {
        return false;
    }
    for (double rho = step; rho <= rho_max + 1e-12; rho += step) {
        const double clamped = std::min(rho, rho_max);
        const double current_height = height(clamped, nullptr);
        if (!std::isfinite(current_height)) {
            return false;
        }
        if (std::abs(current_height) <= config.dwell_root_residual_tolerance) {
            // 采样点恰好命中：以该节点为中心扩展单步区间并按可行域裁剪，
            // 两端异号（或端点也在容差内并与另端形成变号）才确认为端点根
            const double lower = std::max(0.0, clamped - step);
            const double upper = std::min(rho_max, clamped + step);
            const double lower_height = height(lower, nullptr);
            const double upper_height = height(upper, nullptr);
            if (!std::isfinite(lower_height) || !std::isfinite(upper_height)) {
                return false;
            }
            if (lower_height <= 0.0 && upper_height >= 0.0) {
                *arc = clamped;
                *saturated = false;
                return true;
            }
            // 两端同号或裁剪后无有效区间：不接受为端点根
            return false;
        }
        if (previous_height < 0.0 && current_height > 0.0) {
            double lower = previous_rho;
            double upper = clamped;
            for (int i = 0; i < config.dwell_max_root_iterations; ++i) {
                const double middle = 0.5 * (lower + upper);
                const double middle_height = height(middle, nullptr);
                if (!std::isfinite(middle_height)) {
                    return false;
                }
                if (middle_height > 0.0) {
                    upper = middle;
                } else {
                    lower = middle;
                }
            }
            *arc = 0.5 * (lower + upper);
            *saturated = false;
            return true;
        }
        previous_rho = clamped;
        previous_height = current_height;
        if (clamped >= rho_max) {
            break;
        }
    }
    // 域边命中：函数残差与速度连续残差都满足才接受为饱和根
    double edge_speed = 0.0;
    const double edge_height = height(rho_max, &edge_speed);
    if (!std::isfinite(edge_height) ||
        std::abs(edge_height) > config.dwell_root_residual_tolerance) {
        return false;
    }
    const double expected_speed = std::sqrt(2.0 * ramp_accel * rho_max);
    if (std::abs(expected_speed - edge_speed) >
        config.dwell_speed_tolerance) {
        return false;
    }
    *arc = rho_max;
    *saturated = true;
    return true;
}

// 交付轨迹点装配：位置/航向来自几何采样，v/a/δ/δ̇ 由重定时映射给出。
// 带符号速度字段为 η·v_ℓ；纵向加速度同为 η·(dv_ℓ/dt)，使方向分离检查
// η·a ∈ [max_decel, 0]（减速）与 [0, max_accel]（加速）自洽成立
void AppendPoint(const MeltSample& sample, double time, double speed,
                 double accel_ell, double steer, double steer_per_ell,
                 Trajectory* out) {
    // 零时长且零位置增量的重复点统一去重：来源有三——片边界的补采样对、
    // 拼接闭合后的交界重合点、以及停驻段与斜坡段的接缝点
    if (!out->empty()) {
        const TrajectoryPoint& last = out->back();
        const double delta_time = time - last.getT();
        const double step = std::hypot(sample.position.x() - last.x,
                                       sample.position.y() - last.y);
        if (delta_time <= 1e-12 && step <= 1e-9) {
            return;
        }
    }
    TrajectoryPoint point(sample.position.x(), sample.position.y(),
                          sample.heading);
    point.setT(time);
    point.setV(sample.direction_sign * speed);
    point.setA(sample.direction_sign * accel_ell);
    point.setDelta(steer);
    point.setDeltaDot(steer_per_ell * speed);
    out->push_back(point);
}
}  // namespace

MincoXyManeuverMelter::MincoXyManeuverMelter(const MincoXyConfig& config)
    : config_(config) {
    config_.validate();
}

const MincoXyConfig& MincoXyManeuverMelter::config() const { return config_; }

std::vector<MincoXyManeuverMeltInfo> MincoXyManeuverMelter::detectRedundant(
    const MincoXySolverResult& solved) const {
    const MincoXyTrajectory& trajectory = solved.trajectory.value();
    const int num_maneuvers = trajectory.numManeuvers();
    std::vector<MincoXyManeuverMeltInfo> infos;
    infos.reserve(static_cast<std::size_t>(num_maneuvers));
    for (int i = 0; i < num_maneuvers; ++i) {
        MincoXyManeuverMeltInfo info;
        info.endpoint = (i == 0 || i + 1 == num_maneuvers);
        // 判据一：相邻换挡点距离（本段起点侧换挡点与终点侧换挡点）。
        // 换挡点由相邻 maneuver 共享，故取本段首末点的实际距离即换挡点间距
        const Eigen::Vector2d head = trajectory.evaluatePiece(i, 0, 0.0, 0);
        const int last_piece = trajectory.numPieces(i) - 1;
        const Eigen::Vector2d tail = trajectory.evaluatePiece(
            i, last_piece, trajectory.pieceDuration(i), 0);
        info.gear_distance = (tail - head).norm();
        // 判据二：通过方向角差——前一段末速度与后一段初速度的实际方向
        // 夹角，即 angle(v^g_{i-1}, -v^g_i)。用实速度矢量构造，不读 θ^g
        // 字段，防止换挡 π 偏移约定泄漏进判据（不得退化为 |Δθ|）
        if (i > 0 && i + 1 < num_maneuvers) {
            const Eigen::Vector2d before = trajectory.evaluatePiece(
                i - 1, trajectory.numPieces(i - 1) - 1,
                trajectory.pieceDuration(i - 1), 1);
            const Eigen::Vector2d after =
                trajectory.evaluatePiece(i + 1, 0, 0.0, 1);
            info.through_angle_error = AngleBetween(before, after);
        }
        if (!info.endpoint &&
            info.gear_distance < config_.melt_gear_distance_threshold &&
            info.through_angle_error <
                config_.melt_through_angle_threshold) {
            info.classification = MincoXyMeltClass::REDUNDANT;
        }
        infos.push_back(info);
    }
    return infos;
}

MincoXyMeltResult MincoXyManeuverMelter::melt(
    const MincoXySolverResult& solved) const {
    MincoXyMeltResult result;
    if (!solved.trajectory.has_value()) {
        throw std::invalid_argument("融化输入必须携带已构建的轨迹");
    }
    const MincoXyTrajectory& trajectory = solved.trajectory.value();
    const int num_maneuvers = trajectory.numManeuvers();
    if (static_cast<int>(solved.gear_points.size()) != num_maneuvers - 1) {
        throw std::invalid_argument("换挡点数量必须为 maneuver 数减一");
    }
    result.maneuver_infos = this->detectRedundant(solved);
    std::vector<int> retained;
    retained.reserve(static_cast<std::size_t>(num_maneuvers));
    for (int i = 0; i < num_maneuvers; ++i) {
        if (result.maneuver_infos[static_cast<std::size_t>(i)]
                .classification == MincoXyMeltClass::REDUNDANT) {
            ++result.removed_count;
            continue;
        }
        retained.push_back(i);
    }
    result.pruned = result.removed_count > 0;
    if (retained.size() < 2) {
        result.failure_detail = "修剪后不足两个机动段，无法构造停驻窗口";
        return result;
    }
    // 逐保留段采样（等空间步长），并累计全局弧长
    std::vector<ManeuverSamples> segments;
    segments.reserve(retained.size());
    for (const int index : retained) {
        ManeuverSamples samples;
        SampleManeuver(trajectory, index, config_.output_spatial_step,
                       config_.wheelbase, &samples);
        segments.push_back(std::move(samples));
    }
    // 拼接微调：闭合相邻保留段之间的位置/航向差（原地折返段的位移被剔除
    // 后，两侧换挡点并不严格重合）。修正量线性分布于两侧的混合窗口内，
    // 不重新全局求解、不触碰整条轨迹的首末点
    for (std::size_t s = 1; s < segments.size(); ++s) {
        std::vector<MeltSample>& previous = segments[s - 1].samples;
        std::vector<MeltSample>& current = segments[s].samples;
        const Eigen::Vector2d gap = previous.back().position -
                                    current.front().position;
        const double correction = gap.norm();
        result.max_splice_correction =
            std::max(result.max_splice_correction, correction);
        const double heading_gap =
            WrapAngle(previous.back().heading - current.front().heading);
        const auto blend = [](std::vector<MeltSample>* target, bool at_end,
                              const Eigen::Vector2d& shift, double dtheta,
                              double blend_arc) {
            const double total = target->back().arc - target->front().arc;
            const double window = std::min(blend_arc, 0.5 * total);
            if (!(window > 0.0)) {
                return;
            }
            for (MeltSample& sample : *target) {
                double ratio = 0.0;
                if (at_end) {
                    const double distance = target->back().arc - sample.arc;
                    ratio = std::max(0.0, 1.0 - distance / window);
                } else {
                    const double distance = sample.arc - target->front().arc;
                    ratio = std::max(0.0, 1.0 - distance / window);
                }
                sample.position += ratio * shift;
                sample.heading += ratio * dtheta;
            }
        };
        // 闭合语义：两侧各向中点走一半——前段末端减去半间隙、后段首端加上
        // 半间隙，聚合后间隙归零（航向同口径）。符号必须成反：若两侧同号，
        // 间隙会被放大一倍而非闭合
        blend(&previous, true, -0.5 * gap, -0.5 * heading_gap,
              config_.splice_blend_arc);
        blend(&current, false, 0.5 * gap, 0.5 * heading_gap,
              config_.splice_blend_arc);
        // 前提钉住：精确求值返回的是**原多项式**几何，拼接混合对它不可见。
        // 当前安全仅因 cusp 处混合量恒为数值零（换挡点位置由两侧蠕行边界
        // 共享），且停驻窗口只开在 cusp；若将来允许在混合量非零的交界开窗，
        // 必须先统一采样几何与多项式几何的口径
    }
    // 重建全局弧长：以修正后的位置累计，窗口几何与原轨迹逐点一致
    double arc = 0.0;
    Eigen::Vector2d last_position = segments.front().samples.front().position;
    for (std::size_t s = 0; s < segments.size(); ++s) {
        for (MeltSample& sample : segments[s].samples) {
            arc += (sample.position - last_position).norm();
            last_position = sample.position;
            sample.arc = arc;
        }
    }
    // 停驻窗口：仅插入在方向相反的相邻保留段交界处（同向交界是合并缝，
    // 不产生换挡停驻）。可行上界取该侧可用弧长的一半，避免相邻窗口重叠
    std::vector<double> segment_end_arc;
    segment_end_arc.reserve(segments.size());
    for (const ManeuverSamples& samples : segments) {
        segment_end_arc.push_back(samples.samples.back().arc);
    }
    std::vector<MincoXyDwellWindow> windows(segments.size() - 1);
    std::vector<bool> is_cusp(segments.size() - 1, false);
    for (std::size_t s = 0; s + 1 < segments.size(); ++s) {
        const double sign_before = segments[s].samples.front().direction_sign;
        const double sign_after =
            segments[s + 1].samples.front().direction_sign;
        if (sign_before * sign_after > 0.0) {
            continue;
        }
        is_cusp[s] = true;
        MincoXyDwellWindow& window = windows[s];
        window.gear_index = static_cast<int>(s);
        window.dwell_duration = config_.shift_dwell_duration;
        // 方向分离上限：减速侧 |max_decel|、加速侧 max_accel
        const double decel_limit = std::abs(config_.max_decel);
        const double accel_limit = config_.max_accel;
        const double ramp =
            std::min(config_.shift_ramp_accel, std::min(decel_limit,
                                                        accel_limit));
        const double side_arc_before =
            segments[s].samples.back().arc -
            segments[s].samples.front().arc;
        const double side_arc_after =
            segments[s + 1].samples.back().arc -
            segments[s + 1].samples.front().arc;
        const double rho_max_before = 0.5 * side_arc_before;
        const double rho_max_after = 0.5 * side_arc_after;
        const double cusp_arc = segment_end_arc[s];
        const auto solve = [&](int side, double rho_max, double accel,
                               double* rho, bool* saturated) {
            return SolveRampArc(trajectory, segments[side < 0 ? s : s + 1].samples,
                                cusp_arc, side, rho_max, accel, config_, rho,
                                saturated);
        };
        // 逐侧求解：首次用统一幅值，仅失败侧单独按该侧方向分离上限重解
        // （绝不重解已成功的另一侧，避免两侧弧长/幅值口径错配）
        window.decel_ramp_accel = ramp;
        bool decel_ok = solve(-1, rho_max_before, ramp, &window.decel_arc,
                              &window.decel_saturated);
        if (!decel_ok) {
            window.decel_ramp_accel = decel_limit;
            window.decel_retried_at_limit = true;
            decel_ok = solve(-1, rho_max_before, decel_limit,
                             &window.decel_arc, &window.decel_saturated);
        }
        window.accel_ramp_accel = ramp;
        bool accel_ok = solve(1, rho_max_after, ramp, &window.accel_arc,
                              &window.accel_saturated);
        if (!accel_ok) {
            window.accel_ramp_accel = accel_limit;
            window.accel_retried_at_limit = true;
            accel_ok = solve(1, rho_max_after, accel_limit,
                             &window.accel_arc, &window.accel_saturated);
        }
        if (!decel_ok || !accel_ok) {
            result.failure_detail =
                "换挡停驻窗口不可行：可行区间内未找到可括根或斜坡空间不足"
                "（失败侧已按方向分离上限重试）";
            result.trajectory.clear();
            result.path = Path();
            return result;
        }
        MeltSample decel_entry;
        MeltSample accel_exit;
        EvaluateAtArcExact(trajectory, segments[s].samples, config_.wheelbase,
                           cusp_arc - window.decel_arc, &decel_entry);
        EvaluateAtArcExact(trajectory, segments[s + 1].samples,
                           config_.wheelbase, cusp_arc + window.accel_arc,
                           &accel_exit);
        window.decel_entry_speed = decel_entry.speed;
        window.accel_exit_speed = accel_exit.speed;
        window.decel_duration =
            window.decel_entry_speed / window.decel_ramp_accel;
        window.accel_duration =
            window.accel_exit_speed / window.accel_ramp_accel;
        const double original_span_time =
            accel_exit.time - decel_entry.time;
        const double new_span_time = window.decel_duration +
                                     window.dwell_duration +
                                     window.accel_duration;
        window.delta_time = new_span_time - original_span_time;
        // 按侧边界速度连续残差：新剖面端点速率 vs 原多项式在同一弧长处的
        // 速率（后者已按弧长精确求值）
        window.decel_speed_residual = std::abs(
            window.decel_entry_speed -
            std::sqrt(2.0 * window.decel_ramp_accel * window.decel_arc));
        window.accel_speed_residual = std::abs(
            window.accel_exit_speed -
            std::sqrt(2.0 * window.accel_ramp_accel * window.accel_arc));
        result.dwell_time_total += window.dwell_duration;
        result.delta_time_total += window.delta_time;
    }
    // 采样输出：保留段按原多项式节拍直通（时间轴整体平移），停驻窗口内按
    // 重定时映射重新定位；v/a/δ̇ 全部按重算后的量写入
    Trajectory output;
    output.reserve(segments.size() * 64);
    double time = 0.0;
    for (std::size_t s = 0; s < segments.size(); ++s) {
        const auto& samples = segments[s].samples;
        const double lead_arc = (s > 0 && is_cusp[s - 1])
                                    ? windows[s - 1].accel_arc
                                    : 0.0;
        const double trail_arc =
            (s + 1 < segments.size() && is_cusp[s]) ? windows[s].decel_arc
                                                    : 0.0;
        MeltSample lead;
        EvaluateAtArcExact(trajectory, samples, config_.wheelbase,
                           samples.front().arc + lead_arc, &lead);
        const double time_at_lead = lead.time;
        // 片起点补采样与上一片末采样构成 (t, x) 精确重复点，发射处按弧长去重，
        // 避免多片 maneuver 的交付轨迹出现零时长重复点
        double last_arc = -1.0;
        for (const MeltSample& sample : samples) {
            if (sample.arc < samples.front().arc + lead_arc - 1e-12) {
                continue;
            }
            if (sample.arc >
                samples.back().arc - trail_arc + 1e-12) {
                continue;
            }
            if (sample.arc <= last_arc + 1e-12) {
                continue;
            }
            last_arc = sample.arc;
            AppendPoint(sample, time + (sample.time - time_at_lead),
                        sample.speed, sample.accel, sample.steer,
                        sample.steer_per_ell, &output);
        }
        if (s + 1 == segments.size() || !is_cusp[s]) {
            // 同向合并缝或无后续窗口：按原多项式节拍推进时间轴
            MeltSample trail;
            EvaluateAtArcExact(trajectory, samples, config_.wheelbase,
                               samples.back().arc - trail_arc, &trail);
            time += trail.time - time_at_lead;
            continue;
        }
        // 先按原节拍走到窗口入口，再按重定时映射推进（否则窗口采样点会
        // 回落到段起始时刻，破坏时间戳单调性）
        MeltSample trail;
        EvaluateAtArcExact(trajectory, samples, config_.wheelbase,
                           samples.back().arc - trail_arc, &trail);
        time += trail.time - time_at_lead;
        const MincoXyDwellWindow& window = windows[s];
        const double cusp_arc = segment_end_arc[s];
        MeltSample cusp;
        EvaluateAtArcExact(trajectory, samples, config_.wheelbase, cusp_arc,
                           &cusp);
        // 停驻段转向角构造值登记入窗口元数据（交付门按同一值复验停驻段
        // δ 的恒定性）：共享 a^g 与反向 η 使运动曲率 κ 连续穿过 cusp，
        // 两侧采样给出同一 δ_cusp
        windows[s].dwell_delta = cusp.steer;
        // 减速斜坡：匀减速 −a_ramp，v² 沿弧长线性降到 0
        const double decel_step =
            std::max(config_.output_temporal_step, 1e-6);
        const int decel_count = std::max(
            1, static_cast<int>(std::ceil(window.decel_duration /
                                          decel_step)));
        for (int k = 0; k <= decel_count; ++k) {
            const double local =
                window.decel_duration * static_cast<double>(k) /
                decel_count;
            const double speed =
                std::max(0.0, window.decel_entry_speed -
                                  window.decel_ramp_accel * local);
            const double progressed =
                window.decel_entry_speed * local -
                0.5 * window.decel_ramp_accel * local * local;
            MeltSample point;
            EvaluateAtArcExact(trajectory, samples, config_.wheelbase,
                               cusp_arc - window.decel_arc + progressed,
                               &point);
            AppendPoint(point, time + local, speed,
                        -window.decel_ramp_accel, point.steer,
                        point.steer_per_ell, &output);
        }
        time += window.decel_duration;
        // 停驻段：位置固定于 cusp、θ 恒为 cusp 共享航向、δ≡δ_cusp（停车
        // 保持转向角不回正）、δ̇≡0、v≡0
        const MeltSample cusp_point = cusp;
        const double dwell_step =
            std::max(config_.output_temporal_step, 1e-6);
        const int dwell_count = std::max(
            1, static_cast<int>(std::ceil(window.dwell_duration /
                                          dwell_step)));
        for (int k = 0; k <= dwell_count; ++k) {
            const double local =
                window.dwell_duration * static_cast<double>(k) / dwell_count;
            MeltSample point = cusp_point;
            point.steer = window.dwell_delta;
            point.steer_per_ell = 0.0;
            AppendPoint(point, time + local, 0.0, 0.0, window.dwell_delta,
                        0.0, &output);
        }
        time += window.dwell_duration;
        // 加速斜坡：匀加速 +a_ramp，v² 沿弧长从 0 线性升到出口速率
        const double accel_step =
            std::max(config_.output_temporal_step, 1e-6);
        const int accel_count = std::max(
            1, static_cast<int>(std::ceil(window.accel_duration /
                                          accel_step)));
        for (int k = 0; k <= accel_count; ++k) {
            const double local =
                window.accel_duration * static_cast<double>(k) / accel_count;
            const double speed = std::min(
                window.accel_exit_speed, window.accel_ramp_accel * local);
            const double progressed =
                0.5 * window.accel_ramp_accel * local * local;
            MeltSample point;
            EvaluateAtArcExact(trajectory, segments[s + 1].samples,
                               config_.wheelbase, cusp_arc + progressed,
                               &point);
            AppendPoint(point, time + local, speed, window.accel_ramp_accel,
                        point.steer, point.steer_per_ell, &output);
        }
        time += window.accel_duration;
    }
    // 修剪后的几何路径：复用既有拓扑清理的二遍重建约定（剔除废段标记、
    // 同向合并、方向相反段绝不合并）
    std::vector<Maneuver> maneuvers;
    maneuvers.reserve(segments.size());
    for (const ManeuverSamples& samples : segments) {
        Maneuver maneuver;
        maneuver.direction =
            (samples.samples.front().direction_sign > 0.0)
                ? Direction::FORWARD
                : Direction::BACKWARD;
        maneuver.points.reserve(samples.samples.size());
        for (const MeltSample& sample : samples.samples) {
            TrajectoryPoint point(sample.position.x(), sample.position.y(),
                                  sample.heading);
            point.setV(sample.direction_sign * sample.speed);
            point.setA(sample.direction_sign * sample.accel);
            point.setDelta(sample.steer);
            point.setDeltaDot(sample.steer_per_ell * sample.speed);
            maneuver.points.push_back(point);
        }
        maneuvers.push_back(std::move(maneuver));
    }
    result.path = ReconstructPath(maneuvers);
    result.trajectory = std::move(output);
    // 仅真实 cusp 交界入列：同向合并缝（剔除废段后产生）从未开窗，
    // 若全量入列会让下游交付门把默认零值条目误判为"停驻时长不足"
    result.dwell_windows.reserve(is_cusp.size());
    for (std::size_t s = 0; s < is_cusp.size(); ++s) {
        if (is_cusp[s]) {
            result.dwell_windows.push_back(windows[s]);
        }
    }
    return result;
}
}  // namespace apa_post_processor
