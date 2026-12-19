#include "minco_xy_delivery_retimer.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace apa_post_processor {
namespace {
// 停驻段判定的速率零阈值（与交付门 dwell_speed_epsilon 默认值同值）：窗口
// 内的 v≡0 由构造保证，阈值只用于识别
constexpr double kDwellSpeedEpsilon = 1e-9;
// 速度规划的速率下界 (m/s)：δ̇ 尖峰区可压到蠕行速度以下（停驻段已达 0）
constexpr double kSpeedFloor = 1e-3;
}  // namespace

MincoXyDeliveryRetimer::MincoXyDeliveryRetimer(const MincoXyConfig& config)
    : config_(config) {
    config_.validate();
}

const MincoXyConfig& MincoXyDeliveryRetimer::config() const {
    return config_;
}

std::vector<double> MincoXyDeliveryRetimer::AccumulateArc(
    const Trajectory& trajectory) {
    std::vector<double> arcs;
    arcs.reserve(trajectory.size());
    arcs.push_back(0.0);
    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        arcs.push_back(arcs.back() +
                       std::hypot(trajectory[i].x - trajectory[i - 1].x,
                                  trajectory[i].y - trajectory[i - 1].y));
    }
    return arcs;
}

bool MincoXyDeliveryRetimer::FindDwellRuns(
    const Trajectory& trajectory,
    const std::vector<MincoXyDwellWindow>& windows, double speed_epsilon,
    double min_duration, std::vector<DwellRun>* runs) {
    // 停驻段识别：连续 |v|≤ε 的点列，时长下限由窗口停驻时长给出
    // （与交付门的停驻段识别同一口径，两处必须同步）
    std::size_t index = 0;
    while (index < trajectory.size()) {
        if (std::abs(trajectory[index].getV()) > speed_epsilon) {
            ++index;
            continue;
        }
        const std::size_t begin = index;
        while (index < trajectory.size() &&
               std::abs(trajectory[index].getV()) <= speed_epsilon) {
            ++index;
        }
        if (trajectory[index - 1].getT() - trajectory[begin].getT() >=
            min_duration) {
            runs->push_back(DwellRun{begin, index});
        }
    }
    return runs->size() == windows.size();
}

bool MincoXyDeliveryRetimer::PlanStretchSpeeds(
    const Trajectory& trajectory, const std::vector<double>& arcs,
    const Stretch& stretch, double max_velocity, double max_accel,
    double max_decel, double max_steer_rate, std::vector<double>* speeds) {
    const std::size_t count = stretch.end - stretch.begin + 1;
    speeds->assign(count, 0.0);
    // 逐点上界：限速与 δ̇ 封顶（δ̇=(dδ/ds)·v_ℓ，按交付场的 δ̇ 场等比缩放，
    // 无需另行估计 dδ/ds）；锚点速率固定（与冻结区/蠕行端点的连续性）
    for (std::size_t k = 0; k < count; ++k) {
        const TrajectoryPoint& point = trajectory[stretch.begin + k];
        double cap = max_velocity;
        const double speed_abs = std::abs(point.getV());
        const double rate_abs = std::abs(point.getDeltaDot());
        if (rate_abs > max_steer_rate && speed_abs > kSpeedFloor) {
            cap = std::min(cap,
                           speed_abs * max_steer_rate / rate_abs);
        }
        (*speeds)[k] = std::max(kSpeedFloor, std::min(speed_abs, cap));
    }
    (*speeds)[0] = stretch.speed_begin;
    (*speeds)[count - 1] = stretch.speed_end;
    // 前向加速扫描：u_{k+1} ≤ √(u_k² + 2·a_max·Δs)
    for (std::size_t k = 1; k < count; ++k) {
        const double ds = arcs[stretch.begin + k] - arcs[stretch.begin + k - 1];
        if (!(ds > 0.0)) {
            return false;
        }
        (*speeds)[k] =
            std::min((*speeds)[k],
                     std::sqrt((*speeds)[k - 1] * (*speeds)[k - 1] +
                               2.0 * max_accel * ds));
    }
    // 后向减速扫描：u_k ≤ √(u_{k+1}² + 2·|a_decel|·Δs)
    for (std::size_t k = count - 1; k-- > 0;) {
        const double ds = arcs[stretch.begin + k + 1] - arcs[stretch.begin + k];
        if (!(ds > 0.0)) {
            return false;
        }
        (*speeds)[k] =
            std::min((*speeds)[k],
                     std::sqrt((*speeds)[k + 1] * (*speeds)[k + 1] +
                               2.0 * std::abs(max_decel) * ds));
    }
    return true;
}

MincoXyRetimerResult MincoXyDeliveryRetimer::retime(
    const Trajectory& delivered,
    const std::vector<MincoXyDwellWindow>& dwell_windows) const {
    MincoXyRetimerResult result;
    // 窗口元数据默认与输入逐位一致；触发窗口等比减速时在下方同步缩放
    result.dwell_windows = dwell_windows;
    if (delivered.empty()) {
        result.failure_detail = "输入轨迹为空，无法重定时";
        return result;
    }
    for (std::size_t i = 0; i < delivered.size(); ++i) {
        const TrajectoryPoint& point = delivered[i];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.theta) || !std::isfinite(point.getT()) ||
            !std::isfinite(point.getV()) || !std::isfinite(point.getA()) ||
            !std::isfinite(point.getDelta()) ||
            !std::isfinite(point.getDeltaDot())) {
            result.failure_detail = "输入轨迹含非有限状态量";
            return result;
        }
    }
    const std::vector<double> arcs = AccumulateArc(delivered);
    // 停驻段识别与窗口元数据按序配对（与交付门同一口径，两处必须同步）
    std::vector<DwellRun> runs;
    const double min_dwell = config_.shift_dwell_duration - 1e-6;
    if (!MincoXyDeliveryRetimer::FindDwellRuns(delivered, dwell_windows,
                                               kDwellSpeedEpsilon, min_dwell,
                                               &runs)) {
        result.failure_detail =
            "停驻段识别与窗口元数据不符（数量或时长对不上）";
        return result;
    }
    // 窗口缩放块：每个停驻窗口的"斜坡+停驻"完整跨度（弧长区间），重叠
    // 跨度合并为块（共中段不允许逐点二义的时间律）。块内 max|δ̇| 超限时
    // 整块等比减速 s=上限/max：v×s、a×s²、δ̇×s、块内时长 ÷s——斜坡剖面律
    // v²=2·a·d 与可括根条件 √(2·a·d)=v_边界 在该变换下自洽（元数据同步
    // 缩放，交付门复算口径不变），δ̇=(dδ/ds)·v_ℓ 随速率线性封顶
    std::vector<std::size_t> block_first;
    std::vector<std::size_t> block_last;
    std::vector<double> block_scale;
    std::vector<std::vector<std::size_t>> block_windows;
    std::vector<int> block_of(delivered.size(), -1);
    {
        std::vector<double> block_arc_begin;
        std::vector<double> block_arc_end;
        for (std::size_t w = 0; w < runs.size(); ++w) {
            const double span_begin =
                arcs[runs[w].begin] - dwell_windows[w].decel_arc - 1e-6;
            const double span_end =
                arcs[runs[w].end - 1] + dwell_windows[w].accel_arc + 1e-6;
            if (!block_windows.empty() &&
                span_begin <= block_arc_end.back()) {
                block_arc_end.back() = std::max(block_arc_end.back(),
                                                span_end);
                block_windows.back().push_back(w);
            } else {
                block_arc_begin.push_back(span_begin);
                block_arc_end.push_back(span_end);
                block_windows.push_back({w});
            }
        }
        for (std::size_t b = 0; b < block_windows.size(); ++b) {
            std::size_t first = 0;
            while (first < delivered.size() &&
                   arcs[first] < block_arc_begin[b]) {
                ++first;
            }
            if (first >= delivered.size()) {
                result.failure_detail = "窗口跨度未覆盖任何轨迹点";
                return result;
            }
            std::size_t last = first;
            while (last + 1 < delivered.size() &&
                   arcs[last + 1] <= block_arc_end[b]) {
                ++last;
            }
            double max_rate = 0.0;
            for (std::size_t i = first; i <= last; ++i) {
                max_rate = std::max(
                    max_rate, std::abs(delivered[i].getDeltaDot()));
                block_of[i] = static_cast<int>(b);
            }
            double scale = 1.0;
            if (max_rate > config_.max_steer_rate) {
                scale = config_.max_steer_rate / max_rate;
            }
            block_first.push_back(first);
            block_last.push_back(last);
            block_scale.push_back(scale);
        }
    }
    // 触发缩放的窗口：元数据同步等比缩放（未触发窗口逐位不变）
    for (std::size_t b = 0; b < block_windows.size(); ++b) {
        const double scale = block_scale[b];
        if (scale == 1.0) {
            continue;
        }
        for (const std::size_t w : block_windows[b]) {
            MincoXyDwellWindow& window = result.dwell_windows[w];
            const double window_duration = window.decel_duration +
                                           window.dwell_duration +
                                           window.accel_duration;
            window.decel_entry_speed *= scale;
            window.accel_exit_speed *= scale;
            window.decel_ramp_accel *= scale * scale;
            window.accel_ramp_accel *= scale * scale;
            window.decel_duration /= scale;
            window.dwell_duration /= scale;
            window.accel_duration /= scale;
            window.delta_time += window_duration * (1.0 / scale - 1.0);
        }
    }
    // 重定时主循环：按"缩放块/自由段"交替推进，offset 为累计时间平移
    Trajectory output;
    output.reserve(delivered.size());
    double offset = 0.0;
    std::size_t index = 0;
    while (index < delivered.size()) {
        if (block_of[index] >= 0) {
            const std::size_t b = static_cast<std::size_t>(block_of[index]);
            const double scale = block_scale[b];
            const double first_time_old = delivered[block_first[b]].getT();
            const double first_time_new = first_time_old + offset;
            for (std::size_t i = block_first[b]; i <= block_last[b]; ++i) {
                TrajectoryPoint point = delivered[i];
                if (scale == 1.0) {
                    // 未触发缩放的窗口逐位不变（仅随全局偏移平移时间戳）
                    point.setT(delivered[i].getT() + offset);
                } else {
                    point.setT(first_time_new +
                               (delivered[i].getT() - first_time_old) /
                                   scale);
                    point.setV(delivered[i].getV() * scale);
                    point.setA(delivered[i].getA() * scale * scale);
                    point.setDeltaDot(delivered[i].getDeltaDot() * scale);
                    ++result.slowed_points;
                }
                output.push_back(point);
            }
            offset = output.back().getT() - delivered[block_last[b]].getT();
            index = block_last[b] + 1;
            continue;
        }
        // 自由段的锚点闭区间：前一锚点（缩放块末点/轨迹首点）到后一锚点
        // （下一缩放块首点/轨迹末点）。后一锚点属于缩放块时其边界速率取
        // 缩放后的构造值（与块内时间律连续），该锚点由块分支写出
        const std::size_t begin_anchor = (index == 0) ? 0 : (index - 1);
        std::size_t run_end = index;
        while (run_end + 1 < delivered.size() && block_of[run_end + 1] < 0) {
            ++run_end;
        }
        const bool has_next_block = (run_end + 1 < delivered.size());
        const std::size_t end_anchor =
            has_next_block ? (run_end + 1) : run_end;
        // 端点锚定：轨迹首末点速率钉在蠕行边界（v̄），缩放块边界速率取
        // 缩放后的构造速率；自由段内部速率由速度规划给出。
        // 锚点速率同样受 δ̇ 封顶：轨迹首末点的 δ̇ 为多项式残留值，超限时
        // 其边界速率按上限等比压低（δ̇ 随速率缩放；首末点低于 v̄ 属蠕行
        // 减缓，交付门无蠕行下界检查）——缩放块边界的 δ̇ 已被块缩放
        // 封顶，无需再压
        const auto cap_by_steer_rate = [this](const TrajectoryPoint& point) {
            const double speed_abs = std::abs(point.getV());
            const double rate_abs = std::abs(point.getDeltaDot());
            if (rate_abs > config_.max_steer_rate &&
                speed_abs > kSpeedFloor) {
                return std::max(kSpeedFloor, speed_abs *
                                                 config_.max_steer_rate /
                                                 rate_abs);
            }
            return speed_abs;
        };
        Stretch stretch;
        stretch.begin = begin_anchor;
        stretch.end = end_anchor;
        stretch.speed_begin =
            output.empty() ? cap_by_steer_rate(delivered[begin_anchor])
                           : std::abs(output.back().getV());
        stretch.speed_end =
            has_next_block
                ? block_scale[static_cast<std::size_t>(
                      block_of[end_anchor])] *
                      std::abs(delivered[end_anchor].getV())
                : cap_by_steer_rate(delivered[end_anchor]);
        std::vector<double> speeds;
        if (!MincoXyDeliveryRetimer::PlanStretchSpeeds(
                delivered, arcs, stretch, config_.max_velocity,
                config_.max_accel, config_.max_decel, config_.max_steer_rate,
                &speeds)) {
            result.failure_detail = "速度规划失败：区间弧长非正（重复点）";
            return result;
        }
        // 首个被处理的自由段从零偏移起步：首点时间戳不动；首锚点 δ̇ 超限
        // 时速率与 δ̇ 按封顶比例等比压低（未超限逐位保留）
        if (output.empty()) {
            TrajectoryPoint first = delivered[0];
            const double speed_abs = std::abs(first.getV());
            if (speeds[0] < speed_abs && speed_abs > kSpeedFloor) {
                const double ratio = speeds[0] / speed_abs;
                const double sign = (first.getV() < 0.0) ? -1.0 : 1.0;
                first.setV(sign * speeds[0]);
                first.setDeltaDot(first.getDeltaDot() * ratio);
                ++result.slowed_points;
            }
            output.push_back(first);
        }
        // 两遍装配：先按规划速率累计时间轴，再按新时间律重算场
        // （a 用带符号速度差对时间的中心差分——逐对的隐含加速度被前/后向
        // 扫描按方向分离上限封顶，中心差分是它们的有界平均）
        const std::size_t count = speeds.size();
        std::vector<double> times(count);
        times[0] = output.back().getT();
        for (std::size_t k = 1; k < count; ++k) {
            const double ds =
                arcs[begin_anchor + k] - arcs[begin_anchor + k - 1];
            const double mean_speed =
                std::max(kSpeedFloor, 0.5 * (speeds[k - 1] + speeds[k]));
            times[k] = times[k - 1] + ds / mean_speed;
        }
        // 写出装配：末锚点属于下一缩放块时不写出（由块分支按缩放场写
        // 入）；轨迹末点锚点只更新时间戳，场保留构造值——但其 δ̇ 超限时
        // 按封顶比例压低速率与 δ̇（锚点速率已被同一上限预处理，此处只是
        // 写出与之一致的场）
        const std::size_t write_count = has_next_block ? count - 1 : count;
        for (std::size_t k = 1; k < write_count; ++k) {
            const std::size_t point_index = begin_anchor + k;
            const bool is_anchor = (point_index == end_anchor);
            TrajectoryPoint point = delivered[point_index];
            point.setT(times[k]);
            if (!is_anchor) {
                // 场重算：速率按规划值（符号沿用交付场的方向签名），
                // δ̇ 随速率等比缩放（δ̇=(dδ/ds)·v_ℓ，无需重估 dδ/ds），
                // 纵向加速度按带符号速度差对时间的中心差分重算
                const TrajectoryPoint& original = delivered[point_index];
                const double sign = (original.getV() < 0.0) ? -1.0 : 1.0;
                point.setV(sign * speeds[k]);
                if (speeds[k] < std::abs(original.getV())) {
                    ++result.slowed_points;
                }
                const double time_span = times[k + 1] - times[k - 1];
                if (time_span > 0.0) {
                    const double next_speed =
                        (k + 1 < count)
                            ? sign * speeds[k + 1]
                            : sign * speeds[k];
                    const double prev_speed = sign * speeds[k - 1];
                    point.setA((next_speed - prev_speed) / time_span);
                } else {
                    point.setA(0.0);
                }
                if (std::abs(original.getV()) > kSpeedFloor) {
                    point.setDeltaDot(original.getDeltaDot() *
                                      (speeds[k] /
                                       std::abs(original.getV())));
                } else {
                    point.setDeltaDot(0.0);
                }
            } else {
                // 轨迹末点锚点：δ̇ 未超限时场逐位保留；超限时按封顶比例
                // 压低速率与 δ̇（speeds[end] 已被 cap_by_steer_rate 预处理，
                // 未超限则 speeds[end]==|v| 不进入本分支）
                const TrajectoryPoint& original = delivered[point_index];
                const double speed_abs = std::abs(original.getV());
                if (speeds[k] < speed_abs && speed_abs > kSpeedFloor) {
                    const double ratio = speeds[k] / speed_abs;
                    const double sign = (original.getV() < 0.0) ? -1.0 : 1.0;
                    point.setV(sign * speeds[k]);
                    point.setDeltaDot(original.getDeltaDot() * ratio);
                    ++result.slowed_points;
                }
            }
            output.push_back(point);
        }
        // 该自由段引起的附加时延累进 offset（供后续缩放块平移）
        offset = times[count - 1] - delivered[end_anchor].getT();
        index = has_next_block ? end_anchor : (end_anchor + 1);
    }
    // 诊断量测
    for (std::size_t i = 0; i < delivered.size(); ++i) {
        result.max_speed_before =
            std::max(result.max_speed_before,
                     std::abs(delivered[i].getV()));
        result.max_steer_rate_before =
            std::max(result.max_steer_rate_before,
                     std::abs(delivered[i].getDeltaDot()));
        result.max_accel_abs_before =
            std::max(result.max_accel_abs_before,
                     std::abs(delivered[i].getA()));
    }
    for (std::size_t i = 0; i < output.size(); ++i) {
        result.max_speed_after =
            std::max(result.max_speed_after, std::abs(output[i].getV()));
        result.max_steer_rate_after =
            std::max(result.max_steer_rate_after,
                     std::abs(output[i].getDeltaDot()));
        result.max_accel_abs_after =
            std::max(result.max_accel_abs_after, std::abs(output[i].getA()));
    }
    result.added_time = output.back().getT() - delivered.back().getT();
    result.trajectory = std::move(output);
    result.success = true;
    return result;
}
}  // namespace apa_post_processor
