#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

#include "../../util/logger.h"
#include "ilqr_delivery.h"
#include "ilqr_post_stage.h"

namespace apa_post_processor {
namespace {
// 忽略厘米以下的收益，并扣除终点误差增量。
constexpr double MIN_LENGTH_GAIN = 0.01;

// 仅在额外预算和正权重都有效时构造候选，避免污染主求解。
bool CanRefine(const iLQRRefinementConfig& options) {
    const auto positive = [](double value) {
        return std::isfinite(value) && value > 0.0;
    };
    return options.max_outer_iterations > 0 &&
           options.max_inner_iterations > 0 &&
           positive(options.window_seconds) &&
           positive(options.weight_position) &&
           positive(options.weight_heading) && positive(options.jerk_scale) &&
           positive(options.steer_accel_scale) &&
           std::isfinite(options.margin_cells) && options.margin_cells >= 0.0 &&
           positive(options.safety_scale) && positive(options.comfort_scale) &&
           positive(options.terminal_mu) && positive(options.constraint_mu);
}

// 从已按车辆限值收紧的规划配置派生，沿用全部代价和收敛判据。
iLQRConfig RefinementSettings(iLQRConfig config, double resolution) {
    const auto& options = config.refinement;
    config.outer_max_outer_iterations = options.max_outer_iterations;
    config.stage_two_max_outer_iterations = options.max_outer_iterations;
    config.inner_max_iterations = options.max_inner_iterations;
    config.outer_first_round_mu = options.terminal_mu;
    config.outer_amplitude_mu_initial = options.constraint_mu;
    config.gating_mu_initial = options.constraint_mu;
    config.cost_weight_ref_base = options.weight_position;
    config.cost_weight_theta = options.weight_heading;
    config.cost_weight_jerk *= options.jerk_scale;
    config.cost_weight_steer_accel *= options.steer_accel_scale;
    // 用栅格尺寸补偿弦线切角带来的障碍接近，两个距离项全程有效。
    config.esdf_margin_safe += options.margin_cells * resolution;
    config.esdf_margin_comf = std::max(
        config.esdf_margin_comf, config.esdf_margin_safe + 0.1 * resolution);
    config.esdf_weight_safe *= options.safety_scale;
    config.esdf_weight_comf *= options.comfort_scale;
    return config;
}

// 只替换等时网格内部的位置参考，航向、两端、打靶点和物理初值保持原样。
// 窗口允许跨越换向点，缩短折返距离的驱动力来自局部弦线。
iLQRReference ChordReference(iLQRReference reference,
                             const iLQRAlignedVec<iLQRState>& states,
                             double seconds) {
    const std::size_t last = states.size() - 1;
    const auto radius = static_cast<std::size_t>(std::clamp(
        std::round(seconds / reference.dt), 1.0, static_cast<double>(last)));
    for (std::size_t i = 1; i < last; ++i) {
        const std::size_t left = i - std::min(i, radius);
        const std::size_t right = std::min(i + radius, last);
        const auto chord = ((right - i) * states[left].head<2>() +
                            (i - left) * states[right].head<2>()) /
                           static_cast<double>(right - left);
        reference.poses[i].x = chord[0];
        reference.poses[i].y = chord[1];
    }
    return reference;
}

// 两个不同量纲的平方积分分开比较，避免互相抵消。
// 已通过时间轴检查，按真实间隔对分段常值控制求积分。
Eigen::Vector2d ControlEffort(const Trajectory& trajectory) {
    Eigen::Vector2d energy = Eigen::Vector2d::Zero();
    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        const auto& previous = trajectory[i - 1];
        const auto& point = trajectory[i];
        const Eigen::Vector2d delta(
            point.getA() - previous.getA(),
            point.getDeltaDot() - previous.getDeltaDot());
        energy.array() +=
            delta.array().square() / (point.getT() - previous.getT());
    }
    return energy;
}

// 从统一交付检查中读取量测，缺失时禁止替换。
double GateValue(const iLQRPostStageDiagnostics& diagnostics,
                 const std::string& name) {
    for (const auto& gate : diagnostics.gate_checks) {
        if (gate.name == name) {
            return gate.measured;
        }
    }
    throw std::logic_error("iLQR refinement missing gate: " + name);
}

// 比较重定时后的实际输出，优先保证侵入深度、方向段数和总时长不增加。
bool ImprovesDelivery(const iLQRPostStageResult& base,
                      const Trajectory& candidate,
                      const iLQRPostStageDiagnostics& diagnostics) {
    const auto& original = base.trajectory;
    const double drift = GateValue(diagnostics, "terminal_position") -
                         GateValue(base.diagnostics, "terminal_position");
    return candidate.length() + MIN_LENGTH_GAIN + std::max(0.0, drift) <=
               original.length() &&
           candidate.back().getT() <= original.back().getT() &&
           candidate.countDirectionRuns() <= original.countDirectionRuns() &&
           GateValue(diagnostics, "collision") <=
               GateValue(base.diagnostics, "collision");
}
}  // namespace

// 仅在首遍已交付时调用。门控解保留原门控，阶段一解重新分析换向与驻留。
// 所有临时数据独立保存，拒绝候选不会改写首遍诊断。
void iLQRPostStage::tryRefinement(const iLQRReference& reference,
                                  const ApaILQRStageOneResult& first,
                                  const iLQRGatingPlanBuild* gating,
                                  const DeliveryContext& context,
                                  iLQRPostStageResult& result) const {
    if (!config_.dual_candidate_select) {
        return;
    }
    const auto& original = result.trajectory;
    const auto& start = original.front();
    const double direct =
        std::hypot(start.x - context.goal.x, start.y - context.goal.y);
    if (!CanRefine(config_.refinement) ||
        original.length() < direct + MIN_LENGTH_GAIN) {
        LOG_FMT_INFO("iLQR refinement: skipped (settings or straight path)");
        return;
    }
    try {
        const auto& states = gating ? result.stage_two->states : first.states;
        const auto& controls =
            gating ? result.stage_two->controls : first.controls;
        if (states.size() < 3 || states.size() != reference.poses.size() ||
            !(reference.dt > 0.0)) {
            LOG_FMT_INFO("iLQR refinement: skipped (grid)");
            return;
        }
        const auto settings =
            RefinementSettings(solver_->config(), context.map.getResolution());
        const auto target = ChordReference(reference, states,
                                           config_.refinement.window_seconds);
        const iLQREsdfConstraint obstacle(context.map, context.footprint,
                                          settings);
        const iLQRCostEvaluator cost(settings, &obstacle);
        ApaILQRSolver solver(settings, &solver_->dynamics(), &cost);
        iLQRPostStageDiagnostics diagnostics;
        diagnostics.input_maneuver_count =
            result.diagnostics.input_maneuver_count;
        diagnostics.degraded_reason = result.diagnostics.degraded_reason;
        std::optional<Trajectory> output;
        std::optional<ApaILQRStageTwoResult> second;
        if (gating) {
            // 复用门控拓扑和已解的原始变量，重新初始化新目标的乘子。
            second =
                solver.solveStageTwo(target, gating->plan, states, controls,
                                     settings.cost_weight_ref_base);
            if (second->report.status != ApaILQRStatus::CONVERGED) {
                LOG_FMT_INFO(
                    "iLQR refinement: rejected (stage two convergence)");
                return;
            }
            output = this->deliverCandidate(second->states, second->controls,
                                            reference.dt, gating->seams,
                                            context, diagnostics, true);
        } else {
            const auto solution =
                solver.solveStageOne(target, states, controls);
            if (solution.report.status != ApaILQRStatus::CONVERGED) {
                LOG_FMT_INFO(
                    "iLQR refinement: rejected (stage one convergence)");
                return;
            }
            const auto runs = this->analyzeSignRuns(solution.states);
            auto maneuvers = this->buildManeuvers(solution.states, runs);
            if (!this->pruneManeuvers(&maneuvers)) {
                LOG_FMT_INFO("iLQR refinement: rejected (pivot)");
                return;
            }
            const auto indices = this->collectKeptSeamIndices(runs, maneuvers);
            const auto seams = this->buildStageOneSeamPlans(
                solution.states, indices, reference.dt);
            output = this->deliverCandidate(solution.states, solution.controls,
                                            reference.dt, seams, context,
                                            diagnostics, true);
        }
        if (!output) {
            LOG_FMT_INFO("iLQR refinement: rejected (gate {})",
                         diagnostics.failed_check);
            return;
        }
        // 每项单独记录拒绝原因，便于区分求解失败和可行但不占优的候选。
        const char* reason = nullptr;
        if (!ImprovesDelivery(result, *output, diagnostics)) {
            reason = "quality";
        } else if (!PreservesClearance(original, *output, vehicle_params_,
                                       context.map, context.footprint)) {
            reason = "clearance";
        } else if (!(ControlEffort(*output).array() <=
                     ControlEffort(original).array())
                        .all()) {
            reason = "control effort";
        }
        LOG_FMT_INFO(
            "iLQR refinement: {} level={} length={:.5f}->{:.5f} "
            "duration={:.5f}->{:.5f} runs={}->{} reason={}",
            reason ? "rejected" : "accepted", gating ? 2 : 1, original.length(),
            output->length(), original.back().getT(), output->back().getT(),
            original.countDirectionRuns(), output->countDirectionRuns(),
            reason ? reason : "improved");
        if (!reason) {
            result.trajectory = std::move(*output);
            result.diagnostics = std::move(diagnostics);
            if (second) {
                result.stage_two = std::move(second);
            }
        }
    } catch (const std::exception& error) {
        LOG_FMT_WARN("iLQR refinement: retained first pass ({})", error.what());
    }
}
}  // namespace apa_post_processor
