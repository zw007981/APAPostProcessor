#include "post_processor.h"
#include "MINCO_XY/spatial/spatial_route_config.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "../preprocessing/preprocessing_pipeline.h"
#include "../util/topology_cleaner.h"
#include "MINCO_THETA_S/minco_theta_s_esdf_penalty.h"
#include "MINCO_THETA_S/minco_theta_s_maneuver_melter.h"
#include "MINCO_THETA_S/minco_theta_s_maneuver_segmenter.h"
#include "MINCO_THETA_S/minco_theta_s_preprocessor.h"
#include "MINCO_THETA_S/minco_theta_s_solver.h"
#include "MINCO_THETA_S/minco_theta_s_steer_padding.h"
#include "MINCO_THETA_S/minco_theta_s_trace.h"
#include "MINCO_THETA_S/minco_theta_s_trajectory_sampler.h"
#include "MINCO_THETA_S/theta_quadrature.h"
#include "MINCO_THETA_S/theta_route.h"
#include "MINCO_XY/minco_xy_cusp_reshaper.h"
#include "MINCO_XY/minco_xy_delivery_gate.h"
#include "MINCO_XY/minco_xy_delivery_retimer.h"
#include "MINCO_XY/minco_xy_maneuver_melter.h"
#include "MINCO_XY/minco_xy_maneuver_segmenter.h"
#include "MINCO_XY/minco_xy_solver.h"
#include "iLQR/ilqr_solver.h"
#include "NMPC/vehicle_circle_geometry.h"
#include "collision_check.h"

namespace apa_post_processor {
namespace {
// NMPC与MINCO_THETA_S共用的最大碰撞侵入深度，单位m。
constexpr double kMaxAcceptableCollisionDepth = 0.02;
// 保持时间域基线的空退火表，仅执行配置给定的最终阶段。
constexpr std::array<double, 0> ANNEAL_EPSILON_LADDER{};

// 复用上一级的换挡点、时长和内点，保留原方向和边界。
MincoXySegmentResult RebuildEstimateFromResult(
    const MincoXySolverResult& result, const MincoXySegmentResult& base) {
    MincoXySegmentResult rebuilt = base;
    if (!result.gear_points.empty()) {
        rebuilt.gear_points = result.gear_points;
    }
    for (std::size_t i = 0;
         i < rebuilt.maneuvers.size() && i < result.durations.size(); ++i) {
        rebuilt.maneuvers[i].duration = result.durations[i];
        if (i < result.waypoints.size()) {
            rebuilt.maneuvers[i].waypoints = result.waypoints[i];
        }
    }
    return rebuilt;
}

// 从 NMPCConfig 构造 PreprocessingPipelineConfig（过渡期辅助函数）
PreprocessingPipelineConfig BuildPipelineConfig(const NMPCConfig& nmpc_config) {
    PreprocessingPipelineConfig cfg;
    cfg.bspline = nmpc_config.bspline;
    cfg.speed = nmpc_config.speed;
    cfg.diff_flat = nmpc_config.diff_flat;
    cfg.resampler = nmpc_config.resampler;
    cfg.corridor = nmpc_config.corridor;
    cfg.use_static_corridor = nmpc_config.use_static_corridor;
    cfg.collision_safety_margin = nmpc_config.collision_safety_margin;
    cfg.enable_debug_output = nmpc_config.enable_debug_output;
    return cfg;
}

// 按段序复制全部轨迹点，保留各点已有的时间戳和运动学量。
Trajectory FlattenManeuvers(const std::vector<Maneuver>& maneuvers) {
    std::size_t total_points = 0;
    for (const auto& maneuver : maneuvers) {
        total_points += maneuver.points.size();
    }
    Trajectory trajectory;
    trajectory.reserve(total_points);
    for (const auto& maneuver : maneuvers) {
        for (const auto& pt : maneuver.points) {
            trajectory.push_back(pt);
        }
    }
    return trajectory;
}

// 按弧长比例插值，航向走最短角差，曲率由finalize重算。
TrajectoryPoint InterpolatePoint(const TrajectoryPoint& a,
                                 const TrajectoryPoint& b, double t) {
    TrajectoryPoint p(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y),
                      a.theta + t * NormalizeAngle(b.theta - a.theta));
    if (a.hasV() && b.hasV()) {
        p.setV(a.getV() + t * (b.getV() - a.getV()));
    }
    if (a.hasA() && b.hasA()) {
        p.setA(a.getA() + t * (b.getA() - a.getA()));
    }
    if (a.hasDelta() && b.hasDelta()) {
        p.setDelta(a.getDelta() + t * (b.getDelta() - a.getDelta()));
    }
    if (a.hasDeltaDot() && b.hasDeltaDot()) {
        p.setDeltaDot(a.getDeltaDot() + t * (b.getDeltaDot() - a.getDeltaDot()));
    }
    if (a.hasT() && b.hasT()) {
        p.setT(a.getT() + t * (b.getT() - a.getT()));
    }
    return p;
}

// 按DELTA_DIST重采样，保留段端点，消除等时采样的点距差异。
void ResampleToUniformSpacing(std::vector<Maneuver>* maneuvers) {
    if (maneuvers == nullptr) {
        return;
    }
    const auto trace = theta_trace::Active();
    if (trace) {
        trace->get().interpolation.reserve(maneuvers->size());
    }
    for (auto& m : *maneuvers) {
        if (trace) {
            // 直接保留弦与权重，避免从相同位置或时间反猜父点。
            auto& links = trace->get().interpolation.emplace_back();
            links.reserve(m.points.size());
        }
        auto& pts = m.points;
        if (pts.size() < 3) {
            continue;
        }
        std::vector<TrajectoryPoint> out;
        out.reserve(pts.size());
        out.push_back(pts.front());
        // carry与next_s均以段首为弧长原点。
        double carry = 0.0;
        double next_s = DELTA_DIST;
        for (std::size_t i = 1; i < pts.size(); ++i) {
            const auto& prev = pts[i - 1];
            const auto& cur = pts[i];
            const double seg_len =
                std::hypot(cur.x - prev.x, cur.y - prev.y);
            if (seg_len < 1e-12) {
                // 重合点不增加弧长。
                continue;
            }
            const double seg_end = carry + seg_len;
            // 沿当前弦按 DELTA_DIST 步长发射插值点
            while (next_s <= seg_end + 1e-9) {
                const double t =
                    std::clamp((next_s - carry) / seg_len, 0.0, 1.0);
                out.push_back(InterpolatePoint(prev, cur, t));
                if (trace) {
                    trace->get().interpolation.back().emplace_back(i - 1, t);
                }
                next_s += DELTA_DIST;
            }
            carry = seg_end;
        }
        // 段末锚点总是保留（换挡/终点锚点）
        if (std::hypot(pts.back().x - out.back().x,
                       pts.back().y - out.back().y) > 1e-9) {
            out.push_back(pts.back());
        }
        pts = std::move(out);
    }
}

// 仅覆盖显式提供的键，缺失时保留原值。
template <typename T>
void LoadJsonFieldIfPresent(const nlohmann::json& section, const char* key,
                            T* out) {
    if (section.contains(key)) {
        *out = section[key].get<T>();
    }
}

// 缺少配置节时返回空对象，避免覆盖已有参数。
const nlohmann::json& JsonSectionOrEmpty(const nlohmann::json& details,
                                         const char* name) {
    static const nlohmann::json kEmpty = nlohmann::json::object();
    const auto it = details.find(name);
    if (it == details.end()) {
        return kEmpty;
    }
    return *it;
}
}
PostProcessor::PostProcessor(const VehicleParams& vehicle_params,
                             const VehicleFootprintModel& footprint_model,
                             const ESDFMap& esdf_map)
    : vehicle_params_(vehicle_params),
      footprint_model_(footprint_model),
      esdf_map_(esdf_map) {}

PostProcessorResult PostProcessor::optimize(
    const Path& init_path, const NMPCConfig& nmpc_config,
    const AdaptiveRetryConfig& retry_config) const {
    (void)retry_config;
    auto attempt = runSingleAttempt(init_path, nmpc_config);
    PostProcessorResult result;
    result.optimized_path = std::move(attempt.optimized_path);
    result.success = !result.optimized_path.empty();
    result.used_retry = false;
    result.message = attempt.message;
    result.total_time_ms = attempt.time_ms;
    // 先填充输出轨迹再统计（final_maneuvers 依赖轨迹内容）
    result.algorithm = "nmpc";
    result.optimized_trajectory = std::move(attempt.nmpc_traj);
    // 按统一口径填充加宽窗几何曲率和运动学曲率。
    if (!result.optimized_trajectory.empty()) {
        result.optimized_trajectory.finalizeKappa(vehicle_params_.wheelbase);
    }
    result.output_level = result.success ? OutputLevel::kFullSuccess
                                         : OutputLevel::kFallback;
    if (!attempt.preprocessed_traj.empty()) {
        result.intermediate_traces.emplace_back(
            "preprocessed", std::move(attempt.preprocessed_traj));
    }
    // 物理方向段数（v 变号）为默认口径；轨迹缺失（回退预处理路径）时
    // 回退为 Path 机动段标签数
    result.final_maneuvers =
        result.optimized_trajectory.empty()
            ? static_cast<int>(result.optimized_path.numManeuvers())
            : result.optimized_trajectory.countDirectionRuns();
    result.final_length = result.optimized_path.length();
    return result;
}

PostProcessor::AttemptResult PostProcessor::runSingleAttempt(
    const Path& init_path, const NMPCConfig& nmpc_config) const {
    AttemptResult result;
    const auto t_start = std::chrono::steady_clock::now();

    // 单次全链路求解：预处理 → OCP → NMPC → 碰撞检查 → 拓扑清洗
    const auto pipeline_config = BuildPipelineConfig(nmpc_config);
    auto solveFullPipeline = [&](const Path& input_path,
                                 Trajectory* preprocessed_out = nullptr,
                                 Trajectory* nmpc_out = nullptr) -> Path {
        try {
            const PreprocessingPipeline pipeline(
                pipeline_config, vehicle_params_, footprint_model_, esdf_map_);
            const auto pipe_result = pipeline.run(input_path);
            if (!pipe_result.success) {
                return Path{};
            }
            // 填充预处理轨迹点（带时间戳）
            if (preprocessed_out) {
                preprocessed_out->clear();
                preprocessed_out->reserve(pipe_result.z_ref.size());
                double t = 0.0;
                for (std::size_t i = 0; i < pipe_result.z_ref.size(); ++i) {
                    TrajectoryPoint tp = pipe_result.z_ref[i];
                    if (i > 0 && i - 1 < pipe_result.delta_t.size()) {
                        t += pipe_result.delta_t[i - 1];
                    }
                    tp.setT(t);
                    preprocessed_out->push_back(tp);
                }
            }
            const PreprocessingToOcpConverter converter(
                vehicle_params_, nmpc_config.path_to_ocp_config);
            const auto conv = converter.convert(input_path, pipe_result);
            auto local_nmpc_config = nmpc_config;
            local_nmpc_config.static_corridor_C = conv.static_corridor_C;
            local_nmpc_config.static_corridor_d = conv.static_corridor_d;
            const NmpcSolver nmpc_solver(vehicle_params_, footprint_model_,
                                         local_nmpc_config);
            const auto nmpc_result =
                nmpc_solver.optimize(conv.ocp, conv.init_guess, esdf_map_);
            // 填充 NMPC 轨迹点（带时间戳，与预处理共用时间网格）。
            if (nmpc_out && !nmpc_result.trajectory.x.empty()) {
                nmpc_out->clear();
                const std::size_t total_states =
                    nmpc_result.trajectory.x.size();
                nmpc_out->reserve(total_states);
                int global_k = 0;
                int global_u = 0;
                double t = 0.0;
                for (std::size_t seg_idx = 0;
                     seg_idx < nmpc_result.segment_steps.size(); ++seg_idx) {
                    const int step_num = nmpc_result.segment_steps[seg_idx];
                    for (int i = 0; i <= step_num; ++i) {
                        const auto& state =
                            nmpc_result.trajectory
                                .x[static_cast<std::size_t>(global_k + i)];
                        TrajectoryPoint tp(state(0), state(1), state(2));
                        tp.setV(state(3));
                        tp.setDelta(state(4));
                        // 七维模型从各点状态读取加速度和转角速率。
                        // 五维模型从控制序列读取，末点无对应控制。
                        if (state.size() >= 7) {
                            tp.setA(state(5));
                            tp.setDeltaDot(state(6));
                        } else if (i < step_num) {
                            const auto& control =
                                nmpc_result.trajectory
                                    .u[static_cast<std::size_t>(global_u + i)];
                            tp.setA(control(0));
                            tp.setDeltaDot(control(1));
                        }
                        if (i > 0) {
                            // 从 pipe_result.delta_t 取时间步长
                            const std::size_t dt_idx =
                                static_cast<std::size_t>(global_k + i - 1);
                            if (dt_idx < pipe_result.delta_t.size()) {
                                t += pipe_result.delta_t[dt_idx];
                            }
                        }
                        tp.setT(t);
                        nmpc_out->push_back(tp);
                    }
                    global_k += step_num;
                    global_u += step_num;
                }
            }
            if (nmpc_result.trajectory.x.empty()) {
                // NMPC 失败但预处理成功 → 回退到预处理轨迹
                Path fallback;
                for (const auto& z : pipe_result.z_ref) {
                    fallback.addPoint(z);
                }
                fallback.finalize();
                result.message =
                    "NMPC solve failed, falling back to preprocessing";
                result.nmpc_had_output = false;
                return fallback;
            }
            // 碰撞安全检查
            double max_collision = 0.0;
            const double R = footprint_model_.getOuterRadius();
            for (const auto& x : nmpc_result.trajectory.x) {
                const double c = std::cos(x(2)), s = std::sin(x(2));
                for (const auto& local :
                     vehicle_circle_geometry::ExtractLocalCircleCenters(
                         footprint_model_, CircleType::OUTER)) {
                    const double wx = x(0) + local.x() * c - local.y() * s;
                    const double wy = x(1) + local.x() * s + local.y() * c;
                    const double d = esdf_map_.getDist(wx, wy);
                    max_collision = std::max(max_collision, R - d);
                }
            }
            if (max_collision > kMaxAcceptableCollisionDepth) {
                LOG_FMT_WARN(
                    "NMPC collision depth {:.4f}m exceeds threshold, "
                    "falling back",
                    max_collision);
                // 碰撞超标 → 回退到预处理轨迹
                Path fallback;
                for (const auto& z : pipe_result.z_ref) {
                    fallback.addPoint(z);
                }
                fallback.finalize();
                result.message = "NMPC collision depth " +
                                 std::to_string(max_collision) +
                                 "m, falling back to preprocessing";
                result.nmpc_had_output = false;
                return fallback;
            }
            // ToPath + 拓扑清洗
            Path optimized = NmpcSolver::ToPath(nmpc_result);
            const std::size_t before = optimized.numManeuvers();
            auto& maneuvers = optimized.getManeuvers();
            TopologyCleanupConfig cleanup_config;
            ClassifyAndResetManeuvers(maneuvers, cleanup_config);
            int pivot_count = 0;
            for (const auto& m : maneuvers) {
                if (m.direction == Direction::PIVOT) {
                    ++pivot_count;
                }
            }
            optimized = ReconstructPath(maneuvers);
            const double diag_collision = ComputeMaxCollisionDepth(
                optimized, esdf_map_, footprint_model_);
            LOG_FMT_INFO(
                "Topology Cleanup: maneuvers {}→{}, PIVOT={}, "
                "collision_depth={:.4f}m",
                before, optimized.numManeuvers(), pivot_count, diag_collision);
            // 记录 NMPC 收敛状态到 message（供外层使用）
            result.nmpc_converged = nmpc_result.converged;
            result.nmpc_had_output = true;
            result.message = nmpc_result.converged
                                 ? "NMPC converged"
                                 : "NMPC did not fully converge, using last "
                                   "iterate";
            return optimized;
        } catch (const std::exception& e) {
            LOG_FMT_WARN("solveFullPipeline exception: {}", e.what());
            return Path{};
        }
    };

    try {
        Path best_path = solveFullPipeline(init_path, &result.preprocessed_traj,
                                           &result.nmpc_traj);
        if (best_path.empty()) {
            result.message = "Initial NMPC solve failed";
            const auto t_end = std::chrono::steady_clock::now();
            result.time_ms =
                std::chrono::duration<double, std::milli>(t_end - t_start)
                    .count();
            return result;
        }
        result.optimized_path = std::move(best_path);
        result.nmpc_had_output = true;
    } catch (const std::exception& e) {
        result.message = std::string("Attempt failed: ") + e.what();
        result.nmpc_had_output = false;
    }

    const auto t_end = std::chrono::steady_clock::now();
    result.time_ms =
        std::chrono::duration<double, std::milli>(t_end - t_start).count();
    return result;
}

NMPCConfig PostProcessor::applyRetryConfig(
    const NMPCConfig& base_config, const AdaptiveRetryConfig& retry_config,
    int retry_idx) {
    auto config = base_config;
    const std::size_t idx = static_cast<std::size_t>(retry_idx);
    const double dense_mult =
        idx < retry_config.dense_step_dist_multipliers.size()
            ? retry_config.dense_step_dist_multipliers[idx]
            : retry_config.dense_step_dist_multipliers.back();
    const double nominal_mult =
        idx < retry_config.nominal_step_s_multipliers.size()
            ? retry_config.nominal_step_s_multipliers[idx]
            : retry_config.nominal_step_s_multipliers.back();
    const bool use_corridor =
        idx < retry_config.use_static_corridor_flags.size()
            ? retry_config.use_static_corridor_flags[idx]
            : retry_config.use_static_corridor_flags.back();
    if (std::isfinite(dense_mult) && dense_mult > 0.0) {
        config.bspline.dense_step_dist *= dense_mult;
    }
    if (std::isfinite(nominal_mult) && nominal_mult > 0.0) {
        config.resampler.nominal_step_s *= nominal_mult;
    }
    config.use_static_corridor = use_corridor;
    return config;
}

void LoadiLQRConfigOverrides(const nlohmann::json& details, iLQRConfig* config) {
    if (config == nullptr) {
        throw std::invalid_argument(
            "LoadiLQRConfigOverrides received null config!!!");
    }
    // 状态幅值上限统一取自reference节。
    // 加载后同步到代价和后处理的对应字段。
    const auto& reference = JsonSectionOrEmpty(details, "reference");
    LoadJsonFieldIfPresent(reference, "sample_dist",
                           &config->reference_sample_dist);
    LoadJsonFieldIfPresent(reference, "dt", &config->reference_dt);
    LoadJsonFieldIfPresent(reference, "shooting_interval",
                           &config->reference_shooting_interval);
    LoadJsonFieldIfPresent(reference, "v_max", &config->reference_v_max);
    LoadJsonFieldIfPresent(reference, "a_max", &config->reference_a_max);
    LoadJsonFieldIfPresent(reference, "delta_max",
                           &config->reference_delta_max);
    LoadJsonFieldIfPresent(reference, "omega_max",
                           &config->reference_omega_max);
    // 求解编排节（阶段二门控调度参数）
    const auto& solver = JsonSectionOrEmpty(details, "solver");
    LoadJsonFieldIfPresent(solver, "stage_two_max_outer_iterations",
                           &config->stage_two_max_outer_iterations);
    LoadJsonFieldIfPresent(solver, "gating_mu_initial",
                           &config->gating_mu_initial);
    LoadJsonFieldIfPresent(solver, "gating_mu_max",
                           &config->gating_mu_max);
    LoadJsonFieldIfPresent(solver, "gating_tol", &config->gating_tol);
    // 内层 MS-iLQR 节：steer_accel_max 是 eta_max 的唯一权威来源
    const auto& inner = JsonSectionOrEmpty(solver, "inner");
    LoadJsonFieldIfPresent(inner, "jerk_max", &config->inner_jerk_max);
    LoadJsonFieldIfPresent(inner, "steer_accel_max",
                           &config->inner_steer_accel_max);
    LoadJsonFieldIfPresent(inner, "max_iterations",
                           &config->inner_max_iterations);
    LoadJsonFieldIfPresent(inner, "cost_change_tol",
                           &config->inner_cost_change_tol);
    LoadJsonFieldIfPresent(inner, "gradient_tol",
                           &config->inner_gradient_tol);
    LoadJsonFieldIfPresent(inner, "convergence_defect_tol",
                           &config->inner_convergence_defect_tol);
    LoadJsonFieldIfPresent(inner, "reg_initial",
                           &config->inner_reg_initial);
    LoadJsonFieldIfPresent(inner, "reg_min", &config->inner_reg_min);
    LoadJsonFieldIfPresent(inner, "reg_max", &config->inner_reg_max);
    LoadJsonFieldIfPresent(inner, "reg_increase",
                           &config->inner_reg_increase);
    LoadJsonFieldIfPresent(inner, "reg_decrease",
                           &config->inner_reg_decrease);
    LoadJsonFieldIfPresent(inner, "armijo_gamma",
                           &config->inner_armijo_gamma);
    LoadJsonFieldIfPresent(inner, "backtrack_beta",
                           &config->inner_backtrack_beta);
    LoadJsonFieldIfPresent(inner, "max_backtracks",
                           &config->inner_max_backtracks);
    LoadJsonFieldIfPresent(inner, "merit_mu0", &config->inner_merit_mu0);
    LoadJsonFieldIfPresent(inner, "merit_mu_max",
                           &config->inner_merit_mu_max);
    LoadJsonFieldIfPresent(inner, "merit_mu_al_ratio",
                           &config->inner_merit_mu_al_ratio);
    LoadJsonFieldIfPresent(inner, "domain_guard_margin",
                           &config->inner_domain_guard_margin);
    LoadJsonFieldIfPresent(inner, "use_virtual_control",
                           &config->inner_use_virtual_control);
    LoadJsonFieldIfPresent(inner, "virtual_control_weight",
                           &config->inner_virtual_control_weight);
    LoadJsonFieldIfPresent(inner, "virtual_control_retention",
                           &config->inner_virtual_control_retention);
    LoadJsonFieldIfPresent(inner, "defect_damping_scale",
                           &config->inner_defect_damping_scale);
    LoadJsonFieldIfPresent(inner, "gain_reuse_consecutive_limit",
                           &config->inner_gain_reuse_consecutive_limit);
    LoadJsonFieldIfPresent(inner, "gain_reuse_reject_limit",
                           &config->inner_gain_reuse_reject_limit);
    // 外层 AL 节
    const auto& outer = JsonSectionOrEmpty(solver, "outer");
    LoadJsonFieldIfPresent(outer, "max_outer_iterations",
                           &config->outer_max_outer_iterations);
    LoadJsonFieldIfPresent(outer, "terminal_position_tol",
                           &config->outer_terminal_position_tol);
    LoadJsonFieldIfPresent(outer, "terminal_heading_tol_deg",
                           &config->outer_terminal_heading_tol_deg);
    LoadJsonFieldIfPresent(outer, "inequality_tol",
                           &config->outer_inequality_tol);
    LoadJsonFieldIfPresent(outer, "defect_tol",
                           &config->outer_defect_tol);
    LoadJsonFieldIfPresent(outer, "mu_min", &config->outer_mu_min);
    LoadJsonFieldIfPresent(outer, "mu_max", &config->outer_mu_max);
    LoadJsonFieldIfPresent(outer, "first_round_mu",
                           &config->outer_first_round_mu);
    LoadJsonFieldIfPresent(outer, "amplitude_mu_initial",
                           &config->outer_amplitude_mu_initial);
    LoadJsonFieldIfPresent(outer, "epsilon_mu",
                           &config->outer_epsilon_mu);
    LoadJsonFieldIfPresent(outer, "mu_gate_kappa",
                           &config->outer_mu_gate_kappa);
    LoadJsonFieldIfPresent(outer, "mu_growth_factor",
                           &config->outer_mu_growth_factor);
    LoadJsonFieldIfPresent(outer, "anneal_gamma",
                           &config->outer_anneal_gamma);
    LoadJsonFieldIfPresent(
        outer, "amplitude_mu_per_element_stage_two",
        &config->outer_amplitude_mu_per_element_stage_two);
    LoadJsonFieldIfPresent(outer, "esdf_scale_growth",
                           &config->outer_esdf_scale_growth);
    LoadJsonFieldIfPresent(outer, "esdf_scale_max",
                           &config->outer_esdf_scale_max);
    // 代价节：不接收幅值边界键（由 reference 节统一供给）
    const auto& cost = JsonSectionOrEmpty(solver, "cost");
    LoadJsonFieldIfPresent(cost, "weight_jerk",
                           &config->cost_weight_jerk);
    LoadJsonFieldIfPresent(cost, "weight_steer_accel",
                           &config->cost_weight_steer_accel);
    LoadJsonFieldIfPresent(cost, "weight_ref_base",
                           &config->cost_weight_ref_base);
    LoadJsonFieldIfPresent(cost, "weight_theta",
                           &config->cost_weight_theta);
    // ESDF 双 margin 惩罚节
    const auto& esdf = JsonSectionOrEmpty(details, "esdf");
    LoadJsonFieldIfPresent(esdf, "margin_safe", &config->esdf_margin_safe);
    LoadJsonFieldIfPresent(esdf, "margin_comf", &config->esdf_margin_comf);
    LoadJsonFieldIfPresent(esdf, "weight_safe", &config->esdf_weight_safe);
    LoadJsonFieldIfPresent(esdf, "weight_comf", &config->esdf_weight_comf);
    LoadJsonFieldIfPresent(esdf, "stride", &config->esdf_stride);
    LoadJsonFieldIfPresent(esdf, "active_circle_skip",
                           &config->esdf_active_circle_skip);
    LoadJsonFieldIfPresent(esdf, "skip_margin", &config->esdf_skip_margin);
    // 转角速率等上限由reference和inner节提供。
    // 此节不映射嵌套的cleanup和validation配置。
    const auto& post_stage = JsonSectionOrEmpty(details, "post_stage");
    LoadJsonFieldIfPresent(post_stage, "adaptive_clock",
                           &config->post_adaptive_clock);
    LoadJsonFieldIfPresent(post_stage, "epsilon_v",
                           &config->post_epsilon_v);
    LoadJsonFieldIfPresent(post_stage, "v_dwell", &config->post_v_dwell);
    LoadJsonFieldIfPresent(post_stage, "shift_delay",
                           &config->post_shift_delay);
    LoadJsonFieldIfPresent(post_stage, "kappa_pad",
                           &config->post_kappa_pad);
    LoadJsonFieldIfPresent(post_stage, "seam_speed_tol",
                           &config->post_seam_speed_tol);
    LoadJsonFieldIfPresent(post_stage, "dwell_omega_tol",
                           &config->post_dwell_omega_tol);
    LoadJsonFieldIfPresent(post_stage, "amplitude_check_tol",
                           &config->post_amplitude_check_tol);
    LoadJsonFieldIfPresent(post_stage, "amplitude_check_rel_tol",
                           &config->post_amplitude_check_rel_tol);
    LoadJsonFieldIfPresent(post_stage, "control_overshoot_tol",
                           &config->post_control_overshoot_tol);
    LoadJsonFieldIfPresent(post_stage, "stage_two_min_tracking_weight",
                           &config->post_stage_two_min_tracking_weight);
    LoadJsonFieldIfPresent(
        post_stage, "skip_stage_two_when_weight_exhausted",
        &config->post_skip_stage_two_when_weight_exhausted);
    // Reeds-Shepp 换挡点短接节（参考构建前的同伦类重选，默认关闭；
    // 编排为 maneuver 边界节点的动态规划全局择优）
    const auto& rs_shortcut = JsonSectionOrEmpty(details, "rs_shortcut");
    LoadJsonFieldIfPresent(rs_shortcut, "cap_ratio",
                           &config->rs_cap_ratio);
    LoadJsonFieldIfPresent(rs_shortcut, "collision_margin",
                           &config->rs_collision_margin);
    LoadJsonFieldIfPresent(rs_shortcut, "max_length_growth",
                           &config->rs_max_length_growth);
    LoadJsonFieldIfPresent(rs_shortcut, "sample_dist",
                           &config->rs_sample_dist);
    LoadJsonFieldIfPresent(rs_shortcut, "segment_fixed_cost",
                           &config->rs_segment_fixed_cost);
    LoadJsonFieldIfPresent(rs_shortcut, "short_segment_weight",
                           &config->rs_short_segment_weight);
    LoadJsonFieldIfPresent(rs_shortcut, "short_segment_length",
                           &config->rs_short_segment_length);
    LoadJsonFieldIfPresent(rs_shortcut, "rs_timing_csv",
                           &config->rs_timing_csv);
    LoadJsonFieldIfPresent(rs_shortcut, "rs_timing_tag",
                           &config->rs_timing_tag);
    // 关闭时保持主求解配置，精修仅使用自己的预算和跟踪参数。
    LoadJsonFieldIfPresent(details, "dual_candidate_select",
                           &config->dual_candidate_select);
    const auto& refinement = JsonSectionOrEmpty(details, "refinement");
    LoadJsonFieldIfPresent(refinement, "window_seconds",
                           &config->refinement.window_seconds);
    LoadJsonFieldIfPresent(refinement, "weight_position",
                           &config->refinement.weight_position);
    LoadJsonFieldIfPresent(refinement, "weight_heading",
                           &config->refinement.weight_heading);
    LoadJsonFieldIfPresent(refinement, "jerk_scale",
                           &config->refinement.jerk_scale);
    LoadJsonFieldIfPresent(refinement, "steer_accel_scale",
                           &config->refinement.steer_accel_scale);
    LoadJsonFieldIfPresent(refinement, "margin_cells",
                           &config->refinement.margin_cells);
    LoadJsonFieldIfPresent(refinement, "safety_scale",
                           &config->refinement.safety_scale);
    LoadJsonFieldIfPresent(refinement, "comfort_scale",
                           &config->refinement.comfort_scale);
    LoadJsonFieldIfPresent(refinement, "terminal_mu",
                           &config->refinement.terminal_mu);
    LoadJsonFieldIfPresent(refinement, "constraint_mu",
                           &config->refinement.constraint_mu);
    LoadJsonFieldIfPresent(refinement, "max_outer_iterations",
                           &config->refinement.max_outer_iterations);
    LoadJsonFieldIfPresent(refinement, "max_inner_iterations",
                           &config->refinement.max_inner_iterations);
    // 幅值边界由权威来源同步进全部消费方（JSON 层单一来源的最终兑现）
    config->synchronizeAmplitudeBounds();
}

// 仅覆盖MINCO_THETA_S配置中显式提供的字段。
void LoadMincoThetaSConfigOverrides(const nlohmann::json& details,
                              MincoThetaSConfig* config) {
    if (config == nullptr) {
        throw std::invalid_argument(
            "LoadMincoThetaSConfigOverrides received null config!!!");
    }
    if (details.contains("delivery")) {
        theta_route::LoadOptions(details.at("delivery"), config->delivery);
    }
    // ESDF 双重安全惩罚节（与 MincoThetaSConfig 扁平字段同名）
    const auto& esdf = JsonSectionOrEmpty(details, "esdf");
    LoadJsonFieldIfPresent(esdf, "margin_safe", &config->margin_safe);
    LoadJsonFieldIfPresent(esdf, "margin_comf", &config->margin_comf);
    LoadJsonFieldIfPresent(esdf, "weight_safe", &config->weight_safe);
    LoadJsonFieldIfPresent(esdf, "weight_comf", &config->weight_comf);
}

// 仅覆盖时间域MINCO_XY配置中显式提供的字段。
void LoadMincoXyConfigOverrides(const nlohmann::json& details,
                                MincoXyConfig* config) {
    if (config == nullptr) {
        throw std::invalid_argument(
            "LoadMincoXyConfigOverrides received null config!!!");
    }
    // ESDF 双重安全惩罚节（与 MincoXyConfig 扁平字段同名，与
    // MINCO_THETA_S 保持同一映射口径）
    const auto& esdf = JsonSectionOrEmpty(details, "esdf");
    LoadJsonFieldIfPresent(esdf, "margin_safe", &config->margin_safe);
    LoadJsonFieldIfPresent(esdf, "margin_comf", &config->margin_comf);
    LoadJsonFieldIfPresent(esdf, "weight_safe", &config->weight_safe);
    LoadJsonFieldIfPresent(esdf, "weight_comf", &config->weight_comf);
}

MincoThetaSConfig PostProcessor::DeriveKinematicsConfig(
    const VehicleParams& vehicle_params, const MincoThetaSConfig& minco_theta_s_config) {
    MincoThetaSConfig config = minco_theta_s_config;
    config.wheelbase = vehicle_params.wheelbase;
    // 保留MINCO_THETA_S配置的速度上限。
    // 对称加速度上限取加速与制动能力中较小的幅值。
    config.max_acceleration =
        std::min(vehicle_params.max_accel, std::abs(vehicle_params.max_decel));
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    return config;
}

MincoXyConfig PostProcessor::DeriveKinematicsConfig(
    const VehicleParams& vehicle_params, const MincoXyConfig& minco_xy_config) {
    MincoXyConfig config = minco_xy_config;
    config.wheelbase = vehicle_params.wheelbase;
    // 求解使用对称加速度上限，取加速与制动能力的较小值。
    // 有限权重的软罚可能留有约束残差，
    // 因此求解上限预留10%余量。
    config.max_acceleration =
        0.9 * std::min(vehicle_params.max_accel,
                       std::abs(vehicle_params.max_decel));
    // 交付检查仍使用车辆原始的分方向加减速上限。
    config.max_accel = vehicle_params.max_accel;
    config.max_decel = vehicle_params.max_decel;
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    return config;
}

PostProcessorResult PostProcessor::optimizeMincoThetaS(
    const Path& init_path, const MincoThetaSConfig& minco_theta_s_config) const {
    if (minco_theta_s_config.delivery.enabled) {
        return theta_route::Plan(init_path, vehicle_params_, footprint_model_,
                                 esdf_map_, DeriveKinematicsConfig(
                                                vehicle_params_, minco_theta_s_config));
    }
    PostProcessorResult result;
    const auto t_start = std::chrono::steady_clock::now();
    // 统一记录耗时和交付统计，失败时路径为空。
    const auto finish = [&result, t_start]() {
        result.total_time_ms = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - t_start)
                                   .count();
        // 先填充输出标签再统计
        result.algorithm = "minco_theta_s";
        result.output_level = result.success ? OutputLevel::kFullSuccess
                                             : OutputLevel::kFallback;
        // 物理方向段数（v 变号）为默认口径——多项式段内过冲按实际换挡
        // 如实计入；轨迹缺失（失败分支）时回退为 Path 机动段标签数
        result.final_maneuvers =
            result.optimized_trajectory.empty()
                ? static_cast<int>(result.optimized_path.numManeuvers())
                : result.optimized_trajectory.countDirectionRuns();
        result.final_length = result.optimized_path.length();
        return result;
    };
    try {
        // 空路径无法提取起点锚点，直接显式失败
        if (init_path.empty()) {
            result.message = "MINCO_THETA_S input path is empty";
            return finish();
        }
        // 世界坐标还原积分的锚点：初始路径首点
        const Eigen::Vector2d start_position{init_path.front().x,
                                             init_path.front().y};
        // 从车辆参数派生配置副本，避免改写调用方的设置。
        // 预处理、主求解和融化采样共享同一组运动学限制。
        const MincoThetaSConfig derived =
            DeriveKinematicsConfig(vehicle_params_, minco_theta_s_config);
        // 后续离散化也按同一轴距恢复转角。
        const BicycleKinematicsExtractor kinematics(derived);
        // 1) 前端解析与分段：换挡打断 + 空间等距降采样
        const MincoThetaSManeuverSegmenter segmenter(derived);
        const auto estimates = segmenter.segment(init_path);
        const auto trace = theta_trace::Active();
        if (trace) {
            trace->get().config = derived;
            trace->get().fused = estimates;
        }
        // 2) 预处理粗优化：把初值拉近前端路径并满足运动学约束
        const MincoThetaSPreprocessor preprocessor(derived);
        const auto pre_result =
            preprocessor.preprocess(estimates, start_position);
        if (trace) {
            trace->get().preliminary = pre_result.trajectory;
        }
        // 预处理未达到终点要求时，不进入主求解。
        if (!pre_result.success) {
            result.message = "MINCO_THETA_S preprocessing failed (max endpoint error " +
                             std::to_string(pre_result.max_endpoint_error) +
                             " m)";
            return finish();
        }
        // 保留粗优化结果作为优化前基线。
        // 两次采样共用离散化工具、采样密度和运动学提取器，
        // 便于比较主优化和机动融化带来的变化。
        {
            // 预处理与主求解可选不同密度，采样使用各自求解时的网格。
            std::optional<BicycleKinematicsExtractor> pre_kinematics;
            if (theta_model::UsesPairs(derived.discretization) &&
                derived.pre_simpson_subintervals != derived.solver_simpson_subintervals) {
                auto pre_config = derived;
                pre_config.solver_simpson_subintervals = derived.pre_simpson_subintervals;
                pre_kinematics.emplace(pre_config);
            }
            auto preliminary = SampleMincoThetaSTrajectory(
                pre_result.trajectory, estimates, start_position,
                pre_kinematics ? *pre_kinematics : kinematics,
                derived.samples_per_segment);
            result.intermediate_traces.emplace_back(
                "minco_theta_s_preprocessed", FlattenManeuvers(preliminary));
            if (trace) {
                trace->get().stages[0] = std::move(preliminary);
            }
        }
        // 3) PHR-ALM 主优化：内层 L-BFGS + 外层乘子/惩罚权重更新
        const MincoThetaSSolver solver(derived);
        const auto solve_result = solver.solve(
            estimates, pre_result, start_position, esdf_map_, footprint_model_);
        if (trace) {
            trace->get().solution = solve_result.trajectory;
            trace->get().status = solve_result.status;
        }
        if (solve_result.trajectory.numSegments() == 0) {
            // 内层首轮即失败或轨迹重建失败：无任何可用轨迹，显式失败
            result.message = "MINCO_THETA_S solve failed: no valid trajectory produced";
            return finish();
        }
        // 4) 机动融化与拓扑修剪：剔除废段、同向合并，产出采样 Path
        const MincoThetaSManeuverMelter melter(derived);
        const auto melt_result = melter.meltAndPrune(
            solve_result.trajectory, estimates, start_position, kinematics);
        Path optimized = melt_result.path;
        if (trace) {
            trace->get().stages[2] = std::as_const(optimized).getManeuvers();
        }
        // 空路径无法重切方向或验证终点。
        if (optimized.empty()) {
            result.message = "MINCO_THETA_S melt produced empty path";
            return finish();
        }
        // 按速度符号重切机动段，避免沿用初值的方向标签。
        // 揉库时同一段内可能先倒车、再前进、再倒车，
        // 每次实际反向都要计入输出段数。
        ResegmentByVelocityDirection(&optimized, derived.v_epsilon);
        if (trace) {
            trace->get().stages[3] = std::as_const(optimized).getManeuvers();
        }
        // 换挡窗口的净航向变化较小时，保持零速和车头方向，
        // 按转角速率上限过渡。真实的原地转向窗口不作改写，
        // 阿克曼车辆需要通过多次换挡完成这类转向。
        MincoThetaSConfig padding_config = derived;
        // 停驻打轮遵守车辆的实际转角和速率上限。
        padding_config.pad_steer_angle = vehicle_params_.max_steer_angle;
        padding_config.pad_steer_rate = vehicle_params_.max_steer_rate;
        const auto padding_stats =
            ApplySteerPadding(optimized.getManeuvers(), padding_config);
        if (trace) {
            trace->get().stages[4] = std::as_const(optimized).getManeuvers();
        }
        if (padding_stats.windows_legalized > 0 ||
            padding_stats.windows_skipped > 0) {
            LOG_FMT_INFO("MINCO_THETA_S steer padding: legalized={}, skipped={}",
                         padding_stats.windows_legalized,
                         padding_stats.windows_skipped);
        }
        // 改写后重算曲率（停驻窗口 θ 已被冻结，原估计值已过期）
        optimized.finalize();
        // 5) 质量门：无奇异（全部采样点有限）→ 碰撞深度 → 终点精度
        if (!IsPathFinite(optimized)) {
            result.message = "MINCO_THETA_S output rejected: non-finite samples";
            return finish();
        }
        const double max_collision =
            ComputeMaxCollisionDepth(optimized, esdf_map_, footprint_model_);
        if (max_collision > kMaxAcceptableCollisionDepth) {
            LOG_FMT_WARN(
                "MINCO_THETA_S collision depth {:.4f}m exceeds threshold, rejecting",
                max_collision);
            result.message = "MINCO_THETA_S collision depth " +
                             std::to_string(max_collision) +
                             " m exceeds threshold, rejecting";
            return finish();
        }
        // 以输入路径末点作为停车目标，检查采样后的终点位姿。
        // 位置和航向阈值与主求解器的收敛判据一致。
        const double terminal_pos_err =
            std::hypot(optimized.back().x - init_path.back().x,
                       optimized.back().y - init_path.back().y);
        const double terminal_head_err_deg =
            std::abs(NormalizeAngle(optimized.back().theta -
                                    init_path.back().theta)) *
            RAD2DEG;
        if (terminal_pos_err > derived.terminal_position_tolerance ||
            terminal_head_err_deg > derived.terminal_heading_tolerance_deg) {
            result.message = "MINCO_THETA_S terminal error " +
                             std::to_string(terminal_pos_err) + " m / " +
                             std::to_string(terminal_head_err_deg) +
                             " deg exceeds tolerance, rejecting";
            return finish();
        }
        // 低速段等时采样的点距可能只有1～2 cm。
        // 点距过小会放大差分曲率中的航向误差。
        // 按前端间隔DELTA_DIST重采样后再计算曲率。
        ResampleToUniformSpacing(&optimized.getManeuvers());
        if (trace) {
            trace->get().stages[5] = std::as_const(optimized).getManeuvers();
        }
        optimized.finalize();
        // 将重采样后的各段依次展平，
        // 保留运动学量和已有时间戳，供绘图及下游使用。
        result.optimized_trajectory = FlattenManeuvers(optimized.getManeuvers());
        // 用加宽窗几何曲率覆盖路径的窄窗差分值。
        // 运动学曲率按前轮转角正切值除以轴距计算。
        result.optimized_trajectory.finalizeKappa(vehicle_params_.wheelbase);
        result.optimized_path = std::move(optimized);
        result.success = true;
        result.message =
            solve_result.status == MincoThetaSSolverStatus::CONVERGED
                ? "MINCO_THETA_S converged"
                : "MINCO_THETA_S did not fully converge after " +
                      std::to_string(solve_result.outer_iterations) +
                      " outer iterations, using last iterate (terminal "
                      "error " +
                      std::to_string(terminal_pos_err) + " m / " +
                      std::to_string(terminal_head_err_deg) + " deg)";
    } catch (const std::exception& e) {
        LOG_FMT_WARN("optimizeMincoThetaS exception: {}", e.what());
        result.message = std::string("MINCO_THETA_S attempt failed: ") + e.what();
    }
    return finish();
}

PostProcessorResult PostProcessor::optimizeMincoXy(
    const Path& init_path, const MincoXyConfig& minco_xy_config) const {
    PostProcessorResult result;
    const auto t_start = std::chrono::steady_clock::now();
    // 统一记录耗时和交付统计，失败时路径为空。
    const auto finish = [&result, t_start]() {
        result.total_time_ms = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - t_start)
                                   .count();
        result.algorithm = "minco_xy";
        result.output_level = result.success ? OutputLevel::kFullSuccess
                                             : OutputLevel::kFallback;
        // 有轨迹时按速度符号统计物理方向段数。
        // 失败且没有轨迹时使用路径的机动段标签。
        result.final_maneuvers =
            result.optimized_trajectory.empty()
                ? static_cast<int>(result.optimized_path.numManeuvers())
                : result.optimized_trajectory.countDirectionRuns();
        result.final_length = result.optimized_path.length();
        return result;
    };
    try {
        // 空路径无法提取起点锚点，直接显式失败
        if (init_path.empty()) {
            result.message = "MINCO_XY input path is empty";
            return finish();
        }
        // 运动学配置由车辆物理参数派生覆盖（配置内默认值仅 bring-up
        // 占位、不是生产口径），全链路共用同一份派生配置
        const MincoXyConfig derived =
            DeriveKinematicsConfig(vehicle_params_, minco_xy_config);
        // 换挡邻域重塑默认关闭。
        // 启用后，对差商峰值超限的邻域重建路径。
        // 重建不可行时显式失败。
        Path planned_path = init_path;
        if (derived.cusp_reshape_enabled == 1) {
            const MincoXyCuspReshaper reshaper(derived);
            const MincoXyReshapeResult reshape_result =
                reshaper.reshape(init_path, esdf_map_, footprint_model_);
            if (!reshape_result.success) {
                result.message = "MINCO_XY reshape failed: " +
                                 reshape_result.failure_detail;
                return finish();
            }
            planned_path = reshape_result.path;
        }
        // 按换挡点切段后，用梯形速率剖面赋时并等时分片。
        // 低速换挡附近的空间采样更密，首末边界采用蠕行速度。
        const MincoXyManeuverSegmenter segmenter(derived);
        const MincoXySegmentResult estimate = segmenter.segment(planned_path);
        // 退火表为空时只有最终阶段。任一级失败都保留诊断。
        MincoXySolverResult solve_result;
        {
            std::vector<double> ladder;
            ladder.reserve(ANNEAL_EPSILON_LADDER.size() + 1);
            for (const double stage_epsilon : ANNEAL_EPSILON_LADDER) {
                if (stage_epsilon > derived.epsilon_g * (1.0 + 1e-9)) {
                    ladder.push_back(stage_epsilon);
                }
            }
            ladder.push_back(derived.epsilon_g);
            MincoXySegmentResult stage_estimate = estimate;
            int total_iterations = 0;
            int total_restarts = 0;
            for (const double stage_epsilon : ladder) {
                MincoXyConfig stage_config = derived;
                stage_config.epsilon_g = stage_epsilon;
                // 末级把停滞判据收紧到1e-6，
                // 使冗余段有机会继续收缩到修剪阈值以下。
                // 早期阶段保留原配置的停滞容忍度。
                if (stage_epsilon == ladder.back()) {
                    stage_config.solver_lbfgs_delta = 1e-6;
                }
                const MincoXySolver stage_solver(stage_config);
                solve_result =
                    stage_solver.solve(stage_estimate, esdf_map_,
                                       footprint_model_);
                total_iterations += solve_result.lbfgs_iterations;
                total_restarts += solve_result.lbfgs_restarts;
                if (!solve_result.success) {
                    break;
                }
                if (stage_epsilon != ladder.back()) {
                    stage_estimate =
                        RebuildEstimateFromResult(solve_result,
                                                  stage_estimate);
                }
            }
            // 迭代/重启计数按各级累加（末级结果字段只含本级工作量）
            solve_result.lbfgs_iterations = total_iterations;
            solve_result.lbfgs_restarts = total_restarts;
        }
        MincoXyDiagnostics& diagnostics = result.minco_xy_diagnostics;
        diagnostics.solver_status = static_cast<int>(solve_result.status);
        diagnostics.solver_detail = solve_result.failure_detail;
        diagnostics.lbfgs_iterations = solve_result.lbfgs_iterations;
        diagnostics.lbfgs_restarts = solve_result.lbfgs_restarts;
        diagnostics.final_cost = solve_result.final_cost;
        diagnostics.jerk_energy = solve_result.cost_breakdown.jerk_energy;
        diagnostics.time_regularization =
            solve_result.cost_breakdown.time_regularization;
        diagnostics.feasibility_penalty =
            solve_result.cost_breakdown.feasibility_penalty;
        diagnostics.esdf_penalty = solve_result.cost_breakdown.esdf_penalty;
        diagnostics.max_velocity_violation =
            solve_result.violations.velocity.max_violation;
        diagnostics.max_tangential_accel_violation =
            solve_result.violations.tangential_accel.max_violation;
        diagnostics.max_normal_accel_violation =
            solve_result.violations.normal_accel.max_violation;
        diagnostics.max_curvature_violation =
            solve_result.violations.curvature.max_violation;
        diagnostics.max_steer_rate_violation =
            solve_result.violations.steer_rate.max_violation;
        diagnostics.max_esdf_safe_violation =
            solve_result.violations.esdf_safe.max_violation;
        diagnostics.max_esdf_comfort_violation =
            solve_result.violations.esdf_comfort.max_violation;
        diagnostics.terminal_position_error =
            solve_result.terminal_position_error;
        diagnostics.terminal_heading_error_deg =
            solve_result.terminal_heading_error_deg;
        if (!solve_result.success || !solve_result.trajectory.has_value()) {
            result.message =
                "MINCO_XY solve failed: status=" +
                std::to_string(static_cast<int>(solve_result.status)) +
                ", detail=" + solve_result.failure_detail;
            return finish();
        }
        // 主求解收敛后，融化并修剪冗余机动，再重定时换挡窗口。
        const MincoXyManeuverMelter melter(derived);
        const MincoXyMeltResult melt_result = melter.melt(solve_result);
        diagnostics.pruned_count = melt_result.removed_count;
        diagnostics.dwell_window_count =
            static_cast<int>(melt_result.dwell_windows.size());
        diagnostics.dwell_time_total = melt_result.dwell_time_total;
        diagnostics.delta_time_total = melt_result.delta_time_total;
        if (!melt_result.failure_detail.empty() ||
            melt_result.trajectory.empty()) {
            result.message =
                "MINCO_XY melt failed: " +
                (melt_result.failure_detail.empty()
                     ? std::string("空轨迹")
                     : melt_result.failure_detail);
            return finish();
        }
        // 在几何固定的条件下重定时，约束角速率、速率和加速度。
        // 停驻窗口内若转角速率超限，整段等比减速以保持斜坡。
        // 重定时失败时直接上报。
        const MincoXyDeliveryRetimer retimer(derived);
        const MincoXyRetimerResult retime_result =
            retimer.retime(melt_result.trajectory, melt_result.dwell_windows);
        if (!retime_result.success) {
            result.message =
                "MINCO_XY retime failed: " + retime_result.failure_detail;
            return finish();
        }
        // 对重定时后的稠密轨迹执行独立交付检查。
        // 使用重定时器同步缩放后的停驻窗口。
        // 检查失败不交付，也不回退。
        const TrajectoryPoint goal(init_path.back().x, init_path.back().y,
                                   init_path.back().theta);
        const MincoXyDeliveryGate gate(derived);
        const MincoXyDeliveryGateResult gate_result =
            gate.validate(retime_result.trajectory,
                          retime_result.dwell_windows, goal, esdf_map_,
                          footprint_model_);
        diagnostics.gate_passed = gate_result.passed;
        diagnostics.gate_max_intrusion = gate_result.max_intrusion_depth;
        for (const std::string& failure : gate_result.failures) {
            diagnostics.gate_detail += failure + "; ";
        }
        if (!gate_result.passed) {
            result.message = "MINCO_XY delivery gate failed: " +
                             diagnostics.gate_detail;
            return finish();
        }
        // 6) 输出装配：交付轨迹 + 修剪后几何路径；曲率按交付统一口径
        // 填充（加宽窗几何 kappa + tanδ/L 的 kappa_kinematic）
        result.optimized_trajectory = retime_result.trajectory;
        result.optimized_trajectory.finalizeKappa(vehicle_params_.wheelbase);
        result.optimized_path = melt_result.path;
        result.success = true;
        result.message =
            "MINCO_XY converged (lbfgs_iterations=" +
            std::to_string(diagnostics.lbfgs_iterations) + ", pruned=" +
            std::to_string(diagnostics.pruned_count) + ", dwell windows=" +
            std::to_string(diagnostics.dwell_window_count) +
            ", total delta time=" +
            std::to_string(diagnostics.delta_time_total) + " s)";
    } catch (const std::exception& e) {
        LOG_FMT_WARN("optimizeMincoXy exception: {}", e.what());
        result.message = std::string("MINCO_XY attempt failed: ") + e.what();
    }
    return finish();
}

bool PostProcessor::PreferControlCandidate(const PostProcessorResult& melt,
                                           const PostProcessorResult& control) {
    // 成功优先：融化候选失败时选对照（哪怕对照也失败——其诊断不更差）
    if (!melt.success) {
        return true;
    }
    if (!control.success) {
        return false;
    }
    // maneuver 数少优先（本轮优化的主目标维度）
    if (control.final_maneuvers != melt.final_maneuvers) {
        return control.final_maneuvers < melt.final_maneuvers;
    }
    // 长度短优先；完全持平保持融化候选（现状语义）
    return control.final_length < melt.final_length;
}

PostProcessorResult PostProcessor::optimizeiLQR(
    const Path& init_path, const iLQRConfig& ilqr_config) const {
    PostProcessorResult result = optimizeiLQRDualCandidate(init_path, ilqr_config);
    // RS短接的拼接点可能随转弯半径微调而改变。
    // 即使短接几何可行，求解器也可能无法启动。
    // 启用短接且求解失败时，使用未经短接的参考路径重试。
    if (ilqr_config.rs_cap_ratio > 0.0 && !result.success) {
        // 只在重试的配置副本中关闭短接。
        iLQRConfig no_shortcut_config = ilqr_config;
        no_shortcut_config.rs_cap_ratio = 0.0;
        // 保留原有双候选策略，避免同时改变比较条件。
        PostProcessorResult fallback =
            optimizeiLQRDualCandidate(init_path, no_shortcut_config);
        LOG_FMT_INFO(
            "iLQR RS shortcut retry: shortcut failed, no-shortcut success={}",
            fallback.success);
        // 耗时如实合并：返回结果是两遍完整链路的产物
        fallback.total_time_ms += result.total_time_ms;
        return fallback;
    }
    return result;
}

PostProcessorResult PostProcessor::optimizeiLQRDualCandidate(
    const Path& init_path, const iLQRConfig& ilqr_config) const {
    // 成功路径在原网格释放前完成同级精修，单次计时覆盖全部工作。
    auto first = this->optimizeiLQRSinglePass(init_path, ilqr_config);
    if (!ilqr_config.dual_candidate_select || first.success) {
        return first;
    }
    // 首遍没有可交付解，无法热启动。保留旧慢退火救援，不再嵌套精修。
    auto rescue = ilqr_config;
    rescue.dual_candidate_select = false;
    rescue.outer_anneal_gamma = 0.999;
    auto second = this->optimizeiLQRSinglePass(init_path, rescue);
    second.total_time_ms += first.total_time_ms;
    LOG_FMT_INFO("iLQR refinement: cold rescue success={}", second.success);
    return second;
}

PostProcessorResult PostProcessor::optimizeiLQRSinglePass(
    const Path& init_path, const iLQRConfig& ilqr_config) const {
    const iLQRSolver solver(vehicle_params_, footprint_model_, esdf_map_);
    const auto ilqr_result = solver.optimizeSinglePass(init_path, ilqr_config);

    PostProcessorResult result;
    result.algorithm = "ilqr";
    result.optimized_trajectory = ilqr_result.optimized_trajectory;
    result.optimized_path = ilqr_result.optimized_path;
    result.success = ilqr_result.success;
    result.message = ilqr_result.message;
    result.total_time_ms = ilqr_result.total_time_ms;
    result.final_maneuvers = ilqr_result.final_maneuvers;
    result.final_length = ilqr_result.final_length;
    result.output_level = ilqr_result.output_level;
    return result;
}

// 统一装配、求解与交付。只有完整通过的时间轴才会写入公开轨迹。
PostProcessorResult PostProcessor::optimizeSpatial(
    const Path& path, const GridMap& grid, const SpatialRouteConfig& config) const {
    const auto begin = std::chrono::steady_clock::now();
    PostProcessorResult result;
    result.algorithm = "minco_xy_spatial";
    try {
        result.effective_config = config.effective(vehicle_params_);
        if (config.outer_row_num != footprint_model_.getOuterRowNum()) {
            throw std::invalid_argument("场景外圆与配置不一致");
        }
        const auto input = config.assemble(path, vehicle_params_);
        const SpatialPlanner planner(grid, vehicle_params_, footprint_model_);
        const auto plan = std::make_shared<TopologyResult>(
            planner.plan(input, config.resolve(vehicle_params_)));
        result.spatial_result = plan;
        if (!plan->timeline || plan->samples.empty()) {
            const auto& first = plan->candidates.front();
            result.message = first.stage + " " + first.rejection;
        } else {
            // 不对稠密采样调用Path方向推断，短段与停驻由时间轴界定。
            Trajectory trajectory;
            trajectory.reserve(plan->samples.size());
            for (const auto& s : plan->samples) {
                TrajectoryPoint point(s[1], s[2], s[3]);
                point.setT(s[0]);
                point.setV(s[4]);
                point.setA(s[5]);
                point.setDelta(s[6]);
                point.setDeltaDot(s[7]);
                trajectory.push_back(std::move(point));
            }
            trajectory.finalizeKappa(vehicle_params_.wheelbase);
            Path output;
            auto& legs = output.getManeuvers();
            legs.reserve(plan->timeline->motions().size());
            size_t cursor = 0;
            for (const auto& motion : plan->timeline->motions()) {
                while (cursor < trajectory.size() &&
                       trajectory[cursor].getT() < motion.begin) {
                    ++cursor;
                }
                const size_t start = cursor;
                while (cursor < trajectory.size() &&
                       trajectory[cursor].getT() <= motion.end) {
                    ++cursor;
                }
                std::vector<TrajectoryPoint> points(trajectory.begin() + start,
                                                    trajectory.begin() + cursor);
                legs.emplace_back(std::move(points), motion.geometry.gear > 0
                    ? Direction::FORWARD : Direction::BACKWARD);
            }
            const auto& selected = plan->candidates.at(plan->selected);
            result.final_maneuvers = static_cast<int>(legs.size());
            result.final_length = selected.length;
            result.message = plan->selected != 0 ? "reconnected" :
                selected.choice == SpatialChoice::ORIGINAL ? "original" : "optimized";
            result.optimized_path = std::move(output);
            result.optimized_trajectory = std::move(trajectory);
            result.output_level = OutputLevel::kFullSuccess;
            result.success = true;
        }
    } catch (const std::exception& error) {
        result.message = std::string("input ") + error.what();
    }
    result.total_time_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - begin).count();
    return result;
}
}
