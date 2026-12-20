#include "nmpc_solver.h"

#include <costs/circle_footprint_esdf_penalty_cost.h>
#include <costs/composite_cost.h>
#include <costs/quadratic_tracking.h>
#include <qp/hpipm_solver.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <math/math_util.hpp>
#include <memory>
#include <stdexcept>
#include <strategies/strategy_common.hpp>
#include <string>
#include <tuple>

#include "apa_esdf_map_adapter.h"
#include "iterative_corridor_constraint.h"
#include "position_trust_region_constraint.h"
#include "running_cost.h"
#include "static_corridor_linear_constraint.h"
#include "theta_trust_region_constraint.h"
#include "vehicle_circle_geometry.h"

namespace {
void SetStcSqpLogSink() {
    static std::once_flag INITIALIZATION;
    std::call_once(INITIALIZATION, [] {
        stc_SQP::Logger::SetSink(
            [](stc_SQP::LogLevel level, const std::string& msg) {
                switch (level) {
                    case stc_SQP::LogLevel::ERROR:
                        LOG_FMT_ERROR("StcSQP: {}", msg);
                        break;
                    case stc_SQP::LogLevel::WARN:
                        LOG_FMT_WARN("StcSQP: {}", msg);
                        break;
                    case stc_SQP::LogLevel::INFO:
                        LOG_FMT_INFO("StcSQP: {}", msg);
                        break;
                    default:
                        LOG_FMT_DEBUG("StcSQP: {}", msg);
                        break;
                }
            });
    });
}
}  // namespace

namespace apa_post_processor {
NmpcSolver::NmpcSolver(const VehicleParams& vehicle_params,
                       const VehicleFootprintModel& footprint_model,
                       NMPCConfig config)
    : vehicle_params_(vehicle_params),
      circle_local_positions_(
          vehicle_circle_geometry::ExtractLocalCircleCenters(
              footprint_model, CircleType::OUTER)),
      circle_radius_(footprint_model.getOuterRadius()),
      config_(std::move(config)),
      converter_(vehicle_params_, config_.path_to_ocp_config) {
    if (circle_local_positions_.empty()) {
        throw std::invalid_argument(
            "NmpcSolver: footprint_model produced zero outer circles!!!");
    }
    SetStcSqpLogSink();
}

NmpcSolver::Result NmpcSolver::optimize(const Path& initial_path,
                                        const ESDFMap& esdf_map) const {
    const auto start_time = std::chrono::steady_clock::now();
    auto conv = converter_.convert(initial_path);
    auto result = solveOcp(conv.ocp, conv.init_guess, esdf_map);
    const auto end_time = std::chrono::steady_clock::now();
    result.solve_time_ms =
        std::chrono::duration<double, std::milli>(end_time - start_time)
            .count();
    // 打印耗时供基线对比。
    LOG_FMT_INFO(
        "NmpcSolver::optimize(Path): solve_time_ms={:.3f}, converged={}",
        result.solve_time_ms, result.converged);
    return result;
}

NmpcSolver::Result NmpcSolver::optimize(const stc_SQP::MultiStageOCP& ocp,
                                        const stc_SQP::Trajectory& init_guess,
                                        const ESDFMap& esdf_map) const {
    const auto start_time = std::chrono::steady_clock::now();
    auto result = solveOcp(ocp, init_guess, esdf_map);
    const auto end_time = std::chrono::steady_clock::now();
    result.solve_time_ms =
        std::chrono::duration<double, std::milli>(end_time - start_time)
            .count();
    // 打印耗时供基线对比。
    LOG_FMT_INFO(
        "NmpcSolver::optimize(OCP): solve_time_ms={:.3f}, converged={}",
        result.solve_time_ms, result.converged);
    return result;
}

NmpcSolver::Result NmpcSolver::solveOcp(const stc_SQP::MultiStageOCP& ocp,
                                        const stc_SQP::Trajectory& init_guess,
                                        const ESDFMap& esdf_map) const {
    const int circle_num = static_cast<int>(circle_local_positions_.size());
    if (!ocp.validate() || ocp.nx() < 5) {
        return {};
    }
    const int total_steps = ocp.totalSteps();
    const int nx = ocp.nx();
    const int nu = ocp.nu();
    const int cond_n = stc_SQP::strategy_internal::computeCondN(
        total_steps, config_.hpipm_block_size, config_.short_n_threshold);
    const bool use_omp = stc_SQP::strategy_internal::computeUseOmp(
        total_steps, config_.short_n_threshold);

    // 七维显式末点与五维历史入口分别保留各自的求积约定。
    const bool timed = nx == 7 && ocp.terminal.has_value();
    stc_SQP::MultiStageOCP mutable_ocp = ocp;
    const bool has_static_corridor =
        config_.static_corridor_C.has_value() &&
        config_.static_corridor_d.has_value() &&
        config_.static_corridor_C->rows() > 0 &&
        config_.static_corridor_C->rows() == config_.static_corridor_d->size();
    bool use_static_corridor = false;
    int static_constraints_per_step = 0;
    if (has_static_corridor) {
        if (config_.static_corridor_C->rows() % total_steps != 0) {
            LOG_FMT_WARN(
                "NmpcSolver: static comfort corridor rows {} not divisible by "
                "total_steps {}, skip comfort constraint",
                config_.static_corridor_C->rows(), total_steps);
        } else {
            static_constraints_per_step =
                config_.static_corridor_C->rows() / total_steps;
            if (static_constraints_per_step <= 0) {
                LOG_FMT_WARN(
                    "NmpcSolver: static constraints_per_step is 0, skip "
                    "comfort constraint");
            } else {
                use_static_corridor = true;
            }
        }
    }
    const bool inject_comfort_corridor =
        use_static_corridor && config_.use_static_corridor_soft_constraint;

    // 航向跟踪与位置跟踪统一使用软代价。
    const bool use_theta_tracking = config_.theta_tracking_weight > 0.0;
    const bool use_position_tracking = config_.position_tracking_weight > 0.0;
    const int num_segments = static_cast<int>(mutable_ocp.segments().size());
    int global_step_offset = 0;
    int seg_idx = 0;
    for (auto& segment : mutable_ocp.segments()) {
        const auto existing = segment.soft_rows.size();
        segment.constraints.reserve(segment.constraints.size() + 4);
        const bool is_last_segment = (seg_idx == num_segments - 1);
        if (use_theta_tracking) {
            // 航向跟踪：复用 ThetaTrustRegionConstraint 的 ng=2 约束形式，作为
            // HPIPM 软约束注入。
            segment.addSoftConstraint(
                std::make_shared<ThetaTrustRegionConstraint>(
                    config_.max_theta_deviation_from_ref),
                config_.theta_tracking_weight, config_.theta_tracking_weight);
        }
        if (use_position_tracking) {
            // 位置跟踪：复用 PositionTrustRegionConstraint 的 ng=4
            // 约束形式，作为 HPIPM 软约束注入。
            segment.addSoftConstraint(
                std::make_shared<PositionTrustRegionConstraint>(
                    config_.max_position_deviation_from_ref),
                config_.position_tracking_weight,
                config_.position_tracking_weight);
        }
        // 仅标记实际外圆行，避免把跟踪超限当成避障侵入。
        const auto corridor_start = segment.soft_rows.size();
        segment.addSoftConstraint(
            std::make_shared<IterativeCorridorConstraint>(
                esdf_map, circle_local_positions_, circle_radius_,
                global_step_offset, circle_num, config_.corridor_hard_margin),
            config_.corridor_soft_quadratic_weight,
            config_.corridor_soft_linear_weight);
        for (auto i = corridor_start; i < segment.soft_rows.size(); ++i) {
            segment.soft_rows[i].monitor = true;
        }
        if (inject_comfort_corridor) {
            // 静态舒适走廊：预处理冻结线性化的舒适度软约束。
            segment.addSoftConstraint(
                std::make_shared<StaticCorridorLinearConstraint>(
                    *config_.static_corridor_C, *config_.static_corridor_d,
                    global_step_offset, static_constraints_per_step, segment.N,
                    /*skip_last_step=*/is_last_segment &&
                        config_.skip_last_step_corridor),
                config_.static_corridor_soft_weight,
                config_.static_corridor_soft_weight);
        }
        for (auto i = existing; i < segment.soft_rows.size(); ++i) {
            segment.soft_rows[i].integrate = timed;
        }
        global_step_offset += segment.N;
        ++seg_idx;
    }

    // 末点没有出边，静态行只覆盖过程，动态走廊覆盖末点。
    if (timed) {
        auto& terminal = *mutable_ocp.terminal;
        int offset = 0;
        for (const auto& row : terminal.constraints) {
            offset += row->ng();
        }
        terminal.constraints.reserve(terminal.constraints.size() + 1);
        terminal.constraints.emplace_back(
            std::make_shared<IterativeCorridorConstraint>(
                esdf_map, circle_local_positions_, circle_radius_, total_steps,
                circle_num, config_.corridor_hard_margin));
        terminal.soft_rows.reserve(terminal.soft_rows.size() + circle_num);
        for (int i = 0; i < circle_num; ++i) {
            terminal.soft_rows.push_back(
                {offset + i, config_.corridor_soft_quadratic_weight,
                 config_.corridor_soft_linear_weight, false, true});
        }
    }
    // 直接罚通过同一地图求值，过程积分，末点单独计费。
    const ApaEsdfMapAdapter adapter(esdf_map);
    if (config_.esdf_penalty_weight > 0.0) {
        const auto add_penalty = [&](std::shared_ptr<stc_SQP::CostTerm>& cost,
                                     bool integrate) {
            std::shared_ptr<stc_SQP::CostTerm> penalty =
                std::make_shared<stc_SQP::CircleFootprintEsdfPenaltyCost>(
                    circle_local_positions_, circle_radius_,
                    config_.esdf_safety_margin, adapter,
                    config_.esdf_penalty_weight);
            if (integrate) {
                penalty = std::make_shared<RunningCost>(penalty);
            }
            if (cost) {
                cost = std::make_shared<stc_SQP::CompositeCost>(
                    std::vector<std::shared_ptr<stc_SQP::CostTerm>>{cost,
                                                                    penalty});
            } else {
                cost = penalty;
            }
        };
        for (auto& segment : mutable_ocp.segments()) {
            add_penalty(segment.cost, timed);
        }
        if (timed) {
            add_penalty(mutable_ocp.terminal->cost, false);
        }
    }

    // 由声明行确定每个节点的软约束，预装的硬行保持原状。
    const int ng_max = stc_SQP::strategy_internal::computeOcpNgMax(mutable_ocp);
    int ns_per_step =
        mutable_ocp.terminal
            ? static_cast<int>(mutable_ocp.terminal->soft_rows.size())
            : 0;
    for (const auto& segment : mutable_ocp.segments()) {
        ns_per_step =
            std::max(ns_per_step, static_cast<int>(segment.soft_rows.size()));
    }

    auto qp_solver = std::make_unique<stc_SQP::HPIPMQPSolver>(
        total_steps, nx, nu, nx, nu, ng_max, ns_per_step, cond_n);
    qp_solver->setTolerance(config_.hpipm_tol);
    stc_SQP::SQPSolver solver(std::move(qp_solver));
    solver.options().use_omp = use_omp;
    solver.options().max_iter = config_.max_iter;
    solver.options().use_line_search = config_.use_line_search;
    solver.options().hessian_regularization =
        config_.sqp_hessian_regularization;
    solver.options().stationarity_tol = config_.sqp_stationarity_tol;
    solver.options().kkt_tol = config_.sqp_kkt_tol;
    solver.options().constr_viol_tol = config_.sqp_constr_viol_tol;

    // QPData 对象池：按 (N, nx, nu, ng_max) 缓存，避免反复分配。
    {
        std::lock_guard<std::mutex> guard(CACHE_MUTEX);
        const auto cache_key = std::make_tuple(total_steps, nx, nu, ng_max);
        auto it = qp_data_cache_.find(cache_key);
        if (it != qp_data_cache_.end()) {
            solver.setExternalQPData(std::move(it->second));
            qp_data_cache_.erase(it);
        }
    }

    Result result;
    try {
        LOG_FMT_INFO(
            "NmpcSolver: start SQP solve, total_steps={}, ng_max={}, ns={}, "
            "comfort_corridor_injected={}",
            total_steps, ng_max, ns_per_step, inject_comfort_corridor);
        result.converged =
            solver.solve(mutable_ocp, init_guess, result.trajectory);
        LOG_FMT_INFO(
            "NmpcSolver: SQP solve finished, converged={}, trajectory_size={}",
            result.converged, result.trajectory.x.size());
    } catch (const std::exception& e) {
        LOG_FMT_ERROR("NmpcSolver: SQP solve threw exception: {}", e.what());
        result.converged = false;
    }
    result.report = solver.report();
    // 将 QPData 归还对象池
    {
        auto cached = solver.takeQPData();
        if (cached) {
            std::lock_guard<std::mutex> guard(CACHE_MUTEX);
            const auto cache_key = std::make_tuple(total_steps, nx, nu, ng_max);
            qp_data_cache_[cache_key] = std::move(cached);
        }
    }
    result.segment_steps.reserve(mutable_ocp.segments().size());
    result.segment_v_signs.reserve(mutable_ocp.segments().size());
    for (const auto& segment : mutable_ocp.segments()) {
        result.segment_steps.push_back(segment.N);
        result.segment_v_signs.push_back(segment.v_sign);
    }

    // 诊断日志
    if (!result.trajectory.x.empty()) {
        std::string seg_info =
            "segment_count=" + std::to_string(result.segment_steps.size());
        int global_k = 0;
        for (std::size_t i = 0; i < result.segment_steps.size(); ++i) {
            const int N = result.segment_steps[i];
            double arc = 0.0;
            for (int j = 0; j < N; ++j) {
                const auto& p0 =
                    result.trajectory.x[static_cast<std::size_t>(global_k + j)];
                const auto& p1 =
                    result.trajectory
                        .x[static_cast<std::size_t>(global_k + j + 1)];
                arc += std::hypot(p1(0) - p0(0), p1(1) - p0(1));
            }
            seg_info += " [" + std::to_string(i) +
                        "]sign=" + std::to_string(result.segment_v_signs[i]) +
                        " N=" + std::to_string(N) +
                        " arc=" + std::to_string(arc);
            global_k += N;
        }

        // 碰撞深度（纯诊断）
        double minimum = std::numeric_limits<double>::infinity();
        for (const auto& x : result.trajectory.x) {
            const double px = x(0), py = x(1), theta = x(2);
            const double c = std::cos(theta), s = std::sin(theta);
            for (const auto& local : circle_local_positions_) {
                const double wx = px + local.x() * c - local.y() * s;
                const double wy = py + local.x() * s + local.y() * c;
                const double dist = esdf_map.getDist(wx, wy);
                minimum = std::min(minimum, dist - circle_radius_);
            }
        }

        result.clearance = minimum;
        const double max_collision_depth = std::max(0.0, -minimum);
        double init_len = 0.0, opt_len = 0.0;
        for (std::size_t i = 1; i < init_guess.x.size(); ++i)
            init_len += std::hypot(init_guess.x[i](0) - init_guess.x[i - 1](0),
                                   init_guess.x[i](1) - init_guess.x[i - 1](1));
        for (std::size_t i = 1; i < result.trajectory.x.size(); ++i)
            opt_len += std::hypot(
                result.trajectory.x[i](0) - result.trajectory.x[i - 1](0),
                result.trajectory.x[i](1) - result.trajectory.x[i - 1](1));
        const double len_pct =
            init_len > 0 ? 100.0 * (opt_len - init_len) / init_len : 0.0;

        LOG_FMT_INFO(
            "NmpcSolver: {} collision_depth={:.4f} len={:.3f}->{:.3f} "
            "({:+.1f}%) converged={}",
            seg_info, max_collision_depth, init_len, opt_len, len_pct,
            result.converged);

        // 终点收敛质量检查
        if (!result.trajectory.x.empty()) {
            const auto& term_state = result.trajectory.x.back();
            Eigen::Vector3d goal = init_guess.x.back().head<3>();
            if (timed && ocp.terminal->p.size() == stc_SQP::STAGE_PARAM_DIM) {
                const auto& p = ocp.terminal->p;
                goal << p(3), p(4), p(1);
            }
            const double term_pos_err = (term_state.head<2>() - goal.head<2>()).norm();
            const double term_head_err_deg = std::abs(std::remainder(
                term_state(2) - goal(2), 2.0 * M_PI)) * RAD2DEG;
            result.position_error = term_pos_err;
            result.heading_error_deg = term_head_err_deg;
            result.terminal_passed = true;
            LOG_FMT_INFO(
                "NmpcSolver terminal: pos_err={:.4f}m head_err={:.2f}deg",
                term_pos_err, term_head_err_deg);
            // 质量门：超出阈值标记不收敛
            if (config_.terminal_position_error_threshold > 0 &&
                term_pos_err > config_.terminal_position_error_threshold) {
                result.terminal_passed = false;
                result.converged = false;
                LOG_FMT_WARN(
                    "NmpcSolver terminal position error {:.4f}m exceeds "
                    "threshold {:.4f}m",
                    term_pos_err, config_.terminal_position_error_threshold);
            }
            if (config_.terminal_heading_error_threshold_deg > 0 &&
                term_head_err_deg >
                    config_.terminal_heading_error_threshold_deg) {
                result.terminal_passed = false;
                result.converged = false;
                LOG_FMT_WARN(
                    "NmpcSolver terminal heading error {:.2f}deg exceeds "
                    "threshold {:.2f}deg",
                    term_head_err_deg,
                    config_.terminal_heading_error_threshold_deg);
            }
        }
    }

    return result;
}

Path NmpcSolver::ToPath(const Result& result) {
    Path path;
    // trajectory 为空表示第0次迭代即失败，返回空 Path。
    if (result.trajectory.x.empty()) {
        return path;
    }
    auto& maneuvers = path.getManeuvers();
    int global_k = 0;
    int global_u = 0;
    for (std::size_t seg_idx = 0; seg_idx < result.segment_steps.size();
         ++seg_idx) {
        const int step_num = result.segment_steps[seg_idx];
        const Direction direction = (result.segment_v_signs[seg_idx] > 0.0)
                                        ? Direction::FORWARD
                                        : Direction::BACKWARD;
        std::vector<TrajectoryPoint> points;
        points.reserve(static_cast<std::size_t>(step_num) + 1);
        for (int i = 0; i <= step_num; ++i) {
            const auto& state =
                result.trajectory.x[static_cast<std::size_t>(global_k + i)];
            TrajectoryPoint point(state(0), state(1), state(2));
            // 回填状态量（v/delta）与控制量（a/delta_dot）。
            // 状态增广模型（7 维，BicycleModelJerk）中 a/delta_dot 是状态
            // 分量（索引 5/6），每个采样点都有真值，控制序列承载的是
            // jerk/ddelta_dot（语义不同，不能混用）；5 维模型
            // （BicycleModelDelta）中 a/delta_dot 来自控制序列，
            // 控制序列比状态序列少一个，末尾点无对应控制量为预期行为。
            point.setV(state(3));
            point.setDelta(state(4));
            if (state.size() >= 7) {
                point.setA(state(5));
                point.setDeltaDot(state(6));
            } else if (i < step_num) {
                const auto& control =
                    result.trajectory.u[static_cast<std::size_t>(global_u + i)];
                point.setA(control(0));
                point.setDeltaDot(control(1));
            }
            points.emplace_back(std::move(point));
        }
        maneuvers.emplace_back(std::move(points), direction);
        global_k += step_num;
        global_u += step_num;
    }
    return path;
}

// QPData 对象池（13.3）：静态缓存跨 NmpcSolver 实例共享，key 为 (N, nx, nu,
// ng_max)。 避免每次 solveOcp() 调用内 SQPSolver::solve() 重新 new/delete
// 一整块对齐内存池。
std::map<std::tuple<int, int, int, int>, std::unique_ptr<stc_SQP::QPData>>
    NmpcSolver::qp_data_cache_;

}  // namespace apa_post_processor
