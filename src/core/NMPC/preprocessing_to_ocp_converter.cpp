#include "preprocessing_to_ocp_converter.h"

#include <costs/quadratic_tracking.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "bicycle_model_jerk.h"
#include "interval_constraint.h"
#include "running_cost.h"

namespace apa_post_processor {
namespace {
// 判断速度是否足够非零以决定方向符号的阈值
constexpr double kVSignEps = 1e-6;
// 每段最少打靶步数
constexpr int kMinStepsPerSegment = 1;
}  // namespace

PreprocessingToOcpConverter::PreprocessingToOcpConverter(
    const VehicleParams& vehicle_params, const PathToOcpConfig& config)
    : vehicle_params_(vehicle_params), config_(config) {
    for (double limit :
         {vehicle_params_.wheelbase, vehicle_params_.max_steer_angle,
          config_.max_jerk, config_.max_steer_angular_accel,
          config_.steer_rate_limit, config_.accel_limit, config_.max_speed,
          config_.dt, config_.target_peak_speed, config_.pose_bound}) {
        if (!std::isfinite(limit) || limit <= 0.0) {
            throw std::invalid_argument("Invalid OCP limit");
        }
    }
    if (!std::isfinite(config_.boundary_velocity_slack) ||
        config_.boundary_velocity_slack < 0.0) {
        throw std::invalid_argument("Invalid velocity slack");
    }
}

PreprocessingToOcpConverter::Result PreprocessingToOcpConverter::convert(
    const Path& original_path,
    const PreprocessingPipelineResult& pipe_result) const {
    if (!pipe_result.success) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::convert: pipe_result.success is "
            "false, cannot build OCP from failed preprocessing output!!!");
    }
    if (original_path.empty()) {
        throw std::invalid_argument("Missing input path");
    }
    if (pipe_result.z_ref.size() < 2U) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::convert: z_ref must contain at least "
            "2 points!!!");
    }
    const std::size_t n_points = pipe_result.z_ref.size();
    const std::size_t n_steps = n_points - 1;
    if (pipe_result.delta_t.size() != n_steps) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::convert: delta_t size (" +
            std::to_string(pipe_result.delta_t.size()) +
            ") must equal z_ref size - 1 (" + std::to_string(n_steps) + ")!!!");
    }
    double time = 0.0;
    for (std::size_t i = 0; i < n_steps; ++i) {
        const double dt = pipe_result.delta_t[i];
        if (dt / BicycleModelJerk::MAX_STEP > BicycleModelJerk::MAX_SUBSTEPS) {
            throw std::invalid_argument(
                "Integration budget exceeded at interval " + std::to_string(i));
        }
        if (!std::isfinite(time + dt) || !(time + dt > time)) {
            throw std::invalid_argument("Invalid OCP time step");
        }
        time += dt;
    }
    for (const auto& pt : pipe_result.z_ref) {
        if (!pt.hasV() || !pt.hasDelta() || !pt.hasA() || !pt.hasDeltaDot()) {
            throw std::invalid_argument(
                "PreprocessingToOcpConverter::convert: every z_ref point must "
                "carry v/a/delta/delta_dot!!!");
        }
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
            !std::isfinite(pt.theta) || !std::isfinite(pt.getV()) ||
            !std::isfinite(pt.getDelta()) || !std::isfinite(pt.getA()) ||
            !std::isfinite(pt.getDeltaDot())) {
            throw std::invalid_argument("Non-finite OCP state");
        }
    }
    std::vector<SegmentBoundary> boundaries;
    const auto& directions = pipe_result.interval_directions;
    if (directions.empty()) {
        // 仅兼容旧调用者构造的无标签输入。
        boundaries = PreprocessingToOcpConverter::InferSegmentBoundaries(
            original_path, pipe_result.z_ref);
    } else {
        if (directions.size() != n_steps) {
            throw std::invalid_argument("Inconsistent interval labels");
        }
        boundaries.reserve(n_steps);
        for (std::size_t i = 0; i < n_steps; ++i) {
            const int sign = directions[i];
            const auto& left = pipe_result.z_ref[i];
            const auto& right = pipe_result.z_ref[i + 1];
            if (sign == 0) {
                if (left.getV() != 0.0 || right.getV() != 0.0 ||
                    left.getA() != 0.0 || right.getA() != 0.0 ||
                    std::hypot(left.x - right.x, left.y - right.y) > 1e-8 ||
                    std::abs(std::remainder(left.theta - right.theta,
                                            2.0 * PI)) > 1e-8) {
                    throw std::invalid_argument(
                        "Motion in stationary interval");
                }
                continue;
            }
            if ((sign != 1 && sign != -1) || sign * left.getV() < 0.0 ||
                sign * right.getV() < 0.0) {
                throw std::invalid_argument("Inconsistent motion direction");
            }
            // 以首个反向运动区间为新段起点，停车不增加方向段。
            if (boundaries.empty() || boundaries.back().v_sign != sign) {
                const int start = boundaries.empty() ? 0 : static_cast<int>(i);
                if (!boundaries.empty()) {
                    boundaries.back().end_idx = start;
                }
                boundaries.push_back({start, static_cast<int>(n_steps),
                                      static_cast<double>(sign)});
            }
        }
        if (boundaries.empty()) {
            throw std::invalid_argument("No driving interval");
        }
    }
    {
        const auto& z_last = pipe_result.z_ref.back();
        const auto& goal = original_path.back();
        const double pos_err = std::hypot(z_last.x - goal.x, z_last.y - goal.y);
        const double head_err =
            std::abs(std::remainder(z_last.theta - goal.theta, 2.0 * PI)) *
            RAD2DEG;
        LOG_FMT_INFO(
            "PreprocessingToOcpConverter: z_ref_last=({:.4f},{:.4f},{:.4f}) "
            "goal=({:.4f},{:.4f},{:.4f}) pos_err={:.4f} head_err={:.2f}",
            z_last.x, z_last.y, z_last.theta, goal.x, goal.y, goal.theta,
            pos_err, head_err);
    }

    Result result;
    result.interval_directions = directions;
    result.init_guess.x.reserve(n_points);
    result.init_guess.u.reserve(n_steps);
    int total_steps = 0;
    const auto& goal = original_path.back();
    for (const auto& boundary : boundaries) {
        const auto segment = this->buildSegment(pipe_result, boundary, goal);
        result.ocp.addSegment(segment);
        total_steps += segment.N;
    }
    // 原始停车位姿不随样条端点漂移，末端转角沿用预处理建议。
    auto& terminal = result.ocp.terminal.emplace();
    terminal.p = stc_SQP::Vector::Zero(stc_SQP::STAGE_PARAM_DIM);
    terminal.p(1) = goal.theta;
    terminal.p(3) = goal.x;
    terminal.p(4) = goal.y;
    stc_SQP::Vector target(7), weights(7);
    target << goal.x, goal.y, goal.theta, 0, pipe_result.z_ref.back().getDelta(), 0, 0;
    weights << config_.terminal_position_weight, config_.terminal_position_weight,
        config_.terminal_heading_weight, config_.terminal_speed_weight,
        config_.terminal_steer_weight, 0, 0;
    terminal.cost = std::make_shared<stc_SQP::QuadraticTrackingCost>(
        target, weights.asDiagonal(), stc_SQP::Matrix(0, 0), 2);
    // 在相邻段取交集之后再投影，控制初值只用投影后的状态。
    const auto boxes = result.ocp.bounds();
    for (std::size_t k = 0; k < n_points; ++k) {
        const auto& point = pipe_result.z_ref[k];
        const auto& box = boxes[k];
        stc_SQP::Vector x(7);
        x << point.x, point.y, point.theta, point.getV(), point.getDelta(),
            point.getA(), point.getDeltaDot();
        if (k == 0 && ((x.array() < box.x_min.array()).any() ||
                       (x.array() > box.x_max.array()).any())) {
            throw std::invalid_argument(
                "Fixed initial state violates vehicle limits");
        }
        result.init_guess.x.emplace_back(
            x.cwiseMax(box.x_min).cwiseMin(box.x_max));
    }
    for (std::size_t k = 0; k < n_steps; ++k) {
        const auto& left = result.init_guess.x[k];
        const auto& right = result.init_guess.x[k + 1];
        const auto& box = boxes[k];
        const stc_SQP::Vector rate =
            (right.tail(2) - left.tail(2)) / pipe_result.delta_t[k];
        result.init_guess.u.emplace_back(
            rate.cwiseMax(box.u_min).cwiseMin(box.u_max));
    }
    PreprocessingToOcpConverter::TruncateCorridor(pipe_result, total_steps,
                                                  result);
    return result;
}

std::vector<PreprocessingToOcpConverter::SegmentBoundary>
PreprocessingToOcpConverter::InferSegmentBoundaries(
    const Path& original_path, const std::vector<TrajectoryPoint>& z_ref) {
    const int n_points = static_cast<int>(z_ref.size());
    std::vector<int> raw_sign(n_points, 0);
    for (int i = 0; i < n_points; ++i) {
        if (!z_ref[static_cast<std::size_t>(i)].hasV()) {
            continue;
        }
        const double v = z_ref[static_cast<std::size_t>(i)].getV();
        if (std::abs(v) > kVSignEps) {
            raw_sign[i] = (v > 0.0) ? 1 : -1;
        }
    }

    // 全零速度时退化为单段，方向符号从原始 Path 推断。
    bool all_zero = true;
    for (const int sign : raw_sign) {
        if (sign != 0) {
            all_zero = false;
            break;
        }
    }
    if (all_zero) {
        SegmentBoundary boundary;
        boundary.start_idx = 0;
        boundary.end_idx = n_points - 1;
        boundary.v_sign =
            PreprocessingToOcpConverter::InferVSign(original_path, z_ref);
        return {boundary};
    }

    std::vector<SegmentBoundary> boundaries;
    boundaries.reserve(z_ref.size());
    int current_sign = 0;
    int segment_start = 0;
    for (int i = 0; i < n_points; ++i) {
        const int sign = raw_sign[i];
        if (sign == 0) {
            // v=0 的转向补丁点合并到当前段中，不单独成段。
            continue;
        }
        if (current_sign == 0) {
            // 首个非零速度点：把前导零也纳入同一段
            current_sign = sign;
            segment_start = 0;
        } else if (sign == current_sign) {
            continue;
        } else {
            // 速度符号翻转，结束上一段并开始新段
            SegmentBoundary boundary;
            boundary.start_idx = segment_start;
            boundary.end_idx = i - 1;
            boundary.v_sign = static_cast<double>(current_sign);
            boundaries.push_back(boundary);
            current_sign = sign;
            segment_start = i - 1;
        }
    }
    if (current_sign != 0) {
        SegmentBoundary boundary;
        boundary.start_idx = segment_start;
        boundary.end_idx = n_points - 1;
        boundary.v_sign = static_cast<double>(current_sign);
        boundaries.push_back(boundary);
    }

    // 保证每段至少包含一个离散步；过短的段向左侧合并，左侧不存在则向右侧合并。
    for (std::size_t i = 0; i < boundaries.size();) {
        const int steps = boundaries[i].end_idx - boundaries[i].start_idx;
        if (steps < kMinStepsPerSegment) {
            if (i + 1 < boundaries.size()) {
                boundaries[i].end_idx = boundaries[i + 1].end_idx;
                boundaries.erase(boundaries.begin() + i + 1);
            } else if (i > 0) {
                boundaries[i - 1].end_idx = boundaries[i].end_idx;
                boundaries.erase(boundaries.begin() + i);
                continue;
            }
            // 只有一段且长度仍不足时无法继续合并，直接保留（输入已保证
            // n_points>=2）。
        }
        ++i;
    }
    return boundaries;
}

stc_SQP::StageSegment PreprocessingToOcpConverter::buildSegment(
    const PreprocessingPipelineResult& pipe_result,
    const SegmentBoundary& boundary, const Pose& goal) const {
    const int start = boundary.start_idx;
    const int end = boundary.end_idx;
    const int segment_steps = end - start;
    if (segment_steps <= 0) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::buildSegment: segment must contain "
            "at least one step, got [" +
            std::to_string(start) + ", " + std::to_string(end) + "]!!!");
    }
    const double v_sign = boundary.v_sign;
    if (std::abs(v_sign - 1.0) > 1e-12 && std::abs(v_sign + 1.0) > 1e-12) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::buildSegment: v_sign must be +1.0 "
            "or -1.0, got " +
            std::to_string(v_sign) + "!!!");
    }

    stc_SQP::StageSegment segment;
    segment.dynamics =
        std::make_shared<BicycleModelJerk>(vehicle_params_.wheelbase);
    segment.N = segment_steps;
    segment.dt = 0.0;  // dt_array 非空时优先使用 dt_array
    segment.dt_array.assign(pipe_result.delta_t.begin() + start,
                            pipe_result.delta_t.begin() + end);
    segment.v_sign = v_sign;

    // 状态增广后 nx=7, nu=2
    constexpr int kNx = 7, kNu = 2;
    segment.x_min = stc_SQP::Vector::Constant(kNx, -config_.pose_bound);
    segment.x_max = stc_SQP::Vector::Constant(kNx, config_.pose_bound);
    // 速度严格遵守挡位，倒车时车身加速度的上下界交换并取反。
    const nmpc_motion::Limits limits(vehicle_params_, config_);
    segment.x_min(3) = v_sign > 0 ? 0.0 : -limits.speed;
    segment.x_max(3) = v_sign > 0 ? limits.speed : 0.0;
    segment.x_min(4) = -limits.angle;
    segment.x_max(4) = limits.angle;
    segment.x_min(5) = v_sign > 0 ? -limits.braking : -limits.acceleration;
    segment.x_max(5) = v_sign > 0 ? limits.acceleration : limits.braking;
    segment.x_min(6) = -limits.rate;
    segment.x_max(6) = limits.rate;
    // 新控制量 [jerk, ddelta_dot] 的物理极限
    segment.u_min = (stc_SQP::Vector(kNu) << -config_.max_jerk,
                     -config_.max_steer_angular_accel)
                        .finished();
    segment.u_max = (stc_SQP::Vector(kNu) << config_.max_jerk,
                     config_.max_steer_angular_accel)
                        .finished();

    // 两端零速、零加速度与整步零跃度使停车区间内不产生位移。
    segment.constraints.reserve(1);
    segment.constraints.push_back(
        std::make_shared<IntervalConstraint>(limits, v_sign));
    segment.node_bounds.resize(segment_steps + 1);
    const auto& labels = pipe_result.interval_directions;
    const auto stopped = [&labels](int k) {
        return k >= 0 && static_cast<std::size_t>(k) < labels.size() &&
               labels[k] == 0;
    };
    for (int k = start; k <= end; ++k) {
        auto& box = segment.node_bounds[k - start];
        const bool arriving = stopped(k - 1), waiting = stopped(k);
        const bool seam = (k == start && start > 0) || k == end;
        if (arriving || waiting || seam) {
            box.x_min = segment.x_min;
            box.x_max = segment.x_max;
            box.x_min(3) = box.x_max(3) = 0.0;
            box.x_min(5) = box.x_max(5) = 0.0;
            if (!(arriving && waiting)) {
                box.x_min(6) = box.x_max(6) = 0.0;
            }
        }
        if (k < end && waiting) {
            box.u_min = segment.u_min;
            box.u_max = segment.u_max;
            box.u_min(0) = box.u_max(0) = 0.0;
            const auto& left = pipe_result.z_ref[k];
            const auto& right = pipe_result.z_ref[k + 1];
            if (left.getDelta() == right.getDelta() &&
                left.getDeltaDot() == 0.0 && right.getDeltaDot() == 0.0) {
                // 纯换挡的保持角窗口不允许产生额外打轮动作。
                box.x_min(6) = box.x_max(6) = 0.0;
                box.u_min(1) = box.u_max(1) = 0.0;
            }
        }
    }

    // 全部运动段和停驻段使用同一过程密度。末段没有额外强牵引。
    stc_SQP::Vector weights(kNx), control_weights(kNu), target(kNx);
    target << goal.x, goal.y, goal.theta, 0, 0, 0, 0;
    weights << config_.global_target_position_weight,
        config_.global_target_position_weight, config_.global_target_heading_weight,
        config_.interior_speed_weight, config_.interior_steer_weight,
        config_.control_effort_accel_weight, config_.control_effort_steer_rate_weight;
    control_weights << config_.smoothing_jerk_weight,
        config_.smoothing_steer_accel_weight;
    segment.cost = std::make_shared<RunningCost>(
        std::make_shared<stc_SQP::QuadraticTrackingCost>(
            target, weights.asDiagonal(), control_weights.asDiagonal(), 2));
    segment.stage_params.resize(static_cast<std::size_t>(segment_steps));
    for (int i = start; i < end; ++i) {
        stc_SQP::StageParameters sp;
        sp.p = stc_SQP::Vector::Zero(stc_SQP::STAGE_PARAM_DIM);
        sp.p(0) = static_cast<double>(i - start);
        sp.p(1) = pipe_result.z_ref[static_cast<std::size_t>(i)].theta;
        sp.p(2) = pipe_result.delta_t[static_cast<std::size_t>(i)];
        sp.p(3) = pipe_result.z_ref[static_cast<std::size_t>(i)].x;
        sp.p(4) = pipe_result.z_ref[static_cast<std::size_t>(i)].y;
        sp.p(5) = labels.empty() ? v_sign : labels[i];
        segment.stage_params[static_cast<std::size_t>(i - start)] =
            std::move(sp);
    }
    return segment;
}

void PreprocessingToOcpConverter::TruncateCorridor(
    const PreprocessingPipelineResult& pipe_result, int total_steps,
    Result& result) {
    result.static_corridor_C.resize(0, 0);
    result.static_corridor_d.resize(0);
    if (pipe_result.c_matrix.rows() == 0 || pipe_result.d_vector.size() == 0) {
        return;
    }
    const int n_points = total_steps + 1;
    if (pipe_result.c_matrix.rows() != pipe_result.d_vector.size()) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::TruncateCorridor: C_matrix rows (" +
            std::to_string(pipe_result.c_matrix.rows()) +
            ") must match d_vector size (" +
            std::to_string(pipe_result.d_vector.size()) + ")!!!");
    }
    if (pipe_result.c_matrix.rows() % n_points != 0) {
        throw std::invalid_argument(
            "PreprocessingToOcpConverter::TruncateCorridor: C_matrix rows (" +
            std::to_string(pipe_result.c_matrix.rows()) +
            ") is not divisible by z_ref point count (" +
            std::to_string(n_points) + ")!!!");
    }
    const int constraints_per_point = pipe_result.c_matrix.rows() / n_points;
    // constraints_per_point == 0 时等效于无走廊，truncated_rows 为
    // 0，跳过填充。
    const int truncated_rows = constraints_per_point * total_steps;
    if (truncated_rows > 0) {
        // StaticCorridorBuilder 产出的 C_matrix 只有 5
        // 列（x,y,theta,v,delta）， 状态增广后 OCP 状态维度为 7，
        // 需要补齐2列全零系数（走廊约束天然与新增的 a、ddelta 状态无关）。
        const int src_cols = static_cast<int>(pipe_result.c_matrix.cols());
        constexpr int kAugmentedNx = 7;
        stc_SQP::Matrix truncated =
            pipe_result.c_matrix.topRows(truncated_rows);
        if (src_cols < kAugmentedNx) {
            stc_SQP::Matrix padded =
                stc_SQP::Matrix::Zero(truncated_rows, kAugmentedNx);
            padded.leftCols(src_cols) = truncated;
            result.static_corridor_C = std::move(padded);
        } else {
            result.static_corridor_C = std::move(truncated);
        }
        result.static_corridor_d = pipe_result.d_vector.head(truncated_rows);
    }
}

double PreprocessingToOcpConverter::InferVSign(
    const Path& original_path, const std::vector<TrajectoryPoint>& z_ref) {
    // 优先从 z_ref 推断：SpeedProfilePlanner 基于弧长方向显式计算 v 的符号，
    // 语义比 Path 的几何启发式方向推断更精确。
    for (const auto& pt : z_ref) {
        if (pt.hasV() && std::abs(pt.getV()) > kVSignEps) {
            return pt.getV() > 0.0 ? 1.0 : -1.0;
        }
    }
    // z_ref 全零速度时 fallback 到原始 Path 的几何方向标注。
    for (const auto& maneuver : original_path.getManeuvers()) {
        if (maneuver.direction == Direction::FORWARD) {
            return 1.0;
        }
        if (maneuver.direction == Direction::BACKWARD) {
            return -1.0;
        }
    }
    return 1.0;
}
}  // namespace apa_post_processor
