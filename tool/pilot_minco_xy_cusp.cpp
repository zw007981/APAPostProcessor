// MINCO_XY cusp 邻域收敛机制 gating 先导实验（006 段 6-3/6-3R 交付 8）
//
// 用途：对真实数据集做多臂对照，判定候选机制能否把不可用求解变为可用。
// 当前轮（R3）= 判据良态等价重构：仅切换 `MincoXyConfig::feasibility_penalty_form`
// （0=比值形态＝既有默认，1=乘法形态），其余配置、初值、预算、碰撞模型全部
// 相同；上一轮（R1）= 初值构造的蠕行一致化（工具内实现，无生产代码依赖）。
//
// 每臂输出：求解状态/迭代/重启、初值与终态代价分解、违反峰值与定位、
// 交付门结论（收敛臂才可融化+过门），并按预登记的三分支判别器输出分支标签
// （收敛+过门 / 收敛+门因 κ/δ 类拒绝 / 不收敛）。判据预登记见
// docs/milestones/milestone-006/gating_cusp_mechanism.md 第 9 节。
//
// 第四轮（R5）= 换挡邻域几何前置重塑（交付 11）：在乘法形态基准上增加
// "重塑输入"机制臂（`multiform+reshape`），并逐邻域打印重塑报告；任一
// 触发侧不可行即记"机制不可行（显式失败）"、不进入求解臂。判据预登记见
// docs/milestones/milestone-006/gating_cusp_mechanism.md 第 11 节。
//
// 运行：./build/Release/apa_pilot_minco_xy_cusp [输出文件] [数据集...]
//       ./build/Release/apa_pilot_minco_xy_cusp --geometry-only [数据集...]
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_config.h"
#include "core/MINCO_XY/minco_xy_cusp_reshaper.h"
#include "core/MINCO_XY/minco_xy_delivery_gate.h"
#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
#include "core/MINCO_XY/minco_xy_maneuver_melter.h"
#include "core/MINCO_XY/minco_xy_maneuver_segmenter.h"
#include "core/MINCO_XY/minco_xy_solver.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "util/data_loader.hpp"
#include "util/path.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

using namespace apa_post_processor;

namespace {
// 生产口径的碰撞模型参数
constexpr int kHeadingSampleNum = 233;
constexpr int kInnerRowNum = 2;
constexpr int kOuterRowNum = 2;
// R1 机制参数（预登记值）：换挡邻域蠕行覆盖弧长 (m)
constexpr double kCuspCreepArc = 0.3;
constexpr const char* kDefaultDatasets[] = {
    "data/rub_park/data1.json", "data/mid_park/data3.json",
    "data/rub_park/data7.json", "data/long_park/data6.json"};

// 单臂面板记录
struct ArmRecord {
    std::string arm;
    int pieces{0};
    double duration{0.0};
    // 求解结果
    bool success{false};
    int status{0};
    int iterations{0};
    int restarts{0};
    double final_gradient_norm{0.0};
    std::string detail;
    // 初值/终值代价分解
    double initial_feasibility{0.0};
    double initial_total{0.0};
    double final_cost{0.0};
    double final_feasibility{0.0};
    // 违反峰值与定位
    double curvature_violation{0.0};
    double steer_rate_violation{0.0};
    double velocity_violation{0.0};
    int curvature_maneuver{-1};
    double curvature_tau{0.0};
    // 融化与交付门（仅收敛臂有效）
    bool melt_ok{false};
    int pruned{0};
    int dwell_windows{0};
    std::string melt_detail;
    bool gate_passed{false};
    double gate_intrusion{0.0};
    std::string gate_detail;
    // 预登记三分支标签
    std::string branch;
};

std::string ShortName(const std::string& path) {
    std::string name = path;
    const std::size_t slash = name.find_last_of('/');
    if (slash != std::string::npos) {
        name = name.substr(slash + 1);
    }
    const std::size_t dot = name.find_last_of('.');
    if (dot != std::string::npos) {
        name = name.substr(0, dot);
    }
    return name;
}

// 与编排入口同口径的运动学派生（`PostProcessor::DeriveKinematicsConfig`
// 为 protected，工具侧按同一规则复算）
MincoXyConfig BuildConfig(const VehicleParams& vehicle_params) {
    MincoXyConfig config;
    config.wheelbase = vehicle_params.wheelbase;
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    config.max_acceleration =
        std::min(vehicle_params.max_accel, std::abs(vehicle_params.max_decel));
    config.max_accel = vehicle_params.max_accel;
    config.max_decel = vehicle_params.max_decel;
    return config;
}

// 折线累计弧长
std::vector<double> CumulativeArc(const std::vector<TrajectoryPoint>& points) {
    std::vector<double> cumulative(points.size(), 0.0);
    for (std::size_t i = 1; i < points.size(); ++i) {
        cumulative[i] = cumulative[i - 1] +
                        std::hypot(points[i].x - points[i - 1].x,
                                   points[i].y - points[i - 1].y);
    }
    return cumulative;
}

// 在折线上按累计弧长线性插值（与分段器同口径）
Eigen::Vector2d InterpolateAtArc(const std::vector<TrajectoryPoint>& points,
                                 const std::vector<double>& cumulative,
                                 double target_arc) {
    if (points.empty()) {
        return Eigen::Vector2d(0.0, 0.0);
    }
    if (target_arc <= 0.0) {
        return Eigen::Vector2d(points.front().x, points.front().y);
    }
    const double total = cumulative.back();
    if (target_arc >= total || total <= 0.0) {
        return Eigen::Vector2d(points.back().x, points.back().y);
    }
    const auto upper = std::lower_bound(cumulative.begin(), cumulative.end(),
                                        target_arc);
    const std::size_t index =
        static_cast<std::size_t>(upper - cumulative.begin());
    const double arc_begin = cumulative[index - 1];
    const double segment = cumulative[index] - arc_begin;
    const double ratio =
        (segment > 0.0) ? (target_arc - arc_begin) / segment : 0.0;
    return Eigen::Vector2d(points[index - 1].x +
                               ratio * (points[index].x - points[index - 1].x),
                           points[index - 1].y +
                               ratio * (points[index].y - points[index - 1].y));
}


struct GuessSummary {
    int pieces{0};
    double duration{0.0};
};

GuessSummary SummarizeGuess(const MincoXySegmentResult& estimate) {
    GuessSummary summary;
    for (const MincoXyManeuverEstimate& maneuver : estimate.maneuvers) {
        summary.pieces += static_cast<int>(maneuver.waypoints.size()) + 1;
        summary.duration += maneuver.duration;
    }
    return summary;
}


// 工具侧按分段器契约重建初值轨迹并累计可行性罚，返回系数梯度范数
// （§9 的强度指标：两形态用同一重建口径，故可直接比较）
double InitialCoefficientGradientNorm(const MincoXySegmentResult& estimate,
                                      const MincoXyConfig& config) {
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(estimate.maneuvers.size());
    for (const MincoXyManeuverEstimate& maneuver : estimate.maneuvers) {
        MincoXyManeuverInput input;
        input.num_pieces = static_cast<int>(maneuver.waypoints.size()) + 1;
        input.duration = maneuver.duration;
        input.direction_sign = maneuver.direction_sign;
        input.waypoints = maneuver.waypoints;
        inputs.push_back(std::move(input));
    }
    MincoXyTrajectory trajectory(config.creep_speed);
    trajectory.setTrajectory(estimate.start, estimate.end, estimate.gear_points,
                             inputs);
    const MincoXyFeasibilityPenalty penalty(config);
    const MincoXyFeasibilityResult accumulated = penalty.accumulate(trajectory);
    double squared = 0.0;
    for (const MincoXyCoeffMatrix& block : accumulated.gradients.x) {
        squared += block.squaredNorm();
    }
    for (const MincoXyCoeffMatrix& block : accumulated.gradients.y) {
        squared += block.squaredNorm();
    }
    return std::sqrt(squared);
}

// 逐点逐字段比较两条路径是否逐位一致（重塑恒等性核查用）
bool PathsBitwiseEqual(const Path& lhs, const Path& rhs) {
    if (lhs.numManeuvers() != rhs.numManeuvers()) {
        return false;
    }
    for (std::size_t i = 0; i < lhs.numManeuvers(); ++i) {
        const Maneuver& a = lhs.getManeuvers()[i];
        const Maneuver& b = rhs.getManeuvers()[i];
        if (a.direction != b.direction || a.points.size() != b.points.size()) {
            return false;
        }
        for (std::size_t k = 0; k < a.points.size(); ++k) {
            if (a.points[k].x != b.points[k].x ||
                a.points[k].y != b.points[k].y ||
                a.points[k].theta != b.points[k].theta) {
                return false;
            }
        }
    }
    return true;
}

// 航向差归一化到 (-π, π]
double WrapAngle(double angle) {
    angle = std::remainder(angle, 2.0 * M_PI);
    return angle;
}

// 单侧换挡邻域的折线几何统计。窗口口径与 gating 文档 7.3 节的差商测量
// 一致：从 cusp 向外逐边累计弧长，只取累计弧长不超过 probe_arc 的边；
// 差商 |Δθ|/弦长是局部曲率峰值的**下限**估计（|Δθ| ≤ 弧长×局部 κ 峰值、
// 弦长 ≤ 弧长）
struct CuspSideGeometry {
    // 窗口实际覆盖弧长 (m)
    double arc{0.0};
    // 窗口内沿行驶方向的累计航向变化 (rad)
    double turn{0.0};
    // 窗口两端点弦长 (m)
    double chord{0.0};
    // 平均曲率 |turn|/chord (1/m)：端点对可驱动性的首要指标
    double mean_kappa{0.0};
    // 端点对的最小可行曲率 2·sin(|turn|/2)/chord (1/m)：有限曲率曲线
    // 能连接该端点对的充要条件即该值不超过曲率上限
    double arc_kappa{0.0};
    // 逐边差商峰值 (1/m) 及其距 cusp 的弧距 (m)
    double peak{0.0};
    double peak_arc{0.0};
};

// 测量 cusp 单侧邻域：front_side=true 时 points 为 cusp 前侧 maneuver
// （末点为 cusp），否则为后侧 maneuver（首点为 cusp）
CuspSideGeometry MeasureCuspSide(const std::vector<TrajectoryPoint>& points,
                                 bool front_side, double probe_arc) {
    CuspSideGeometry stats;
    const std::size_t count = points.size();
    if (count < 2) {
        return stats;
    }
    const std::size_t cusp_index = front_side ? (count - 1) : 0;
    std::size_t outer_index = cusp_index;
    double local_arc = 0.0;
    for (std::size_t k = 1; k < count; ++k) {
        // a→b 沿行驶方向；front 侧 a 在外、b 靠 cusp，back 侧相反
        const std::size_t a = front_side ? (count - 1 - k) : (k - 1);
        const std::size_t b = front_side ? (count - k) : k;
        const double step = std::hypot(points[b].x - points[a].x,
                                       points[b].y - points[a].y);
        if (step <= 1e-9) {
            continue;
        }
        local_arc += step;
        if (local_arc > probe_arc) {
            break;
        }
        const double turn = WrapAngle(points[b].theta - points[a].theta);
        stats.turn += turn;
        stats.arc = local_arc;
        outer_index = front_side ? a : b;
        const double quotient = std::abs(turn) / step;
        if (quotient > stats.peak) {
            stats.peak = quotient;
            stats.peak_arc = local_arc;
        }
    }
    stats.chord = std::hypot(points[outer_index].x - points[cusp_index].x,
                             points[outer_index].y - points[cusp_index].y);
    stats.mean_kappa =
        (stats.chord > 1e-9) ? std::abs(stats.turn) / stats.chord : 0.0;
    stats.arc_kappa = (stats.chord > 1e-9)
                          ? 2.0 * std::sin(0.5 * std::abs(stats.turn)) /
                                stats.chord
                          : 0.0;
    return stats;
}

// 前端路径换挡邻域几何诊断：逐 cusp × 逐侧打印多档探针窗口的统计（累计
// 航向变化/弦长/弧一致曲率/差商峰值及峰位），并给出全局差商峰值与转向上限
// 之比（gating 文档 7.3 节）。弧一致曲率 2·sin(|turn|/2)/chord 是端点对
// 能被 |κ| ≤ c 曲线连接的下界（不超过曲率上限才可行），随探针弧长变化
// 给出"扩窗能否可行"的趋势
void PrintCuspGeometryDiagnostic(std::ostream& stream, const Path& path,
                                 const VehicleParams& vehicle_params,
                                 const std::vector<double>& probe_arcs) {
    const double kappa_max =
        std::tan(vehicle_params.max_steer_angle) / vehicle_params.wheelbase;
    const auto& maneuvers = path.getManeuvers();
    stream << "  geometry: kappa_max=" << std::fixed << std::setprecision(4)
           << kappa_max << " wheelbase=" << vehicle_params.wheelbase
           << " max_steer=" << vehicle_params.max_steer_angle << "\n";
    double worst = 0.0;
    int worst_index = -1;
    for (std::size_t i = 1; i < maneuvers.size(); ++i) {
        const auto emit_side = [&](const char* side,
                                   const std::vector<TrajectoryPoint>& points,
                                   bool front_side, double maneuver_length) {
            stream << "    gear=" << i << " side=" << side
                   << " len=" << maneuver_length << "\n";
            for (const double probe : probe_arcs) {
                const CuspSideGeometry stats =
                    MeasureCuspSide(points, front_side, probe);
                stream << "      w=" << std::setprecision(3) << stats.arc
                       << " turn=" << std::setprecision(5) << stats.turn
                       << " chord=" << stats.chord
                       << " karc=" << stats.arc_kappa << " ratio="
                       << (kappa_max > 0.0 ? stats.arc_kappa / kappa_max : 0.0)
                       << " peak=" << stats.peak << "@" << stats.peak_arc
                       << "\n";
                if (stats.peak > worst) {
                    worst = stats.peak;
                    worst_index = static_cast<int>(i);
                }
            }
        };
        emit_side("front", maneuvers[i - 1].points, true,
                  maneuvers[i - 1].length());
        emit_side("back", maneuvers[i].points, false, maneuvers[i].length());
    }
    stream << "  geometry: frontend_max_kappa=" << worst
           << " (gear=" << worst_index << ", ratio_to_limit="
           << (kappa_max > 0.0 ? worst / kappa_max : 0.0) << ")\n";
}

// 预登记三分支标签：收敛+过门 → A；收敛+门因 κ/δ 类拒绝 → B；其余门拒 → B'；
// 不收敛 → C
std::string ClassifyBranch(const ArmRecord& record) {
    if (!record.success) {
        return "C(不收敛)";
    }
    if (!record.melt_ok) {
        return "C(融化失败)";
    }
    if (record.gate_passed) {
        return "A(收敛+过门)";
    }
    const bool geometry_rejection =
        record.gate_detail.find("转向速率") != std::string::npos ||
        record.gate_detail.find("前轮转角") != std::string::npos ||
        record.gate_detail.find("侧向加速度") != std::string::npos;
    return geometry_rejection ? "B(收敛+门因 κ/δ 类拒绝)" : "B'(收敛+其他门拒)";
}

ArmRecord RunArm(const std::string& arm, const MincoXySegmentResult& estimate,
                 const GridMap& grid_map,
                 const VehicleFootprintModel& footprint_model,
                 const MincoXyConfig& config, const TrajectoryPoint& goal) {
    ArmRecord record;
    record.arm = arm;
    const GuessSummary guess = SummarizeGuess(estimate);
    record.pieces = guess.pieces;
    record.duration = guess.duration;
    const ESDFMap esdf_map(grid_map);
    MincoXySolver solver(config);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map, footprint_model);
    record.success = result.success;
    record.status = static_cast<int>(result.status);
    record.iterations = result.lbfgs_iterations;
    record.restarts = result.lbfgs_restarts;
    record.final_gradient_norm = result.final_gradient_norm;
    record.detail = result.failure_detail;
    record.final_cost = result.final_cost;
    record.final_feasibility = result.cost_breakdown.feasibility_penalty;
    record.curvature_violation = result.violations.curvature.max_violation;
    record.steer_rate_violation = result.violations.steer_rate.max_violation;
    record.velocity_violation = result.violations.velocity.max_violation;
    record.curvature_maneuver = result.violations.curvature.maneuver_index;
    record.curvature_tau = result.violations.curvature.tau_norm;
    if (!result.evaluation_trace.empty()) {
        const MincoXyCostBreakdown& initial =
            result.evaluation_trace.front().breakdown;
        record.initial_total = initial.total;
        record.initial_feasibility = initial.feasibility_penalty;
    }
    if (result.success) {
        const MincoXyManeuverMelter melter(config);
        const MincoXyMeltResult melt = melter.melt(result);
        record.melt_ok = melt.failure_detail.empty() && !melt.trajectory.empty();
        record.melt_detail = melt.failure_detail;
        record.pruned = melt.removed_count;
        record.dwell_windows = static_cast<int>(melt.dwell_windows.size());
        if (record.melt_ok) {
            MincoXyDeliveryGate gate(config, MincoXyDeliveryGateConfig{});
            const MincoXyDeliveryGateResult gate_result = gate.validate(
                melt.trajectory, melt.dwell_windows, goal, esdf_map,
                footprint_model);
            record.gate_passed = gate_result.passed;
            record.gate_intrusion = gate_result.max_intrusion_depth;
            for (const std::string& failure : gate_result.failures) {
                record.gate_detail += failure + "; ";
            }
        }
    }
    record.branch = ClassifyBranch(record);
    return record;
}

std::string FormatArm(const ArmRecord& record) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4);
    stream << "  arm=" << std::setw(15) << std::left << record.arm << std::right
           << " pieces=" << record.pieces << " duration=" << record.duration
           << "\n";
    stream << "    result: success=" << (record.success ? "yes" : "no")
           << " status=" << record.status << " iter=" << record.iterations
           << " restarts=" << record.restarts << " grad_norm="
           << std::setprecision(3) << record.final_gradient_norm
           << std::setprecision(6) << "\n";
    stream << "    initial: feas=" << record.initial_feasibility
           << " total=" << record.initial_total << "\n";
    stream << "    final:   cost=" << record.final_cost
           << " feas=" << record.final_feasibility << "\n";
    stream << "    violation: kappa=" << record.curvature_violation
           << " steer_rate=" << record.steer_rate_violation
           << " velocity=" << record.velocity_violation
           << " (kappa@maneuver=" << record.curvature_maneuver
           << " tau=" << record.curvature_tau << ")\n";
    if (record.melt_ok) {
        stream << "    melt: pruned=" << record.pruned
               << " dwell_windows=" << record.dwell_windows << "\n";
        stream << "    gate: passed=" << (record.gate_passed ? "yes" : "no")
               << " intrusion=" << record.gate_intrusion << "\n";
        if (!record.gate_detail.empty()) {
            stream << "      gate_detail=\"" << record.gate_detail << "\"\n";
        }
    } else if (!record.melt_detail.empty()) {
        stream << "    melt: failed=\"" << record.melt_detail << "\"\n";
    }
    stream << "    branch=" << record.branch << "\n";
    if (!record.detail.empty()) {
        stream << "    detail=\"" << record.detail << "\"\n";
    }
    return stream.str();
}

int RunPilot(const std::vector<std::string>& datasets,
             const std::string& output_file, bool geometry_only) {
    std::ofstream output;
    if (!geometry_only) {
        output.open(output_file);
        if (!output.is_open()) {
            std::cerr << "输出文件无法写入：" << output_file << std::endl;
            return 1;
        }
    }
    const auto emit = [&output, geometry_only](const std::string& line) {
        if (!geometry_only) {
            output << line;
        }
        std::cout << line;
    };
    if (geometry_only) {
        emit("MINCO_XY 换挡邻域几何诊断（只测量，不求解；判据不适用）\n");
        emit("窗口口径：距 cusp 累计弧长不超过 0.3 m 的折线边；差商为曲率\n");
        emit("峰值的下限估计（见 gating 文档 7.3 节）\n\n");
    } else {
        emit("MINCO_XY cusp 邻域收敛机制 gating 先导实验\n");
    emit("R5 臂：multiform + reshape（换挡邻域几何前置重塑输入），"
         "判据见 gating 文档第 11 节\n");
        emit("R3 臂：仅切换 feasibility_penalty_form（0=比值形态 / 1=乘法形态），"
             "其余同配置\n");
        emit("R1 臂：初值构造的蠕行一致化（工具内实现，cusp_creep_arc=0.3 m）\n");
        emit("配置：creep=0.05、其余默认；碰撞模型 233/2/2；判据见 gating 文档第 9 节\n\n");
    }
    for (const std::string& dataset : datasets) {
        emit("dataset=" + dataset + " (" + ShortName(dataset) + ")\n");
        ::apa::post_processor::OptimizeRequest request;
        if (DataLoader::LoadProtoFromJsonFile(dataset, request) !=
            LoadResult::SUCCESS) {
            emit("  数据集加载失败\n\n");
            continue;
        }
        const VehicleParams vehicle_params =
            VehicleParams::FromProto(request.vehicle());
        const Path path = Path::FromProto(request.initial_path());
        const GridMap grid_map = GridMap::FromProto(request.environment());
        const VehicleFootprintModel footprint_model(
            vehicle_params, kHeadingSampleNum, kInnerRowNum, kOuterRowNum);
        const TrajectoryPoint goal = path.back();
        const MincoXyConfig config = BuildConfig(vehicle_params);
        MincoXyManeuverSegmenter segmenter(config);
        {
            std::ostringstream geometry;
            PrintCuspGeometryDiagnostic(geometry, path, vehicle_params,
                                        {kCuspCreepArc, 0.6, 1.2, 2.4});
            emit(geometry.str());
        }
        if (geometry_only) {
            emit("\n");
            continue;
        }
        const MincoXySegmentResult baseline = segmenter.segment(path);
        // 强度指标：两形态在**同一初值**上的系数梯度范数
        MincoXyConfig multiplicative_config = config;
        multiplicative_config.feasibility_penalty_form = 1;
        std::ostringstream strength;
        strength << std::scientific << std::setprecision(3)
                 << "  strength: init_grad_norm(ratio)="
                 << InitialCoefficientGradientNorm(baseline, config)
                 << " init_grad_norm(multiplicative)="
                 << InitialCoefficientGradientNorm(baseline,
                                                   multiplicative_config)
                 << "\n";
        emit(strength.str());
        // R5 机制臂前置：换挡邻域几何前置重塑（交付 11）；任一触发侧
        // 不可行即显式失败，不进入求解臂（判据见 gating 文档第 11 节）
        const ESDFMap reshape_esdf_map(grid_map);
        const MincoXyCuspReshaper reshaper(config);
        const MincoXyReshapeResult reshape_result =
            reshaper.reshape(path, reshape_esdf_map, footprint_model);
        {
            std::ostringstream reshape;
            reshape << std::fixed << std::setprecision(4)
                    << "  reshape: applied="
                    << (reshape_result.applied ? "yes" : "no")
                    << " success=" << (reshape_result.success ? "yes" : "no")
                    << " windows=" << reshape_result.windows.size()
                    << " identity_check="
                    << (PathsBitwiseEqual(path, reshape_result.path) ? "bitwise"
                                                                     : "changed")
                    << "\n";
            for (const MincoXyReshapeWindowInfo& window :
                 reshape_result.windows) {
                reshape << "    gear=" << window.gear_index
                        << (window.front_side ? " front" : " back")
                        << " trigger=" << window.trigger_peak_ratio
                        << " w=" << window.window_arc
                        << " steps=" << window.expansion_steps
                        << " karc_ratio=" << window.window_kappa_ratio
                        << " reshaped=" << (window.reshaped ? "yes" : "no")
                        << " achieved=" << window.achieved_peak_ratio
                        << " dev=" << window.max_deviation << "\n";
                if (!window.failure_detail.empty()) {
                    reshape << "      fail=\"" << window.failure_detail
                            << "\"\n";
                }
            }
            emit(reshape.str());
        }
        const bool reshape_usable =
            reshape_result.success && reshape_result.applied;
        if (!reshape_result.success) {
            emit("  reshape_verdict: 机制不可行（显式失败）——按 gating 文档"
                 "第 11 节，该数据集 P1/P2 均不命中，登记为前端回流证据\n");
        } else if (!reshape_result.applied) {
            emit("  reshape_verdict: 无触发邻域（输入逐位保留），机制臂与"
                 "基准臂等价\n");
        } else {
            emit("  reshape_verdict: 重塑可施加（机制臂照常求解）\n");
        }
        const ArmRecord arm_a =
            RunArm("baseline", baseline, grid_map, footprint_model, config, goal);
        const ArmRecord arm_ratio = RunArm("ratio_explicit", baseline, grid_map,
                                           footprint_model, config, goal);
        const ArmRecord arm_mult =
            RunArm("multiform", baseline, grid_map, footprint_model,
                   multiplicative_config, goal);
        emit(FormatArm(arm_a));
        emit(FormatArm(arm_ratio));
        emit(FormatArm(arm_mult));
        if (reshape_usable) {
            const MincoXySegmentResult reshaped_estimate =
                segmenter.segment(reshape_result.path);
            const ArmRecord arm_reshape =
                RunArm("multiform+reshape", reshaped_estimate, grid_map,
                       footprint_model, multiplicative_config, goal);
            emit(FormatArm(arm_reshape));
            if (arm_a.final_feasibility > 0.0) {
                std::ostringstream ratio;
                ratio << std::fixed << std::setprecision(6)
                      << "  ratio: final_feas(reshape/A)="
                      << (arm_reshape.final_feasibility /
                          arm_a.final_feasibility)
                      << "\n";
                emit(ratio.str());
            }
        }
        if (arm_a.initial_feasibility > 0.0) {
            std::ostringstream ratio;
            ratio << std::fixed << std::setprecision(6)
                  << "  ratio: final_feas(mult/A)="
                  << (arm_a.final_feasibility > 0.0
                          ? arm_mult.final_feasibility /
                                arm_a.final_feasibility
                          : 0.0)
                  << "\n";
            emit(ratio.str());
        }
        emit("\n");
    }
    output.close();
    std::cout << "先导实验结果已写入 " << output_file << std::endl;
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    // --geometry-only：只跑邻域几何诊断并打印到 stdout（设计阶段测量用，
    // 不求解、不套用 gating 判据）
    bool geometry_only = false;
    int arg_start = 1;
    if (argc > 1 && std::string(argv[1]) == "--geometry-only") {
        geometry_only = true;
        arg_start = 2;
    }
    const std::string output_file =
        (argc > arg_start && !geometry_only) ? argv[arg_start]
                                            : "gating_cusp_mechanism.txt";
    std::vector<std::string> datasets;
    for (int i = geometry_only ? arg_start : arg_start + 1; i < argc; ++i) {
        datasets.emplace_back(argv[i]);
    }
    if (datasets.empty()) {
        for (const char* dataset : kDefaultDatasets) {
            datasets.emplace_back(dataset);
        }
    }
    return RunPilot(datasets, output_file, geometry_only);
}
