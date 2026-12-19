// MINCO_XY 先导实验：修剪后再求解 vs 直接求解
//
// 用途：在投入 004 其余交付物之前，用最小成本判定"输入路径先按既有
// topology_cleaner 两遍约定修剪、再交给 MINCO_XY 求解"是否能让真实数据
// 集（data1，003 实测初值可行性罚约 3.6e9 的最坏组）从"求解不可用"变为
// "求解可用"，从而判定 004 第 6 项（四数据集交付门验收）是否可达。
//
// 判据在实验前已预登记于 docs/milestones/milestone-004/pilot_prune_solve.md，
// 本工具只负责产出同口径诊断面板，不做任何结论解释。
//
// 运行：./build/Release/apa_pilot_minco_xy_prune [输出文件] [数据集 JSON...]
// 默认数据集：data/rub_park/data1.json（003 实测最坏组）
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_config.h"
#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
#include "core/MINCO_XY/minco_xy_maneuver_segmenter.h"
#include "core/MINCO_XY/minco_xy_solver.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "util/data_loader.hpp"
#include "util/path.h"
#include "util/topology_cleaner.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

using namespace apa_post_processor;

namespace {
// 先导实验固定配置：与 003 sweep 报告中最坏组的配置一致
constexpr double kCreepSpeed = 0.24;
constexpr double kEpsilonG = 1e-3;
constexpr const char* kDefaultDatasets[] = {"data/rub_park/data1.json"};

// 单臂结果：与 003 sweep 报告同口径的诊断面板
struct PilotRecord {
    // 臂名（direct / pruned）
    std::string arm;
    // 数据集短名
    std::string dataset;
    // 求解状态
    bool success{false};
    int status{0};
    std::string detail;
    int iterations{0};
    int restarts{0};
    double final_gradient_norm{0.0};
    // 代价分解（初值与终值并列）
    double total_cost{0.0};
    double jerk_energy{0.0};
    double time_regularization{0.0};
    double feasibility_penalty{0.0};
    double esdf_penalty{0.0};
    double initial_total_cost{0.0};
    double initial_feasibility_penalty{0.0};
    double initial_jerk_energy{0.0};
    // 违反峰值（终态轨迹存在时才有效）
    double curvature_violation{0.0};
    double steer_rate_violation{0.0};
    double velocity_violation{0.0};
    // 规模与质量
    int path_maneuvers{0};
    int maneuvers{0};
    int pieces{0};
    double path_length{0.0};
    double duration{0.0};
    double terminal_position_error{0.0};
    double terminal_heading_error_deg{0.0};
};

// 构造数据集对应的求解配置（与 003 sweep 的口径一致）
MincoXyConfig BuildConfig(const VehicleParams& vehicle_params) {
    MincoXyConfig config;
    config.creep_speed = kCreepSpeed;
    config.epsilon_g = kEpsilonG;
    config.wheelbase = vehicle_params.wheelbase;
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    config.max_acceleration = vehicle_params.max_accel;
    return config;
}

// 输入路径逐段几何：弦长（=相邻换挡点距离，即修剪判据一的口径）与折线弧长
// 用于核实"修剪是否有可修剪对象"，避免出现两臂完全相同的无效对照
std::string FormatPathGeometry(const Path& path) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4);
    int index = 0;
    double min_chord = std::numeric_limits<double>::max();
    for (const Maneuver& maneuver : path.getManeuvers()) {
        const auto& points = maneuver.points;
        if (points.empty()) {
            ++index;
            continue;
        }
        double polyline = 0.0;
        for (std::size_t i = 1; i < points.size(); ++i) {
            const double dx = points[i].x - points[i - 1].x;
            const double dy = points[i].y - points[i - 1].y;
            polyline += std::sqrt(dx * dx + dy * dy);
        }
        const double dx = points.back().x - points.front().x;
        const double dy = points.back().y - points.front().y;
        const double chord = std::sqrt(dx * dx + dy * dy);
        min_chord = std::min(min_chord, chord);
        stream << "      maneuver[" << index << "] points=" << points.size()
               << " arc=" << polyline << " chord=" << chord << "]\n";
        ++index;
    }
    stream << "      min_chord=" << min_chord << "（修剪判据一阈值="
           << MincoXyConfig{}.melt_gear_distance_threshold << "）\n";
    return stream.str();
}

// 求解单臂并汇总诊断
PilotRecord RunArm(const std::string& arm, const std::string& dataset_name,
                   const Path& path, const GridMap& grid_map,
                   const VehicleFootprintModel& footprint_model,
                   const MincoXyConfig& base_config) {
    PilotRecord record;
    record.arm = arm;
    record.dataset = dataset_name;
    MincoXyConfig config = base_config;
    if (arm == "ablated") {
        // 诊断消融臂：关闭曲率与转向速率罚，用于判定"cusp 邻域 κ/δ̇ 病态"
        // 是否为阻塞项（不作为预登记判据的输入）
        config.weight_curvature = 0.0;
        config.weight_steer_rate = 0.0;
    }
    record.path_maneuvers = static_cast<int>(path.numManeuvers());
    record.path_length = path.length();
    const ESDFMap esdf_map(grid_map);
    MincoXyManeuverSegmenter segmenter(config);
    const MincoXySegmentResult estimate = segmenter.segment(path);
    MincoXySolver solver(config);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map, footprint_model);
    record.success = result.success;
    record.status = static_cast<int>(result.status);
    record.detail = result.failure_detail;
    record.iterations = result.lbfgs_iterations;
    record.restarts = result.lbfgs_restarts;
    record.final_gradient_norm = result.final_gradient_norm;
    record.total_cost = result.final_cost;
    record.jerk_energy = result.cost_breakdown.jerk_energy;
    record.time_regularization = result.cost_breakdown.time_regularization;
    record.feasibility_penalty = result.cost_breakdown.feasibility_penalty;
    record.esdf_penalty = result.cost_breakdown.esdf_penalty;
    record.curvature_violation = result.violations.curvature.max_violation;
    record.steer_rate_violation = result.violations.steer_rate.max_violation;
    record.velocity_violation = result.violations.velocity.max_violation;
    record.maneuvers = static_cast<int>(result.durations.size());
    for (const double duration : result.durations) {
        record.duration += duration;
    }
    record.terminal_position_error = result.terminal_position_error;
    record.terminal_heading_error_deg = result.terminal_heading_error_deg;
    if (!result.evaluation_trace.empty()) {
        const MincoXyCostBreakdown& initial =
            result.evaluation_trace.front().breakdown;
        record.initial_total_cost = initial.total;
        record.initial_jerk_energy = initial.jerk_energy;
        record.initial_feasibility_penalty = initial.feasibility_penalty;
    }
    if (result.trajectory.has_value()) {
        const MincoXyTrajectory& trajectory = result.trajectory.value();
        for (int i = 0; i < trajectory.numManeuvers(); ++i) {
            record.pieces += trajectory.numPieces(i);
        }
    }
    return record;
}

std::string FormatRecord(const PilotRecord& record) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4);
    stream << "arm=" << std::setw(7) << std::left << record.arm << std::right
           << " dataset=" << record.dataset
           << " success=" << (record.success ? "yes" : "no")
           << " status=" << record.status
           << " iter=" << record.iterations << " restarts=" << record.restarts
           << " grad_norm=" << std::setprecision(3)
           << record.final_gradient_norm << std::setprecision(4) << "\n";
    stream << "    path[maneuvers=" << record.path_maneuvers
           << " length=" << record.path_length
           << "] solved[maneuvers=" << record.maneuvers
           << " pieces=" << record.pieces << " duration=" << record.duration
           << "]\n";
    stream << "    cost[jerk=" << std::setprecision(6) << record.jerk_energy
           << " time=" << record.time_regularization
           << " feas=" << record.feasibility_penalty
           << " esdf=" << record.esdf_penalty << "] total=" << record.total_cost
           << "\n";
    stream << "    initial[cost=" << record.initial_total_cost
           << " jerk=" << record.initial_jerk_energy
           << " feas=" << record.initial_feasibility_penalty << "]\n";
    stream << "    violation[kappa=" << std::setprecision(4)
           << record.curvature_violation
           << " steer_rate=" << record.steer_rate_violation
           << " velocity=" << record.velocity_violation
           << "] terminal[pos_err=" << record.terminal_position_error
           << " heading_err_deg=" << record.terminal_heading_error_deg
           << "]";
    if (!record.detail.empty()) {
        stream << "\n    detail=" << record.detail;
    }
    stream << "\n";
    return stream.str();
}

// 既有拓扑清理两遍约定：剔除废段（UNKNOWN）、同向合并、方向相反段不合并
Path PrunePath(const Path& path, int* before, int* after) {
    Path pruned = path;
    auto& maneuvers = pruned.getManeuvers();
    *before = static_cast<int>(maneuvers.size());
    const TopologyCleanupConfig cleanup_config;
    ClassifyAndResetManeuvers(maneuvers, cleanup_config);
    pruned = ReconstructPath(maneuvers);
    *after = static_cast<int>(pruned.numManeuvers());
    return pruned;
}

int RunPilot(const std::vector<std::string>& datasets,
             const std::string& output_file) {
    std::vector<PilotRecord> records;
    std::vector<std::string> notes;
    std::ostringstream output_geometry;
    for (const std::string& dataset : datasets) {
        ::apa::post_processor::OptimizeRequest request;
        if (DataLoader::LoadProtoFromJsonFile(dataset, request) !=
            LoadResult::SUCCESS) {
            std::cerr << "数据集加载失败：" << dataset << std::endl;
            continue;
        }
        const VehicleParams vehicle_params =
            VehicleParams::FromProto(request.vehicle());
        const Path path = Path::FromProto(request.initial_path());
        const GridMap grid_map = GridMap::FromProto(request.environment());
        const VehicleFootprintModel footprint_model(vehicle_params, 233, 2, 4);
        std::string name = dataset;
        const std::size_t slash = name.find_last_of('/');
        if (slash != std::string::npos) {
            name = name.substr(slash + 1);
        }
        const MincoXyConfig config = BuildConfig(vehicle_params);
        std::cout << name << " 输入路径逐段几何：\n"
                  << FormatPathGeometry(path);
        output_geometry << name << " 输入路径逐段几何：\n"
                        << FormatPathGeometry(path);
        records.push_back(RunArm("direct", name, path, grid_map,
                                 footprint_model, config));
        int before = 0;
        int after = 0;
        const Path pruned = PrunePath(path, &before, &after);
        std::ostringstream note;
        note << name << ": 修剪前 maneuvers=" << before
             << " 修剪后 maneuvers=" << after
             << " 弧长 " << std::setprecision(4) << path.length() << " -> "
             << pruned.length();
        if (after == before) {
            note << "\n    警告：修剪为无效操作（段数未变），pruned 臂与 "
                    "direct 臂等价，本对照不构成对修剪假设的有效检验";
        }
        notes.push_back(note.str());
        records.push_back(RunArm("pruned", name, pruned, grid_map,
                                 footprint_model, config));
        records.push_back(RunArm("ablated", name, path, grid_map,
                                 footprint_model, config));
    }
    std::ofstream output(output_file);
    if (!output.is_open()) {
        std::cerr << "输出文件无法写入：" << output_file << std::endl;
        return 1;
    }
    output << "MINCO_XY 先导实验：修剪后再求解 vs 直接求解\n";
    output << "配置：creep_speed=" << kCreepSpeed << " epsilon_g=" << kEpsilonG
           << "（其余为 MincoXyConfig 默认值，车辆参数取自数据集）\n"
           << "臂：direct=原始路径直接求解；pruned=既有拓扑清理后求解；"
              "ablated=关闭曲率/转向速率罚的诊断消融（不参与预登记判据）\n\n";
    output << output_geometry.str() << "\n";
    for (const std::string& note : notes) {
        output << note << "\n";
        std::cout << note << "\n";
    }
    output << "\n";
    for (const PilotRecord& record : records) {
        output << FormatRecord(record);
        std::cout << FormatRecord(record);
    }
    output.close();
    std::cout << "先导实验结果已写入 " << output_file << std::endl;
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
        positional.emplace_back(argv[i]);
    }
    const std::string output_file = positional.empty()
                                        ? "pilot_minco_xy_prune.txt"
                                        : positional.front();
    std::vector<std::string> datasets;
    for (std::size_t i = 1; i < positional.size(); ++i) {
        datasets.push_back(positional[i]);
    }
    if (datasets.empty()) {
        for (const char* dataset : kDefaultDatasets) {
            datasets.emplace_back(dataset);
        }
    }
    return RunPilot(datasets, output_file);
}
