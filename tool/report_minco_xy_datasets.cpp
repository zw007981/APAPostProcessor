// MINCO_XY 四数据集管线诊断面板（006 段 6-2 交付 5②/④）
//
// 用途：对四个真实数据集逐条跑通生产编排入口 optimizeMincoXy()，输出与
// 编排结果一致的诊断面板（求解状态/迭代/代价分解/峰值违反/修剪与停驻
// 窗口/交付门结论/终点精度），失败时保留显式诊断而不静默降级；面板同时
// 给出 MINCO_THETA_S 同一数据集、同一碰撞模型口径（外圈行数 2）的对照
// 数据，作为两条链路比较基线的锁定口径（本机重跑，不引用历史文档数字）。
//
// 运行：./build/Release/apa_report_minco_xy_datasets [输出文件] [数据集...]
// 默认四数据集：mid_park/data3、rub_park/data1、rub_park/data7、long_park/data6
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
#include "core/post_processor.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "util/data_loader.hpp"
#include "util/path.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

using namespace apa_post_processor;

namespace {
// 与生产场景一致的碰撞模型参数：外圈行数取生产配置值 2
constexpr int kHeadingSampleNum = 233;
constexpr int kInnerRowNum = 2;
constexpr int kOuterRowNum = 2;
constexpr const char* kDefaultDatasets[] = {
    "data/mid_park/data3.json", "data/rub_park/data1.json",
    "data/rub_park/data7.json", "data/long_park/data6.json"};
// 数据集短名（去掉目录与后缀）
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

void PrintMincoXyPanel(std::ostream& stream, const std::string& dataset,
                       const Path& path, const PostProcessorResult& result) {
    const MincoXyDiagnostics& diagnostics = result.minco_xy_diagnostics;
    // 每行以数据集短名开头：面板行可脱离上下文单独引用（评审 Round 3 📝②）
    const std::string tag = ShortName(dataset);
    stream << tag << " [MINCO_XY] success=" << (result.success ? "yes" : "no")
           << " output_level=" << static_cast<int>(result.output_level)
           << " maneuvers=" << result.final_maneuvers << "/"
           << path.numManeuvers() << " length=" << std::fixed
           << std::setprecision(3) << result.final_length << "/"
           << path.length() << " time_ms=" << std::setprecision(1)
           << result.total_time_ms << "\n";
    stream << tag << "   solver_status=" << diagnostics.solver_status
           << " detail=\"" << diagnostics.solver_detail << "\" iterations="
           << diagnostics.lbfgs_iterations << " restarts="
           << diagnostics.lbfgs_restarts << "\n";
    stream << tag << "   " << std::scientific << std::setprecision(3)
           << "cost=" << diagnostics.final_cost
           << " jerk=" << diagnostics.jerk_energy
           << " time_reg=" << diagnostics.time_regularization
           << " feasibility_penalty=" << diagnostics.feasibility_penalty
           << " esdf_penalty=" << diagnostics.esdf_penalty << "\n";
    stream << tag << "   max_violation: v="
           << diagnostics.max_velocity_violation
           << " a_t=" << diagnostics.max_tangential_accel_violation
           << " a_n=" << diagnostics.max_normal_accel_violation
           << " kappa=" << diagnostics.max_curvature_violation
           << " steer_rate=" << diagnostics.max_steer_rate_violation
           << " esdf_safe=" << diagnostics.max_esdf_safe_violation
           << " esdf_comf=" << diagnostics.max_esdf_comfort_violation << "\n";
    stream << tag << "   " << std::fixed << std::setprecision(6)
           << "terminal: position_err=" << diagnostics.terminal_position_error
           << " heading_err_deg=" << diagnostics.terminal_heading_error_deg
           << "\n";
    stream << tag << "   " << std::setprecision(3)
           << "melt: pruned=" << diagnostics.pruned_count
           << " dwell_windows=" << diagnostics.dwell_window_count
           << " dwell_time=" << diagnostics.dwell_time_total
           << " delta_time=" << diagnostics.delta_time_total << "\n";
    stream << tag << "   " << std::setprecision(6)
           << "gate: passed=" << (diagnostics.gate_passed ? "yes" : "no")
           << " max_intrusion=" << diagnostics.gate_max_intrusion
           << " detail=\"" << diagnostics.gate_detail << "\"\n";
    if (!result.success) {
        stream << tag << "   message=\"" << result.message << "\"\n";
    }
}

void PrintMincoThetaSPanel(std::ostream& stream, const std::string& dataset,
                           const Path& path,
                           const PostProcessorResult& result) {
    const std::string tag = ShortName(dataset);
    stream << tag << " [MINCO_THETA_S] success="
           << (result.success ? "yes" : "no")
           << " maneuvers=" << result.final_maneuvers << "/"
           << path.numManeuvers() << " length=" << std::fixed
           << std::setprecision(3) << result.final_length << "/"
           << path.length() << " time_ms=" << std::setprecision(1)
           << result.total_time_ms << "\n";
    if (!result.success) {
        stream << tag << "   message=\"" << result.message << "\"\n";
    }
}

int RunReport(const std::vector<std::string>& datasets,
              const std::string& output_file) {
    std::ofstream output(output_file);
    if (!output.is_open()) {
        std::cerr << "输出文件无法写入：" << output_file << std::endl;
        return 1;
    }
    const auto emit = [&output](const std::string& line) {
        output << line;
        std::cout << line;
    };
    emit("MINCO_XY 四数据集管线诊断面板（交付 5②/④口径）\n");
    emit("碰撞模型：heading_sample_num=233, inner_row_num=2, outer_row_num=2；"
         "两条链路同一车辆参数与 ESDF 地图\n\n");
    for (const std::string& dataset : datasets) {
        emit("dataset=" + dataset + "\n");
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
        const ESDFMap esdf_map(grid_map);
        const PostProcessor processor(vehicle_params, footprint_model, esdf_map);
        std::ostringstream panel;
        // MINCO_XY：生产编排入口（配置取构造默认值，运动学由车辆参数派生）
        const PostProcessorResult xy_result =
            processor.optimizeMincoXy(path, MincoXyConfig{});
        PrintMincoXyPanel(panel, dataset, path, xy_result);
        // MINCO_THETA_S：同数据集同碰撞模型的对照口径
        const PostProcessorResult theta_s_result =
            processor.optimizeMincoThetaS(path, MincoThetaSConfig{});
        PrintMincoThetaSPanel(panel, dataset, path, theta_s_result);
        panel << "\n";
        emit(panel.str());
    }
    output.close();
    std::cout << "诊断面板已写入 " << output_file << std::endl;
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string output_file =
        (argc > 1) ? argv[1] : "report_minco_xy_datasets.txt";
    std::vector<std::string> datasets;
    for (int i = 2; i < argc; ++i) {
        datasets.emplace_back(argv[i]);
    }
    if (datasets.empty()) {
        for (const char* dataset : kDefaultDatasets) {
            datasets.emplace_back(dataset);
        }
    }
    return RunReport(datasets, output_file);
}
