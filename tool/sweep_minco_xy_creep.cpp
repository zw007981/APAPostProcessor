// MINCO_XY 蠕行速度 v̄ 的 bring-up 敏感性扫描工具
//
// 用途：按 MINCO_XY.md 2.5 节给出的三档候选值（0.05 = 论文值 / 0.1 = 其
// config 值 / 0.24 = 其源码默认值）分别求解合成场景与真实数据集，报告
// 收敛行为、代价分解、曲率与转向速率的罚梯度量级、段数/长度与终点质量，
// 用于确定 bring-up 初值（求解器可工作、无显著病态）。最终默认值由后续
// 四数据集系统调参定稿，本工具的结论只作初值依据。
//
// 运行：./build/Release/apa_sweep_minco_xy_creep [输出文件] [数据集 JSON...]
//      可选：--epsilon-g <值> 覆盖分母正则化常数（0 为论文原式）
// 示例：（一行写完）apa_sweep_minco_xy_creep sweep.txt data1.json
//       （追加正则化旋钮）同上再附 -eg 1e-3
// 注：输出文件路径相对当前工作目录；数据集路径相对项目根目录
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_config.h"
#include "core/MINCO_XY/minco_xy_esdf_penalty.h"
#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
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
// 三档候选蠕行速度 (m/s)：论文值 / 其 config 值 / 其源码默认值
constexpr double kCreepSpeedCandidates[] = {0.05, 0.1, 0.24};
// 真实数据集默认列表（四个数据集之一即可满足验收，默认取两类场景各一份）
constexpr const char* kDefaultDatasets[] = {"data/rub_park/data1.json",
                                            "data/long_park/data6.json"};
// 合成场景的标称片长 (m) 与几何基准点
constexpr double kSyntheticMinX = 4.0;
constexpr double kSyntheticY = 5.0;
// 直墙合成栅格参数（与单元测试同源，保证两者结论可比）
constexpr double kResolution = 0.125;
constexpr int kMapCols = 128;
constexpr int kMapRows = 128;

// 单个（场景, v̄）组合的扫描结果
struct SweepRecord {
    // 场景名（合成场景或数据集短名）
    std::string scene;
    // 蠕行速度 (m/s)
    double creep_speed{0.0};
    // 求解是否成功（收敛且输出轨迹）
    bool success{false};
    // 失败状态码与说明
    int status{0};
    std::string detail;
    // 迭代与重启次数
    int iterations{0};
    int restarts{0};
    // 总代价与四类分解（初值与终值并列，用于区分"初值即不可行"与
    // "优化过程把约束推恶"两种归因）
    double total_cost{0.0};
    double jerk_energy{0.0};
    double time_regularization{0.0};
    double feasibility_penalty{0.0};
    double esdf_penalty{0.0};
    double initial_feasibility_penalty{0.0};
    double initial_jerk_energy{0.0};
    double initial_total_cost{0.0};
    // 曲率/转向速率罚的系数梯度范数（病态量级指标）：初值轨迹恒可测，
    // 终值轨迹仅在求解成功时存在；对应违反峰值同样两者并列
    double curvature_gradient_norm{0.0};
    double steer_rate_gradient_norm{0.0};
    double initial_curvature_gradient_norm{0.0};
    double initial_steer_rate_gradient_norm{0.0};
    double curvature_violation{0.0};
    double steer_rate_violation{0.0};
    // 段数、片数与总时长、总弧长
    int maneuvers{0};
    int pieces{0};
    double duration{0.0};
    double length{0.0};
    // 终点质量：消元硬边界的复算误差与末速偏差
    double terminal_position_error{0.0};
    double terminal_heading_error_deg{0.0};
    double terminal_speed_error{0.0};
};

std::vector<Position> BuildWallCells() {
    std::vector<Position> cells;
    cells.reserve(kMapRows);
    for (int row = 0; row < kMapRows; ++row) {
        cells.emplace_back(Position{0.0, row * kResolution});
    }
    return cells;
}

// 合成直行路径：沿 +x 的等间距路径点（单 maneuver）
Path BuildStraightPath(double length, double step) {
    std::vector<Pose> poses;
    const int num_steps = static_cast<int>(std::ceil(length / step));
    poses.reserve(static_cast<std::size_t>(num_steps) + 1);
    for (int i = 0; i <= num_steps; ++i) {
        const double s = std::min(step * i, length);
        poses.push_back(Pose{kSyntheticMinX + s, kSyntheticY, 0.0});
    }
    Path path(poses);
    path.finalize();
    return path;
}

// 合成"前进-倒车-前进"路径：三段共线（车头朝向不翻转，运动方向由位移
// 方向推断），是换挡点蠕行边界的验收场景
Path BuildShuttlePath(double forward, double backward, double final_length,
                      double step) {
    std::vector<Pose> poses;
    double x = kSyntheticMinX;
    const double legs[] = {forward, -backward, final_length};
    for (std::size_t leg = 0; leg < 3; ++leg) {
        const double signed_length = legs[leg];
        const double sign = (signed_length >= 0.0) ? 1.0 : -1.0;
        const double length = std::abs(signed_length);
        const int num_steps = static_cast<int>(std::ceil(length / step));
        for (int i = (leg == 0 ? 0 : 1); i <= num_steps; ++i) {
            const double s = std::min(step * i, length);
            poses.push_back(Pose{x + sign * s, kSyntheticY, 0.0});
        }
        x += signed_length;
    }
    Path path(poses);
    path.finalize();
    return path;
}

std::vector<MincoXyManeuverInput> ToTrajectoryInput(
    const std::vector<MincoXyManeuverEstimate>& estimates) {
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(estimates.size());
    for (const MincoXyManeuverEstimate& estimate : estimates) {
        MincoXyManeuverInput input;
        input.num_pieces = static_cast<int>(estimate.waypoints.size()) + 1;
        input.duration = estimate.duration;
        input.waypoints = estimate.waypoints;
        input.direction_sign = estimate.direction_sign;
        inputs.push_back(std::move(input));
    }
    return inputs;
}

// 曲率/转向速率罚的系数梯度范数：只在单项权重下调用可行性罚层，得到该
// 约束独有的梯度量级（病态判定口径；总梯度会被其它约束淹没）
void MeasureConstraintGradients(const MincoXyConfig& config,
                                const MincoXyTrajectory& trajectory,
                                double* curvature_norm,
                                double* steer_rate_norm) {
    MincoXyConfig curvature_only = config;
    curvature_only.weight_tangential_accel = 0.0;
    curvature_only.weight_normal_accel = 0.0;
    curvature_only.weight_velocity = 0.0;
    curvature_only.weight_steer_rate = 0.0;
    const MincoXyFeasibilityResult curvature_result =
        MincoXyFeasibilityPenalty(curvature_only).accumulate(trajectory);
    MincoXyConfig steer_only = config;
    steer_only.weight_tangential_accel = 0.0;
    steer_only.weight_normal_accel = 0.0;
    steer_only.weight_velocity = 0.0;
    steer_only.weight_curvature = 0.0;
    const MincoXyFeasibilityResult steer_result =
        MincoXyFeasibilityPenalty(steer_only).accumulate(trajectory);
    const auto matrix_norm = [](const std::vector<MincoXyCoeffMatrix>& parts) {
        double squared = 0.0;
        for (const MincoXyCoeffMatrix& part : parts) {
            squared += part.squaredNorm();
        }
        return std::sqrt(squared);
    };
    *curvature_norm = matrix_norm(curvature_result.gradients.x) +
                      matrix_norm(curvature_result.gradients.y);
    *steer_rate_norm = matrix_norm(steer_result.gradients.x) +
                       matrix_norm(steer_result.gradients.y);
}

// 求解一个（场景, v̄）组合并汇总扫描记录
SweepRecord RunOne(const std::string& scene_name, const Path& path,
                   const GridMap& grid_map,
                   const VehicleFootprintModel& footprint_model,
                   const VehicleParams& vehicle_params, double creep_speed,
                   double epsilon_g) {
    SweepRecord record;
    record.scene = scene_name;
    record.creep_speed = creep_speed;
    MincoXyConfig config;
    config.creep_speed = creep_speed;
    config.epsilon_g = epsilon_g;
    config.wheelbase = vehicle_params.wheelbase;
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    // 车辆几何与转向/纵向极限来自数据集；横向加速度与速度上限在
    // VehicleParams 中没有对应字段，沿用 MincoXyConfig 的默认值
    config.max_acceleration = vehicle_params.max_accel;
    const ESDFMap esdf_map(grid_map);
    MincoXyManeuverSegmenter segmenter(config);
    const MincoXySegmentResult estimate = segmenter.segment(path);
    const MincoXySolver solver(config);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map, footprint_model);
    record.success = result.success;
    record.status = static_cast<int>(result.status);
    record.detail = result.failure_detail;
    record.iterations = result.lbfgs_iterations;
    record.restarts = result.lbfgs_restarts;
    record.total_cost = result.final_cost;
    record.jerk_energy = result.cost_breakdown.jerk_energy;
    record.time_regularization = result.cost_breakdown.time_regularization;
    record.feasibility_penalty = result.cost_breakdown.feasibility_penalty;
    record.esdf_penalty = result.cost_breakdown.esdf_penalty;
    record.curvature_violation = result.violations.curvature.max_violation;
    record.steer_rate_violation = result.violations.steer_rate.max_violation;
    record.maneuvers = static_cast<int>(result.durations.size());
    record.length = path.length();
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
    // 初值轨迹的约束梯度量级：每次扫描都能测到（失败路径同样有值），
    // 是"近零速处 κ/δ̇ 罚病态"的直接观测口径
    MincoXyTrajectory initial_trajectory(config.creep_speed);
    initial_trajectory.setTrajectory(estimate.start, estimate.end,
                                     estimate.gear_points,
                                     ToTrajectoryInput(estimate.maneuvers));
    MeasureConstraintGradients(config, initial_trajectory,
                               &record.initial_curvature_gradient_norm,
                               &record.initial_steer_rate_gradient_norm);
    if (result.trajectory.has_value()) {
        const MincoXyTrajectory& trajectory = result.trajectory.value();
        for (int i = 0; i < trajectory.numManeuvers(); ++i) {
            record.pieces += trajectory.numPieces(i);
        }
        const Eigen::Vector2d end_velocity =
            trajectory.evaluate(trajectory.totalDuration(), 1);
        record.terminal_speed_error = end_velocity.norm() - creep_speed;
        MeasureConstraintGradients(config, trajectory,
                                   &record.curvature_gradient_norm,
                                   &record.steer_rate_gradient_norm);
    }
    return record;
}

std::string FormatRecord(const SweepRecord& record) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4);
    stream << "scene=" << std::setw(14) << std::left << record.scene << std::right
           << " vbar=" << std::setprecision(2) << record.creep_speed
           << std::setprecision(4) << " success=" << (record.success ? "yes" : "no")
           << " status=" << record.status << " iter=" << record.iterations
           << " restarts=" << record.restarts << " maneuvers=" << record.maneuvers
           << " pieces=" << record.pieces << " length=" << record.length
           << " duration=" << record.duration << "\n";
    stream << "    cost[jerk=" << std::setprecision(6) << record.jerk_energy
           << " time=" << record.time_regularization
           << " feas=" << record.feasibility_penalty
           << " esdf=" << record.esdf_penalty << "] total=" << record.total_cost
           << "\n";
    stream << "    initial[cost=" << record.initial_total_cost
           << " jerk=" << record.initial_jerk_energy
           << " feas=" << record.initial_feasibility_penalty << "]\n";
    stream << "    initial_gradient[kappa=" << std::setprecision(3)
           << record.initial_curvature_gradient_norm
           << " steer_rate=" << record.initial_steer_rate_gradient_norm
           << "]\n";
    stream << "    gradient[kappa=" << std::setprecision(3)
           << record.curvature_gradient_norm
           << " steer_rate=" << record.steer_rate_gradient_norm
           << "] violation[kappa=" << record.curvature_violation
           << " steer_rate=" << record.steer_rate_violation << "]\n";
    stream << "    terminal[pos_err=" << record.terminal_position_error
           << " heading_err_deg=" << record.terminal_heading_error_deg
           << " speed_err=" << record.terminal_speed_error << "]";
    if (!record.success && !record.detail.empty()) {
        stream << "\n    detail=" << record.detail;
    }
    stream << "\n";
    return stream.str();
}

int RunSweep(const std::vector<std::string>& datasets,
             const std::string& output_file, double epsilon_g) {
    std::vector<SweepRecord> records;
    const GridMap synthetic_grid(kResolution, kMapCols, kMapRows,
                                 Position{0.0, 0.0}, BuildWallCells());
    const VehicleParams standard_params(4.3, 1.8, 2.7, 0.6, 0.8);
    const VehicleFootprintModel standard_footprint(standard_params, 233, 2, 4);
    const Path straight = BuildStraightPath(6.0, 0.05);
    const Path shuttle = BuildShuttlePath(2.5, 1.5, 2.5, 0.05);
    for (const double creep_speed : kCreepSpeedCandidates) {
        records.push_back(RunOne("synthetic_straight", straight, synthetic_grid,
                                 standard_footprint, standard_params,
                                 creep_speed, epsilon_g));
        records.push_back(RunOne("synthetic_shuttle", shuttle, synthetic_grid,
                                 standard_footprint, standard_params,
                                 creep_speed, epsilon_g));
    }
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
        for (const double creep_speed : kCreepSpeedCandidates) {
            records.push_back(RunOne(name, path, grid_map, footprint_model,
                                     vehicle_params, creep_speed, epsilon_g));
        }
    }
    std::ofstream output(output_file);
    if (!output.is_open()) {
        std::cerr << "输出文件无法写入：" << output_file << std::endl;
        return 1;
    }
    output << "MINCO_XY 蠕行速度 bring-up 敏感性扫描\n";
    output << "（每题均用 MincoXyConfig 的默认参数，仅替换 creep_speed"
           << (epsilon_g > 0.0 ? " 与 epsilon_g" : "") << "）\n\n";
    for (const SweepRecord& record : records) {
        output << FormatRecord(record);
        std::cout << FormatRecord(record);
    }
    output.close();
    std::cout << "扫描结果已写入 " << output_file << std::endl;
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string> positional;
    double epsilon_g = 0.0;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--epsilon-g" && i + 1 < argc) {
            epsilon_g = std::stod(argv[++i]);
            continue;
        }
        positional.push_back(argument);
    }
    const std::string output_file =
        positional.empty() ? "sweep_minco_xy_creep.txt" : positional.front();
    std::vector<std::string> datasets;
    for (std::size_t i = 1; i < positional.size(); ++i) {
        datasets.push_back(positional[i]);
    }
    if (datasets.empty()) {
        for (const char* dataset : kDefaultDatasets) {
            datasets.emplace_back(dataset);
        }
    }
    return RunSweep(datasets, output_file, epsilon_g);
}
