// MINCO_XY 修剪阈值标定实验工具
//
// 用途：用可复现的合成实验标定机动融化的修剪距离/角度阈值。构造含冗余
// maneuver 的合成场景（无障碍/含障碍 × 单片/多片），扫描冗余倒车段的
// 初始长度，测量收敛后冗余段的换挡点间距（弦长）、通过方向角差与时长
// 分布；另附一组蠕行速度敏感性数据（供后续定稿参考）。结论与阈值依据
// 登记于评审记录，本工具只负责产出测量面板、不做结论解释。
//
// 场景构造约定：三段共线直行（前-倒-前，y 恒定），真实数据集的换挡
// 几何是"冗余倒车段"的最简合成代表；"含障碍"变体在路径两侧铺设进入
// 舒适层（未进安全层）的障碍带，使 ESDF 罚对融化平衡态有可测扰动。
// 求解输入一律经前端分段器解析（与生产同源的初值来源），不使用手工
// 构造的多项式。
//
// 运行：./build/Release/apa_sweep_minco_xy_melt [输出文件]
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
#include "core/MINCO_XY/minco_xy_maneuver_melter.h"
#include "core/MINCO_XY/minco_xy_maneuver_segmenter.h"
#include "core/MINCO_XY/minco_xy_solver.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "util/path.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

using namespace apa_post_processor;

namespace {
// 合成栅格参数（与单元测试同源，保证两者结论可比）
constexpr double kResolution = 0.125;
constexpr int kMapCols = 128;
constexpr int kMapRows = 128;
// 合成路径基准点与路径点步长 (m)
constexpr double kBaseX = 4.0;
constexpr double kBaseY = 5.0;
constexpr double kPointStep = 0.05;
// 固定首末前进段长度 (m) 与冗余倒车段长度扫描档 (m)
constexpr double kForwardLeg = 2.0;
constexpr double kTailLeg = 3.0;
constexpr double kBackwardLengths[] = {0.2, 0.4, 0.6, 0.8, 1.0};
// 蠕行速度敏感性档 (m/s)：bring-up 默认与其两个上游候选
constexpr double kCreepCandidates[] = {0.05, 0.1, 0.24, 0.4};
// 生产碰撞模型的 footprint 外圈行数（比较基线口径）
constexpr int kFootprintRows = 233;
constexpr int kOuterRowNum = 2;

// 单次扫描记录
struct SweepRecord {
    // 场景名与规模标签
    std::string scene;
    double creep_speed{0.0};
    double backward_length{0.0};
    // 求解结果
    bool success{false};
    int status{0};
    int iterations{0};
    int restarts{0};
    std::string detail;
    double terminal_position_error{0.0};
    // 逐 maneuver 的收敛几何：段位移 (m)、段时长 (s)、方向签名
    std::vector<double> spans;
    std::vector<double> durations;
    std::vector<double> direction_signs;
    // 逐 maneuver 的自己首末端点弦长（geaR_distance 判据量）
    std::vector<double> own_chord;
    // 逐内部 maneuver 的通过方向角差 (rad)：angle(v_{i-1}(end),
    // v_{i+1}(start))，与融化器判据同式
    std::vector<double> through_angle_errors;
    // 融化结果
    bool melt_ok{false};
    int removed_count{0};
    int dwell_windows{0};
    std::string melt_detail;
};

// 合成"前进-倒车-前进"共线路径：从 (base_x, base_y) 沿 +x 依次做三
// 段位移，段间共享换挡点（车头朝向不翻转，方向由位移方向推断）
Path BuildRedundantPath(double backward_length) {
    const double legs[] = {kForwardLeg, -backward_length, kTailLeg};
    std::vector<Pose> poses;
    double x = kBaseX;
    for (const double signed_length : legs) {
        const double sign = (signed_length >= 0.0) ? 1.0 : -1.0;
        const double length = std::abs(signed_length);
        const int num_steps =
            static_cast<int>(std::ceil(length / kPointStep));
        for (int i = (poses.empty() ? 0 : 1); i <= num_steps; ++i) {
            const double s = std::min(kPointStep * i, length);
            poses.push_back(Pose{x + sign * s, kBaseY, 0.0});
        }
        x += signed_length;
    }
    Path path(poses);
    path.finalize();
    return path;
}

// "含障碍"变体的障碍带单元：在路径两侧 y = base_y ± distance 处铺设
// 平行长条（distance 由 footprint 外半径派生，使障碍面恰好进入舒适层
// 而未进入安全层——只扰动融化平衡态、不引入安全层违约）
std::vector<Position> BuildComfortBands(double distance) {
    std::vector<Position> cells;
    for (int col = 0; col < kMapCols; ++col) {
        const double x = col * kResolution;
        if (x < kBaseX - 0.5 || x > kBaseX + 12.0) {
            continue;
        }
        for (int layer = 0; layer < 2; ++layer) {
            const double y = kBaseY + distance + layer * kResolution;
            const double y_low = kBaseY - distance - layer * kResolution;
            cells.emplace_back(Position{x, y});
            cells.emplace_back(Position{x, y_low});
        }
    }
    return cells;
}

// 按车辆参数与蠕行速度构造求解配置（与生产派生口径一致的字段覆盖）
MincoXyConfig BuildConfig(const VehicleParams& vehicle_params,
                          double creep_speed, double nominal_piece_duration) {
    MincoXyConfig config;
    config.creep_speed = creep_speed;
    config.nominal_piece_duration = nominal_piece_duration;
    config.wheelbase = vehicle_params.wheelbase;
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    config.max_acceleration =
        std::min(vehicle_params.max_accel, std::abs(vehicle_params.max_decel));
    config.max_accel = vehicle_params.max_accel;
    config.max_decel = vehicle_params.max_decel;
    return config;
}

// 求解并汇总单次扫描的测量面板
SweepRecord RunOne(const std::string& scene, const Path& path,
                   const GridMap& grid_map, double creep_speed,
                   double nominal_piece_duration,
                   const VehicleFootprintModel& footprint_model,
                   const VehicleParams& vehicle_params) {
    SweepRecord record;
    record.scene = scene;
    record.creep_speed = creep_speed;
    record.backward_length = std::abs(path.getManeuvers()[1].points.back().x -
                                      path.getManeuvers()[1].points.front().x);
    const MincoXyConfig config = BuildConfig(vehicle_params, creep_speed,
                                             nominal_piece_duration);
    const ESDFMap esdf_map(grid_map);
    MincoXyManeuverSegmenter segmenter(config);
    const MincoXySegmentResult estimate = segmenter.segment(path);
    MincoXySolver solver(config);
    const MincoXySolverResult result =
        solver.solve(estimate, esdf_map, footprint_model);
    record.success = result.success;
    record.status = static_cast<int>(result.status);
    record.iterations = result.lbfgs_iterations;
    record.restarts = result.lbfgs_restarts;
    record.detail = result.failure_detail;
    record.terminal_position_error = result.terminal_position_error;
    if (!result.trajectory.has_value()) {
        return record;
    }
    const MincoXyTrajectory& trajectory = result.trajectory.value();
    const int num_maneuvers = trajectory.numManeuvers();
    record.spans.reserve(static_cast<std::size_t>(num_maneuvers));
    record.durations.reserve(static_cast<std::size_t>(num_maneuvers));
    record.direction_signs.reserve(static_cast<std::size_t>(num_maneuvers));
    record.own_chord.reserve(static_cast<std::size_t>(num_maneuvers));
    for (int i = 0; i < num_maneuvers; ++i) {
        const int last_piece = trajectory.numPieces(i) - 1;
        const Eigen::Vector2d start_position =
            trajectory.evaluatePiece(i, 0, 0.0, 0);
        const Eigen::Vector2d end_position = trajectory.evaluatePiece(
            i, last_piece, trajectory.pieceDuration(i), 0);
        record.spans.push_back((end_position - start_position).norm());
        record.durations.push_back(trajectory.maneuverDuration(i));
        record.direction_signs.push_back(trajectory.directionSign(i));
        record.own_chord.push_back((end_position - start_position).norm());
    }
    // 通过方向角差：angle(v_{i-1}(end), v_{i+1}(start))（融化器判据同式）
    for (int i = 1; i + 1 < num_maneuvers; ++i) {
        const Eigen::Vector2d before = trajectory.evaluatePiece(
            i - 1, trajectory.numPieces(i - 1) - 1,
            trajectory.pieceDuration(i - 1), 1);
        const Eigen::Vector2d after =
            trajectory.evaluatePiece(i + 1, 0, 0.0, 1);
        const double norms = before.norm() * after.norm();
        double angle = 0.0;
        if (norms > 0.0) {
            const double cosine =
                std::max(-1.0, std::min(1.0, before.dot(after) / norms));
            angle = std::acos(cosine);
        }
        record.through_angle_errors.push_back(angle);
    }
    // 融化器整体结果（修剪计数 / 窗口数 / 失败语义）
    MincoXyManeuverMelter melter(config);
    const MincoXyMeltResult melt = melter.melt(result);
    record.melt_ok = melt.failure_detail.empty() && !melt.trajectory.empty();
    record.removed_count = melt.removed_count;
    record.dwell_windows = static_cast<int>(melt.dwell_windows.size());
    record.melt_detail = melt.failure_detail;
    return record;
}

// 统计摘要：最小/中位/最大
struct Stats {
    double min_value{0.0};
    double median{0.0};
    double max_value{0.0};
    int count{0};
};

Stats Summarize(std::vector<double> values) {
    Stats stats;
    stats.count = static_cast<int>(values.size());
    if (values.empty()) {
        return stats;
    }
    std::sort(values.begin(), values.end());
    stats.min_value = values.front();
    stats.median = values[values.size() / 2];
    stats.max_value = values.back();
    return stats;
}

std::string FormatStats(const Stats& stats) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(6);
    stream << "n=" << stats.count << " min=" << stats.min_value
           << " median=" << stats.median << " max=" << stats.max_value;
    return stream.str();
}

std::string FormatRecord(const SweepRecord& record) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4);
    stream << "scene=" << std::setw(20) << std::left << record.scene
           << std::right << " backL=" << std::setprecision(2)
           << record.backward_length << std::setprecision(4)
           << " vbar=" << record.creep_speed
           << " success=" << (record.success ? "yes" : "no")
           << " iter=" << record.iterations << "\n";
    if (!record.success) {
        stream << "    detail=" << record.detail << "\n";
        return stream.str();
    }
    stream << "    terminal_pos_err=" << record.terminal_position_error;
    for (std::size_t i = 0; i < record.spans.size(); ++i) {
        stream << "\n    maneuver[" << i << "] sign=" << std::setprecision(0)
               << record.direction_signs[i] << std::setprecision(6)
               << " span=" << record.spans[i]
               << " duration=" << record.durations[i]
               << " chord=" << record.own_chord[i];
        if (i > 0 && i + 1 < record.spans.size()) {
            stream << " through_angle=" << record.through_angle_errors
                                             [i - 1];
        }
    }
    stream << "\n    melt=" << (record.melt_ok ? "ok" : "failed")
           << " removed=" << record.removed_count
           << " windows=" << record.dwell_windows;
    if (!record.melt_detail.empty()) {
        stream << " detail=" << record.melt_detail;
    }
    stream << "\n";
    return stream.str();
}

int RunSweep(const std::string& output_file) {
    const VehicleParams vehicle_params(4.3, 1.8, 2.7, 0.6, 0.8, 1.0, -1.5,
                                       0.8);
    const VehicleFootprintModel footprint(vehicle_params, kFootprintRows, 2,
                                          kOuterRowNum);
    const double comfort_band_distance = footprint.getOuterRadius() + 0.1;
    const GridMap empty_grid(kResolution, kMapCols, kMapRows,
                             Position{0.0, 0.0}, {});
    const GridMap blocked_grid(kResolution, kMapCols, kMapRows,
                               Position{0.0, 0.0},
                               BuildComfortBands(comfort_band_distance));
    std::vector<SweepRecord> records;
    // 主实验：无障碍/含障碍 × 单片/多片 × 冗余长度档
    const struct Scenario {
        const char* name;
        const GridMap* grid;
        double nominal_piece_duration;
    } scenarios[] = {
        {"empty_single_piece", &empty_grid, 100.0},
        {"empty_multi_piece", &empty_grid, 0.2},
        {"blocked_single_piece", &blocked_grid, 100.0},
        {"blocked_multi_piece", &blocked_grid, 0.2},
    };
    for (const Scenario& scenario : scenarios) {
        for (const double backward_length : kBackwardLengths) {
            const Path path = BuildRedundantPath(backward_length);
            records.push_back(RunOne(scenario.name, path, *scenario.grid, 0.05,
                                     scenario.nominal_piece_duration, footprint,
                                     vehicle_params));
        }
    }
    // 蠕行速度敏感性：基准场景（无障碍多片）在固定冗余长度下的响应
    for (const double creep_speed : kCreepCandidates) {
        const Path path = BuildRedundantPath(0.6);
        records.push_back(RunOne("empty_multi_piece_creep", path, empty_grid,
                                 creep_speed, 0.2, footprint,
                                 vehicle_params));
    }
    // 汇总：冗余段（内部 maneuver）收敛统计
    std::vector<double> redundant_spans;
    std::vector<double> redundant_durations;
    std::vector<double> redundant_angles;
    std::vector<double> redundant_chords;
    int melt_failures = 0;
    for (const SweepRecord& record : records) {
        if (!record.success) {
            continue;
        }
        if (!record.melt_ok) {
            ++melt_failures;
        }
        for (std::size_t i = 1; i + 1 < record.spans.size(); ++i) {
            redundant_spans.push_back(record.spans[i]);
            redundant_durations.push_back(record.durations[i]);
            redundant_chords.push_back(record.own_chord[i]);
            redundant_angles.push_back(record.through_angle_errors[i - 1]);
        }
    }
    std::ofstream output(output_file);
    if (!output.is_open()) {
        std::cerr << "输出文件无法写入：" << output_file << std::endl;
        return 1;
    }
    const auto emit = [&output](const std::string& line) {
        output << line;
        std::cout << line;
    };
    emit("MINCO_XY 修剪阈值标定实验（冗余段收敛几何分布）\n");
    emit("场景=前2.0m-倒L-前3.0m 共线合成；vbar=0.05 为 bring-up 初值；"
         "含障碍=舒适层内障碍带\n\n");
    for (const SweepRecord& record : records) {
        emit(FormatRecord(record));
    }
    std::ostringstream summary;
    summary << std::fixed << std::setprecision(6);
    summary << "\n===== 冗余段（内部 maneuver）收敛统计 =====\n";
    summary << "换挡点间距/本段弦长 (m):    "
            << FormatStats(Summarize(redundant_chords)) << "\n";
    summary << "段位移 (m):                "
            << FormatStats(Summarize(redundant_spans)) << "\n";
    summary << "段时长 (s):                "
            << FormatStats(Summarize(redundant_durations)) << "\n";
    summary << "通过方向角差 (rad):        "
            << FormatStats(Summarize(redundant_angles)) << "\n";
    summary << "融化失败次数: " << melt_failures << " / " << records.size()
            << "\n";
    emit(summary.str());
    output.close();
    std::cout << "扫描结果已写入 " << output_file << std::endl;
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string output_file =
        (argc > 1) ? argv[1] : "sweep_minco_xy_melt.txt";
    return RunSweep(output_file);
}
