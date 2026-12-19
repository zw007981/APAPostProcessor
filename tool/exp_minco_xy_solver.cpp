// MINCO_XY 求解器级纰漏判别实验（E1~E5：与参考实现逐项对照的 gating 工具）
//
// 用途：对真实数据集做"分段 → 求解 →（可选）融化 + 交付门"单臂实验，
// 求解器配置全部可命令行覆盖，用于逐项证伪/证实与参考实现的五个工程差异
// （L-BFGS 记忆尺寸、线搜索算法、收敛判据、初值构造、工况点）。
// 注：分段器已与生产同构（梯形剖面赋时 + 时间均匀布点内置），
// --piece-dt 直接覆盖 nominal_piece_duration。
//
// 运行：./build/Release/apa_exp_minco_xy_solver [选项] [数据集...]
// 选项：--m N --ls N --delta X --past N --creep X --wt X --vmax X
//       --amax X --dmax X --form N --restarts N --iters N --piece-dt X --gate
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "core/MINCO_XY/minco_xy_delivery_gate.h"
#include "core/MINCO_XY/minco_xy_delivery_retimer.h"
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
constexpr int kHeadingSampleNum = 233;
constexpr int kInnerRowNum = 2;
constexpr int kOuterRowNum = 2;
// 实验覆盖项（未指定 = 配置默认值）
struct Overrides {
    int m{-1};
    int linesearch{-1};
    double delta{-1.0};
    int past{-1};
    double creep{-1.0};
    double weight_time{-1.0};
    double vmax{-1.0};
    double amax{-1.0};
    double dmax{0.0};
    int form{-1};
    int restarts{-1};
    int iterations{-1};
    double epsilon_g{-1.0};
    double weight_steer_rate{-1.0};
    double weight_curvature{-1.0};
    double ramp_accel{-1.0};
    double steer_angle_limit{-1.0};
    double steer_rate_limit{-1.0};
    double at_cap{-1.0};
    double v_cap{-1.0};
    double weight_steer_spatial{-1.0};
    int sample_intervals{-1};
    double piece_duration{-1.0};
    double min_piece_arc{-1.0};
    bool gate{false};
    bool chain{false};
};

MincoXyConfig BuildConfig(const VehicleParams& vehicle_params,
                          const Overrides& overrides) {
    MincoXyConfig config;
    config.wheelbase = vehicle_params.wheelbase;
    config.max_steer_angle = vehicle_params.max_steer_angle;
    config.max_steer_rate = vehicle_params.max_steer_rate;
    config.max_acceleration =
        std::min(vehicle_params.max_accel, std::abs(vehicle_params.max_decel));
    config.max_accel = vehicle_params.max_accel;
    config.max_decel = vehicle_params.max_decel;
    if (overrides.m > 0) {
        config.solver_lbfgs_m = overrides.m;
    }
    if (overrides.linesearch > 0) {
        config.solver_lbfgs_linesearch_algo = overrides.linesearch;
    }
    if (overrides.delta > 0.0) {
        config.solver_lbfgs_delta = overrides.delta;
    }
    if (overrides.past > 0) {
        config.solver_lbfgs_past = overrides.past;
    }
    if (overrides.creep > 0.0) {
        config.creep_speed = overrides.creep;
    }
    if (overrides.weight_time > 0.0) {
        config.weight_time = overrides.weight_time;
    }
    if (overrides.vmax > 0.0) {
        config.max_velocity = overrides.vmax;
    }
    if (overrides.amax > 0.0) {
        config.max_acceleration = overrides.amax;
        config.max_accel = overrides.amax;
    }
    if (overrides.dmax < 0.0) {
        config.max_decel = overrides.dmax;
    }
    if (overrides.form >= 0) {
        config.feasibility_penalty_form = overrides.form;
    }
    if (overrides.restarts >= 0) {
        config.solver_lbfgs_max_restarts = overrides.restarts;
    }
    if (overrides.iterations > 0) {
        config.solver_lbfgs_max_iterations = overrides.iterations;
    }
    if (overrides.epsilon_g >= 0.0) {
        config.epsilon_g = overrides.epsilon_g;
    }
    if (overrides.weight_steer_rate > 0.0) {
        config.weight_steer_rate = overrides.weight_steer_rate;
    }
    if (overrides.weight_curvature > 0.0) {
        config.weight_curvature = overrides.weight_curvature;
    }
    if (overrides.ramp_accel > 0.0) {
        config.shift_ramp_accel = overrides.ramp_accel;
    }
    if (overrides.steer_angle_limit > 0.0) {
        config.max_steer_angle = overrides.steer_angle_limit;
    }
    if (overrides.steer_rate_limit > 0.0) {
        config.max_steer_rate = overrides.steer_rate_limit;
    }
    if (overrides.at_cap > 0.0) {
        config.max_acceleration = overrides.at_cap;
    }
    if (overrides.v_cap > 0.0) {
        config.max_velocity = overrides.v_cap;
    }
    if (overrides.weight_steer_spatial > 0.0) {
        config.weight_steer_spatial_rate = overrides.weight_steer_spatial;
    }
    if (overrides.sample_intervals > 0) {
        config.feasibility_sample_intervals = overrides.sample_intervals;
    }
    if (overrides.piece_duration > 0.0) {
        config.nominal_piece_duration = overrides.piece_duration;
    }
    if (overrides.min_piece_arc > 0.0) {
        config.min_piece_arc = overrides.min_piece_arc;
    }
    return config;
}

// 用上一级收敛结果重建段级初值（决策变量原样回填：换挡点、段时长、
// 内部路径点；边界与方向结构沿用基准估计）——ε_g 退火链的热启动
MincoXySegmentResult RebuildFromResult(const MincoXySolverResult& result,
                                       const MincoXySegmentResult& base) {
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

void PrintResult(const std::string& tag, const MincoXySolverResult& result) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4);
    stream << "  " << tag << ": success=" << (result.success ? "yes" : "no")
           << " status=" << static_cast<int>(result.status)
           << " iter=" << result.lbfgs_iterations
           << " restarts=" << result.lbfgs_restarts
           << " grad=" << std::setprecision(3) << result.final_gradient_norm
           << "\n";
    if (!result.evaluation_trace.empty()) {
        stream << "    initial: feas="
               << result.evaluation_trace.front().breakdown.feasibility_penalty
               << " total=" << result.evaluation_trace.front().breakdown.total
               << "\n";
    }
    stream << std::setprecision(6)
           << "    final: cost=" << result.final_cost
           << " feas=" << result.cost_breakdown.feasibility_penalty
           << " jerk=" << result.cost_breakdown.jerk_energy
           << " time=" << result.cost_breakdown.time_regularization << "\n";
    stream << std::setprecision(4)
           << "    violation: kappa=" << result.violations.curvature.max_violation
           << " steer_rate=" << result.violations.steer_rate.max_violation
           << " vel=" << result.violations.velocity.max_violation
           << " esdf=" << result.violations.esdf_safe.max_violation
           << " terminal=" << result.terminal_position_error << "m/"
           << result.terminal_heading_error_deg << "deg\n";
    stream << "    locate: kappa@m" << result.violations.curvature.maneuver_index
           << "/p" << result.violations.curvature.piece_index
           << "/t" << result.violations.curvature.tau_norm
           << " steer_rate@m" << result.violations.steer_rate.maneuver_index
           << "/p" << result.violations.steer_rate.piece_index
           << "/t" << result.violations.steer_rate.tau_norm
           << " accel@m" << result.violations.tangential_accel.maneuver_index
           << "/p" << result.violations.tangential_accel.piece_index
           << "/t" << result.violations.tangential_accel.tau_norm
           << " vel@m" << result.violations.velocity.maneuver_index
           << "/p" << result.violations.velocity.piece_index
           << "/t" << result.violations.velocity.tau_norm << "\n";
    if (!result.failure_detail.empty()) {
        stream << "    detail=\"" << result.failure_detail << "\"\n";
    }
    std::cout << stream.str();
}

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

// 初值 κ 峰值诊断（分流"求解漂移"与"初值构造缺陷"两条路线）：按分段
// 估计直接构建多项式轨迹，在稠密时间网格（每片 50 点）上扫
// κ=|σ̈ᵀBσ̇|/‖σ̇‖³ 的峰值，报告峰值/等效 δ/所在 maneuver
void PrintInitKappaPeak(const MincoXySegmentResult& estimate, double creep,
                        double wheelbase) {
    MincoXyTrajectory trajectory(creep);
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(estimate.maneuvers.size());
    for (const MincoXyManeuverEstimate& maneuver : estimate.maneuvers) {
        MincoXyManeuverInput input;
        input.num_pieces =
            static_cast<int>(maneuver.waypoints.size()) + 1;
        input.duration = maneuver.duration;
        input.waypoints = maneuver.waypoints;
        input.direction_sign = maneuver.direction_sign;
        inputs.push_back(input);
    }
    trajectory.setTrajectory(estimate.start, estimate.end,
                             estimate.gear_points, inputs);
    constexpr int kDensePerPiece = 50;
    double max_kappa = 0.0;
    int max_maneuver = -1;
    double max_tau = 0.0;
    for (int i = 0; i < trajectory.numManeuvers(); ++i) {
        const double piece_duration = trajectory.pieceDuration(i);
        for (int piece = 0; piece < trajectory.numPieces(i); ++piece) {
            for (int k = 0; k <= kDensePerPiece; ++k) {
                const double local_time =
                    piece_duration * k / kDensePerPiece;
                const Eigen::Vector2d velocity =
                    trajectory.evaluatePiece(i, piece, local_time, 1);
                const Eigen::Vector2d acceleration =
                    trajectory.evaluatePiece(i, piece, local_time, 2);
                const double speed_cubed =
                    std::pow(velocity.squaredNorm(), 1.5);
                if (speed_cubed < 1e-12) {
                    continue;
                }
                const double kappa =
                    std::abs(acceleration.x() * velocity.y() -
                             acceleration.y() * velocity.x()) /
                    speed_cubed;
                if (kappa > max_kappa) {
                    max_kappa = kappa;
                    max_maneuver = i;
                    max_tau = static_cast<double>(k) / kDensePerPiece;
                }
            }
        }
    }
    std::cout << "  init: max_kappa=" << std::setprecision(4) << max_kappa
              << " equiv_delta=" << std::atan(max_kappa * wheelbase)
              << " @maneuver=" << max_maneuver << " tau=" << max_tau
              << "\n";
}

int Run(const std::vector<std::string>& datasets, const Overrides& overrides) {
    for (const std::string& dataset : datasets) {
        ::apa::post_processor::OptimizeRequest request;
        if (DataLoader::LoadProtoFromJsonFile(dataset, request) !=
            LoadResult::SUCCESS) {
            std::cout << "dataset=" << dataset << " 加载失败\n";
            continue;
        }
        const VehicleParams vehicle_params =
            VehicleParams::FromProto(request.vehicle());
        const Path path = Path::FromProto(request.initial_path());
        const GridMap grid_map = GridMap::FromProto(request.environment());
        const VehicleFootprintModel footprint_model(
            vehicle_params, kHeadingSampleNum, kInnerRowNum, kOuterRowNum);
        const MincoXyConfig config = BuildConfig(vehicle_params, overrides);
        const ESDFMap esdf_map(grid_map);
        const MincoXyManeuverSegmenter segmenter(config);
        MincoXySegmentResult estimate = segmenter.segment(path);
        std::cout << "dataset=" << dataset << " (" << ShortName(dataset)
                  << ")\n";
        // 换挡点目标曲率实测值面板（κ* 派生机制的输入诊断）
        for (std::size_t g = 0; g < estimate.gear_points.size(); ++g) {
            std::cout << "  gear[" << g << "] kappa_star="
                      << estimate.gear_points[g].cusp_curvature << " at ("
                      << estimate.gear_points[g].position.x() << ","
                      << estimate.gear_points[g].position.y() << ")\n";
        }
        PrintInitKappaPeak(estimate, config.creep_speed, config.wheelbase);
        // ε_g 退火链（--chain）：按 {1e-2, 3e-3, 1e-3, 0} 逐级缩退，
        // 每级用上一步收敛结果重建段级初值热启动；任一级不收敛即中断
        if (overrides.chain) {
            const double eg_ladder[] = {1e-2, 3e-3, 1e-3, 0.0};
            MincoXySolverResult result;
            bool chain_ok = true;
            for (const double eg : eg_ladder) {
                MincoXyConfig stage_config = config;
                stage_config.epsilon_g = eg;
                stage_config.solver_lbfgs_delta =
                    (eg == 0.0 && overrides.delta > 0.0) ? overrides.delta
                                                          : 1e-4;
                const MincoXySolver stage_solver(stage_config);
                result = stage_solver.solve(estimate, esdf_map,
                                            footprint_model);
                std::ostringstream tag;
                tag << "solve(eg=" << std::scientific << std::setprecision(0)
                    << eg << ")";
                PrintResult(tag.str(), result);
                if (!result.success) {
                    chain_ok = false;
                    break;
                }
                estimate = RebuildFromResult(result, estimate);
            }
            if (!chain_ok) {
                std::cout << "  chain: 中断（未收敛），跳过交付门\n\n";
            } else {
                std::cout << "  chain: 退火完成，进入融化 + 交付门\n";
                const MincoXyManeuverMelter melter(config);
                const MincoXyMeltResult melt = melter.melt(result);
                std::cout << "  melt: ok="
                          << (melt.failure_detail.empty() ? "yes" : "no")
                          << " pruned=" << melt.removed_count
                          << " windows=" << melt.dwell_windows.size() << "\n";
                if (!melt.failure_detail.empty()) {
                    std::cout << "    melt_detail=\"" << melt.failure_detail
                              << "\"\n\n";
                } else {
                    // 交付门用真实限值（求解侧可用限值余量覆盖）：限值类
                    // 覆盖项在门侧复位为 VehicleParams 派生值
                    Overrides gate_overrides;
                    gate_overrides.creep = overrides.creep;
                    gate_overrides.ramp_accel = overrides.ramp_accel;
                    const MincoXyConfig gate_config =
                        BuildConfig(vehicle_params, gate_overrides);
                    // 与生产管线同构：融化 → 重定时 → 交付门
                    const MincoXyDeliveryRetimer retimer(config);
                    const MincoXyRetimerResult retime_result = retimer.retime(
                        melt.trajectory, melt.dwell_windows);
                    if (!retime_result.success) {
                        std::cout << "  retime: failed=\""
                                  << retime_result.failure_detail << "\"\n\n";
                        continue;
                    }
                    std::cout << "  retime: slowed=" << retime_result.slowed_points
                              << " ddot " << retime_result.max_steer_rate_before
                              << " -> " << retime_result.max_steer_rate_after
                              << "\n";
                    const MincoXyDeliveryGate gate(
                        gate_config, MincoXyDeliveryGateConfig{});
                    const MincoXyDeliveryGateResult gate_result =
                        gate.validate(retime_result.trajectory,
                                      retime_result.dwell_windows,
                                      path.back(), esdf_map, footprint_model);
                    std::ostringstream stream;
                    stream << std::setprecision(4)
                           << "  gate: passed="
                           << (gate_result.passed ? "yes" : "no")
                           << " intrusion=" << gate_result.max_intrusion_depth
                           << "\n";
                    for (const std::string& failure : gate_result.failures) {
                        stream << "    gate_fail=\"" << failure << "\"\n";
                    }
                    std::cout << stream.str() << "\n";
                    // 交付侧 max|δ| 定位诊断：弧长位置与距最近停驻点的
                    // 弧长距离（判定 δ 残留是否为换挡邻域结构性）
                    {
                        const Trajectory& out = retime_result.trajectory;
                        std::vector<double> out_arcs(out.size(), 0.0);
                        for (std::size_t i = 1; i < out.size(); ++i) {
                            out_arcs[i] =
                                out_arcs[i - 1] +
                                std::hypot(out[i].x - out[i - 1].x,
                                           out[i].y - out[i - 1].y);
                        }
                        std::size_t max_i = 0;
                        for (std::size_t i = 1; i < out.size(); ++i) {
                            if (std::abs(out[i].getDelta()) >
                                std::abs(out[max_i].getDelta())) {
                                max_i = i;
                            }
                        }
                        double nearest_cusp = 1e30;
                        for (std::size_t i = 0; i < out.size(); ++i) {
                            if (std::abs(out[i].getV()) <= 1e-9) {
                                nearest_cusp = std::min(
                                    nearest_cusp,
                                    std::abs(out_arcs[i] - out_arcs[max_i]));
                            }
                        }
                        std::cout << "  diag: max|delta|="
                                  << std::abs(out[max_i].getDelta())
                                  << " @idx=" << max_i
                                  << " arc=" << out_arcs[max_i] << "/"
                                  << out_arcs.back()
                                  << " dist_to_cusp=" << nearest_cusp << "\n";
                        // 峰值邻域剖面（±0.8m）：arc,x,y,δ 四元组，
                        // 供与前端折线/ESDF 的几何对照
                        std::cout << "  diag profile:";
                        for (std::size_t i = 0; i < out.size(); ++i) {
                            if (std::abs(out_arcs[i] - out_arcs[max_i]) <
                                0.8) {
                                std::cout << " [" << out_arcs[i] << ","
                                          << out[i].x << "," << out[i].y
                                          << "," << out[i].getDelta() << "]";
                            }
                        }
                        std::cout << "\n\n";
                    }
                }
            }
            continue;
        }
        const MincoXySolver solver(config);
        const MincoXySolverResult result =
            solver.solve(estimate, esdf_map, footprint_model);
        PrintResult("solve", result);
        if (overrides.gate && result.success) {
            const MincoXyManeuverMelter melter(config);
            const MincoXyMeltResult melt = melter.melt(result);
            std::ostringstream stream;
            stream << "  melt: ok="
                   << (melt.failure_detail.empty() ? "yes" : "no")
                   << " pruned=" << melt.removed_count
                   << " windows=" << melt.dwell_windows.size() << "\n";
            if (!melt.failure_detail.empty()) {
                stream << "    melt_detail=\"" << melt.failure_detail
                       << "\"\n";
            } else {
                const MincoXyDeliveryGate gate(config,
                                               MincoXyDeliveryGateConfig{});
                const MincoXyDeliveryGateResult gate_result = gate.validate(
                    melt.trajectory, melt.dwell_windows, path.back(),
                    esdf_map, footprint_model);
                stream << std::setprecision(4)
                       << "  gate: passed="
                       << (gate_result.passed ? "yes" : "no")
                       << " intrusion=" << gate_result.max_intrusion_depth
                       << "\n";
                for (const std::string& failure : gate_result.failures) {
                    stream << "    gate_fail=\"" << failure << "\"\n";
                }
            }
            std::cout << stream.str();
        }
        std::cout << "\n";
    }
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    Overrides overrides;
    std::vector<std::string> datasets;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto next = [&](const char* name) -> double {
            if (i + 1 >= argc) {
                std::cerr << "选项 " << name << " 缺参数\n";
                std::exit(1);
            }
            return std::stod(argv[++i]);
        };
        if (arg == "--m") {
            overrides.m = static_cast<int>(next("--m"));
        } else if (arg == "--ls") {
            overrides.linesearch = static_cast<int>(next("--ls"));
        } else if (arg == "--delta") {
            overrides.delta = next("--delta");
        } else if (arg == "--past") {
            overrides.past = static_cast<int>(next("--past"));
        } else if (arg == "--creep") {
            overrides.creep = next("--creep");
        } else if (arg == "--wt") {
            overrides.weight_time = next("--wt");
        } else if (arg == "--vmax") {
            overrides.vmax = next("--vmax");
        } else if (arg == "--amax") {
            overrides.amax = next("--amax");
        } else if (arg == "--dmax") {
            overrides.dmax = next("--dmax");
        } else if (arg == "--form") {
            overrides.form = static_cast<int>(next("--form"));
        } else if (arg == "--restarts") {
            overrides.restarts = static_cast<int>(next("--restarts"));
        } else if (arg == "--iters") {
            overrides.iterations = static_cast<int>(next("--iters"));
        } else if (arg == "--eg") {
            overrides.epsilon_g = next("--eg");
        } else if (arg == "--wsr") {
            overrides.weight_steer_rate = next("--wsr");
        } else if (arg == "--wk") {
            overrides.weight_curvature = next("--wk");
        } else if (arg == "--piece-dt") {
            overrides.piece_duration = next("--piece-dt");
        } else if (arg == "--mparc") {
            overrides.min_piece_arc = next("--mparc");
        } else if (arg == "--gate") {
            overrides.gate = true;
        } else if (arg == "--chain") {
            overrides.chain = true;
        } else if (arg == "--sra") {
            overrides.ramp_accel = next("--sra");
        } else if (arg == "--sa") {
            overrides.steer_angle_limit = next("--sa");
        } else if (arg == "--sr") {
            overrides.steer_rate_limit = next("--sr");
        } else if (arg == "--atcap") {
            overrides.at_cap = next("--atcap");
        } else if (arg == "--vcap") {
            overrides.v_cap = next("--vcap");
        } else if (arg == "--wssr") {
            overrides.weight_steer_spatial = next("--wssr");
        } else if (arg == "--lambda") {
            overrides.sample_intervals =
                static_cast<int>(next("--lambda"));
        } else {
            datasets.emplace_back(arg);
        }
    }
    if (datasets.empty()) {
        datasets = {"data/rub_park/data1.json"};
    }
    return Run(datasets, overrides);
}
