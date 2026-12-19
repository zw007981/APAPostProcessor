#include <benchmark/benchmark.h>

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <vector>

#include "core/MINCO_XY/minco_xy_config.h"
#include "core/MINCO_XY/minco_xy_esdf_penalty.h"
#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
#include "core/MINCO_XY/minco_xy_solver.h"
#include "core/MINCO_XY/minco_xy_trajectory.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {
// 计时场景：16m×16m 直墙栅格（第 0 列整列占据），标准车辆三外圆模型；
// 全部几何在计时循环外一次性构造，只有求解过程计入耗时
constexpr double kResolution = 0.125;
constexpr int kMapCols = 128;
constexpr int kMapRows = 128;
constexpr double kCreepSpeed = 0.05;
constexpr double kNominalPieceLength = 0.75;

// 求解场景包：栅格/距离场/外圆模型/解析后的初值一次性构造（不计入计时）
struct SolverScenario {
    GridMap grid_map;
    ESDFMap esdf_map;
    VehicleFootprintModel footprint_model;
    MincoXySegmentResult estimate;
    MincoXyConfig config;
    // 轨迹表示层与两个罚层：逐组件耗时分解用（与求解器内部同源）
    MincoXyTrajectory trajectory;
};

std::vector<Position> BuildWallCells() {
    std::vector<Position> cells;
    cells.reserve(kMapRows);
    for (int row = 0; row < kMapRows; ++row) {
        cells.emplace_back(Position{0.0, row * kResolution});
    }
    return cells;
}

// 直行/往返的逐段位移序列展开成逐 maneuver 的初值：每段按标称片长等分，
// 段内路径点按弧长等距，方向由位移符号给出（负号即倒车）
std::vector<MincoXyManeuverEstimate> BuildManeuvers(
    const std::vector<double>& leg_lengths) {
    std::vector<MincoXyManeuverEstimate> maneuvers;
    maneuvers.reserve(leg_lengths.size());
    for (const double signed_length : leg_lengths) {
        const int num_pieces = std::max(
            1, static_cast<int>(std::llround(
                   std::abs(signed_length) / kNominalPieceLength)));
        MincoXyManeuverEstimate maneuver;
        maneuver.direction =
            (signed_length >= 0.0) ? Direction::FORWARD : Direction::BACKWARD;
        maneuver.duration = 1.0 * num_pieces;
        maneuver.direction_sign = (signed_length >= 0.0) ? 1.0 : -1.0;
        maneuver.waypoints.reserve(
            static_cast<std::size_t>(num_pieces - 1));
        for (int i = 1; i < num_pieces; ++i) {
            const double along =
                signed_length * static_cast<double>(i) / num_pieces;
            maneuver.waypoints.emplace_back(Eigen::Vector2d(4.0 + along, 5.0));
        }
        maneuvers.push_back(std::move(maneuver));
    }
    return maneuvers;
}

// 初值（含方向与片结构信息）转轨迹层输入：把片数/时长/路径点/方向签名
// 重新打包，逐组件耗时分解与求解器内部走同一套轨迹表示
std::vector<MincoXyManeuverInput> ToTrajectoryInput(
    const std::vector<MincoXyManeuverEstimate>& estimates) {
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(estimates.size());
    for (const MincoXyManeuverEstimate& estimate : estimates) {
        MincoXyManeuverInput input;
        input.num_pieces =
            static_cast<int>(estimate.waypoints.size()) + 1;
        input.duration = estimate.duration;
        input.waypoints = estimate.waypoints;
        input.direction_sign = estimate.direction_sign;
        inputs.push_back(std::move(input));
    }
    return inputs;
}

// 由位移序列拼出完整初值：换挡点位置即各段累计位移处（航向全程为 0），
// 首末边界的方向签名取首/末 maneuver
MincoXySegmentResult BuildEstimate(const std::vector<double>& leg_lengths) {
    MincoXySegmentResult estimate;
    estimate.maneuvers = BuildManeuvers(leg_lengths);
    double x = 4.0;
    for (std::size_t i = 0; i + 1 < leg_lengths.size(); ++i) {
        x += leg_lengths[i];
        estimate.gear_points.push_back(
            MincoXyGearPoint{Eigen::Vector2d(x, 5.0), 0.0});
    }
    for (const double signed_length : leg_lengths) {
        x += signed_length;
    }
    estimate.start.position = Eigen::Vector2d(4.0, 5.0);
    estimate.start.heading = 0.0;
    estimate.start.direction_sign = estimate.maneuvers.front().direction_sign;
    estimate.end.position = Eigen::Vector2d(x, 5.0);
    estimate.end.heading = 0.0;
    estimate.end.direction_sign = estimate.maneuvers.back().direction_sign;
    return estimate;
}

SolverScenario MakeScenario(const std::vector<double>& leg_lengths) {
    const GridMap grid_map(kResolution, kMapCols, kMapRows, Position{0.0, 0.0},
                           BuildWallCells());
    const ESDFMap esdf_map(grid_map);
    const VehicleFootprintModel footprint_model(
        VehicleParams(4.3, 1.8, 2.7, 0.6, 0.8), 233, 2, 4);
    const MincoXySegmentResult estimate = BuildEstimate(leg_lengths);
    MincoXyConfig config;
    config.creep_speed = kCreepSpeed;
    MincoXyTrajectory trajectory(config.creep_speed);
    trajectory.setTrajectory(estimate.start, estimate.end,
                             estimate.gear_points,
                             ToTrajectoryInput(estimate.maneuvers));
    return SolverScenario{grid_map, esdf_map, footprint_model, estimate, config,
                          trajectory};
}

// 单次完整求解（含初值校验、L-BFGS 迭代、最终诊断装配与违反定位）
void BM_MincoXySolverStraightSolve(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({6.0});
    const MincoXySolver solver(scenario.config);
    for (auto _ : state) {
        (void)_;
        MincoXySolverResult result = solver.solve(
            scenario.estimate, scenario.esdf_map, scenario.footprint_model);
        benchmark::DoNotOptimize(result.status);
        benchmark::DoNotOptimize(result.final_cost);
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

// 单次完整求解（三个 maneuver 含两次换挡：换挡点蠕行边界 + 共享路径点
// 使块三对角系统的耦合更紧，是主求解器的最重形态）
void BM_MincoXySolverManeuverShuttleSolve(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({2.5, -1.5, 2.5});
    const MincoXySolver solver(scenario.config);
    for (auto _ : state) {
        (void)_;
        MincoXySolverResult result = solver.solve(
            scenario.estimate, scenario.esdf_map, scenario.footprint_model);
        benchmark::DoNotOptimize(result.status);
        benchmark::DoNotOptimize(result.final_cost);
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

// 组件耗时分解 1：jerk 闭式代价与段时长微分（块三对角解算的主体）
void BM_MincoXySolverJerkTerms(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({2.5, -1.5, 2.5});
    for (auto _ : state) {
        (void)_;
        MincoXyJerkTerms jerk = scenario.trajectory.jerkTerms();
        benchmark::DoNotOptimize(jerk.cost);
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

// 组件耗时分解 2：五类可行性罚的梯形积分聚合
void BM_MincoXySolverFeasibilityAccumulate(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({2.5, -1.5, 2.5});
    const MincoXyFeasibilityPenalty penalty(scenario.config);
    for (auto _ : state) {
        (void)_;
        MincoXyFeasibilityResult feasible =
            penalty.accumulate(scenario.trajectory);
        benchmark::DoNotOptimize(feasible.cost);
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

// 组件耗时分解 3：ESDF 双标准罚的聚合（外圆查询是最大头）
void BM_MincoXySolverEsdfAccumulate(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({2.5, -1.5, 2.5});
    const MincoXyEsdfPenalty penalty(scenario.esdf_map,
                                     scenario.footprint_model,
                                     scenario.config);
    for (auto _ : state) {
        (void)_;
        MincoXyEsdfResult esdf = penalty.accumulate(scenario.trajectory);
        benchmark::DoNotOptimize(esdf.cost);
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

// 组件耗时分解 4：系数梯度到路径点/换挡点/时长的伴随反传
void BM_MincoXySolverAdjointPropagation(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({2.5, -1.5, 2.5});
    const int num_maneuvers = scenario.trajectory.numManeuvers();
    std::vector<MincoXyCoeffMatrix> coefficient_gradient_x(
        static_cast<std::size_t>(num_maneuvers));
    std::vector<MincoXyCoeffMatrix> coefficient_gradient_y(
        static_cast<std::size_t>(num_maneuvers));
    for (int i = 0; i < num_maneuvers; ++i) {
        const double scale = 1e-3 * (1.0 + static_cast<double>(i));
        coefficient_gradient_x[static_cast<std::size_t>(i)] =
            MincoXyCoeffMatrix::Constant(
                MincoXyTrajectory::COEFFS_PER_PIECE,
                scenario.trajectory.numPieces(i), scale);
        coefficient_gradient_y[static_cast<std::size_t>(i)] =
            MincoXyCoeffMatrix::Constant(
                MincoXyTrajectory::COEFFS_PER_PIECE,
                scenario.trajectory.numPieces(i), -0.5 * scale);
    }
    for (auto _ : state) {
        (void)_;
        MincoXyAdjointGradients adjoint = scenario.trajectory.propagateAdjoint(
            coefficient_gradient_x, coefficient_gradient_y);
        benchmark::DoNotOptimize(adjoint.durations[0]);
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

// 组件耗时分解 5：轨迹重建（K(T) 装配 + 块三对角求解 + 段边界速度合成）。
// 该步在每个目标求值里都要重做一次，是"求解总耗时 − 四个组件之和"的主要差项
void BM_MincoXySolverTrajectoryBuild(benchmark::State& state) {
    const SolverScenario scenario = MakeScenario({2.5, -1.5, 2.5});
    const std::vector<MincoXyManeuverInput> maneuvers =
        ToTrajectoryInput(scenario.estimate.maneuvers);
    for (auto _ : state) {
        (void)_;
        MincoXyTrajectory trajectory(scenario.config.creep_speed);
        trajectory.setTrajectory(scenario.estimate.start,
                                 scenario.estimate.end,
                                 scenario.estimate.gear_points, maneuvers);
        benchmark::DoNotOptimize(trajectory.totalDuration());
    }
    state.SetItemsProcessed(static_cast<std::int64_t>(state.iterations()));
}

BENCHMARK(BM_MincoXySolverStraightSolve)->Unit(benchmark::kMillisecond);
BENCHMARK(BM_MincoXySolverManeuverShuttleSolve)->Unit(benchmark::kMillisecond);
BENCHMARK(BM_MincoXySolverTrajectoryBuild)->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_MincoXySolverJerkTerms)->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_MincoXySolverFeasibilityAccumulate)->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_MincoXySolverEsdfAccumulate)->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_MincoXySolverAdjointPropagation)->Unit(benchmark::kMicrosecond);
}  // namespace
}  // namespace apa_post_processor
