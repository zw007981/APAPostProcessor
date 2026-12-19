#include <benchmark/benchmark.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

#include "core/MINCO_XY/minco_xy_feasibility_penalty.h"
#include "core/MINCO_XY/minco_xy_trajectory.h"

namespace apa_post_processor {
namespace {
constexpr double kCreepSpeed = 0.05;

// 生成 n 个 maneuver 的合成问题（前进/倒车交替、每段 4 片），
// 数据在计时循环外一次性生成，不计入基准耗时
struct BenchmarkProblem {
    MincoXyBoundaryCondition start;
    MincoXyBoundaryCondition end;
    std::vector<MincoXyGearPoint> gear_points;
    std::vector<MincoXyManeuverInput> maneuvers;
};

BenchmarkProblem BuildProblem(int num_maneuvers) {
    BenchmarkProblem problem;
    problem.start.position = {0.0, 0.0};
    problem.start.heading = 0.1;
    problem.start.direction_sign = 1.0;
    problem.end.position = {0.4 * num_maneuvers, 0.3 * num_maneuvers};
    problem.end.heading = 0.5;
    // 首末边界的方向签名必须与首/末 maneuver 一致（换挡必然反向）
    problem.end.direction_sign = ((num_maneuvers - 1) % 2 == 0) ? 1.0 : -1.0;
    problem.maneuvers.reserve(static_cast<std::size_t>(num_maneuvers));
    if (num_maneuvers > 1) {
        problem.gear_points.reserve(
            static_cast<std::size_t>(num_maneuvers - 1));
    }
    for (int i = 0; i < num_maneuvers; ++i) {
        MincoXyManeuverInput maneuver;
        maneuver.num_pieces = 4;
        maneuver.duration = 1.2 + 0.05 * i;
        maneuver.direction_sign = (i % 2 == 0) ? 1.0 : -1.0;
        maneuver.waypoints.reserve(3);
        for (int j = 1; j < maneuver.num_pieces; ++j) {
            maneuver.waypoints.push_back(
                {0.1 * j + 0.4 * i, 0.05 * j + 0.3 * i});
        }
        problem.maneuvers.push_back(maneuver);
        if (i + 1 < num_maneuvers) {
            MincoXyGearPoint gear;
            gear.position = {0.4 * (i + 1), 0.3 * (i + 1)};
            gear.heading = 0.2 + 0.1 * i;
            problem.gear_points.push_back(gear);
        }
    }
    return problem;
}

// 轨迹装配（K(T) 装配 + 块三对角求解）的端到端耗时，应随 maneuver 数
// 线性增长
void BM_MincoXyTrajectoryAssembly(benchmark::State& state) {
    const BenchmarkProblem problem =
        BuildProblem(static_cast<int>(state.range(0)));
    for (auto _ : state) {
        MincoXyTrajectory trajectory(kCreepSpeed);
        trajectory.setTrajectory(problem.start, problem.end,
                                 problem.gear_points, problem.maneuvers);
        double total_duration = trajectory.totalDuration();
        benchmark::DoNotOptimize(total_duration);
    }
}

// 按时刻求 0~3 阶导数的耗时（可行性罚与碰撞罚的采样热路径）
void BM_MincoXyTrajectoryEvaluate(benchmark::State& state) {
    const BenchmarkProblem problem =
        BuildProblem(static_cast<int>(state.range(0)));
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(problem.start, problem.end, problem.gear_points,
                             problem.maneuvers);
    const double total = trajectory.totalDuration();
    for (auto _ : state) {
        double accumulator = 0.0;
        for (int sample = 0; sample < 64; ++sample) {
            const double time = total * sample / 64.0;
            for (int order = 0; order <= 3; ++order) {
                accumulator += trajectory.evaluate(time, order).squaredNorm();
            }
        }
        benchmark::DoNotOptimize(accumulator);
    }
}

// jerk 闭式代价 + 式 6/7 梯度 + 式 70/71 伴随反传的完整一趟耗时
void BM_MincoXyTrajectoryGradients(benchmark::State& state) {
    const BenchmarkProblem problem =
        BuildProblem(static_cast<int>(state.range(0)));
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(problem.start, problem.end, problem.gear_points,
                             problem.maneuvers);
    for (auto _ : state) {
        const MincoXyJerkTerms terms = trajectory.jerkTerms();
        const MincoXyAdjointGradients adjoint =
            trajectory.propagateAdjoint(terms.gradients.x, terms.gradients.y);
        double waypoint_gradient = adjoint.waypoints.front().front().x();
        benchmark::DoNotOptimize(waypoint_gradient);
    }
}

// 可行性罚沿轨迹的梯形积分聚合（式 62/63 的代价 + 式 10–14 梯度链）
void BM_MincoXyFeasibilityAccumulate(benchmark::State& state) {
    const BenchmarkProblem problem =
        BuildProblem(static_cast<int>(state.range(0)));
    MincoXyConfig config;
    config.creep_speed = kCreepSpeed;
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(problem.start, problem.end, problem.gear_points,
                             problem.maneuvers);
    const MincoXyFeasibilityPenalty penalty(config);
    for (auto _ : state) {
        const MincoXyFeasibilityResult result = penalty.accumulate(trajectory);
        double cost = result.cost;
        benchmark::DoNotOptimize(cost);
    }
}

BENCHMARK(BM_MincoXyTrajectoryAssembly)->Arg(1)->Arg(4)->Arg(16);
BENCHMARK(BM_MincoXyTrajectoryEvaluate)->Arg(1)->Arg(4)->Arg(16);
BENCHMARK(BM_MincoXyTrajectoryGradients)->Arg(1)->Arg(4)->Arg(16);
BENCHMARK(BM_MincoXyFeasibilityAccumulate)->Arg(1)->Arg(4)->Arg(16);
}  // namespace
}  // namespace apa_post_processor
