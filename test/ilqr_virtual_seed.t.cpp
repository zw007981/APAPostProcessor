#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

#include "../src/core/iLQR/ilqr_delivery.h"
#include "../src/core/post_processor.h"
#include "../src/util/data_loader.hpp"

namespace apa_post_processor {
namespace {
// 缺失信息只作用于传入的状态猜测，起点与几何目标在所有组完全相同。
enum class Guess { NOMINAL, POSE, FLAT_HEADING };
// 比较通用数值机制时，不改变任务代价、输入几何或迭代预算。
enum class Seed { NONE, JOINT, EXACT, FIXED_DAMPING };

// 对照组和实验组均限制为一次短接，避免靠换参考路径救援。
void RunInitialGuess(const std::string& file, Guess guess, Seed seed) {
    SCOPED_TRACE(file);
    SCOPED_TRACE(static_cast<int>(guess));
    SCOPED_TRACE(static_cast<int>(seed));
    ::apa::post_processor::OptimizeRequest request;
    ASSERT_EQ(DataLoader::LoadProtoFromJsonFile(file, request), LoadResult::SUCCESS);
    const auto vehicle = VehicleParams::FromProto(request.vehicle());
    const auto path = Path::FromProto(request.initial_path());
    const auto grid = GridMap::FromProto(request.environment());
    const ESDFMap map(grid);
    const VehicleFootprintModel footprint(vehicle, 233, 2, 2);
    nlohmann::json details;
    ASSERT_EQ(DataLoader::LoadJsonFile("data/ilqr_config.json", details),
              LoadResult::SUCCESS);
    iLQRConfig limits;
    LoadiLQRConfigOverrides(details, &limits);
    limits.clampToVehicleParams(vehicle);
    limits.inner_use_virtual_control = seed != Seed::NONE;
    if (seed == Seed::EXACT) {
        limits.inner_virtual_control_retention = 0.0;
    }
    if (seed == Seed::FIXED_DAMPING) {
        limits.inner_defect_damping_scale = 0.0;
    }
    const auto input = ShortcutShiftPoints(path, map, footprint, vehicle.wheelbase,
                                           limits.reference_delta_max, limits);
    auto planning = limits;
    planning.reference_delta_max /= 1.0 + limits.outer_inequality_tol;
    planning.synchronizeAmplitudeBounds();
    const iLQRReferenceBuilder builder(planning, vehicle);
    const auto reference = builder.build(input);
    auto states = reference.initial_states;
    if (guess != Guess::NOMINAL) {
        for (std::size_t k = 1; k < states.size(); ++k) {
            states[k].tail<4>().setZero();
            if (guess == Guess::FLAT_HEADING) {
                states[k](ILQR_IDX_THETA) = states.front()(ILQR_IDX_THETA);
            }
        }
    }
    const BicycleDynamics model(vehicle.wheelbase);
    const iLQREsdfConstraint obstacles(map, footprint, planning);
    const iLQRCostEvaluator cost(planning, &obstacles);
    ApaILQRSolver solver(planning, &model, &cost);
    const auto first = solver.solveStageOne(reference, states,
                                            reference.initial_controls);
    const auto& goal = path.back();
    iLQRPostStage post(limits, &builder, &solver, vehicle);
    const auto output = post.run(path, reference, first,
                                 TrajectoryPoint(goal.x, goal.y, goal.theta),
                                 map, footprint);
    const auto& report = first.report;
    std::cout << "[VC-INIT] " << file << " guess=" << static_cast<int>(guess)
              << " vc=" << static_cast<int>(seed)
              << " stage=" << static_cast<int>(report.status)
              << " output=" << static_cast<int>(output.status)
              << " initial=" << report.initial_physical_gap
              << " joint=" << report.joint_qps << " retained=" << report.retained_qps
              << " inner=" << report.total_inner_iterations
              << " replay=" << report.replay_error << std::endl;
    if (seed == Seed::NONE || seed == Seed::EXACT) {
        EXPECT_EQ(report.joint_qps, 0);
    }
    if (seed == Seed::JOINT) {
        EXPECT_GT(report.joint_qps, 0);
        EXPECT_GT(report.retained_qps, 0);
        ASSERT_FALSE(output.used_fallback) << output.diagnostics.failed_check;
    } else if (output.used_fallback) {
        return;
    }
    ASSERT_EQ(report.status, ApaILQRStatus::CONVERGED);
    if (seed != Seed::NONE) {
        EXPECT_DOUBLE_EQ(report.virtual_control_norm_inf, 0.0);
        EXPECT_LE(report.replay_error, 1e-8);
        // 从同一个固定初态仅用物理控制重建完整状态，不能重锚。
        iLQRState replay = states.front();
        for (std::size_t i = 0; i < first.controls.size(); ++i) {
            replay = model.step(replay, first.controls[i], reference.stepDt(i));
            ASSERT_LE((replay - first.states[i + 1]).cwiseAbs().maxCoeff(), 1e-8);
        }
    }
    const auto peaks = MeasureDelivery(output.trajectory);
    ASSERT_TRUE(peaks.valid);
    EXPECT_LE(peaks.speed, limits.reference_v_max);
    EXPECT_LE(peaks.acceleration, limits.reference_a_max);
    EXPECT_LE(peaks.steer, limits.reference_delta_max);
    EXPECT_LE(peaks.rate, limits.reference_omega_max);
    EXPECT_LE(peaks.jerk, limits.inner_jerk_max);
    EXPECT_LE(peaks.steer_acceleration, limits.inner_steer_accel_max);
}

TEST(VirtualSeedTest, RealInputsWithMissingStateGuesses) {
    for (const auto* file : {"data/rub_park/data1.json", "data/mid_park/data3.json",
                             "data/long_park/data6.json", "data/rub_park/data7.json"}) {
        for (const auto guess : {Guess::NOMINAL, Guess::POSE, Guess::FLAT_HEADING}) {
            for (const auto seed : {Seed::NONE, Seed::JOINT, Seed::EXACT,
                                    Seed::FIXED_DAMPING}) {
                RunInitialGuess(file, guess, seed);
            }
        }
    }
}
}
}
