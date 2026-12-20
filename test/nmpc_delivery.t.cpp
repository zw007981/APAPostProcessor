#include <gtest/gtest.h>

#include <fstream>

#include "../src/core/NMPC/bicycle_model_jerk.h"
#include "../src/core/NMPC/delivery.h"
#include "../src/core/NMPC/sweep.h"
#include "../src/core/NMPC/vehicle_circle_geometry.h"

namespace apa_post_processor {
namespace {
using namespace nmpc_delivery;

// 对称三相跃度让起止状态严格静止，便于单独注入错误。
class NmpcDeliveryTest : public testing::Test {
   protected:
    // 测试车辆尺寸和能力。
    VehicleParams car{5, 1.9, 3, 0.47728, 1.1};
    // 两排外圆。
    VehicleFootprintModel footprint{car, 233, 2, 2};
    // 空旷地图。
    ESDFMap field{GridMap(0.1, 240, 160, Position{-8, -8}, {})};
    // 停车与交付阈值。
    NMPCConfig config;
    // 起终点请求。
    Path path;
    // 七维求解候选。
    NmpcSolver::Result solved;
    // 参考时间轴和候选。
    Trajectory reference;
    // 区间标签。
    std::vector<int> labels;
    // 构造精确的第一段。
    void SetUp() override {
        labels.reserve(32);
        reference.reserve(33);
        solved.trajectory.x.reserve(33);
        solved.trajectory.u.reserve(32);
        solved.trajectory.x.emplace_back(stc_SQP::Vector::Zero(7));
        solved.converged = true;
        solved.report.reason = stc_SQP::StopReason::CONVERGED;
        solved.report.accepted = 1;
        this->point(0);
        this->leg(1, 1);
    }
    // 同步原始参考与请求末点。
    void point(double t) {
        const auto& x = solved.trajectory.x.back();
        TrajectoryPoint sample(x(0), x(1), x(2));
        sample.setV(x(3));
        sample.setDelta(x(4));
        sample.setA(x(5));
        sample.setDeltaDot(x(6));
        sample.setT(t);
        reference.push_back(sample);
        path.addPoint(Pose(x(0), x(1), x(2)));
    }
    // 以真实常控制生成下一个打靶点。
    void step(int sign, double dt, double jerk, double beta = 0) {
        auto& candidate = solved.trajectory;
        candidate.u.emplace_back(Eigen::Vector2d{jerk, beta});
        stc_SQP::Vector next;
        BicycleModelJerk(car.wheelbase)
            .discretize(candidate.x.back(), candidate.u.back(), dt, sign, next);
        candidate.x.push_back(next);
        labels.push_back(sign);
        this->point(reference.back().getT() + dt);
    }
    // 增加一次完整的起停动作。
    void leg(int sign, double h) {
        this->step(sign, h, sign);
        this->step(sign, 2 * h, -sign);
        this->step(sign, h, sign);
    }
    // 重新评估求解和参考两类候选。
    Selection run() const {
        return Select({path, car, footprint, field, config}, solved, reference,
                      labels);
    }
};

TEST_F(NmpcDeliveryTest, SeparatesFullDegradedFallbackAndFailure) {
    EXPECT_EQ(this->run().report.at("source"), "nmpc");
    solved.converged = false;
    solved.report.reason = stc_SQP::StopReason::ITERATION_LIMIT;
    EXPECT_EQ(this->run().report.at("source"), "degraded");
    solved.trajectory = {};
    solved.report = {};
    const auto fallback = this->run();
    EXPECT_EQ(fallback.report.at("source"), "preprocessing");
    EXPECT_TRUE(fallback.report.at("passed"));
    ASSERT_EQ(fallback.trajectory.size(), 4u);
    EXPECT_EQ(fallback.path.size(), fallback.trajectory.size());
    reference[2].setV(99);
    const auto invalid = this->run();
    EXPECT_TRUE(invalid.trajectory.empty());
    EXPECT_TRUE(invalid.path.empty());
    EXPECT_FALSE(invalid.report.at("passed"));
}

TEST_F(NmpcDeliveryTest, RejectsUnprovenAndInconsistentCandidates) {
    solved.report = {};
    reference[1].setDeltaDot(std::numeric_limits<double>::quiet_NaN());
    EXPECT_TRUE(this->run().trajectory.empty());
    solved.report.reason = stc_SQP::StopReason::CONVERGED;
    solved.report.accepted = 1;
    solved.trajectory.x[2](1) += 0.01;
    EXPECT_TRUE(this->run().trajectory.empty());
    solved.trajectory.x[2](1) -= 0.01;
    reference[1].setDeltaDot(0);
    reference[2].setT(reference[1].getT());
    EXPECT_TRUE(this->run().trajectory.empty());
    reference[2].setT(3);
    path.getManeuvers().front().points.front().x += 0.01;
    EXPECT_TRUE(this->run().trajectory.empty());
}

TEST_F(NmpcDeliveryTest, HoldsStationarySteeringAndShiftContract) {
    this->step(0, 0.25, 0, 0.5);
    this->step(0, 0.25, 0, -0.5);
    this->leg(-1, 0.5);
    const auto result = this->run();
    ASSERT_TRUE(result.report.at("passed")) << result.report.dump();
    EXPECT_EQ(result.report.at("shifts"), 1);
    EXPECT_EQ(result.report.at("dwell_windows"), 1);
    EXPECT_EQ(result.path.numManeuvers(), 2u);
    config.resampler.allow_stationary_steering = false;
    EXPECT_TRUE(this->run().trajectory.empty());
    config.resampler.allow_stationary_steering = true;
    config.resampler.parallel_shift = false;
    EXPECT_TRUE(this->run().trajectory.empty());
    config.resampler.parallel_shift = true;
    config.resampler.shift_duration = 0.6;
    EXPECT_TRUE(this->run().trajectory.empty());
}

// 先持角0.25秒，再打轮0.25秒，最后持角0.25秒。
// 并行换挡可覆盖整个停车窗，串行只能使用首次打轮前的连续持角。
TEST_F(NmpcDeliveryTest, DelayedSteeringSeparatesWindowAndInitialHold) {
    this->step(0, 0.25, 0);
    this->step(0, 0.125, 0, 0.5);
    this->step(0, 0.125, 0, -0.5);
    this->step(0, 0.25, 0);
    this->leg(-1, 0.5);
    config.resampler.parallel_shift = true;
    config.resampler.shift_duration = 0.75;
    const auto parallel = this->run();
    ASSERT_TRUE(parallel.full) << parallel.report.dump();
    EXPECT_DOUBLE_EQ(parallel.report.at("dwell_s").get<double>(), 0.75);
    EXPECT_EQ(parallel.report.at("runs"), parallel.path.numManeuvers());
    config.resampler.shift_duration = 0.751;
    EXPECT_TRUE(this->run().trajectory.empty());

    config.resampler.parallel_shift = false;
    config.resampler.shift_duration = 0.5;
    const auto serial = this->run();
    EXPECT_TRUE(serial.trajectory.empty());
    EXPECT_EQ(serial.report.at("candidate").at("reason"), "shift dwell too short");
    config.resampler.shift_duration = 0.25;
    EXPECT_TRUE(this->run().full);
}

// 白盒检查只读格心缓冲区，区分未建索引与已扫描的空地图。
class SweepProbe : public nmpc_delivery::detail::SweepWorkspace {
   public:
    // 沿用单次选解的工作区构造方式。
    using SweepWorkspace::SweepWorkspace;
    // 仅供检查索引生命周期。
    using SweepWorkspace::cells_;
};

TEST_F(NmpcDeliveryTest, SweepReusesCellsOnlyInsideOneSelection) {
    const auto centers = vehicle_circle_geometry::ExtractLocalCircleCenters(
        footprint, CircleType::OUTER);
    const std::vector<double> dt{1, 2, 1};
    const auto& curve = solved.trajectory;
    const auto sweep = [&](SweepProbe& probe) {
        return probe.check(curve, curve.x.front(), dt, centers);
    };
    SweepProbe empty({path, car, footprint, field, config});
    EXPECT_FALSE(empty.cells_.has_value());
    EXPECT_TRUE(sweep(empty).at("passed"));
    ASSERT_TRUE(empty.cells_.has_value());
    EXPECT_TRUE(empty.cells_->empty());

    const ESDFMap occupied(
        GridMap(0.1, 240, 160, Position{-8, -8}, {{0, 0}, {1, 0}}));
    SweepProbe blocked({path, car, footprint, occupied, config});
    EXPECT_FALSE(sweep(blocked).at("passed"));
    ASSERT_TRUE(blocked.cells_.has_value());
    ASSERT_EQ(blocked.cells_->size(), 2u);
    const auto& first = blocked.cells_->front();
    EXPECT_FALSE(sweep(blocked).at("passed"));
    EXPECT_EQ(&first, &blocked.cells_->front());
    EXPECT_TRUE(sweep(empty).at("passed"));
}

TEST_F(NmpcDeliveryTest, RechecksReconnectionAndKeepsOriginalOnFailure) {
    this->step(0, 0.5, 0);
    this->leg(-1, 0.2);
    this->step(0, 0.5, 0);
    this->leg(1, 0.5);
    config.terminal_position_error_threshold = 0.001;
    const auto result = this->run();
    ASSERT_TRUE(result.report.at("passed"));
    EXPECT_FALSE(result.report.at("reconnection").at("passed"));
    EXPECT_EQ(result.path.numManeuvers(), 3u);
    EXPECT_EQ(result.report.at("shifts"), 2);
    EXPECT_NEAR(result.trajectory.back().x, path.back().x, 1e-10);
    config.terminal_position_error_threshold = 0.05;
    const auto merged = this->run();
    ASSERT_TRUE(merged.report.at("reconnection").at("passed"));
    EXPECT_EQ(merged.path.numManeuvers(), 1u);
    EXPECT_EQ(merged.report.at("runs"), merged.path.numManeuvers());
    EXPECT_EQ(merged.report.at("original").at("runs"), 3);
    EXPECT_EQ(merged.path.size(), merged.trajectory.size());
    EXPECT_EQ(merged.report.at("shifts"), 0);
    EXPECT_NEAR(merged.trajectory.back().x, 2.25, 1e-9);
}

// 原始未收敛数据含局部打靶缺陷，不能用几何非空覆盖复演失败。
TEST_F(NmpcDeliveryTest, RejectsHistoricalData7AtOriginalInterval) {
    std::ifstream stream(std::string(PROJECT_ROOT_DIR) +
                         "/test/data/nmpc_data7_rejected.json");
    const auto data = nlohmann::json::parse(stream);
    path = {};
    const auto start = data.at("start"), goal = data.at("goal");
    path.addPoint(Pose(start[0], start[1], start[2]));
    path.addPoint(Pose(goal[0], goal[1], goal[2]));
    labels = data.at("directions").get<std::vector<int>>();
    solved.trajectory.resize(labels.size(), 7, 2);
    reference.clear();
    reference.reserve(labels.size() + 1);
    double time = 0;
    for (std::size_t i = 0; i <= labels.size(); ++i) {
        const auto x = data.at("states")[i].get<std::array<double, 7>>();
        solved.trajectory.x[i] = Eigen::Map<const stc_SQP::Vector>(x.data(), 7);
        TrajectoryPoint sample;
        sample.setT(time);
        reference.push_back(sample);
        if (i < labels.size()) {
            const auto u = data.at("controls")[i].get<std::array<double, 2>>();
            solved.trajectory.u[i] = Eigen::Vector2d{u[0], u[1]};
            time += data.at("dt")[i].get<double>();
        }
    }
    for (bool converged : {true, false}) {
        solved.converged = converged;
        solved.report.reason = converged ? stc_SQP::StopReason::CONVERGED
                                         : stc_SQP::StopReason::ITERATION_LIMIT;
        const auto result = this->run();
        EXPECT_TRUE(result.trajectory.empty());
        EXPECT_FALSE(result.report.at("passed"));
        EXPECT_EQ(result.report.at("candidate").at("failure_step"), 74);
    }
}
}
}

namespace apa_post_processor {
namespace {
// 正时长大步跨过障碍，左右打靶点都在安全区。
TEST_F(NmpcDeliveryTest, RejectsSweptBodyAndMapBoundary) {
    const VehicleParams small(0.6, 0.4, 0.35, 0.5, 0.2);
    const VehicleFootprintModel circles(small, 233, 2, 2);
    for (double x : {0.0, 1.1, 2.0}) {
        const ESDFMap obstacle(
            GridMap(0.05, 160, 120, Position{-3, -3}, {{x, 0}}));
        const auto result = Select({path, small, circles, obstacle, config},
                                   solved, reference, labels);
        EXPECT_TRUE(result.trajectory.empty());
        EXPECT_FALSE(result.report.at("candidate").at("sweep").at("passed"));
        EXPECT_FALSE(result.report.at("reference").at("passed"));
    }
    const ESDFMap edge(GridMap(0.05, 106, 120, Position{-3, -3}, {}));
    const auto outside =
        Select({path, small, circles, edge, config}, solved, reference, labels);
    EXPECT_TRUE(outside.trajectory.empty());
}

// 候选稍长，前缘触及占据格。参考独立复演后可以回退。
TEST_F(NmpcDeliveryTest, CollisionFallbackNeverLeaksRejectedSamples) {
    const VehicleParams small(0.6, 0.4, 0.35, 0.5, 0.2, 1.5, -2);
    const VehicleFootprintModel circles(small, 233, 2, 2);
    const ESDFMap obstacle(
        GridMap(0.02, 400, 300, Position{-3, -3}, {{2.44, 0}}));
    for (auto& x : solved.trajectory.x) {
        x(0) *= 1.02;
        x(3) *= 1.02;
        x(5) *= 1.02;
    }
    for (auto& u : solved.trajectory.u) {
        u(0) *= 1.02;
    }
    const auto result = Select({path, small, circles, obstacle, config}, solved,
                               reference, labels);
    ASSERT_TRUE(result.report.at("passed")) << result.report.dump();
    EXPECT_EQ(result.report.at("source"), "preprocessing");
    EXPECT_FALSE(result.report.at("converged"));
    EXPECT_FALSE(result.report.at("candidate").at("passed"));
    EXPECT_NEAR(result.path.back().x, 2.0, 1e-10);
    EXPECT_NEAR(result.trajectory.back().x, 2.0, 1e-10);
}

TEST_F(NmpcDeliveryTest, RawOccupancySurvivesCopyAndDiffersFromPaddedEdges) {
    const ESDFMap original(GridMap(0.1, 50, 40, Position{}, {{2, 1}}));
    auto copied = original;
    field = std::move(copied);
    EXPECT_TRUE(field.isOccupiedCell(0, 0));
    EXPECT_FALSE(field.rawOccupied(0, 0));
    EXPECT_TRUE(field.rawOccupied(10, 20));
    EXPECT_TRUE(field.rawOccupied(-1, 0));
}
}
}

namespace apa_post_processor {
namespace {
// 打靶点在位置门内，但实际控制复演终点在门外。
TEST_F(NmpcDeliveryTest, ChecksReplayedParkingTarget) {
    path.getManeuvers().back().points.back().x += 0.05001;
    solved.trajectory.x.back()(0) += 0.00002;
    reference.back().x += 0.00002;
    const auto result = this->run();
    EXPECT_TRUE(result.trajectory.empty());
    EXPECT_FALSE(result.report.at("passed"));
}

// 换挡时间满足且转角恒定时，禁用停车打轮仍能交付。
TEST_F(NmpcDeliveryTest, SerialShiftWithSteeringHeld) {
    this->step(0, 0.5, 0);
    this->leg(-1, 0.4);
    config.resampler.allow_stationary_steering = false;
    config.resampler.parallel_shift = false;
    const auto result = this->run();
    ASSERT_TRUE(result.report.at("passed"));
    EXPECT_EQ(result.report.at("dwell_s"), 0.5);
    EXPECT_EQ(result.report.at("shifts"), 1);
    EXPECT_EQ(result.trajectory.size(), reference.size());
    solved.trajectory.x[4](2) += 0.001;
    reference[4].theta += 0.001;
    EXPECT_TRUE(this->run().trajectory.empty());
}

// 缺失的求解证明和到限后端都不得标记为完整收敛。
TEST_F(NmpcDeliveryTest, FailedBackendKeepsDiagnosticsOnly) {
    solved.converged = false;
    solved.report.reason = stc_SQP::StopReason::QP_FAILURE;
    solved.report.iterations.emplace_back();
    solved.report.iterations.back().status =
        stc_SQP::QPSolverStatus::MAX_ITER_REACHED;
    auto result = this->run();
    EXPECT_TRUE(result.fallback);
    EXPECT_EQ(result.report.at("sqp").at("stop"), "qp_iteration_limit");
    EXPECT_FALSE(result.report.at("candidate").at("eligible"));
    EXPECT_FALSE(result.report.at("converged"));
}
}
}

namespace apa_post_processor {
namespace {
// 两个禁止停车转向的区间即便各自变角很小，也不能累计偷转。
TEST_F(NmpcDeliveryTest, DetectsAccumulatedSteeringAtStandstill) {
    config.resampler.allow_stationary_steering = false;
    for (int k = 0; k < 4; ++k) {
        this->step(0, 1, 0, 0.75e-6);
        this->step(0, 1, 0, -0.75e-6);
    }
    EXPECT_TRUE(this->run().trajectory.empty());
}
}
}
