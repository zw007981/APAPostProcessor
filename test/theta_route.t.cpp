#include "../src/core/MINCO_THETA_S/theta_route.h"

#include <gtest/gtest.h>

#include "../src/core/post_processor.h"

namespace apa_post_processor::theta_route {
namespace {
// 两个方向共用后轴位姿。测试跨主值边界时不能把车头翻转。
Path Example(int sign) {
    Path path;
    const double heading = PI - 0.01;
    for (int i = 0; i <= 40; ++i) {
        const double s = sign * 0.1 * std::min(i, 40 - i);
        path.addPoint({s * std::cos(heading), s * std::sin(heading), heading});
    }
    path.finalize();
    return path;
}

TEST(ThetaRoute, ClockAndPublicPath) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(GridMap(0.1, 200, 200, {-10, -10}, {}));
    const PostProcessor processor(car, model, field);
    for (const int sign : {-1, 1}) {
        MincoThetaSConfig config;
        LoadMincoThetaSConfigOverrides({{"delivery",
                                         {{"enabled", true},
                                          {"shortcuts", false},
                                          {"fusion", false},
                                          {"prune", false},
                                          {"resteer", false}}}},
                                       &config);
        const auto result =
            processor.optimizeMincoThetaS(Example(sign), config);
        ASSERT_TRUE(result.success) << result.message;
        EXPECT_EQ(result.final_maneuvers, 2);
        const auto& points = result.optimized_trajectory.points();
        ASSERT_EQ(result.optimized_path.size(), points.size());
        size_t index = 0;
        result.optimized_path.forEach([&](const auto& p) {
            EXPECT_EQ(points[index].getT(), p.getT());
            EXPECT_EQ(points[index++].getDelta(), p.getDelta());
        });
        EXPECT_EQ(points.front().getV(), 0);
        EXPECT_EQ(points.back().getV(), 0);
        EXPECT_EQ(points.front().getT(), 0);
        double dwell = 0;
        for (size_t i = 1; i < points.size(); ++i) {
            const auto& p = points[i - 1];
            const auto& q = points[i];
            EXPECT_GT(q.getT(), p.getT());
            EXPECT_LE(q.getT() - p.getT(), 0.10000001);
            if (q.getV() == 0 && p.getV() == 0) {
                EXPECT_EQ(p.x, q.x);
                EXPECT_EQ(p.theta, q.theta);
                dwell += q.getT() - p.getT();
            }
        }
        EXPECT_NEAR(dwell, 0.5, 1e-8);
    }
}

TEST(ThetaRoute, ConfigurationRejectsInvalidBounds) {
    MincoThetaSConfig c;
    for (const auto& invalid :
         std::vector<nlohmann::json>{{{"step", 0}},
                                     {{"iterations", -1}},
                                     {{"resteer", 1}},
                                     {{"unknown", 1}},
                                     {{"shift", -1}},
                                     {{"intervals", 1.5}}}) {
        EXPECT_THROW(
            LoadMincoThetaSConfigOverrides({{"delivery", invalid}}, &c),
            std::invalid_argument);
    }
}

TEST(ThetaRoute, StopCapabilityAndBudget) {
    DeliveryOptions options;
    options.resteer = false;
    EXPECT_THROW(DwellTime(0.4, -0.4, 0.4, options), std::domain_error);
    EXPECT_EQ(DwellTime(0.3, 0.3, 0.4, options), 0.5);
    options.resteer = true;
    EXPECT_NEAR(DwellTime(0.4, -0.4, 0.4, options), 2.0, 1e-12);
    options.parallel = false;
    EXPECT_NEAR(DwellTime(0.4, -0.4, 0.4, options), 2.5, 1e-12);
    EXPECT_GE(DwellTime(0, 0.615152, 0.4, options), 1.53788);
}

TEST(ThetaRoute, CollisionCannotReturnTrajectory) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(GridMap(0.1, 200, 200, {-10, -10}, {{0, 0}}));
    const PostProcessor processor(car, model, field);
    MincoThetaSConfig config;
    config.delivery.enabled = true;
    const auto result = processor.optimizeMincoThetaS(Example(1), config);
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.optimized_trajectory.empty());
    EXPECT_TRUE(result.optimized_path.empty());
    EXPECT_FALSE(result.theta_report.empty());
}
}
}

namespace apa_post_processor::theta_route {
namespace {
// 逐列扰动长度和两侧共享系数，包含偏置外圆的地图导数。
TEST(ThetaRoute, JointDerivatives) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(
        GridMap(0.1, 200, 200, {-10.037, -10.023}, {{-1.23, 1.02}}));
    const auto path = Example(1);
    MincoThetaSConfig config;
    config.delivery.resteer = false;
    const Context ctx{path,
                      car,
                      model,
                      field,
                      config,
                      vehicle_circle_geometry::ExtractLocalCircleCenters(
                          model, CircleType::OUTER),
                      {}};
    const Topology source{{{{0, 0, 3.13}, {-2, 0, -3.12}}, 1, {0}},
                          {{{-2, 0, -3.12}, {0, 0, 3.13}}, -1, {1}}};
    auto solution = Optimize(ctx, source);
    ASSERT_EQ(solution.x.size(), 9);
    solution.x << 1.77, 1.65, -0.13, 0.2, -0.4, 0.17, -0.09, 0.16, 0.24;
    Vector gradient;
    const double cost = Objective(ctx, solution, gradient);
    EXPECT_GT(cost, 0);
    for (int i = 0; i < gradient.size(); ++i) {
        const double original = solution.x[i];
        Vector unused;
        solution.x[i] = original + 1e-6;
        const double plus = Objective(ctx, solution, unused);
        solution.x[i] = original - 1e-6;
        const double minus = Objective(ctx, solution, unused);
        solution.x[i] = original;
        EXPECT_NEAR((plus - minus) / 2e-6, gradient[i],
                    1e-5 * std::max(1., std::abs(gradient[i])));
    }
}

// 交付后的字段篡改或重复时间不能通过最终一次核验。
TEST(ThetaRoute, RejectAfterTransformation) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(GridMap(0.1, 200, 200, {-10, -10}, {}));
    const auto path = Example(1);
    MincoThetaSConfig config;
    config.delivery.enabled = true;
    config.wheelbase = car.wheelbase;
    const Context ctx{path,
                      car,
                      model,
                      field,
                      config,
                      vehicle_circle_geometry::ExtractLocalCircleCenters(
                          model, CircleType::OUTER),
                      {}};
    const auto plan = Plan(path, car, model, field, config);
    ASSERT_TRUE(plan.success);
    const Output original{plan.optimized_trajectory, plan.optimized_path, {}};
    EXPECT_NO_THROW(CheckSamples(ctx, original));
    auto bad = original;
    bad.trajectory.back().setDelta(0.9);
    EXPECT_THROW(CheckSamples(ctx, bad), std::domain_error);
    bad.path.getManeuvers().back().points.back().setDelta(0.9);
    EXPECT_THROW(CheckSamples(ctx, bad), std::domain_error);
    bad = original;
    bad.trajectory[1].setT(0);
    bad.path.getManeuvers().front().points[1].setT(0);
    EXPECT_THROW(CheckSamples(ctx, bad), std::domain_error);
    bad = original;
    bad.path.getManeuvers().back().points.front().x += 0.001;
    EXPECT_THROW(CheckSamples(ctx, bad), std::domain_error);
}

// 小段消除必须产生新的连通轨迹。首末段不能参与删除。
TEST(ThetaRoute, ProtectOuterLegsAndReconnect) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(GridMap(0.1, 200, 200, {-10, -10}, {}));
    Path path;
    for (const double x : {0., 0.2, 0.4, 0.6, 0.4, 0.6, 0.8, 1.}) {
        path.addPoint({x, 0, 0});
    }
    path.finalize();
    ASSERT_EQ(path.numManeuvers(), 3u);
    const PostProcessor processor(car, model, field);
    MincoThetaSConfig config;
    config.delivery.enabled = true;
    config.delivery.fusion = false;
    config.delivery.shortcuts = false;
    config.delivery.prune = false;
    const auto original = processor.optimizeMincoThetaS(path, config);
    ASSERT_TRUE(original.success) << original.message;
    EXPECT_EQ(original.final_maneuvers, 3);
    config.delivery.prune = true;
    const auto reduced = processor.optimizeMincoThetaS(path, config);
    ASSERT_TRUE(reduced.success);
    EXPECT_EQ(reduced.final_maneuvers, 1);
    EXPECT_EQ(reduced.theta_report.at("attempts").front().at("stage"),
              "verified");
    EXPECT_NEAR(reduced.optimized_path.back().x, 1, 0.05);
    const auto loop = processor.optimizeMincoThetaS(Example(-1), config);
    EXPECT_EQ(loop.final_maneuvers, 2);
    EXPECT_GT(loop.final_length, 0.1);
}

// 仅一次更新不足以弥补横向固定大误差，必须明确拒绝末次迭代。
TEST(ThetaRoute, RejectLastIterate) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(GridMap(0.1, 300, 300, {-10, -10}, {}));
    Path path;
    for (int i = 0; i <= 20; ++i) {
        path.addPoint({i * 0.05, i * 0.1, 0});
    }
    path.finalize();
    MincoThetaSConfig config;
    config.delivery.enabled = true;
    config.delivery.iterations = 1;
    config.delivery.shortcuts = false;
    const auto result =
        PostProcessor(car, model, field).optimizeMincoThetaS(path, config);
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.optimized_trajectory.empty());
    const auto& row = result.theta_report.at("attempts").front();
    EXPECT_EQ(row.at("inner"), "budget");
    EXPECT_FALSE(row.at("terminal_ok").get<bool>());
}
}
}

namespace apa_post_processor::theta_route {
namespace {
// 即使单步梯形残差小于一毫米，静止换挡也不能平移。
TEST(ThetaRoute, RejectStopDrift) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const VehicleFootprintModel model(car, 233, 2, 2);
    const ESDFMap field(GridMap(0.1, 200, 200, {-10, -10}, {}));
    const auto path = Example(1);
    MincoThetaSConfig config;
    config.delivery.enabled = true;
    config.wheelbase = car.wheelbase;
    const Context ctx{path,
                      car,
                      model,
                      field,
                      config,
                      vehicle_circle_geometry::ExtractLocalCircleCenters(
                          model, CircleType::OUTER),
                      {}};
    const auto plan = Plan(path, car, model, field, config);
    ASSERT_TRUE(plan.success);
    Output drift{plan.optimized_trajectory, plan.optimized_path, {}};
    auto& runs = drift.path.getManeuvers();
    const size_t i = runs[0].points.size();
    drift.trajectory[i].x += 0.0005;
    runs[1].points[1].x += 0.0005;
    EXPECT_THROW(CheckSamples(ctx, drift), std::domain_error);
}
}
}
