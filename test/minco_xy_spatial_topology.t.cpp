#include <gtest/gtest.h>

#include "../src/core/MINCO_XY/spatial/spatial_topology.h"

namespace apa_post_processor {
namespace {
// 共线折返允许退让后重新插值，所有端角和首末位姿固定。
SpatialProblem Zigzag(const std::vector<double>& positions) {
    SpatialProblem problem{3, 0.47728, {}};
    problem.legs.reserve(positions.size() - 1);
    for (size_t i = 1; i < positions.size(); ++i) {
        SpatialLeg leg;
        leg.gear = positions[i] > positions[i - 1] ? 1 : -1;
        leg.start = {{positions[i - 1], 0}, 0, 0., true};
        leg.finish = {{positions[i], 0}, 0, 0., true};
        leg.widths = {std::abs(positions[i] - positions[i - 1])};
        problem.legs.push_back(std::move(leg));
    }
    return problem;
}

// 原段号在重复删除后不变；保护任一接缝都禁止合并。
TEST(SpatialTopology, RepeatedAndProtected) {
    const SpatialPlanner planner(GridMap(0.1, 401, 241, {-10, -12}, {}),
                                 VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    const auto problem = Zigzag({0, 2, 1.96, 4, 3.96, 6});
    const auto result = planner.plan(problem, {});
    ASSERT_TRUE(result.timeline);
    ASSERT_EQ(result.timeline->motions().size(), 1u);
    EXPECT_TRUE(result.timeline->stops().empty());
    const auto& choice = result.candidates.at(result.selected);
    EXPECT_EQ(choice.sources.front(), (std::vector<size_t>{0, 2, 4}));
    EXPECT_EQ(choice.removed.size(), 2u);
    EXPECT_FALSE(choice.loses_to);
    // 记录直接比较对手，依次追溯应到达最终胜者。
    for (size_t i = 0; i < result.candidates.size(); ++i) {
        const auto& row = result.candidates[i];
        if (row.rejection != "rank") {
            EXPECT_FALSE(row.loses_to);
            continue;
        }
        ASSERT_TRUE(row.loses_to);
        EXPECT_NE(*row.loses_to, i);
        ASSERT_LT(*row.loses_to, result.candidates.size());
        EXPECT_LE(result.candidates[*row.loses_to].sources.size(),
                  row.sources.size());
    }
    EXPECT_GT(result.input_lengths.polynomials, problem.legs.size());
    EXPECT_EQ(result.input_lengths.observations, 0u);
    EXPECT_GE(result.input_lengths.milliseconds, 0.);
    EXPECT_NEAR(result.samples.back()[1], 6, 1e-8);
    TopologyOptions options;
    options.protected_shifts = {0};
    options.minimum_lengths = {0, 0.03, 0, 0, 0};
    const auto protected_result = planner.plan(problem, options);
    ASSERT_TRUE(protected_result.timeline);
    EXPECT_EQ(protected_result.timeline->motions().size(), 3u);
    options.minimum_lengths = {0, 1.6, 0, 0, 0};
    EXPECT_FALSE(planner.plan(problem, options).timeline);
}

// 输入装配早于候选枚举，段内和跨段错误都要定位原始段号。
TEST(SpatialTopology, AssemblyErrorLocation) {
    const SpatialPlanner planner(GridMap(0.1, 301, 301, {-15, -15}, {}),
                                 VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    const auto check = [&](const SpatialProblem& problem,
                           const std::string& prefix) {
        try {
            (void)planner.plan(problem, {});
            FAIL() << "非法输入未拒绝";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(std::string(error.what()).find(prefix), 0u)
                << error.what();
        }
    };
    auto input = Zigzag({0, 2, 1, 4});
    input.legs[2].widths = {0};
    check(input, "段 2");
    input.legs[2].widths = {1, 2};
    input.legs[2].points = {{NAN, 0}};
    check(input, "段 2");
    input.legs[1].finish.heading = 0.5;
    check(input, "段 1 → 段 2");
}

// 优化会移动共享点；若缩短了受保护段，须回到仍可交付的原始几何。
TEST(SpatialTopology, ProtectedOriginalFallback) {
    const SpatialPlanner planner(GridMap(0.1, 401, 241, {-10, -12}, {}),
                                 VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    TopologyOptions options;
    options.minimum_lengths = {0, 0.99};
    const auto result = planner.plan(Zigzag({0, 2, 1}), options);
    ASSERT_TRUE(result.timeline);
    EXPECT_GE(result.timeline->motions().back().geometry.length, 0.99);
    options.protected_shifts = {1};
    EXPECT_THROW(planner.plan(Zigzag({0, 2, 1}), options),
                 std::invalid_argument);
}

// 端点固定相交时，无论如何删段都不能放行。
TEST(SpatialTopology, NoCandidateCanMoveStart) {
    const SpatialPlanner planner(GridMap(0.1, 301, 301, {-15, -15}, {{0, 0}}),
                                 VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    const auto result = planner.plan(Zigzag({0, 2, 1.96, 4}), {});
    EXPECT_FALSE(result.timeline);
    EXPECT_TRUE(result.samples.empty());
    EXPECT_EQ(result.selected, result.candidates.size());
    EXPECT_EQ(result.candidates.size(), 2u);
    for (const auto& row : result.candidates) {
        EXPECT_EQ(row.sweep.status, SweepStatus::CONTACT);
        EXPECT_FALSE(row.rejection.empty());
    }
}

// 弧长门使用原几何，不可以参数跨度代替行程。
TEST(SpatialTopology, PhysicalLengthBudget) {
    auto input = Zigzag({0, 3});
    input.legs.front().widths = {2};
    const SpatialPlanner planner(GridMap(0.1, 301, 301, {-15, -15}, {}),
                                 VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    const auto result = planner.plan(input, {});
    ASSERT_TRUE(result.timeline);
    EXPECT_NEAR(result.candidates[0].length, 3, 1e-9);
}

// 原接缝位于车后，若整段退让也无法形成正向连接则保留原序列。
TEST(SpatialTopology, BehindAndBlocked) {
    const VehicleParams car(5, 1.9, 3, 0.47728, 1.1);
    const SpatialPlanner planner(GridMap(0.1, 401, 241, {-10, -12}, {{8, 0.8}}),
                                 car);
    const auto behind = planner.plan(Zigzag({0, 0.1, -0.6, -0.4}), {});
    ASSERT_TRUE(behind.timeline);
    EXPECT_EQ(behind.timeline->motions().size(), 3u);
    auto bypass = Zigzag({0, 9, 8, 17});
    bypass.legs[0].finish.position.y() = -0.8;
    bypass.legs[1].start.position.y() = -0.8;
    bypass.legs[1].finish.position.y() = -0.8;
    bypass.legs[2].start.position.y() = -0.8;
    const auto result = planner.plan(bypass, {});
    ASSERT_TRUE(result.timeline);
    EXPECT_EQ(result.timeline->motions().size(), 3u);
    ASSERT_GE(result.candidates.size(), 2u);
    EXPECT_EQ(result.candidates[1].sweep.status, SweepStatus::CONTACT);
    const auto failure = planner.plan(Zigzag({8, 12}), {});
    EXPECT_FALSE(failure.timeline);
    EXPECT_TRUE(failure.samples.empty());
}

// 反向后回到安全初始位置，换挡姿态的车尾角点仍须检查。
TEST(SpatialTopology, RearSwing) {
    const double k = 0.16;
    const double angle = 4 * k;
    const Eigen::Vector2d end(std::sin(angle) / k, (1 - std::cos(angle)) / k);
    const Eigen::Vector2d rear =
        end + Eigen::Rotation2Dd(angle) * Eigen::Vector2d(-1.05, 0.9);
    auto map = SpatialObstacles(
        GridMap(0.1, 301, 301, {-15, -15}, {{rear.x(), rear.y()}}),
        VehicleParams(5, 1.9, 3, 0.47728, 1.1));
    SpatialCandidate candidate;
    candidate.feasible = true;
    candidate.segments.reserve(2);
    SpatialCheck check;
    check.status = SpatialStatus::FEASIBLE;
    const SpatialBoundary start{{0, 0}, 0, k}, finish{end, angle, k};
    candidate.segments.push_back({1, 4, 3, start, finish, std::nullopt, check});
    candidate.segments.push_back(
        {-1, 4, 3, finish, start, std::nullopt, check});
    EXPECT_GT(map.clearance(candidate.segments.front().atLength(0)).margin, 0);
    EXPECT_EQ(map.sweep(candidate).status, SweepStatus::CONTACT);
}
}
}
