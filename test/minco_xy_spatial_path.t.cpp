#include <gtest/gtest.h>

#include "../src/core/MINCO_XY/spatial/spatial_optimizer.h"
#include "../src/util/path.h"

namespace apa_post_processor {
namespace {
// 扁平输入会合并投影不足一厘米的反向腿，显式方向仍须保留。
TEST(SpatialPath, FlatLossIsUpstream) {
    const Path path(
        std::vector<Pose>{{0, 0, 0}, {1, 0, 0}, {0.992, 0, 0}, {2, 0, 0}});
    const auto flat = RecoverSpatial(path, 3, 0.47728);
    EXPECT_EQ(flat.legs.size(), 1u);
    const std::vector<SpatialTrace> traces{{1, {{0, 0, 0}, {1, 0, 0}}},
                                           {-1, {{1, 0, 0}, {0.992, 0, 0}}},
                                           {1, {{0.992, 0, 0}, {2, 0, 0}}}};
    const auto explicit_input = RecoverSpatial(traces, 3, 0.47728);
    ASSERT_EQ(explicit_input.legs.size(), 3u);
    const auto result = SpatialOptimizer(explicit_input, {false, 0}).solve();
    ASSERT_EQ(result.choice, SpatialChoice::ORIGINAL);
    ASSERT_EQ(result.selected.segments.size(), 3u);
    const auto& middle = result.selected.segments[1];
    EXPECT_EQ(middle.gear, -1);
    EXPECT_NEAR(middle.length, 0.008, 1e-10);
    EXPECT_NEAR(middle.atLength(0.004).position.x(), 0.996, 1e-10);
}

// 未确定方向和原地旋转均需定位到对应输入段。
TEST(SpatialPath, UnsupportedDirections) {
    for (const auto direction : {Direction::PIVOT, Direction::UNKNOWN}) {
        Path path;
        path.getManeuvers().emplace_back(
            std::vector<TrajectoryPoint>{{0, 0, 0}, {1, 0, 0}}, direction);
        try {
            (void)RecoverSpatial(path, 3, 0.47728);
            FAIL() << "缺少方向诊断";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find("段 0"),
                      std::string::npos);
        }
    }
}
}
}
