#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>

#include "../src/scene/spatial_planning_scene.h"

namespace apa_post_processor {
namespace {
using Json = nlohmann::json;

// 工厂和算法详情均从临时文件读取，避免改动本地生产配置。
class SpatialSceneTest : public ::testing::Test {
   protected:
    // 为每个用例建立相互隔离的请求和详情。
    void SetUp() override {
        std::filesystem::create_directories(root_);
        std::ifstream(std::string(PROJECT_ROOT_DIR) +
                      "/data/minco_xy_config.json") >> details_;
        // 保持角用例只覆盖临时副本，不更改用户的并行打轮配置。
        details_["allow_resteer"] = false;
        details_["parallel"] = false;
        Json points = Json::array();
        for (int i = 0; i <= 40; ++i) {
            points.push_back({{"x", i / 20.}, {"y", 0}, {"theta", 0}});
        }
        const Json vehicle = {{"length", 5},
                              {"width", 1.9},
                              {"rear_overhang", 1.1},
                              {"wheelbase", 3},
                              {"max_steer_angle", 0.47728},
                              {"max_accel", 0.75},
                              {"max_decel", -1.0},
                              {"max_steer_rate", 0.3}};
        const Json map = {{"width", 241},
                          {"height", 241},
                          {"resolution", 0.1},
                          {"origin", {{"x", -12}, {"y", -12}}},
                          {"cells", Json::array({{{"x", -10}, {"y", -10}}})}};
        request_ = {{"initial_path", {{"points", points}}},
                    {"environment", map},
                    {"vehicle", vehicle}};
        config_ = {{"data_file_path", (root_ / "request.json").string()},
                   {"config_details_path", (root_ / "details.json").string()}};
    }
    // 只清理本用例创建的临时目录。
    void TearDown() override { std::filesystem::remove_all(root_); }
    // 经过正式路由加载，返回失败时应为空。
    std::unique_ptr<PlanningScene> load() {
        std::ofstream(root_ / "request.json") << request_;
        std::ofstream(root_ / "details.json") << details_;
        std::ofstream(root_ / "config.json") << config_;
        return PlanningScene::LoadFromFile((root_ / "config.json").string());
    }
    // 文件按进程分开。
    std::filesystem::path root_ = std::filesystem::temp_directory_path() /
                                  ("apa_spatial_" + std::to_string(getpid()));
    // 场景配置。
    Json config_;
    // 输入数据。
    Json request_;
    // 算法详情。
    Json details_;
};

// 车辆限值覆盖时序默认值，硬角必须抵达输出。失败不得保留旧曲线。
TEST_F(SpatialSceneTest, DispatchAndReset) {
    config_["spatial_constraints"] = {{"start_steer", 0.01},
                                      {"finish_steer", -0.01}};
    auto scene = this->load();
    ASSERT_TRUE(scene);
    EXPECT_EQ(scene->algorithmName(), "MINCO_XY_SPATIAL");
    EXPECT_EQ(scene->footprintModel().getOuterRowNum(), 2);
    const auto result = scene->optimize();
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.algorithm, "minco_xy_spatial");
    EXPECT_NEAR(result.optimized_trajectory.front().getDelta(), 0.01, 1e-10);
    EXPECT_NEAR(result.optimized_trajectory.back().getDelta(), -0.01, 1e-10);
    EXPECT_NEAR(result.optimized_trajectory.front().getA(), 0.75, 1e-8);
    EXPECT_EQ(result.optimized_path.numManeuvers(), 1u);
    EXPECT_FALSE(result.effective_config.at("allow_resteer").get<bool>());
    auto& config = dynamic_cast<SpatialRouteConfig&>(scene->config());
    config.options.budget = 0;
    EXPECT_FALSE(scene->optimize().success);
    EXPECT_TRUE(scene->optimizedTraj().empty());
    EXPECT_FALSE(scene->lastResult().spatial_result);
    config.options.budget = 12;
    EXPECT_TRUE(scene->optimize().success);
}

// 旧路由及新能力不串扰。配置缺失、类型错误或硬限冲突均须拒绝。
TEST_F(SpatialSceneTest, StrictConfig) {
    const auto defaults = details_;
    for (const auto& invalid : std::vector<Json>{{{"budget", 0}},
                                                 {{"budget", 1.5}},
                                                 {{"outer_row_num", 0}},
                                                 {{"allow_resteer", 1}},
                                                 {{"parallel", true}},
                                                 {{"max_accel", 9.}},
                                                 {{"speed", -1.}}}) {
        details_ = defaults;
        details_.update(invalid);
        EXPECT_FALSE(this->load()) << invalid;
    }
    details_ = defaults;
    details_.erase("allow_resteer");
    EXPECT_FALSE(this->load());
    details_ = defaults;
    details_["allow_resteer"] = true;
    details_["parallel"] = true;
    auto parallel = this->load();
    ASSERT_TRUE(parallel);
    details_ = defaults;
    auto hold = this->load();
    ASSERT_TRUE(hold);
    EXPECT_FALSE(
        hold->optimize().effective_config.at("allow_resteer").get<bool>());
    EXPECT_TRUE(
        parallel->optimize().effective_config.at("parallel").get<bool>());
    details_ = {{"algorithm", "minco_xy"}, {"outer_row_num", 2}};
    ASSERT_EQ(this->load()->algorithmName(), "MINCO_XY");
    details_ = defaults;
    config_["data_file_path"] = "does-not-exist.json";
    EXPECT_FALSE(this->load());
    config_["config_details_path"] = "does-not-exist.json";
    EXPECT_FALSE(this->load());
}

// 拒绝缺少位姿字段的请求，避免解析器用零值替代用户输入。
TEST_F(SpatialSceneTest, MissingPoseField) {
    request_["initial_path"]["points"][1].erase("theta");
    EXPECT_FALSE(this->load());
}

// 在装配时拒绝与方向、保护或端角要求冲突的输入。
TEST_F(SpatialSceneTest, RejectConflicts) {
    for (const auto& constraints :
         std::vector<Json>{{{"start_steer", 0.6}},
                           {{"protected_shifts", {1}}},
                           {{"signed_edges", {-40}}},
                           {{"arc_curvatures", {0.1}}},
                           {{"minimum_lengths", {4.}}}}) {
        config_["spatial_constraints"] = constraints;
        auto scene = this->load();
        if (scene) {
            const auto result = scene->optimize();
            EXPECT_FALSE(result.success) << constraints;
            EXPECT_TRUE(result.optimized_trajectory.empty());
            EXPECT_FALSE(result.message.empty());
        }
    }
}
}
}
