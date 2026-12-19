#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "scene/minco_xy_planning_scene.h"
#include "scene/planning_scene.h"

namespace apa_post_processor {
namespace {

// 测试辅助：把 JSON 文本写入临时文件并返回路径（调用方负责删除）；
// 文件名带进程号与标签避免并行测试互踩
std::string WriteTempJson(const std::string& tag, const std::string& text) {
    const auto path =
        std::filesystem::temp_directory_path() /
        ("apa_minco_xy_scene_" + tag + "_" +
         std::to_string(static_cast<long long>(::getpid())) + ".json");
    std::ofstream ofs(path);
    ofs << text;
    return path.string();
}

// 测试辅助：按算法详情 JSON 文本构造场景并清理临时文件（数据文件默认为
// 轻量数据集 data/test.json）
std::unique_ptr<PlanningScene> LoadSceneWithDetails(const std::string& details_text) {
    const std::string details_path = WriteTempJson("details", details_text);
    const std::string config_path = WriteTempJson(
        "config",
        std::string("{\"data_file_path\": \"") + std::string(PROJECT_ROOT_DIR) +
            "/data/test.json\", \"config_details_path\": \"" + details_path + "\"}");
    auto scene = PlanningScene::LoadFromFile(config_path);
    std::filesystem::remove(config_path);
    std::filesystem::remove(details_path);
    return scene;
}

}  // namespace

// 测试场景：详情 JSON 的 algorithm 字段为 "minco_xy" 且配置 outer_row_num=3。
// 预期行为：工厂路由到 MINCO_XY 场景，外圆行数透传为 3（基类覆盖项与
// MINCO_THETA_S/NMPC/iLQR 场景同一解析入口）。
TEST(MincoXyPlanningSceneTest, FactoryRoutesToMincoXySceneWithConfiguredOuterRowNum) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_xy\", \"outer_row_num\": 3}");
    ASSERT_NE(scene, nullptr);
    EXPECT_EQ(scene->algorithmName(), "MINCO_XY");
    EXPECT_EQ(scene->footprintModel().getOuterRowNum(), 3);
}

// 测试场景：详情 JSON 配置 MINCO_XY 专有字段（esdf 节四个字段）。
// 预期行为：专有字段经 loadConfigDetails 生效（与 MINCO_THETA_S 同一映射口径）。
TEST(MincoXyPlanningSceneTest, AppliesMincoXyEsdfOverrides) {
    auto scene = LoadSceneWithDetails(
        "{\"algorithm\": \"minco_xy\", "
        "\"esdf\": {\"margin_safe\": 0.03, \"margin_comf\": 0.25, "
        "\"weight_safe\": 3000.0, \"weight_comf\": 30.0}}");
    ASSERT_NE(scene, nullptr);
    const auto* minco_xy_scene = dynamic_cast<const MincoXyPlanningScene*>(scene.get());
    ASSERT_NE(minco_xy_scene, nullptr);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().margin_safe, 0.03);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().margin_comf, 0.25);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().weight_safe, 3000.0);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().weight_comf, 30.0);
}

// 测试场景：详情 JSON 未配置任何 MINCO_XY 专有字段。
// 预期行为：专有字段全部保持 MincoXyConfig 构造默认值。
TEST(MincoXyPlanningSceneTest, KeepsMincoXyDefaultsWhenDetailsAbsent) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_xy\"}");
    ASSERT_NE(scene, nullptr);
    const auto* minco_xy_scene = dynamic_cast<const MincoXyPlanningScene*>(scene.get());
    ASSERT_NE(minco_xy_scene, nullptr);
    const MincoXyConfig fresh;
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().margin_safe, fresh.margin_safe);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().margin_comf, fresh.margin_comf);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().weight_safe, fresh.weight_safe);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().solver_lbfgs_max_iterations,
                     fresh.solver_lbfgs_max_iterations);
}

// 测试场景：loadConfigDetails 收到不存在的文件路径。
// 预期行为：记错误日志并保持默认配置，不抛异常、不崩溃。
TEST(MincoXyPlanningSceneTest, MissingDetailsFileKeepsDefaults) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_xy\"}");
    ASSERT_NE(scene, nullptr);
    auto* minco_xy_scene = dynamic_cast<MincoXyPlanningScene*>(scene.get());
    ASSERT_NE(minco_xy_scene, nullptr);
    ASSERT_NO_THROW(minco_xy_scene->loadConfigDetails("/nonexistent/minco_xy_config.json"));
    const MincoXyConfig fresh;
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().margin_safe, fresh.margin_safe);
    EXPECT_DOUBLE_EQ(minco_xy_scene->mincoXyConfig().weight_safe, fresh.weight_safe);
}

// 测试场景：未执行 optimize() 时生成优化摘要。
// 预期行为：摘要注明"未执行或失败"，不含优化后指标（算法无关基类机制对
// MINCO_XY 场景同样生效）。
TEST(MincoXyPlanningSceneTest, OptimizeSummaryHandlesNotExecuted) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_xy\"}");
    ASSERT_NE(scene, nullptr);
    const auto summary = scene->optimizeSummary();
    EXPECT_NE(summary.find("failed or not executed"), std::string::npos);
    EXPECT_EQ(summary.find("->"), std::string::npos);
}

}  // namespace apa_post_processor
