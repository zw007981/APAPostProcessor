#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "scene/planning_scene.h"

namespace apa_post_processor {
namespace {

// 测试辅助：把 JSON 文本写入临时文件并返回路径（调用方负责删除）；
// 文件名带进程号与标签避免并行测试互踩
std::string WriteTempJson(const std::string& tag, const std::string& text) {
    const auto path =
        std::filesystem::temp_directory_path() /
        ("apa_scene_" + tag + "_" +
         std::to_string(static_cast<long long>(::getpid())) + ".json");
    std::ofstream ofs(path);
    ofs << text;
    return path.string();
}

// 测试辅助：组装一份场景配置（详情文件路径可指定，数据文件默认为轻量
// 数据集 data/test.json），返回场景配置文件路径
std::string WriteSceneConfig(const std::string& details_path,
                             const std::string& data_file = "/data/test.json") {
    return WriteTempJson(
        "config", std::string("{\"data_file_path\": \"") +
                      std::string(PROJECT_ROOT_DIR) + data_file +
                      "\", \"config_details_path\": \"" + details_path + "\"}");
}

// 测试辅助：按算法详情 JSON 文本构造场景并清理临时文件
std::unique_ptr<PlanningScene> LoadSceneWithDetails(
    const std::string& details_text,
    const std::string& data_file = "/data/test.json") {
    const std::string details_path = WriteTempJson("details", details_text);
    const std::string config_path = WriteSceneConfig(details_path, data_file);
    auto scene = PlanningScene::LoadFromFile(config_path);
    std::filesystem::remove(config_path);
    std::filesystem::remove(details_path);
    return scene;
}

}  // namespace

// 测试场景：详情 JSON 的 algorithm 字段为 "minco_theta_s" 且配置 outer_row_num=3。
// 预期行为：工厂路由到 MINCO_THETA_S 场景，外圆行数透传为 3。
TEST(PlanningSceneTest, FactoryRoutesToMincoThetaSSceneWithConfiguredOuterRowNum) {
    auto scene =
        LoadSceneWithDetails("{\"algorithm\": \"minco_theta_s\", \"outer_row_num\": 3}");
    ASSERT_NE(scene, nullptr);
    EXPECT_EQ(scene->algorithmName(), "MINCO_THETA_S");
    EXPECT_EQ(scene->footprintModel().getOuterRowNum(), 3);
}

// 测试场景：详情 JSON 的 algorithm 字段为 "nmpc"，未配置 outer_row_num。
// 预期行为：工厂路由到 NMPC 场景，外圆行数取 Config 基类默认值 4。
TEST(PlanningSceneTest, FactoryRoutesToNmpcSceneWithDefaultOuterRowNum) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"nmpc\"}");
    ASSERT_NE(scene, nullptr);
    EXPECT_EQ(scene->algorithmName(), "NMPC");
    EXPECT_EQ(scene->footprintModel().getOuterRowNum(), 4);
}

// 测试场景：NMPC 详情 JSON 配置 outer_row_num=3。
// 预期行为：基类覆盖项经 loadConfigDetails 生效，外圆行数透传为 3（与
// MINCO_THETA_S 场景同一解析入口，防止 proto 路由静默忽略基类字段）。
TEST(PlanningSceneTest, NmpcSceneAppliesBaseConfigOverrides) {
    auto scene =
        LoadSceneWithDetails("{\"algorithm\": \"nmpc\", \"outer_row_num\": 3}");
    ASSERT_NE(scene, nullptr);
    EXPECT_EQ(scene->algorithmName(), "NMPC");
    EXPECT_EQ(scene->footprintModel().getOuterRowNum(), 3);
}

// 测试场景：MINCO_THETA_S 详情 JSON 未配置 outer_row_num。
// 预期行为：外圆行数取 Config 基类默认值 4。
TEST(PlanningSceneTest, OuterRowNumDefaultsToConfigDefaultWhenAbsent) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_theta_s\"}");
    ASSERT_NE(scene, nullptr);
    EXPECT_EQ(scene->footprintModel().getOuterRowNum(), 4);
}

// 测试场景：详情 JSON 的 algorithm 字段无法识别。
// 预期行为：工厂返回 nullptr。
TEST(PlanningSceneTest, FactoryReturnsNullptrForUnknownAlgorithm) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"bogus\"}");
    EXPECT_EQ(scene, nullptr);
}

// 测试场景：场景配置缺少 config_details_path 字段。
// 预期行为：工厂返回 nullptr。
TEST(PlanningSceneTest, FactoryReturnsNullptrWhenDetailsPathAbsent) {
    const std::string config_path = WriteTempJson(
        "config", std::string("{\"data_file_path\": \"") +
                      std::string(PROJECT_ROOT_DIR) + "/data/test.json\"}");
    auto scene = PlanningScene::LoadFromFile(config_path);
    std::filesystem::remove(config_path);
    EXPECT_EQ(scene, nullptr);
}

// 测试场景：未执行 optimize() 时生成优化摘要。
// 预期行为：摘要注明"未执行或失败"，不含优化后指标。
TEST(PlanningSceneTest, OptimizeSummaryHandlesNotExecuted) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_theta_s\"}");
    ASSERT_NE(scene, nullptr);
    const auto summary = scene->optimizeSummary();
    EXPECT_NE(summary.find("failed or not executed"), std::string::npos);
    EXPECT_EQ(summary.find("->"), std::string::npos);
}

// 测试场景：优化失败时生成优化摘要（data/test.json 的退化路径使 MINCO_THETA_S
// 预处理无法收敛，真实失败分支）。
// 预期行为：摘要注明失败原因与耗时，不含优化后指标。
TEST(PlanningSceneTest, OptimizeSummaryHandlesOptimizationFailure) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_theta_s\"}");
    ASSERT_NE(scene, nullptr);
    const auto result = scene->optimize();
    ASSERT_FALSE(result.success);
    const auto summary = scene->optimizeSummary();
    EXPECT_NE(summary.find("failed"), std::string::npos);
    EXPECT_NE(summary.find("time_ms="), std::string::npos);
    EXPECT_EQ(summary.find("->"), std::string::npos);
}

// 测试场景：优化成功后生成优化摘要（data3 真实数据集，MINCO_THETA_S 可收敛）。
// 预期行为：摘要含优化前后路径长度、机动段数变化与耗时。
TEST(PlanningSceneTest, OptimizeSummaryReportsBeforeAfterMetrics) {
    auto scene = LoadSceneWithDetails("{\"algorithm\": \"minco_theta_s\"}",
                                      "/data/mid_park/data3.json");
    ASSERT_NE(scene, nullptr);
    const auto result = scene->optimize();
    ASSERT_TRUE(result.success) << result.message;
    const auto summary = scene->optimizeSummary();
    EXPECT_NE(summary.find("length="), std::string::npos);
    EXPECT_NE(summary.find("->"), std::string::npos);
    EXPECT_NE(summary.find("maneuvers="), std::string::npos);
    EXPECT_NE(summary.find("time_ms="), std::string::npos);
}

// 传入类型错误的打轮许可或负换挡时长。
// 触发原因：回落到默认配置可能意外允许打轮。
// 预期行为：场景工厂拒绝加载。
TEST(PlanningSceneTest, NmpcRejectsInvalidStationaryCapability) {
    EXPECT_EQ(
        LoadSceneWithDetails(
            R"({"algorithm":"nmpc","resampler":{"allow_stationary_steering":42}})"),
        nullptr);
    EXPECT_EQ(
        LoadSceneWithDetails(
            R"({"algorithm":"nmpc","resampler":{"shift_duration":-0.1}})"),
        nullptr);
}

// 场景详情禁用停车打轮并指定预算。
// 触发原因：初始化失败时仍需核实实际能力配置。
// 预期行为：报告保留生效参数并指出禁止打轮。
TEST(PlanningSceneTest, NmpcReportsStationaryCapability) {
    auto scene = LoadSceneWithDetails(
        R"({"algorithm":"nmpc","resampler":{"allow_stationary_steering":false,"parallel_shift":false,"shift_duration":0.75,"n_max_pool":42}})",
        "/data/rub_park/data1.json");
    ASSERT_NE(scene, nullptr);
    const auto result = scene->optimize();
    ASSERT_TRUE(result.effective_config.contains("resampler"));
    const auto& grid = result.effective_config.at("resampler");
    EXPECT_EQ(grid.at("allow_stationary_steering"), false);
    EXPECT_EQ(grid.at("parallel_shift"), false);
    EXPECT_EQ(grid.at("shift_duration"), 0.75);
    EXPECT_EQ(grid.at("n_max_pool"), 42);
    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("Stationary steering disabled"),
              std::string::npos);
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 连续换挡场景应在每个接缝只发布一次共享状态。
TEST(PlanningSceneTest, NmpcPublishesOneTimelineAndClearsOnFailure) {
    const auto file = WriteSceneConfig(
        std::string(PROJECT_ROOT_DIR) + "/data/nmpc_config.json",
        "/data/rub_park/data1.json");
    auto scene = PlanningScene::LoadFromFile(file);
    std::filesystem::remove(file);
    ASSERT_TRUE(scene);
    const auto result = scene->optimize();
    ASSERT_TRUE(result.success) << result.message;
    const auto& output = scene->optimizedTraj();
    ASSERT_EQ(output.size(), result.nmpc_report.at("steps").get<int>() + 1u);
    EXPECT_TRUE(result.nmpc_report.at("passed"));
    EXPECT_TRUE(result.nmpc_report.at("sweep").at("passed"));
    EXPECT_EQ(result.nmpc_report.at("source"), "nmpc");
    EXPECT_NE(scene->optimizeSummary().find("source=nmpc"), std::string::npos);
    EXPECT_NE(scene->optimizeSummary().find(
                  "shifts=" + std::to_string(result.final_maneuvers - 1)),
              std::string::npos);
    EXPECT_EQ(result.optimized_path.size(), output.size());
    EXPECT_EQ(result.optimized_path.numManeuvers(), result.final_maneuvers);
    EXPECT_NEAR(result.final_length, output.length(), 1e-9);
    std::size_t index = 0;
    result.optimized_path.forEach([&](const TrajectoryPoint& point) {
        ASSERT_LT(index, output.size());
        EXPECT_DOUBLE_EQ(point.getT(), output[index].getT());
        EXPECT_DOUBLE_EQ(point.x, output[index].x);
        EXPECT_DOUBLE_EQ(point.y, output[index].y);
        EXPECT_DOUBLE_EQ(point.theta, output[index].theta);
        if (index > 0) {
            EXPECT_GT(point.getT(), output[index - 1].getT());
        }
        ++index;
    });
    EXPECT_EQ(index, output.size());
    auto& config = dynamic_cast<NMPCConfig&>(scene->config());
    config.resampler.allow_stationary_steering = false;
    EXPECT_FALSE(scene->optimize().success);
    EXPECT_TRUE(scene->optimizedTraj().empty());
    EXPECT_TRUE(scene->lastResult().optimized_path.empty());
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 首轮必须保留全部方向段，之后由求解推动缩段。
// 对照原始首末目标和独立扫掠，不能仅通过更改段标签满足测试。
TEST(PlanningSceneTest, NmpcReducesSwitchesInsideOptimalControl) {
    const auto file = WriteSceneConfig(
        std::string(PROJECT_ROOT_DIR) + "/data/nmpc_config.json",
        "/data/rub_park/data1.json");
    auto scene = PlanningScene::LoadFromFile(file);
    std::filesystem::remove(file);
    ASSERT_TRUE(scene);
    const auto result = scene->optimize();
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.output_level, OutputLevel::kFullSuccess);
    EXPECT_LT(result.final_maneuvers,
              static_cast<int>(scene->initPath().numManeuvers()));
    const auto& report = result.nmpc_report;
    ASSERT_TRUE(report.contains("phases"));
    const auto& rounds = report.at("phases").at("rounds");
    ASSERT_GE(rounds.size(), 2u);
    EXPECT_EQ(rounds.front().at("signs").size(),
              scene->initPath().numManeuvers());
    EXPECT_FALSE(report.at("phases").at("restored"));
    EXPECT_EQ(rounds.back().at("stop"), "converged");
    EXPECT_EQ(rounds.back().at("steps"), report.at("steps"));
    EXPECT_EQ(rounds.back().at("signs").size(),
              result.optimized_path.numManeuvers());
    const double activation =
        result.effective_config.at("phases").at("activation");
    for (std::size_t i = 1; i < rounds.size(); ++i) {
        std::vector<double> active;
        const auto& previous = rounds[i - 1];
        active.reserve(previous.at("signs").size());
        for (std::size_t j = 0; j < previous.at("signs").size(); ++j) {
            const double sign = previous.at("signs")[j];
            if (previous.at("travel_bound")[j].get<double>() > activation &&
                (active.empty() || active.back() != sign)) {
                active.push_back(sign);
            }
        }
        EXPECT_EQ(active, rounds[i].at("signs").get<std::vector<double>>());
    }
    EXPECT_EQ(report.at("source"), "nmpc");
    EXPECT_TRUE(report.at("passed"));
    EXPECT_TRUE(report.at("sweep").at("passed"));
    EXPECT_FALSE(report.contains("reconnection"));
    EXPECT_EQ(report.at("controls").size() + 1,
              result.optimized_trajectory.size());
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 稀疏试算无效时原网格不能继承试算罚权，避免回退丢失已有的可行解。
TEST(PlanningSceneTest, PhaseRestoresUnmodifiedWeightsAndClock) {
    const auto file = WriteSceneConfig(
        std::string(PROJECT_ROOT_DIR) + "/data/nmpc_config.json",
        "/data/rub_park/data1.json");
    auto scene = PlanningScene::LoadFromFile(file);
    std::filesystem::remove(file);
    ASSERT_TRUE(scene);
    auto& cfg = dynamic_cast<NMPCConfig&>(scene->config());
    EXPECT_DOUBLE_EQ(cfg.path_to_ocp_config.smoothing_jerk_weight, 0.1);
    EXPECT_DOUBLE_EQ(cfg.corridor_hard_margin, 0.05);
    EXPECT_DOUBLE_EQ(cfg.max_position_deviation_from_ref, 0.2);
    // 为缩段保留两轮各七步，只给最终求解留一步，禁止发布未收敛的短解。
    cfg.max_iter = 15;
    const auto result = scene->optimize();
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_TRUE(result.nmpc_report.contains("phases"));
    const auto& phases = result.nmpc_report.at("phases");
    ASSERT_TRUE(phases.at("restored")) << phases.dump();
    EXPECT_EQ(phases.at("reason"), "final solve not converged");
    EXPECT_EQ(phases.at("rounds").back().at("iterations"), 1);
    EXPECT_EQ(result.final_maneuvers, 10);
    EXPECT_EQ(result.optimized_trajectory.size(), 144u);
    EXPECT_TRUE(result.nmpc_report.at("passed"));
    EXPECT_DOUBLE_EQ(result.nmpc_report.at("corridor_margin_m").get<double>(),
                     0.05);
    EXPECT_EQ(cfg.max_iter, 15);
}
}  // namespace apa_post_processor

namespace apa_post_processor {
// 在实际会拒步的权重下，从全部输入段重新启动，仍需终轮收敛和复验。
TEST(PlanningSceneTest, RestartsFromAllOriginalPhasesAfterRejectedStep) {
    const auto file = WriteSceneConfig(
        std::string(PROJECT_ROOT_DIR) + "/data/nmpc_config.json",
        "/data/rub_park/data1.json");
    auto scene = PlanningScene::LoadFromFile(file);
    std::filesystem::remove(file);
    ASSERT_TRUE(scene);
    auto& config = dynamic_cast<NMPCConfig&>(scene->config());
    config.phases.sparsity_weight = 10;
    config.phases.recovery_weight = 10;
    const auto result = scene->optimize();
    ASSERT_TRUE(result.success);
    EXPECT_TRUE(result.used_retry);
    const auto& phases = result.nmpc_report.at("phases");
    ASSERT_TRUE(phases.contains("previous"));
    EXPECT_EQ(phases.at("rounds").front().at("signs"),
              phases.at("previous").at("rounds").front().at("signs"));
    EXPECT_FALSE(phases.at("restored"));
    EXPECT_EQ(config.phases.rounds, 2);
    EXPECT_EQ(result.final_maneuvers, 4);
    EXPECT_TRUE(result.nmpc_report.at("sweep").at("passed"));
}
}
