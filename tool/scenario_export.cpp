// 回放一次正式场景，导出最近一次交付结果供独立验收。
#include <iostream>

#include "../src/scene/scene_report.h"
#include "../src/util/logger.h"
#include "theta_model_report.h"

// 参数依次为场景配置和输出文件，优化失败保留结构化诊断。
int main(int argc, char* argv[]) {
    using namespace apa_post_processor;
    if (argc != 3 && argc != 4 && argc != 6) {
        std::cerr
            << "usage: apa_scenario_export config.json result.json "
               "[theta-trace.json [baseline|shared|paired|exact intervals]]\n";
        return 2;
    }
    try {
        Logger::SetConsoleOutputEnabled(false);
        const auto start = std::chrono::steady_clock::now();
        const auto scene = PlanningScene::LoadFromFile(argv[1]);
        if (!scene) {
            throw std::invalid_argument("无法加载场景 " + std::string(argv[1]));
        }
        // 仅显式请求时捕获，正式报告和计时终点保持原样。
        std::optional<theta_trace::Capture> capture;
        if (argc >= 4) {
            if (scene->algorithmName() != "MINCO_THETA_S") {
                throw std::invalid_argument("轨迹记录仅支持minco_theta_s");
            }
            if (argc == 6) {
                theta_trace::ConfigureModel(*scene, argv[4], argv[5]);
            }
            if (argc == 4 || std::string_view(argv[3]) != "-") {
                capture.emplace();
            }
        }
        const auto loaded = std::chrono::steady_clock::now();
        scene->optimize();
        const auto finished = std::chrono::steady_clock::now();
        WriteSceneReport(argv[2], *scene, scene->lastResult(), start, loaded,
                         finished);
        if (capture) {
            theta_trace::WriteTrace(argv[3], *capture, scene->initPath());
            if (argc == 6) {
                theta_trace::WriteModelReport(
                    std::string(argv[3]) + ".model.json", *capture,
                    scene->initPath(), argv[4]);
            }
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
