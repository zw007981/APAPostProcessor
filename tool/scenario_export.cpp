// 回放一次正式场景，导出最近一次交付结果供独立验收。
#include <iostream>

#include "../src/scene/scene_report.h"
#include "../src/util/logger.h"

// 参数依次为场景配置和输出文件，优化失败保留结构化诊断。
int main(int argc, char* argv[]) {
    using namespace apa_post_processor;
    if (argc != 3) {
        std::cerr << "usage: apa_scenario_export config.json result.json\n";
        return 2;
    }
    try {
        Logger::SetConsoleOutputEnabled(false);
        const auto start = std::chrono::steady_clock::now();
        const auto scene = PlanningScene::LoadFromFile(argv[1]);
        if (!scene) {
            throw std::invalid_argument("无法加载场景 " + std::string(argv[1]));
        }
        const auto loaded = std::chrono::steady_clock::now();
        scene->optimize();
        const auto finished = std::chrono::steady_clock::now();
        WriteSceneReport(argv[2], *scene, scene->lastResult(), start, loaded,
                         finished);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
