#pragma once
#include <chrono>

#include "planning_scene.h"

namespace apa_post_processor {
using SceneTime = std::chrono::steady_clock::time_point;
// 两个可执行程序只共享序列化，计时止于优化返回。
void WriteSceneReport(const std::string& file, const PlanningScene& scene,
                      const PostProcessorResult& result, SceneTime start,
                      SceneTime loaded, SceneTime finished);
}
