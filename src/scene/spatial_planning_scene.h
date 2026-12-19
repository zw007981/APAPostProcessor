#pragma once
#include "../core/MINCO_XY/spatial/spatial_route_config.h"
#include "planning_scene.h"

namespace apa_post_processor {
// 只有完成请求和参数装配才能交给工厂调用方。
class SpatialPlanningScene final : public PlanningScene {
   public:
    // 创建隔离的配置和输出容器。
    SpatialPlanningScene();
    // 通过基类加载地图、车辆和路径，失败返回空。
    static std::unique_ptr<SpatialPlanningScene> LoadFromFile(
        const std::string& path);
    // 严格解析详情文件，不保留前次配置。
    void loadConfigDetails(const std::string& path) override;
    // 复用统一后处理入口，失败时清空输出。
    PostProcessorResult optimize() override;
    // 最近一次交付轨迹。
    const Trajectory& optimizedTraj() const override { return optimized_traj_; }
    // 可视化和实验标识。
    std::string algorithmName() const override { return "MINCO_XY_SPATIAL"; }
};
}
