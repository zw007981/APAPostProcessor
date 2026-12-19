#pragma once

#include "../core/post_processor.h"
#include "planning_scene.h"

namespace apa_post_processor {
// MINCO_XY 规划场景：构造时创建 MincoXyConfig 并移交基类管理，实现完整优化链路。
// 注意：MINCO_XY 场景不产出 NMPC 预处理轨迹，基类的 preprocessedTraj() 对本类
// 恒返回空轨迹；"优化前"对比基线可用初始路径（initPath()）。
class MincoXyPlanningScene : public PlanningScene {
   public:
    MincoXyPlanningScene();
    // 加载配置文件并构造 MincoXyPlanningScene 实例
    static std::unique_ptr<MincoXyPlanningScene> LoadFromFile(
        const std::string& config_file_path);
    // 执行 MINCO_XY 优化链路
    PostProcessorResult optimize() override;
    // 从 MINCO_XY 配置详情 JSON 加载配置覆盖项（基类字段 outer_row_num 走
    // 通用解析入口，专有字段按每算法一详情文件的约定扩展）
    void loadConfigDetails(const std::string& config_details_path) override;
    // 最近一次 MINCO_XY 优化产出的轨迹（未执行 optimize() 或失败时为空）
    const Trajectory& optimizedTraj() const override { return optimized_traj_; }
    // 算法名（绘图标签与日志用）
    std::string algorithmName() const override { return "MINCO_XY"; }
    // 带类型访问 MINCO_XY 专有配置（构造期已固化类型，无下行转换）
    MincoXyConfig& mincoXyConfig() { return *minco_xy_config_; }
    const MincoXyConfig& mincoXyConfig() const { return *minco_xy_config_; }

   protected:
    // 构造期由 unique_ptr<MincoXyConfig> 直接取得的类型化配置观察指针
    // （非拥有，生命周期与基类持有的配置对象一致）
    MincoXyConfig* minco_xy_config_;

   private:
    // 委托构造的中间结构：基类持有配置所有权，本类保留类型化观察指针
    struct TypedMincoXyConfig {
        std::unique_ptr<Config> base_ptr;
        MincoXyConfig* typed_ptr;
    };
    explicit MincoXyPlanningScene(TypedMincoXyConfig&& typed);
    static TypedMincoXyConfig MakeMincoXyConfig();
};
}  // namespace apa_post_processor
