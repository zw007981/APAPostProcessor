#pragma once

#include <optional>

#include "delivery.h"

namespace apa_post_processor::nmpc_delivery {
namespace detail {
// 仅在一次Select内共享静态几何，不缓存任何候选的扫掠结论。
class SweepWorkspace {
   public:
    // 按值保存上下文中的只读引用，避免依赖临时Context的生命周期。
    explicit SweepWorkspace(const Context& ctx) : context(ctx) {}
    // 按实际控制、原始首态、时长与外圆偏置复验当前曲线。
    nlohmann::json check(const stc_SQP::Trajectory& curve,
                         const stc_SQP::Vector& initial,
                         const std::vector<double>& dt,
                         const std::vector<Eigen::Vector2d>& centers);
    // 全部候选使用同一请求、地图和车辆。
    const Context context;

   protected:
    // 首次扫掠时按行提取格心。空向量代表已扫描的空地图。
    std::optional<std::vector<Eigen::Vector2d>> cells_;
};
}

// 在已通过运动复演的控制曲线上，用车身运动上界覆盖全部时间。
// 输入分别为场景、轨迹、原始首态、区间时长与外圆局部圆心。
nlohmann::json Sweep(const Context& context, const stc_SQP::Trajectory& curve,
                     const stc_SQP::Vector& initial,
                     const std::vector<double>& dt,
                     const std::vector<Eigen::Vector2d>& centers);
}
