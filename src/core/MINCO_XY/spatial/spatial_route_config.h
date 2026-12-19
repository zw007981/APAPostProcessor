#pragma once
#include <nlohmann/json.hpp>

#include "../../../util/config.h"
#include "../../../util/path.h"
#include "spatial_topology.h"

namespace apa_post_processor {
// 独立场景配置，车辆硬限只从请求派生。
struct SpatialRouteConfig : Config {
    // 版本化配置必须显式指定能力和预算。
    static SpatialRouteConfig Parse(const nlohmann::json& details);
    // 生成按本次车辆限值校验的执行选项。
    TopologyOptions resolve(const VehicleParams& car) const;
    // 从正式请求恢复同侧观测并校验可选的几何元数据。
    SpatialProblem assemble(const Path& path, const VehicleParams& car) const;
    // 记录算法层、场景层和车辆限值合并后的参数。
    nlohmann::json effective(const VehicleParams& car) const;
    // 详情文件给出的基础选项。
    TopologyOptions options;
    // 每次请求独立提供的保护、分段和端角约束。
    nlohmann::json constraints = nlohmann::json::object();
};
}
