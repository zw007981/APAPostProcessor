#pragma once

#include <Eigen/Core>

#include "../../spatial/esdf_map.h"

namespace apa_post_processor::theta_model {
// 对地图实际距离求导，格线取当前单元一侧的偏导。
Eigen::Vector2d DistanceGradient(const ESDFMap& map, double x, double y);
}
