#include "theta_map.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace apa_post_processor::theta_model {
Eigen::Vector2d DistanceGradient(const ESDFMap& map, double x, double y) {
    if (!std::isfinite(x) || !std::isfinite(y)) {
        throw std::invalid_argument("地图查询坐标非有限");
    }
    const auto origin = map.getOrigin();
    const double step = map.getResolution();
    const double inv = 1.0 / step;
    const double px = std::clamp(x, origin.x, origin.x + step * map.getWidth());
    const double py =
        std::clamp(y, origin.y, origin.y + step * map.getHeight());
    const double col = (px - origin.x) * inv;
    const double row = (py - origin.y) * inv;
    const int left = std::min(static_cast<int>(col), map.getWidth() - 1);
    const int low = std::min(static_cast<int>(row), map.getHeight() - 1);
    const int right = std::min(left + 1, map.getWidth() - 1);
    const int high = std::min(low + 1, map.getHeight() - 1);
    // 仅用公共距离接口读取四个格心，末格的外侧平坦延拓。
    const auto at = [&](int a, int b) {
        return map.getDist(origin.x + step * a, origin.y + step * b);
    };
    const double bl = at(left, low);
    const double br = at(right, low);
    const double tl = at(left, high);
    const double tr = at(right, high);
    const double cross = tr - tl - br + bl;
    Eigen::Vector2d gradient((br - bl + (row - low) * cross) * inv,
                             (tl - bl + (col - left) * cross) * inv);
    // 先通过投影保留切向斜率，再按原恢复场的实际分段求导。
    if (x != px) {
        gradient.x() = 0;
    }
    if (y != py) {
        gradient.y() = 0;
    }
    const double depth = std::hypot(px - x, py - y);
    if (depth > EPSILON) {
        gradient += Eigen::Vector2d(px - x, py - y) / depth;
    }
    return gradient;
}
}
