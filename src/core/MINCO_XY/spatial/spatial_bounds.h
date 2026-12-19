#pragma once
#include "spatial_curve.h"

namespace apa_post_processor::spatial_detail {
// 单片细分后的闭区间上界，以右端点表示连续无缝的分割。
struct GeometryBound {
    // 右端局部参数。
    double end;
    // 最大绝对运动学曲率上界。
    double curvature;
    // 最大绝对空间转角导数上界。
    double gradient;
};

// 针对调用方给定的转角硬限复核全段，不能仅比较已知见证。
SpatialCheck CheckGeometry(const std::vector<SpatialPiece>& pieces, double base,
                           double limit, int max_depth);
// 在同一片上同时约束侧向加速度与转向速率。
std::vector<GeometryBound> TimingBounds(const SpatialPiece& piece,
                                        double wheelbase);
}
