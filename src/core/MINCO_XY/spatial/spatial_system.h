#pragma once
#include "../../MINCO_THETA_S/block_tridiagonal_solver.h"

namespace apa_post_processor::spatial_detail {
// 按局部参数、求导阶次、片宽生成对u的导数行。
Eigen::Matrix<double, 1, 6> Basis(double z, int order, double width);
// 固定片宽决定系数矩阵，前向与伴随复用相同块行排列。
BlockTridiagonalSolver Factor(const std::vector<double>& widths);
}
