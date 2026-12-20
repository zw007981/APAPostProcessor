#pragma once

#include <constraints/constraint.hpp>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../util/constants.h"

namespace apa_post_processor {
// 前向声明
class ESDFMap;
class VehicleFootprintModel;

// 迭代重新线性化走廊约束：每轮 SQP 迭代从当前状态查询 ESDF 并重建线性化走廊。
class IterativeCorridorConstraint : public stc_SQP::Constraint {
   public:
    // 构造迭代走廊约束。
    IterativeCorridorConstraint(
        const ESDFMap& esdf_map,
        const std::vector<Eigen::Vector2d>& circle_local_positions,
        double circle_radius, int global_start_idx, int constraints_per_step,
        double hard_margin = EPSILON_PRECISE);

    // 每步输出的约束行数
    int ng() const override;

    // 组合求值与雅可比，每轮 SQP 迭代调用一次。
    void evaluateAndJacobian(const stc_SQP::Vector& x, const stc_SQP::Vector& u,
                             const stc_SQP::Vector& p, stc_SQP::Vector& g,
                             stc_SQP::Matrix& Cx,
                             stc_SQP::Matrix& Cu) const override;

    // evaluate 单独求值（用于收敛检查等非热路径）
    void evaluate(const stc_SQP::Vector& x, const stc_SQP::Vector& u,
                  const stc_SQP::Vector& p, stc_SQP::Vector& g) const override;

    // jacobian 单独求雅可比（保留向后兼容）
    void jacobian(const stc_SQP::Vector& x, const stc_SQP::Vector& u,
                  const stc_SQP::Vector& p, stc_SQP::Matrix& Cx,
                  stc_SQP::Matrix& Cu) const override;

    // 深拷贝
    std::shared_ptr<stc_SQP::Constraint> clone() const override;

   protected:
    // 共享只读地图。
    const ESDFMap& esdf_map_;
    // 车体系圆心。
    const std::vector<Eigen::Vector2d> circle_local_positions_;
    // 外圆半径。
    double circle_radius_;
    // 优化期额外余量。
    double hard_margin_;
    // 段起点，用于兼容既有构造和克隆。
    int global_start_idx_;
    // 每个节点的外圆总数。
    int constraints_per_step_;
};
}
