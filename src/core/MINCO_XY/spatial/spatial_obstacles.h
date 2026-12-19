#pragma once
#include "../../../spatial/esdf_map.h"
#include "../../../vehicle/vehicle_params.h"
#include "spatial_optimizer.h"

namespace apa_post_processor {
class VehicleFootprintModel;
// 正值为分离轴间隙，梯度按后轴x、y和车头航向排列。
struct PoseMeasure {
    // 积分密度。
    double cost = 0;
    // 代价或余量的位姿导数。
    Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
    // 车身和边界或占据格的最小分离轴余量。
    double margin = std::numeric_limits<double>::infinity();
    // 是否越出地图。
    bool outside = false;
};

// 只有整段覆盖得到证明才可放行。
enum class SweepStatus {
    // 所有区间有正余量。
    CLEAR,
    // 矩形和占据格接触。
    CONTACT,
    // 车身越出地图。
    OUTSIDE,
    // 缺少曲率证明或达到细分上限。
    UNRESOLVED
};

struct SweepReport {
    // 碰撞结论。
    SweepStatus status = SweepStatus::UNRESOLVED;
    // 已证明的余量下界或失败点的分离轴余量。
    double margin = std::numeric_limits<double>::infinity();
    // 最坏段号。
    size_t leg = 0;
    // 段内弧长起点。
    double begin = 0;
    // 段内弧长终点。
    double end = 0;
};

class SpatialObstacles {
   public:
    // 复制静态栅格所需数据和车辆参数。
    SpatialObstacles(const GridMap& grid, const VehicleParams& car);
    // 正式场景复用工厂构建的外圆模型，避免行数漂移。
    SpatialObstacles(const GridMap& grid, const VehicleParams& car,
                     const VehicleFootprintModel& model);
    // 外圆双标准软罚，梯度包含圆心的旋转。
    PoseMeasure penalty(const SpatialSample& pose) const;
    // 用矩形和实占格做独立分离轴检测。
    PoseMeasure clearance(const SpatialSample& pose) const;
    // 闭区间连续覆盖，深度不足时保守拒绝。
    SweepReport sweep(const SpatialCandidate& candidate, int depth = 20) const;
    // 车辆几何与物理上限。
    const VehicleParams& vehicle() const { return car_; }

   protected:
    // 代价专用距离场。
    ESDFMap field_;
    // 矩形尺寸。
    VehicleParams car_;
    // 局部外圆圆心。
    std::vector<Eigen::Vector2d> offsets_;
    // 外圆半径。
    double radius_;
    // 按格心坐标保存占据格。
    std::vector<Eigen::Vector2d> cells_;
};

class AvoidanceOptimizer : public SpatialOptimizer {
   public:
    // 复用几何消元和变量布局，启用地图代价。
    AvoidanceOptimizer(SpatialProblem problem,
                       std::shared_ptr<const SpatialObstacles> obstacles,
                       SpatialOptions options = {});
    // 固定拓扑，验证原解和优化解，必要时联合修复曲率及分离轴约束。
    SpatialResult plan() const;

   protected:
    // 对当前变量返回最小二乘残差和雅可比。
    double linearize(const Eigen::VectorXd& x, Eigen::MatrixXd& jacobian,
                     Eigen::VectorXd& residual) const;
};
}
