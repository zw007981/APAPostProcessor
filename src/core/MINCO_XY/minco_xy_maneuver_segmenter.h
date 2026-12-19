#pragma once

#include <Eigen/Core>
#include <vector>

#include "../../util/maneuver.h"
#include "../../util/path.h"
#include "minco_xy_config.h"
#include "minco_xy_trajectory.h"

namespace apa_post_processor {
// 单个 maneuver（换挡打断得到的宏观段）的初始估计
struct MincoXyManeuverEstimate {
    // 运动方向（直接取 Path 已有的方向切分，PIVOT/UNKNOWN 已在上游拒绝）
    Direction direction{Direction::UNKNOWN};
    // 运动方向签名 η：+1 前进、-1 倒车
    double direction_sign{1.0};
    // 段时长初值 T_i (s)，片时长 δT_i=T_i/M_i
    double duration{0.0};
    // 内部路径点 q_i（M_i-1 个，世界系 x-y，段内弧长等距）
    std::vector<Eigen::Vector2d> waypoints;
};
// 前端 Hybrid A* 路径的解析结果：首末蠕行边界、换挡点与逐 maneuver 的
// 片结构/时序初值，可直接喂给 MincoXyTrajectory::setTrajectory
struct MincoXySegmentResult {
    // 首端蠕行边界：位置/航向取 Path 首点，方向签名取首 maneuver
    MincoXyBoundaryCondition start;
    // 末端蠕行边界：位置/航向取 Path 末点，方向签名取末 maneuver
    MincoXyBoundaryCondition end;
    // 换挡点（数量 = maneuver 数减一，位置/航向取换挡处共享点）
    std::vector<MincoXyGearPoint> gear_points;
    // 逐 maneuver 的初始估计
    std::vector<MincoXyManeuverEstimate> maneuvers;
};
// 前端 Hybrid A* 路径解析器：换挡打断直接消费 Path 已完成的基于方向的
// Maneuver 切分（换挡点即 Maneuver 交界处的共享点），每个 Maneuver 内部
// 按标称片长等分片数并把内部路径点按弧长均匀布点；首末蠕行边界的方向
// 按设计契约 2.4 节合成（首末速度不读取 Path 点的速度字段，一律由
// η·v̄·u(θ) 给出）。纯几何解析，不含任何优化过程
class MincoXyManeuverSegmenter {
   public:
    // 构造并校验配置：三个初值字段必须为正有限值，非法抛
    // std::invalid_argument
    explicit MincoXyManeuverSegmenter(const MincoXyConfig& config);
    // 把输入 Path 解析为首末边界、换挡点与逐 Maneuver 估计。Path 为空、
    // 任一 Maneuver 方向为 PIVOT/UNKNOWN、或路径点数据非有限值时抛
    // std::invalid_argument
    MincoXySegmentResult segment(const Path& path) const;
    // 当前配置（只读）
    const MincoXyConfig& config() const;
    // 方向符号：FORWARD=+1、BACKWARD=-1（PIVOT/UNKNOWN 在解析入口被拒绝，
    // 不进入本函数）
    static double DirectionSign(Direction direction);

   protected:
    // 解析单个 Maneuver：按弧长等距布点得到 M_i-1 个内部路径点与时长初值
    MincoXyManeuverEstimate segmentManeuver(const Maneuver& maneuver) const;
    // 在折线点序列上按累计弧长取插值点（目标弧长超出总长时截断到终点）
    static Eigen::Vector2d InterpolateAtArcLength(
        const std::vector<TrajectoryPoint>& points,
        const std::vector<double>& cumulative_arc, double target_arc);

   protected:
    // 配置副本（构造期已完成校验）
    MincoXyConfig config_;
};
}  // namespace apa_post_processor
