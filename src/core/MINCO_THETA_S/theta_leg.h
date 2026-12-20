#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "theta_model.h"
#include "theta_motion.h"

namespace apa_post_processor::theta_motion {
using Problem = MincoThetaSSolverProblem;
using State = MincoThetaSMultiplierState;
// 节点试探代价和对偏航率、角加速度、纵向速度、加速度的导数。
struct Trial {
    // 正部残差的加权代价。
    double cost = 0;
    // 顺序为r、alpha、v、a。
    Eigen::Vector4d gradient = Eigen::Vector4d::Zero();
};
struct LegEvaluation {
    // 物理、参考及终点增广代价之和。
    double cost = 0;
    // 约化变量的梯度，含末端里程。
    Eigen::VectorXd gradient;
    // 起点和终点各三行，列为航向与里程。
    theta_model::BoundaryGradient boundary;
    // 终点实际位置减目标位置。
    Eigen::Vector2d residual;
    // 起点位置梯度。
    Eigen::Vector2d start_gradient;
    // 目标位置梯度。
    Eigen::Vector2d target_gradient;
};
struct Attempt {
    // 已接受的线搜索步数。
    int steps = 0;
    // 线搜索试探次数。
    int trials = 0;
    // 梯度、预算、搜索或数值退出。
    std::string reason;
    // 本轮额外冻结的见证点数量。
    int witnesses = 0;
    // 终点乘子及罚权。
    State state;
    // 本轮终点增广项的目标圆半径，单位米。
    double radius = 0;
    // 本轮终点误差。
    double error = 0;
    // 本次结果改变了方向或无法定性，后续不得以它热启动。
    bool discarded = false;
    // 丢弃候选中的首个异常片号及其速度事件。
    std::optional<std::pair<int, Evidence>> rejected = std::nullopt;
};
struct Leg {
    // 仅所有分片和目标位姿通过时为真。
    bool accepted = false;
    // 固定行驶方向。
    int sign = 0;
    // 失败或接受来源。
    std::string message;
    // 最终候选，未通过时仅供诊断。
    MincoThetaSTrajectory curve;
    // 各分片的单侧转向和物理界。
    std::vector<Evidence> pieces;
    // 各片边界的世界位置，含起点。
    theta_model::Vectors positions;
    // 实际终点与目标间的距离。
    double position_error = 0;
    // 实际终点与目标的航向差，单位弧度。
    double heading_error = 0;
    // 原始求解退出记录。
    std::vector<Attempt> rounds;
};
// 归一化仅供试探。检查器不依赖该函数。
Trial Penalty(const ThetaSSample& sample,
              const BicycleKinematicsExtractor& model, int direction,
              bool normalized);
// 上一次区间检查得到的片号与归一化时刻。
using Witness = std::pair<int, double>;
// 同一组固定边界与初始向量上比较两种物理残差。
LegEvaluation EvaluateLeg(const Problem& problem, const Eigen::VectorXd& x,
                          int direction, const MincoThetaSConfig& config,
                          const State& state, bool normalized,
                          const std::vector<Witness>& witnesses = {},
                          double radius = 0);
// 重建解析曲线，复验全部运动片与终点，不修改输入。
Leg VerifyLeg(const Problem& problem, const Eigen::VectorXd& x, int direction,
              const MincoThetaSConfig& config);
// 只接收单一指定方向的运动段，不在此处提供换向或驻留补丁。
Leg SolveLeg(const Problem& problem, int direction,
             const MincoThetaSConfig& config, bool normalized);
}
