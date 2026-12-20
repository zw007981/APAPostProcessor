#pragma once

#include <Eigen/Core>
#include <vector>

#include "minco_theta_s_config.h"
#include "minco_theta_s_trajectory.h"

namespace apa_post_processor::theta_model {
using Vectors = std::vector<Eigen::Vector2d>;
// 一次采样供物理、位置和外圆三个消费者复用。
struct Node {
    // 归一化节点处的实时间导数。
    MincoThetaSSegmentSample sample;
    // 车头方向。
    Eigen::Vector2d direction;
    // 后轴世界速度，含倒车符号。
    Eigen::Vector2d velocity;
    // 同一时刻的世界位置。
    Eigen::Vector2d position;
};
// 额外查询在固定归一化时刻对位置施加的梯度。
struct Observation {
    // 分片编号。
    int piece;
    // 归一化时刻。
    double u;
    // 目标对查询位置的偏导。
    Eigen::Vector2d force;
};
// 分片均匀网格，每对小区间用同一个二次速度插值。
class Grid {
   public:
    // 从锚点逐片积分，旧部分和仅供等价对照。
    Grid(const MincoThetaSTrajectory& curve, const Eigen::Vector2d& start,
         int intervals, bool legacy = false);
    // 片号从零起，u为归一化局部时刻。
    Eigen::Vector2d position(int piece, double u) const;
    // 按片连续存储，每片保留左右端点各自的梯度入口。
    const std::vector<Node>& nodes() const { return nodes_; }
    // 输入各位置的梯度，返回对速度样本的梯度。
    Vectors pullback(Vectors seeds,
                     const std::vector<Observation>& queries = {}) const;

   protected:
    // 每片的子区间数。
    int intervals_;
    // 对照组使用旧部分和及其配套转置。
    bool legacy_;
    // 各片实际时间步长。
    std::vector<double> steps_;
    // 节点总数为片数乘每片节点数。
    std::vector<Node> nodes_;
};
// 仅修正组使用统一位置查询。
bool UsesPairs(ThetaDiscretization mode);
}
