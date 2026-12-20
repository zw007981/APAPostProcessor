#pragma once

#include <util/trajectory.h>

#include <array>
#include <nlohmann/json.hpp>
#include <vector>

#include "../../spatial/esdf_map.h"
#include "path_to_ocp_converter.h"

namespace apa_post_processor::nmpc_motion {
// 所有幅值为正。加减速按行驶方向定义，车身状态仍带符号。
struct Limits {
    // 由车辆物理能力与算法配置取交集。
    Limits(const VehicleParams& vehicle, const PathToOcpConfig& config);
    // 行驶速率上限(m/s)
    double speed;
    // 前轮角上限(rad)
    double angle;
    // 行驶加速能力(m/s²)
    double acceleration;
    // 行驶制动能力(m/s²)
    double braking;
    // 前轮角速度上限(rad/s)
    double rate;
    // 纵向跃度上限(m/s³)
    double jerk;
    // 前轮角加速度上限(rad/s²)
    double angular_acceleration;
};

// 极值及见证位置，时刻以区间起点为零。
struct Peak {
    // 实测幅值
    double value = 0.0;
    // 对应时刻(s)
    double time = 0.0;
    // 对应上界
    double limit = 0.0;
    // 全局区间号
    int step = -1;
};

// 二次式极值和内部速度根，含停驻判定。
struct Interval {
    // 该区间所有物理边界均通过
    bool valid = false;
    // 速度多项式开区间实根的时刻
    std::array<double, 2> roots{};
    // 去重后的根数
    int root_count = 0;
    // 方向投影速度的最小值，负值表示反向
    double min_progress = 0.0;
    // 最大反向速度，停车时为最大移动速率
    Peak reversal;
    // 最大绝对速率
    Peak speed;
    // 最大绝对转角
    Peak angle;
    // 最大绝对转角速度
    Peak rate;
    // 最大行驶方向加速度
    Peak acceleration;
    // 最大行驶方向减速度
    Peak braking;
    // 最大纵向跃度
    Peak jerk;
    // 最大转角加速度
    Peak angular_acceleration;
};

// 由左端状态及常值控制解析检查整个区间，direction为0表示停车。
Interval Inspect(const stc_SQP::Vector& x, const stc_SQP::Vector& u, double dt,
                 int direction, const Limits& limits);
// 按初态、时间、挡位逐步及累计复演，保留峰值和首个失败点。
// budget限制基础网格的总子步数，复演共用该划分。
nlohmann::json Check(const stc_SQP::Trajectory& trajectory,
                     const stc_SQP::Vector& initial,
                     const std::vector<double>& durations,
                     const std::vector<int>& directions,
                     const VehicleParams& vehicle,
                     const PathToOcpConfig& config, int budget = 1000000);
// 按真实控制累计复演，比较节点和区间内部外圆的采样净空。
nlohmann::json Clearance(const stc_SQP::Trajectory& trajectory,
                         const std::vector<double>& durations,
                         const VehicleParams& vehicle, const ESDFMap& map,
                         const std::vector<Eigen::Vector2d>& centers,
                         double radius);
}
