#pragma once

#include <nlohmann/json.hpp>

#include "../../spatial/esdf_map.h"
#include "../../util/path.h"
#include "../../util/trajectory.h"
#include "../NMPC/vehicle_circle_geometry.h"
#include "theta_motion.h"

namespace apa_post_processor {
class ESDFMap;
struct PostProcessorResult;
namespace theta_route {
using Json = nlohmann::json;
using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;
// 分享同一个初始后轴位姿，后续位姿均由前缀积分产生。
struct Context {
    // 原输入路径，首末点不能从候选反推。
    const Path& input;
    // 实际车辆几何。
    const VehicleParams& car;
    // 车辆外圆模型。
    const VehicleFootprintModel& model;
    // 既有地图，含占据边界。
    const ESDFMap& field;
    // 已由车辆派生的限制。
    const MincoThetaSConfig& config;
    // 旋转前的外圆偏移。
    std::vector<Eigen::Vector2d> offsets;
    // 整格复验只取内部占据格，外圈按矩形边界处理。
    std::vector<Eigen::Vector2d> cells;
};
struct Seed {
    // 按真实行驶次序排列的同方向初值点。
    std::vector<Pose> points;
    // 纵向速度符号。
    int sign = 0;
    // 原段号，几何短接时为空。
    std::vector<int> sources;
};
using Topology = std::vector<Seed>;
struct Block {
    // 单侧行驶方向。
    int sign = 0;
    // 长度变量下标，单位米。
    int length = 0;
    // 首个转向基系数下标，保持角时与上段共用。
    int first = 0;
    // 等时长的五次片数。
    int pieces = 0;
    // 归一化积分基，行对应节点，列对应有效四次基。
    Matrix basis;
    // 归一化里程。
    Vector progress;
};
struct Solution {
    // 每个行驶块的固定基与全局变量布局。
    std::vector<Block> blocks;
    // 长度及无量纲转向基系数。
    Vector x;
    // 迭代统计和退出原因。
    Json log;
};
struct Output {
    // 完整的可执行轨迹。
    Trajectory trajectory;
    // 使用共享边界点的公开路径。
    Path path;
    // 每片的运动系数与停驻边界。
    Json evidence;
};
// 检查键名、类型和取值范围后一次性更新选项。
void LoadOptions(const Json& fields, DeliveryOptions& options);
// 两侧极限确定的停驻时长，能力不足抛出异常。
double DwellTime(double before, double after, double rate,
                 const DeliveryOptions& options);
// 固定变量上返回完整目标和解析梯度，供差分核对。
double Objective(const Context& ctx, const Solution& solution,
                 Vector& gradient);
// 对一个拓扑按整条轨迹共同求解。
Solution Optimize(const Context& ctx, const Topology& topology);
// 固定求解变量，在同一时间轴上重新构建和检查各片。
Output Deliver(const Context& ctx, const Solution& solution, Json& diagnostic);
// 复验公开路径、去重后的时钟、所有控制及原外圆门。
void CheckSamples(const Context& ctx, const Output& output);
// 完成候选枚举、连续检查和交付。
PostProcessorResult Plan(const Path& input, const VehicleParams& car,
                         const VehicleFootprintModel& model,
                         const ESDFMap& field, const MincoThetaSConfig& config);
}
}
