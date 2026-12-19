#pragma once

#include <string>
#include <vector>

#include "../../spatial/esdf_map.h"
#include "../../vehicle/vehicle_footprint_model.h"
#include "../../util/trajectory.h"
#include "minco_xy_config.h"
#include "minco_xy_maneuver_melter.h"

namespace apa_post_processor {
// 交付门的验证网格与判据容差配置。动力学阈值不在此处：一律从
// MincoXyConfig 读取（与优化罚同一阈值来源，交付验收与优化目标分离），
// 本结构只承载网格密度与质量门容差
struct MincoXyDeliveryGateConfig {
    // 验证网格空间步长上限 (m)（设计第 5 节的稠密独立网格）
    double spatial_step = 0.025;
    // 验证网格时间步长上限 (s)
    double temporal_step = 0.025;
    // 换挡邻域内加密后的空间步长上限 (m)：窗口内速率低，时间步长往往
    // 已给出更密的网格，本项是独立于速率的下限保证
    double cusp_spatial_step = 0.005;
    // 换挡邻域定义：距任一停驻段沿轨迹弧长不超过该值的区域 (m)
    double cusp_neighborhood_arc = 0.1;
    // 碰撞侵入质量门 (m)：与既有各路径共享的同一质量门
    double max_collision_depth = 0.02;
    // 终点位置误差上限 (m)：消元硬边界的复验容差（拼接不得扰动终点）
    double terminal_position_tolerance = 0.05;
    // 终点航向误差上限 (°)
    double terminal_heading_tolerance_deg = 1.5;
    // 停驻段判定：速率视为零的阈值 (m/s)
    double dwell_speed_epsilon = 1e-9;
    // 停驻段构造值 δ 与元数据 dwell_delta（δ_cusp）一致的判定容差 (rad)
    double dwell_steer_tolerance = 1e-6;
    // 停驻段构造值 δ̇≡0 的判定容差 (rad/s)
    double dwell_steer_rate_tolerance = 1e-6;
    // 停驻段位置恒定判定容差 (m)
    double dwell_position_tolerance = 1e-6;
    // 停驻段航向恒定与窗口两端航向连续判定容差 (rad)
    double dwell_heading_tolerance = 1e-4;
    // 停驻时长下限判据的数值宽容 (s)：停驻段时长 ≥ T_shift − 该值
    double dwell_duration_tolerance = 1e-6;
    // 斜坡剖面律容差 (m²/s²)：|v² − 2·a_side·d_cusp| 不超过该值
    // （d_cusp 为沿交付折线从 cusp 累计到该点的距离）
    double ramp_profile_tolerance = 1e-3;
    // 动力学上限的相对容差（无量纲，1e-3 即 0.1%）。软约束优化解在约束
    // 边界上必然留有残差（实测相对残差 1e-6~1e-2 量级），精确比较会把
    // 物理可行的交付轨迹判为不合格；本容差只放宽"动力学上限"类判据
    // （速率/纵横向加速度/前轮转角/转角速率），碰撞侵入、停驻窗口契约
    // 与终点精度一律保持精确判定
    double kinematic_cap_ratio_tolerance = 1e-3;
    // 校验全部字段（正有限、容差非负），非法抛 std::invalid_argument
    void validate() const;
};
// 交付门验证结果：通过与否 + 失败项清单 + 量测诊断
struct MincoXyDeliveryGateResult {
    // 全部门是否通过
    bool passed{false};
    // 验证网格点数（含细分插值点）
    int grid_point_count{0};
    // 最大碰撞侵入深度 (m)
    double max_intrusion_depth{0.0};
    // 最大速率幅值 (m/s)
    double max_speed{0.0};
    // 最大前轮转角幅值 (rad)
    double max_steer{0.0};
    // 最大转向速率幅值 (rad/s)
    double max_steer_rate{0.0};
    // 最大纵向加速度幅值 (m/s²)
    double max_accel_abs{0.0};
    // 终点位置误差 (m) 与航向误差 (°)
    double terminal_position_error{0.0};
    double terminal_heading_error_deg{0.0};
    // 识别到的停驻段数量
    int dwell_run_count{0};
    // 失败项清单（空表示通过）；每项为"检查项: 量化值 vs 阈值"形式
    std::vector<std::string> failures;
};
// MINCO_XY 交付轨迹的稠密独立验证门（设计第 5 节）。验证对象是融化器
// 输出的交付轨迹本身（含修剪/拼接/停驻重定时之后的状态），验证与优化
// 采样网格相互独立：交付轨迹按"空间 ≤ spatial_step 且时间 ≤ temporal_step
// 取更密者、换挡邻域加密"重新铺验证网格，在网格上复验碰撞、动力学上限、
// 转向速率绝对值对称门、终点与有限值；换挡停驻窗口按构造值判定
// （停驻段 v≡0、δ≡0、δ̇≡0、位置与航向恒定、时长 ≥ T_shift），并复算
// 可括根条件（|√(2·a·arc) − 记录边界速度| ≤ ε_v）与斜坡剖面律
// （v² ≈ 2·a_side·d_cusp）。
// 边界说明：窗口两端与多项式侧的 θ 连续性由停驻段"恒为 cusp 共享航向"
// 的判定覆盖；v 的多项式侧连续性由可括根条件复算覆盖（记录速度即
// 原多项式速率，其精确求值口径由融化器自身验收）；斜坡点的 δ/δ̇ 按
// 重定时重算后的量参与全局硬件门与有限值检查。
// 任何输入轨迹破坏契约都只写入 failures 返回，不抛异常（构造期配置
// 非法除外）。
class MincoXyDeliveryGate {
   public:
    // 构造并校验配置：MincoXyConfig 与门配置的合法性（非法抛
    // std::invalid_argument）；两套配置在构造期拷贝，不持有外部引用
    MincoXyDeliveryGate(const MincoXyConfig& config,
                        const MincoXyDeliveryGateConfig& gate_config = {});
    // 验证交付轨迹。goal 为停车目标位姿（前端路径末点）；dwell_windows
    // 为融化器的停驻窗口诊断（可为空）。空轨迹、非有限输入、时间戳非
    // 递增、停驻段与窗口数量不符等一律记入 failures 并返回
    MincoXyDeliveryGateResult validate(
        const Trajectory& delivered,
        const std::vector<MincoXyDwellWindow>& dwell_windows,
        const TrajectoryPoint& goal, const ESDFMap& esdf_map,
        const VehicleFootprintModel& footprint_model) const;
    // 路径配置（只读）
    const MincoXyConfig& config() const;
    // 门配置（只读）
    const MincoXyDeliveryGateConfig& gateConfig() const;

   protected:
    // 路径配置副本（动力学阈值来源，与优化罚同一量）
    MincoXyConfig config_;
    // 门配置副本（网格密度与质量门容差）
    MincoXyDeliveryGateConfig gate_config_;
};
}  // namespace apa_post_processor
