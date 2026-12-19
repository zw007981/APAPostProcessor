#pragma once

#include <string>
#include <vector>

#include "../../util/trajectory.h"
#include "minco_xy_config.h"
#include "minco_xy_maneuver_melter.h"

namespace apa_post_processor {
// 交付层时间重参数化的结果载体：重定时轨迹 + 量测诊断 + 失败说明
struct MincoXyRetimerResult {
    // 全部触发区域重定时成功（无触发区域按成功处理）
    bool success{false};
    // 重定时后的交付轨迹（失败时为空）
    Trajectory trajectory;
    // 速度被压低（δ̇ 封顶）的点数与总时长增量 (s)
    int slowed_points{0};
    double added_time{0.0};
    // 重定时前后的速率/转向速率/纵向加速度幅值峰值（诊断对照）
    double max_speed_before{0.0};
    double max_speed_after{0.0};
    double max_steer_rate_before{0.0};
    double max_steer_rate_after{0.0};
    double max_accel_abs_before{0.0};
    double max_accel_abs_after{0.0};
    // 失败说明（空表示成功）；失败语义显式、不静默降级
    std::string failure_detail;
    // 窗口元数据（窗口内整体减速时的等比缩放版本：v 项 ×s、加速度项 ×s²、
    // 时长 ÷s——斜坡剖面律与可括根复算在该缩放变换下保持自洽）；
    // 无窗口缩放时与输入一致
    std::vector<MincoXyDwellWindow> dwell_windows;
};
// MINCO_XY 交付层时间重参数化：对融化器输出的交付轨迹（多项式段按原节拍、
// 停驻窗口按重定时映射），把 |δ̇| 超限时值的多项式区域按速度规划重定时——
// 逐点速度上限取 min(v_max, δ̇_max·v_ℓ/|δ̇|)（几何不动、δ̇ 随速率线性封顶），
// 并经前向/后向两遍扫描把纵向加速度压进方向分离上限；停驻窗口区域
// （斜坡 + 停驻段）内 δ̇ 超限时（斜坡继承多项式空间转向率的残留尖峰），
// 整块按 s=上限/max 等比减速：v×s、a×s²、δ̇×s、块内时长 ÷s、窗口元数据
// 同步缩放——斜坡剖面律 v²=2·a·d 与可括根条件在该变换下自洽，交付门
// 复算口径不变；未超限窗口逐位不变。重定时段的两端边界速率与缩放块
// 保持连续，且锚点速率同受 δ̇ 封顶（轨迹首末点的多项式 δ̇ 残留超限时
// 其速率可低于蠕行边界 v̄——交付门无蠕行下界检查）。失败语义：显式
// failure_detail + 空轨迹，不静默降级。
class MincoXyDeliveryRetimer {
   public:
    // 构造并校验配置（复用 MincoXyConfig::validate 单一入口），非法抛
    // std::invalid_argument
    explicit MincoXyDeliveryRetimer(const MincoXyConfig& config);
    // 执行重定时：输入空轨迹、停驻段识别与窗口元数据不符、非有限值时
    // 显式失败（不抛异常）
    MincoXyRetimerResult retime(
        const Trajectory& delivered,
        const std::vector<MincoXyDwellWindow>& dwell_windows) const;
    // 配置（只读）
    const MincoXyConfig& config() const;

   protected:
    // 识别停驻段（连续 |v|≤ε 且时长 ≥ T_shift 的点列），与交付门同口径
    struct DwellRun {
        // 段起点/终点下标（终点不含）
        std::size_t begin{0};
        std::size_t end{0};
    };
    // 速度规划的一段非冻结区间 [begin, end]（下标闭区间），两端速率固定
    // 为边界速率（与缩放块/蠕行端点的连续性约束）
    struct Stretch {
        std::size_t begin{0};
        std::size_t end{0};
        double speed_begin{0.0};
        double speed_end{0.0};
    };
    // 逐点累计折线弧长 (m)
    static std::vector<double> AccumulateArc(const Trajectory& trajectory);
    // 识别停驻段并与窗口元数据按序配对（数量不符返回 false）
    static bool FindDwellRuns(const Trajectory& trajectory,
                              const std::vector<MincoXyDwellWindow>& windows,
                              double speed_epsilon, double min_duration,
                              std::vector<DwellRun>* runs);
    // 单个非冻结区间的速度规划：点速度上限 → 前向加速/后向减速两遍扫描
    // （边界速率固定），失败返回 false
    static bool PlanStretchSpeeds(const Trajectory& trajectory,
                                  const std::vector<double>& arcs,
                                  const Stretch& stretch, double max_velocity,
                                  double max_accel, double max_decel,
                                  double max_steer_rate,
                                  std::vector<double>* speeds);

   protected:
    // 配置副本（构造期已完成校验）
    MincoXyConfig config_;
};
}  // namespace apa_post_processor
