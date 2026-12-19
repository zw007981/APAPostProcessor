#pragma once

#include "ilqr_post_stage.h"

namespace apa_post_processor {
// 交付样本上的物理峰值。缺字段、非有限或非法时钟均不可交付。
struct DeliveryPeaks {
    // 全部样本与相邻时间间隔有效。
    bool valid{false};
    // 前轮转角绝对峰值。
    double steer{0.0};
    // 有符号车速的绝对峰值。
    double speed{0.0};
    // 纵向加速度及车速差分峰值。
    double acceleration{0.0};
    // 前轮角速度及转角差分峰值。
    double rate{0.0};
    // 加速度差分及车速二阶差分峰值。
    double jerk{0.0};
    // 转角速率差分及转角二阶差分峰值。
    double steer_acceleration{0.0};
    // 最长采样间隔。
    double max_dt{0.0};
    // 返回不改变几何时满足导数上限所需的最小匀速伸缩比。
    double requiredScale(const iLQRConfig& limits) const;
};

// 按实际时间戳量测全轨迹，含停驻和末点。
DeliveryPeaks MeasureDelivery(const Trajectory& trajectory);

// 精修交付的额外近障与整格检查，两个输入均为已验收的采样轨迹。
bool PreservesClearance(const Trajectory& original, const Trajectory& candidate,
                        const VehicleParams& car, const ESDFMap& map,
                        const VehicleFootprintModel& footprint);

// 在窗口插值和原网格变速方案间选择时长较短的可行时间轴。
// 使用同一物理限值并同步报告各窗口的交付时长。
Trajectory FitDeliveryClock(Trajectory interpolated,
                            const iLQRAlignedVec<iLQRState>& states, double dt,
                            const std::vector<iLQRSeamPlan>& windows,
                            const iLQRConfig& limits,
                            std::vector<iLQRSeamReport>& reports);
}
