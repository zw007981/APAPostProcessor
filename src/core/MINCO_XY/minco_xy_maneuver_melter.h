#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

#include "../../util/path.h"
#include "../../util/trajectory.h"
#include "minco_xy_config.h"
#include "minco_xy_solver.h"

namespace apa_post_processor {
// 单 Maneuver 的冗余判据量与分类。判据量取"通过方向"形式——被剔除段
// 前后两侧的运动速度方向夹角，与换挡点 θ^g 的 π 偏移约定解耦
enum class MincoXyMeltClass {
    // 正常机动段
    NORMAL,
    // 冗余废段（相邻换挡点距离与通过方向角差均低于阈值）：标记剔除
    REDUNDANT,
};
// 单 Maneuver 的融化判据量与分类结果
struct MincoXyManeuverMeltInfo {
    // 分类结果
    MincoXyMeltClass classification{MincoXyMeltClass::NORMAL};
    // 相邻换挡点距离 (m)：本段两侧换挡点（前段终点换挡点与本段终点换挡点）
    // 之间的欧氏距离
    double gear_distance{0.0};
    // 通过方向角差 (rad)：angle(v^g_{i-1}, -v^g_i)，由前一段末速度方向与
    // 后一段初速度方向算得——二者都是实速度矢量（η 已蕴含其中，无需再乘
    // 方向签名）。这是设计 3.3 节的"通过方向"判据形式，等价于 |wrap(θ^g_{i-1}-θ^g_i-π)| 小于
    // 阈值；朴素的 |Δθ| 判据会被换挡 π 偏移约定泄漏误导，不得使用
    double through_angle_error{0.0};
    // 是否为首/末 maneuver（受保护，不参与剔除）
    bool endpoint{false};
};
// 单个保留换挡点（运动方向反转的 cusp）的停驻窗口构造结果。斜坡加速度
// **按侧记录**：首次统一幅值求解，仅失败侧按该侧方向分离上限重试，故两侧
// 幅值可能不同；剖面生成、时长换算与残差核算一律取本侧值，不得混用
struct MincoXyDwellWindow {
    // 换挡点下标（位于保持序的 maneuver i 与 i+1 之间）
    int gear_index{0};
    // 减速/加速斜坡弧长 (m)
    double decel_arc{0.0};
    double accel_arc{0.0};
    // 窗口入口/出口速率 (m/s)
    double decel_entry_speed{0.0};
    double accel_exit_speed{0.0};
    // 三段时长 (s)
    double decel_duration{0.0};
    double dwell_duration{0.0};
    double accel_duration{0.0};
    // 相对原轨迹在同一弧长区间上的耗时增量 ΔT (s)
    double delta_time{0.0};
    // 按侧实际使用的斜坡加速度幅值 (m/s²)
    double decel_ramp_accel{0.0};
    double accel_ramp_accel{0.0};
    // 该侧是否走上限重试后才成功
    bool decel_retried_at_limit{false};
    bool accel_retried_at_limit{false};
    // 该侧是否按饱和根接受（斜坡用满可行域）
    bool decel_saturated{false};
    bool accel_saturated{false};
    // 该侧斜坡端点速率与可括根条件的残差 (m/s)：
    // |v_orig(边界) − √(2·a·arc)|（即求根残差 h 的速度量纲表达）。新剖面
    // 端点速率按定义恰为 √(2·a·arc)，故该量同时就是边界速度连续偏差
    double decel_speed_residual{0.0};
    double accel_speed_residual{0.0};
    // 停驻段转向角构造值 δ_cusp (rad)：cusp 处的共享前轮转角
    // atan(L·κ_cusp)——换挡边界加速度为自由量后 κ(cusp) 不再结构性归零，
    // 停驻期间保持转向角不回正（更物理），与两侧斜坡端点的 δ 连续；
    // 直行 cusp 的 κ_cusp=0，退化为旧的 δ≡0 语义
    double dwell_delta{0.0};
};
// 融化与停驻重定时的完整结果
struct MincoXyMeltResult {
    // 是否发生了废段剔除
    bool pruned{false};
    // 剔除的冗余段数
    int removed_count{0};
    // 修剪后的几何路径（拓扑清理二遍重建口径：剔除废段、同向合并、
    // 方向相反段绝不合并）
    Path path;
    // 重定时后的交付轨迹（空间轨迹与保留段逐点一致，仅换挡窗口内按
    // 重定时映射改写时间轴与 v/a/δ̇）
    Trajectory trajectory;
    // 逐 Maneuver 判据量（与输入 maneuver 一一对应）
    std::vector<MincoXyManeuverMeltInfo> maneuver_infos;
    // 逐保留换挡点的停驻窗口诊断
    std::vector<MincoXyDwellWindow> dwell_windows;
    // 停驻开销合计 ΣT_shift (s)
    double dwell_time_total{0.0};
    // 时长增量合计 ΣΔT (s)
    double delta_time_total{0.0};
    // 拼接微调的最大位置修正量 (m)
    double max_splice_correction{0.0};
    // 失败说明（空表示成功）；失败时不输出轨迹
    std::string failure_detail;
};
// MINCO_XY 机动融化与换挡停驻重定时：求解收敛后的拓扑级后处理，三步依次为
// ① 冗余段检测（相邻换挡点距离 + 通过方向角差双阈值，首末段保护）；
// ② 拓扑修剪（复用 util::topology_cleaner 的二遍重建约定）与局部拼接微调
// （闭合换挡点位置差，不重新全局求解、不扰动已收敛终点）；
// ③ 换挡停驻重定时（每个保留换挡点插入"减速斜坡 → 停驻 → 加速斜坡"窗口，
// 空间轨迹不变、只重定时；斜坡端点由可括根求解确定，边界速度在容差内
// 连续；斜坡加速度按方向分离上限校验；v/a/δ/δ̇ 一律按重定时映射重算，
// 禁止沿用原多项式时间导数）。任一失败显式返回 + 结构化诊断，不静默降级。
class MincoXyManeuverMelter {
   public:
    // 构造并校验配置（本层消费字段的合法性，非法抛 std::invalid_argument）
    explicit MincoXyManeuverMelter(const MincoXyConfig& config);
    // 融化 + 修剪 + 停驻重定时。输入须为求解结果且携带轨迹；换挡点数量与
    // maneuver 数不匹配、配置非法时抛 std::invalid_argument。判据失败
    // （可行区间内无可括根、斜坡空间不足且上限重试仍不可行）时把原因写入
    // failure_detail 并返回空轨迹，不抛异常
    MincoXyMeltResult melt(const MincoXySolverResult& solved) const;
    // 当前配置（只读）
    const MincoXyConfig& config() const;

   protected:
    // 冗余检测：逐 maneuver 计算判据量并分类（首末保护）
    std::vector<MincoXyManeuverMeltInfo> detectRedundant(
        const MincoXySolverResult& solved) const;
    // 配置副本（构造期已完成本层消费字段校验）
    MincoXyConfig config_;
};
}  // namespace apa_post_processor
