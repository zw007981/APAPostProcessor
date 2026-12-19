#pragma once

#include "../../util/config.h"

namespace apa_post_processor {
// MINCO_XY 路径配置：x-y 微分平坦的分片五次多项式时空联合优化，
// 改造自 Dftpav（设计契约见 docs/MINCO_XY.md）。继承通用 Config 基类
// 仅为满足场景层 std::unique_ptr<Config> 的统一管理（与
// MincoThetaSConfig/iLQRConfig 同一先例）：本路径不消费基类的 NMPC
// 专有字段（碰撞安全组除外），也不得把该技术债扩大。
// 本结构体只承载已实现组件消费的字段——碰撞安全 margin 与主求解器
// 权重待各自实现落地时再补入，避免留下无人消费的配置项。
struct MincoXyConfig : public Config {
    // ===== 轨迹表示（MincoXyTrajectory）=====
    // 蠕行速度 v̄ (m/s)：换挡点与首末边界的速度幅值。微分平坦在
    // σ̇=0 处结构奇异，蠕行把该奇异正则化——全部 1/‖σ̇‖ᵏ 项有界，
    // 取值是"近似停车"与"分母上界/条件数控制"之间的折中
    double creep_speed = 0.05;
    // ===== 前端解析与分片（MincoXyManeuverSegmenter）=====
    // 标称片时长 δT_nom (s)：初值按梯形速度剖面赋时（两端蠕行、巡航取
    // 限速、加减速取统一幅值上限），片数 M=max(1, round(T/δT_nom))——时间
    // 均匀分片使低速换挡邻域自动加密（与参考实现 traj_piece_duration 同族；
    // 实证：初值可行性罚较"L/标称速度匀速赋时"降一个数量级以上）
    double nominal_piece_duration = 0.2;
    // 单片最小弧长 (m)：片数同时受 arc 上限约束（M≤⌈L/min_piece_arc⌉）——
    // 取值是"融化平衡的压缩压力"（粗片）与"cusp 邻域 κ 控制"（细片）的
    // 折中：实证 0.3 让换挡点邻域过粗（首个约束网格单元内 κ 跑出转向
    // 锁死）；0.08 消除全部 cusp 尖峰。注意冗余腿压缩随片数增多而减弱
    // 的既有权衡（见 known-limitations 融化平衡条目）仍在
    double min_piece_arc = 0.08;
    // 片时长下限 (s)：只用于时长初值保护（本路径不设硬时长下限）
    double min_piece_duration = 0.05;
    // ===== 动力学可行性约束（MincoXyFeasibilityPenalty）=====
    // 轴距 L (m)：默认为 bring-up 占位（非生产口径），生产值由
    // VehicleParams 派生覆盖（同 MincoThetaSConfig 的派生先例）
    double wheelbase = 2.8;
    // 纵向速度上限 v_max (m/s)
    double max_velocity = 2.0;
    // 纵向加速度上限 a_t,max (m/s²)：取 max_accel 与 |max_decel| 较小者
    double max_acceleration = 1.5;
    // 侧向加速度上限 a_n,max (m/s²)：默认取 v_max²·κ_max，该取值下侧向
    // 加速度约束被速度/曲率约束蕴含；按摩擦圆收紧时独立生效
    double max_lateral_acceleration = 1.086;
    // 前轮最大转角 δ_max (rad)：默认 bring-up 占位（非生产口径），
    // 生产值由 VehicleParams 派生；曲率上限 κ_max=tan(δ_max)/L 的来源
    double max_steer_angle = 0.65;
    // 方向盘打角速度上限 δ̇_max (rad/s)：由 VehicleParams::max_steer_rate
    // 派生。注意 δ̇ 与 κ̇ 不是同一上限，相差因子 L/(1+(Lκ)²)
    double max_steer_rate = 0.4;
    // 分母正则化常数 ε_g (m²/s²)：κ/κ̇/δ̇ 公式中 ‖σ̇‖² 的加性正则化。
    // 默认 0 与论文原式逐位一致；段内近零速区实测触发病态（梯度爆炸/
    // 非有限值）时再按战术改动流程评估收紧——取正时值与解析梯度必须
    // 同一公式正则化（discretize-then-differentiate 红线）
    double epsilon_g = 0.0;
    // 可行性判据的代数形态（机制先行参数）：0 = 比值形态（论文口径与既有
    // 默认，逐位不变）、1 = 乘法形态（良态等价重构——把判据整体乘上正则化
    // 平方速率的适当幂次，可行集与比值形态逐点一致，但解析梯度不再含
    // 1/‖σ̇‖ 幂次；仅换挡邻域等近零速处的系数放大随之消失）
    int feasibility_penalty_form = 0;
    // L1 罚分界点 a_0（式 63 的松弛区宽度）
    double l1_boundary = 1e-4;
    // 每片梯形积分子区间数 λ（约束采样点 λ+1 个，含片两端）；
    // 可行性罚与 ESDF 双标准罚共用同一 λ 与同一组采样节点
    // （设计契约总目标公式中的单一 λ）
    int feasibility_sample_intervals = 4;
    // 速度约束 G_v 的罚权重
    double weight_velocity = 1000.0;
    // 纵向加速度约束 G_a_t 的罚权重
    double weight_tangential_accel = 1000.0;
    // 侧向加速度约束 G_a_n 的罚权重
    double weight_normal_accel = 1000.0;
    // 曲率约束 G_κ 的罚权重
    double weight_curvature = 1000.0;
    // 转向速率约束 G_δ̇ 的罚权重
    double weight_steer_rate = 1000.0;
    // 空间转向梯度约束的罚权重（机制先行参数，默认 0=关闭、关闭时成本与
    // 梯度逐位不变）：δ̇=(dδ/ds)·v_ℓ 在蠕行邻域的物理含义是"转向梯度必须
    // 以蠕行速度可交付"——|dδ/ds| ≤ δ̇_max/v̄。该约束用多项式形态
    // （L²v̄²N² ≤ δ̇_max²(w³+L²ρ²)²，N=μw−3ρν），无 1/‖σ̇‖ᵏ 奇异，专攻
    // 比值形态条件数无法覆盖的蠕行邻域转向尖峰
    double weight_steer_spatial_rate = 0.0;
    // ===== ESDF 双重安全惩罚（MincoXyEsdfPenalty）=====
    // 硬安全边界 margin_safe (m)：安全不可谈判层。语义与默认值与
    // MincoThetaSConfig 同名字段完全一致（两条路径共享同一碰撞质量门）
    double margin_safe = 0.02;
    // 舒适缓冲边界 margin_comf (m)：必须严格大于 margin_safe；同样与
    // 既有路径同名字段同义
    double margin_comf = 0.2;
    // 硬安全层罚权重 w_safe（与 MINCO_THETA_S 同语义的冻结初值）。三次
    // 罚在小违约深处梯度极弱（∝C²），故"擦障"场景的残余侵入由场景
    // 初始违约深度而非该权重决定：实测五档权重（2e3~1e6）下边界姿态
    // 处的残余侵入完全相同
    double weight_safe = 2000.0;
    // 舒适层罚权重 w_comf
    double weight_comf = 20.0;
    // ===== 主求解器（MincoXySolver）=====
    // 时间正则权重 w_T：总时长 T_s 的线性代价（总目标公式的第二项）。
    // 参考实现的 config 值为 500（面向 2m/s 量级的动态行驶），本路径的
    // 泊车尺度（米级位移、秒级时长、蠕行边界 0.05m/s）下 500 会让时间项
    // 高出 jerk 项三个量级而病态；合成场景标定取 5，最终定稿见后续调参
    double weight_time = 5.0;
    // L-BFGS 迭代上限：内层收敛判据的唯一迭代预算。参考实现的 12000 是
    // 其动态尺度下的取值；本路径叠加目标变化判据（past/delta）后预算
    // 2000 已足够，超出即按显式失败处理
    int solver_lbfgs_max_iterations = 2000;
    // L-BFGS 收敛判据：梯度绝对范数阈值（宽松值，仅作兜底；本路径
    // 的刚度使梯度范数判据在早期预算法内不可达，主判据为目标变化）
    double solver_lbfgs_epsilon = 1e-8;
    // L-BFGS 收敛判据：梯度相对范数阈值（同上，兜底用）
    double solver_lbfgs_epsilon_rel = 1e-8;
    // L-BFGS 目标变化判据的回溯步数 d（0 为关闭）：当最近 d 次迭代的
    // 目标变化小于 delta×max(|f|,1) 时判收敛
    int solver_lbfgs_past = 3;
    // 目标变化判据的相对容差 delta：实证取 1e-4（与参考实现的实际收敛通道
    // 同值）——这类泊车问题（近零速刚性罚）的目标函数在停滞前不会平滑到
    // 1e-9 量级，严判据只会打满迭代预算；停滞语义下 status=CONVERGED 不意味
    // 可行，可行性由交付门独立验收
    double solver_lbfgs_delta = 1e-4;
    // 线搜索允许的单步长下限：刚度较大的方向上回溯会把步长压到极小值，
    // 下限过大会被误判为线搜索失败
    double solver_lbfgs_min_step = 1e-32;
    // L-BFGS 记忆窗口长度 m
    int solver_lbfgs_m = 10;
    // 线搜索单次调用内的最大回退次数。40 与参考代码所用 liblbfgs 的默认
    // 上限同量级：初值违约较深时 Armijo 需要的回退深度远超 20
    int solver_lbfgs_max_linesearch = 40;
    // 重启次数上限（0 为关闭）：触发重启的两种情形是"线搜索连续回退
    // 用尽"（异常出口）与"打满迭代上限仍未满足任一收敛判据"（预算出口）。
    // 每次重启都以"迄今最优可行点"为初值、清空记忆矩阵并从 1/‖g‖ 重新
    // 起步：实测停滞来自记忆矩阵在刚度差异极大的方向上退化，重启即可
    // 继续下降
    int solver_lbfgs_max_restarts = 3;
    // 线搜索算法编号（1=Armijo 回溯、2=Wolfe、3=强 Wolfe）
    int solver_lbfgs_linesearch_algo = 1;
    // 线搜索 Armijo 充分下降系数
    double solver_lbfgs_ftol = 1e-4;
    // 线搜索 Wolfe 曲率系数（算法 1 不消费，保留与既有路径同构的配置）
    double solver_lbfgs_wolfe = 0.9;
    // 段时长健康告警阈值 (s)：段时长低于该值记入时长守卫诊断
    double duration_warning_threshold = 0.05;
    // 块条件数估计告警阈值：估计值高于该值即记入病态预警诊断。
    // 初值 1e6 由实测标定：健康片时长（δT≥0.3s）的估计在 1e2~1e4 量级，
    // 1e6 对应 δT≈0.02s（双精度有效位数损失约 6 位），介于二者之间
    double condition_warning_threshold = 1e6;
    // ===== 机动融化与换挡停驻重定时（MincoXyManeuverMelter）=====
    // 冗余段判据一：相邻换挡点距离阈值 (m)。经合成标定实验（前2m-倒L-
    // 前3m 共线场景族，见 tool/sweep_minco_xy_melt.cpp）确认保留 0.05：
    // 冗余段收敛间距实测无障碍 ≤1mm、含障碍 ≤36mm，与实测保留成功的
    // 最小窗口（54mm）之间分层清晰
    double melt_gear_distance_threshold = 0.05;
    // 冗余段判据二：通过方向角差阈值 (rad)。判据量取被剔除段前后两侧的
    // 速度方向夹角（"通过方向"形式，与换挡点 θ^g 的 π 偏移约定解耦）；
    // 标定实验实测冗余段该项 ≤0.004 rad，0.1 保留 24 倍以上余量
    double melt_through_angle_threshold = 0.1;
    // 换挡停驻时长 T_shift (s)：停驻段速度恒为 0 的持续时间，必须为
    // 正（零时长停驻点会被输出去重吸收，与停驻段识别口径冲突）
    double shift_dwell_duration = 0.5;
    // 换挡斜坡加速度幅值 a_ramp (m/s²)（正标量）：按方向分离上限校验
    // （减速斜坡 ≤ |max_decel|、加速斜坡 ≤ max_accel）
    double shift_ramp_accel = 0.3;
    // 纵向加速度上限（加速侧，m/s²，正值）：由 VehicleParams 派生覆盖
    double max_accel = 1.5;
    // 纵向加速度下限（减速侧，m/s²，负值）：由 VehicleParams 派生覆盖
    double max_decel = -3.0;
    // 换挡斜坡求根的弧长扫描步长 (m) 与速度平方量纲残差容差 (m²/s²)
    double dwell_scan_step = 0.001;
    double dwell_root_residual_tolerance = 1e-6;
    // 停驻窗口边界速度连续容差 ε_v (m/s)：可括根验根与交付门共用
    double dwell_speed_tolerance = 1e-4;
    // 换挡斜坡求根的最大迭代次数（二分）
    int dwell_max_root_iterations = 50;
    // 输出采样步长：空间步长 (m) 与停驻窗内时间步长 (s)
    double output_spatial_step = 0.02;
    double output_temporal_step = 0.02;
    // 拼接微调窗口 (m)：闭合换挡点位置差所用的局部混合弧长
    double splice_blend_arc = 0.2;
    // ===== 换挡邻域几何前置重塑（MincoXyCuspReshaper）=====
    // 机制开关（机制先行参数）：0 = 关闭（既有行为逐位不变）、1 = 启用
    // （Path 进分段器前先做换挡邻域几何重塑；不可行邻域显式失败、
    // 绝不静默输出超限几何）
    int cusp_reshape_enabled = 0;
    // 构造曲率上限比：重塑用弧曲率上限 = 该比 × κ_max（κ_max=tan(δ_max)/L），
    // 也是触发判据的阈值（邻域差商峰值超过该比即触发），必须落在 (0, 1]
    double cusp_reshape_kappa_ratio = 0.9;
    // 探针窗口弧长 (m)：触发扫描范围与初始重塑窗口，必须为正
    double cusp_reshape_probe_arc = 0.3;
    // 单侧窗口扩窗上限 (m)：不可行时按 1.5 倍逐档外扩到该值（同时受所在
    // maneuver 剩余弧长限制），必须不小于探针窗口弧长
    double cusp_reshape_max_window_arc = 1.2;
    // 重塑段相对原窗口折线的最大允许偏离 (m)：超出即不接受该候选
    // （最小修改原则的可执行边界），必须为正
    double cusp_reshape_max_deviation = 0.10;
    // 校验本结构体全部字段：数值必须为正有限值（权重/ε_g 允许零）、
    // 采样区间数不小于 1、转角上限小于 90°；任一非法抛
    // std::invalid_argument（各组件构造函数统一调用此入口，
    // 避免同一份校验逻辑在多处复制而漂移）
    void validate() const;
};
}  // namespace apa_post_processor
