#pragma once

#include <Eigen/Dense>
#include <optional>

#include "../../preprocessing/adaptive_resampler.h"
#include "../../preprocessing/bspline_smoother.h"
#include "../../preprocessing/differential_flatness_solver.h"
#include "../../preprocessing/speed_profile_planner.h"
#include "../../preprocessing/static_corridor_builder.h"
#include "../../util/config.h"
#include "../../util/constants.h"
#include "nmpc_config.pb.h"
#include "path_to_ocp_converter.h"

namespace apa_post_processor {
// 全时域行驶量优化。未启用时保留原始七维时间网格。
struct PhaseConfig {
    // 仅用于七维、静止起步且允许停车打轮的请求。
    bool enabled = false;
    // 累计航向跨越半圈时，用端点最短角差初始化打靶变量。
    bool short_angle_seed = true;
    // 试算和终轮共用的最小走廊余量(m)。
    double margin_floor = 0.15;
    // 压缩时域后保持的最小跃度积分权重。
    double jerk_weight_floor = 1.0;
    // 终轮相对上一轮打靶位置的最大逐轴死区(m)。
    double deadband_cap = 0.18;
    // 单位行驶距离代价。
    double length_weight = 0.1;
    // 单段对数惩罚系数。
    double sparsity_weight = 22;
    // 终轮拒步后允许一次原航向重启，0表示禁用。
    double recovery_weight = 0;
    // 对数惩罚的特征长度(m)。
    double scale = 0.3;
    // 对上一轮打靶位置的二次近端权重。
    double tracking = 0.02;
    // 按段弧长分配的打靶间距(m)。
    double spacing = 0.48;
    // 运动时间相对参考时长的比例。
    double time_scale = 1.32;
    // 每轮搜索的SQP步数预算。
    int iterations = 7;
    // 最大行驶量重加权轮次。
    int rounds = 2;
    // 尝试激活零行驶量约束的距离阈值(m)。
    double activation = 1e-5;
    // 搜索轮次的增量正则。
    double regularization = 0.005;
    // 拒绝非法罚权和无界计算预算。
    void validate() const;
};

// NMPC 求解器配置：继承通用 Config，追加 SQP / HPIPM / 迭代走廊等专有参数。
struct NMPCConfig : public Config {
    // 过渡期：保留 PathToOcpConfig 以兼容现有业务代码（后续统一到 Config
    // 基类后移除）；其中与 Config 基类同名的代价权重字段以基类为唯一权威
    // 来源，loadFromProto 末尾被基类字段无条件覆盖
    PathToOcpConfig path_to_ocp_config{};
    // 静态舒适走廊不等式系数矩阵 C * Z <= d（预处理管线产出，运行时填充）
    std::optional<Eigen::MatrixXd> static_corridor_C;
    // 静态舒适走廊线性不等式右端项，长度与 static_corridor_C 行数一致
    std::optional<Eigen::VectorXd> static_corridor_d;
    // 动态走廊优化余量(m)，允许用松弛违反
    double corridor_hard_margin = 0.05;
    // 迭代走廊 HPIPM 软约束二次项权重（Zu，进 Hessian 对角块）
    double corridor_soft_quadratic_weight = 1e8;
    // 迭代走廊 HPIPM 软约束一次项权重（zu，只进线性代价向量，不贡献条件数）
    double corridor_soft_linear_weight = 1e8;
    // Partial Condensing 块大小
    int hpipm_block_size = 10;
    // 低于此总步数阈值时不启用 partial condensing / OpenMP 并行
    int short_n_threshold = 50;
    // 是否启用 SQP 线搜索
    bool use_line_search = false;
    // SQP 全局 Hessian 正则化（Levenberg-Marquardt 风格阻尼），默认关闭
    double sqp_hessian_regularization = 0.0;
    // HPIPM 求解精度
    double hpipm_tol = 1e-4;
    // 终端段最后一步是否跳过静态舒适走廊约束
    bool skip_last_step_corridor = true;
    // 是否注入静态舒适走廊（与迭代走廊正交叠加的舒适偏好软约束）
    bool use_static_corridor_soft_constraint = false;
    // 静态舒适走廊 HPIPM 松弛变量惩罚权重
    double static_corridor_soft_weight = 10.0;
    // SQP未缩放增量收敛阈值
    double sqp_stationarity_tol = 1e-3;
    // SQP打靶缺陷收敛阈值，沿用历史字段名
    double sqp_kkt_tol = 1e-3;
    // SQP 约束违反收敛阈值
    double sqp_constr_viol_tol = 1e-3;

    // 行驶量与网格迭代参数。
    PhaseConfig phases;

    // === NMPC 使用的预处理管线配置 ===
    // B 样条平滑器配置
    BSplineSmootherConfig bspline;
    // 速度规划器配置
    SpeedProfilePlannerConfig speed;
    // 微分平坦求解器配置
    DifferentialFlatnessSolverConfig diff_flat;
    // 自适应重采样器配置
    AdaptiveResamplerConfig resampler;
    // 静态走廊构建器配置
    StaticCorridorBuilderConfig corridor;
    // 是否构建静态舒适走廊
    bool use_static_corridor = false;
    // 跨阶段统一碰撞检测数值容差 (m)，纯浮点舍入兜底，不含物理安全裕度；
    // 自动传播到 bspline.collision_margin
    double collision_safety_margin = EPSILON_PRECISE;

    // 从 proto 消息覆盖配置值（仅覆盖已设置的 optional 字段）
    void loadFromProto(const ::apa::post_processor::NMPCConfigProto& proto);
};
}  // namespace apa_post_processor
