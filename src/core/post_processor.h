#pragma once

#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "../util/config.h"
#include "../util/path.h"
#include "../util/trajectory.h"
#include "MINCO_THETA_S/minco_theta_s_config.h"
#include "MINCO_XY/minco_xy_config.h"
#include "iLQR/apa_ilqr_solver.h"
#include "iLQR/ilqr_config.h"
#include "iLQR/ilqr_post_stage.h"
#include "NMPC/nmpc_config.h"
#include "NMPC/nmpc_solver.h"
#include "NMPC/preprocessing_to_ocp_converter.h"

namespace apa_post_processor {
struct SpatialRouteConfig;
struct TopologyResult;

// 输出级别：描述优化器最终输出的质量等级。
enum class OutputLevel {
    // 求解失败或回退，是否有交付须检查success。
    kFallback = 0,
    // 降级输出，例如iLQR阶段一解。
    kDegraded = 1,
    // 完整交付，例如iLQR阶段二精化解。
    kFullSuccess = 2
};

// MINCO_XY 链路的求解与交付诊断摘要。仅 optimizeMincoXy 填充，其余
// 路径不触碰；供四数据集诊断面板、失败归因与后续系统调参消费
struct MincoXyDiagnostics {
    // 求解终止状态（MincoXySolverStatus 的整数值；-1 = 未进入求解）
    int solver_status{-1};
    // 求解失败说明（成功时空字符串）
    std::string solver_detail;
    // 实际执行的 L-BFGS 迭代与重启次数
    int lbfgs_iterations{0};
    int lbfgs_restarts{0};
    // 最终（失败时为最后一次有效求值）总代价与四类分解
    double final_cost{0.0};
    double jerk_energy{0.0};
    double time_regularization{0.0};
    double feasibility_penalty{0.0};
    double esdf_penalty{0.0};
    // 五类可行性约束与 ESDF 双标准的最大违反（≤0 表示全部满足）
    double max_velocity_violation{0.0};
    double max_tangential_accel_violation{0.0};
    double max_normal_accel_violation{0.0};
    double max_curvature_violation{0.0};
    double max_steer_rate_violation{0.0};
    double max_esdf_safe_violation{0.0};
    double max_esdf_comfort_violation{0.0};
    // 终点位置误差 (m) 与航向误差 (°)：求解器复算值
    double terminal_position_error{0.0};
    double terminal_heading_error_deg{0.0};
    // 融化统计：剔除的冗余段数、停驻窗口数与停驻/时长增量合计
    int pruned_count{0};
    int dwell_window_count{0};
    double dwell_time_total{0.0};
    double delta_time_total{0.0};
    // 交付门结果：是否通过、最大碰撞侵入与失败项摘要
    bool gate_passed{false};
    double gate_max_intrusion{0.0};
    std::string gate_detail;
};

// 各算法共用一条最终轨迹，调用方通过algorithm识别来源。
// 中间结果按名称保存，仅供诊断与审计。
struct PostProcessorResult {
    // 最终轨迹包含时间戳、速度、加速度、转角和转角速率。
    Trajectory optimized_trajectory;
    // 产出该轨迹的算法标识，空间候选为minco_xy_spatial。
    std::string algorithm;
    // 输出级别：2=完全成功, 1=降级, 0=回退
    OutputLevel output_level{OutputLevel::kFallback};

    // 按名称保存预处理轨迹和阶段性解，例如ilqr_stage_one。
    // 生产输出不依赖这些中间轨迹。
    std::vector<std::pair<std::string, Trajectory>> intermediate_traces;

    // ========== 通用字段 ==========
    // 优化后的路径
    Path optimized_path;
    // 是否成功完成
    bool success = false;
    // 是否使用了自适应间隔重试
    bool used_retry = false;
    // 最终状态消息
    std::string message;
    // 端到端总耗时(ms)
    double total_time_ms = 0.0;
    // 物理方向段数，NMPC和空间链按选中时间轴计数，
    // 其它算法按速度符号游程统计，无轨迹时使用路径段数。
    int final_maneuvers = 0;
    // 最终路径长度
    double final_length = 0.0;
    // MINCO_XY 链路诊断摘要（仅 optimizeMincoXy 填充）
    MincoXyDiagnostics minco_xy_diagnostics;
    // 空间链的实际生效参数，不包含外部验收期望。
    nlohmann::json effective_config;
    // 共享只读的连续时间轴与逐候选诊断，失败时可保留淘汰记录。
    std::shared_ptr<const TopologyResult> spatial_result;
    // 时间轨迹的逐候选证据，默认不分配。
    nlohmann::json theta_report;
    // NMPC选中轨迹的复演、来源、控制和被拒候选的诊断
    nlohmann::json nmpc_report;
};

// 自适应间隔重试配置。
struct AdaptiveRetryConfig {
    // 最大额外重试次数
    int max_retries = 2;
    // dense_step_dist 的乘数序列
    std::vector<double> dense_step_dist_multipliers = {1.0, 2.0};
    // nominal_step_s 的乘数序列
    std::vector<double> nominal_step_s_multipliers = {1.0, 1.0};
    // 是否启用静态走廊的标记序列
    std::vector<bool> use_static_corridor_flags = {false, false};
};

// 按JSON覆盖显式提供的iLQR字段，空配置指针抛invalid_argument。
// 幅值上限取自reference和inner，加载后统一同步。
// 后处理的嵌套修剪和验收配置不从JSON读取。
void LoadiLQRConfigOverrides(const nlohmann::json& details, iLQRConfig* config);

// 按ESDF节覆盖MINCO_THETA_S的安全、舒适余量及权重。
// 缺少的字段保留原值，空配置指针抛invalid_argument。
void LoadMincoThetaSConfigOverrides(const nlohmann::json& details,
                              MincoThetaSConfig* config);

// 按ESDF节覆盖时间域MINCO_XY的安全、舒适余量及权重。
// 缺少的字段保留原值，空配置指针抛invalid_argument。
void LoadMincoXyConfigOverrides(const nlohmann::json& details,
                                MincoXyConfig* config);

// 各后处理算法的统一入口，按场景使用独立配置。
class PostProcessor {
   public:
    // 使用车辆参数、车辆 footprint 模型与 ESDF 地图构造后处理器。
    PostProcessor(const VehicleParams& vehicle_params,
                  const VehicleFootprintModel& footprint_model,
                  const ESDFMap& esdf_map);
    // 执行完整后处理链路。
    PostProcessorResult optimize(
        const Path& init_path, const NMPCConfig& nmpc_config,
        const AdaptiveRetryConfig& retry_config = AdaptiveRetryConfig{}) const;
    // MINCO_THETA_S依次分段、预处理、求解和融化。
    // 各阶段共用按车辆参数派生的配置。
    PostProcessorResult optimizeMincoThetaS(
        const Path& init_path, const MincoThetaSConfig& minco_theta_s_config = MincoThetaSConfig{}) const;
    // 时间域MINCO_XY依次分段、求解、融化并重定时。
    // 求解、停驻或稠密交付检查失败时清空输出，不回退。
    // message说明原因，minco_xy_diagnostics保存分项诊断。
    PostProcessorResult optimizeMincoXy(
        const Path& init_path,
        const MincoXyConfig& minco_xy_config = MincoXyConfig{}) const;
    // 独立空间路由，静态栅格用于车身连续复验。
    PostProcessorResult optimizeSpatial(const Path& path,const GridMap& grid,
                                        const SpatialRouteConfig& config) const;
    // iLQR从重采样的参考路径构造多重打靶节点。
    // 阶段二精化解与阶段一降级解共用合法性检查。
    // 回退到原始路径时报告失败并清空交付，message记录原因。
    PostProcessorResult optimizeiLQR(
        const Path& init_path, const iLQRConfig& ilqr_config = iLQRConfig{}) const;
    // 保留旧比较接口供外部调用。新精修还会复核时长、控制与间隙。
    static bool PreferControlCandidate(const PostProcessorResult& melt,
                                       const PostProcessorResult& control);

   public:
    // 单次尝试的结果。
    struct AttemptResult {
        // 本次尝试产出的最终路径
        Path optimized_path;
        // NMPC 是否收敛
        bool nmpc_converged = false;
        // 是否发布了通过复验的NMPC轨迹
        bool nmpc_had_output = false;
        // 状态消息
        std::string message;
        // 本次尝试总耗时(ms)
        double time_ms = 0.0;
        // 预处理轨迹（带时间戳）
        Trajectory preprocessed_traj;
        // 实际选中的轨迹，含通过复验的回退
        Trajectory nmpc_traj;
        // 选中轨迹的交付等级。
        OutputLevel level = OutputLevel::kFallback;
        // 本次七维求解的复演证据
        nlohmann::json nmpc_report;
    };
    // 用给定配置执行一次预处理 + NMPC 尝试。
    AttemptResult runSingleAttempt(const Path& init_path,
                                   const NMPCConfig& nmpc_config) const;
    // 应用第 retry_idx 次重试的配置。
    static NMPCConfig applyRetryConfig(const NMPCConfig& base_config,
                                       const AdaptiveRetryConfig& retry_config,
                                       int retry_idx);

   protected:
    // 一次主求解及可选的同网格热启动精修。
    PostProcessorResult optimizeiLQRSinglePass(
        const Path& init_path, const iLQRConfig& ilqr_config) const;
    // 首遍失败且启用了精修时，使用旧退火率尝试冷启动救援。
    PostProcessorResult optimizeiLQRDualCandidate(
        const Path& init_path, const iLQRConfig& ilqr_config) const;
    // 复制MINCO_THETA_S配置，按车辆参数更新轴距和转向限制。
    // 对称加速度上限取加速与制动能力中较小的幅值。
    static MincoThetaSConfig DeriveKinematicsConfig(
        const VehicleParams& vehicle_params, const MincoThetaSConfig& minco_theta_s_config);
    // 复制时间域MINCO_XY配置，保留速度和横向加速度限制。
    // 轴距、转向和分方向加减速硬限来自车辆。
    // 求解用的对称加速度上限另留10%余量。
    static MincoXyConfig DeriveKinematicsConfig(
        const VehicleParams& vehicle_params,
        const MincoXyConfig& minco_xy_config);

    VehicleParams vehicle_params_;
    const VehicleFootprintModel& footprint_model_;
    const ESDFMap& esdf_map_;
};
}
